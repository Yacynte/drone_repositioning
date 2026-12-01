"""Minimal TensorRT engine runner with the onnxruntime InferenceSession interface.

    sess = TRTSession("weights/trt/superpoint.engine")
    keypoints, descriptors, scores = sess.run(None, {"image": img})

Only static-shape engines (from scripts/build_trt_engines.sh): all device buffers
are allocated once at load, every run() copies inputs in, executes and copies
outputs out on one CUDA stream. Needs the tensorrt Python package (part of
JetPack) and either cuda-python (pip install cuda-python, recommended) or pycuda.
Works with the TensorRT 8.6+ and 10.x tensor API.
"""
import numpy as np
import tensorrt as trt


class _CudaPythonBackend:
    def __init__(self):
        try:
            from cuda.bindings import runtime as cudart  # cuda-python >= 12.6
        except ImportError:
            from cuda import cudart  # older cuda-python
        self.rt = cudart
        self.stream = self._ok(cudart.cudaStreamCreate())
        try:
            self.stream_handle = int(self.stream)
        except TypeError:
            self.stream_handle = self.stream.getPtr()

    def _ok(self, result):
        err, *rest = result if isinstance(result, tuple) else (result,)
        if int(err) != 0:
            raise RuntimeError(f"CUDA error {err}")
        return rest[0] if len(rest) == 1 else (rest or None)

    def malloc(self, nbytes):
        return int(self._ok(self.rt.cudaMalloc(nbytes)))

    def htod(self, dst, arr):
        self._ok(self.rt.cudaMemcpyAsync(dst, arr.ctypes.data, arr.nbytes,
                                         self.rt.cudaMemcpyKind.cudaMemcpyHostToDevice, self.stream))

    def dtoh(self, arr, src):
        self._ok(self.rt.cudaMemcpyAsync(arr.ctypes.data, src, arr.nbytes,
                                         self.rt.cudaMemcpyKind.cudaMemcpyDeviceToHost, self.stream))

    def sync(self):
        self._ok(self.rt.cudaStreamSynchronize(self.stream))

    def free(self, ptr):
        self.rt.cudaFree(ptr)


class _PyCudaBackend:
    def __init__(self):
        import pycuda.autoinit  # noqa: F401  creates the context
        import pycuda.driver as cuda
        self.cuda = cuda
        self.stream = cuda.Stream()
        self.stream_handle = self.stream.handle
        self._allocs = {}

    def malloc(self, nbytes):
        alloc = self.cuda.mem_alloc(nbytes)
        self._allocs[int(alloc)] = alloc
        return int(alloc)

    def htod(self, dst, arr):
        self.cuda.memcpy_htod_async(dst, arr, self.stream)

    def dtoh(self, arr, src):
        self.cuda.memcpy_dtoh_async(arr, src, self.stream)

    def sync(self):
        self.stream.synchronize()

    def free(self, ptr):
        self._allocs.pop(ptr, None)


def _make_backend():
    try:
        return _CudaPythonBackend()
    except ImportError:
        pass
    try:
        return _PyCudaBackend()
    except ImportError:
        raise ImportError("Need cuda-python (pip install cuda-python) or pycuda for TensorRT inference")


class _Meta:
    def __init__(self, name, shape):
        self.name, self.shape = name, shape


class TRTSession:
    def __init__(self, engine_path: str):
        self._logger = trt.Logger(trt.Logger.WARNING)
        trt.init_libnvinfer_plugins(self._logger, "")
        with open(engine_path, "rb") as f:
            self.engine = trt.Runtime(self._logger).deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Couldn't load {engine_path} (built with another TensorRT version or GPU?)")
        self.context = self.engine.create_execution_context()
        self.cu = _make_backend()

        self.inputs, self.outputs = [], []
        self._host, self._dev, self._dtype = {}, {}, {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            if any(d < 0 for d in shape):
                raise RuntimeError(f"{engine_path}: tensor {name} has dynamic shape {shape}, "
                                   f"export the static models (export_*_static.py)")
            dtype = np.dtype(trt.nptype(self.engine.get_tensor_dtype(name)))
            self._dtype[name] = dtype
            self._dev[name] = self.cu.malloc(int(np.prod(shape)) * dtype.itemsize)
            self.context.set_tensor_address(name, self._dev[name])
            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self.inputs.append(_Meta(name, shape))
            else:
                self.outputs.append(_Meta(name, shape))
                self._host[name] = np.empty(shape, dtype=dtype)

    # onnxruntime-compatible helpers
    def get_inputs(self):
        return self.inputs

    def get_outputs(self):
        return self.outputs

    def get_providers(self):
        return ["TensorRT (native engine)"]

    def run(self, output_names, feed: dict):
        for meta in self.inputs:
            arr = np.ascontiguousarray(feed[meta.name], dtype=self._dtype[meta.name])
            if arr.shape != meta.shape:
                raise ValueError(f"Input {meta.name} has shape {arr.shape}, engine expects {meta.shape}")
            self.cu.htod(self._dev[meta.name], arr)
        if not self.context.execute_async_v3(self.cu.stream_handle):
            raise RuntimeError("TensorRT execution failed")
        names = output_names or [m.name for m in self.outputs]
        for name in names:
            self.cu.dtoh(self._host[name], self._dev[name])
        self.cu.sync()
        return [self._host[name].copy() for name in names]

    def __del__(self):
        for ptr in getattr(self, "_dev", {}).values():
            try:
                self.cu.free(ptr)
            except Exception:
                pass
