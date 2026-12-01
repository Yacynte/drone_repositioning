"""Export LightGlue (SuperPoint weights) as a fully static ONNX graph for TensorRT.

Inputs:  kpts0 [1,K,2]  desc0 [1,K,256]  scores0 [1,K]     current frame
         kpts1 [1,K,2]  desc1 [1,K,256]  scores1 [1,K]     target image
Outputs: matches0 [1,K] int32 (-1 = no match)   matches1 [1,K] int32
         matching_scores0 [1,K] float32         matching_scores1 [1,K] float32

K must equal the SuperPoint export's --keypoints. Changes compared with the old
weights/lightglue_patched.onnx:

  * No ONNX patching step needed. The old model went through the dynamo exporter
    and a manual patch that turned log_sigmoid into Log(Sigmoid(x)), which
    overflows to -inf in FP16. Here F.logsigmoid is replaced before export by the
    equivalent -softplus(-x), which is stable in FP16, and any local functions the
    exporter emits are inlined right after export.
  * The image size is fixed in the graph (the SuperPoint input W x H), which is how
    LightGlue normalises keypoints when used with SuperPoint. Without it LightGlue
    estimated the size from the keypoint spread, which zero-padded keypoints
    distort.
  * Match indices are int32, which TensorRT supports as an engine output, int64 not
    on every version.

Run on the PC (needs torch + lightglue):
    python src_py/export_lightglue_static.py --keypoints 512 --width 640 --height 480
then build the engine on the Jetson with scripts/build_trt_engines.sh.
"""
import argparse
import sys
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

import onnx
from onnx import inliner

from fix_onnx_for_trt import fix_model

from lightglue import LightGlue


def _logsigmoid_fp16_safe(x, *args, **kwargs):
    return -F.softplus(-x)


class StaticLightGlue(nn.Module):
    def __init__(self, width: int, height: int, n_layers: int | None = None, filter_threshold: float = 0.1):
        super().__init__()
        conf = dict(features="superpoint", depth_confidence=-1, width_confidence=-1, flash=False,
                    filter_threshold=filter_threshold)
        self.lg = LightGlue(**conf).eval()
        if n_layers is not None and n_layers < self.lg.conf.n_layers:
            # Fewer layers: faster, every layer has its own trained assignment head
            self.lg.conf.n_layers = n_layers
            self.lg.transformers = self.lg.transformers[:n_layers]
            self.lg.log_assignment = self.lg.log_assignment[:n_layers]
        self.register_buffer("image_size", torch.tensor([[float(width), float(height)]]), persistent=False)

    def forward(self, kpts0, desc0, scores0, kpts1, desc1, scores1):
        out = self.lg({
            "image0": {"keypoints": kpts0, "descriptors": desc0, "keypoint_scores": scores0,
                       "image_size": self.image_size},
            "image1": {"keypoints": kpts1, "descriptors": desc1, "keypoint_scores": scores1,
                       "image_size": self.image_size},
        })
        return (out["matches0"].to(torch.int32), out["matches1"].to(torch.int32),
                out["matching_scores0"], out["matching_scores1"])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--keypoints", type=int, default=512, help="K, must match the SuperPoint export")
    p.add_argument("--width", type=int, default=640, help="SuperPoint input width")
    p.add_argument("--height", type=int, default=480, help="SuperPoint input height")
    p.add_argument("--layers", type=int, default=None, help="use only the first N of the 9 layers (faster)")
    p.add_argument("--output", type=Path, default=None)
    args = p.parse_args()
    # The dynamo exporter prints emoji, which crashes on a Windows cp1252 console
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    suffix =f"_l{args.layers}" if args.layers else ""
    out = args.output or Path(f"weights/lightglue_{args.width}x{args.height}_k{args.keypoints}{suffix}.onnx")

    F.logsigmoid = _logsigmoid_fp16_safe  # LightGlue calls F.logsigmoid in its match assignment
    model = StaticLightGlue(args.width, args.height, args.layers).eval()

    k = args.keypoints
    def feats():
        kpts = torch.rand(1, k, 2) * torch.tensor([args.width - 1.0, args.height - 1.0])
        return kpts, F.normalize(torch.randn(1, k, 256), dim=-1), torch.rand(1, k)
    inputs = (*feats(), *feats())

    out.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        model(*inputs)  # sanity run
        torch.onnx.export(model, inputs, str(out),
                          input_names=["kpts0", "desc0", "scores0", "kpts1", "desc1", "scores1"],
                          output_names=["matches0", "matches1", "matching_scores0", "matching_scores1"],
                          opset_version=18, dynamo=True, external_data=False)
    # TensorRT can't parse ONNX local functions, inline them into the main graph
    m = onnx.load(str(out))
    if m.functions:
        m = inliner.inline_local_functions(m)
    # TensorRT 10.3 rejects ScatterND with reduction="none" (the default the exporter writes out)
    fixed = fix_model(m)
    onnx.save(m, str(out))
    onnx.checker.check_model(str(out))
    print(f"Removed reduction=\"none\" from {fixed} scatter node(s) for TensorRT")
    print(f"Saved {out}  (K={k}, image {args.width}x{args.height}, layers {args.layers or 9})")


if __name__ == "__main__":
    main()
