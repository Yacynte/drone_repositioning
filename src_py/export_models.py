"""Export SuperPoint + LightGlue to static ONNX on the PC, check them, optionally copy to the Jetson.

    python src_py/export_models.py                                  # 640x480, K=512
    python src_py/export_models.py --keypoints 256 --height 360     # faster variant
    python src_py/export_models.py --copy-to dronetrekkers@192.168.0.10:drone_repositioning/weights

Both models are exported with the same width/height/keypoints (they must match), then
loaded in ONNX Runtime and run once on a test image to check shapes and that matches come
out. With --copy-to they are sent with scp; then on the Jetson run
    scripts/build_trt_engines.sh <width> <height> <keypoints>
"""
import argparse
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent


def run(cmd):
    print(">", " ".join(str(c) for c in cmd), flush=True)
    env = {**__import__("os").environ, "PYTHONUTF8": "1", "PYTHONIOENCODING": "utf-8"}
    subprocess.run([str(c) for c in cmd], check=True, cwd=HERE, env=env)


def check(sp_path: Path, lg_path: Path, width: int, height: int, k: int, image: Path):
    import cv2
    import numpy as np
    import onnxruntime as ort

    sp = ort.InferenceSession(str(sp_path), providers=["CPUExecutionProvider"])
    lg = ort.InferenceSession(str(lg_path), providers=["CPUExecutionProvider"])
    img = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    img = cv2.resize(img, (width, height), interpolation=cv2.INTER_AREA).astype(np.float32)[None, None] / 255
    kpts, desc, scores = sp.run(["keypoints", "descriptors", "scores"], {"image": img})
    assert kpts.shape == (1, k, 2) and desc.shape == (1, k, 256) and scores.shape == (1, k), "bad SuperPoint shapes"
    # Matching the image with itself must give (almost) all real keypoints matched to themselves
    feed = dict(kpts0=kpts, desc0=desc, scores0=scores, kpts1=kpts, desc1=desc, scores1=scores)
    (m0,) = lg.run(["matches0"], feed)
    real = scores[0] > 0.0005
    self_matched = (m0[0][real] == np.arange(k)[real]).mean()
    print(f"check: {real.sum()}/{k} real keypoints, {self_matched * 100:.0f}% matched to themselves")
    if self_matched < 0.9:
        raise SystemExit("check failed: LightGlue doesn't match the image with itself")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--keypoints", type=int, default=512)
    p.add_argument("--layers", type=int, default=None, help="LightGlue layers to keep (default all 9)")
    p.add_argument("--out-dir", type=Path, default=REPO / "weights")
    p.add_argument("--check-image", type=Path, default=REPO / "target_lab1.jpg")
    p.add_argument("--copy-to", default=None, help="scp destination, e.g. user@192.168.0.10:drone_repositioning/weights")
    args = p.parse_args()

    tag = f"{args.width}x{args.height}_k{args.keypoints}"
    sp_path = args.out_dir / f"superpoint_{tag}.onnx"
    # The build script expects this name, so --layers changes the content, not the name
    lg_path = args.out_dir / f"lightglue_{tag}.onnx"
    size = ["--width", args.width, "--height", args.height, "--keypoints", args.keypoints]

    run([sys.executable, "export_superpoint_static.py", *size, "--output", sp_path])
    lg_extra = ["--layers", args.layers] if args.layers else []
    run([sys.executable, "export_lightglue_static.py", *size, *lg_extra, "--output", lg_path])
    check(sp_path, lg_path, args.width, args.height, args.keypoints, args.check_image)

    if args.copy_to:
        run(["scp", sp_path, lg_path, args.copy_to])
    print(f"\nDone. On the Jetson: scripts/build_trt_engines.sh {args.width} {args.height} {args.keypoints}")


if __name__ == "__main__":
    main()
