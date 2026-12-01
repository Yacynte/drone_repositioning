#!/usr/bin/env bash
# Build TensorRT engines for SuperPoint + LightGlue ON THE JETSON.
#
# Engines are tied to the GPU and the TensorRT version, so build them on the Jetson
# that runs ImageMatcher, and rebuild after a JetPack/TensorRT upgrade. The ONNX
# files come from the PC:
#   python src_py/export_superpoint_static.py --width 640 --height 480 --keypoints 512
#   python src_py/export_lightglue_static.py  --width 640 --height 480 --keypoints 512
# and are copied to weights/ on the Jetson.
#
# Usage: scripts/build_trt_engines.sh [WIDTH HEIGHT KEYPOINTS [fp16|fp32]]
#        defaults: 640 480 512 fp16
# Output: weights/trt/superpoint.engine, weights/trt/lightglue.engine (picked up by
# src_py/matches_onnx.py), plus trtexec's latency summary for each model.
# Tip: run "sudo nvpmodel -m 0 && sudo jetson_clocks" first for full clocks.
set -euo pipefail

W=${1:-640}
H=${2:-480}
K=${3:-512}
PREC=${4:-fp16}

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WEIGHTS="$ROOT/weights"
OUT="$WEIGHTS/trt"
SP_ONNX="$WEIGHTS/superpoint_${W}x${H}_k${K}.onnx"
LG_ONNX="$WEIGHTS/lightglue_${W}x${H}_k${K}.onnx"

TRTEXEC=$(command -v trtexec || true)
[ -z "$TRTEXEC" ] && [ -x /usr/src/tensorrt/bin/trtexec ] && TRTEXEC=/usr/src/tensorrt/bin/trtexec
if [ -z "$TRTEXEC" ]; then
    echo "trtexec not found. It ships with JetPack under /usr/src/tensorrt/bin." >&2
    exit 1
fi
for f in "$SP_ONNX" "$LG_ONNX"; do
    [ -f "$f" ] || { echo "Missing $f - export it on the PC and copy it to weights/." >&2; exit 1; }
done

PREC_FLAGS=()
[ "$PREC" = "fp16" ] && PREC_FLAGS=(--fp16)
mkdir -p "$OUT"

build() {  # name onnx
    local name=$1 onnx=$2
    echo "=== Building $name ($PREC) from $(basename "$onnx") ==="
    "$TRTEXEC" --onnx="$onnx" \
        --saveEngine="$OUT/$name.engine" \
        "${PREC_FLAGS[@]}" \
        --timingCacheFile="$OUT/timing.cache" \
        --memPoolSize=workspace:2048M \
        --noDataTransfers --useSpinWait \
        2>&1 | tee "$OUT/$name.build.log" | grep -E "GPU Compute Time|Throughput|ERROR|Error|PASSED|FAILED" || true
    [ -f "$OUT/$name.engine" ] || { echo "Building $name failed, see $OUT/$name.build.log" >&2; exit 1; }
}

build superpoint "$SP_ONNX"
build lightglue "$LG_ONNX"

# Record what the engines were built from, matches_onnx.py checks the shapes itself.
printf "width=%s\nheight=%s\nkeypoints=%s\nprecision=%s\ntensorrt=%s\n" "$W" "$H" "$K" "$PREC" \
    "$(python3 -c 'import tensorrt; print(tensorrt.__version__)' 2>/dev/null || echo unknown)" > "$OUT/build_info.txt"
echo "Done: $OUT/superpoint.engine, $OUT/lightglue.engine"
