"""Export SuperPoint as a fully static ONNX graph for TensorRT.

Input:   image        [1, 1, H, W]  float32 in [0, 1]
Outputs: keypoints    [1, K, 2]     float32, (x, y) in SuperPoint pixels
         descriptors  [1, K, 256]   float32, L2-normalised
         scores       [1, K]        float32, 0 for slots without a real keypoint
(same names and order as the dynamic export_superpoint.py model)

Every shape is fixed, so TensorRT compiles the whole model, post-processing
included, into a single engine. Unlike export_superpoint.py there is no
NonZero/data-dependent output: the keypoint selection that matches_onnx.py
did in Python (_select_keypoints) runs inside the graph:

  * the image is split into rows x cols cells and each cell keeps its strongest
    K / (rows * cols) keypoints above the detection threshold;
  * the remaining slots go to the strongest keypoints anywhere.

This is done with elementwise ops plus one TopK (no scatter): a pixel is
"chosen" when it is at or above its cell's q-th best score, chosen pixels get
+2 (NMS scores are softmax probabilities < 1, so they always rank first), and
one global TopK(K) picks the result. If the image has fewer than K keypoints
above the threshold, the remaining slots have score 0. Use the scores, not the
slot index, to tell real keypoints from empty ones.

Run on the PC (needs torch + lightglue):
    python src_py/export_superpoint_static.py --height 480 --width 640 --keypoints 512
then build the engine on the Jetson with scripts/build_trt_engines.sh.
"""
import argparse
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

from export_superpoint import IndependentSuperPoint, simple_nms_onnx


class StaticSuperPoint(nn.Module):
    def __init__(self, height: int, width: int, num_keypoints: int, grid_rows: int = 4, grid_cols: int = 4,
                 detection_threshold: float = 0.0005, nms_radius: int = 4, remove_borders: int = 4):
        super().__init__()
        if height % 8 or width % 8:
            raise ValueError("height and width must be multiples of 8")
        if height % grid_rows or width % grid_cols:
            raise ValueError("height/width must be divisible by grid rows/cols")
        if num_keypoints % (grid_rows * grid_cols):
            raise ValueError("keypoints must be divisible by grid rows * cols")
        self.h, self.w, self.k = height, width, num_keypoints
        self.rows, self.cols = grid_rows, grid_cols
        self.per_cell = num_keypoints // (grid_rows * grid_cols)
        self.threshold = detection_threshold
        self.nms_radius = nms_radius

        self.sp = IndependentSuperPoint(max_num_keypoints=None, detection_threshold=detection_threshold,
                                        nms_radius=nms_radius, remove_borders=remove_borders)
        self.sp.load_lightglue_weights()

        # Constants baked into the graph: border mask and pixel coordinates, so no
        # integer div/mod is needed to turn TopK indices into (x, y).
        yy, xx = torch.meshgrid(torch.arange(height), torch.arange(width), indexing="ij")
        b = remove_borders
        border = (yy >= b) & (yy < height - b) & (xx >= b) & (xx < width - b)
        self.register_buffer("border", border[None].float(), persistent=False)
        coords = torch.stack([xx, yy], -1).reshape(-1, 2).float()  # (x, y) per flat index
        self.register_buffer("coords", coords, persistent=False)

    def forward(self, image):
        x = self.sp.backbone(image)

        # Detector head -> full-resolution score map [1, H, W]
        scores = F.softmax(self.sp.convPb(self.sp.relu(self.sp.convPa(x))), dim=1)[:, :-1]
        hc, wc = self.h // 8, self.w // 8
        scores = scores.permute(0, 2, 3, 1).reshape(1, hc, wc, 8, 8)
        scores = scores.permute(0, 1, 3, 2, 4).reshape(1, self.h, self.w)
        scores = simple_nms_onnx(scores, self.nms_radius) * self.border
        scores = torch.where(scores > self.threshold, scores, torch.zeros_like(scores))

        # Per-cell quota: q-th best score of every cell, as a threshold map
        ch, cw = self.h // self.rows, self.w // self.cols
        cells = scores.reshape(1, self.rows, ch, self.cols, cw).permute(0, 1, 3, 2, 4)
        cells = cells.reshape(1, self.rows, self.cols, ch * cw)
        kth = torch.topk(cells, self.per_cell, dim=-1).values[..., -1:]          # [1, R, C, 1]
        chosen = (cells >= kth) & (cells > 0)
        # +2 keeps chosen pixels clear of unchosen ones (< 1) even after FP16 rounding
        boosted = cells + 2.0 * chosen.float()
        boosted = boosted.reshape(1, self.rows, self.cols, ch, cw).permute(0, 1, 3, 2, 4)
        boosted = boosted.reshape(1, self.h * self.w)

        _, idx = torch.topk(boosted, self.k, dim=-1)                              # [1, K]
        # Read the scores from the map instead of subtracting the boost: in FP16,
        # (2 + 0.0006) - 2 rounds to 0 and a real keypoint would look like an empty slot
        kpt_scores = torch.gather(scores.reshape(1, self.h * self.w), 1, idx)
        keypoints = self.coords[idx[0]][None]                                     # [1, K, 2]

        # Descriptors only for the K selected keypoints
        desc_map = F.normalize(self.sp.convDb(self.sp.relu(self.sp.convDa(x))), p=2, dim=1)
        descriptors = sample_descriptors_static(keypoints, desc_map, 8)
        return keypoints, descriptors, kpt_scores


def sample_descriptors_static(keypoints, descriptors, s: int = 8):
    """LightGlue's sample_descriptors with fixed shapes: [1,K,2] + [1,C,Hc,Wc] -> [1,K,C]."""
    _, c, h, w = descriptors.shape
    kp = keypoints - s / 2 + 0.5
    kp = kp / torch.tensor([w * s - s / 2 - 0.5, h * s - s / 2 - 0.5], dtype=kp.dtype)
    grid = (kp * 2 - 1)[:, None]                                                   # [1, 1, K, 2]
    sampled = F.grid_sample(descriptors, grid, mode="bilinear", align_corners=True)  # [1, C, 1, K]
    sampled = F.normalize(sampled[:, :, 0], p=2, dim=1)
    return sampled.transpose(1, 2).contiguous()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--height", type=int, default=480, help="SuperPoint input height (frames are resized to it)")
    p.add_argument("--width", type=int, default=640, help="SuperPoint input width")
    p.add_argument("--keypoints", type=int, default=512, help="K, fixed number of keypoints (must match LightGlue)")
    p.add_argument("--grid", type=int, nargs=2, default=(4, 4), metavar=("ROWS", "COLS"))
    p.add_argument("--threshold", type=float, default=0.0005)
    p.add_argument("--output", type=Path, default=None)
    args = p.parse_args()
    out = args.output or Path(f"weights/superpoint_{args.width}x{args.height}_k{args.keypoints}.onnx")

    model = StaticSuperPoint(args.height, args.width, args.keypoints, *args.grid,
                             detection_threshold=args.threshold).eval()
    dummy = torch.rand(1, 1, args.height, args.width)
    out.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        torch.onnx.export(model, (dummy,), str(out), input_names=["image"],
                          output_names=["keypoints", "descriptors", "scores"],
                          opset_version=17, do_constant_folding=True, dynamo=False)
    print(f"Saved {out}  (image 1x1x{args.height}x{args.width}, K={args.keypoints})")


if __name__ == "__main__":
    main()
