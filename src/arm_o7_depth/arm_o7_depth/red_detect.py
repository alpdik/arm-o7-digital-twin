"""Find a distinctly red object (the bronchoscope) in an RGB image + registered depth.

Red is judged by chroma, not HSV saturation: in the Xtion's dim, auto-exposed
image, dark pixels (a maroon shirt, skin in shadow) have saturation near 1 but
little absolute red excess. A pixel is red when

    r - max(g, b) > min_chroma   and   r > min_ratio * max(g, b)

The largest connected red blob wins; its depth is the median of the valid
registered depth inside it. Tuned on the lab scene of 2026-12-17: the scope gave
~2850 px at chroma > 70, a maroon shirt ~45 px.
"""

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
from scipy import ndimage


@dataclass
class RedParams:
    min_chroma: int = 70
    min_ratio: float = 2.0
    min_area_px: int = 60  # after downsampling
    downsample: int = 2
    min_depth_m: float = 0.35  # the Xtion reads nothing closer than ~0.4 m
    max_depth_m: float = 3.5


@dataclass
class RedBlob:
    u: float  # centroid column, full-resolution pixels
    v: float  # centroid row
    depth_m: Optional[float]  # median depth inside the blob, None if no valid depth
    area_px: int  # full-resolution pixel count (approx.)
    depth_fraction: float  # share of blob pixels with valid depth
    bbox: Tuple[int, int, int, int]  # u0, v0, u1, v1 full resolution


def red_mask(rgb: np.ndarray, params: RedParams) -> np.ndarray:
    pixels = rgb.astype(np.int16)
    r = pixels[..., 0]
    gb = np.maximum(pixels[..., 1], pixels[..., 2])
    return ((r - gb) > params.min_chroma) & (r * 10 > (params.min_ratio * 10) * gb)


def detect_red(rgb: np.ndarray, depth: Optional[np.ndarray], params: RedParams = RedParams()):
    """Returns (RedBlob or None, downsampled mask of the chosen blob or None)."""
    k = max(1, int(params.downsample))
    small = rgb[::k, ::k]
    mask = red_mask(small, params)
    labels, count = ndimage.label(mask)
    if count == 0:
        return None, None
    areas = ndimage.sum_labels(mask, labels, index=np.arange(1, count + 1))
    best = int(np.argmax(areas)) + 1
    area = int(areas[best - 1])
    if area < params.min_area_px:
        return None, None
    blob = labels == best
    rows, cols = np.nonzero(blob)
    depth_m = None
    fraction = 0.0
    if depth is not None:
        d = depth[::k, ::k][blob]
        valid = np.isfinite(d) & (d > params.min_depth_m) & (d < params.max_depth_m)
        fraction = float(valid.mean()) if d.size else 0.0
        if valid.any():
            depth_m = float(np.median(d[valid]))
    return RedBlob(
        u=float(cols.mean() * k + (k - 1) / 2.0),
        v=float(rows.mean() * k + (k - 1) / 2.0),
        depth_m=depth_m,
        area_px=area * k * k,
        depth_fraction=fraction,
        bbox=(int(cols.min() * k), int(rows.min() * k), int(cols.max() * k + k - 1), int(rows.max() * k + k - 1)),
    ), blob


def back_project(u: float, v: float, z: float, K) -> Tuple[float, float, float]:
    """Pixel + depth -> point in the optical frame (x right, y down, z forward)."""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


class LowPass:
    """Exponential smoothing that resets after a gap (re-acquired target)."""

    def __init__(self, alpha: float = 0.35, reset_after_sec: float = 0.5) -> None:
        self.alpha = alpha
        self.reset_after = reset_after_sec
        self.value: Optional[float] = None
        self.time: Optional[float] = None

    def update(self, x: float, t: float) -> float:
        if self.value is None or self.time is None or t - self.time > self.reset_after:
            self.value = x
        else:
            self.value += self.alpha * (x - self.value)
        self.time = t
        return self.value
