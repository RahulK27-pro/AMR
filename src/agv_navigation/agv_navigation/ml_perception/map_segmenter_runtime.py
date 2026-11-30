"""Pure-NumPy runtime inference for the Tiny U-Net 4-class occupancy grid segmenter.

Classes:
  0: NON_TRAVERSABLE (occupied walls, obstacles, unknown frontier cells)
  1: CORRIDOR        (elongated hallways, warehouse aisles, narrow passages)
  2: DOORWAY         (pinch-point transitions between rooms/corridors)
  3: OPEN_ROOM       (wide rooms, lobbies, open warehouse bays)

Zero PyTorch dependency at runtime; uses vectorized im2col Conv2d via
``np.lib.stride_tricks.sliding_window_view`` and SciPy/OpenCV/pure-NumPy EDT.
"""

from __future__ import annotations

import os
from typing import Dict, Optional, Tuple

import numpy as np

try:
    from scipy.ndimage import distance_transform_edt as _scipy_edt
except ImportError:  # pragma: no cover
    _scipy_edt = None

try:
    import cv2 as _cv2  # type: ignore
except ImportError:  # pragma: no cover
    _cv2 = None

CLASS_NON_TRAVERSABLE = 0
CLASS_CORRIDOR = 1
CLASS_DOORWAY = 2
CLASS_OPEN_ROOM = 3

CLASS_NAMES = (
    "NON_TRAVERSABLE",
    "CORRIDOR",
    "DOORWAY",
    "OPEN_ROOM",
)

EXPECTED_WEIGHT_KEYS = (
    "enc1_1_w", "enc1_1_b",
    "enc1_2_w", "enc1_2_b",
    "enc2_1_w", "enc2_1_b",
    "enc2_2_w", "enc2_2_b",
    "bot_1_w", "bot_1_b",
    "bot_2_w", "bot_2_b",
    "dec2_1_w", "dec2_1_b",
    "dec1_1_w", "dec1_1_b",
    "head_w", "head_b",
)


def _edt_1d_sq(f: np.ndarray) -> np.ndarray:
    """Exact 1D squared Euclidean distance transform (Felzenszwalb & Huttenlocher)."""
    n = f.shape[0]
    v = np.zeros(n, dtype=np.int32)
    z = np.zeros(n + 1, dtype=np.float64)
    k = 0
    v[0] = 0
    z[0] = -np.inf
    z[1] = np.inf
    for q in range(1, n):
        fq = float(f[q])
        while True:
            r = int(v[k])
            s = ((fq + q * q) - (float(f[r]) + r * r)) / (2.0 * (q - r))
            if s <= z[k]:
                k -= 1
            else:
                break
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = np.inf
    out = np.empty(n, dtype=np.float64)
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d = q - int(v[k])
        out[q] = d * d + float(f[v[k]])
    return out


def compute_edt_px(free_mask: np.ndarray) -> np.ndarray:
    """Compute exact Euclidean distance (pixels) from each free cell to nearest non-free cell."""
    fg = np.asarray(free_mask, dtype=bool)
    if _scipy_edt is not None:
        return _scipy_edt(fg).astype(np.float32)
    if _cv2 is not None:
        return _cv2.distanceTransform(fg.astype(np.uint8), _cv2.DIST_L2, _cv2.DIST_MASK_PRECISE).astype(np.float32)

    h, w = fg.shape
    inf = float((h + w) ** 2 + 1)
    grid = np.where(fg, inf, 0.0)
    for y in range(h):
        grid[y, :] = _edt_1d_sq(grid[y, :])
    for x in range(w):
        grid[:, x] = _edt_1d_sq(grid[:, x])
    return np.sqrt(np.maximum(0.0, grid)).astype(np.float32)


def extract_map_features(img: np.ndarray, resolution: float = 0.05) -> np.ndarray:
    """Extract `(3, H, W)` float32 feature tensor from a 2D occupancy grid image.

    Channels:
      0: ``free_mask = (img > 250).astype(np.float32)``
      1: ``occ_mask  = (img < 100).astype(np.float32)``
      2: ``edt_norm  = np.clip((edt_px * resolution) / 2.5, 0.0, 1.0)``
    """
    arr = np.asarray(img)
    if arr.ndim != 2:
        raise ValueError(f"Expected 2D occupancy grid image (H, W), got shape {arr.shape}")
    free_bool = arr > 250
    free_mask = free_bool.astype(np.float32)
    occ_mask = (arr < 100).astype(np.float32)
    edt_px = compute_edt_px(free_bool)
    edt_norm = np.clip((edt_px * float(resolution)) / 2.5, 0.0, 1.0).astype(np.float32)
    return np.stack((free_mask, occ_mask, edt_norm), axis=0)


def _conv2d_im2col(x: np.ndarray, w: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Vectorized 2D convolution on `(C_in, H, W)` float32 tensor with `w (C_out, C_in, kH, kW)`."""
    c_out, c_in, kh, kw = w.shape
    _, h, w_dim = x.shape
    if kh == 1 and kw == 1:
        out = w.reshape(c_out, c_in) @ x.reshape(c_in, h * w_dim)
        return (out.reshape(c_out, h, w_dim) + b[:, None, None]).astype(np.float32, copy=False)

    pad_h = kh // 2
    pad_w = kw // 2
    x_pad = np.pad(x, ((0, 0), (pad_h, pad_h), (pad_w, pad_w)), mode="constant", constant_values=0.0)
    win = np.lib.stride_tricks.sliding_window_view(x_pad, (kh, kw), axis=(1, 2))
    cols = win.transpose(0, 3, 4, 1, 2).reshape(c_in * kh * kw, h * w_dim)
    out = w.reshape(c_out, c_in * kh * kw) @ cols
    return (out.reshape(c_out, h, w_dim) + b[:, None, None]).astype(np.float32, copy=False)


def _conv_relu(x: np.ndarray, w: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.maximum(0.0, _conv2d_im2col(x, w, b))


def _maxpool2x2(x: np.ndarray) -> np.ndarray:
    c, h, w = x.shape
    return x.reshape(c, h // 2, 2, w // 2, 2).max(axis=(2, 4))


def _bilinear_upsample_2x(x: np.ndarray) -> np.ndarray:
    """Exact 2x bilinear upsampling matching PyTorch `F.interpolate(..., scale_factor=2, mode='bilinear', align_corners=False)`."""
    c, h, w = x.shape
    out_h = np.empty((c, 2 * h, w), dtype=np.float32)
    out_h[:, 0, :] = x[:, 0, :]
    out_h[:, -1, :] = x[:, -1, :]
    if h > 1:
        out_h[:, 1:-1:2, :] = 0.75 * x[:, :-1, :] + 0.25 * x[:, 1:, :]
        out_h[:, 2:-1:2, :] = 0.25 * x[:, :-1, :] + 0.75 * x[:, 1:, :]

    out = np.empty((c, 2 * h, 2 * w), dtype=np.float32)
    out[:, :, 0] = out_h[:, :, 0]
    out[:, :, -1] = out_h[:, :, -1]
    if w > 1:
        out[:, :, 1:-1:2] = 0.75 * out_h[:, :, :-1] + 0.25 * out_h[:, :, 1:]
        out[:, :, 2:-1:2] = 0.25 * out_h[:, :, :-1] + 0.75 * out_h[:, :, 1:]
    return out


def _softmax_chw(logits: np.ndarray) -> np.ndarray:
    shifted = logits - np.max(logits, axis=0, keepdims=True)
    ex = np.exp(shifted)
    return (ex / np.sum(ex, axis=0, keepdims=True)).astype(np.float32)


def _pad_to_mult4(feats: np.ndarray) -> Tuple[np.ndarray, int, int]:
    """Zero-pad `(C, H, W)` bottom/right to multiples of 4; return `(padded, orig_h, orig_w)`."""
    _, h, w = feats.shape
    pad_h = (4 - (h % 4)) % 4
    pad_w = (4 - (w % 4)) % 4
    if pad_h == 0 and pad_w == 0:
        return feats, h, w
    padded = np.pad(feats, ((0, 0), (0, pad_h), (0, pad_w)), mode="constant", constant_values=0.0)
    return padded, h, w


class MapSegmenterRuntime:
    """Pure-NumPy Tiny U-Net inference engine for 2D occupancy grid segmentation.

    Falls back to a deterministic geometric/EDT heuristic when no `.npz` model
    weights are loaded.
    """

    def __init__(self, model_path: Optional[str] = None):
        self.loaded = False
        self.model_type = "heuristic"
        self.weights: Dict[str, np.ndarray] = {}
        self.class_names = CLASS_NAMES
        if model_path and os.path.exists(model_path):
            self.load(model_path)

    def load(self, model_path: str) -> None:
        data = np.load(model_path)
        missing = [k for k in EXPECTED_WEIGHT_KEYS if k not in data]
        if missing:
            raise KeyError(f"Missing TinyUNet weights in {model_path}: {missing}")
        self.weights = {
            k: np.ascontiguousarray(data[k], dtype=np.float32)
            for k in EXPECTED_WEIGHT_KEYS
        }
        if "class_names" in data:
            self.class_names = tuple(str(x) for x in data["class_names"].tolist())
        self.model_type = "tiny_unet"
        self.loaded = True

    def forward_logits(self, features: np.ndarray) -> np.ndarray:
        """Run Tiny U-Net forward pass on `(3, H, W)` float32 features -> `(4, H, W)` logits."""
        feats = np.asarray(features, dtype=np.float32)
        if feats.ndim != 3 or feats.shape[0] != 3:
            raise ValueError(f"Expected features shape (3, H, W), got {feats.shape}")
        if not self.loaded:
            raise RuntimeError("Weights not loaded; use predict() for automatic heuristic fallback.")

        x, orig_h, orig_w = _pad_to_mult4(feats)
        w = self.weights

        e1 = _conv_relu(x, w["enc1_1_w"], w["enc1_1_b"])
        e1 = _conv_relu(e1, w["enc1_2_w"], w["enc1_2_b"])

        e2 = _maxpool2x2(e1)
        e2 = _conv_relu(e2, w["enc2_1_w"], w["enc2_1_b"])
        e2 = _conv_relu(e2, w["enc2_2_w"], w["enc2_2_b"])

        b = _maxpool2x2(e2)
        b = _conv_relu(b, w["bot_1_w"], w["bot_1_b"])
        b = _conv_relu(b, w["bot_2_w"], w["bot_2_b"])

        d2 = np.concatenate((_bilinear_upsample_2x(b), e2), axis=0)
        d2 = _conv_relu(d2, w["dec2_1_w"], w["dec2_1_b"])

        d1 = np.concatenate((_bilinear_upsample_2x(d2), e1), axis=0)
        d1 = _conv_relu(d1, w["dec1_1_w"], w["dec1_1_b"])

        logits = _conv2d_im2col(d1, w["head_w"], w["head_b"])
        return logits[:, :orig_h, :orig_w]

    def predict_from_features(self, features: np.ndarray, resolution: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
        """Predict `(pred_mask uint8 (H,W), probs float32 (4,H,W))` from precomputed `(3, H, W)` features."""
        if not self.loaded:
            return self._heuristic_fallback(features, resolution=resolution)
        logits = self.forward_logits(features)
        probs = _softmax_chw(logits)
        pred_mask = np.argmax(probs, axis=0).astype(np.uint8)
        return pred_mask, probs

    def predict(self, img: np.ndarray, resolution: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
        """Predict semantic segmentation `(pred_mask uint8 (H,W), probs float32 (4,H,W))` for occupancy grid `img`."""
        feats = extract_map_features(img, resolution=resolution)
        return self.predict_from_features(feats, resolution=resolution)

    @staticmethod
    def _heuristic_fallback(features: np.ndarray, resolution: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
        """Deterministic EDT + pinch-point fallback when `.npz` weights are missing."""
        free = features[0] > 0.5
        edt_m = features[2] * 2.5
        h, w = free.shape
        probs = np.zeros((4, h, w), dtype=np.float32)

        # Detect narrow lateral spans (0.50m-1.35m) that expand along the perpendicular axis
        max_half = max(3, int(round(0.75 / max(1e-3, resolution))))
        k_perp = max(3, int(round(0.35 / max(1e-3, resolution))))
        door = np.zeros((h, w), dtype=bool)
        if h > 2 * k_perp and w > 2 * k_perp:
            # Horizontal wall / vertical passage check via rolling local width along X and Y
            span_x = np.zeros((h, w), dtype=np.float32)
            span_y = np.zeros((h, w), dtype=np.float32)
            for sign in (-1, 1):
                active_x = free.copy()
                active_y = free.copy()
                for s in range(1, max_half + 1):
                    sx = s * sign
                    if sx > 0:
                        nx = np.zeros_like(free)
                        nx[:, :-sx] = free[:, sx:]
                    else:
                        nx = np.zeros_like(free)
                        nx[:, -sx:] = free[:, : w + sx]
                    active_x &= nx
                    span_x[active_x] += resolution
                    sy = s * sign
                    if sy > 0:
                        ny = np.zeros_like(free)
                        ny[:-sy, :] = free[sy:, :]
                    else:
                        ny = np.zeros_like(free)
                        ny[-sy:, :] = free[: h + sy, :]
                    active_y &= ny
                    span_y[active_y] += resolution
            w_x = span_x + resolution
            w_y = span_y + resolution
            narrow_x = free & (w_x >= 0.45) & (w_x <= 1.35)
            door[k_perp:-k_perp, :] |= (
                narrow_x[k_perp:-k_perp, :]
                & free[:-2 * k_perp, :]
                & free[2 * k_perp:, :]
                & (w_x[:-2 * k_perp, :] >= w_x[k_perp:-k_perp, :] + 0.35)
                & (w_x[2 * k_perp:, :] >= w_x[k_perp:-k_perp, :] + 0.35)
            )
            narrow_y = free & (w_y >= 0.45) & (w_y <= 1.35)
            door[:, k_perp:-k_perp] |= (
                narrow_y[:, k_perp:-k_perp]
                & free[:, :-2 * k_perp]
                & free[:, 2 * k_perp:]
                & (w_y[:, :-2 * k_perp] >= w_y[:, k_perp:-k_perp] + 0.35)
                & (w_y[:, 2 * k_perp:] >= w_y[:, k_perp:-k_perp] + 0.35)
            )

        open_room = free & (~door) & (edt_m >= 0.85)
        corridor = free & (~door) & (~open_room)
        non_trav = ~free

        probs[CLASS_NON_TRAVERSABLE, non_trav] = 0.94
        probs[CLASS_CORRIDOR, non_trav] = 0.03
        probs[CLASS_DOORWAY, non_trav] = 0.015
        probs[CLASS_OPEN_ROOM, non_trav] = 0.015

        probs[CLASS_CORRIDOR, corridor] = 0.78
        probs[CLASS_OPEN_ROOM, corridor] = 0.14
        probs[CLASS_DOORWAY, corridor] = 0.05
        probs[CLASS_NON_TRAVERSABLE, corridor] = 0.03

        probs[CLASS_DOORWAY, door] = 0.76
        probs[CLASS_CORRIDOR, door] = 0.16
        probs[CLASS_OPEN_ROOM, door] = 0.05
        probs[CLASS_NON_TRAVERSABLE, door] = 0.03

        probs[CLASS_OPEN_ROOM, open_room] = 0.82
        probs[CLASS_CORRIDOR, open_room] = 0.12
        probs[CLASS_DOORWAY, open_room] = 0.03
        probs[CLASS_NON_TRAVERSABLE, open_room] = 0.03

        pred_mask = np.argmax(probs, axis=0).astype(np.uint8)
        return pred_mask, probs
