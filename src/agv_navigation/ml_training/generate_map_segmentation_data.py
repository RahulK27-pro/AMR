"""Procedural & real-PGM 4-class occupancy grid dataset generator for Model 1 (Tiny U-Net).

Generates ~1,600 diverse synthetic indoor occupancy grids (64x64 to 160x160 at 0.05 m/px)
with exact pixel-wise ground-truth labels:
  0: NON_TRAVERSABLE
  1: CORRIDOR
  2: DOORWAY
  3: OPEN_ROOM

Also ingests real SLAM/Gazebo `.pgm` maps from `maps/pgm/` and
`src/agv_description/maps/pgm/` (strictly holding out `hospital_map.pgm` and
`hardware_map.pgm` for final validation) and generates morphological pseudo-labels
for an 80/20 calibration split.

Pure-Python P5/P2 `.pgm` reader is used so `.venv_ml` needs no OpenCV (`cv2`).
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.ndimage import binary_dilation, convolve, distance_transform_edt, label, rotate
import yaml

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from agv_navigation.ml_perception.map_segmenter_runtime import (  # noqa: E402
    CLASS_CORRIDOR,
    CLASS_DOORWAY,
    CLASS_NAMES,
    CLASS_NON_TRAVERSABLE,
    CLASS_OPEN_ROOM,
)

HELD_OUT_REAL_MAPS = frozenset({"hospital_map.pgm", "hardware_map.pgm"})
VAL_REAL_MAPS = frozenset({"my_next_map.pgm", "my_room_map.pgm"})


def read_pgm(path: str) -> np.ndarray:
    """Pure-Python binary P5 / ASCII P2 `.pgm` reader returning uint8 `(H, W)` array."""
    with open(path, "rb") as f:
        data = f.read()

    n = len(data)
    idx = 0
    tokens: List[str] = []
    while len(tokens) < 4 and idx < n:
        b = data[idx : idx + 1]
        if b in b" \t\r\n":
            idx += 1
        elif b == b"#":
            nl = data.find(b"\n", idx)
            idx = n if nl == -1 else nl + 1
        else:
            start = idx
            while idx < n and data[idx : idx + 1] not in b" \t\r\n#":
                idx += 1
            tokens.append(data[start:idx].decode("ascii"))

    if len(tokens) < 4:
        raise ValueError(f"Malformed PGM header in {path}")
    magic = tokens[0]
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic not in ("P5", "P2"):
        raise ValueError(f"Unsupported PGM magic '{magic}' in {path}")

    if magic == "P5":
        # Exactly one whitespace byte separates maxval from raw pixel payload in P5
        if idx < n and data[idx : idx + 1] in b" \t\r\n":
            idx += 1
        if maxval <= 255:
            expected = width * height
            buf = data[idx : idx + expected]
            if len(buf) != expected:
                raise ValueError(f"Truncated P5 PGM in {path}: got {len(buf)} bytes, expected {expected}")
            return np.frombuffer(buf, dtype=np.uint8).reshape(height, width).copy()
        expected = width * height * 2
        buf = data[idx : idx + expected]
        if len(buf) != expected:
            raise ValueError(f"Truncated 16-bit P5 PGM in {path}")
        arr16 = np.frombuffer(buf, dtype=">u2").reshape(height, width)
        return np.clip(np.round(arr16 * (255.0 / maxval)), 0, 255).astype(np.uint8)

    vals = [int(tok) for tok in data[idx:].decode("ascii", errors="ignore").split()]
    if len(vals) < width * height:
        raise ValueError(f"Truncated P2 PGM in {path}")
    arr = np.asarray(vals[: width * height], dtype=np.float32).reshape(height, width)
    if maxval != 255 and maxval > 0:
        arr = np.round(arr * (255.0 / maxval))
    return np.clip(arr, 0, 255).astype(np.uint8)


def read_map_resolution(pgm_path: str, default: float = 0.05) -> float:
    """Resolve `resolution` from sibling `yaml/<stem>.yaml` if present."""
    stem = os.path.splitext(os.path.basename(pgm_path))[0]
    pgm_dir = os.path.dirname(pgm_path)
    candidates = [
        os.path.join(os.path.dirname(pgm_dir), "yaml", f"{stem}.yaml"),
        os.path.join(pgm_dir, f"{stem}.yaml"),
    ]
    for yp in candidates:
        if os.path.exists(yp):
            try:
                with open(yp, "r", encoding="utf-8") as f:
                    meta = yaml.safe_load(f) or {}
                if "resolution" in meta:
                    return float(meta["resolution"])
            except Exception:
                pass
    return default


def pseudo_label_occupancy_grid(img: np.ndarray, resolution: float = 0.05) -> np.ndarray:
    """Morphological 4-class pseudo-labeler for real SLAM/Gazebo occupancy grids.

    Uses pinch-point doorway width detection (0.45m-1.40m narrowings that expand
    on both perpendicular sides) and corridor vs open-room width/aspect analysis.
    """
    h, w = img.shape
    free = img > 250
    nbr = convolve(free.astype(np.int32), np.ones((3, 3), dtype=np.int32), mode="constant", cval=0)
    free_clean = free | (nbr >= 6)
    edt_m = distance_transform_edt(free_clean) * float(resolution)

    max_steps = max(4, int(round(3.0 / resolution)))

    def ray_dist(dy: int, dx: int) -> np.ndarray:
        dist = np.zeros((h, w), dtype=np.float32)
        active = free_clean.copy()
        step_len = float(np.hypot(dy, dx) * resolution)
        for s in range(1, max_steps + 1):
            sy, sx = s * dy, s * dx
            shifted = np.zeros((h, w), dtype=bool)
            y0 = max(0, -sy)
            y1 = h - max(0, sy)
            x0 = max(0, -sx)
            x1 = w - max(0, sx)
            if y1 > y0 and x1 > x0:
                shifted[y0:y1, x0:x1] = free_clean[y0 + sy : y1 + sy, x0 + sx : x1 + sx]
            still = active & shifted
            dist[still] = s * step_len
            active = still
            if not active.any():
                break
        return dist

    def shift_arr(arr: np.ndarray, dy: int, dx: int, fill: float = 0.0) -> np.ndarray:
        out = np.full_like(arr, fill)
        y0 = max(0, -dy)
        y1 = h - max(0, dy)
        x0 = max(0, -dx)
        x1 = w - max(0, dx)
        if y1 > y0 and x1 > x0:
            out[y0:y1, x0:x1] = arr[y0 + dy : y1 + dy, x0 + dx : x1 + dx]
        return out

    w_h = ray_dist(0, 1) + ray_dist(0, -1) + resolution
    w_v = ray_dist(1, 0) + ray_dist(-1, 0) + resolution
    diag_step = float(np.hypot(resolution, resolution))
    w_d1 = ray_dist(1, 1) + ray_dist(-1, -1) + diag_step
    w_d2 = ray_dist(1, -1) + ray_dist(-1, 1) + diag_step

    door = np.zeros((h, w), dtype=bool)
    k = max(4, int(round(0.40 / resolution)))
    for w_lat, (py, px) in ((w_h, (1, 0)), (w_v, (0, 1)), (w_d1, (1, -1)), (w_d2, (1, 1))):
        narrow = free_clean & (w_lat >= 0.45) & (w_lat <= 1.40)
        up_w = shift_arr(w_lat, -k * py, -k * px)
        dn_w = shift_arr(w_lat, k * py, k * px)
        up_free = shift_arr(free_clean.astype(np.float32), -k * py, -k * px) > 0.5
        dn_free = shift_arr(free_clean.astype(np.float32), k * py, k * px) > 0.5
        up1 = shift_arr(w_lat, -2 * py, -2 * px, 99.0)
        dn1 = shift_arr(w_lat, 2 * py, 2 * px, 99.0)
        is_min = (w_lat <= up1 + 0.12) & (w_lat <= dn1 + 0.12)
        door |= narrow & is_min & up_free & dn_free & (up_w >= w_lat + 0.45) & (dn_w >= w_lat + 0.45)

    lbl, n_door = label(door)
    for i in range(1, n_door + 1):
        if int((lbl == i).sum()) < 10:
            door[lbl == i] = False

    min_w = np.minimum(np.minimum(w_h, w_v), np.minimum(w_d1, w_d2))
    max_w = np.maximum(np.maximum(w_h, w_v), np.maximum(w_d1, w_d2))
    comp_lbl, comp_n = label(free_clean & (~door))
    open_room = np.zeros((h, w), dtype=bool)

    for i in range(1, comp_n + 1):
        m = comp_lbl == i
        cnt = int(m.sum())
        if cnt < 20:
            continue
        area_m2 = cnt * (resolution * resolution)
        max_e = float(edt_m[m].max())
        p90_min_w = float(np.percentile(min_w[m], 90))
        ys, xs = np.where(m)
        span_y = (int(ys.max()) - int(ys.min()) + 1) * resolution
        span_x = (int(xs.max()) - int(xs.min()) + 1) * resolution
        aspect = max(span_y, span_x) / max(0.2, min(span_y, span_x))

        if aspect >= 2.6 and p90_min_w <= 2.35 and area_m2 < 40.0:
            big_bay = m & (min_w >= 2.45)
            if int(big_bay.sum()) > 200:
                open_room |= binary_dilation(big_bay, iterations=max(2, int(round(0.6 / resolution)))) & m
        elif max_e >= 0.68 and p90_min_w >= 1.55:
            corridor_finger = m & (min_w <= 2.15) & (max_w >= 2.2 * np.maximum(min_w, 0.2))
            open_room |= m & (~corridor_finger)
        elif area_m2 >= 3.5 and max_e >= 0.55 and aspect < 2.2:
            open_room |= m

    mask = np.full((h, w), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
    mask[free] = CLASS_CORRIDOR
    mask[free & open_room] = CLASS_OPEN_ROOM
    mask[free & door] = CLASS_DOORWAY
    return mask


# ---------------------------------------------------------------------------
# Procedural occupancy grid generator (exact pixel-wise ground truth)
# ---------------------------------------------------------------------------

def _paint_rect(
    img: np.ndarray,
    mask: np.ndarray,
    y0: int,
    y1: int,
    x0: int,
    x1: int,
    img_val: int,
    cls_val: int,
) -> None:
    h, w = img.shape
    ya, yb = max(0, y0), min(h, y1)
    xa, xb = max(0, x0), min(w, x1)
    if yb > ya and xb > xa:
        img[ya:yb, xa:xb] = img_val
        mask[ya:yb, xa:xb] = cls_val


def _punch_horizontal_wall_door(
    img: np.ndarray,
    mask: np.ndarray,
    wall_y0: int,
    wall_y1: int,
    door_x0: int,
    door_x1: int,
    pad_depth: int = 2,
) -> None:
    """Punch a vertical-passage doorway through a horizontal wall."""
    _paint_rect(img, mask, wall_y0 - pad_depth, wall_y1 + pad_depth, door_x0, door_x1, 254, CLASS_DOORWAY)


def _punch_vertical_wall_door(
    img: np.ndarray,
    mask: np.ndarray,
    door_y0: int,
    door_y1: int,
    wall_x0: int,
    wall_x1: int,
    pad_depth: int = 2,
) -> None:
    """Punch a horizontal-passage doorway through a vertical wall."""
    _paint_rect(img, mask, door_y0, door_y1, wall_x0 - pad_depth, wall_x1 + pad_depth, 254, CLASS_DOORWAY)


def _add_clutter_boxes(
    img: np.ndarray,
    mask: np.ndarray,
    rng: np.random.Generator,
    y0: int,
    y1: int,
    x0: int,
    x1: int,
    n_boxes: int,
    min_sz: int = 4,
    max_sz: int = 12,
    margin: int = 5,
) -> None:
    """Place furniture/pallet clutter boxes inside a region without blocking doorways."""
    ry0, ry1 = y0 + margin, y1 - margin
    rx0, rx1 = x0 + margin, x1 - margin
    if ry1 - ry0 < min_sz + 2 or rx1 - rx0 < min_sz + 2:
        return
    for _ in range(n_boxes):
        bh = int(rng.integers(min_sz, min(max_sz, ry1 - ry0) + 1))
        bw = int(rng.integers(min_sz, min(max_sz, rx1 - rx0) + 1))
        by = int(rng.integers(ry0, ry1 - bh + 1))
        bx = int(rng.integers(rx0, rx1 - bw + 1))
        # Avoid blocking any doorway neighborhood
        check = mask[max(0, by - 4) : min(mask.shape[0], by + bh + 4),
                     max(0, bx - 4) : min(mask.shape[1], bx + bw + 4)]
        if np.any(check == CLASS_DOORWAY):
            continue
        _paint_rect(img, mask, by, by + bh, bx, bx + bw, 0, CLASS_NON_TRAVERSABLE)


def _apply_slam_noise(
    img: np.ndarray,
    mask: np.ndarray,
    rng: np.random.Generator,
    allow_frontier_cut: bool = True,
) -> Tuple[np.ndarray, np.ndarray]:
    """Add realistic SLAM artifacts: 205 unknown frontier borders, wall jitter, and 1-px speckle."""
    h, w = img.shape
    out_img = img.copy()
    out_mask = mask.copy()

    # Ensure unreachable / exterior outside walls stays 205 unknown
    occ = out_img < 100
    free = out_img > 250
    if allow_frontier_cut and rng.random() < 0.70:
        # Random frontier cut / unmapped pocket on a side or corner
        n_cuts = int(rng.integers(1, 3))
        for _ in range(n_cuts):
            side = int(rng.integers(0, 4))
            depth = int(rng.integers(4, max(6, min(h, w) // 5)))
            if side == 0:
                out_img[:depth, :] = 205
            elif side == 1:
                out_img[h - depth :, :] = 205
            elif side == 2:
                out_img[:, :depth] = 205
            else:
                out_img[:, w - depth :] = 205

    # Mild wall-edge jitter (1-px random nibbling/thickening along occupied borders)
    if rng.random() < 0.85:
        occ_dil = binary_dilation(out_img < 100, iterations=1)
        border = occ_dil & (out_img > 250)
        jitter_occ = border & (rng.random((h, w)) < float(rng.uniform(0.03, 0.10)))
        out_img[jitter_occ] = 0

        # Occasional 1-px SLAM gap on wall borders (keep outer boundary safe)
        inner_wall = (out_img < 100) & (binary_dilation(out_img > 250, iterations=1))
        erode_wall = inner_wall & (rng.random((h, w)) < float(rng.uniform(0.01, 0.04)))
        # Turn eroded pixel to unknown 205 rather than free so we don't punch fake doors
        out_img[erode_wall] = 205

    # 1-px speckle in free space (isolated occupied hits & unknown dropouts)
    free_now = out_img > 250
    speckle_occ = free_now & (rng.random((h, w)) < float(rng.uniform(0.001, 0.006)))
    speckle_unk = free_now & (rng.random((h, w)) < float(rng.uniform(0.002, 0.012)))
    out_img[speckle_occ] = 0
    out_img[speckle_unk] = 205

    # Ground-truth invariant: every non-free pixel (<= 250) is NON_TRAVERSABLE (0)
    out_mask[out_img <= 250] = CLASS_NON_TRAVERSABLE
    return out_img, out_mask


def _gen_hospital_wing(rng: np.random.Generator, h: int, w: int) -> Tuple[np.ndarray, np.ndarray]:
    """Multi-room hospital/office wing with central corridor, rooms, doorways, and furniture."""
    img = np.full((h, w), 205, dtype=np.uint8)
    mask = np.full((h, w), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
    wt = int(rng.integers(2, 5))  # wall thickness
    margin = int(rng.integers(4, 10))
    iy0, iy1 = margin, h - margin
    ix0, ix1 = margin, w - margin

    # Outer perimeter wall
    _paint_rect(img, mask, iy0, iy1, ix0, ix1, 0, CLASS_NON_TRAVERSABLE)

    # Central corridor width: 0.90m - 2.10m (18 - 42 px), capped to leave room for wings
    span_y = iy1 - iy0
    max_cw = max(19, min(43, span_y - 2 * wt - 36))
    corr_w = int(rng.integers(18, max_cw))
    wing_min = max(14, min(22, (span_y - 2 * wt - corr_w) // 2))
    cy_lo = iy0 + wt + wing_min
    cy_hi = iy1 - wt - corr_w - wing_min
    cy = cy_lo if cy_hi <= cy_lo else int(rng.integers(cy_lo, cy_hi + 1))
    # Carve central corridor
    _paint_rect(img, mask, cy, cy + corr_w, ix0 + wt, ix1 - wt, 254, CLASS_CORRIDOR)

    # Top and bottom wings subdivided into rooms
    for wing_y0, wing_y1, wall_y0, wall_y1 in (
        (iy0 + wt, cy - wt, cy - wt, cy),
        (cy + corr_w + wt, iy1 - wt, cy + corr_w, cy + corr_w + wt),
    ):
        if wing_y1 - wing_y0 < 18:
            continue
        # Corridor wall
        _paint_rect(img, mask, wall_y0, wall_y1, ix0 + wt, ix1 - wt, 0, CLASS_NON_TRAVERSABLE)
        # Partition rooms horizontally
        cur_x = ix0 + wt
        room_bounds: List[Tuple[int, int]] = []
        while cur_x < ix1 - wt - 18:
            rw = int(rng.integers(28, min(68, max(30, ix1 - wt - cur_x))))
            if (ix1 - wt) - (cur_x + rw) < 22:
                rw = (ix1 - wt) - cur_x
            rx1 = cur_x + rw
            room_cls = CLASS_OPEN_ROOM if min(rw, wing_y1 - wing_y0) >= 24 else CLASS_CORRIDOR
            _paint_rect(img, mask, wing_y0, wing_y1, cur_x, rx1, 254, room_cls)
            room_bounds.append((cur_x, rx1))
            if rx1 < ix1 - wt:
                _paint_rect(img, mask, wing_y0, wing_y1, rx1, rx1 + wt, 0, CLASS_NON_TRAVERSABLE)
            cur_x = rx1 + wt

        # Punch doorways (0.65m - 1.35m => 13 - 27 px) from each room into central corridor
        for rx0, rx1 in room_bounds:
            rw = rx1 - rx0
            if rw < 16:
                continue
            dw = int(rng.integers(13, min(28, rw - 4)))
            dx0 = int(rng.integers(rx0 + 2, rx1 - dw - 1))
            _punch_horizontal_wall_door(img, mask, wall_y0, wall_y1, dx0, dx0 + dw, pad_depth=2)
            _add_clutter_boxes(img, mask, rng, wing_y0, wing_y1, rx0, rx1, int(rng.integers(0, 3)))

        # Occasional room-to-room doorway
        for idx in range(len(room_bounds) - 1):
            if rng.random() < 0.35 and (wing_y1 - wing_y0) >= 20:
                wx0 = room_bounds[idx][1]
                dw = int(rng.integers(13, min(25, wing_y1 - wing_y0 - 4)))
                dy0 = int(rng.integers(wing_y0 + 2, wing_y1 - dw - 1))
                _punch_vertical_wall_door(img, mask, dy0, dy0 + dw, wx0, wx0 + wt, pad_depth=2)

    # Occasional cart/pillar inside wider corridor
    if corr_w >= 26 and rng.random() < 0.4:
        _add_clutter_boxes(img, mask, rng, cy, cy + corr_w, ix0 + wt, ix1 - wt, 1, min_sz=4, max_sz=7, margin=6)

    if rng.random() < 0.5:
        img = np.ascontiguousarray(img.T)
        mask = np.ascontiguousarray(mask.T)
    return _apply_slam_noise(img, mask, rng)


def _gen_lt_corridor(rng: np.random.Generator, h: int, w: int) -> Tuple[np.ndarray, np.ndarray]:
    """L-shaped, T-shaped, or cross-shaped corridors with flanking rooms and doorways."""
    img = np.full((h, w), 205, dtype=np.uint8)
    mask = np.full((h, w), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
    wt = int(rng.integers(2, 5))
    margin = int(rng.integers(4, 9))
    iy0, iy1 = margin, h - margin
    ix0, ix1 = margin, w - margin

    # Fill interior with rooms first, then carve corridor spine + walls
    _paint_rect(img, mask, iy0, iy1, ix0, ix1, 0, CLASS_NON_TRAVERSABLE)
    _paint_rect(img, mask, iy0 + wt, iy1 - wt, ix0 + wt, ix1 - wt, 254, CLASS_OPEN_ROOM)

    cw_h = int(rng.integers(18, min(36, max(19, (iy1 - iy0) // 3))))
    cw_v = int(rng.integers(18, min(36, max(19, (ix1 - ix0) // 3))))
    cy_lo = iy0 + wt + 14
    cy_hi = iy1 - wt - cw_h - 14
    cy = cy_lo if cy_hi <= cy_lo else int(rng.integers(cy_lo, cy_hi + 1))
    cx_lo = ix0 + wt + 14
    cx_hi = ix1 - wt - cw_v - 14
    cx = cx_lo if cx_hi <= cx_lo else int(rng.integers(cx_lo, cx_hi + 1))

    variant = int(rng.integers(0, 3))  # 0=L, 1=T, 2=Cross
    if variant == 0:
        # L-corridor: horizontal arm from left to cx+cw_v, vertical arm from cy to bottom
        hx0, hx1 = ix0 + wt, cx + cw_v
        vy0, vy1 = cy, iy1 - wt
    elif variant == 1:
        # T-corridor: full horizontal + bottom vertical
        hx0, hx1 = ix0 + wt, ix1 - wt
        vy0, vy1 = cy, iy1 - wt
    else:
        # Cross corridor
        hx0, hx1 = ix0 + wt, ix1 - wt
        vy0, vy1 = iy0 + wt, iy1 - wt

    # Walls around corridor arms
    _paint_rect(img, mask, cy - wt, cy + cw_h + wt, max(ix0 + wt, hx0 - wt), min(ix1 - wt, hx1 + wt), 0, CLASS_NON_TRAVERSABLE)
    _paint_rect(img, mask, max(iy0 + wt, vy0 - wt), min(iy1 - wt, vy1 + wt), cx - wt, cx + cw_v + wt, 0, CLASS_NON_TRAVERSABLE)
    # Carve free corridor
    _paint_rect(img, mask, cy, cy + cw_h, hx0, hx1, 254, CLASS_CORRIDOR)
    _paint_rect(img, mask, vy0, vy1, cx, cx + cw_v, 254, CLASS_CORRIDOR)

    # Punch 2-5 doorways connecting rooms to corridor arms
    # Along horizontal corridor top/bottom walls
    for wall_y0, wall_y1 in ((cy - wt, cy), (cy + cw_h, cy + cw_h + wt)):
        if wall_y0 <= iy0 + wt + 10 or wall_y1 >= iy1 - wt - 10:
            continue
        if hx1 - hx0 >= 22:
            dw = int(rng.integers(13, min(26, hx1 - hx0 - 4)))
            dx0 = int(rng.integers(hx0 + 2, hx1 - dw - 1))
            # Avoid overlapping vertical corridor junction
            if not (dx0 < cx + cw_v and dx0 + dw > cx):
                _punch_horizontal_wall_door(img, mask, wall_y0, wall_y1, dx0, dx0 + dw, pad_depth=2)

    # Along vertical corridor left/right walls
    for wall_x0, wall_x1 in ((cx - wt, cx), (cx + cw_v, cx + cw_v + wt)):
        if wall_x0 <= ix0 + wt + 10 or wall_x1 >= ix1 - wt - 10:
            continue
        if vy1 - vy0 >= 22:
            dw = int(rng.integers(13, min(26, vy1 - vy0 - 4)))
            dy0 = int(rng.integers(vy0 + 2, vy1 - dw - 1))
            if not (dy0 < cy + cw_h and dy0 + dw > cy):
                _punch_vertical_wall_door(img, mask, dy0, dy0 + dw, wall_x0, wall_x1, pad_depth=2)

    # Add clutter in outer room quadrants
    _add_clutter_boxes(img, mask, rng, iy0 + wt, cy - wt, ix0 + wt, cx - wt, int(rng.integers(1, 3)))
    _add_clutter_boxes(img, mask, rng, iy0 + wt, cy - wt, cx + cw_v + wt, ix1 - wt, int(rng.integers(1, 3)))
    _add_clutter_boxes(img, mask, rng, cy + cw_h + wt, iy1 - wt, ix0 + wt, cx - wt, int(rng.integers(0, 3)))
    _add_clutter_boxes(img, mask, rng, cy + cw_h + wt, iy1 - wt, cx + cw_v + wt, ix1 - wt, int(rng.integers(0, 3)))

    # Random flip for orientation diversity
    if rng.random() < 0.5:
        img = np.fliplr(img)
        mask = np.fliplr(mask)
    if rng.random() < 0.5:
        img = np.flipud(img)
        mask = np.flipud(mask)
    return _apply_slam_noise(img, mask, rng)


def _gen_warehouse_bay(rng: np.random.Generator, h: int, w: int) -> Tuple[np.ndarray, np.ndarray]:
    """Warehouse with open loading bay (with pallet clutter) + parallel aisles + doorways."""
    img = np.full((h, w), 205, dtype=np.uint8)
    mask = np.full((h, w), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
    wt = int(rng.integers(2, 4))
    margin = int(rng.integers(4, 8))
    iy0, iy1 = margin, h - margin
    ix0, ix1 = margin, w - margin

    _paint_rect(img, mask, iy0, iy1, ix0, ix1, 0, CLASS_NON_TRAVERSABLE)
    split_x = int(rng.integers(ix0 + (ix1 - ix0) // 3, ix0 + (2 * (ix1 - ix0)) // 3))

    # Left side: open loading bay
    _paint_rect(img, mask, iy0 + wt, iy1 - wt, ix0 + wt, split_x, 254, CLASS_OPEN_ROOM)
    # Right side: dividing wall + parallel warehouse aisles (corridors)
    _paint_rect(img, mask, iy0 + wt, iy1 - wt, split_x, split_x + wt, 0, CLASS_NON_TRAVERSABLE)
    aisle_zone_x0 = split_x + wt
    aisle_zone_x1 = ix1 - wt

    # Carve a cross-aisle along the dividing wall (optional) or direct aisles
    cur_y = iy0 + wt
    aisle_w = int(rng.integers(16, 30))
    rack_h = int(rng.integers(6, 12))
    while cur_y + aisle_w <= iy1 - wt:
        ay1 = min(iy1 - wt, cur_y + aisle_w)
        if ay1 - cur_y >= 12:
            _paint_rect(img, mask, cur_y, ay1, aisle_zone_x0, aisle_zone_x1, 254, CLASS_CORRIDOR)
            # Punch doorway through dividing wall into this aisle
            dw = min(ay1 - cur_y, int(rng.integers(13, 25)))
            dy0 = int(rng.integers(cur_y, max(cur_y + 1, ay1 - dw + 1)))
            _punch_vertical_wall_door(img, mask, dy0, dy0 + dw, split_x, split_x + wt, pad_depth=2)
        cur_y = ay1 + rack_h

    # Add pallet boxes inside the open loading bay
    _add_clutter_boxes(
        img, mask, rng, iy0 + wt, iy1 - wt, ix0 + wt, split_x,
        n_boxes=int(rng.integers(2, 6)), min_sz=5, max_sz=14, margin=6,
    )

    if rng.random() < 0.5:
        img = np.fliplr(img)
        mask = np.fliplr(mask)
    if rng.random() < 0.5:
        img = np.ascontiguousarray(img.T)
        mask = np.ascontiguousarray(mask.T)
    return _apply_slam_noise(img, mask, rng)


def _gen_multi_room_suite(rng: np.random.Generator, h: int, w: int) -> Tuple[np.ndarray, np.ndarray]:
    """Grid of interconnected rooms with doorways, narrow connector stubs, and optional slight rotation."""
    img = np.full((h, w), 205, dtype=np.uint8)
    mask = np.full((h, w), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
    wt = int(rng.integers(2, 5))
    margin = int(rng.integers(5, 10))
    iy0, iy1 = margin, h - margin
    ix0, ix1 = margin, w - margin

    _paint_rect(img, mask, iy0, iy1, ix0, ix1, 0, CLASS_NON_TRAVERSABLE)
    n_rows = 2 if (iy1 - iy0) >= 64 else 1
    n_cols = 2 if (ix1 - ix0) >= 64 else 1
    if (ix1 - ix0) >= 115 and rng.random() < 0.5:
        n_cols = 3

    ys = np.linspace(iy0 + wt, iy1 - wt, n_rows + 1, dtype=int)
    xs = np.linspace(ix0 + wt, ix1 - wt, n_cols + 1, dtype=int)

    for r in range(n_rows):
        for c in range(n_cols):
            ry0 = ys[r] + (wt if r > 0 else 0)
            ry1 = ys[r + 1]
            rx0 = xs[c] + (wt if c > 0 else 0)
            rx1 = xs[c + 1]
            if ry1 - ry0 < 12 or rx1 - rx0 < 12:
                continue
            cls = CLASS_OPEN_ROOM if min(ry1 - ry0, rx1 - rx0) >= 24 else CLASS_CORRIDOR
            _paint_rect(img, mask, ry0, ry1, rx0, rx1, 254, cls)
            _add_clutter_boxes(img, mask, rng, ry0, ry1, rx0, rx1, int(rng.integers(0, 3)), margin=5)

    # Connect horizontal neighbors
    for r in range(n_rows):
        ry0 = ys[r] + (wt if r > 0 else 0)
        ry1 = ys[r + 1]
        for c in range(n_cols - 1):
            wx0, wx1 = xs[c + 1], xs[c + 1] + wt
            if ry1 - ry0 >= 18:
                dw = int(rng.integers(13, min(26, ry1 - ry0 - 3)))
                dy0 = int(rng.integers(ry0 + 2, ry1 - dw - 1))
                _punch_vertical_wall_door(img, mask, dy0, dy0 + dw, wx0, wx1, pad_depth=2)

    # Connect vertical neighbors
    for r in range(n_rows - 1):
        wy0, wy1 = ys[r + 1], ys[r + 1] + wt
        for c in range(n_cols):
            rx0 = xs[c] + (wt if c > 0 else 0)
            rx1 = xs[c + 1]
            if rx1 - rx0 >= 18 and (r == 0 or rng.random() < 0.7):
                dw = int(rng.integers(13, min(26, rx1 - rx0 - 3)))
                dx0 = int(rng.integers(rx0 + 2, rx1 - dw - 1))
                _punch_horizontal_wall_door(img, mask, wy0, wy1, dx0, dx0 + dw, pad_depth=2)

    # Apply mild rotation (-18..+18 deg) to 40% of suites to match rotated SLAM maps
    if rng.random() < 0.40:
        angle = float(rng.uniform(-18.0, 18.0))
        img = rotate(img, angle=angle, reshape=False, order=0, mode="constant", cval=205)
        mask = rotate(mask, angle=angle, reshape=False, order=0, mode="constant", cval=CLASS_NON_TRAVERSABLE)

    return _apply_slam_noise(img, mask, rng)


def _gen_partial_slam_room(rng: np.random.Generator, h: int, w: int) -> Tuple[np.ndarray, np.ndarray]:
    """Smaller partial SLAM scan with irregular frontiers, tilted walls, and a corridor+doorway stub."""
    img = np.full((h, w), 205, dtype=np.uint8)
    mask = np.full((h, w), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
    wt = int(rng.integers(2, 4))
    margin = int(rng.integers(6, 12))
    iy0, iy1 = margin, h - margin
    ix0, ix1 = margin, w - margin

    _paint_rect(img, mask, iy0, iy1, ix0, ix1, 0, CLASS_NON_TRAVERSABLE)
    split = int(rng.integers(ix0 + (ix1 - ix0) // 3, ix0 + (2 * (ix1 - ix0)) // 3))

    # Main open room + narrower corridor/alcove separated by wall with doorway
    _paint_rect(img, mask, iy0 + wt, iy1 - wt, ix0 + wt, split, 254, CLASS_OPEN_ROOM)
    corr_h = min(iy1 - iy0 - 2 * wt, int(rng.integers(16, 30)))
    cy0 = int(rng.integers(iy0 + wt, max(iy0 + wt + 1, iy1 - wt - corr_h + 1)))
    _paint_rect(img, mask, cy0, cy0 + corr_h, split + wt, ix1 - wt, 254, CLASS_CORRIDOR)

    dw = min(corr_h - 2, int(rng.integers(13, 24)))
    dy0 = int(rng.integers(cy0 + 1, max(cy0 + 2, cy0 + corr_h - dw)))
    _punch_vertical_wall_door(img, mask, dy0, dy0 + dw, split, split + wt, pad_depth=2)
    _add_clutter_boxes(img, mask, rng, iy0 + wt, iy1 - wt, ix0 + wt, split, int(rng.integers(1, 3)), min_sz=3, max_sz=9)

    angle = float(rng.uniform(-25.0, 25.0))
    img = rotate(img, angle=angle, reshape=False, order=0, mode="constant", cval=205)
    mask = rotate(mask, angle=angle, reshape=False, order=0, mode="constant", cval=CLASS_NON_TRAVERSABLE)

    # Carve diagonal/irregular 205 frontier on outer edge
    if rng.random() < 0.8:
        yy, xx = np.ogrid[:h, :w]
        slope = float(rng.uniform(-0.8, 0.8))
        thresh = float(rng.uniform(0.65, 0.90)) * h
        if rng.random() < 0.5:
            frontier = (yy + slope * (xx - w * 0.5)) > thresh
        else:
            frontier = (yy + slope * (xx - w * 0.5)) < (h - thresh)
        img[frontier] = 205
        mask[frontier] = CLASS_NON_TRAVERSABLE

    return _apply_slam_noise(img, mask, rng, allow_frontier_cut=False)


def fit_to_patch(
    img: np.ndarray,
    mask: np.ndarray,
    rng: np.random.Generator,
    patch_size: int = 128,
) -> Tuple[np.ndarray, np.ndarray]:
    """Pad smaller maps with 205/0 or crop larger maps to `(patch_size, patch_size)`."""
    h, w = img.shape
    out_img = np.full((patch_size, patch_size), 205, dtype=np.uint8)
    out_mask = np.full((patch_size, patch_size), CLASS_NON_TRAVERSABLE, dtype=np.uint8)

    # Crop if larger than patch_size, biased toward doorway pixels when present
    if h > patch_size or w > patch_size:
        door_ys, door_xs = np.where(mask == CLASS_DOORWAY)
        if len(door_ys) > 0 and rng.random() < 0.80:
            pick = int(rng.integers(0, len(door_ys)))
            cy, cx = int(door_ys[pick]), int(door_xs[pick])
            y0 = int(np.clip(cy - patch_size // 2 + int(rng.integers(-20, 21)), 0, max(0, h - patch_size)))
            x0 = int(np.clip(cx - patch_size // 2 + int(rng.integers(-20, 21)), 0, max(0, w - patch_size)))
        else:
            y0 = int(rng.integers(0, max(1, h - patch_size + 1)))
            x0 = int(rng.integers(0, max(1, w - patch_size + 1)))
        ch = min(h, patch_size)
        cw = min(w, patch_size)
        sub_img = img[y0 : y0 + ch, x0 : x0 + cw]
        sub_mask = mask[y0 : y0 + ch, x0 : x0 + cw]
    else:
        sub_img = img
        sub_mask = mask

    sh, sw = sub_img.shape
    py = int(rng.integers(0, max(1, patch_size - sh + 1)))
    px = int(rng.integers(0, max(1, patch_size - sw + 1)))
    out_img[py : py + sh, px : px + sw] = sub_img
    out_mask[py : py + sh, px : px + sw] = sub_mask
    return out_img, out_mask


def discover_real_pgms(ws_root: str) -> List[str]:
    """Discover all `.pgm` map files in `maps/pgm/` and `src/agv_description/maps/pgm/`."""
    dirs = [
        os.path.join(ws_root, "maps", "pgm"),
        os.path.join(ws_root, "src", "agv_description", "maps", "pgm"),
    ]
    paths: List[str] = []
    for d in dirs:
        paths.extend(sorted(glob.glob(os.path.join(d, "*.pgm"))))
    return paths


def _tile_large_real_map(
    img: np.ndarray,
    mask: np.ndarray,
    patch_size: int = 128,
    stride: int = 64,
) -> List[Tuple[np.ndarray, np.ndarray, bool]]:
    """Extract overlapping `(patch_size, patch_size)` tiles with spatial train/val split."""
    h, w = img.shape
    ys = sorted(set(list(range(0, max(1, h - patch_size + 1), stride)) + [max(0, h - patch_size)]))
    xs = sorted(set(list(range(0, max(1, w - patch_size + 1), stride)) + [max(0, w - patch_size)]))
    tiles: List[Tuple[np.ndarray, np.ndarray, bool]] = []
    for y0 in ys:
        for x0 in xs:
            sub_img = img[y0 : y0 + patch_size, x0 : x0 + patch_size]
            sub_mask = mask[y0 : y0 + patch_size, x0 : x0 + patch_size]
            if float((sub_img > 250).mean()) < 0.08:
                continue
            # Spatially hold out right-bottom quadrant (~20-25% of tiles) for real val calibration
            is_val_tile = (y0 >= (h - patch_size) // 2) and (x0 >= (w - patch_size) // 2)
            tiles.append((sub_img, sub_mask, is_val_tile))
    return tiles


def generate_dataset(
    out_path: str,
    num_synthetic: int = 1600,
    patch_size: int = 128,
    seed: int = 42,
    ws_root: Optional[str] = None,
) -> Dict[str, object]:
    """Generate procedural + real-PGM calibration dataset and save `.npz`."""
    if ws_root is None:
        ws_root = os.path.abspath(os.path.join(PKG_ROOT, "..", ".."))

    rng = np.random.default_rng(seed)
    generators = (
        ("hospital_wing", _gen_hospital_wing),
        ("lt_corridor", _gen_lt_corridor),
        ("warehouse_bay", _gen_warehouse_bay),
        ("multi_room_suite", _gen_multi_room_suite),
        ("partial_slam_room", _gen_partial_slam_room),
    )

    imgs: List[np.ndarray] = []
    masks: List[np.ndarray] = []
    resolutions: List[float] = []
    is_real: List[bool] = []
    is_val: List[bool] = []
    map_names: List[str] = []

    val_map_indices = set(rng.choice(num_synthetic, size=int(round(0.20 * num_synthetic)), replace=False).tolist())

    for i in range(num_synthetic):
        arch_name, gen_fn = generators[i % len(generators)]
        if arch_name == "partial_slam_room":
            h = int(rng.integers(64, 113))
            w = int(rng.integers(64, 113))
        else:
            h = int(rng.integers(76, 161))
            w = int(rng.integers(76, 161))
        raw_img, raw_mask = gen_fn(rng, h, w)
        p_img, p_mask = fit_to_patch(raw_img, raw_mask, rng, patch_size=patch_size)
        imgs.append(p_img)
        masks.append(p_mask)
        resolutions.append(0.05)
        is_real.append(False)
        is_val.append(i in val_map_indices)
        map_names.append(f"synth_{arch_name}_{i:04d}")

    # Real maps (holding out hospital_map.pgm and hardware_map.pgm strictly!)
    real_paths = discover_real_pgms(ws_root)
    real_train_count = 0
    real_val_count = 0
    held_out_found: List[str] = []

    for p in real_paths:
        fname = os.path.basename(p)
        if fname in HELD_OUT_REAL_MAPS:
            held_out_found.append(fname)
            continue

        raw_img = read_pgm(p)
        res = read_map_resolution(p, default=0.05)
        raw_mask = pseudo_label_occupancy_grid(raw_img, resolution=res)
        rh, rw = raw_img.shape

        if rh > patch_size or rw > patch_size:
            tiles = _tile_large_real_map(raw_img, raw_mask, patch_size=patch_size, stride=64)
            for t_idx, (t_img, t_mask, t_val) in enumerate(tiles):
                imgs.append(t_img)
                masks.append(t_mask)
                resolutions.append(res)
                is_real.append(True)
                is_val.append(t_val)
                map_names.append(f"{fname}#tile{t_idx}")
                if t_val:
                    real_val_count += 1
                else:
                    real_train_count += 1
        else:
            map_is_val = fname in VAL_REAL_MAPS
            # Center-pad canonical tile + augmented dihedral/shift copies for train calibration
            n_copies = 1 if map_is_val else 8
            for c_idx in range(n_copies):
                aug_img, aug_mask = raw_img, raw_mask
                if c_idx > 0:
                    k_rot = c_idx % 4
                    aug_img = np.rot90(aug_img, k_rot)
                    aug_mask = np.rot90(aug_mask, k_rot)
                    if c_idx >= 4:
                        aug_img = np.fliplr(aug_img)
                        aug_mask = np.fliplr(aug_mask)
                p_img = np.full((patch_size, patch_size), 205, dtype=np.uint8)
                p_mask = np.full((patch_size, patch_size), CLASS_NON_TRAVERSABLE, dtype=np.uint8)
                ah, aw = aug_img.shape
                if c_idx == 0:
                    py, px = (patch_size - ah) // 2, (patch_size - aw) // 2
                else:
                    py = int(rng.integers(0, max(1, patch_size - ah + 1)))
                    px = int(rng.integers(0, max(1, patch_size - aw + 1)))
                p_img[py : py + ah, px : px + aw] = aug_img
                p_mask[py : py + ah, px : px + aw] = aug_mask

                imgs.append(p_img)
                masks.append(p_mask)
                resolutions.append(res)
                is_real.append(True)
                is_val.append(map_is_val)
                map_names.append(f"{fname}#aug{c_idx}")
                if map_is_val:
                    real_val_count += 1
                else:
                    real_train_count += 1

    imgs_arr = np.stack(imgs, axis=0).astype(np.uint8)
    masks_arr = np.stack(masks, axis=0).astype(np.uint8)
    res_arr = np.asarray(resolutions, dtype=np.float32)
    is_real_arr = np.asarray(is_real, dtype=bool)
    is_val_arr = np.asarray(is_val, dtype=bool)
    names_arr = np.asarray(map_names)

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    np.savez_compressed(
        out_path,
        imgs=imgs_arr,
        masks=masks_arr,
        resolutions=res_arr,
        is_real=is_real_arr,
        is_val=is_val_arr,
        map_names=names_arr,
        class_names=np.asarray(CLASS_NAMES),
    )

    class_fracs = {CLASS_NAMES[c]: round(float((masks_arr == c).mean()), 5) for c in range(4)}
    summary = {
        "out_path": out_path,
        "total_samples": int(len(imgs_arr)),
        "synthetic_samples": int((~is_real_arr).sum()),
        "real_train_samples": real_train_count,
        "real_val_samples": real_val_count,
        "held_out_maps": sorted(held_out_found),
        "patch_size": patch_size,
        "class_fractions": class_fracs,
    }
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate 4-class occupancy grid segmentation dataset.")
    parser.add_argument(
        "--out",
        default=os.path.abspath(os.path.join(PKG_ROOT, "..", "..", "ml_datasets", "map_segmentation_dataset.npz")),
        help="Output .npz dataset path",
    )
    parser.add_argument("--num-synthetic", type=int, default=1600)
    parser.add_argument("--patch-size", type=int, default=128)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    summary = generate_dataset(
        out_path=args.out,
        num_synthetic=args.num_synthetic,
        patch_size=args.patch_size,
        seed=args.seed,
    )
    print("Dataset generated:")
    for k, v in summary.items():
        print(f"  {k}: {v}")


if __name__ == "__main__":
    main()
