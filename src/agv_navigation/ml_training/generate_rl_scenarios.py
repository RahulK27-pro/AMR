"""Curated, reproducible scenario dataset generator for Adaptive MPPI RL training.

Generates 500 diverse navigation episodes (80% train / 20% val) across 5 categories:
  1. tight_doorway     (doorway width 0.38 .. 0.72 m, varied approach offset/angle)
  2. narrow_aisle_turn (0.60 .. 1.00 m L-turn corridor with clutter boxes)
  3. open_aisle        (1.80 .. 4.00 m wide aisle / room crossing)
  4. dynamic_corridor  (1.35 .. 1.90 m corridor/doorway with 1-2 pedestrians v=0.18..0.45 m/s)
  5. real_map_route    (navigable A* routes sampled from real workspace maps)

All data is stored in fixed-shape numeric/unicode arrays in a single self-contained
`.npz` archive loadable with `allow_pickle=False`.

Usage:
    python3 -m ml_training.generate_rl_scenarios
    python3 src/agv_navigation/ml_training/generate_rl_scenarios.py --out ml_datasets/rl_tuner_scenarios.npz
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import os
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt

# Ensure `agv_navigation` and `ml_training` are importable whether executed as a module or script
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.dirname(_THIS_DIR)
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from agv_navigation.map_paths import get_workspace_root
from ml_training.synthetic_lidar_sim import load_workspace_maps

CATEGORIES: Tuple[str, ...] = (
    "tight_doorway",
    "narrow_aisle_turn",
    "open_aisle",
    "dynamic_corridor",
    "real_map_route",
)

MAX_WPTS = 128
MAX_BOXES = 16
MAX_SCIRCLES = 8
MAX_DYN = 4


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _point_to_obb_dist(px: float, py: float, box: np.ndarray) -> float:
    """Exact distance from point (px, py) to OBB [cx, cy, hw, hh, theta]."""
    cx, cy, hw, hh, theta = float(box[0]), float(box[1]), float(box[2]), float(box[3]), float(box[4])
    dx = px - cx
    dy = py - cy
    ct = math.cos(-theta)
    st = math.sin(-theta)
    lx = dx * ct - dy * st
    ly = dx * st + dy * ct
    ex = max(abs(lx) - hw, 0.0)
    ey = max(abs(ly) - hh, 0.0)
    return math.hypot(ex, ey)


def _min_clearance_to_geom(
    px: float,
    py: float,
    boxes: List[np.ndarray],
    scircles: List[np.ndarray],
) -> float:
    best = 99.0
    for b in boxes:
        d = _point_to_obb_dist(px, py, b)
        if d < best:
            best = d
    for c in scircles:
        d = math.hypot(px - float(c[0]), py - float(c[1])) - float(c[2])
        if d < best:
            best = d
    return best


def _densify_polyline(pts: List[Tuple[float, float]], step_m: float = 0.12, max_pts: int = MAX_WPTS) -> np.ndarray:
    """Densify a 2D polyline into (M, 3) [x, y, tangent_yaw] waypoints."""
    if len(pts) < 2:
        p = pts[0] if pts else (0.0, 0.0)
        return np.array([[p[0], p[1], 0.0]], dtype=np.float32)

    dense_xy: List[Tuple[float, float]] = [pts[0]]
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-5:
            continue
        n_seg = max(1, int(math.ceil(seg_len / step_m)))
        for k in range(1, n_seg + 1):
            t = k / float(n_seg)
            dense_xy.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))

    # Subsample uniformly if longer than max_pts while preserving endpoints
    if len(dense_xy) > max_pts:
        idx = np.round(np.linspace(0, len(dense_xy) - 1, max_pts)).astype(int)
        dense_xy = [dense_xy[int(i)] for i in idx]

    out = np.zeros((len(dense_xy), 3), dtype=np.float32)
    for i, (x, y) in enumerate(dense_xy):
        out[i, 0] = x
        out[i, 1] = y
        if i < len(dense_xy) - 1:
            dx = dense_xy[i + 1][0] - x
            dy = dense_xy[i + 1][1] - y
            out[i, 2] = math.atan2(dy, dx) if (dx * dx + dy * dy) > 1e-9 else (out[i - 1, 2] if i > 0 else 0.0)
        else:
            out[i, 2] = out[i - 1, 2] if i > 0 else 0.0
    return out


def _transform_scene(
    tx: float,
    ty: float,
    rot: float,
    start_pose: Tuple[float, float, float],
    goal_pos: Tuple[float, float],
    wpts: np.ndarray,
    boxes: List[np.ndarray],
    scircles: List[np.ndarray],
    dyn_obs: List[np.ndarray],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[np.ndarray], List[np.ndarray], List[np.ndarray]]:
    """Apply a rigid 2D transform (rot then translate) to an entire synthetic scenario."""
    cr = math.cos(rot)
    sr = math.sin(rot)

    def _xf(x: float, y: float) -> Tuple[float, float]:
        return (tx + cr * x - sr * y, ty + sr * x + cr * y)

    sx, sy = _xf(start_pose[0], start_pose[1])
    new_start = np.array([sx, sy, _wrap_angle(start_pose[2] + rot)], dtype=np.float32)

    gx, gy = _xf(goal_pos[0], goal_pos[1])
    new_goal = np.array([gx, gy], dtype=np.float32)

    new_wpts = np.zeros_like(wpts)
    for i in range(len(wpts)):
        wx, wy = _xf(float(wpts[i, 0]), float(wpts[i, 1]))
        new_wpts[i, 0] = wx
        new_wpts[i, 1] = wy
        new_wpts[i, 2] = _wrap_angle(float(wpts[i, 2]) + rot)

    new_boxes: List[np.ndarray] = []
    for b in boxes:
        bx, by = _xf(float(b[0]), float(b[1]))
        new_boxes.append(np.array([bx, by, b[2], b[3], _wrap_angle(float(b[4]) + rot)], dtype=np.float32))

    new_scircles: List[np.ndarray] = []
    for c in scircles:
        cx, cy = _xf(float(c[0]), float(c[1]))
        new_scircles.append(np.array([cx, cy, c[2]], dtype=np.float32))

    new_dyn: List[np.ndarray] = []
    for d in dyn_obs:
        x0, y0 = _xf(float(d[0]), float(d[1]))
        x1, y1 = _xf(float(d[2]), float(d[3]))
        new_dyn.append(np.array([x0, y0, x1, y1, d[4], d[5], d[6], d[7]], dtype=np.float32))

    return new_start, new_goal, new_wpts, new_boxes, new_scircles, new_dyn


def _gen_tight_doorway(rng: np.random.Generator) -> Dict:
    """Generate a tight doorway episode (width 0.38 .. 0.72 m) with varied approach offset/angle."""
    door_w = float(rng.uniform(0.38, 0.72))

    room_half_w = float(rng.uniform(1.35, 2.10))
    room_half_len = float(rng.uniform(2.35, 3.00))
    wall_t = 0.08  # half-thickness -> 0.16m thick wall

    # Doorway wall at x=0 leaving gap [-door_w/2, +door_w/2]
    jamb_span = max(0.30, room_half_w + 0.16 - door_w * 0.5)
    jamb_hh = jamb_span * 0.5
    jamb_yc = door_w * 0.5 + jamb_hh

    boxes = [
        np.array([0.0, jamb_yc, wall_t, jamb_hh, 0.0], dtype=np.float32),
        np.array([0.0, -jamb_yc, wall_t, jamb_hh, 0.0], dtype=np.float32),
        # Outer room walls
        np.array([0.0, room_half_w + wall_t, room_half_len + 0.16, wall_t, 0.0], dtype=np.float32),
        np.array([0.0, -room_half_w - wall_t, room_half_len + 0.16, wall_t, 0.0], dtype=np.float32),
        np.array([-room_half_len - wall_t, 0.0, wall_t, room_half_w + 0.16, 0.0], dtype=np.float32),
        np.array([room_half_len + wall_t, 0.0, wall_t, room_half_w + 0.16, 0.0], dtype=np.float32),
    ]

    # Lateral approach offset in [-0.45, +0.45] m and varied heading error
    sx = float(rng.uniform(-room_half_len + 0.45, -0.95))
    sy = float(rng.uniform(-0.45, 0.45))
    gx = float(rng.uniform(0.95, room_half_len - 0.45))
    gy = float(rng.uniform(-0.45, 0.45))

    pre_x = -0.48
    post_x = 0.48
    base_yaw = math.atan2(0.0 - sy, pre_x - sx)
    syaw = _wrap_angle(base_yaw + float(rng.uniform(-math.radians(60.0), math.radians(60.0))))

    # Optional clutter box near doorway threshold (>= 0.35m from gap center so doorway stays navigable)
    scircles: List[np.ndarray] = []
    if rng.random() < 0.50:
        side = 1.0 if sy < 0.0 else -1.0
        cx = float(rng.uniform(-0.95, -0.35))
        cy = side * float(rng.uniform(0.42, max(0.45, min(0.85, room_half_w - 0.30))))
        cand_box = np.array(
            [
                cx,
                cy,
                float(rng.uniform(0.08, 0.14)),
                float(rng.uniform(0.08, 0.14)),
                float(rng.uniform(-0.4, 0.4)),
            ],
            dtype=np.float32,
        )
        if (
            _point_to_obb_dist(0.0, 0.0, cand_box) >= 0.35
            and _point_to_obb_dist(sx, sy, cand_box) > 0.38
            and _point_to_obb_dist(pre_x, 0.0, cand_box) > 0.28
        ):
            boxes.append(cand_box)

    wpts = _densify_polyline([(sx, sy), (pre_x, 0.0), (0.0, 0.0), (post_x, 0.0), (gx, gy)], step_m=0.12)
    tx, ty = float(rng.uniform(-2.0, 2.0)), float(rng.uniform(-2.0, 2.0))
    rot = float(rng.uniform(-math.pi, math.pi))
    s_p, g_p, w_p, b_p, sc_p, d_p = _transform_scene(tx, ty, rot, (sx, sy, syaw), (gx, gy), wpts, boxes, scircles, [])
    return {
        "start_pose": s_p,
        "goal_pos": g_p,
        "waypoints": w_p,
        "boxes": b_p,
        "scircles": sc_p,
        "dyn_obs": d_p,
        "map_idx": -1,
    }


def _gen_narrow_aisle_turn(rng: np.random.Generator) -> Dict:
    """Generate a 0.60 .. 1.00 m L-turn corridor with clutter boxes."""
    w_corr = float(rng.uniform(0.60, 1.00))
    half_w = 0.5 * w_corr
    turn_sign = 1.0 if rng.random() < 0.5 else -1.0
    wall_t = 0.08

    leg1_len = float(rng.uniform(1.9, 2.5))
    leg2_len = float(rng.uniform(1.9, 2.5))

    # Corridor centered on y=0 for x in [-leg1_len, +half_w]
    # Turning into leg2 centered on x=0 for y in [0, turn_sign * leg2_len] (if turn_sign > 0)
    # Outer wall 1 (opposite leg2 side, along leg1): y = -turn_sign * (half_w + wall_t), x in [-leg1_len - 2*wall_t, half_w + 2*wall_t]
    outer1_cx = (-leg1_len + half_w) * 0.5
    outer1_hw = (leg1_len + half_w) * 0.5 + 2.0 * wall_t
    outer1_cy = -turn_sign * (half_w + wall_t)

    # Outer wall 2 (end of leg1, along leg2): x = half_w + wall_t, y from -turn_sign*half_w to turn_sign*leg2_len
    outer2_cx = half_w + wall_t
    outer2_cy = turn_sign * (leg2_len - half_w) * 0.5
    outer2_hh = (leg2_len + half_w) * 0.5 + 2.0 * wall_t

    # Inner corner wall 1 (along leg1): y = turn_sign * (half_w + wall_t), x from -leg1_len to -half_w
    in1_len = leg1_len - half_w
    in1_cx = -leg1_len + in1_len * 0.5
    in1_cy = turn_sign * (half_w + wall_t)

    # Inner corner wall 2 (along leg2): x = -half_w - wall_t, y from turn_sign*half_w to turn_sign*leg2_len
    in2_len = leg2_len - half_w
    in2_cx = -half_w - wall_t
    in2_cy = turn_sign * (half_w + in2_len * 0.5)

    # End caps closing off the corridor ends
    cap1 = np.array([-leg1_len - wall_t, 0.0, wall_t, half_w + 2.0 * wall_t, 0.0], dtype=np.float32)
    cap2 = np.array([0.0, turn_sign * (leg2_len + wall_t), half_w + 2.0 * wall_t, wall_t, 0.0], dtype=np.float32)

    boxes = [
        np.array([outer1_cx, outer1_cy, outer1_hw, wall_t, 0.0], dtype=np.float32),
        np.array([outer2_cx, outer2_cy, wall_t, outer2_hh, 0.0], dtype=np.float32),
        np.array([in1_cx, in1_cy, in1_len * 0.5, wall_t, 0.0], dtype=np.float32),
        np.array([in2_cx, in2_cy, wall_t, in2_len * 0.5, 0.0], dtype=np.float32),
        cap1,
        cap2,
    ]

    sx = float(rng.uniform(-leg1_len + 0.35, -1.10))
    sy = float(rng.uniform(-half_w * 0.30, half_w * 0.30))
    syaw = _wrap_angle(float(rng.uniform(-math.radians(35.0), math.radians(35.0))))

    gx = float(rng.uniform(-half_w * 0.30, half_w * 0.30))
    gy = turn_sign * float(rng.uniform(1.10, leg2_len - 0.35))

    # Smooth corner waypoints so path follows turn cleanly without cutting inner corner
    c_off = min(half_w * 0.45, 0.25)
    ctrl_pts = [
        (sx, sy),
        (-half_w - 0.20, 0.0),
        (-c_off * 0.4, turn_sign * c_off * 0.15),
        (c_off * 0.15, turn_sign * c_off * 0.4),
        (0.0, turn_sign * (half_w + 0.20)),
        (gx, gy),
    ]

    # Add 1-3 clutter boxes tucked against corridor walls while keeping >= 0.40m passable lane
    n_clutter = int(rng.integers(1, 4))
    for k in range(n_clutter):
        box_hw = float(rng.uniform(0.06, 0.11))
        box_hh = float(rng.uniform(0.06, min(0.11, max(0.065, (w_corr - 0.42) * 0.48))))
        if w_corr - 2.0 * box_hh < 0.40:
            continue
        side = 1.0 if (k % 2 == 0) else -1.0
        if rng.random() < 0.5:
            # Along leg 1
            bx = float(rng.uniform(-leg1_len + 0.70, -half_w - 0.35))
            by = side * (half_w - box_hh - 0.01)
            cand = np.array([bx, by, box_hw, box_hh, 0.0], dtype=np.float32)
        else:
            # Along leg 2
            bx = side * (half_w - box_hh - 0.01)
            by = turn_sign * float(rng.uniform(half_w + 0.35, leg2_len - 0.70))
            cand = np.array([bx, by, box_hh, box_hw, 0.0], dtype=np.float32)
        if _point_to_obb_dist(sx, sy, cand) > 0.35 and _point_to_obb_dist(gx, gy, cand) > 0.35:
            boxes.append(cand)

    wpts = _densify_polyline(ctrl_pts, step_m=0.12)
    tx, ty = float(rng.uniform(-2.0, 2.0)), float(rng.uniform(-2.0, 2.0))
    rot = float(rng.uniform(-math.pi, math.pi))
    s_p, g_p, w_p, b_p, sc_p, d_p = _transform_scene(tx, ty, rot, (sx, sy, syaw), (gx, gy), wpts, boxes, [], [])
    return {
        "start_pose": s_p,
        "goal_pos": g_p,
        "waypoints": w_p,
        "boxes": b_p,
        "scircles": sc_p,
        "dyn_obs": d_p,
        "map_idx": -1,
    }


def _gen_open_aisle(rng: np.random.Generator) -> Dict:
    """Generate a 1.80 .. 4.00 m wide aisle / room crossing with optional scattered clutter."""
    w_aisle = float(rng.uniform(1.80, 4.00))
    half_w = 0.5 * w_aisle
    length = float(rng.uniform(3.6, 5.4))
    half_l = 0.5 * length
    wall_t = 0.08

    boxes = [
        np.array([0.0, half_w + wall_t, half_l + 2.0 * wall_t, wall_t, 0.0], dtype=np.float32),
        np.array([0.0, -half_w - wall_t, half_l + 2.0 * wall_t, wall_t, 0.0], dtype=np.float32),
        np.array([-half_l - wall_t, 0.0, wall_t, half_w + 2.0 * wall_t, 0.0], dtype=np.float32),
        np.array([half_l + wall_t, 0.0, wall_t, half_w + 2.0 * wall_t, 0.0], dtype=np.float32),
    ]

    sx = -half_l + float(rng.uniform(0.45, 0.75))
    sy = float(rng.uniform(-half_w + 0.45, half_w - 0.45))
    gx = half_l - float(rng.uniform(0.45, 0.75))
    gy = float(rng.uniform(-half_w + 0.45, half_w - 0.45))

    heading_direct = math.atan2(gy - sy, gx - sx)
    syaw = _wrap_angle(heading_direct + float(rng.uniform(-math.radians(70.0), math.radians(70.0))))

    scircles: List[np.ndarray] = []
    n_obs = int(rng.integers(1, 5))
    for _ in range(n_obs):
        ox = float(rng.uniform(sx + 0.65, gx - 0.65))
        oy = float(rng.uniform(-half_w + 0.42, half_w - 0.42))
        if rng.random() < 0.65:
            hw = float(rng.uniform(0.12, 0.28))
            hh = float(rng.uniform(0.12, 0.26))
            th = float(rng.uniform(-math.pi, math.pi))
            cand = np.array([ox, oy, hw, hh, th], dtype=np.float32)
            # Ensure clutter doesn't touch start/goal or seal the aisle
            if _point_to_obb_dist(sx, sy, cand) > 0.48 and _point_to_obb_dist(gx, gy, cand) > 0.48:
                # Check clearance to existing clutter so lanes stay passable
                ok = all(
                    math.hypot(ox - float(b[0]), oy - float(b[1])) > (max(hw, hh) + max(float(b[2]), float(b[3])) + 0.45)
                    for b in boxes[4:]
                )
                if ok:
                    boxes.append(cand)
        else:
            r = float(rng.uniform(0.14, 0.26))
            if math.hypot(ox - sx, oy - sy) > r + 0.48 and math.hypot(ox - gx, oy - gy) > r + 0.48:
                ok = all(math.hypot(ox - float(c[0]), oy - float(c[1])) > r + float(c[2]) + 0.45 for c in scircles)
                if ok:
                    scircles.append(np.array([ox, oy, r], dtype=np.float32))

    # Build path with slight waypoint detour if clutter sits directly on the chord
    mid_pts = [(sx, sy)]
    line_dx = gx - sx
    line_dy = gy - sy
    line_len = max(1e-5, math.hypot(line_dx, line_dy))
    ux, uy = line_dx / line_len, line_dy / line_len
    nx, ny = -uy, ux

    # Check midpoint offset if an obstacle sits right on the line
    mid_x = 0.5 * (sx + gx)
    mid_y = 0.5 * (sy + gy)
    if _min_clearance_to_geom(mid_x, mid_y, boxes, scircles) < 0.30:
        for sign in (1.0, -1.0):
            cand_mx = mid_x + sign * nx * 0.55
            cand_my = mid_y + sign * ny * 0.55
            if abs(cand_my) < half_w - 0.30 and _min_clearance_to_geom(cand_mx, cand_my, boxes, scircles) > 0.28:
                mid_pts.append((cand_mx, cand_my))
                break
    mid_pts.append((gx, gy))

    wpts = _densify_polyline(mid_pts, step_m=0.12)
    tx, ty = float(rng.uniform(-2.0, 2.0)), float(rng.uniform(-2.0, 2.0))
    rot = float(rng.uniform(-math.pi, math.pi))
    s_p, g_p, w_p, b_p, sc_p, d_p = _transform_scene(tx, ty, rot, (sx, sy, syaw), (gx, gy), wpts, boxes, scircles, [])
    return {
        "start_pose": s_p,
        "goal_pos": g_p,
        "waypoints": w_p,
        "boxes": b_p,
        "scircles": sc_p,
        "dyn_obs": d_p,
        "map_idx": -1,
    }


def _gen_dynamic_corridor(rng: np.random.Generator) -> Dict:
    """Generate 1.35..1.90m corridor/doorway with 1-2 pedestrians (r=0.26..0.32m, v=0.18..0.45m/s) and passable lateral clearance."""
    has_doorway = bool(rng.random() < 0.25)
    w_corr = float(rng.uniform(1.35, 1.90))
    half_w = 0.5 * w_corr
    length = float(rng.uniform(3.8, 5.2))
    half_l = 0.5 * length
    wall_t = 0.08

    boxes = [
        np.array([0.0, half_w + wall_t, half_l + 2.0 * wall_t, wall_t, 0.0], dtype=np.float32),
        np.array([0.0, -half_w - wall_t, half_l + 2.0 * wall_t, wall_t, 0.0], dtype=np.float32),
        np.array([-half_l - wall_t, 0.0, wall_t, half_w + 2.0 * wall_t, 0.0], dtype=np.float32),
        np.array([half_l + wall_t, 0.0, wall_t, half_w + 2.0 * wall_t, 0.0], dtype=np.float32),
    ]

    w_door = w_corr
    if has_doorway:
        w_door = float(rng.uniform(max(0.95, 0.65 * w_corr), w_corr - 0.15))
        jamb_span = max(0.12, half_w + 0.08 - w_door * 0.5)
        jamb_hh = jamb_span * 0.5
        jamb_yc = w_door * 0.5 + jamb_hh
        boxes.append(np.array([0.0, jamb_yc, wall_t, jamb_hh, 0.0], dtype=np.float32))
        boxes.append(np.array([0.0, -jamb_yc, wall_t, jamb_hh, 0.0], dtype=np.float32))

    sx = -half_l + float(rng.uniform(0.42, 0.65))
    sy = float(rng.uniform(-min(0.25, half_w - 0.38), min(0.25, half_w - 0.38)))
    gx = half_l - float(rng.uniform(0.42, 0.65))
    gy = float(rng.uniform(-min(0.25, half_w - 0.38), min(0.25, half_w - 0.38)))
    syaw = _wrap_angle(math.atan2(gy - sy, gx - sx) + float(rng.uniform(-math.radians(30.0), math.radians(30.0))))

    if has_doorway:
        wpts = _densify_polyline([(sx, sy), (-0.45, 0.0), (0.0, 0.0), (0.45, 0.0), (gx, gy)], step_m=0.12)
    else:
        wpts = _densify_polyline([(sx, sy), (gx, gy)], step_m=0.12)

    n_dyn = int(rng.integers(1, 3))
    dyn_obs: List[np.ndarray] = []
    primary_lane = 1.0 if rng.random() < 0.5 else -1.0
    used_crossing = False
    first_x_range: Optional[Tuple[float, float]] = None

    for k in range(n_dyn):
        r_ped = float(rng.uniform(0.26, 0.32))
        spd_ped = float(rng.uniform(0.18, 0.45))
        safe_y = max(0.08, half_w - r_ped - 0.08)
        # Ensure opposite passing lane is at least 0.48 m wide for the 0.22 m robot
        min_lat = min(safe_y, max(0.12, 0.48 + r_ped - half_w))

        # Pattern: lateral crossing (at most 1 crossing ped per corridor) or longitudinal offset patrol
        crossing = (not has_doorway) and (not used_crossing) and (safe_y > 0.35) and (rng.random() < 0.40)
        if crossing:
            used_crossing = True
            px = float(rng.uniform(-0.35, 0.90))
            if first_x_range is not None and (first_x_range[0] - 0.55) <= px <= (first_x_range[1] + 0.55):
                px = min(half_l - 0.55, first_x_range[1] + 0.70)
            side = 1.0 if rng.random() < 0.5 else -1.0
            x0, y0 = px, side * safe_y
            x1, y1 = px, -side * safe_y
        else:
            # Longitudinal patrol with lateral offset so passing around is always feasible
            min_patrol_x = 0.45 if (has_doorway and w_door < 1.25) else -0.55
            if k == 0 or first_x_range is None:
                x0_lo = min(half_l - 0.55, max(sx + 1.45, 0.35 if not has_doorway else 0.95))
                x0 = float(rng.uniform(x0_lo, half_l - 0.45)) if x0_lo < (half_l - 0.45) else (half_l - 0.45)
                x1_hi = min(x0 - 0.55, 0.65 if not has_doorway else 0.85)
                x1_lo = max(-half_l + 0.45, min_patrol_x, x1_hi - 0.55)
                x1 = float(rng.uniform(x1_lo, x1_hi)) if x1_lo < x1_hi else x1_lo
                lane_sign = primary_lane
                first_x_range = (min(x0, x1), max(x0, x1))
            else:
                # Place 2nd pedestrian on same lane (staggered) or opposite lane only if x-disjoint (>= 0.90 m)
                can_stagger_opp = (first_x_range[0] - max(-half_l + 0.45, min_patrol_x)) >= 1.20
                if can_stagger_opp and rng.random() < 0.45:
                    lane_sign = -primary_lane
                    x0 = first_x_range[0] - 0.90
                    x1 = max(-half_l + 0.45, min_patrol_x)
                    if x0 - x1 < 0.35:
                        x1 = max(-half_l + 0.45, x0 - 0.35)
                else:
                    lane_sign = primary_lane
                    x0 = min(half_l - 0.45, max(first_x_range[1] + 0.40, 0.65))
                    x1 = max(min_patrol_x, x0 - float(rng.uniform(0.45, 0.85)))

            y_off = lane_sign * float(rng.uniform(min_lat, safe_y))
            y0 = y_off
            y1 = y_off

        # Guarantee start clearance >= 1.35 m from robot start
        if math.hypot(x0 - sx, y0 - sy) < 1.35:
            x0 = min(half_l - 0.45, sx + 1.50)

        phase0 = float(rng.uniform(0.0, 0.20))  # start near (x0, y0) heading toward robot/across
        dyn_obs.append(np.array([x0, y0, x1, y1, spd_ped, r_ped, 0.0, phase0], dtype=np.float32))

    tx, ty = float(rng.uniform(-2.0, 2.0)), float(rng.uniform(-2.0, 2.0))
    rot = float(rng.uniform(-math.pi, math.pi))
    s_p, g_p, w_p, b_p, sc_p, d_p = _transform_scene(tx, ty, rot, (sx, sy, syaw), (gx, gy), wpts, boxes, [], dyn_obs)
    return {
        "start_pose": s_p,
        "goal_pos": g_p,
        "waypoints": w_p,
        "boxes": b_p,
        "scircles": sc_p,
        "dyn_obs": d_p,
        "map_idx": -1,
    }


def _astar_grid(
    occ: np.ndarray,
    edt: np.ndarray,
    res: float,
    start_rc: Tuple[int, int],
    goal_rc: Tuple[int, int],
    min_edt: float = 0.21,
) -> Optional[List[Tuple[int, int]]]:
    """8-connected A* on grid cells with EDT >= min_edt and clearance preference."""
    h, w = occ.shape
    sr, sc = start_rc
    gr, gc = goal_rc
    if edt[sr, sc] < min_edt or edt[gr, gc] < min_edt:
        return None

    neighbors = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
    ]
    g_score = np.full((h, w), np.inf, dtype=np.float32)
    g_score[sr, sc] = 0.0
    parent_r = np.full((h, w), -1, dtype=np.int32)
    parent_c = np.full((h, w), -1, dtype=np.int32)
    closed = np.zeros((h, w), dtype=bool)

    pq: List[Tuple[float, int, int]] = [(math.hypot(gr - sr, gc - sc), sr, sc)]
    max_expansions = 35000
    expansions = 0

    while pq and expansions < max_expansions:
        _, r, c = heapq.heappop(pq)
        if closed[r, c]:
            continue
        closed[r, c] = True
        expansions += 1
        if r == gr and c == gc:
            path = []
            cr, cc = gr, gc
            while cr != -1:
                path.append((cr, cc))
                pr, pc = int(parent_r[cr, cc]), int(parent_c[cr, cc])
                cr, cc = pr, pc
            path.reverse()
            return path

        cur_g = float(g_score[r, c])
        for dr, dc, step_c in neighbors:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w):
                continue
            if closed[nr, nc] or occ[nr, nc]:
                continue
            e = float(edt[nr, nc])
            if e < min_edt:
                continue
            # Prefer centerline clearance when < 0.42 m
            clear_pen = 1.8 * max(0.0, 0.42 - e) / res if e < 0.42 else 0.0
            ng = cur_g + step_c + clear_pen * 0.25
            if ng < float(g_score[nr, nc]):
                g_score[nr, nc] = ng
                parent_r[nr, nc] = r
                parent_c[nr, nc] = c
                h_est = math.hypot(gr - nr, gc - nc)
                heapq.heappush(pq, (ng + h_est, nr, nc))
    return None


def _line_is_clear(
    edt: np.ndarray,
    r0: int,
    c0: int,
    r1: int,
    c1: int,
    min_edt: float,
) -> bool:
    steps = max(abs(r1 - r0), abs(c1 - c0), 1)
    rs = np.round(np.linspace(r0, r1, steps + 1)).astype(np.int32)
    cs = np.round(np.linspace(c0, c1, steps + 1)).astype(np.int32)
    return bool(np.all(edt[rs, cs] >= min_edt))


def _shortcut_grid_path(
    path_rc: List[Tuple[int, int]],
    edt: np.ndarray,
    min_edt: float,
) -> List[Tuple[int, int]]:
    """Greedy line-of-sight shortcutting preserving EDT safety margin."""
    if len(path_rc) <= 2:
        return path_rc
    out = [path_rc[0]]
    i = 0
    while i < len(path_rc) - 1:
        best_j = i + 1
        # Look ahead for furthest direct line-of-sight
        for j in range(len(path_rc) - 1, i + 1, -1):
            if _line_is_clear(edt, path_rc[i][0], path_rc[i][1], path_rc[j][0], path_rc[j][1], min_edt):
                best_j = j
                break
        out.append(path_rc[best_j])
        i = best_j
    return out


def _prepare_real_maps(ws_root: str) -> List[Dict]:
    """Load real workspace maps and precompute EDT grids and valid start/goal pools."""
    raw_maps = load_workspace_maps(ws_root)
    usable = []
    # Deduplicate near-identical warehouse maps if desired, keep diverse maps
    for m in raw_maps:
        occ = m["occ"].astype(bool)
        res = float(m["res"])
        edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        # Require at least 40 navigable cells with >= 0.25 m wall clearance
        ys, xs = np.where((edt >= 0.25) & m["free"])
        if len(xs) < 40:
            ys, xs = np.where(edt >= 0.22)
        if len(xs) < 40:
            continue
        usable.append(
            {
                "name": m["name"],
                "occ": occ,
                "edt": edt,
                "res": res,
                "ox": float(m["ox"]),
                "oy": float(m["oy"]),
                "free_rc": np.column_stack((ys, xs)).astype(np.int32),
            }
        )
    if not usable:
        raise RuntimeError(f"No navigable workspace maps found under {ws_root}")
    return usable


def _gen_real_map_route(rng: np.random.Generator, map_entry: Dict, map_idx: int) -> Optional[Dict]:
    """Sample a navigable A* route on a real workspace occupancy map."""
    occ = map_entry["occ"]
    edt = map_entry["edt"]
    res = map_entry["res"]
    ox = map_entry["ox"]
    oy = map_entry["oy"]
    free_rc = map_entry["free_rc"]

    min_dim_m = min(occ.shape) * res
    min_dist_m = 1.35 if min_dim_m < 4.5 else 1.80
    max_dist_m = 3.20 if min_dim_m < 4.5 else 5.20
    min_edt = 0.20 if min_dim_m < 4.5 else 0.24

    for _ in range(45):
        i0 = int(rng.integers(0, len(free_rc)))
        i1 = int(rng.integers(0, len(free_rc)))
        sr, sc = int(free_rc[i0, 0]), int(free_rc[i0, 1])
        gr, gc = int(free_rc[i1, 0]), int(free_rc[i1, 1])

        euclid = math.hypot((gc - sc) * res, (gr - sr) * res)
        if not (min_dist_m <= euclid <= max_dist_m):
            continue

        path_rc = _astar_grid(occ, edt, res, (sr, sc), (gr, gc), min_edt=min_edt)
        if path_rc is None or len(path_rc) < 4:
            continue

        short_rc = _shortcut_grid_path(path_rc, edt, min_edt=min_edt)
        pts_world = [
            (ox + (c + 0.5) * res, oy + (r + 0.5) * res)
            for (r, c) in short_rc
        ]
        # Compute total polyline length
        plen = sum(math.hypot(pts_world[k + 1][0] - pts_world[k][0], pts_world[k + 1][1] - pts_world[k][1]) for k in range(len(pts_world) - 1))
        if plen < 1.2 or plen > 6.8:
            continue

        wpts = _densify_polyline(pts_world, step_m=0.12, max_pts=MAX_WPTS)
        init_yaw = float(wpts[0, 2])
        syaw = _wrap_angle(init_yaw + float(rng.uniform(-math.radians(45.0), math.radians(45.0))))
        sx, sy = pts_world[0]
        gx, gy = pts_world[-1]

        return {
            "start_pose": np.array([sx, sy, syaw], dtype=np.float32),
            "goal_pos": np.array([gx, gy], dtype=np.float32),
            "waypoints": wpts,
            "boxes": [],
            "scircles": [],
            "dyn_obs": [],
            "map_idx": map_idx,
        }
    return None


def generate_rl_scenarios(
    out_path: str,
    ws_root: Optional[str] = None,
    num_episodes: int = 500,
    val_fraction: float = 0.20,
    seed: int = 42,
) -> Dict:
    """Generate curated RL scenarios and save compact `.npz` (`allow_pickle=False`)."""
    rng = np.random.default_rng(seed)
    ws_base = ws_root or get_workspace_root()
    real_maps = _prepare_real_maps(ws_base)

    # Balanced count per category
    n_cats = len(CATEGORIES)
    base_per_cat = num_episodes // n_cats
    rem = num_episodes % n_cats
    cat_counts = [base_per_cat + (1 if i < rem else 0) for i in range(n_cats)]

    episodes: List[Dict] = []
    # Prioritize iconic maps in round-robin + random draws
    priority_names = ("hospital_map", "warehouse_map", "prakash_room", "final_map")
    priority_indices = [i for i, m in enumerate(real_maps) if m["name"] in priority_names]
    all_indices = list(range(len(real_maps)))

    for cat_idx, cat_name in enumerate(CATEGORIES):
        count = cat_counts[cat_idx]
        n_val = int(round(count * val_fraction))
        n_train = count - n_val
        split_flags = [False] * n_train + [True] * n_val
        rng.shuffle(split_flags)

        for k in range(count):
            ep_data: Optional[Dict] = None
            if cat_name == "tight_doorway":
                ep_data = _gen_tight_doorway(rng)
            elif cat_name == "narrow_aisle_turn":
                ep_data = _gen_narrow_aisle_turn(rng)
            elif cat_name == "open_aisle":
                ep_data = _gen_open_aisle(rng)
            elif cat_name == "dynamic_corridor":
                ep_data = _gen_dynamic_corridor(rng)
            elif cat_name == "real_map_route":
                # Cycle evenly through priority maps and all workspace maps
                for attempt in range(25):
                    if attempt < 10 and priority_indices and (k % 3 != 2):
                        m_idx = priority_indices[(k + attempt) % len(priority_indices)]
                    else:
                        m_idx = all_indices[(k + attempt) % len(all_indices)]
                    ep_data = _gen_real_map_route(rng, real_maps[m_idx], m_idx)
                    if ep_data is not None:
                        break
                if ep_data is None:
                    raise RuntimeError("Failed to sample a valid real_map_route after retries.")

            ep_data["category"] = cat_name
            ep_data["category_id"] = cat_idx
            ep_data["is_val"] = bool(split_flags[k])
            ep_data["split"] = "val" if split_flags[k] else "train"
            episodes.append(ep_data)

    # Shuffle episodes deterministically so train/val batches mix all categories
    perm = rng.permutation(len(episodes))
    episodes = [episodes[int(i)] for i in perm]

    n_eps = len(episodes)
    split_arr = np.array([e["split"] for e in episodes], dtype="U8")
    category_arr = np.array([e["category"] for e in episodes], dtype="U24")
    category_id_arr = np.array([e["category_id"] for e in episodes], dtype=np.int32)
    is_val_arr = np.array([e["is_val"] for e in episodes], dtype=bool)
    start_pose_arr = np.stack([e["start_pose"] for e in episodes], axis=0).astype(np.float32)
    goal_pos_arr = np.stack([e["goal_pos"] for e in episodes], axis=0).astype(np.float32)

    waypoints_arr = np.zeros((n_eps, MAX_WPTS, 3), dtype=np.float32)
    num_waypoints_arr = np.zeros(n_eps, dtype=np.int32)
    boxes_arr = np.zeros((n_eps, MAX_BOXES, 5), dtype=np.float32)
    num_boxes_arr = np.zeros(n_eps, dtype=np.int32)
    scircles_arr = np.zeros((n_eps, MAX_SCIRCLES, 3), dtype=np.float32)
    num_scircles_arr = np.zeros(n_eps, dtype=np.int32)
    dyn_obs_arr = np.zeros((n_eps, MAX_DYN, 8), dtype=np.float32)
    num_dyn_arr = np.zeros(n_eps, dtype=np.int32)
    map_idx_arr = np.array([e["map_idx"] for e in episodes], dtype=np.int32)

    path_lengths = np.zeros(n_eps, dtype=np.float32)
    for i, e in enumerate(episodes):
        w = e["waypoints"]
        nw = min(len(w), MAX_WPTS)
        waypoints_arr[i, :nw] = w[:nw]
        num_waypoints_arr[i] = nw
        if nw > 1:
            diffs = np.diff(w[:nw, :2], axis=0)
            path_lengths[i] = float(np.sum(np.linalg.norm(diffs, axis=-1)))

        nb = min(len(e["boxes"]), MAX_BOXES)
        if nb > 0:
            boxes_arr[i, :nb] = np.stack(e["boxes"][:nb], axis=0)
        num_boxes_arr[i] = nb

        nc = min(len(e["scircles"]), MAX_SCIRCLES)
        if nc > 0:
            scircles_arr[i, :nc] = np.stack(e["scircles"][:nc], axis=0)
        num_scircles_arr[i] = nc

        nd = min(len(e["dyn_obs"]), MAX_DYN)
        if nd > 0:
            dyn_obs_arr[i, :nd] = np.stack(e["dyn_obs"][:nd], axis=0)
        num_dyn_arr[i] = nd

    # Pack real occupancy grids into fixed-shape arrays (allow_pickle=False compatible)
    n_maps = len(real_maps)
    max_h = max(m["occ"].shape[0] for m in real_maps)
    max_w = max(m["occ"].shape[1] for m in real_maps)
    map_names_arr = np.array([m["name"] for m in real_maps], dtype="U40")
    map_occ_arr = np.zeros((n_maps, max_h, max_w), dtype=np.uint8)
    map_shapes_arr = np.zeros((n_maps, 2), dtype=np.int32)
    map_meta_arr = np.zeros((n_maps, 3), dtype=np.float32)
    for mi, m in enumerate(real_maps):
        mh, mw = m["occ"].shape
        map_occ_arr[mi, :mh, :mw] = m["occ"].astype(np.uint8)
        map_shapes_arr[mi] = [mh, mw]
        map_meta_arr[mi] = [m["res"], m["ox"], m["oy"]]

    out_dir = os.path.dirname(os.path.abspath(out_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    np.savez_compressed(
        out_path,
        split=split_arr,
        category=category_arr,
        category_id=category_id_arr,
        is_val=is_val_arr,
        start_pose=start_pose_arr,
        goal_pos=goal_pos_arr,
        waypoints=waypoints_arr,
        num_waypoints=num_waypoints_arr,
        boxes=boxes_arr,
        num_boxes=num_boxes_arr,
        scircles=scircles_arr,
        num_scircles=num_scircles_arr,
        dyn_obs=dyn_obs_arr,
        num_dyn=num_dyn_arr,
        map_idx=map_idx_arr,
        path_lengths=path_lengths,
        map_names=map_names_arr,
        map_occ_grids=map_occ_arr,
        map_shapes=map_shapes_arr,
        map_meta=map_meta_arr,
    )

    # Build summary stats
    cat_summary: Dict[str, Dict] = {}
    for cat in CATEGORIES:
        mask = category_arr == cat
        cat_summary[cat] = {
            "total": int(np.sum(mask)),
            "train": int(np.sum(mask & (~is_val_arr))),
            "val": int(np.sum(mask & is_val_arr)),
            "mean_path_len_m": round(float(np.mean(path_lengths[mask])), 3),
            "min_path_len_m": round(float(np.min(path_lengths[mask])), 3),
            "max_path_len_m": round(float(np.max(path_lengths[mask])), 3),
        }

    real_map_counts: Dict[str, int] = {}
    for mi, name in enumerate(map_names_arr):
        cnt = int(np.sum(map_idx_arr == mi))
        if cnt > 0:
            real_map_counts[str(name)] = cnt

    summary = {
        "out_path": os.path.abspath(out_path),
        "seed": seed,
        "total_episodes": int(n_eps),
        "train_episodes": int(np.sum(~is_val_arr)),
        "val_episodes": int(np.sum(is_val_arr)),
        "categories": cat_summary,
        "real_map_distribution": real_map_counts,
        "file_size_bytes": int(os.path.getsize(out_path)),
    }
    return summary


def main():
    ws_default = get_workspace_root()
    default_out = os.path.join(ws_default, "ml_datasets", "rl_tuner_scenarios.npz")
    parser = argparse.ArgumentParser(description="Generate RL Adaptive MPPI scenario dataset.")
    parser.add_argument("--ws-root", default=ws_default, help="Workspace root directory")
    parser.add_argument("--out", default=default_out, help="Output .npz path")
    parser.add_argument("--num-episodes", type=int, default=500, help="Total number of episodes")
    parser.add_argument("--val-fraction", type=float, default=0.20, help="Validation split fraction")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args()

    summary = generate_rl_scenarios(
        out_path=args.out,
        ws_root=args.ws_root,
        num_episodes=args.num_episodes,
        val_fraction=args.val_fraction,
        seed=args.seed,
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
