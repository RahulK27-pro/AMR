#!/usr/bin/env python3
"""Build Model 2 (Congestion-Aware Edge Traversal Cost) dataset and spatial priors.

Ingests ALL hardware, benchmark, and navigation CSV/log files under ``logs/``,
projects poses and Commanded YIELD coordinates onto topological roadmap edges,
computes leave-one-run-out historical spatial features (zero target leakage),
adds calibrated unvisited structural edge priors across all workspace maps, and
exports:
  - ``ml_datasets/edge_congestion_dataset.npz``
  - ``src/agv_navigation/models/congestion_priors.json``

Pure-Python PGM reader + PyYAML + SciPy EDT (zero ``cv2`` dependency).
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import glob
import json
import math
import os
import re
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

# Allow standalone CLI execution without ROS 2 PYTHONPATH setup
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.abspath(os.path.join(_THIS_DIR, ".."))
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from agv_navigation.ml_perception.edge_cost_runtime import (
    DEFAULT_CELL_SIZE_M,
    DEFAULT_SIGMA_M,
    EDGE_FEATURE_NAMES,
    EdgeCostRuntime,
    compute_morphological_edge_features,
)

DEFAULT_WS_ROOT = os.path.abspath(os.path.join(_THIS_DIR, "..", "..", ".."))
SIM_MAPS = {"warehouse_map", "hospital_map"}

_TS_RE = re.compile(r"(\d{8}_\d{6})")
_ACTIVE_MAP_RE = re.compile(r"Active Map\s*:\s*([^\s(]+)")
_MASK_MAP_RE = re.compile(r"Loaded static environment mask from\s+([^\s.]+)\.pgm")
_YIELD_CMD_RE = re.compile(
    r"\[(\d+(?:\.\d+)?)\]\s+\[[^\]]+\]:\s+\[BRAIN: STATE_MACHINE\] Commanded YIELD.*?"
    r"Cause:\s*(Dynamic|Stationary)[^()]*?at map\(\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*\)"
)
_YIELD_TIMEOUT_RE = re.compile(
    r"\[(\d+(?:\.\d+)?)\]\s+\[[^\]]+\]:\s+\[BRAIN: STATE_MACHINE\] Yield timeout"
)
_TELEMETRY_DYN_RE = re.compile(
    r"\[(\d+(?:\.\d+)?)\]\s+\[[^\]]+\]:\s+\[TELEMETRY\].*?DynObs=(\d+)"
)


def read_pgm_pure_python(pgm_path: str) -> np.ndarray:
    """Read binary (P5) or ASCII (P2) PGM occupancy grid into a 2D uint8/uint16 array."""
    with open(pgm_path, "rb") as f:
        magic = f.readline().strip()
        if magic not in (b"P5", b"P2"):
            raise ValueError(f"Unsupported PGM format '{magic!r}' in {pgm_path}")

        def _next_token() -> bytes:
            tok = bytearray()
            while True:
                ch = f.read(1)
                if not ch:
                    break
                if ch == b"#":
                    f.readline()
                    continue
                if ch.isspace():
                    if tok:
                        break
                    continue
                tok.extend(ch)
            return bytes(tok)

        width = int(_next_token())
        height = int(_next_token())
        maxval = int(_next_token())

        if magic == b"P5":
            dtype = np.uint16 if maxval > 255 else np.uint8
            n_bytes = width * height * np.dtype(dtype).itemsize
            raw = f.read(n_bytes)
            if len(raw) != n_bytes:
                raise ValueError(f"Truncated P5 PGM {pgm_path}: expected {n_bytes} bytes, got {len(raw)}")
            arr = np.frombuffer(raw, dtype=dtype).reshape((height, width))
            if maxval > 255:
                arr = (arr.astype(np.float32) * (255.0 / float(maxval))).astype(np.uint8)
            return arr.copy()

        vals = [int(_next_token()) for _ in range(width * height)]
        arr = np.array(vals, dtype=np.float32).reshape((height, width))
        if maxval > 255:
            arr = arr * (255.0 / float(maxval))
        return np.clip(arr, 0, 255).astype(np.uint8)


def _parse_filename_ts(path: str) -> Optional[datetime]:
    m = _TS_RE.search(os.path.basename(path))
    if not m:
        return None
    return datetime.strptime(m.group(1), "%Y%m%d_%H%M%S")


def _resolve_image_from_yaml(yaml_path: str, yaml_meta: dict) -> Optional[str]:
    img_field = str(yaml_meta.get("image", "")).strip()
    yaml_dir = os.path.dirname(os.path.abspath(yaml_path))
    stem = os.path.splitext(os.path.basename(yaml_path))[0]
    candidates: List[str] = []
    if img_field:
        if os.path.isabs(img_field):
            candidates.append(img_field)
        else:
            candidates.append(os.path.normpath(os.path.join(yaml_dir, img_field)))
            if os.path.basename(yaml_dir) == "yaml":
                candidates.append(os.path.join(os.path.dirname(yaml_dir), "pgm", os.path.basename(img_field)))
    if os.path.basename(yaml_dir) == "yaml":
        candidates.append(os.path.join(os.path.dirname(yaml_dir), "pgm", f"{stem}.pgm"))
    candidates.append(os.path.join(yaml_dir, f"{stem}.pgm"))
    for c in candidates:
        if os.path.exists(c):
            return c
    return None


def _load_optional_segmenter(models_dir: str) -> Optional[dict]:
    seg_path = os.path.join(models_dir, "map_segmenter.npz")
    if not os.path.exists(seg_path):
        return None
    try:
        return dict(np.load(seg_path, allow_pickle=False))
    except Exception:
        return None


def load_all_map_bundles(ws_root: str, seg_model: Optional[dict] = None) -> Dict[str, Dict[str, Any]]:
    """Load YAML, PGM EDT, and <map>_graph.json for every canonical map in the workspace."""
    yaml_dirs = [
        os.path.join(ws_root, "maps", "yaml"),
        os.path.join(ws_root, "src", "agv_description", "maps", "yaml"),
    ]
    json_dirs = [
        os.path.join(ws_root, "maps", "json"),
        os.path.join(ws_root, "src", "agv_description", "maps", "json"),
    ]

    bundles: Dict[str, Dict[str, Any]] = {}
    for ydir in yaml_dirs:
        if not os.path.isdir(ydir):
            continue
        for ypath in sorted(glob.glob(os.path.join(ydir, "*.yaml"))):
            map_name = os.path.splitext(os.path.basename(ypath))[0]
            if map_name in bundles:
                continue

            graph_path = None
            for jdir in json_dirs:
                cand = os.path.join(jdir, f"{map_name}_graph.json")
                if os.path.exists(cand):
                    graph_path = cand
                    break
            if not graph_path:
                continue

            with open(ypath, "r", encoding="utf-8") as f:
                meta = yaml.safe_load(f)
            pgm_path = _resolve_image_from_yaml(ypath, meta)
            if not pgm_path:
                continue

            img = read_pgm_pure_python(pgm_path)
            height, width = img.shape
            resolution = float(meta.get("resolution", 0.05))
            origin = [float(v) for v in meta.get("origin", [0.0, 0.0, 0.0])]
            binary = img > 250
            dist_transform_m = (distance_transform_edt(binary) * resolution).astype(np.float32)

            with open(graph_path, "r", encoding="utf-8") as f:
                raw_graph = json.load(f)

            nodes: Dict[str, Tuple[float, float, float]] = {}
            for n in raw_graph.get("nodes", []):
                nodes[str(n["id"])] = (
                    float(n["x"]),
                    float(n["y"]),
                    float(n.get("clearance", 0.50)),
                )
            if not nodes:
                continue

            adj: Dict[str, set] = {nid: set() for nid in nodes}
            undir_edges: List[Tuple[str, str]] = []
            seen_edges = set()
            for e in raw_graph.get("edges", []):
                u = str(e["from"])
                v = str(e["to"])
                if u not in nodes or v not in nodes or u == v:
                    continue
                adj[u].add(v)
                adj[v].add(u)
                key = (u, v) if u <= v else (v, u)
                if key not in seen_edges:
                    seen_edges.add(key)
                    undir_edges.append(key)

            if not undir_edges:
                continue

            x0 = np.array([nodes[u][0] for u, _ in undir_edges], dtype=np.float32)
            y0 = np.array([nodes[u][1] for u, _ in undir_edges], dtype=np.float32)
            x1 = np.array([nodes[v][0] for _, v in undir_edges], dtype=np.float32)
            y1 = np.array([nodes[v][1] for _, v in undir_edges], dtype=np.float32)
            deg_max = np.array([max(len(adj[u]), len(adj[v])) for u, v in undir_edges], dtype=np.float32)
            fb_clr = np.array([min(nodes[u][2], nodes[v][2]) for u, v in undir_edges], dtype=np.float32)

            seg_probs = None
            if seg_model is not None and map_name in seg_model:
                seg_probs = seg_model[map_name]

            geom_feats = compute_morphological_edge_features(
                x0=x0,
                y0=y0,
                x1=x1,
                y1=y1,
                deg_max=deg_max,
                dist_transform_m=dist_transform_m,
                resolution=resolution,
                origin=origin,
                width=width,
                height=height,
                seg_probs=seg_probs,
                fallback_clearances=fb_clr,
            )

            xs = np.array([v[0] for v in nodes.values()], dtype=np.float32)
            ys = np.array([v[1] for v in nodes.values()], dtype=np.float32)

            bundles[map_name] = {
                "map_name": map_name,
                "yaml_path": ypath,
                "pgm_path": pgm_path,
                "graph_path": graph_path,
                "resolution": resolution,
                "origin": origin,
                "width": width,
                "height": height,
                "dist_transform_m": dist_transform_m,
                "nodes": nodes,
                "undir_edges": undir_edges,
                "p0": np.column_stack((x0, y0)).astype(np.float32),
                "p1": np.column_stack((x1, y1)).astype(np.float32),
                "geom_feats": geom_feats,
                "bbox": (float(xs.min()), float(xs.max()), float(ys.min()), float(ys.max())),
            }

    return bundles


def parse_runner_and_hw_logs(logs_dir: str) -> List[Dict[str, Any]]:
    """Parse hardware_nav_*.log and benchmark_*runner*.log for map names, yields, and DynObs."""
    paths = sorted(
        glob.glob(os.path.join(logs_dir, "hardware_nav_*.log"))
        + glob.glob(os.path.join(logs_dir, "benchmark_*runner*.log"))
    )
    nav_logs = sorted(glob.glob(os.path.join(logs_dir, "benchmark_*nav*.log")))

    nav_map_by_ts: Dict[str, str] = {}
    for nf in nav_logs:
        m_ts = _TS_RE.search(os.path.basename(nf))
        if not m_ts:
            continue
        with open(nf, "r", errors="ignore") as f:
            txt = f.read()
        m_act = _ACTIVE_MAP_RE.search(txt)
        if m_act:
            nav_map_by_ts[m_ts.group(1)] = m_act.group(1)

    parsed: List[Dict[str, Any]] = []
    for path in paths:
        ts_dt = _parse_filename_ts(path)
        if ts_dt is None:
            continue
        with open(path, "r", errors="ignore") as f:
            txt = f.read()

        m_act = _ACTIVE_MAP_RE.search(txt)
        m_mask = _MASK_MAP_RE.search(txt)
        map_name = None
        if m_act:
            map_name = m_act.group(1)
        elif m_mask:
            map_name = m_mask.group(1)
        else:
            ts_str = _TS_RE.search(os.path.basename(path)).group(1)
            map_name = nav_map_by_ts.get(ts_str)

        timeouts: List[float] = []
        for m_to in _YIELD_TIMEOUT_RE.finditer(txt):
            timeouts.append(float(m_to.group(1)))

        yields: List[Dict[str, Any]] = []
        for m_y in _YIELD_CMD_RE.finditer(txt):
            yt = float(m_y.group(1))
            cause = m_y.group(2).lower()
            ox = float(m_y.group(3))
            oy = float(m_y.group(4))
            timed_out = any(0.0 <= (to_t - yt) <= 5.0 for to_t in timeouts)
            yields.append(
                {
                    "t": yt,
                    "cause": cause,
                    "x": ox,
                    "y": oy,
                    "timed_out": timed_out,
                    "weight": 1.25 if timed_out else 1.0,
                }
            )

        dyn_obs_events: List[Tuple[float, float]] = []
        for m_d in _TELEMETRY_DYN_RE.finditer(txt):
            dyn_obs_events.append((float(m_d.group(1)), float(m_d.group(2))))

        parsed.append(
            {
                "path": path,
                "ts": ts_dt,
                "is_benchmark": os.path.basename(path).startswith("benchmark_"),
                "map_name": map_name,
                "yields": yields,
                "timeout_count": len(timeouts),
                "dyn_obs_events": dyn_obs_events,
            }
        )
    return parsed


def _match_map_by_bbox(pts: np.ndarray, bundles: Dict[str, Dict[str, Any]]) -> Optional[str]:
    if len(pts) == 0:
        return None
    x_min, y_min = np.min(pts, axis=0)
    x_max, y_max = np.max(pts, axis=0)
    best_map = None
    best_score = float("inf")
    for mname, b in bundles.items():
        bx0, bx1, by0, by1 = b["bbox"]
        margin = 0.75
        if x_min >= bx0 - margin and x_max <= bx1 + margin and y_min >= by0 - margin and y_max <= by1 + margin:
            area = max(0.1, (bx1 - bx0) * (by1 - by0))
            if area < best_score:
                best_score = area
                best_map = mname
    return best_map


def _project_points_to_edges(
    pts: np.ndarray,
    p0: np.ndarray,
    p1: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Project (N, 2) world points to nearest edge in (E, 2) segment list."""
    n_pts = len(pts)
    if n_pts == 0 or len(p0) == 0:
        return np.empty(0, dtype=np.int32), np.empty(0, dtype=np.float32)

    ab = p1 - p0  # (E, 2)
    ab2 = np.sum(ab * ab, axis=1) + 1e-12  # (E,)
    idx_out = np.empty(n_pts, dtype=np.int32)
    dist_out = np.empty(n_pts, dtype=np.float32)

    chunk_sz = 400
    for start in range(0, n_pts, chunk_sz):
        end = min(n_pts, start + chunk_sz)
        c = pts[start:end]  # (C, 2)
        ap = c[:, None, :] - p0[None, :, :]  # (C, E, 2)
        t = np.clip(np.sum(ap * ab[None, :, :], axis=2) / ab2[None, :], 0.0, 1.0)
        proj = p0[None, :, :] + t[:, :, None] * ab[None, :, :]
        d = np.linalg.norm(c[:, None, :] - proj, axis=2)
        idx = np.argmin(d, axis=1)
        idx_out[start:end] = idx
        dist_out[start:end] = d[np.arange(len(c)), idx]
    return idx_out, dist_out


def _point_to_all_edges_dist(pt: Tuple[float, float], p0: np.ndarray, p1: np.ndarray) -> np.ndarray:
    ab = p1 - p0
    ab2 = np.sum(ab * ab, axis=1) + 1e-12
    ap = np.array([pt[0], pt[1]], dtype=np.float32)[None, :] - p0
    t = np.clip(np.sum(ap * ab, axis=1) / ab2, 0.0, 1.0)
    proj = p0 + t[:, None] * ab
    return np.linalg.norm(np.array([pt[0], pt[1]], dtype=np.float32)[None, :] - proj, axis=1)


def _lookup_dyn_obs(t_sec: float, dyn_events: List[Tuple[float, float]]) -> float:
    if not dyn_events:
        return 0.0
    best_dt = 0.65
    best_val = 0.0
    for dt_ev, val in dyn_events:
        diff = abs(dt_ev - t_sec)
        if diff <= best_dt:
            best_dt = diff
            best_val = val
    return best_val


def _build_spatial_cells_for_run_subset(
    episodes: Sequence[Dict[str, Any]],
    yields: Sequence[Dict[str, Any]],
    cell_size: float = DEFAULT_CELL_SIZE_M,
) -> List[Dict[str, float]]:
    """Aggregate episodes and Commanded YIELD coordinates into 0.40 m spatial grid cells."""
    cells: Dict[Tuple[int, int], Dict[str, float]] = {}

    def _get_cell(cx_i: int, cy_i: int) -> Dict[str, float]:
        key = (cx_i, cy_i)
        if key not in cells:
            cells[key] = {
                "x": round((cx_i + 0.5) * cell_size, 4),
                "y": round((cy_i + 0.5) * cell_size, 4),
                "visits": 0.0,
                "slowdown_sum": 0.0,
                "yield_count": 0.0,
                "person_sum": 0.0,
                "drift_sum": 0.0,
            }
        return cells[key]

    for ep in episodes:
        ix = int(math.floor(ep["mid_x"] / cell_size))
        iy = int(math.floor(ep["mid_y"] / cell_size))
        c = _get_cell(ix, iy)
        c["visits"] += 1.0
        c["slowdown_sum"] += ep["slowdown_ratio"]
        c["person_sum"] += ep["person_density"]
        c["drift_sum"] += ep["drift_rate"]

    for yev in yields:
        ix = int(math.floor(yev["x"] / cell_size))
        iy = int(math.floor(yev["y"] / cell_size))
        c = _get_cell(ix, iy)
        c["yield_count"] += yev["weight"]

    out: List[Dict[str, float]] = []
    for c in cells.values():
        vis = c["visits"]
        out.append(
            {
                "x": c["x"],
                "y": c["y"],
                "visits": round(vis, 3),
                "slowdown_mean": round(c["slowdown_sum"] / max(1.0, vis), 4) if vis > 0 else 1.0,
                "yield_count": round(c["yield_count"], 3),
                "person_mean": round(c["person_sum"] / max(1.0, vis), 4) if vis > 0 else 0.0,
                "drift_mean": round(c["drift_sum"] / max(1.0, vis), 4) if vis > 0 else 0.0,
            }
        )
    return out


def _structural_prior_multiplier(geom_row: np.ndarray) -> float:
    """Calibrated unvisited physical congestion prior in [1.00, 1.35] from morphology."""
    min_clr = float(geom_row[1])
    frac_door = float(geom_row[3])
    frac_corr = float(geom_row[4])
    clr_pen = float(np.clip((0.60 - min_clr) / 0.40, 0.0, 1.0))
    bottleneck = 0.35 * frac_door + 0.14 * frac_corr + 0.22 * clr_pen
    return float(np.clip(1.0 + 0.55 * bottleneck, 1.0, 1.35))


def build_dataset(
    ws_root: str = DEFAULT_WS_ROOT,
    dataset_out: Optional[str] = None,
    priors_out: Optional[str] = None,
    max_unvisited_per_large_map: int = 1200,
    seed: int = 42,
) -> Dict[str, Any]:
    """Ingest logs & maps, build edge congestion dataset, and export congestion_priors.json."""
    logs_dir = os.path.join(ws_root, "logs")
    models_dir = os.path.join(ws_root, "src", "agv_navigation", "models")
    dataset_out = dataset_out or os.path.join(ws_root, "ml_datasets", "edge_congestion_dataset.npz")
    priors_out = priors_out or os.path.join(models_dir, "congestion_priors.json")

    seg_model = _load_optional_segmenter(models_dir)
    bundles = load_all_map_bundles(ws_root, seg_model=seg_model)
    if not bundles:
        raise RuntimeError(f"No valid map bundles found in {ws_root}")

    hw_logs = parse_runner_and_hw_logs(logs_dir)
    csv_files = sorted(glob.glob(os.path.join(logs_dir, "navigation_run_*.csv")))

    run_records: List[Dict[str, Any]] = []
    observed_edges_by_map: Dict[str, set] = {m: set() for m in bundles}

    for run_idx, csv_path in enumerate(csv_files):
        cts = _parse_filename_ts(csv_path)
        paired_log = None
        if cts is not None and hw_logs:
            cand = min(hw_logs, key=lambda h: abs((cts - h["ts"]).total_seconds()))
            if abs((cts - cand["ts"]).total_seconds()) <= 30.0:
                paired_log = cand

        with open(csv_path, "r", encoding="utf-8", errors="ignore") as f:
            reader = csv.DictReader(f)
            nav_rows = [r for r in reader if r.get("state") in ("NAVIGATING", "YIELDING")]

        if not nav_rows:
            continue

        pts = np.array([[float(r["map_x"]), float(r["map_y"])] for r in nav_rows], dtype=np.float32)
        map_name = paired_log["map_name"] if (paired_log and paired_log["map_name"] in bundles) else None
        if map_name is None:
            map_name = _match_map_by_bbox(pts, bundles)
        if map_name is None or map_name not in bundles:
            continue

        # Also read paired navigation_run_*.log if present (for cross-check metadata)
        nav_log_path = os.path.splitext(csv_path)[0] + ".log"
        nav_log_drift_hits = 0
        if os.path.exists(nav_log_path):
            with open(nav_log_path, "r", errors="ignore") as nf:
                nav_log_drift_hits = nf.read().count("[ML_DRIFT]")

        bundle = bundles[map_name]
        is_sim = (
            (paired_log is not None and paired_log["is_benchmark"])
            or (map_name in SIM_MAPS)
            or (float(nav_rows[0]["ros_time_sec"]) < 1e6)
        )
        nominal_speed = 0.55 if is_sim else 0.45

        edge_idx, edge_dist = _project_points_to_edges(pts, bundle["p0"], bundle["p1"])

        # Group contiguous poses on the same edge within <= 2.5s into traversal episodes
        raw_episodes: List[Tuple[int, List[int]]] = []
        cur_rows: List[int] = []
        prev_e = -1
        prev_t = -1e18
        for i, row in enumerate(nav_rows):
            if edge_dist[i] > 0.65:
                if cur_rows:
                    raw_episodes.append((prev_e, cur_rows))
                    cur_rows = []
                prev_e = -1
                continue
            t_sec = float(row["ros_time_sec"])
            e_id = int(edge_idx[i])
            if e_id == prev_e and (t_sec - prev_t) <= 2.5:
                cur_rows.append(i)
            else:
                if cur_rows:
                    raw_episodes.append((prev_e, cur_rows))
                cur_rows = [i]
            prev_e = e_id
            prev_t = t_sec
        if cur_rows:
            raw_episodes.append((prev_e, cur_rows))

        if not raw_episodes:
            continue

        # Attribute Commanded YIELD events from paired hardware/benchmark log to nearby edges (<= 0.85m)
        run_yields = paired_log["yields"] if paired_log else []
        ep_yield_weights = np.zeros(len(raw_episodes), dtype=np.float32)
        ep_edge_indices = np.array([e_id for e_id, _ in raw_episodes], dtype=np.int32)
        ep_p0 = bundle["p0"][ep_edge_indices]
        ep_p1 = bundle["p1"][ep_edge_indices]

        for yev in run_yields:
            yd_ep = _point_to_all_edges_dist((yev["x"], yev["y"]), ep_p0, ep_p1)
            temporal_cands: List[Tuple[float, int]] = []
            for k, (_, row_ids) in enumerate(raw_episodes):
                if yd_ep[k] <= 0.85:
                    t0 = float(nav_rows[row_ids[0]]["ros_time_sec"])
                    t1 = float(nav_rows[row_ids[-1]]["ros_time_sec"])
                    dt_y = max(0.0, max(t0 - yev["t"], yev["t"] - t1))
                    if dt_y <= 2.5:
                        temporal_cands.append((dt_y + 0.1 * float(yd_ep[k]), k))
            if temporal_cands:
                temporal_cands.sort()
                ep_yield_weights[temporal_cands[0][1]] += float(yev["weight"])
            else:
                near = np.where(yd_ep <= 0.85)[0]
                if len(near) > 0:
                    best_k = int(near[int(np.argmin(yd_ep[near]))])
                    ep_yield_weights[best_k] += float(yev["weight"]) / float(min(3, len(near)))

        has_person_col = "ml_person_count" in nav_rows[0]
        has_drift_col = "drift_score" in nav_rows[0]
        dyn_events = paired_log["dyn_obs_events"] if paired_log else []

        run_episodes: List[Dict[str, Any]] = []
        for k, (e_id, row_ids) in enumerate(raw_episodes):
            observed_edges_by_map[map_name].add(e_id)
            vxs = [abs(float(nav_rows[j]["ekf_vx"])) for j in row_ids]
            actual_speed = float(np.mean(vxs))
            slowdown_ratio = float(np.clip(nominal_speed / max(actual_speed, 0.05), 1.0, 3.0))

            if has_person_col:
                persons = [float(nav_rows[j].get("ml_person_count") or 0.0) for j in row_ids]
            elif dyn_events:
                persons = [_lookup_dyn_obs(float(nav_rows[j]["ros_time_sec"]), dyn_events) for j in row_ids]
            else:
                persons = [0.0]

            if has_drift_col:
                drifts = [float(nav_rows[j].get("drift_score") or 0.0) for j in row_ids]
            else:
                drifts = [0.0]

            scans = [float(nav_rows[j]["min_scan_dist_m"]) for j in row_ids]
            mid_x = float(np.mean([float(nav_rows[j]["map_x"]) for j in row_ids]))
            mid_y = float(np.mean([float(nav_rows[j]["map_y"]) for j in row_ids]))

            yield_rate = float(ep_yield_weights[k])
            person_density = float(np.mean(persons))
            drift_rate = float(np.mean(drifts))
            min_scan = float(np.min(scans))

            target_mult = float(
                np.clip(
                    0.55 * slowdown_ratio
                    + 0.45 * (1.0 + min(2.0, 0.60 * yield_rate + 0.25 * person_density + 0.15 * drift_rate)),
                    1.0,
                    4.0,
                )
            )

            run_episodes.append(
                {
                    "run_id": run_idx,
                    "csv_name": os.path.basename(csv_path),
                    "map_name": map_name,
                    "edge_idx": e_id,
                    "mid_x": mid_x,
                    "mid_y": mid_y,
                    "n_rows": len(row_ids),
                    "actual_speed_mps": actual_speed,
                    "slowdown_ratio": slowdown_ratio,
                    "yield_rate": yield_rate,
                    "person_density": person_density,
                    "min_scan_dist_m": min_scan,
                    "drift_rate": drift_rate,
                    "target_multiplier": target_mult,
                    "nav_log_drift_hits": nav_log_drift_hits,
                }
            )

        run_records.append(
            {
                "run_id": run_idx,
                "csv_name": os.path.basename(csv_path),
                "map_name": map_name,
                "is_sim": is_sim,
                "episodes": run_episodes,
                "yields": run_yields,
            }
        )

    # Export full congestion_priors.json aggregating ALL runs per map
    priors_payload: Dict[str, Any] = {
        "cell_size_m": DEFAULT_CELL_SIZE_M,
        "sigma_m": DEFAULT_SIGMA_M,
        "maps": {},
    }
    for mname in sorted(bundles.keys()):
        m_runs = [r for r in run_records if r["map_name"] == mname]
        all_eps = [ep for r in m_runs for ep in r["episodes"]]
        all_yields = [y for r in m_runs for y in r["yields"]]
        cells = _build_spatial_cells_for_run_subset(all_eps, all_yields, cell_size=DEFAULT_CELL_SIZE_M)
        priors_payload["maps"][mname] = {
            "num_runs": len(m_runs),
            "num_episodes": len(all_eps),
            "num_yields": len(all_yields),
            "cells": cells,
        }

    os.makedirs(os.path.dirname(priors_out), exist_ok=True)
    with open(priors_out, "w", encoding="utf-8") as f:
        json.dump(priors_payload, f, indent=2)

    # Build Leave-One-Run-Out historical features for all observed episodes (zero leakage!)
    rt_helper = EdgeCostRuntime()
    X_list: List[np.ndarray] = []
    y_list: List[float] = []
    group_list: List[int] = []
    map_list: List[str] = []
    obs_list: List[bool] = []

    for r in run_records:
        mname = r["map_name"]
        bundle = bundles[mname]
        other_runs = [o for o in run_records if o["map_name"] == mname and o["run_id"] != r["run_id"]]
        other_eps = [ep for o in other_runs for ep in o["episodes"]]
        other_yields = [y for o in other_runs for y in o["yields"]]
        oof_cells = _build_spatial_cells_for_run_subset(other_eps, other_yields, cell_size=DEFAULT_CELL_SIZE_M)

        if oof_cells:
            rt_helper.priors = {
                mname: {
                    "xy": np.array([[c["x"], c["y"]] for c in oof_cells], dtype=np.float32),
                    "visits": np.array([c["visits"] for c in oof_cells], dtype=np.float32),
                    "slowdown_mean": np.array([c["slowdown_mean"] for c in oof_cells], dtype=np.float32),
                    "yield_count": np.array([c["yield_count"] for c in oof_cells], dtype=np.float32),
                    "person_mean": np.array([c["person_mean"] for c in oof_cells], dtype=np.float32),
                    "drift_mean": np.array([c["drift_mean"] for c in oof_cells], dtype=np.float32),
                }
            }
        else:
            rt_helper.priors = {}

        ep_eids = np.array([ep["edge_idx"] for ep in r["episodes"]], dtype=np.int32)
        ep_geom = bundle["geom_feats"][ep_eids]
        ep_p0 = bundle["p0"][ep_eids]
        ep_p1 = bundle["p1"][ep_eids]
        ep_hist = rt_helper.lookup_spatial_history_batch(
            mname, ep_p0[:, 0], ep_p0[:, 1], ep_p1[:, 0], ep_p1[:, 1]
        )
        ep_feats = np.hstack((ep_geom, ep_hist)).astype(np.float32)

        for idx_ep, ep in enumerate(r["episodes"]):
            X_list.append(ep_feats[idx_ep])
            y_list.append(ep["target_multiplier"])
            group_list.append(int(r["run_id"]))
            map_list.append(mname)
            obs_list.append(True)

    n_observed = len(X_list)

    # Add unvisited structural edge samples across ALL workspace maps (stratified on large maps)
    rng = np.random.default_rng(seed)
    next_group_id = (max(group_list) + 10) if group_list else 100

    for m_idx, mname in enumerate(sorted(bundles.keys())):
        bundle = bundles[mname]
        n_total_e = len(bundle["undir_edges"])
        visited_set = observed_edges_by_map[mname]
        unvisited = np.array([i for i in range(n_total_e) if i not in visited_set], dtype=np.int32)
        if len(unvisited) == 0:
            continue

        if len(unvisited) > max_unvisited_per_large_map:
            # Stratified selection by morphological regime (doorway / corridor / open) so tight bottlenecks are well-covered
            g_unv = bundle["geom_feats"][unvisited]
            is_door = g_unv[:, 3] >= 0.35
            is_corr = (~is_door) & (g_unv[:, 4] >= 0.35)
            is_open = (~is_door) & (~is_corr)
            chosen_parts = []
            quota = max_unvisited_per_large_map // 3
            for mask in (is_door, is_corr, is_open):
                pool = unvisited[mask]
                if len(pool) > quota:
                    chosen_parts.append(rng.choice(pool, size=quota, replace=False))
                else:
                    chosen_parts.append(pool)
            chosen = np.concatenate(chosen_parts)
            if len(chosen) < max_unvisited_per_large_map:
                rem = np.setdiff1d(unvisited, chosen, assume_unique=False)
                need = min(len(rem), max_unvisited_per_large_map - len(chosen))
                if need > 0:
                    chosen = np.concatenate((chosen, rng.choice(rem, size=need, replace=False)))
            unvisited = np.sort(chosen)

        mids = 0.5 * (bundle["p0"][unvisited] + bundle["p1"][unvisited])
        bx0, bx1, by0, by1 = bundle["bbox"]
        tile_w = max(1.0, (bx1 - bx0) / 3.0)
        tile_h = max(1.0, (by1 - by0) / 3.0)

        for e_id, (mx, my) in zip(unvisited, mids):
            g_row = bundle["geom_feats"][int(e_id)]
            hist_zero = np.array([0.0, 1.0, 0.0, 0.0, 0.0], dtype=np.float32)
            feat = np.concatenate((g_row, hist_zero)).astype(np.float32)
            prior_y = _structural_prior_multiplier(g_row)

            tx = int(np.clip((mx - bx0) / tile_w, 0, 2))
            ty = int(np.clip((my - by0) / tile_h, 0, 2))
            grp = next_group_id + m_idx * 9 + tx * 3 + ty

            X_list.append(feat)
            y_list.append(prior_y)
            group_list.append(grp)
            map_list.append(mname)
            obs_list.append(False)

    X = np.vstack(X_list).astype(np.float32)
    y = np.array(y_list, dtype=np.float32)
    group_ids = np.array(group_list, dtype=np.int32)
    map_names = np.array(map_list, dtype=str)
    is_observed = np.array(obs_list, dtype=bool)
    feature_names = np.array(list(EDGE_FEATURE_NAMES), dtype=str)

    os.makedirs(os.path.dirname(dataset_out), exist_ok=True)
    np.savez(
        dataset_out,
        X=X,
        y=y,
        group_ids=group_ids,
        map_names=map_names,
        is_observed=is_observed,
        feature_names=feature_names,
    )

    summary = {
        "dataset_path": dataset_out,
        "priors_path": priors_out,
        "total_samples": int(len(y)),
        "observed_samples": int(n_observed),
        "structural_samples": int(len(y) - n_observed),
        "num_runs_ingested": len(run_records),
        "num_unique_groups": int(len(np.unique(group_ids))),
        "maps_observed": {
            m: int(np.sum((map_names == m) & is_observed))
            for m in sorted(bundles.keys())
        },
        "maps_structural": {
            m: int(np.sum((map_names == m) & (~is_observed)))
            for m in sorted(bundles.keys())
        },
        "target_stats_observed": {
            "min": round(float(np.min(y[is_observed])), 4),
            "median": round(float(np.median(y[is_observed])), 4),
            "mean": round(float(np.mean(y[is_observed])), 4),
            "p90": round(float(np.percentile(y[is_observed], 90)), 4),
            "max": round(float(np.max(y[is_observed])), 4),
        },
        "target_stats_structural": {
            "min": round(float(np.min(y[~is_observed])), 4),
            "median": round(float(np.median(y[~is_observed])), 4),
            "mean": round(float(np.mean(y[~is_observed])), 4),
            "max": round(float(np.max(y[~is_observed])), 4),
        },
    }
    print("[DATASET]", json.dumps(summary, indent=2))
    return summary


def main():
    parser = argparse.ArgumentParser(description="Build congestion-aware edge cost dataset.")
    parser.add_argument("--ws-root", default=DEFAULT_WS_ROOT)
    parser.add_argument("--out", default=None)
    parser.add_argument("--priors-out", default=None)
    parser.add_argument("--max-unvisited", type=int, default=1200)
    args = parser.parse_args()
    build_dataset(
        ws_root=args.ws_root,
        dataset_out=args.out,
        priors_out=args.priors_out,
        max_unvisited_per_large_map=args.max_unvisited,
    )


if __name__ == "__main__":
    main()
