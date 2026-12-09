import cv2
import numpy as np
import yaml
import json
import os
import sys
import argparse
import base64
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def _ensure_agv_navigation_on_path() -> None:
    """Ensure ``agv_navigation`` is importable from direct script, bridge, or ros2 launch."""
    try:
        import agv_navigation.ml_perception  # noqa: F401
        return
    except ImportError:
        pass

    here = Path(__file__).resolve()
    candidates = [
        here.parents[2] / "agv_navigation",  # <ws>/src/agv_navigation
    ]
    env_ws = os.environ.get("AMR_WS", "").strip()
    if env_ws:
        candidates.append(Path(env_ws) / "src" / "agv_navigation")
    candidates.append(Path.home() / "AMR" / "AMR-main" / "src" / "agv_navigation")

    for cand in candidates:
        if cand.is_dir() and str(cand) not in sys.path:
            sys.path.insert(0, str(cand))
            try:
                import agv_navigation.ml_perception  # noqa: F401
                return
            except ImportError:
                continue


_ensure_agv_navigation_on_path()

try:
    from agv_navigation.ml_perception.map_segmenter_runtime import (
        CLASS_CORRIDOR,
        CLASS_DOORWAY,
        CLASS_NON_TRAVERSABLE,
        CLASS_OPEN_ROOM,
        MapSegmenterRuntime,
    )
    from agv_navigation.ml_perception.edge_cost_runtime import EdgeCostRuntime
    _ML_MODULES_AVAILABLE = True
except ImportError:
    CLASS_NON_TRAVERSABLE = 0
    CLASS_CORRIDOR = 1
    CLASS_DOORWAY = 2
    CLASS_OPEN_ROOM = 3
    MapSegmenterRuntime = None  # type: ignore[assignment]
    EdgeCostRuntime = None  # type: ignore[assignment]
    _ML_MODULES_AVAILABLE = False


def _resolve_model_file(explicit_path: Optional[str], filename: str) -> Optional[str]:
    """Resolve an ML model or priors file from explicit path, source tree, or ament share dir."""
    if explicit_path:
        return explicit_path if os.path.exists(explicit_path) else None

    candidates: List[str] = []
    here = Path(__file__).resolve()
    candidates.append(str(here.parents[2] / "agv_navigation" / "models" / filename))

    try:
        import agv_navigation
        pkg_dir = Path(agv_navigation.__file__).resolve().parent
        candidates.append(str(pkg_dir.parent / "models" / filename))
    except Exception:
        pass

    try:
        from ament_index_python.packages import get_package_share_directory
        share_dir = get_package_share_directory("agv_navigation")
        candidates.append(os.path.join(share_dir, "models", filename))
    except Exception:
        pass

    env_ws = os.environ.get("AMR_WS", "").strip()
    if env_ws:
        candidates.append(os.path.join(env_ws, "src", "agv_navigation", "models", filename))
    candidates.append(str(Path.home() / "AMR" / "AMR-main" / "src" / "agv_navigation" / "models" / filename))

    for cand in candidates:
        if cand and os.path.exists(cand):
            return cand
    return None


def _zone_name_from_label(label: int, clearance_m: float) -> str:
    if label == CLASS_DOORWAY:
        return "doorway"
    if label == CLASS_CORRIDOR:
        return "corridor"
    if label == CLASS_OPEN_ROOM:
        return "open_room"
    if clearance_m < 0.42:
        return "doorway"
    if clearance_m < 0.85:
        return "corridor"
    return "open_room"


def _extract_doorway_portals(
    pred_mask: np.ndarray,
    dist_transform: np.ndarray,
    resolution: float,
    min_clearance: float,
    try_add_node,
) -> int:
    """Detect doorway blobs from semantic segmentation and add centroid + portal nodes."""
    door_u8 = (pred_mask == CLASS_DOORWAY).astype(np.uint8)
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(door_u8, connectivity=8)
    height, width = pred_mask.shape
    added = 0

    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < 4:
            continue

        ys, xs = np.where(labels == lbl)
        cx = int(round(float(centroids[lbl][0])))
        cy = int(round(float(centroids[lbl][1])))

        if not (0 <= cx < width and 0 <= cy < height and dist_transform[cy, cx] * resolution >= min_clearance):
            blob_clr = dist_transform[ys, xs] * resolution
            best_idx = int(np.argmax(blob_clr))
            if float(blob_clr[best_idx]) < min_clearance:
                continue
            cx = int(xs[best_idx])
            cy = int(ys[best_idx])

        if try_add_node(cx, cy):
            added += 1

        # Determine traversal axis via PCA + clearance-gradient probing (~0.40m)
        pts = np.column_stack((xs - np.mean(xs), ys - np.mean(ys))).astype(np.float64)
        if len(pts) >= 2:
            cov = np.cov(pts, rowvar=False)
            _, eigvecs = np.linalg.eigh(cov)
            axes = [eigvecs[:, 0], eigvecs[:, 1]]
        else:
            axes = [np.array([1.0, 0.0]), np.array([0.0, 1.0])]

        probe_px = 0.40 / resolution
        best_axis = axes[0]
        best_score = (-1.0, -1.0)
        for ax in axes:
            px_p = int(round(cx + ax[0] * probe_px))
            py_p = int(round(cy + ax[1] * probe_px))
            px_m = int(round(cx - ax[0] * probe_px))
            py_m = int(round(cy - ax[1] * probe_px))
            c_p = float(dist_transform[py_p, px_p] * resolution) if (0 <= px_p < width and 0 <= py_p < height) else 0.0
            c_m = float(dist_transform[py_m, px_m] * resolution) if (0 <= px_m < width and 0 <= py_m < height) else 0.0
            score = (min(c_p, c_m), c_p + c_m)
            if score > best_score:
                best_score = score
                best_axis = ax

        for sign in (-1.0, 1.0):
            for d_m in (0.40, 0.50, 0.30):
                d_px = d_m / resolution
                nx = int(round(cx + sign * best_axis[0] * d_px))
                ny = int(round(cy + sign * best_axis[1] * d_px))
                if 0 <= nx < width and 0 <= ny < height and dist_transform[ny, nx] * resolution >= min_clearance:
                    if try_add_node(nx, ny):
                        added += 1
                    break

    return added


def _sample_ml_guided_nodes(
    pred_mask: np.ndarray,
    seg_probs: np.ndarray,
    dist_transform: np.ndarray,
    resolution: float,
    min_clearance: float,
    step_c_px: int,
    step_m_px: int,
    step_o_px: int,
    try_add_node,
) -> None:
    """Sample doorway portals, corridor ridges + grid, open room grid, and transition zones."""
    height, width = pred_mask.shape
    edt_m = dist_transform * resolution

    # 1. Doorway portals
    _extract_doorway_portals(pred_mask, dist_transform, resolution, min_clearance, try_add_node)

    # 2. Corridor centerline ridge + grid fill with minimum spacing guard
    min_corr_spacing_px = max(1.0, 0.75 * float(step_c_px))
    ridge_spacing_px = max(1.0, float(step_c_px))
    cell_sz = max(1, int(math.ceil(max(min_corr_spacing_px, ridge_spacing_px))))
    corr_buckets: Dict[Tuple[int, int], List[Tuple[int, int]]] = {}

    def _near_corridor(px: int, py: int, min_dist_px: float) -> bool:
        bx, by = px // cell_sz, py // cell_sz
        min_d2 = min_dist_px * min_dist_px
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for ox, oy in corr_buckets.get((bx + dx, by + dy), ()):
                    if (px - ox) * (px - ox) + (py - oy) * (py - oy) < min_d2:
                        return True
        return False

    def _register_corridor(px: int, py: int) -> None:
        key = (px // cell_sz, py // cell_sz)
        corr_buckets.setdefault(key, []).append((px, py))

    # Include narrow passages (min_clearance <= c < 0.50m) that the segmenter may label as OPEN_ROOM
    # so tight aisles between furniture/walls never lose ridge/corridor connectivity.
    corridor_or_narrow = (pred_mask == CLASS_CORRIDOR) | (
        (edt_m >= min_clearance) & (edt_m < 0.50)
    )
    local_max = cv2.dilate(edt_m, np.ones((5, 5), dtype=np.uint8))
    ridge_mask = (
        corridor_or_narrow
        & (edt_m >= min_clearance)
        & (edt_m >= local_max - 0.5 * resolution)
    )
    ry, rx = np.where(ridge_mask)
    if len(rx) > 0:
        # Process highest-clearance ridge spine pixels first
        order = np.argsort(-edt_m[ry, rx], kind="stable")
        for idx in order:
            px = int(rx[idx])
            py = int(ry[idx])
            if not _near_corridor(px, py, ridge_spacing_px):
                if try_add_node(px, py):
                    _register_corridor(px, py)

    # Fill remaining corridor/narrow space at step_corridor
    for y in range(0, height, step_c_px):
        for x in range(0, width, step_c_px):
            if corridor_or_narrow[y, x] and edt_m[y, x] >= min_clearance:
                if not _near_corridor(x, y, min_corr_spacing_px):
                    if try_add_node(x, y):
                        _register_corridor(x, y)

    # 3. Open room grid
    for y in range(0, height, step_o_px):
        for x in range(0, width, step_o_px):
            if pred_mask[y, x] == CLASS_OPEN_ROOM:
                try_add_node(x, y)

    # 4. Transition zones (0.5 <= c <= 1.2 or low-confidence segmentation boundary)
    max_prob = np.max(seg_probs, axis=0)
    for y in range(0, height, step_m_px):
        for x in range(0, width, step_m_px):
            c = float(edt_m[y, x])
            if c >= min_clearance and ((0.5 <= c <= 1.2) or float(max_prob[y, x]) < 0.65):
                try_add_node(x, y)


def _snap_places_file(places_path: str, nodes: List[Dict[str, Any]]) -> int:
    """Re-snap each place's node_id to the closest node in the newly extracted graph."""
    if not os.path.exists(places_path) or not nodes:
        return 0
    try:
        with open(places_path, "r", encoding="utf-8") as f:
            places = json.load(f)
        if not isinstance(places, list):
            return 0
        updated = 0
        for place in places:
            if isinstance(place, dict) and "x" in place and "y" in place:
                px_w = float(place["x"])
                py_w = float(place["y"])
                best_node = min(
                    nodes,
                    key=lambda n: (n["x"] - px_w) ** 2 + (n["y"] - py_w) ** 2,
                )
                place["node_id"] = best_node["id"]
                updated += 1
        with open(places_path, "w", encoding="utf-8") as f:
            json.dump(places, f, indent=2)
        return updated
    except Exception as e:
        print(f"Note: Could not re-snap places file {places_path}: {e}")
        return 0


def bresenham_line(x0, y0, x1, y1):
    """Bresenham's Line Algorithm. Produces a list of tuples from start to end."""
    points = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    x, y = x0, y0
    sx = -1 if x0 > x1 else 1
    sy = -1 if y0 > y1 else 1
    if dx > dy:
        err = dx / 2.0
        while x != x1:
            points.append((x, y))
            err -= dy
            if err < 0:
                y += sy
                err += dx
            x += sx
    else:
        err = dy / 2.0
        while y != y1:
            points.append((x, y))
            err -= dx
            if err < 0:
                x += sx
                err += dy
            y += sy
    points.append((x, y))
    return points


def _sample_candidate_nodes(
    width: int,
    height: int,
    origin: List[float],
    resolution: float,
    dist_transform: np.ndarray,
    min_clearance: float,
    step_corridor: float,
    step_medium: float,
    step_open: float,
    use_ml_segmentation: bool,
    pred_mask: Optional[np.ndarray],
    seg_probs: Optional[np.ndarray],
) -> List[Tuple[int, int]]:
    """Sample traversable candidate pixels using ML-guided or clearance-based multi-resolution grids."""
    candidate_nodes: List[Tuple[int, int]] = []
    candidate_set = set()

    def try_add_node(px: int, py: int) -> bool:
        if 0 <= px < width and 0 <= py < height:
            if (px, py) not in candidate_set and dist_transform[py, px] * resolution >= min_clearance:
                candidate_set.add((px, py))
                candidate_nodes.append((px, py))
                return True
        return False

    step_c_px = max(1, int(round(step_corridor / resolution)))
    step_m_px = max(1, int(round(step_medium / resolution)))
    step_o_px = max(1, int(round(step_open / resolution)))

    if use_ml_segmentation and pred_mask is not None and seg_probs is not None:
        _sample_ml_guided_nodes(
            pred_mask=pred_mask,
            seg_probs=seg_probs,
            dist_transform=dist_transform,
            resolution=resolution,
            min_clearance=min_clearance,
            step_c_px=step_c_px,
            step_m_px=step_m_px,
            step_o_px=step_o_px,
            try_add_node=try_add_node,
        )
        return candidate_nodes

    # Legacy multi-resolution clearance sampling
    for y in range(0, height, step_o_px):
        for x in range(0, width, step_o_px):
            if dist_transform[y, x] * resolution > 2.0:
                try_add_node(x, y)

    for y in range(0, height, step_m_px):
        for x in range(0, width, step_m_px):
            c = dist_transform[y, x] * resolution
            if 1.0 <= c <= 2.0:
                try_add_node(x, y)

    for y in range(0, height, step_c_px):
        for x in range(0, width, step_c_px):
            c = dist_transform[y, x] * resolution
            if min_clearance <= c < 1.0:
                try_add_node(x, y)

    # Legacy hardcoded hospital doorway waypoints (only when ML segmentation is disabled/unavailable)
    if abs(width * resolution - 17.0) < 1.0 and abs(height * resolution - 13.0) < 1.0:
        print("Hospital environment detected (legacy mode). Adding hardcoded doorway transit waypoints...")
        hospital_waypoints = [
            # R1 (Patient Room 1)
            (-5.30, 0.0), (-5.30, 1.075), (-5.30, 1.60), (-6.0, 2.5), (-6.0, 4.5),
            # R2 (Patient Room 2)
            (-2.10, 0.0), (-2.10, 1.075), (-2.10, 1.60), (-3.2, 2.5), (-3.2, 4.5),
            # DR (Doctor's Room): Entry and West Aisle past desk to northern area
            (-1.00, 0.0), (-1.00, 1.075), (-1.00, 1.60), (-1.25, 2.40), (-1.25, 3.20), (-1.25, 4.00), (-0.30, 5.20),
            # LAB (Laboratory)
            ( 2.15, 0.0), ( 2.15, 1.075), ( 2.15, 1.60), ( 3.0, 2.8), ( 3.0, 4.5),
            # SC (Sample Collection): Entry and West Aisle past phlebotomy chair
            ( 5.30, 0.0), ( 5.30, 1.075), ( 5.30, 1.60), ( 5.08, 2.50), ( 5.08, 3.80), ( 6.0, 5.0),
            # PH (Pharmacy): Doorway and clear transit aisle between counter (X=-5.45) and wall (X=-4.60)
            (-5.10, 0.0), (-5.10, -1.075), (-5.10, -1.60),
            (-5.05, -2.20), (-5.05, -2.80), (-5.05, -3.40), (-5.05, -4.00), (-5.05, -4.60),
            (-5.60, -4.60), (-6.00, -4.60), (-6.00, -2.20),
            # RW (Reception & Waiting)
            (-1.95, 0.0), (-1.95, -1.075), (-1.95, -1.60), (-1.95, -3.0), (-1.95, -4.5),
            # NS (Nurses Station): Entry and Middle Aisle past cabinet
            ( 1.20, 0.0), ( 1.20, -1.075), ( 1.20, -1.60), ( 1.50, -2.50), ( 1.50, -3.50), ( 1.50, -4.80),
            # UT (Utility)
            ( 4.35, 0.0), ( 4.35, -1.075), ( 4.35, -1.60), ( 5.0, -2.5), ( 5.0, -4.5),
            # Toilet M: Doorway at X=7.15
            ( 7.15, 0.0), ( 7.15, -1.075), ( 7.15, -1.55), ( 7.15, -2.30),
            # Toilet F: Doorway from UT at X=6.325, Y=-4.45
            ( 5.50, -4.45), ( 5.90, -4.45), ( 6.325, -4.45), ( 6.70, -4.45), ( 7.00, -4.45), ( 7.00, -5.20),
            # Main South Entrance
            (-1.95, -5.20), (-1.95, -5.925),
        ]
        corridor_xs = [round(float(x), 2) for x in np.arange(-6.80, 6.81, 0.35)]
        if 0.0 not in corridor_xs:
            corridor_xs.append(0.0)
            corridor_xs.sort()
        for cx in corridor_xs:
            hospital_waypoints.append((cx, 0.0))
        for wx, wy in hospital_waypoints:
            gx = int(round((wx - origin[0]) / resolution))
            gy = int(round((wy - origin[1]) / resolution))
            py = (height - 1) - gy
            px = gx
            try_add_node(px, py)

    return candidate_nodes


def _compute_connected_components(valid_nodes: set, adj: Dict[int, Any]) -> List[set]:
    """Compute connected components via BFS over valid nodes."""
    visited = set()
    components: List[set] = []
    for i in valid_nodes:
        if i not in visited:
            comp = set()
            queue = [i]
            visited.add(i)
            while queue:
                curr = queue.pop(0)
                comp.add(curr)
                for neighbor in adj[curr]:
                    if neighbor not in visited:
                        visited.add(neighbor)
                        queue.append(neighbor)
            components.append(comp)
    return components


def extract_graph(
    map_yaml_path,
    robot_radius: float = 0.11,
    safety_margin: float = 0.13,
    global_search_radius: float = 2.0,
    step_corridor: float = 0.20,
    step_medium: float = 0.25,
    step_open: float = 0.35,
    max_neighbors: int = 0,
    min_density_multiplier: float = 2.0,
    output_json: str = None,
    output_vis: str = None,
    sync_default: bool = False,
    use_ml_segmentation: bool = True,
    use_congestion_costs: bool = True,
    congestion_weight: float = 1.0,
    segmenter_model_path: Optional[str] = None,
    edge_cost_model_path: Optional[str] = None,
    priors_path: Optional[str] = None,
) -> dict:
    """Extracts a >=2x-density topological navigation roadmap with k-NN LoS edge capping."""
    print(f"Loading map from {map_yaml_path}...")
    map_yaml_str = str(map_yaml_path)
    with open(map_yaml_str, 'r', encoding='utf-8') as f:
        map_info = yaml.safe_load(f)

    resolution = float(map_info['resolution'])
    origin = [float(x) for x in map_info['origin']]
    image_name = map_info['image']

    dir_name = os.path.dirname(map_yaml_str)
    if not dir_name:
        dir_name = '.'
    image_path = os.path.normpath(os.path.join(dir_name, image_name))
    if not os.path.exists(image_path) and os.path.basename(os.path.normpath(dir_name)) == 'yaml':
        base_dir = os.path.dirname(os.path.normpath(dir_name))
        alt_pgm = os.path.join(base_dir, 'pgm', os.path.basename(image_name))
        if os.path.exists(alt_pgm):
            image_path = alt_pgm

    map_base_name = os.path.splitext(os.path.basename(map_yaml_str))[0]

    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise ValueError(f"Could not read image: {image_path}")

    height, width = img.shape

    # Strict threshold: Only 254 (free space in ROS trinary) becomes 255.
    # ROS unknown space (205) and obstacles (0) become 0 (non-traversable).
    _, binary = cv2.threshold(img, 250, 255, cv2.THRESH_BINARY)

    # Distance transform
    print("Computing Distance Transform...")
    dist_transform = cv2.distanceTransform(binary, cv2.DIST_L2, 5)
    dist_transform_m = (dist_transform * resolution).astype(np.float32)

    min_clearance = float(robot_radius) + float(safety_margin)  # e.g. 0.24m

    pred_mask: Optional[np.ndarray] = None
    seg_probs: Optional[np.ndarray] = None
    ml_segmentation_used = False

    if use_ml_segmentation and _ML_MODULES_AVAILABLE and MapSegmenterRuntime is not None:
        try:
            seg_mp = _resolve_model_file(segmenter_model_path, "map_segmenter.npz")
            seg_rt = MapSegmenterRuntime(model_path=seg_mp)
            pred_mask, seg_probs = seg_rt.predict(img, resolution=resolution)
            ml_segmentation_used = bool(seg_rt.loaded)
            print(
                f"Map segmentation ({seg_rt.model_type}, loaded={seg_rt.loaded}) complete: "
                f"corridor={int((pred_mask == CLASS_CORRIDOR).sum())} px, "
                f"doorway={int((pred_mask == CLASS_DOORWAY).sum())} px, "
                f"open_room={int((pred_mask == CLASS_OPEN_ROOM).sum())} px"
            )
        except Exception as e:
            print(f"Note: ML map segmentation failed ({e}); falling back to legacy multi-resolution sampling.")
            pred_mask = None
            seg_probs = None
            ml_segmentation_used = False

    print("Generating Adaptive Multi-Resolution Grid...")
    baseline_nodes = _sample_candidate_nodes(
        width=width,
        height=height,
        origin=origin,
        resolution=resolution,
        dist_transform=dist_transform,
        min_clearance=min_clearance,
        step_corridor=0.40,
        step_medium=0.55,
        step_open=0.85,
        use_ml_segmentation=use_ml_segmentation,
        pred_mask=pred_mask,
        seg_probs=seg_probs,
    )
    baseline_count = len(baseline_nodes)
    required_min_nodes = int(math.ceil(float(min_density_multiplier) * baseline_count)) if min_density_multiplier > 0 else 0

    eff_step_c = float(step_corridor)
    eff_step_m = float(step_medium)
    eff_step_o = float(step_open)
    candidate_nodes = _sample_candidate_nodes(
        width=width,
        height=height,
        origin=origin,
        resolution=resolution,
        dist_transform=dist_transform,
        min_clearance=min_clearance,
        step_corridor=eff_step_c,
        step_medium=eff_step_m,
        step_open=eff_step_o,
        use_ml_segmentation=use_ml_segmentation,
        pred_mask=pred_mask,
        seg_probs=seg_probs,
    )

    # Mandate: enforce >= min_density_multiplier (default 2.0x) over the legacy 0.40/0.55/0.85 baseline
    while required_min_nodes > 0 and len(candidate_nodes) < required_min_nodes:
        next_c = max(resolution, round(eff_step_c * 0.85, 4))
        next_m = max(resolution, round(eff_step_m * 0.85, 4))
        next_o = max(resolution, round(eff_step_o * 0.85, 4))
        if (
            max(1, int(round(next_c / resolution))) == max(1, int(round(eff_step_c / resolution)))
            and max(1, int(round(next_m / resolution))) == max(1, int(round(eff_step_m / resolution)))
            and max(1, int(round(next_o / resolution))) == max(1, int(round(eff_step_o / resolution)))
        ):
            if eff_step_c <= resolution and eff_step_m <= resolution and eff_step_o <= resolution:
                break
            next_c = max(resolution, eff_step_c - resolution)
            next_m = max(resolution, eff_step_m - resolution)
            next_o = max(resolution, eff_step_o - resolution)
        eff_step_c, eff_step_m, eff_step_o = next_c, next_m, next_o
        candidate_nodes = _sample_candidate_nodes(
            width=width,
            height=height,
            origin=origin,
            resolution=resolution,
            dist_transform=dist_transform,
            min_clearance=min_clearance,
            step_corridor=eff_step_c,
            step_medium=eff_step_m,
            step_open=eff_step_o,
            use_ml_segmentation=use_ml_segmentation,
            pred_mask=pred_mask,
            seg_probs=seg_probs,
        )

    print(
        f"Generated {len(candidate_nodes)} candidate nodes "
        f"(baseline={baseline_count}, ratio={len(candidate_nodes) / max(1, baseline_count):.2f}x, "
        f"steps={eff_step_c:.2f}/{eff_step_m:.2f}/{eff_step_o:.2f}m)."
    )

    # Build Graph using Fast Spatial Bucketing + Nearest-k LoS Edge Capping (O(N) edges)
    print("Connecting nodes using Line of Sight checks...")
    radius_px = global_search_radius / resolution
    cell_size = max(1.0, radius_px)
    grid_buckets: Dict[Tuple[int, int], List[int]] = {}

    for idx, (px, py) in enumerate(candidate_nodes):
        cell = (int(px // cell_size), int(py // cell_size))
        grid_buckets.setdefault(cell, []).append(idx)

    edges: List[Tuple[int, int, float]] = []
    adj: Dict[int, set] = {i: set() for i in range(len(candidate_nodes))}
    los_cache: Dict[Tuple[int, int], bool] = {}

    def _has_los(u: int, v: int, clearance_thresh: Optional[float] = None) -> bool:
        thresh = min_clearance if clearance_thresh is None else float(clearance_thresh)
        use_cache = clearance_thresh is None or math.isclose(thresh, min_clearance)
        pair = (u, v) if u < v else (v, u)
        if use_cache:
            cached = los_cache.get(pair)
            if cached is not None:
                return cached
        x0, y0 = candidate_nodes[u]
        x1, y1 = candidate_nodes[v]
        for (lx, ly) in bresenham_line(x0, y0, x1, y1):
            if lx < 0 or lx >= width or ly < 0 or ly >= height:
                if use_cache:
                    los_cache[pair] = False
                return False
            if dist_transform[ly, lx] * resolution < thresh:
                if use_cache:
                    los_cache[pair] = False
                return False
        if use_cache:
            los_cache[pair] = True
        return True

    def _add_edge(u: int, v: int, dist_px: float) -> None:
        if v not in adj[u]:
            adj[u].add(v)
            adj[v].add(u)
            a, b = (u, v) if u < v else (v, u)
            edges.append((a, b, dist_px * resolution))

    neigh_cap = int(max_neighbors) if max_neighbors and max_neighbors > 0 else 0

    for i, (x0, y0) in enumerate(candidate_nodes):
        cx, cy = int(x0 // cell_size), int(y0 // cell_size)
        nearby: List[Tuple[float, int]] = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for j in grid_buckets.get((cx + dx, cy + dy), ()):
                    if j == i:
                        continue
                    x1, y1 = candidate_nodes[j]
                    dist_px = math.hypot(x1 - x0, y1 - y0)
                    if dist_px <= radius_px:
                        nearby.append((dist_px, j))

        if neigh_cap > 0:
            nearby.sort(key=lambda item: item[0])
            local_quota = min(neigh_cap, max(4, neigh_cap // 2))
            sector_quota = max(1, neigh_cap - local_quota)
            selected = set()

            # 1. Reserve local_quota slots for the nearest valid LoS neighbors
            for dist_px, j in nearby:
                if len(selected) >= local_quota:
                    break
                if j in adj[i]:
                    selected.add(j)
                elif _has_los(i, j):
                    _add_edge(i, j, dist_px)
                    selected.add(j)

            # 2. Pick the longest valid LoS shortcut in each of sector_quota angular sectors over [-pi, +pi)
            if len(selected) < neigh_cap:
                sector_width = (2.0 * math.pi) / float(sector_quota)
                sector_buckets: List[List[Tuple[float, int]]] = [[] for _ in range(sector_quota)]
                for dist_px, j in nearby:
                    if j in selected:
                        continue
                    dist_m = dist_px * resolution
                    if dist_m < 0.50 or dist_m > global_search_radius + 1e-9:
                        continue
                    x1, y1 = candidate_nodes[j]
                    angle = math.atan2(y1 - y0, x1 - x0)
                    sec = int((angle + math.pi) / sector_width)
                    if sec < 0:
                        sec = 0
                    elif sec >= sector_quota:
                        sec = sector_quota - 1
                    sector_buckets[sec].append((dist_px, j))

                for sec in range(sector_quota):
                    if len(selected) >= neigh_cap:
                        break
                    candidates_sec = sector_buckets[sec]
                    if not candidates_sec:
                        continue
                    candidates_sec.sort(key=lambda item: item[0], reverse=True)
                    for dist_px, j in candidates_sec:
                        if j in adj[i]:
                            selected.add(j)
                            break
                        if _has_los(i, j):
                            _add_edge(i, j, dist_px)
                            selected.add(j)
                            break

            # 3. Fill any remaining budget up to neigh_cap with nearest remaining valid LoS neighbors
            for dist_px, j in nearby:
                if len(selected) >= neigh_cap:
                    break
                if j in selected:
                    continue
                if j in adj[i]:
                    selected.add(j)
                elif _has_los(i, j):
                    _add_edge(i, j, dist_px)
                    selected.add(j)
        else:
            for dist_px, j in nearby:
                if j <= i:
                    continue
                if _has_los(i, j):
                    _add_edge(i, j, dist_px)

    # Prune isolated nodes
    isolated = [i for i in range(len(candidate_nodes)) if len(adj[i]) == 0]
    valid_nodes = set(range(len(candidate_nodes))) - set(isolated)
    print(f"Pruned {len(isolated)} isolated nodes.")

    # Bridge disconnected components (e.g. from degree capping or narrow doorways with 0.18-0.20m clearance)
    components = _compute_connected_components(valid_nodes, adj)
    if len(components) > 1:
        bridge_thresholds: List[float] = [min_clearance]
        for relaxed in (0.20, 0.18):
            if relaxed >= robot_radius and relaxed < min_clearance - 1e-9:
                bridge_thresholds.append(relaxed)

        while len(components) > 1:
            components.sort(key=len, reverse=True)
            largest_cc = set(components[0])
            bridged_any = False
            for comp in components[1:]:
                bridge_candidates: List[Tuple[float, int, int]] = []
                for u in comp:
                    ux, uy = candidate_nodes[u]
                    for v in largest_cc:
                        vx, vy = candidate_nodes[v]
                        d_px = math.hypot(vx - ux, vy - uy)
                        if d_px <= radius_px:
                            bridge_candidates.append((d_px, u, v))
                bridge_candidates.sort(key=lambda item: item[0])
                for thresh in bridge_thresholds:
                    bridged_comp = False
                    for d_px, u, v in bridge_candidates:
                        if _has_los(u, v, clearance_thresh=thresh):
                            _add_edge(u, v, d_px)
                            largest_cc.update(comp)
                            bridged_any = True
                            bridged_comp = True
                            break
                    if bridged_comp:
                        break
            if not bridged_any:
                break
            components = _compute_connected_components(valid_nodes, adj)

    print(f"Found {len(components)} connected component(s).")
    if len(components) > 1:
        print(f"Keeping largest connected component ({len(max(components, key=len))} nodes).")
        largest_cc = max(components, key=len)
        valid_nodes = largest_cc

    print(f"Final graph has {len(valid_nodes)} nodes and {len([e for e in edges if e[0] in valid_nodes and e[1] in valid_nodes])} undirected edges.")

    # Relabel nodes to be sequential
    old_to_new = {}
    new_idx = 0
    for old_idx in sorted(list(valid_nodes)):
        old_to_new[old_idx] = new_idx
        new_idx += 1

    # Export to JSON
    json_graph = {
        "nodes": [],
        "edges": []
    }
    zone_counts = {"doorway": 0, "corridor": 0, "open_room": 0}
    node_zone_by_old_idx: Dict[int, str] = {}

    for old_idx in sorted(list(valid_nodes)):
        n = old_to_new[old_idx]
        px, py = candidate_nodes[old_idx]
        # Convert to ROS world coordinates (origin is bottom-left)
        wx = origin[0] + px * resolution
        wy = origin[1] + (height - py - 1) * resolution
        c = float(dist_transform[py, px] * resolution)
        lbl = int(pred_mask[py, px]) if pred_mask is not None else -1
        zone_type = _zone_name_from_label(lbl, c)
        zone_counts[zone_type] = zone_counts.get(zone_type, 0) + 1
        node_zone_by_old_idx[old_idx] = zone_type

        json_graph["nodes"].append({
            "id": f"N{n}",
            "x": round(wx, 4),
            "y": round(wy, 4),
            "px": int(px),
            "py": int(py),
            "clearance": round(c, 3),
            "zone_type": zone_type,
        })

    # Deduplicate undirected edges among valid_nodes
    valid_undir_edges: List[Tuple[int, int, float]] = []
    seen_undir = set()
    for u, v, weight in edges:
        if u in valid_nodes and v in valid_nodes:
            key = (u, v) if u <= v else (v, u)
            if key not in seen_undir:
                seen_undir.add(key)
                valid_undir_edges.append((u, v, float(weight)))

    # Score congestion multipliers using EdgeCostRuntime
    congestion_model_used = False
    mult_map: Dict[Tuple[str, str], float] = {}
    if use_congestion_costs and _ML_MODULES_AVAILABLE and EdgeCostRuntime is not None and valid_undir_edges:
        try:
            ec_mp = _resolve_model_file(edge_cost_model_path, "edge_cost_model.npz")
            pr_mp = _resolve_model_file(priors_path, "congestion_priors.json")
            cost_rt = EdgeCostRuntime(model_path=ec_mp, priors_path=pr_mp)
            congestion_model_used = bool(cost_rt.loaded)
            undir_dicts = [
                {"from": f"N{old_to_new[u]}", "to": f"N{old_to_new[v]}"}
                for u, v, _ in valid_undir_edges
            ]
            mult_map = cost_rt.score_graph_edges(
                nodes=json_graph["nodes"],
                edges=undir_dicts,
                dist_transform_m=dist_transform_m,
                resolution=resolution,
                origin=origin,
                width=width,
                height=height,
                seg_probs=seg_probs,
                map_name=map_base_name,
            )
            print(
                f"Edge congestion scoring ({cost_rt.model_type}, loaded={cost_rt.loaded}, "
                f"priors={len(cost_rt.priors)} maps) complete."
            )
        except Exception as e:
            print(f"Note: Edge congestion scoring failed ({e}); using base geometric distances.")
            mult_map = {}
            congestion_model_used = False

    exported_edges = set()
    edge_mults_for_vis: List[Tuple[int, int, float]] = []
    all_mults: List[float] = []

    for u, v, base_dist in valid_undir_edges:
        nid_u = f"N{old_to_new[u]}"
        nid_v = f"N{old_to_new[v]}"
        mult = float(mult_map.get((nid_u, nid_v), mult_map.get((nid_v, nid_u), 1.0))) if use_congestion_costs else 1.0
        eff_cost = base_dist * (1.0 + float(congestion_weight) * (mult - 1.0)) if use_congestion_costs else base_dist
        eff_cost = max(0.0001, eff_cost)
        edge_mults_for_vis.append((u, v, mult))
        all_mults.append(mult)

        # Forward edge
        edge_fwd = (nid_u, nid_v)
        if edge_fwd not in exported_edges:
            json_graph["edges"].append({
                "from": edge_fwd[0],
                "to": edge_fwd[1],
                "base_cost": round(base_dist, 4),
                "congestion_multiplier": round(mult, 4),
                "cost": round(eff_cost, 4),
            })
            exported_edges.add(edge_fwd)

        # Reverse edge
        edge_rev = (nid_v, nid_u)
        if edge_rev not in exported_edges:
            json_graph["edges"].append({
                "from": edge_rev[0],
                "to": edge_rev[1],
                "base_cost": round(base_dist, 4),
                "congestion_multiplier": round(mult, 4),
                "cost": round(eff_cost, 4),
            })
            exported_edges.add(edge_rev)

    mean_mult = round(float(np.mean(all_mults)), 4) if all_mults else 1.0
    max_mult = round(float(np.max(all_mults)), 4) if all_mults else 1.0

    norm_dir = os.path.normpath(dir_name)
    if os.path.basename(norm_dir) == 'yaml':
        base_map_dir = os.path.dirname(norm_dir)
        default_json_dir = os.path.join(base_map_dir, 'json') if base_map_dir else 'json'
        default_png_dir = os.path.join(base_map_dir, 'png') if base_map_dir else 'png'
    else:
        default_json_dir = dir_name
        default_png_dir = dir_name

    # Save target JSON
    json_path = output_json or os.path.join(default_json_dir, f"{map_base_name}_graph.json")
    os.makedirs(os.path.dirname(json_path) or '.', exist_ok=True)
    with open(json_path, 'w', encoding='utf-8') as f:
        json.dump(json_graph, f, indent=4)
    print(f"Graph exported to {json_path}")

    # Re-snap places JSON when writing the default <map_base_name>_graph.json (either implicitly or explicitly)
    default_named_json = os.path.join(default_json_dir, f"{map_base_name}_graph.json")
    if output_json is None or os.path.abspath(json_path) == os.path.abspath(default_named_json):
        places_path = os.path.join(default_json_dir, f"{map_base_name}_places.json")
        if os.path.exists(places_path):
            snapped = _snap_places_file(places_path, json_graph["nodes"])
            if snapped:
                print(f"Re-snapped {snapped} places in {places_path} to new graph nodes.")

    # Only overwrite warehouse_graph.json when explicitly requested (prevents cross-map pollution)
    if sync_default:
        default_graph_path = os.path.join(default_json_dir, "warehouse_graph.json")
        os.makedirs(os.path.dirname(default_graph_path) or '.', exist_ok=True)
        try:
            with open(default_graph_path, 'w', encoding='utf-8') as f:
                json.dump(json_graph, f, indent=4)
        except Exception as e:
            print(f"Note: Could not update default warehouse_graph.json: {e}")

    # Visualization
    vis_img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

    # Draw edges sorted by congestion multiplier so congested edges remain visible on top
    for u, v, mult in sorted(edge_mults_for_vis, key=lambda item: item[2]):
        pt1 = (candidate_nodes[u][0], candidate_nodes[u][1])
        pt2 = (candidate_nodes[v][0], candidate_nodes[v][1])
        if mult <= 1.15:
            color = (255, 160, 0)  # cyan/blue (BGR)
        elif mult <= 1.65:
            color = (0, 180, 255)  # amber (BGR)
        else:
            color = (0, 60, 255)   # red (BGR)
        cv2.line(vis_img, pt1, pt2, color, 1)

    # Draw nodes: highlight doorway nodes in green, others in red
    for u in valid_nodes:
        pt = (candidate_nodes[u][0], candidate_nodes[u][1])
        node_color = (0, 230, 80) if node_zone_by_old_idx.get(u) == "doorway" else (0, 0, 255)
        cv2.circle(vis_img, pt, 1, node_color, -1)

    vis_path = output_vis or os.path.join(default_png_dir, f"{map_base_name}_graph_vis.png")
    os.makedirs(os.path.dirname(vis_path) or '.', exist_ok=True)
    cv2.imwrite(vis_path, vis_img)
    print(f"Visualization saved to {vis_path}")

    # Base64 encoded PNG for web streaming
    _, buf = cv2.imencode('.png', vis_img)
    vis_b64 = base64.b64encode(buf.tobytes()).decode('utf-8')

    return {
        "ok": True,
        "map_name": map_base_name,
        "total_nodes": len(valid_nodes),
        "total_edges": len(json_graph["edges"]),
        "nodes": json_graph["nodes"],
        "edges": json_graph["edges"],
        "json_path": json_path,
        "vis_path": vis_path,
        "vis_image_b64": vis_b64,
        "metrics": {
            "resolution": resolution,
            "origin": origin,
            "width_px": width,
            "height_px": height,
            "real_width_m": round(width * resolution, 2),
            "real_height_m": round(height * resolution, 2),
            "robot_radius": robot_radius,
            "safety_margin": safety_margin,
            "min_clearance": min_clearance,
            "global_search_radius": global_search_radius,
            "max_neighbors": max_neighbors,
            "baseline_nodes": baseline_count,
            "min_density_multiplier": min_density_multiplier,
            "density_multiplier": round(len(valid_nodes) / max(1, baseline_count), 2),
            "effective_steps_m": [eff_step_c, eff_step_m, eff_step_o],
            "avg_connectivity": round(len(json_graph["edges"]) / max(1, len(valid_nodes)), 2),
            "connected_components": len(components),
            "ml_segmentation_used": ml_segmentation_used,
            "congestion_model_used": congestion_model_used,
            "zone_counts": zone_counts,
            "mean_congestion_multiplier": mean_mult,
            "max_congestion_multiplier": max_mult,
        }
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Extract Topological Graph from Occupancy Grid.")
    parser.add_argument("map_yaml", help="Path to the map .yaml file")
    parser.add_argument("--robot-radius", type=float, default=0.11, help="Robot footprint radius in meters")
    parser.add_argument("--safety-margin", type=float, default=0.13, help="Safety margin in meters")
    parser.add_argument("--search-radius", type=float, default=2.0, help="Line of sight connection radius in meters")
    parser.add_argument("--step-corridor", type=float, default=0.20, help="Corridor grid step in meters")
    parser.add_argument("--step-medium", type=float, default=0.25, help="Medium space grid step in meters")
    parser.add_argument("--step-open", type=float, default=0.35, help="Open space grid step in meters")
    parser.add_argument("--max-neighbors", type=int, default=0, help="LoS neighbors cap per node (0=uncapped)")
    parser.add_argument("--min-density-multiplier", type=float, default=2.0, help="Minimum node multiplier over 0.40/0.55/0.85 baseline")
    parser.add_argument("--sync-default", action="store_true", help="Also copy to warehouse_graph.json in map dir")
    parser.add_argument("--output", type=str, default=None, help="Output JSON path")
    parser.add_argument("--output-vis", type=str, default=None, help="Output visualization PNG path")
    parser.add_argument("--no-ml-segmentation", dest="use_ml_segmentation", action="store_false", default=True, help="Disable ML map segmentation")
    parser.add_argument("--no-congestion-costs", dest="use_congestion_costs", action="store_false", default=True, help="Disable ML edge congestion costs")
    parser.add_argument("--congestion-weight", type=float, default=1.0, help="Weight applied to (congestion_multiplier - 1.0)")
    args = parser.parse_args()

    extract_graph(
        args.map_yaml,
        robot_radius=args.robot_radius,
        safety_margin=args.safety_margin,
        global_search_radius=args.search_radius,
        step_corridor=args.step_corridor,
        step_medium=args.step_medium,
        step_open=args.step_open,
        max_neighbors=args.max_neighbors,
        min_density_multiplier=args.min_density_multiplier,
        output_json=args.output,
        output_vis=args.output_vis,
        sync_default=args.sync_default,
        use_ml_segmentation=args.use_ml_segmentation,
        use_congestion_costs=args.use_congestion_costs,
        congestion_weight=args.congestion_weight,
    )
