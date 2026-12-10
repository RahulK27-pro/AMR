"""End-to-end tests for ML Map Segmentation, Edge Congestion Costing,
Graph Extraction, and RouteRunner Congestion-Aware Dijkstra Routing.
"""

from collections import deque
import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
from PIL import Image
import pytest
from scipy.spatial import KDTree

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
MAPS_PKG_DIR = os.path.join(WS_ROOT, "src", "agv_description", "maps")
for _p in (PKG_SRC, MAPS_PKG_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from agv_navigation.ml_perception.map_segmenter_runtime import (
    CLASS_CORRIDOR,
    CLASS_DOORWAY,
    CLASS_NAMES,
    CLASS_NON_TRAVERSABLE,
    CLASS_OPEN_ROOM,
    MapSegmenterRuntime,
)
from agv_navigation.ml_perception.edge_cost_runtime import (
    EDGE_FEATURE_NAMES,
    MAX_MULTIPLIER,
    MIN_MULTIPLIER,
    EdgeCostRuntime,
)


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _synthetic_facility_grid() -> np.ndarray:
    """Create a synthetic occupancy grid with walls, open room, doorway, and corridor."""
    img = np.full((96, 112), 205, dtype=np.uint8)
    img[6:90, 6:106] = 0
    # Open room on the left (3.9m x 2.5m at 0.05m/px)
    img[10:86, 10:60] = 254
    # Corridor on the right (1.2m wide)
    img[36:60, 63:102] = 254
    # Narrow doorway pinch-point (0.80m wide) connecting room and corridor
    img[40:56, 60:63] = 254
    return img


# ── Test 1: Pure-NumPy MapSegmenterRuntime ───────────────────────────────────


def test_map_segmenter_pure_numpy_synthetic_and_real_maps(monkeypatch):
    """Verify MapSegmenterRuntime predicts all 4 classes on synthetic and real maps without torch."""
    monkeypatch.setitem(sys.modules, "torch", None)

    model_path = os.path.join(PKG_SRC, "models", "map_segmenter.npz")
    assert os.path.exists(model_path), f"Missing trained segmenter weights: {model_path}"

    rt = MapSegmenterRuntime(model_path)
    assert rt.loaded is True
    assert rt.model_type == "tiny_unet"
    assert tuple(rt.class_names) == (
        "NON_TRAVERSABLE",
        "CORRIDOR",
        "DOORWAY",
        "OPEN_ROOM",
    )
    assert tuple(CLASS_NAMES) == tuple(rt.class_names)

    # Synthetic doorway / corridor / open room grid
    synth = _synthetic_facility_grid()
    mask, probs = rt.predict(synth, resolution=0.05)
    assert mask.shape == synth.shape and mask.dtype == np.uint8
    assert probs.shape == (4, *synth.shape) and probs.dtype == np.float32
    assert np.all(np.isfinite(probs))
    assert np.allclose(probs.sum(axis=0), 1.0, atol=1e-4)
    assert mask[0, 0] == CLASS_NON_TRAVERSABLE
    assert mask[48, 35] == CLASS_OPEN_ROOM
    assert np.any(mask == CLASS_CORRIDOR)
    assert np.any(mask == CLASS_DOORWAY)

    # Real maps: hospital_map.pgm and hardware_map.pgm
    real_maps = [
        (os.path.join(MAPS_PKG_DIR, "pgm", "hospital_map.pgm"), True),
        (os.path.join(WS_ROOT, "maps", "pgm", "hardware_map.pgm"), False),
    ]
    for pgm_path, require_doorway in real_maps:
        assert os.path.exists(pgm_path), f"Missing real map image: {pgm_path}"
        arr = np.array(Image.open(pgm_path).convert("L"))
        rmask, rprobs = rt.predict(arr, resolution=0.05)
        assert rmask.shape == arr.shape and rmask.dtype == np.uint8
        assert rprobs.shape == (4, *arr.shape)
        assert np.all(np.isfinite(rprobs))
        assert np.allclose(rprobs.sum(axis=0), 1.0, atol=1e-4)
        assert np.all((rmask >= 0) & (rmask <= 3))
        assert np.any(rmask == CLASS_NON_TRAVERSABLE)
        assert np.any(rmask == CLASS_CORRIDOR)
        assert np.any(rmask == CLASS_OPEN_ROOM)
        if require_doorway:
            assert np.any(rmask == CLASS_DOORWAY)


# ── Test 2: Pure-NumPy EdgeCostRuntime ───────────────────────────────────────


def test_edge_cost_runtime_model_priors_and_fallback():
    """Verify EdgeCostRuntime loads model/priors, scores congested edges higher, and falls back cleanly."""
    model_path = os.path.join(PKG_SRC, "models", "edge_cost_model.npz")
    priors_path = os.path.join(PKG_SRC, "models", "congestion_priors.json")
    assert os.path.exists(model_path) and os.path.exists(priors_path)

    rt = EdgeCostRuntime(model_path, priors_path)
    assert rt.loaded is True
    assert rt.model_type in ("gbdt_ensemble", "tree_ensemble", "mlp", "ridge")
    assert len(rt.priors) >= 1
    assert "warehouse_map" in rt.priors or "prakash_room" in rt.priors

    # Feature order:
    # [edge_length_m, min_clearance_m, mean_clearance_m, frac_doorway, frac_corridor,
    #  frac_open_room, endpoint_degree_max, hist_visit_weight, hist_slowdown_ratio,
    #  hist_yield_rate, hist_person_density, hist_drift_rate]
    assert len(EDGE_FEATURE_NAMES) == 12
    open_clear = np.array(
        [0.85, 1.35, 1.45, 0.0, 0.05, 0.95, 6.0, 0.25, 1.02, 0.0, 0.0, 0.0],
        dtype=np.float32,
    )
    narrow_door_unvisited = np.array(
        [0.45, 0.22, 0.30, 0.85, 0.15, 0.0, 3.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        dtype=np.float32,
    )
    congested_edge = np.array(
        [0.45, 0.24, 0.32, 0.65, 0.35, 0.0, 4.0, 0.90, 1.85, 1.20, 0.95, 0.60],
        dtype=np.float32,
    )
    preds = rt.predict_edge_multipliers(np.vstack([open_clear, narrow_door_unvisited, congested_edge]))
    assert preds.shape == (3,)
    assert np.all((preds >= MIN_MULTIPLIER) & (preds <= MAX_MULTIPLIER))
    assert preds[1] > preds[0]
    assert preds[2] > preds[1]

    # Spatial priors lookup on a populated map & neutral fallback on an unpopulated map
    prior_map = next(iter(rt.priors.keys()))
    xy0 = rt.priors[prior_map]["xy"][0]
    hist = rt.lookup_spatial_history(prior_map, float(xy0[0]), float(xy0[1]), float(xy0[0]) + 0.4, float(xy0[1]))
    assert len(hist) == 5
    assert all(math.isfinite(float(v)) for v in hist)
    assert hist[0] > 0.0  # hist_visit_weight > 0 near observed cell

    neutral_hist = rt.lookup_spatial_history("unknown_map_name", 0.0, 0.0, 1.0, 0.0)
    assert neutral_hist == pytest.approx((0.0, 1.0, 0.0, 0.0, 0.0))

    # Graceful heuristic fallback when files are absent
    fb = EdgeCostRuntime(model_path="/nonexistent/edge_cost_model.npz", priors_path="/nonexistent/priors.json")
    assert fb.loaded is False
    assert fb.model_type == "heuristic"
    assert fb.priors == {}
    fb_preds = fb.predict_edge_multipliers(np.vstack([open_clear, congested_edge]))
    assert fb_preds.shape == (2,)
    assert np.all((fb_preds >= MIN_MULTIPLIER) & (fb_preds <= MAX_MULTIPLIER))
    assert fb_preds[1] > fb_preds[0]


# ── Test 3: End-to-End Graph Extraction with ML Segmentation & Congestion ────


def test_graph_extractor_ml_segmentation_and_place_reachability(tmp_path):
    """Verify extract_graph builds 1-component congestion-annotated graphs reaching all hospital places."""
    import graph_extractor

    hospital_yaml = os.path.join(MAPS_PKG_DIR, "yaml", "hospital_map.yaml")
    prakash_yaml = os.path.join(WS_ROOT, "maps", "yaml", "prakash_room.yaml")
    places_path = os.path.join(MAPS_PKG_DIR, "json", "hospital_map_places.json")
    assert os.path.exists(hospital_yaml)
    assert os.path.exists(prakash_yaml)
    assert os.path.exists(places_path)

    for map_label, yaml_path in [("hospital_map", hospital_yaml), ("prakash_room", prakash_yaml)]:
        out_json = str(tmp_path / f"{map_label}_graph.json")
        out_vis = str(tmp_path / f"{map_label}_vis.png")
        res = graph_extractor.extract_graph(
            yaml_path,
            output_json=out_json,
            output_vis=out_vis,
            sync_default=False,
            use_ml_segmentation=True,
            use_congestion_costs=True,
        )
        assert res["ok"] is True
        assert os.path.exists(out_json)
        assert os.path.exists(out_vis)
        assert res["metrics"]["connected_components"] == 1
        assert res["metrics"]["ml_segmentation_used"] is True
        assert res["metrics"]["congestion_model_used"] is True

        nodes = res["nodes"]
        edges = res["edges"]
        assert len(nodes) > 10
        assert len(edges) > 10

        # Verify exported graph forms 1 single connected component
        adj = {n["id"]: [] for n in nodes}
        for e in edges:
            adj[e["from"]].append(e["to"])
        start_id = nodes[0]["id"]
        visited = {start_id}
        q = deque([start_id])
        while q:
            cur = q.popleft()
            for nxt in adj[cur]:
                if nxt not in visited:
                    visited.add(nxt)
                    q.append(nxt)
        assert len(visited) == len(nodes), f"{map_label} exported graph is not 1 connected component"

        zones = {n.get("zone_type") for n in nodes}
        assert zones.issubset({"corridor", "doorway", "open_room"})
        assert "corridor" in zones
        if map_label == "hospital_map":
            assert "doorway" in zones

        mults = [float(e["congestion_multiplier"]) for e in edges]
        assert all(m >= 1.0 for m in mults)
        assert all("base_cost" in e and "cost" in e for e in edges)

        assert res["metrics"]["density_multiplier"] >= 2.0
        assert res["metrics"]["max_neighbors"] == 16
        assert res["metrics"]["min_clearance"] >= 0.24 - 1e-6

        if map_label == "hospital_map":
            with open(places_path, "r", encoding="utf-8") as f:
                places = json.load(f)
            assert len(places) > 0

            for place in places:
                px, py = float(place["x"]), float(place["y"])
                nearest = min(nodes, key=lambda n: (n["x"] - px) ** 2 + (n["y"] - py) ** 2)
                snap_dist = math.hypot(nearest["x"] - px, nearest["y"] - py)
                assert snap_dist <= 0.75, f"Place {place['id']} too far from graph ({snap_dist:.2f}m)"
                assert nearest["id"] in visited

    # Verify >=2x density mandate holds even when coarse legacy steps are explicitly passed
    coarse_res = graph_extractor.extract_graph(
        prakash_yaml,
        step_corridor=0.40,
        step_medium=0.55,
        step_open=0.85,
        output_json=str(tmp_path / "prakash_coarse_mandate.json"),
        output_vis=str(tmp_path / "prakash_coarse_mandate.png"),
        sync_default=False,
    )
    assert coarse_res["metrics"]["density_multiplier"] >= 2.0
    assert coarse_res["total_nodes"] >= 2 * coarse_res["metrics"]["baseline_nodes"]
    assert coarse_res["metrics"]["connected_components"] == 1


def test_graph_extractor_sector_shortcuts_and_wall_clearance(tmp_path):
    """Verify >=0.24m wall clearance and preservation of long-range angular-sector shortcuts under max_neighbors=12."""
    import graph_extractor

    room_yaml = os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")
    assert os.path.exists(room_yaml)

    capped = graph_extractor.extract_graph(
        room_yaml,
        max_neighbors=12,
        output_json=str(tmp_path / "room_capped12.json"),
        output_vis=str(tmp_path / "room_capped12.png"),
        sync_default=False,
    )
    assert capped["ok"] is True
    assert capped["metrics"]["connected_components"] == 1
    assert capped["metrics"]["min_clearance"] >= 0.24 - 1e-6
    assert all(float(n["clearance"]) >= 0.24 - 1e-6 for n in capped["nodes"])

    long_edges = [e for e in capped["edges"] if float(e["base_cost"]) >= 0.50]
    assert len(long_edges) > 0, "Expected long-range (>=0.50m) angular-sector shortcuts to survive max_neighbors=12"


def test_graph_extractor_equidistant_poisson_and_angular_chords(tmp_path):
    """Verify equidistant Poisson-disk sampling (no 0.05m clumps) and 8-nearest + 8-sector (45-deg) chords."""
    import graph_extractor

    # 1. Verify across real hardware and simulation maps that nodes are equidistant (no 0.05m clumps)
    #    and retain long-range 0.8-2.0m chords across multiple 45-deg angular sectors.
    for map_name, yaml_path in [
        ("my_room_map", os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")),
        ("hospital_map", os.path.join(MAPS_PKG_DIR, "yaml", "hospital_map.yaml")),
    ]:
        res = graph_extractor.extract_graph(
            yaml_path,
            output_json=str(tmp_path / f"{map_name}_poisson.json"),
            output_vis=str(tmp_path / f"{map_name}_poisson.png"),
            sync_default=False,
        )
        assert res["ok"] is True
        assert res["metrics"]["max_neighbors"] == 16
        assert res["metrics"]["connected_components"] == 1
        assert res["metrics"]["density_multiplier"] >= 2.0

        nodes = res["nodes"]
        edges = res["edges"]
        coords = np.array([[n["x"], n["y"]] for n in nodes], dtype=np.float64)
        dd, _ = KDTree(coords).query(coords, k=2)
        nn_dists = dd[:, 1]
        assert float(nn_dists.min()) >= 0.149, f"{map_name}: found clumped nodes at {nn_dists.min():.3f}m"
        assert float(np.percentile(nn_dists, 5)) >= 0.149, f"{map_name}: p5 NN distance too small"
        if map_name == "my_room_map":
            assert len(nodes) >= 85, f"Expected >= 85 equidistant nodes on my_room_map, got {len(nodes)}"
            assert float(np.percentile(nn_dists, 95)) <= 0.22, f"Unexpected >0.22m gap in {map_name}"

        # Verify 0.8-2.0m LoS chords exist and span >= 6 of the 8 45-deg angular sectors
        node_by_id = {n["id"]: n for n in nodes}
        chords = [e for e in edges if 0.80 <= float(e["base_cost"]) <= 2.0 + 1e-6]
        assert len(chords) > 0, f"{map_name}: expected 0.8-2.0m angular chords"
        sectors_hit = set()
        for e in chords:
            u = node_by_id[e["from"]]
            v = node_by_id[e["to"]]
            ang = math.atan2(v["y"] - u["y"], v["x"] - u["x"])
            sec = max(0, min(7, int((ang + math.pi) / (2.0 * math.pi / 8.0))))
            sectors_hit.add(sec)
        assert len(sectors_hit) >= 6, f"{map_name}: chords only hit {len(sectors_hit)}/8 angular sectors"

    # 2. Verify smooth clearance scaling: open-room nodes have larger NN spacing than narrow-corridor nodes
    hosp_nodes = json.loads((tmp_path / "hospital_map_poisson.json").read_text(encoding="utf-8"))["nodes"]
    hosp_coords = np.array([[n["x"], n["y"]] for n in hosp_nodes], dtype=np.float64)
    hosp_dd, _ = KDTree(hosp_coords).query(hosp_coords, k=2)
    corr_nn = [float(hosp_dd[i, 1]) for i, n in enumerate(hosp_nodes) if float(n["clearance"]) <= 0.40]
    open_nn = [float(hosp_dd[i, 1]) for i, n in enumerate(hosp_nodes) if float(n["clearance"]) >= 0.90]
    assert len(corr_nn) > 10 and len(open_nn) > 10
    assert float(np.median(open_nn)) > float(np.median(corr_nn))

    # 3. Verify non-ML fallback (use_ml_segmentation=False, e.g. bridge default) also uses Poisson-disk without 0.05m clumps
    no_ml = graph_extractor.extract_graph(
        os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml"),
        output_json=str(tmp_path / "my_room_no_ml_poisson.json"),
        output_vis=str(tmp_path / "my_room_no_ml_poisson.png"),
        sync_default=False,
        use_ml_segmentation=False,
    )
    assert no_ml["ok"] is True
    assert no_ml["metrics"]["connected_components"] == 1
    assert no_ml["metrics"]["density_multiplier"] >= 2.0
    no_ml_coords = np.array([[n["x"], n["y"]] for n in no_ml["nodes"]], dtype=np.float64)
    no_ml_dd, _ = KDTree(no_ml_coords).query(no_ml_coords, k=2)
    assert float(no_ml_dd[:, 1].min()) >= 0.149


def test_graph_extractor_compact_room_chord_cap_and_clearance(tmp_path):
    """Verify compact-room chord cap (<=0.87m on my_room_map) and >=0.27m clearance for >=0.78m chords."""
    import cv2
    import yaml
    import graph_extractor

    room_yaml = os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")
    res = graph_extractor.extract_graph(
        room_yaml,
        output_json=str(tmp_path / "my_room_capped.json"),
        output_vis=str(tmp_path / "my_room_capped.png"),
        sync_default=False,
    )
    assert res["ok"] is True
    assert res["metrics"]["connected_components"] == 1

    nodes = res["nodes"]
    edges = res["edges"]
    node_by_id = {n["id"]: n for n in nodes}

    # 1. All edges satisfy base_cost <= 0.87 + 1e-6 (eliminating 0.95-1.04m cross-room chords like N44->N39 and N9->N39)
    max_edge_cost = max(float(e["base_cost"]) for e in edges)
    assert max_edge_cost <= 0.87 + 1e-6, f"Expected compact-room max base_cost <= 0.87m, got {max_edge_cost:.4f}m"

    # 2. All chords with base_cost >= 0.78m maintain >= 0.27m EDT clearance along the segment
    with open(room_yaml, "r", encoding="utf-8") as f:
        map_info = yaml.safe_load(f)
    resolution = float(map_info["resolution"])
    pgm_path = os.path.join(WS_ROOT, "maps", "pgm", os.path.basename(map_info["image"]))
    img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
    _, binary = cv2.threshold(img, 250, 255, cv2.THRESH_BINARY)
    dist_transform = cv2.distanceTransform(binary, cv2.DIST_L2, 5)

    long_chords = [e for e in edges if float(e["base_cost"]) >= 0.78 - 1e-6]
    assert len(long_chords) > 0
    for e in long_chords:
        u = node_by_id[e["from"]]
        v = node_by_id[e["to"]]
        pts = graph_extractor.bresenham_line(u["px"], u["py"], v["px"], v["py"])
        min_clr = min(float(dist_transform[ly, lx] * resolution) for lx, ly in pts)
        assert min_clr >= 0.27 - 1e-6, (
            f"Long chord {e['from']}->{e['to']} ({e['base_cost']:.3f}m) skimmed wall at {min_clr:.4f}m < 0.27m"
        )


# ── Test 4: RouteRunner Congestion-Aware Dijkstra Ablation & Online Decay ────


def _install_diamond_graph(node, corridor_mult: float = 2.5, bypass_base: float = 3.0):
    """Install a diamond graph A -> B -> D (4.0m) vs A -> C -> D (2 * bypass_base)."""
    node.map_data = {
        "A": {
            "x": 0.0,
            "y": 0.0,
            "clearance": 0.60,
            "edges": [
                {"to_node": "B", "base_cost": 2.0, "distance_m": 2.0, "congestion_multiplier": corridor_mult},
                {"to_node": "C", "base_cost": bypass_base, "distance_m": bypass_base, "congestion_multiplier": 1.0},
            ],
        },
        "B": {
            "x": 2.0,
            "y": 0.0,
            "clearance": 0.25,
            "edges": [
                {"to_node": "A", "base_cost": 2.0, "distance_m": 2.0, "congestion_multiplier": corridor_mult},
                {"to_node": "D", "base_cost": 2.0, "distance_m": 2.0, "congestion_multiplier": corridor_mult},
            ],
        },
        "C": {
            "x": 2.0,
            "y": 2.24,
            "clearance": 1.20,
            "edges": [
                {"to_node": "A", "base_cost": bypass_base, "distance_m": bypass_base, "congestion_multiplier": 1.0},
                {"to_node": "D", "base_cost": bypass_base, "distance_m": bypass_base, "congestion_multiplier": 1.0},
            ],
        },
        "D": {
            "x": 4.0,
            "y": 0.0,
            "clearance": 0.60,
            "edges": [
                {"to_node": "B", "base_cost": 2.0, "distance_m": 2.0, "congestion_multiplier": corridor_mult},
                {"to_node": "C", "base_cost": bypass_base, "distance_m": bypass_base, "congestion_multiplier": 1.0},
            ],
        },
    }
    node.node_ids = list(node.map_data.keys())
    node.node_coords = np.array([[node.map_data[nid]["x"], node.map_data[nid]["y"]] for nid in node.node_ids])
    node.node_kdtree = KDTree(node.node_coords)
    node._online_edge_penalties.clear()
    node.blocked_edges.clear()


def test_route_runner_congestion_dijkstra_ablation_online_decay_and_reload(monkeypatch, tmp_path):
    """Verify RouteRunner static ablation, online yield penalty + tau decay, and model hot-reload."""
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    try:
        node.cmd_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
        node.mission_pub = SimpleNamespace(publish=lambda m: None)

        now_holder = [100.0]
        monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])

        # 1. Static congestion ablation on diamond graph
        _install_diamond_graph(node, corridor_mult=2.5, bypass_base=3.0)
        node.congestion_weight = 1.0

        node.enable_congestion_aware_routing = False
        assert node.calculate_dijkstra("A", "D") == ["A", "B", "D"]
        assert node.calculate_dijkstra_avoiding("A", "D", set(), set()) == ["A", "B", "D"]
        assert node._get_edge_cost("A", "B") == pytest.approx(2.0)

        node.enable_congestion_aware_routing = True
        assert node.calculate_dijkstra("A", "D") == ["A", "C", "D"]
        assert node.calculate_dijkstra_avoiding("A", "D", set(), set()) == ["A", "C", "D"]
        assert node._get_edge_cost("A", "B") == pytest.approx(2.0 * 2.5)

        # 2. Online yield congestion penalty switches route and decays with tau
        _install_diamond_graph(node, corridor_mult=1.0, bypass_base=2.5)  # 4.0m vs 5.0m
        node.online_yield_penalty = 0.75
        node.online_penalty_tau_sec = 20.0
        node.enable_congestion_aware_routing = True
        assert node.calculate_dijkstra("A", "D") == ["A", "B", "D"]

        node.current_x = 1.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.node_path = ["A", "B", "D"]
        pen_key = node._record_online_edge_congestion()
        assert pen_key == ("A", "B")
        assert ("A", "B") in node._online_edge_penalties
        # Now A->B costs 2.0 * (1 + 0.75) = 3.5m -> total A-B-D = 5.5m > A-C-D (5.0m)
        assert node.calculate_dijkstra("A", "D") == ["A", "C", "D"]

        # Goal callback must NOT clear online congestion memory across consecutive mission goals
        node.odom_ready = True
        monkeypatch.setattr(node, "update_robot_pose", lambda: True)
        goal_msg = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=4.0, y=0.0)))
        node.goal_callback(goal_msg)
        assert ("A", "B") in node._online_edge_penalties
        assert node.node_path == ["A", "C", "D"]

        # Advance time far past tau -> penalty decays below 1e-3, gets pruned, route reverts to A-B-D
        now_holder[0] = 300.0  # +200s = 10 * tau -> exp(-10) < 1e-4
        assert node.calculate_dijkstra("A", "D") == ["A", "B", "D"]
        assert ("A", "B") not in node._online_edge_penalties

        # Empty goal_sequence '[]' cancels mission and clears online penalties
        node.node_path = ["A", "B", "D"]
        node._record_online_edge_congestion()
        assert ("A", "B") in node._online_edge_penalties
        node.sequence_callback(String(data="[]"))
        assert node._online_edge_penalties == {}

        # Legacy graph scoring: missing congestion_multiplier gets populated by EdgeCostRuntime
        for edge in node.map_data["A"]["edges"]:
            edge["congestion_multiplier"] = None
        node._score_edge_multipliers(only_missing=True)
        for edge in node.map_data["A"]["edges"]:
            assert edge["congestion_multiplier"] is not None
            assert edge["congestion_multiplier"] >= 1.0

        # 3. Hot-reload of edge_cost_model.npz & congestion_priors.json via _reload_ml_models_cb
        # Create a small Ridge model in tmp_path that outputs a distinct high multiplier (~2.2)
        custom_edge_npz = str(tmp_path / "custom_edge_cost_model.npz")
        np.savez(
            custom_edge_npz,
            model_type=np.array("ridge"),
            mean=np.zeros(len(EDGE_FEATURE_NAMES), dtype=np.float32),
            std=np.ones(len(EDGE_FEATURE_NAMES), dtype=np.float32),
            coef=np.zeros(len(EDGE_FEATURE_NAMES), dtype=np.float32),
            intercept=np.array(2.2, dtype=np.float32),
        )
        node.set_parameters([Parameter("edge_cost_model_path", Parameter.Type.STRING, custom_edge_npz)])
        node._reload_ml_models_cb(String(data="unit_test_edge_reload"))
        assert node.edge_cost_runtime.loaded is True
        assert node.edge_cost_runtime.model_type == "ridge"
        for edge in node.map_data["A"]["edges"]:
            assert edge["congestion_multiplier"] == pytest.approx(2.2, abs=1e-4)
    finally:
        node.destroy_node()
