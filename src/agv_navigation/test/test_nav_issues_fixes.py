"""Unit tests covering path planning, YIELDING hysteresis/chatter, dynamic rerouting,
close-range LiDAR blind zones, recovery state labeling, goal preemption, and MPPI tuner gating.
"""

import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial import KDTree

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from agv_navigation.ml_perception.lidar_clustering import extract_lidar_clusters


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _make_node(monkeypatch, now_holder=None):
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    node.cmd_pub = SimpleNamespace(publish=lambda m: None)
    node.path_pub = SimpleNamespace(publish=lambda m: None)
    node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
    node.mission_pub = SimpleNamespace(publish=lambda m: None)
    node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
    node.obs_alert_pub = SimpleNamespace(publish=lambda m: None)
    node.ml_obs_pub = SimpleNamespace(publish=lambda m: None)
    node.health_ml_pub = SimpleNamespace(publish=lambda m: None)
    node.mppi_tuner_pub = SimpleNamespace(publish=lambda m: None)

    monkeypatch.setattr(node, "update_robot_pose", lambda: True)
    monkeypatch.setattr(node, "_check_wheel_slip", lambda: False)
    monkeypatch.setattr(node, "_check_runtime_map_consistency", lambda now: False)
    monkeypatch.setattr(node, "_check_ml_drift_and_slip", lambda now: False)
    if now_holder is not None:
        monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])
    return node


def _install_bypass_graph(node):
    """Install a 5-node graph with primary path N1-N2-N3-N4 and bypass N1-N5-N4."""
    node.map_data = {
        "N1": {
            "x": 0.0, "y": 0.0,
            "edges": [
                {"to_node": "N2", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "N5", "base_cost": 1.8, "distance_m": 1.8, "congestion_multiplier": 1.0},
            ],
        },
        "N2": {
            "x": 1.0, "y": 0.0,
            "edges": [
                {"to_node": "N1", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "N3", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
            ],
        },
        "N3": {
            "x": 2.0, "y": 0.0,
            "edges": [
                {"to_node": "N2", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "N4", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
            ],
        },
        "N4": {
            "x": 3.0, "y": 0.0,
            "edges": [
                {"to_node": "N3", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "N5", "base_cost": 1.8, "distance_m": 1.8, "congestion_multiplier": 1.0},
            ],
        },
        "N5": {
            "x": 1.5, "y": 1.6,
            "edges": [
                {"to_node": "N1", "base_cost": 1.8, "distance_m": 1.8, "congestion_multiplier": 1.0},
                {"to_node": "N4", "base_cost": 1.8, "distance_m": 1.8, "congestion_multiplier": 1.0},
            ],
        },
    }
    node.node_ids = list(node.map_data.keys())
    node.node_coords = np.array([[node.map_data[nid]["x"], node.map_data[nid]["y"]] for nid in node.node_ids])
    node.node_kdtree = KDTree(node.node_coords)
    node.static_wall_mask = None
    node._static_wall_edt = None
    node.enable_congestion_aware_routing = False
    node.blocked_edges.clear()
    node.hazard_zones.clear()


# ── Issue 1: YIELDING <-> NAVIGATING Chatter, Dwell, Hysteresis & Timeout Reset ─


def test_yielding_dwell_hysteresis_deterministic_rollouts_and_sustained_reset(monkeypatch):
    """Verify YIELDING uses deterministic rollouts, hysteresis + 5-tick dwell, and sustained progress reset."""
    now_holder = [100.0]
    node = _make_node(monkeypatch, now_holder)
    states_pub = []
    cmds = []
    reroutes = []
    try:
        _install_bypass_graph(node)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.45, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
        monkeypatch.setattr(node, "trigger_reroute", lambda: reroutes.append(now_holder[0]))

        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.dynamic_obstacles = []

        # Wide obstacle wall blocking path at x=0.28 -> all rollouts collide -> enters YIELDING
        node.obstacles = np.array(
            [[0.28, -0.35 + 0.07 * k] for k in range(11)],
            dtype=np.float32,
        )

        node.control_loop()
        assert node.state == "YIELDING"
        assert states_pub[-1] == "YIELDING"
        assert node.yield_start_time == pytest.approx(100.0)

        # While YIELDING, MPPI must NOT inject random sampling noise (even with narrow obstacle & large noise_w)
        normal_calls = []
        orig_normal = np.random.normal

        def _spy_normal(*args, **kwargs):
            normal_calls.append(args)
            return orig_normal(*args, **kwargs)

        monkeypatch.setattr(np.random, "normal", _spy_normal)
        node.noise_w = 1.5
        node.obstacles = np.array([[0.28, -0.04], [0.28, 0.0], [0.28, 0.04]], dtype=np.float32)
        now_holder[0] = 100.1
        node.control_loop()
        assert len(normal_calls) == 0
        assert node.state == "YIELDING"
        assert cmds[-1] == (0.0, 0.0)

        # Hysteresis check 1: obstacle at 0.18m lateral from path (outside NAVIGATING 0.16m, inside YIELDING 0.22m)
        node.obstacles = np.array([[0.45, 0.18], [0.46, 0.18], [0.47, 0.18]], dtype=np.float32)
        now_holder[0] = 100.2
        node.control_loop()
        assert node.state == "YIELDING"
        assert node._yield_clear_ticks == 0

        # Hysteresis check 2: obstacle at x=0.355m where deterministic rollout reaches x~0.19m (dist=0.165m:
        # outside collision_radius=0.145m, inside YIELDING hysteresis 0.195m) -> still held!
        node.obstacles = np.array([[0.355, -0.30], [0.355, 0.0], [0.355, 0.30]], dtype=np.float32)
        now_holder[0] = 100.25
        node.control_loop()
        assert node.state == "YIELDING"
        assert node._yield_clear_ticks == 0

        # Clear obstacle completely -> requires 5 consecutive clear ticks before resuming NAVIGATING
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        for tick in range(1, 5):
            now_holder[0] = 100.2 + 0.1 * tick
            node.control_loop()
            assert node.state == "YIELDING"
            assert node._yield_clear_ticks == tick
            assert cmds[-1] == (0.0, 0.0)

        # Interrupt with 1 blocked tick -> resets consecutive clear tick counter to 0
        node.obstacles = np.array([[0.45, 0.0], [0.45, 0.03], [0.45, -0.03]], dtype=np.float32)
        now_holder[0] = 100.7
        node.control_loop()
        assert node.state == "YIELDING"
        assert node._yield_clear_ticks == 0

        # Now 5 clean ticks -> exits YIELDING -> NAVIGATING on the 5th tick
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node._yield_reroute_attempts = 1
        node._yield_recovery_cycles = 1
        for tick in range(1, 5):
            now_holder[0] = 100.7 + 0.1 * tick
            node.control_loop()
            assert node.state == "YIELDING"

        now_holder[0] = 101.2
        node.control_loop()
        assert node.state == "NAVIGATING"
        assert states_pub[-1] == "NAVIGATING"
        # Momentary exit must NOT reset yield_start_time, _yield_reroute_attempts, or _yield_recovery_cycles
        assert node.yield_start_time == pytest.approx(100.0)
        assert node._yield_reroute_attempts == 1
        assert node._yield_recovery_cycles == 1

        # Re-block 0.2s later before moving >0.10m -> preserves yield_start_time=100.0 -> triggers reroute on timeout!
        node.noise_w = 0.24
        node.obstacles = np.array(
            [[0.28, -0.35 + 0.07 * k] for k in range(11)],
            dtype=np.float32,
        )
        now_holder[0] = 101.4
        node.control_loop()
        assert node.state == "YIELDING"
        assert node.yield_start_time == pytest.approx(100.0)
        assert node._yield_reroute_attempts == 1

        # Next tick in YIELDING sees elapsed = 101.5 - 100.0 = 1.5s >= 1.0s -> triggers reroute!
        now_holder[0] = 101.5
        node.control_loop()
        assert len(reroutes) == 1

        # Test sustained progress reset (time >= 1.5s in NAVIGATING)
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.state = "NAVIGATING"
        node.yield_start_time = 105.0
        node._yield_reroute_attempts = 1
        node._yield_recovery_cycles = 1
        node._yield_resume_time = 106.0
        node._yield_resume_pos = (0.0, 0.0)
        now_holder[0] = 107.0  # < 1.5s and moved=0 -> NOT reset
        node.control_loop()
        assert node.yield_start_time == pytest.approx(105.0)
        assert node._yield_reroute_attempts == 1
        now_holder[0] = 107.6  # >= 1.5s continuous clear -> resets all three
        node.control_loop()
        assert node.yield_start_time is None
        assert node._yield_reroute_attempts == 0
        assert node._yield_recovery_cycles == 0

        # Test sustained progress reset via >0.10m displacement
        node.yield_start_time = 110.0
        node._yield_reroute_attempts = 1
        node._yield_recovery_cycles = 1
        node._yield_resume_time = 111.0
        node._yield_resume_pos = (0.0, 0.0)
        node.current_x = 0.14  # moved > 0.10m
        now_holder[0] = 111.2
        node.control_loop()
        assert node.yield_start_time is None
        assert node._yield_reroute_attempts == 0
        assert node._yield_recovery_cycles == 0
    finally:
        node.destroy_node()


# ── Issue 2: Near-Goal Corridor Detection, Reroute Fallback, Lookahead & Abort ─


def test_corridor_analysis_near_goal_hazard_and_direct_blockage(monkeypatch):
    """Verify get_corridor_obstacle_analysis detects obstacles/hazards on the goal while ignoring minor side clutter."""
    now_holder = [200.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        node.static_wall_mask = None
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(11)]  # goal at (1.0, 0.0)

        # Minor side clutter 0.19m laterally off path near goal (<0.40m from goal), >0.30m from goal, no hazard -> ignored
        node.obstacles = np.array([
            [0.72, 0.19], [0.75, 0.19], [0.78, 0.19], [0.80, 0.19],
        ], dtype=np.float32)
        node.hazard_zones = []
        node._obstacle_blocking_path = False
        assert node.get_corridor_obstacle_analysis(lookahead_horizon=2.8) is None

        # Same region WITH active hazard zone on/around goal -> must NOT return None
        node.hazard_zones = [{"pos": (0.95, 0.0), "radius": 0.45, "expire_time": 230.0}]
        res_haz = node.get_corridor_obstacle_analysis(lookahead_horizon=2.8)
        assert res_haz is not None

        # Direct obstacle sitting right on the goal itself (without hazard_zones) -> must NOT return None
        node.hazard_zones = []
        node.obstacles = np.array([
            [0.92, -0.05], [0.95, 0.0], [0.98, 0.05], [1.00, 0.0],
        ], dtype=np.float32)
        res_goal = node.get_corridor_obstacle_analysis(lookahead_horizon=2.8)
        assert res_goal is not None
    finally:
        node.destroy_node()


def test_reroute_fallback_uses_unpruned_edge_passes_blocked_edges_and_aborts_blocked_goal(monkeypatch):
    """Verify fallback edge selection, blocked_edges forwarding, blocked target_node Dijkstra fix, and clean abort."""
    now_holder = [300.0]
    node = _make_node(monkeypatch, now_holder)
    states_pub = []
    missions_pub = []
    try:
        _install_bypass_graph(node)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: missions_pub.append(json.loads(m.data)))

        node.odom_ready = True
        node.current_x = 0.2
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "N4"
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        # Simulate string-pulled node_path that skipped N2, N3 while unpruned path preserved N1-N2-N3-N4
        node.node_path = ["N1", "N4"]
        node._unpruned_node_path = ["N1", "N2", "N3", "N4"]
        node.path_plan = [(0.2 + 0.1 * k, 0.0, 0.0) for k in range(29)]
        node.obstacles = np.array([[1.48, 0.0], [1.50, 0.02], [1.52, -0.02]], dtype=np.float32)

        # Force replan_around_obstacle to return False so trigger_reroute enters fallback
        monkeypatch.setattr(node, "replan_around_obstacle", lambda ox, oy, r_safe=0.42: False)
        seen_blocked_edges = []
        orig_plan_best = node._plan_best_node_path

        def _spy_plan_best(*args, **kwargs):
            seen_blocked_edges.append(set(kwargs.get("blocked_edges") or set()))
            return orig_plan_best(*args, **kwargs)

        monkeypatch.setattr(node, "_plan_best_node_path", _spy_plan_best)

        node.trigger_reroute()
        # Fallback must select (N2, N3) from unpruned path near (1.5, 0.0), NOT non-existent (N1, N4)
        assert ("N2", "N3") in node.blocked_edges
        assert ("N1", "N4") not in node.blocked_edges
        assert len(seen_blocked_edges) == 1
        assert ("N2", "N3") in seen_blocked_edges[0]
        # Rerouted path must go around via N5
        assert "N5" in node.node_path
        assert node.state == "NAVIGATING"

        # Verify _select_blocked_edge_near also selects from full graph when unpruned path is single-node/stale
        assert node._select_blocked_edge_near(1.5, 0.0, has_obstacle=True) in (("N2", "N3"), ("N3", "N2"))
        node._unpruned_node_path = ["N4"]
        node.node_path = ["N4"]
        assert node._select_blocked_edge_near(1.5, 0.0, has_obstacle=True) in (("N2", "N3"), ("N3", "N2"))

        # calculate_dijkstra_avoiding must NOT enter target_node when target_node is in blocked_nodes
        assert node.calculate_dijkstra_avoiding("N1", "N4", {"N4"}, set()) == []

        # When final_goal lies inside an active hazard zone (<0.28m), trigger_reroute aborts cleanly as OBSTACLE_BLOCKED
        node.state = "YIELDING"
        node.hazard_zones = [{"pos": (3.05, 0.05), "radius": 0.45, "expire_time": 330.0}]
        node.trigger_reroute()
        assert node.state == "IDLE"
        assert states_pub[-1] == "OBSTACLE_BLOCKED"
        assert missions_pub[-1]["state"] == "OBSTACLE_BLOCKED"
        assert node.path_plan == []

        # Also test 1 failed near-goal reroute where target_node itself is blocked (no pre-existing hazard zone)
        states_pub.clear()
        missions_pub.clear()
        _install_bypass_graph(node)
        node.state = "YIELDING"
        node.current_x = 2.6
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "N4"
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        node.node_path = ["N3", "N4"]
        node._unpruned_node_path = ["N3", "N4"]
        node.path_plan = [(2.6 + 0.08 * k, 0.0, 0.0) for k in range(6)]
        node.obstacles = np.array([[2.98, 0.0], [3.00, 0.02], [3.02, -0.02]], dtype=np.float32)
        node._yield_reroute_attempts = 0
        # Restore real replan_around_obstacle
        monkeypatch.undo()
        node._now_sec = lambda: now_holder[0]
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: missions_pub.append(json.loads(m.data)))
        node.cmd_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.trigger_reroute()
        assert node.state == "IDLE"
        assert states_pub[-1] == "OBSTACLE_BLOCKED"
        assert missions_pub[-1]["state"] == "OBSTACLE_BLOCKED"
    finally:
        node.destroy_node()


def test_lookahead_and_milestone_do_not_skip_loop_return_leg(monkeypatch):
    """Verify get_lookahead_target and milestone tracking do not skip across a loop onto the return leg."""
    now_holder = [400.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # Out-and-back loop path: outbound (0,0)->(0.6,0), turnaround apex (0.6,0), return leg (0.4,0.03)->(0.0,0.03)
        node.path_plan = [
            (0.0, 0.0, 0.0),
            (0.2, 0.0, 0.0),
            (0.4, 0.0, 0.0),
            (0.6, 0.0, math.pi),
            (0.4, 0.03, math.pi),
            (0.2, 0.03, math.pi),
            (0.0, 0.03, math.pi),
        ]
        node.current_x = 0.0
        node.current_y = 0.025  # Slightly closer to return point (0.0, 0.03) than (0.0, 0.0)!
        node.current_yaw = 0.0
        node.current_target_index = 0
        node._last_reroute_time = 0.0

        tgt_pt, tgt_idx = node.get_lookahead_target(lookahead_dist=0.90)
        # Must NOT skip current_target_index onto return leg (4..6) and must stop lookahead at apex idx 3!
        assert node.current_target_index <= 3
        assert tgt_idx == 3
        assert math.isclose(tgt_pt[0], 0.6, abs_tol=1e-6)

        # Once robot actually reaches apex idx 3, lookahead advances smoothly onto return leg
        node.current_x = 0.59
        node.current_y = 0.01
        node.current_target_index = 2
        tgt_pt2, tgt_idx2 = node.get_lookahead_target(lookahead_dist=0.35)
        assert node.current_target_index == 3
        assert tgt_idx2 >= 4

        # Milestone node sequential window must not skip directly to return node on tick 1
        node.map_data = {
            "A": {"x": 0.0, "y": 0.0, "edges": []},
            "B": {"x": 1.0, "y": 0.0, "edges": []},
            "C": {"x": 1.0, "y": 0.5, "edges": []},
            "D": {"x": 0.05, "y": 0.05, "edges": []},
        }
        node.node_path = ["A", "B", "C", "D"]
        node._visited_plan_nodes = set()
        node._next_plan_node_idx = 0
        node.current_x = 0.05
        node.current_y = 0.05
        node.current_yaw = 0.0
        node.state = "NAVIGATING"
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(11)]
        node.current_target_index = 0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (2.0, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
        node.control_loop()
        assert "A" in node._visited_plan_nodes
        assert "D" not in node._visited_plan_nodes
    finally:
        node.destroy_node()


# ── Issue 3: 0.115m LiDAR Self-Masking & Close-Range Lateral Proximity ─────────


def test_lidar_self_masking_and_close_proximity_blind_zone(monkeypatch):
    """Verify 0.15m obstacles survive clustering and are detected in front & lateral chassis proximity."""
    angles = np.linspace(-math.pi, math.pi - 2 * math.pi / 360.0, 360, dtype=np.float32)
    ranges = np.full(360, 5.0, dtype=np.float32)

    # Front obstacle at 0.15m (outside 0.115m chassis, previously dropped by r_loc < 0.160!)
    front_mask = np.abs(angles) <= math.radians(10.0)
    ranges[front_mask] = 0.15

    # Internal chassis reflection at 0.10m (must be masked by r_loc < 0.115)
    back_mask = np.abs(np.abs(angles) - math.pi) <= math.radians(5.0)
    ranges[back_mask] = 0.10

    # Wheel reflection at oy=0.13m, ox=0.0m (must stay masked by is_wheel)
    wheel_mask = np.abs(angles - math.pi / 2.0) <= math.radians(3.0)
    ranges[wheel_mask] = 0.13

    clusters, ext_local, ext_map = extract_lidar_clusters(
        ranges, angles, pose_x=0.0, pose_y=0.0, pose_yaw=0.0, range_min=0.08, range_max=8.0
    )
    assert len(ext_local) > 0
    r_ext = np.hypot(ext_local[:, 0], ext_local[:, 1])
    # 0.15m front obstacle preserved; 0.10m chassis & 0.13m wheel masked
    assert np.any((ext_local[:, 0] > 0.13) & (r_ext < 0.16))
    assert not np.any(r_ext < 0.115)
    assert not np.any(
        (np.abs(ext_local[:, 1]) >= 0.110)
        & (np.abs(ext_local[:, 1]) <= 0.165)
        & (np.abs(ext_local[:, 0]) <= 0.080)
    )

    # Check RouteRunner.check_proximity_and_clearance() across 0.15m front, diagonal, lateral, and doorway walls
    node = _make_node(monkeypatch, [500.0])
    try:
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0

        # 1. Directly ahead at 0.15m
        node.obstacles = np.array([[0.15, -0.01], [0.15, 0.01]], dtype=np.float32)
        d_front, d_rear = node.check_proximity_and_clearance()
        assert d_front == pytest.approx(0.15, abs=0.005)

        # 2. Front-diagonal shoulder at 0.155m (x=0.11, y=0.11)
        node.obstacles = np.array([[0.11, 0.11], [0.112, 0.11]], dtype=np.float32)
        d_front, _ = node.check_proximity_and_clearance()
        assert d_front < 0.165

        # 3. Lateral chassis shoulder at 0.155m (x=0.0, y=0.155)
        node.obstacles = np.array([[0.0, 0.155], [0.02, 0.155]], dtype=np.float32)
        d_front, _ = node.check_proximity_and_clearance()
        assert d_front < 0.165

        # 4. Internal chassis reflection (<0.115m) ignored; doorway wall at y=0.19m does not false-trigger
        node.obstacles = np.array([[0.10, 0.0], [0.10, 0.02], [0.0, 0.19], [0.05, 0.19]], dtype=np.float32)
        d_front, _ = node.check_proximity_and_clearance()
        assert d_front == 99.0
    finally:
        node.destroy_node()


# ── Issue 4: BACKUP Recovery State Labeling & Goal Preemption ────────────────


def test_backup_updates_state_to_recovery_and_goal_preemption_retains_ttl(monkeypatch, caplog):
    """Verify BACKUP publishes RECOVERY, goal_callback publishes PREEMPTED, logs abandoned goal, and retains TTL."""
    now_holder = [600.0]
    node = _make_node(monkeypatch, now_holder)
    states_pub = []
    missions_pub = []
    try:
        _install_bypass_graph(node)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: missions_pub.append(json.loads(m.data)))
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.14, 1.5))

        node.odom_ready = True
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.obstacles = np.empty((0, 2), dtype=np.float32)

        # Enter BACKUP from YIELDING -> state & /agv_state must become "RECOVERY", NOT stay "YIELDING"
        node.state = "YIELDING"
        node._recovery_phase = None
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(10)]
        node.control_loop()
        assert node._recovery_phase == "BACKUP"
        assert node.state == "RECOVERY"
        assert "RECOVERY" in states_pub
        assert states_pub[-1] == "RECOVERY"

        # Next tick in control_loop while state == "RECOVERY" must keep executing BACKUP (not early-return)
        now_holder[0] = 600.1
        cmds = []
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        node.control_loop()
        assert len(cmds) == 1 and cmds[-1][0] < 0.0
        assert node.state == "RECOVERY"

        # Set up active goal + unexpired & expired hazard_zones/blocked_edges, then preempt via goal_callback
        states_pub.clear()
        missions_pub.clear()
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.hazard_zones = [
            {"pos": (1.5, 0.0), "radius": 0.45, "expire_time": 620.0},  # unexpired
            {"pos": (0.5, 0.5), "radius": 0.45, "expire_time": 590.0},  # expired
        ]
        for e in node.map_data["N2"]["edges"]:
            if e["to_node"] == "N3":
                e["distance_m"] = 999.0
        for e in node.map_data["N3"]["edges"]:
            if e["to_node"] == "N2":
                e["distance_m"] = 999.0
        node.blocked_edges = {
            ("N2", "N3"): (1.0, 608.0),  # unexpired
            ("N1", "N2"): (1.0, 595.0),  # expired
        }
        node.map_data["N1"]["edges"][0]["distance_m"] = 999.0

        # Capture logger warnings to verify abandoned goal & remaining_dist are logged on preemption
        warn_logs = []
        orig_get_logger = node.get_logger
        orig_logger = orig_get_logger()
        logger_proxy = SimpleNamespace(
            info=orig_logger.info,
            error=orig_logger.error,
            warn=lambda m: (warn_logs.append(m), orig_logger.warn(m)),
        )
        monkeypatch.setattr(node, "get_logger", lambda: logger_proxy)

        new_goal = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=3.0, y=0.0)))
        node.goal_callback(new_goal)

        assert any("[BRAIN: PREEMPTED]" in w and "2.00" in w and "remaining_dist=" in w for w in warn_logs)

        # Verify PREEMPTED published on /agv_state BEFORE PLANNING/NAVIGATING, and NOT on /mission_progress
        assert "PREEMPTED" in states_pub
        assert states_pub.index("PREEMPTED") < states_pub.index("PLANNING") < states_pub.index("NAVIGATING")
        assert all(m.get("state") != "PREEMPTED" for m in missions_pub)

        # Unexpired hazard & blocked_edge retained; expired purged; new plan routes via N5!
        assert len(node.hazard_zones) == 1
        assert node.hazard_zones[0]["pos"] == (1.5, 0.0)
        assert ("N2", "N3") in node.blocked_edges
        assert ("N1", "N2") not in node.blocked_edges
        assert "N5" in node.node_path
    finally:
        node.destroy_node()


# ── Issue 5: MPPITunerRuntime Gating & Deadband Guard ────────────────────────


def test_mppi_tuner_gated_when_disabled_and_deadband_clamps_sub_0005(monkeypatch):
    """Verify MPPITunerRuntime is not loaded when disabled and sub-0.005 m/s wheel targets clamp to 0."""
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    info_logs = []
    orig_get_param = rr_mod.RouteRunner.get_parameter
    orig_logger_fn = rr_mod.RouteRunner.get_logger

    def _patched_get_param(self, name):
        if name == "enable_rl_mppi_tuner":
            return Parameter("enable_rl_mppi_tuner", Parameter.Type.BOOL, False)
        return orig_get_param(self, name)

    def _patched_get_logger(self):
        real_logger = orig_logger_fn(self)
        return SimpleNamespace(
            info=lambda m: (info_logs.append(m), real_logger.info(m)),
            warn=real_logger.warn,
            error=real_logger.error,
        )

    monkeypatch.setattr(rr_mod.RouteRunner, "get_parameter", _patched_get_param)
    monkeypatch.setattr(rr_mod.RouteRunner, "get_logger", _patched_get_logger)
    node = rr_mod.RouteRunner()
    try:
        assert node.enable_rl_mppi_tuner is False
        assert node.mppi_tuner.loaded is False
        assert node.mppi_tuner.model_path is None
        ml_ctrl_logs = [m for m in info_logs if "[ML_CONTROL]" in m]
        assert len(ml_ctrl_logs) == 1
        assert "Enabled=False" in ml_ctrl_logs[0]
        assert "Tuner=LOADED" not in ml_ctrl_logs[0]

        # Hot-reload while disabled must NOT load the tuner weights
        node._reload_ml_models_cb(String(data="test_disabled_reload"))
        assert node.mppi_tuner.loaded is False

        # Test tightened deadband clamping tiny sub-0.005 m/s wheel targets to zero
        cmds = []
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
        node.mission_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        monkeypatch.setattr(node, "update_robot_pose", lambda: True)
        monkeypatch.setattr(node, "_check_wheel_slip", lambda: False)
        monkeypatch.setattr(node, "_check_runtime_map_consistency", lambda now: False)
        monkeypatch.setattr(node, "_check_ml_drift_and_slip", lambda now: False)
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (2.0, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
        monkeypatch.setattr(node, "_now_sec", lambda: 700.0)

        node.odom_ready = True
        node.state = "NAVIGATING"
        node._recovery_phase = None
        node.active_detour = None
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.0, 0.0, 0.0), (0.15, 0.0, 0.0)]
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []

        # Simulate decelerating tail where slew_v ~ 0.003 m/s and slew_w ~ 0.02 rad/s (wheels < 0.005 m/s)
        node.ema_alpha_v = 0.05
        node.ema_alpha_w = 0.05
        node.last_target_v = 0.0
        node.last_target_w = 0.0
        node.last_cmd_v = 0.004
        node.last_cmd_w = 0.02
        node.decel_lim_v = 0.01  # max_dv = 0.001 -> slew_v = 0.003 < 0.005
        node.accel_lim_w = 0.05  # max_dw = 0.005 -> slew_w ~ 0.015 (0.12*w = 0.0018 < 0.005)
        node.control_loop()
        assert cmds[-1] == (0.0, 0.0)

        # Tiny sub-0.005 m/s angular rate during pivot must also clamp cleanly to 0
        node.last_cmd_v = 0.0
        node.last_cmd_w = 0.03
        node.accel_lim_w = 0.05
        node._is_pivoting = True
        node.path_plan = [(0.0, 0.0, 0.0), (0.0, 0.15, math.pi / 2.0)]
        node.control_loop()
        assert cmds[-1] == (0.0, 0.0)

        # Legitimate forward driving with tiny heading trim must NOT be zeroed (and respects 70% cap)
        assert node.speed_cap_ratio == pytest.approx(0.70)
        assert node.v_max == pytest.approx(0.196, abs=1e-6)
        node._is_pivoting = False
        node.path_plan = [(0.0, 0.0, 0.0), (0.50, 0.01, 0.0)]
        node.ema_alpha_v = 0.7
        node.ema_alpha_w = 0.65
        node.last_cmd_v = 0.08
        node.last_pub_v = 0.08
        node.last_cmd_w = 0.02
        node.accel_lim_v = 0.20
        node.decel_lim_v = 0.30
        node.control_loop()
        assert node.min_linear_speed - 1e-6 <= cmds[-1][0] <= node.v_max + 1e-6

        # Decelerating tail from active motion passes smoothly below min_linear_speed without floor snap
        node.last_cmd_v = 0.025
        node.last_pub_v = 0.025
        node.last_target_v = 0.0
        node.last_cmd_w = 0.0
        node.last_pub_w = 0.0
        node.last_target_w = 0.0
        node._scurve_filter.reset(0.025, 0.0)
        node._scurve_synced_v = 0.025
        node._scurve_synced_w = 0.0
        node.path_plan = [(0.0, 0.0, 0.0), (0.09, 0.0, 0.0)]
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.19, 2.0))
        node.control_loop()
        assert 0.0 <= cmds[-1][0] < node.min_linear_speed
    finally:
        node.destroy_node()


def test_yielding_entry_consistent_across_seeds_and_congestion_aware_preemption(monkeypatch):
    """Verify wide blocking wall reliably enters YIELDING across seeds and congestion-aware preemption keeps TTL."""
    now_holder = [800.0]
    node = _make_node(monkeypatch, now_holder)
    states_pub = []
    missions_pub = []
    try:
        _install_bypass_graph(node)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: missions_pub.append(json.loads(m.data)))
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.45, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)

        node.odom_ready = True
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.dynamic_obstacles = []
        node.obstacles = np.array([[0.28, -0.35 + 0.07 * k] for k in range(11)], dtype=np.float32)

        # Across seeds (including seed=2 which previously crawled short), wide wall must enter YIELDING
        for seed in (0, 2, 11, 17, 22, 26):
            np.random.seed(seed)
            node.state = "NAVIGATING"
            node.yield_start_time = None
            node.control_loop()
            assert node.state == "YIELDING"

        # Distant/off-path obstacle leaves nominal path clear -> remains NAVIGATING
        node.state = "NAVIGATING"
        node.yield_start_time = None
        node.obstacles = np.array([[0.35, 0.45], [0.35, 0.50], [0.35, 0.55]], dtype=np.float32)
        node.control_loop()
        assert node.state == "NAVIGATING"

        # Congestion-aware mode preemption retains unexpired hazard/blocked_edges and avoids them
        node.enable_congestion_aware_routing = True
        node.state = "NAVIGATING"
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.hazard_zones = [{"pos": (1.5, 0.0), "radius": 0.45, "expire_time": 820.0}]
        node.blocked_edges = {("N2", "N3"): (1.0, 810.0)}
        new_goal = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=3.0, y=0.0)))
        node.goal_callback(new_goal)
        assert "PREEMPTED" in states_pub
        assert "N5" in node.node_path
        assert node.state == "NAVIGATING"

        # Congestion-aware mode aborts OBSTACLE_BLOCKED if preempting goal lies inside an active hazard zone
        states_pub.clear()
        missions_pub.clear()
        blocked_goal = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=1.55, y=0.0)))
        node.goal_callback(blocked_goal)
        assert node.state == "IDLE"
        assert states_pub[-1] == "OBSTACLE_BLOCKED"
        assert missions_pub[-1]["state"] == "OBSTACLE_BLOCKED"
    finally:
        node.destroy_node()


# ── Issue 6: False Detour Prevention (TF Timeout, Wall Margin, 5-Tick Persist) ─


def test_false_detour_prevention_tf_timeout_wall_margin_and_5tick_persistence(monkeypatch):
    """Verify scan_callback 0.030s TF timeout, 0.25m static wall margin, and >=5-tick corridor persistence."""
    from geometry_msgs.msg import TransformStamped
    from scipy.ndimage import distance_transform_edt
    from sensor_msgs.msg import LaserScan

    now_holder = [900.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # 1. scan_callback uses 0.030s TF lookup timeout on the scan timestamp
        tf_calls = []
        tf_msg = TransformStamped()
        tf_msg.transform.rotation.w = 1.0

        def _spy_lookup(target_frame, source_frame, stamp, timeout=None):
            tf_calls.append((target_frame, source_frame, timeout))
            return tf_msg

        node.tf_buffer = SimpleNamespace(lookup_transform=_spy_lookup)
        node.enable_ml_perception = False
        scan = LaserScan()
        scan.header.frame_id = "base_link"
        scan.angle_min = -math.pi
        scan.angle_increment = math.pi / 180.0
        scan.range_min = 0.08
        scan.range_max = 8.0
        scan.ranges = [2.0] * 360
        node.scan_callback(scan)
        assert len(tf_calls) == 1
        assert tf_calls[0][0] == "map"
        assert tf_calls[0][1] == "base_link"
        assert tf_calls[0][2].nanoseconds == 30_000_000  # 0.030s

        # 2. Static wall margin default is 0.25m in both is_near_static_wall and _unmapped_mask
        res = 0.05
        w, h = 40, 40
        occ = np.zeros((h, w), dtype=bool)
        occ[:, 0] = True  # wall along x in [-1.00, -0.95]
        node.static_map_resolution = res
        node.static_map_origin_x = -1.0
        node.static_map_origin_y = -1.0
        node.static_map_width = w
        node.static_map_height = h
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)

        # At x = -0.80 (4 cells = 0.20m from wall <= 0.25m margin) -> treated as static wall
        assert node.is_near_static_wall(-0.80, 0.0) is True
        # At x = -0.70 (6 cells = 0.30m from wall > 0.25m margin) -> treated as unmapped obstacle
        assert node.is_near_static_wall(-0.70, 0.0) is False
        mask = node._unmapped_mask(np.array([[-0.80, 0.0], [-0.70, 0.0]], dtype=np.float32))
        assert list(mask) == [False, True]

        # 3. Corridor obstacle requires >= 5 consecutive ticks (~0.5s) before triggering detour/replan:
        #    a 1-3 tick flicker must NOT change path_plan or trigger active_detour/replan.
        node.static_wall_mask = None
        node._static_wall_edt = None
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        orig_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.path_plan = list(orig_plan)
        node.dynamic_obstacles = []
        node.active_detour = None
        node._corridor_obs_persist_ticks = 0
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.65, 2.0))

        replan_calls = []
        monkeypatch.setattr(node, "replan_around_obstacle", lambda ox, oy, r_safe=0.42: replan_calls.append((ox, oy)) or False)

        corridor_obs_pts = np.array(
            [[0.73, -0.05], [0.75, 0.0], [0.73, 0.05], [0.77, 0.0]], dtype=np.float32
        )

        # 3-tick flicker -> path_plan unchanged, no detour, no replan
        node.obstacles = corridor_obs_pts
        for tick in range(3):
            now_holder[0] = 910.0 + 0.1 * tick
            node.control_loop()
            assert node._corridor_obs_persist_ticks == tick + 1
            assert node.active_detour is None
            assert node.path_plan == orig_plan
            assert len(replan_calls) == 0

        # 1 clear tick resets persistence counter to 0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        now_holder[0] = 910.3
        node.control_loop()
        assert node._corridor_obs_persist_ticks == 0
        assert node.active_detour is None
        assert node.path_plan == orig_plan

        # 5 consecutive ticks of persistent obstacle -> triggers detour on tick 5 (modifies path_plan)
        node.obstacles = corridor_obs_pts
        for tick in range(4):
            now_holder[0] = 911.0 + 0.1 * tick
            node.control_loop()
            assert node.active_detour is None
            assert node.path_plan == orig_plan

        now_holder[0] = 911.4
        node.control_loop()
        assert node.active_detour is not None
        assert node.path_plan != orig_plan
    finally:
        node.destroy_node()
