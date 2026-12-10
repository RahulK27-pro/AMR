"""Regression tests for Dec 8 dynamic obstacle avoidance and routing efficiency fixes.

Covers:
1. Longitudinal corridor clearance filtering around detected obstacles & local lateral bypass priority.
2. Soft graduated edge-cost penalties, persistent obstacle memory, 1.0->1.6m start search expansion,
   and ~1.0s cooldown on replan failure (no 8s multi-edge graph disconnections or 10 Hz failure spam).
3. Elevated topological replan turn penalty (~0.65/rad) & smooth moving-arc turns up to 60 deg away
   from the goal (keeping tight 32 deg alignment within 0.40m of the goal).
4. MPPI execution of slower collision-free lateral evasion rollouts without false YIELDING, and
   preserving target_node unless the final goal coordinates themselves are obstructed.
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
from scipy.ndimage import distance_transform_edt


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _make_node(monkeypatch, now_holder):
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
    monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])
    node.enable_rl_mppi_tuner = False
    node.enable_congestion_aware_routing = False
    return node


def _install_graph_dict(node, spec):
    """Install a custom node-edge dictionary onto RouteRunner."""
    node.map_data = {}
    for nid, (x, y, neighbors) in spec.items():
        edges = []
        for nb, cost in neighbors:
            edges.append({
                "to_node": nb,
                "base_cost": float(cost),
                "distance_m": float(cost),
                "congestion_multiplier": 1.0,
            })
        node.map_data[nid] = {"x": float(x), "y": float(y), "edges": edges}
    node.node_ids = list(node.map_data.keys())
    node.node_coords = np.array([[node.map_data[nid]["x"], node.map_data[nid]["y"]] for nid in node.node_ids])
    node.node_kdtree = KDTree(node.node_coords)
    node.static_wall_mask = None
    node._static_wall_edt = None
    node.blocked_edges.clear()
    node.hazard_zones.clear()
    node._obstacle_memory.clear()


def _install_real_room_graph(node):
    """Load the untouched my_room_map_graph.json into RouteRunner for offline Dec 8 replay checks."""
    graph_path = os.path.join(WS_ROOT, "maps", "json", "my_room_map_graph.json")
    assert os.path.exists(graph_path), f"Missing room graph: {graph_path}"
    with open(graph_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    node.map_data = {
        n["id"]: {"x": float(n["x"]), "y": float(n["y"]), "edges": []}
        for n in data["nodes"]
    }
    for e in data["edges"]:
        u, v, c = e["from"], e["to"], float(e["cost"])
        if u in node.map_data and v in node.map_data:
            node.map_data[u]["edges"].append({
                "to_node": v, "base_cost": c, "distance_m": c, "congestion_multiplier": 1.0,
            })
            if not any(ed["to_node"] == u for ed in node.map_data[v]["edges"]):
                node.map_data[v]["edges"].append({
                    "to_node": u, "base_cost": c, "distance_m": c, "congestion_multiplier": 1.0,
                })
    node.node_ids = list(node.map_data.keys())
    node.node_coords = np.array([[node.map_data[nid]["x"], node.map_data[nid]["y"]] for nid in node.node_ids])
    node.node_kdtree = KDTree(node.node_coords)
    node.static_wall_mask = None
    node._static_wall_edt = None
    node.blocked_edges.clear()
    node.hazard_zones.clear()
    node._obstacle_memory.clear()


# ── Req 1: Longitudinal Corridor Clearance & Local Lateral Bypass ────────────


def test_corridor_longitudinal_filtering_enables_local_bypass_in_small_room(monkeypatch):
    """Distant front/rear walls must not collapse open aisle clearance; genuine side walls must."""
    now_holder = [100.0]
    node = _make_node(monkeypatch, now_holder)
    replan_calls = []
    try:
        _install_graph_dict(node, {
            "N1": (0.0, 0.0, [("N2", 2.0)]),
            "N2": (2.0, 0.0, [("N1", 2.0)]),
        })
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.target_node = "N2"
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.65, 2.0))
        monkeypatch.setattr(node, "replan_around_obstacle", lambda ox, oy, r_safe=0.42: replan_calls.append((ox, oy)) or False)

        # Stationary obstacle at x=0.75, y=0.0 + distant front wall at x=1.70 and rear wall at x=-0.25
        # (both within 2.2m Euclidean of (0.75, 0.0), but outside the local longitudinal bypass band)
        obs_pts = [
            [0.73, -0.05], [0.75, 0.0], [0.73, 0.05], [0.77, 0.0],
        ]
        # Distant front wall across path ahead (1.0m ahead of obstacle) and rear wall behind
        for yw in np.linspace(-0.35, 0.35, 11):
            obs_pts.append([1.75, float(yw)])
            obs_pts.append([-0.25, float(yw)])
        # Wide room side walls at y = +-1.15m
        for xw in np.linspace(-0.2, 1.7, 15):
            obs_pts.append([float(xw), 1.15])
            obs_pts.append([float(xw), -1.15])
        node.obstacles = np.array(obs_pts, dtype=np.float32)

        analysis = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert analysis is not None
        assert analysis["passable"] is True
        assert analysis["clearance_left"] > node.robot_radius + 0.05
        assert analysis["clearance_right"] > node.robot_radius + 0.05

        # control_loop must apply smooth local lateral bypass instead of calling global replan_around_obstacle
        # after >= 5 consecutive ticks (~0.5s) of corridor obstacle persistence
        for tick in range(4):
            now_holder[0] = 100.0 + 0.1 * tick
            node.control_loop()
            assert node.active_detour is None
        now_holder[0] = 100.4
        node.control_loop()
        assert node.active_detour is not None
        assert len(replan_calls) == 0

        # Now place genuine side walls right alongside the obstacle (at y=+-0.43m) on the nominal path -> must report impassable!
        node.active_detour = None
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.current_target_index = 0
        tight_pts = [
            [0.73, -0.05], [0.75, 0.0], [0.73, 0.05], [0.77, 0.0],
            [0.75, 0.43], [0.70, 0.43], [0.80, 0.43],
            [0.75, -0.43], [0.70, -0.43], [0.80, -0.43],
        ]
        node.obstacles = np.array(tight_pts, dtype=np.float32)
        tight_analysis = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert tight_analysis is not None
        assert tight_analysis["passable"] is False
    finally:
        node.destroy_node()


def test_local_detour_scales_offset_and_uses_alt_side_near_wall_edt(monkeypatch):
    """_try_local_detour must scale lateral offset or use alternate side when primary hits wall EDT."""
    now_holder = [120.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # 4m x 2m grid at 0.05m/px: wall along y=+0.50m (left), open down to y=-0.90m (right)
        res = 0.05
        w, h = 80, 40
        ox_m, oy_m = -1.0, -1.0
        occ = np.zeros((h, w), dtype=bool)
        occ[30:, :] = True  # y >= +0.50m is wall
        occ[:2, :] = True   # y <= -0.90m is wall
        node.static_map_resolution = res
        node.static_map_origin_x = ox_m
        node.static_map_origin_y = oy_m
        node.static_map_width = w
        node.static_map_height = h
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.static_wall_mask = occ

        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]

        # Obstacle slightly right (+0.02m? no, -0.05m so best_side=LEFT, but left wall is at y=0.50 ->
        # full +0.48m offset gets <0.16m from wall at y=0.50, while scaled +0.34m OR right side clears!)
        corridor_obs = {
            "obstacle_pos": (0.80, -0.05),
            "obstacle_radius": 0.20,
            "safe_radius": 0.36,
            "passable": True,
            "best_side": "LEFT",
            "clearance_left": 0.19,
            "clearance_right": 0.50,
            "lateral_offset": 0.45,
            "d_obs_lat": -0.05,
            "block_idx": 8,
            "block_start_idx": 3,
            "block_rejoin_idx": 13,
        }
        ok = node._try_local_detour(corridor_obs, now_holder[0])
        assert ok is True
        assert node.active_detour is not None
        assert len(node._obstacle_memory) == 1
    finally:
        node.destroy_node()


# ── Req 2: Soft Penalties, Persistent Memory, 1.6m Search & Failure Cooldown ─


def test_soft_penalties_and_persistent_memory_on_dec8_room_graph(monkeypatch):
    """Dec 8 room graph replans cleanly with soft penalties, zero 8s multi-edge bans, and >8s memory."""
    now_holder = [200.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        _install_real_room_graph(node)
        node.odom_ready = True

        # Dec 8 line 167 scenario: robot=(-0.58,-0.30), obs=(-0.51,-0.72), target=N49, goal=(0.18,-1.30)
        node.current_x = -0.58
        node.current_y = -0.30
        node.current_yaw = -0.30
        node.target_node = "N49"
        node.final_goal_x = 0.18
        node.final_goal_y = -1.30
        node.state = "NAVIGATING"

        ok1 = node.replan_around_obstacle(-0.51, -0.72, r_safe=0.36)
        assert ok1 is True
        # Must NOT populate self.blocked_edges with 80-150 hard-banned edges
        assert len(node.blocked_edges) == 0
        assert len(node._obstacle_memory) == 1

        # Dec 8 line 221 scenario (robot close to obstacle at (-0.42, -0.64), d_robot=0.19m < r_safe)
        now_holder[0] = 205.0
        node.current_x = -0.40
        node.current_y = -0.45
        node.current_yaw = -0.49
        ok2 = node.replan_around_obstacle(-0.42, -0.64, r_safe=0.36)
        assert ok2 is True
        assert len(node.blocked_edges) == 0

        # Persistent memory test (>8s past old hard-ban expiry, within 30s memory TTL):
        # On a diamond graph, memory must still divert goal_callback around the remembered obstacle at t+12s!
        _install_graph_dict(node, {
            "N1": (0.0, 0.0, [("N2", 1.0), ("N5", 1.8)]),
            "N2": (1.0, 0.0, [("N1", 1.0), ("N3", 1.0)]),
            "N3": (2.0, 0.0, [("N2", 1.0), ("N4", 1.0)]),
            "N4": (3.0, 0.0, [("N3", 1.0), ("N5", 1.8)]),
            "N5": (1.5, 1.5, [("N1", 1.8), ("N4", 1.8)]),
        })
        node.current_x = 0.1
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "N4"
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        assert node.replan_around_obstacle(1.5, 0.0, r_safe=0.36) is True
        assert "N5" in node.node_path

        # Advance 12s (past old 8s edge ban, within 30s persistent memory) and dispatch new goal
        now_holder[0] = 217.0
        node.current_x = 0.0
        node.current_y = 0.0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        goal_msg = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=3.0, y=0.0)))
        node.goal_callback(goal_msg)
        assert "N5" in node.node_path

        # Advance past 30s TTL -> memory expires cleanly and nominal direct path returns
        now_holder[0] = 240.0
        node.goal_callback(goal_msg)
        assert "N5" not in node.node_path
        assert "N2" in node.node_path
    finally:
        node.destroy_node()


def test_start_search_expands_to_1_6m_and_failure_cooldown_blocks_10hz_spam(monkeypatch):
    """Expand start search to 1.6m when <=1.0m starts cannot reach target; cool down 1.0s on replan failure."""
    now_holder = [300.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # S_close at (0.5, 0.0) is <=1.0m from robot (0,0) but its only bridge to T is in blocked_edges.
        # S_far at (0.0, 1.35) is in (1.0, 1.6]m and has a clear path to T.
        _install_graph_dict(node, {
            "S_close": (0.5, 0.0, [("Dead", 1.0)]),
            "Dead": (1.5, 0.0, [("S_close", 1.0), ("T", 1.0)]),
            "S_far": (0.0, 1.35, [("Mid", 1.2)]),
            "Mid": (2.0, 1.35, [("S_far", 1.2), ("T", 1.4)]),
            "T": (3.0, 0.0, [("Dead", 1.0), ("Mid", 1.4)]),
        })
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "T"
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        node.blocked_edges = {("Dead", "T"): (1.0, 350.0)}

        path, chosen_start = node._plan_best_node_path(
            "T", blocked_edges=set(node.blocked_edges.keys()), exclude_same_node=True
        )
        assert chosen_start == "S_far"
        assert path == ["S_far", "Mid", "T"]

        # Unbypassable 1-lane dead-end corridor -> replan failure must enforce ~1.0s cooldown
        _install_graph_dict(node, {
            "A": (0.0, 0.0, [("B", 1.0)]),
            "B": (1.0, 0.0, [("A", 1.0), ("C", 1.0)]),
            "C": (2.0, 0.0, [("B", 1.0)]),
        })
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "C"
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.dynamic_obstacles = []
        # Impassable obstacle blocking B (at x=1.0, y=0.0) with side walls at y=+-0.32
        node.obstacles = np.array([
            [0.60, -0.04], [0.60, 0.0], [0.60, 0.04], [0.62, 0.0],
            [0.60, 0.32], [0.62, 0.32], [0.58, 0.32],
            [0.60, -0.32], [0.62, -0.32], [0.58, -0.32],
        ], dtype=np.float32)
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.55, 2.0))

        replan_calls = []
        orig_replan = node.replan_around_obstacle

        def _spy_replan(ox, oy, r_safe=0.42):
            replan_calls.append(now_holder[0])
            return orig_replan(ox, oy, r_safe=r_safe)

        monkeypatch.setattr(node, "replan_around_obstacle", _spy_replan)
        # Keep robot navigating (do not transition to YIELDING) to stress-test 10 Hz corridor scan loop
        node._reroute_cooldown_time = 0.0
        for step in range(20):
            now_holder[0] = 310.0 + 0.1 * step
            node.state = "NAVIGATING"
            node.control_loop()

        # Over 2.0s at 10 Hz (5-tick persistence + ~1.0s failure cooldown), replan_around_obstacle fires
        # on the 5th consecutive tick (310.4) and then only once per >= 1.0s cooldown (<= 2 times, not 20)
        assert 1 <= len(replan_calls) <= 2
        assert replan_calls[0] == pytest.approx(310.4)
        if len(replan_calls) == 2:
            assert (replan_calls[1] - replan_calls[0]) >= 1.0
    finally:
        node.destroy_node()


# ── Req 3: Turn Penalty 0.65/rad & 60 deg Away-From-Goal Moving-Arc Turns ───


def test_turn_penalty_avoids_reversal_and_moving_arc_allows_60deg_away_from_goal(monkeypatch):
    """Turn penalty 0.65/rad prefers forward continuation over 180 deg reversal; pivot enters at 60 deg away / 32 deg near goal."""
    now_holder = [400.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    try:
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        # Robot at (0,0) facing +x (yaw=0).
        # N_back is 0.35m behind (-0.35, 0) with 2.0m path to T -> old 0.15/rad score=2.82, new 0.65/rad score=4.39
        # N_fwd  is 0.65m ahead  (+0.65, 0) with 2.5m path to T -> score=3.15
        _install_graph_dict(node, {
            "N_back": (-0.35, 0.0, [("T", 2.0)]),
            "N_fwd": (0.65, 0.0, [("T", 2.5)]),
            "T": (3.15, 0.0, [("N_fwd", 2.5), ("N_back", 2.0)]),
        })
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        path, chosen = node._plan_best_node_path("T", exclude_same_node=True)
        assert chosen == "N_fwd"
        assert path == ["N_fwd", "T"]

        # Pivot threshold tests in control_loop
        node.odom_ready = True
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (2.0, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)

        # 1. Away from goal (dist=1.2m >= 0.40m) with 52 deg heading error (< 60 deg) -> smooth moving arc (v > 0, not pivoting)
        node.state = "NAVIGATING"
        node._is_pivoting = False
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        h52 = math.radians(52.0)
        node.path_plan = [
            (0.0, 0.0, h52),
            (0.40 * math.cos(h52), 0.40 * math.sin(h52), h52),
            (1.20 * math.cos(h52), 1.20 * math.sin(h52), h52),
        ]
        node.last_cmd_v = 0.04
        node.last_target_v = 0.04
        for tick in range(4):
            now_holder[0] = 400.0 + 0.1 * tick
            node.control_loop()
            assert node._is_pivoting is False
            assert cmds[-1][0] >= node.min_linear_speed - 1e-6
        assert cmds[-1][1] > 0.15

        # 2. Away from goal (dist=1.2m) with 66 deg heading error (>= 60 deg) -> enters stationary pivot (v == 0)
        node._is_pivoting = False
        h66 = math.radians(66.0)
        node.path_plan = [
            (0.0, 0.0, h66),
            (0.40 * math.cos(h66), 0.40 * math.sin(h66), h66),
            (1.20 * math.cos(h66), 1.20 * math.sin(h66), h66),
        ]
        node.control_loop()
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0

        # 3. Within 0.40m of goal (dist=0.32m < 0.40m) with 36 deg heading error (>= 32 deg) -> tight pivot preserved
        node._is_pivoting = False
        h36 = math.radians(36.0)
        node.path_plan = [
            (0.0, 0.0, h36),
            (0.32 * math.cos(h36), 0.32 * math.sin(h36), h36),
        ]
        node.control_loop()
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0
    finally:
        node.destroy_node()


# ── Req 4: Slow Collision-Free MPPI Evasion & Target Node Non-Blocking ─────


def test_mppi_executes_slower_collision_free_evasion_without_false_yield(monkeypatch):
    """Slower collision-free lateral evasion rollouts (< 0.85 * v_mean) must execute instead of forcing YIELDING."""
    now_holder = [500.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    try:
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.30, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)

        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.dynamic_obstacles = []
        # Obstacle directly on nominal straight path (rollout 0 collides at x=0.28)
        node.obstacles = np.array([[0.28, -0.02], [0.28, 0.0], [0.28, 0.02]], dtype=np.float32)

        # Deterministic sampling: sample 0 goes straight at v_mean (collides),
        # samples 1..4 steer left and slow down to 0.65 * v_mean (collision-free lateral evasion!),
        # remaining 75 samples steer straight into collision.
        def _controlled_normal(loc, scale, size):
            arr = np.full(size, loc, dtype=np.float64)
            if abs(loc - 0.0) < 1e-6:
                # w_eps: steer samples 1..4 smoothly left (+0.38 rad/s equivalent after AR filter)
                arr[1:5, :] = 0.38
            else:
                # v_seq: samples 1..4 slow to 0.65 * v_mean (< 0.85 * v_mean)
                arr[1:5, :] = 0.65 * loc
            return arr

        monkeypatch.setattr(np.random, "normal", _controlled_normal)
        for step in range(3):
            now_holder[0] = 500.0 + 0.1 * step
            node.control_loop()
        assert node.state == "NAVIGATING"
        assert cmds[-1][0] > 0.0
        assert node.last_target_w > 0.05
        assert cmds[-1][1] > 0.05
    finally:
        node.destroy_node()


def test_target_node_not_blocked_unless_final_goal_obstructed(monkeypatch):
    """Normal obstacle bypass must not block target_node unless the final goal coordinates themselves are obstructed."""
    now_holder = [600.0]
    node = _make_node(monkeypatch, now_holder)
    states_pub = []
    try:
        _install_graph_dict(node, {
            "N1": (0.0, 0.0, [("N2", 1.0), ("N5", 1.8)]),
            "N2": (1.0, 0.0, [("N1", 1.0), ("N3", 1.0)]),
            "N3": (2.0, 0.0, [("N2", 1.0), ("N4", 1.0)]),
            "N4": (3.0, 0.0, [("N3", 1.0), ("N5", 1.8)]),
            "N5": (1.5, 1.6, [("N1", 1.8), ("N4", 1.8)]),
        })
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.2
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "N4"

        # 1. Obstacle sits 0.20m from N4 (2.80, 0.0) while final_goal is at (3.45, 0.0) -> 0.65m away!
        #    N4 must NOT be blocked; planner must route around via N5 -> N4.
        node.final_goal_x = 3.45
        node.final_goal_y = 0.0
        ok = node.replan_around_obstacle(2.80, 0.0, r_safe=0.36)
        assert ok is True
        assert "N4" in node.node_path
        assert "N5" in node.node_path

        # 2. Even if final_goal_x/y are None (unset), an obstacle 1.5m away must NOT block target_node N4
        node.final_goal_x = None
        node.final_goal_y = None
        node.blocked_edges.clear()
        node._obstacle_memory.clear()
        ok_unset = node.replan_around_obstacle(1.50, 0.0, r_safe=0.36)
        assert ok_unset is True
        assert "N4" in node.node_path

        # 3. When final goal coordinates themselves ARE obstructed (<0.28m), trigger_reroute aborts OBSTACLE_BLOCKED
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        node.current_x = 2.6
        node.current_y = 0.0
        node.node_path = ["N3", "N4"]
        node._unpruned_node_path = ["N3", "N4"]
        node.path_plan = [(2.6 + 0.08 * k, 0.0, 0.0) for k in range(6)]
        node.obstacles = np.array([[2.98, 0.0], [3.00, 0.02], [3.02, -0.02]], dtype=np.float32)
        node.state = "YIELDING"
        node._yield_reroute_attempts = 0
        node.trigger_reroute()
        assert node.state == "IDLE"
        assert states_pub[-1] == "OBSTACLE_BLOCKED"
    finally:
        node.destroy_node()


def test_unmapped_narrow_corridor_wide_barrier_and_close_disc_escape(monkeypatch):
    """Verify cluster isolation, local_obs detour collision guard, <0.14m escape, and 1.6m core-free expansion."""
    now_holder = [700.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # 1. Narrow 0.76m unmapped corridor (side walls at y=+-0.38m, static_wall_mask=None) -> impassable
        node.static_wall_mask = None
        node._static_wall_edt = None
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.dynamic_obstacles = []
        node.clutter_obstacles = []
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        pts_narrow = [[0.73, -0.05], [0.75, 0.0], [0.73, 0.05], [0.77, 0.0]]
        for xw in (0.70, 0.75, 0.80):
            pts_narrow.append([xw, 0.38])
            pts_narrow.append([xw, -0.38])
        node.obstacles = np.array(pts_narrow, dtype=np.float32)
        res_narrow = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert res_narrow is not None
        assert res_narrow["passable"] is False

        # 2. Wide 0.76m solid unmapped barrier -> _try_local_detour must reject colliding detour
        node.active_detour = None
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.obstacles = np.array([[0.75, float(y)] for y in np.linspace(-0.38, 0.38, 15)], dtype=np.float32)
        res_barrier = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert res_barrier is not None
        assert node._try_local_detour(res_barrier, now_holder[0]) is False

        # 3. _segment_clears_disc must allow outward escape even when d_robot < 0.14m
        assert node._segment_clears_disc(0.12, 0.0, 0.36, 0.0, 0.0, -0.5, 0.0) is True
        assert node._segment_clears_disc(0.12, 0.0, 0.36, 0.0, 0.0, 0.5, 0.0) is False

        # 4. replan_around_obstacle must expand past core-hitting 1.0m candidate to clear 1.6m candidate
        _install_graph_dict(node, {
            "S_close": (0.2, 0.0, [("Mid", 1.3)]),
            "Mid": (1.5, 0.0, [("S_close", 1.3), ("T", 1.5)]),
            "S_far": (0.0, 1.3, [("Top", 1.5)]),
            "Top": (1.5, 1.3, [("S_far", 1.5), ("T", 2.0)]),
            "T": (3.0, 0.0, [("Mid", 1.5), ("Top", 2.0)]),
        })
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "T"
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        assert node.replan_around_obstacle(0.85, 0.0, r_safe=0.36) is True
        assert node.node_path == ["S_far", "Top", "T"]

        # 5. Close start node followed by 180-deg U-turn must be penalized vs forward start
        _install_graph_dict(node, {
            "S_uturn": (0.15, 0.0, [("Back", 0.55)]),
            "Back": (-0.40, 0.0, [("S_uturn", 0.55), ("T", 2.0)]),
            "S_fwd": (0.65, 0.0, [("T", 2.5)]),
            "T": (3.15, 0.0, [("Back", 2.0), ("S_fwd", 2.5)]),
        })
        path_u, start_u = node._plan_best_node_path("T", exclude_same_node=True)
        assert start_u == "S_fwd"
        assert path_u == ["S_fwd", "T"]
    finally:
        node.destroy_node()


def test_dec8_real_room_pgm_local_bypass_and_goal_cooldown_reset(monkeypatch):
    """Replay Dec 8 coordinates with real my_room_map.pgm EDT + graph, and verify goal_callback resets cooldown."""
    import yaml
    from PIL import Image

    now_holder = [800.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        _install_real_room_graph(node)
        yaml_path = os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")
        pgm_path = os.path.join(WS_ROOT, "maps", "pgm", "my_room_map.pgm")
        with open(yaml_path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        img = np.array(Image.open(pgm_path))
        occ = np.flipud(img) < int((1.0 - float(meta.get("occupied_thresh", 0.65))) * 255)
        res = float(meta["resolution"])
        node.static_map_resolution = res
        node.static_map_origin_x = float(meta["origin"][0])
        node.static_map_origin_y = float(meta["origin"][1])
        node.static_map_height, node.static_map_width = occ.shape
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.odom_ready = True

        ys_w, xs_w = np.where(occ)
        wall_pts = np.column_stack([
            node.static_map_origin_x + (xs_w + 0.5) * res,
            node.static_map_origin_y + (ys_w + 0.5) * res,
        ])

        # Dec 8 log line 167 scenario: (-0.58, -0.30) -> (0.18, -1.30) with obstacle centered on the active path
        node.current_x = -0.58
        node.current_y = -0.30
        node.current_yaw = -0.30
        target_nid = node.find_closest_node(0.18, -1.30)
        node.target_node = target_nid
        node.final_goal_x = 0.18
        node.final_goal_y = -1.30
        node.state = "NAVIGATING"
        node.node_path = [node.find_closest_node(node.current_x, node.current_y), target_nid]
        node._set_node_path_plan(node.node_path, node.node_path[0], 0.18, -1.30)
        mid_x, mid_y, _ = node.path_plan[len(node.path_plan) // 2]
        obs_cluster = np.array([[mid_x + dx, mid_y + dy] for dx, dy in [(-0.04, 0), (0, 0), (0.04, 0), (0, 0.04), (0, -0.04)]])
        node.obstacles = np.vstack([wall_pts, obs_cluster]).astype(np.float32)

        analysis = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert analysis is not None
        assert analysis["passable"] is True
        assert node._try_local_detour(analysis, now_holder[0]) is True
        assert node.active_detour is not None

        # goal_callback must reset _reroute_cooldown_time for a newly dispatched goal
        node._reroute_cooldown_time = now_holder[0] + 3.5
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.goal_callback(SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.18, y=-1.30))))
        assert node._reroute_cooldown_time == 0.0
    finally:
        node.destroy_node()


def test_route_runner_init_preserves_static_wall_edt_without_map_topic(monkeypatch):
    """Initializing RouteRunner with a valid static map must preserve _static_wall_edt without waiting for /map."""
    from nav_msgs.msg import OccupancyGrid
    from rclpy.parameter import Parameter
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    orig_get_param = rr_mod.RouteRunner.get_parameter

    def _patched_get_param(self, name):
        if name == "map_name":
            return Parameter("map_name", Parameter.Type.STRING, "my_room_map")
        return orig_get_param(self, name)

    monkeypatch.setattr(rr_mod.RouteRunner, "get_parameter", _patched_get_param)
    node = rr_mod.RouteRunner()
    try:
        assert node._static_occ_grid is not None
        assert node.static_wall_mask is not None
        assert node._static_wall_edt is not None
        assert node._static_wall_edt.shape == node._static_occ_grid.shape
        assert node._static_wall_edt.dtype == np.float32

        # Verify _static_wall_edt actively serves wall queries before /map arrives
        ys_w, xs_w = np.where(node._static_occ_grid)
        assert len(xs_w) > 0
        wall_x = node.static_map_origin_x + (float(xs_w[0]) + 0.5) * node.static_map_resolution
        wall_y = node.static_map_origin_y + (float(ys_w[0]) + 0.5) * node.static_map_resolution
        assert node.is_near_static_wall(wall_x, wall_y, margin_m=0.05) is True

        # Cells inside the 0.28m-dilated static_wall_mask but > 0.18m away prove EDT (not mask) is active
        band_ys, band_xs = np.where(
            node.static_wall_mask & (node._static_wall_edt > 0.18) & (node._static_wall_edt <= 0.26)
        )
        assert len(band_xs) > 0
        band_x = node.static_map_origin_x + (float(band_xs[0]) + 0.5) * node.static_map_resolution
        band_y = node.static_map_origin_y + (float(band_ys[0]) + 0.5) * node.static_map_resolution
        assert node.is_near_static_wall(band_x, band_y, margin_m=0.18) is False

        clear_idx = np.unravel_index(int(np.argmax(node._static_wall_edt)), node._static_wall_edt.shape)
        assert float(node._static_wall_edt[clear_idx]) > 0.25
        clear_x = node.static_map_origin_x + (float(clear_idx[1]) + 0.5) * node.static_map_resolution
        clear_y = node.static_map_origin_y + (float(clear_idx[0]) + 0.5) * node.static_map_resolution
        assert node.is_near_static_wall(clear_x, clear_y, margin_m=0.18) is False
    finally:
        node.destroy_node()

    # Also verify missing static map YAML leaves _static_wall_edt as None cleanly until /map arrives
    monkeypatch.setattr(rr_mod, "resolve_map_yaml", lambda *args, **kwargs: None)
    node_missing = rr_mod.RouteRunner()
    try:
        assert node_missing._static_wall_edt is None
        assert node_missing.static_wall_mask is None
        assert node_missing.is_near_static_wall(0.0, 0.0, margin_m=0.18) is False

        grid_msg = OccupancyGrid()
        grid_msg.info.width = 20
        grid_msg.info.height = 20
        grid_msg.info.resolution = 0.05
        grid_msg.info.origin.position.x = -0.5
        grid_msg.info.origin.position.y = -0.5
        data = [0] * (20 * 20)
        data[0] = 100
        grid_msg.data = data
        node_missing.map_callback(grid_msg)

        assert node_missing._static_wall_edt is not None
        assert node_missing._static_wall_edt.shape == (20, 20)
        assert node_missing._static_wall_edt.dtype == np.float32
        assert node_missing.is_near_static_wall(-0.475, -0.475, margin_m=0.05) is True
    finally:
        node_missing.destroy_node()


def test_corner_clearance_no_micro_bounce_and_close_corner_pivot(monkeypatch):
    """Verify 07:03-07:07 corner fixes: wide corner clearance, >=0.50s backup dwell, close-corner pivot, 0.14m scan, and streak abort."""
    import yaml
    from PIL import Image

    now_holder = [900.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    states_pub = []
    try:
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        _install_real_room_graph(node)
        yaml_path = os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")
        pgm_path = os.path.join(WS_ROOT, "maps", "pgm", "my_room_map.pgm")
        with open(yaml_path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        img = np.array(Image.open(pgm_path))
        occ = np.flipud(img) < int((1.0 - float(meta.get("occupied_thresh", 0.65))) * 255)
        res = float(meta["resolution"])
        node.static_map_resolution = res
        node.static_map_origin_x = float(meta["origin"][0])
        node.static_map_origin_y = float(meta["origin"][1])
        node.static_map_height, node.static_map_width = occ.shape
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.odom_ready = True

        ys_w, xs_w = np.where(occ)
        wall_pts = np.column_stack([
            node.static_map_origin_x + (xs_w + 0.5) * res,
            node.static_map_origin_y + (ys_w + 0.5) * res,
        ]).astype(np.float32)

        # 1. Corner string-pulling guard: Goal (0.06, 0.12) from (0.08, -1.25) skirts 0.20m wall corner at y=-0.34..-0.44,
        #    so direct_clear (min_clearance_m=0.27) must NOT cut straight through; if forced into recovery near corner wall,
        #    _execute_recovery must NOT exit in 0.1s and must record obstacle memory to swing wide away from ['N15']!
        node.current_x = 0.08
        node.current_y = -1.25
        node.current_yaw = math.radians(90.0)
        node.obstacles = wall_pts
        node.dynamic_obstacles = []
        node.goal_callback(SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.06, y=0.12))))
        assert node.state == "NAVIGATING"

        # Simulate tight corner trigger at (0.09, -0.63) with front wall/corner points (static-wall proximal)
        node.current_x = 0.09
        node.current_y = -0.63
        node.current_yaw = math.radians(92.0)
        node.obstacles = np.vstack([wall_pts, np.array([[0.09, -0.46], [0.11, -0.46]], dtype=np.float32)])

        front_seq = [(0.17, 0.80), (1.05, 0.80), (1.05, 0.80), (1.05, 0.80)]
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: front_seq[min(len(front_seq) - 1, int(round((now_holder[0] - 900.0) / 0.2)))])
        node._execute_recovery()
        assert node._recovery_phase == "BACKUP"
        assert len(node._obstacle_memory) >= 1
        assert node._last_recovery_hazard is not None

        # At +0.2s even if d_front jumps to 1.05m, min 0.50s backup dwell prevents 0.1s micro-bounce exit
        now_holder[0] = 900.2
        node._execute_recovery()
        assert node._recovery_phase == "BACKUP"

        # At +0.6s with d_front=1.05m >= 0.36m, exits BACKUP cleanly and detours away from ['N15'] straight line
        now_holder[0] = 900.6
        node._execute_recovery()
        assert node._recovery_phase is None
        assert node.state == "NAVIGATING"
        # Plan must avoid cutting back through the recorded corner hazard
        assert any(pt[0] < -0.05 for pt in node.path_plan)

        # 2. Close-corner pivot gating: when d_front < 0.26m and HeadingErr=40 deg (>= 28 deg), pivot in place (v==0)
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.static_wall_mask = None
        node._static_wall_edt = None
        node.active_detour = None
        node._is_pivoting = False
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        h40 = math.radians(40.0)
        node.path_plan = [(0.0, 0.0, h40), (0.6 * math.cos(h40), 0.6 * math.sin(h40), h40), (1.4 * math.cos(h40), 1.4 * math.sin(h40), h40)]
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.20, 1.5))
        orig_corridor_scan = node.get_corridor_obstacle_analysis
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
        node.control_loop()
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0

        # 3. Post-backup short corridor blind-zone fix (arc_dist=0.18m catches obstacle before 0.25m & on 0.48m path)
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", orig_corridor_scan)
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.08 * k, 0.0, 0.0) for k in range(10)]
        node.obstacles = np.array([[0.18, -0.02], [0.18, 0.0], [0.18, 0.02], [0.20, 0.0]], dtype=np.float32)
        obs_close = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert obs_close is not None

        # 4. Anti-ping-pong proximity escape streak aborts cleanly at 6 repeated triggers within 0.35m / 15s
        node._proximity_escape_times = []
        node._proximity_escape_anchor = None
        for k in range(6):
            now_holder[0] = 920.0 + k * 0.5
            node._recovery_phase = None
            node.state = "NAVIGATING"
            monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.15, 1.0))
            node._execute_recovery()
        assert node.state == "IDLE"
        assert states_pub[-1] == "OBSTACLE_BLOCKED"
    finally:
        node.destroy_node()


def test_proximity_uses_fresh_local_scan_over_stale_map_obstacles_and_arrival_precedes_escape(monkeypatch):
    """Verify fresh _latest_prox_local prevents pose-desync phantom escapes and goal arrival precedes escape."""
    import time as _time

    now_holder = [1100.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    states_pub = []
    try:
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: None)

        # 1. Stale self.obstacles puts phantom points 0.12m from jumped current_x/y,
        #    while fresh _latest_prox_local has front points only at 0.32m.
        node.current_x = -0.12
        node.current_y = 0.06
        node.current_yaw = 0.0
        node.obstacles = np.array([[-0.01, 0.06], [-0.01, 0.08]], dtype=np.float32)
        node._latest_prox_local = np.array([[0.32, 0.0], [0.32, 0.02]], dtype=np.float32)
        node._latest_scan_stamp_wall = _time.monotonic()
        d_front, d_rear = node.check_proximity_and_clearance()
        assert d_front == pytest.approx(math.hypot(0.32, 0.02), abs=1e-4)
        assert d_rear == 99.0

        # 2. Close 0.15m local obstacle is still detected (< 0.18m)
        node._latest_prox_local = np.array([[0.15, 0.0], [0.15, 0.02]], dtype=np.float32)
        d_front_close, _ = node.check_proximity_and_clearance()
        assert d_front_close == pytest.approx(math.hypot(0.15, 0.02), abs=1e-4)

        # 3. When already inside goal_arrival_tolerance (< 0.08m), arrival wins over PROXIMITY_ESCAPE
        node.odom_ready = True
        node.state = "NAVIGATING"
        node._recovery_phase = None
        node.current_x = -0.14
        node.current_y = 0.08
        node.path_plan = [(-0.44, 0.0, 0.0), (-0.14, 0.11, 0.0)]
        node.dynamic_obstacles = []
        node.control_loop()
        assert node.state == "IDLE"
        assert states_pub[-1] == "ARRIVED"
    finally:
        node.destroy_node()


def test_static_wall_pinch_does_not_abort_goal_and_skips_tight_target_node(monkeypatch):
    """Replay 07:50 Goal 2 (-0.00, -1.30): skip wall-hugging N48 and never abort OBSTACLE_BLOCKED on static wall pinch (-0.10, -1.49)."""
    import yaml
    from PIL import Image

    now_holder = [1000.0]
    node = _make_node(monkeypatch, now_holder)
    states_pub = []
    try:
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        _install_real_room_graph(node)
        yaml_path = os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")
        pgm_path = os.path.join(WS_ROOT, "maps", "pgm", "my_room_map.pgm")
        with open(yaml_path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        img = np.array(Image.open(pgm_path))
        occ = np.flipud(img) < int((1.0 - float(meta.get("occupied_thresh", 0.65))) * 255)
        res = float(meta["resolution"])
        node.static_map_resolution = res
        node.static_map_origin_x = float(meta["origin"][0])
        node.static_map_origin_y = float(meta["origin"][1])
        node.static_map_height, node.static_map_width = occ.shape
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.odom_ready = True

        ys_w, xs_w = np.where(occ)
        wall_pts = np.column_stack([
            node.static_map_origin_x + (xs_w + 0.5) * res,
            node.static_map_origin_y + (ys_w + 0.5) * res,
        ]).astype(np.float32)

        # 1. Final-goal string-pulling skips N48 (wall_edt=0.18m < 0.22m, y=-1.368) so physical path_plan stays >= -1.31m
        node.current_x = -0.18
        node.current_y = -0.91
        node.current_yaw = math.radians(-142.0)
        node.target_node = "N48"
        node.final_goal_x = 0.0
        node.final_goal_y = -1.30
        node.obstacles = wall_pts
        node._set_node_path_plan(["N42", "N48"], "N42", 0.0, -1.30)
        assert all(pt[1] >= -1.31 for pt in node.path_plan)

        # 2. Static wall pinch at (-0.10, -1.49) after backing up to (-0.22, -1.27) must NOT trigger OBSTACLE_BLOCKED
        node.current_x = -0.22
        node.current_y = -1.27
        node.current_yaw = math.radians(-21.1)
        node.node_path = ["N42", "N48"]
        node._unpruned_node_path = ["N42", "N48"]
        node.path_plan = [(-0.22, -1.27, -0.35), (0.0, -1.30, -0.35)]
        node.hazard_zones = []
        node._yield_reroute_attempts = 0
        node._last_recovery_hazard = {"pos": (-0.10, -1.49), "time": now_holder[0]}
        node.trigger_reroute()
        assert node.state == "NAVIGATING"
        assert "OBSTACLE_BLOCKED" not in states_pub
    finally:
        node.destroy_node()


def test_085609_goal2_no_false_detour_small_nudge_and_optimal_bypass(monkeypatch):
    """Replay 085609.log Goal 2: ignore 0.207m off-path side feature, allow 0.12-0.15m nudge, and pick >=0.24m wide bypass."""
    import yaml
    from PIL import Image

    now_holder = [1200.0]
    node = _make_node(monkeypatch, now_holder)
    replan_calls = []
    try:
        _install_real_room_graph(node)
        yaml_path = os.path.join(WS_ROOT, "maps", "yaml", "my_room_map.yaml")
        pgm_path = os.path.join(WS_ROOT, "maps", "pgm", "my_room_map.pgm")
        with open(yaml_path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        img = np.array(Image.open(pgm_path))
        occ = np.flipud(img) < int((1.0 - float(meta.get("occupied_thresh", 0.65))) * 255)
        res = float(meta["resolution"])
        node.static_map_resolution = res
        node.static_map_origin_x = float(meta["origin"][0])
        node.static_map_origin_y = float(meta["origin"][1])
        node.static_map_height, node.static_map_width = occ.shape
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.odom_ready = True
        node.cmd_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
        node.mission_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_alert_pub = SimpleNamespace(publish=lambda m: None)
        monkeypatch.setattr(node, "update_robot_pose", lambda: True)
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (1.5, 1.5))

        orig_replan = node.replan_around_obstacle
        monkeypatch.setattr(node, "replan_around_obstacle", lambda ox, oy, r_safe=0.42: (replan_calls.append((ox, oy, r_safe)), orig_replan(ox, oy, r_safe))[1])

        # 1. Off-path side return at (0.30, -1.02) (0.202m south of y=-0.818) must NOT trigger CORRIDOR_SCAN detour
        node.current_x = -0.23
        node.current_y = -0.72
        node.current_yaw = math.radians(-16.1)
        node.state = "NAVIGATING"
        node.target_node = node.find_closest_node(0.87, -0.77)
        node.final_goal_x = 0.87
        node.final_goal_y = -0.77
        node.path_plan = [(-0.23 + 0.1 * k, -0.818, 0.0) for k in range(12)]
        node.current_target_index = 0
        node.obstacles = np.array([
            [0.28, -1.02], [0.30, -1.02], [0.32, -1.02], [0.30, -1.00], [0.30, -1.04],
        ], dtype=np.float32)
        assert node.get_corridor_obstacle_analysis(lookahead_horizon=1.2) is None
        for tick in range(7):
            now_holder[0] = 1200.0 + 0.1 * tick
            node.control_loop()
        assert node.active_detour is None
        assert replan_calls == []

        # 2. Passable side clutter 0.14m south of centerline triggers smooth 0.12-0.15m _try_local_detour without global replan
        node.obstacles = np.array([
            [0.29, -0.958], [0.30, -0.958], [0.31, -0.958], [0.30, -0.948],
        ], dtype=np.float32)
        analysis = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert analysis is not None
        assert analysis["passable"] is True
        for tick in range(5):
            now_holder[0] = 1201.0 + 0.1 * tick
            node.control_loop()
        assert node.active_detour is not None
        assert replan_calls == []

        # 3. Explicit replan_around_obstacle(0.30, -1.02) on regenerated graph picks wide-aisle bypass (all nodes >= 0.24m)
        node.active_detour = None
        node._reroute_cooldown_time = 0.0
        node.current_x = -0.23
        node.current_y = -0.72
        node.current_yaw = math.radians(-16.1)
        assert orig_replan(0.30, -1.02, r_safe=0.36) is True
        assert all(
            (node._edt_clearance_at(node.map_data[nid]["x"], node.map_data[nid]["y"]) or 0.0) >= 0.24 - 1e-6
            for nid in node._unpruned_node_path
        )
    finally:
        node.destroy_node()


def test_090408_pure_pivot_away_from_wall_escapes_without_proximity_loop(monkeypatch):
    """Replay 090408.log: rotating away from a wall at v=0 skips PROXIMITY_ESCAPE, while forward collision still triggers it."""
    now_holder = [1300.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    states_pub = []
    recovery_calls = []
    try:
        node.odom_ready = True
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_alert_pub = SimpleNamespace(publish=lambda m: None)
        monkeypatch.setattr(node, "update_robot_pose", lambda: True)
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
        monkeypatch.setattr(node, "_execute_recovery", lambda: recovery_calls.append(now_holder[0]))

        # 1. Pure rotation away from side wall: d_front=0.165 < 0.18, heading_error=117 deg, v=0.0 -> spins cleanly
        node.state = "NAVIGATING"
        node.current_x = 0.22
        node.current_y = -1.40
        node.current_yaw = math.radians(25.0)
        node.last_pub_v = 0.0
        node.last_cmd_v = 0.0
        node._is_pivoting = False
        node.path_plan = [(0.22, -1.40, 2.48), (-0.40, -0.80, 2.48)]  # ~136 deg target -> >110 deg error
        node.current_target_index = 0
        # Lateral-shoulder wall return (x_rel=0.01, y_rel=0.16 -> dist=0.1603 < 0.18, outside strict fwd cone x_rel>0.03 & |y|<0.13)
        c_y, s_y = math.cos(node.current_yaw), math.sin(node.current_yaw)
        pts_world = []
        for xr, yr in [(0.01, 0.16), (0.02, 0.16)]:
            pts_world.append([node.current_x + xr * c_y - yr * s_y, node.current_y + xr * s_y + yr * c_y])
        node.obstacles = np.array(pts_world, dtype=np.float32)
        node._latest_prox_local = None

        for k in range(4):
            now_holder[0] = 1300.0 + 0.1 * k
            node.control_loop()
        assert recovery_calls == []
        assert "OBSTACLE_BLOCKED" not in states_pub
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0 and abs(cmds[-1][1]) > 0.0

        # 2. Driving forward directly toward an unmapped obstacle at 0.15m (< 0.18m) STILL triggers PROXIMITY_ESCAPE
        node._is_pivoting = False
        node.last_pub_v = 0.10
        node.current_yaw = 0.0
        node.path_plan = [(0.22, -1.40, 0.0), (1.22, -1.40, 0.0)]
        node.obstacles = np.array([[0.37, -1.40], [0.37, -1.38]], dtype=np.float32)
        node.control_loop()
        assert len(recovery_calls) == 1
    finally:
        node.destroy_node()


def test_dijkstra_wall_clearance_preference_avoids_tight_pocket(monkeypatch):
    """Equal-distance diamond graph must pick the open-aisle path (0.38m) over the tight wall-pocket path (0.20m)."""
    now_holder = [1400.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        node.map_data = {
            "S": {"x": 0.0, "y": 0.0, "clearance": 0.40, "edges": [
                {"to_node": "P_tight", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "P_open", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
            ]},
            "P_tight": {"x": 1.0, "y": -0.5, "clearance": 0.20, "edges": [
                {"to_node": "S", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "G", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
            ]},
            "P_open": {"x": 1.0, "y": 0.5, "clearance": 0.38, "edges": [
                {"to_node": "S", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "G", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
            ]},
            "G": {"x": 2.0, "y": 0.0, "clearance": 0.40, "edges": [
                {"to_node": "P_tight", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
                {"to_node": "P_open", "base_cost": 1.0, "distance_m": 1.0, "congestion_multiplier": 1.0},
            ]},
        }
        node.node_ids = list(node.map_data.keys())
        node.node_coords = np.array([[node.map_data[k]["x"], node.map_data[k]["y"]] for k in node.node_ids])
        node.node_kdtree = KDTree(node.node_coords)

        chosen = node.calculate_dijkstra_avoiding("S", "G", set(), set())
        assert chosen == ["S", "P_open", "G"]
    finally:
        node.destroy_node()


def test_135702_goal1_direct_west_no_north_n29_deviation(monkeypatch):
    """Replay 135702.log Goal 1: (-0.02, -0.35, 135.8 deg) -> (-1.55, -0.49) must go direct west without curving north."""
    now_holder = [1500.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        _install_real_room_graph(node)
        node._load_static_map_file("my_room_map")
        node.odom_ready = True

        node.current_x = -0.02
        node.current_y = -0.35
        node.current_yaw = math.radians(135.8)
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []

        target_nid = node.find_closest_node(-1.55, -0.49)
        north_pinch_nodes = {
            nid for nid, d in node.map_data.items()
            if -0.25 <= d["x"] <= 0.05 and d["y"] >= -0.24
        }

        node.goal_callback(SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=-1.55, y=-0.49))))
        assert node.state == "NAVIGATING"
        assert node.node_path == [target_nid]
        assert not (set(node.node_path) & north_pinch_nodes)
        assert len(node.path_plan) >= 3
        assert all(pt[1] <= -0.30 for pt in node.path_plan)

        # Even when full node-graph planning runs directly (bypassing direct_clear), it must not curve north via the northern pinch
        node_path, chosen_start = node._plan_best_node_path(target_nid)
        assert node_path
        assert chosen_start not in north_pinch_nodes
        assert not (set(node_path) & north_pinch_nodes)
        assert all(node.map_data[nid]["y"] <= -0.25 for nid in node_path)
    finally:
        node.destroy_node()


def test_135702_goal2_no_distant_detour_no_pivot_bypass_no_backward_n47_loop(monkeypatch):
    """Replay 135702.log Goal 2: block >1.0m distant detours, suppress detours while pivoting, and avoid backward N47 loop near goal."""
    now_holder = [1600.0]
    node = _make_node(monkeypatch, now_holder)
    detour_calls = []
    replan_calls = []
    try:
        _install_real_room_graph(node)
        node._load_static_map_file("my_room_map")
        node.odom_ready = True
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (1.5, 1.5))

        orig_try_detour = node._try_local_detour
        monkeypatch.setattr(
            node,
            "_try_local_detour",
            lambda corridor_obs, now: (detour_calls.append(corridor_obs), orig_try_detour(corridor_obs, now))[1],
        )
        orig_replan = node.replan_around_obstacle
        monkeypatch.setattr(
            node,
            "replan_around_obstacle",
            lambda ox, oy, r_safe=0.42: (replan_calls.append((ox, oy, r_safe)), orig_replan(ox, oy, r_safe))[1],
        )

        # (a) Distant side return at > 1.0 m from robot at (-1.36, -0.39) must NOT trigger _try_local_detour
        node.current_x = -1.36
        node.current_y = -0.39
        node.current_yaw = math.radians(-10.0)
        node.dynamic_obstacles = []
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.goal_callback(SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.92, y=-0.79))))
        assert node.state == "NAVIGATING"

        distant_pt = next(
            pt for pt in node.path_plan
            if math.hypot(pt[0] - node.current_x, pt[1] - node.current_y) > 1.02
        )
        node.obstacles = np.array(
            [[distant_pt[0] + dx, distant_pt[1] + dy] for dx, dy in [(-0.02, 0.0), (0.0, 0.0), (0.02, 0.0), (0.0, 0.02), (0.0, -0.02)]],
            dtype=np.float32,
        )
        distant_analysis = node.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        assert distant_analysis is not None
        assert distant_analysis["min_dist_to_robot"] > 1.0
        for tick in range(7):
            now_holder[0] = 1600.0 + 0.1 * tick
            node.control_loop()
        assert detour_calls == []
        assert replan_calls == []
        assert node.active_detour is None
        assert node._corridor_obs_persist_ticks == 0

        # (b) While _is_pivoting=True, control_loop never calls _try_local_detour even for an in-range obstacle;
        #     and _try_local_detour itself rejects waypoints that bend behind the robot.
        close_pt = next(
            pt for pt in node.path_plan
            if 0.45 <= math.hypot(pt[0] - node.current_x, pt[1] - node.current_y) <= 0.70
        )
        node.obstacles = np.array(
            [[close_pt[0] + dx, close_pt[1] + dy] for dx, dy in [(-0.02, 0.0), (0.0, 0.0), (0.02, 0.0), (0.0, 0.02), (0.0, -0.02)]],
            dtype=np.float32,
        )
        node.current_yaw = math.radians(170.0)  # Facing away from path -> keeps _is_pivoting=True
        node._is_pivoting = True
        node._corridor_obs_persist_ticks = 0
        for tick in range(7):
            now_holder[0] = 1602.0 + 0.1 * tick
            node.control_loop()
        assert node._is_pivoting is True
        assert detour_calls == []
        assert node.active_detour is None
        assert node._corridor_obs_persist_ticks == 0

        # Direct forward-progression guard in _try_local_detour when shifted interior point bends behind robot
        saved_mask, saved_edt = node.static_wall_mask, node._static_wall_edt
        node.static_wall_mask = None
        node._static_wall_edt = None
        node.active_detour = None
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.path_plan = [
            (-0.12, 0.0, 0.0),
            (-0.10, 0.0, 0.0),
            (0.05, 0.0, 0.0),
            (0.25, 0.0, 0.0),
            (0.45, 0.0, 0.0),
            (0.65, 0.0, 0.0),
            (0.85, 0.0, 0.0),
        ]
        backward_bend_obs = {
            "obstacle_pos": (0.25, 0.0),
            "obstacle_radius": 0.14,
            "safe_radius": 0.32,
            "passable": True,
            "best_side": "LEFT",
            "clearance_left": 0.60,
            "clearance_right": 0.0,
            "lateral_offset": 0.40,
            "d_obs_lat": 0.0,
            "block_idx": 3,
            "block_start_idx": 0,
            "block_rejoin_idx": 5,
        }
        assert orig_try_detour(backward_bend_obs, now_holder[0]) is False
        assert node.active_detour is None
        node.static_wall_mask, node._static_wall_edt = saved_mask, saved_edt

        # (c) Near Goal 2 at (0.70, -0.95) -> (0.92, -0.79) (dist~0.27m) with obstacle at (0.78, -1.12),
        #     replan_around_obstacle must NOT route backward increasing GoalDist,
        #     and near-goal MPPI must NOT enter false YIELDING when a clean trajectory exists.
        node._reroute_cooldown_time = 0.0
        node.current_x = 0.70
        node.current_y = -0.95
        node.current_yaw = math.atan2(-0.79 - (-0.95), 0.92 - 0.70)
        node.final_goal_x = 0.92
        node.final_goal_y = -0.79
        node.target_node = node.find_closest_node(0.92, -0.79)
        initial_goal_dist = math.hypot(0.92 - 0.70, -0.79 - (-0.95))

        assert orig_replan(0.78, -1.12, r_safe=0.36) is True
        assert node.node_path[-1] == node.target_node
        assert all(node.map_data[nid]["x"] >= node.current_x - 0.10 for nid in node._unpruned_node_path)
        max_plan_goal_dist = max(math.hypot(0.92 - pt[0], -0.79 - pt[1]) for pt in node.path_plan)
        assert max_plan_goal_dist <= initial_goal_dist + 0.02

        node.obstacles = np.array([[0.78, -1.12], [0.76, -1.12], [0.80, -1.12]], dtype=np.float32)
        node._obstacle_blocking_path = True
        now_holder[0] = 1605.0
        node.control_loop()
        assert node.state == "NAVIGATING"
    finally:
        node.destroy_node()


def test_chaikin_edt_smoothing_fallback_soft_clearance_and_congestion_mode(monkeypatch):
    """Verify EDT-verified Chaikin corner smoothing, per-corner fallback, soft clearance penalty, and congestion-mode smoothing."""
    now_holder = [1700.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # Build a 4m x 4m (80x80 at 0.05m/px) open static map with origin (-2.0, -2.0)
        res = 0.05
        w, h = 80, 80
        node.static_map_resolution = res
        node.static_map_origin_x = -2.0
        node.static_map_origin_y = -2.0
        node.static_map_width = w
        node.static_map_height = h
        occ = np.zeros((h, w), dtype=bool)
        occ[0, :] = True
        occ[-1, :] = True
        occ[:, 0] = True
        occ[:, -1] = True
        # 1. Chaikin corner smoothing in open space rounds a 90-deg corner smoothly inside the bend
        _install_graph_dict(node, {
            "A": (0.0, 0.0, [("B", 1.0)]),
            "B": (1.0, 0.0, [("A", 1.0), ("C", 1.0)]),
            "C": (1.0, 1.0, [("B", 1.0)]),
        })
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.odom_ready = True
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.enable_congestion_aware_routing = True  # preserve B so corner is smoothed rather than LoS-shortened A->C
        node._set_node_path_plan(["A", "B", "C"], "A", 1.0, 1.0)
        assert node.node_path == ["A", "B", "C"]
        # Filleted corner must contain points strictly inside the bend (0.65 < x < 0.99, 0.01 < y < 0.35)
        interior_curve = [
            pt for pt in node.path_plan
            if 0.60 < pt[0] < 0.98 and 0.02 < pt[1] < 0.38
        ]
        assert len(interior_curve) >= 3, f"Expected smooth Chaikin corner points, got {node.path_plan}"

        # When robot has already passed backward start_node A in congestion mode, A is dropped from node_path too
        node.current_x = 0.25
        node.current_y = 0.0
        node._set_node_path_plan(["A", "B", "C"], "A", 1.0, 1.0)
        assert node.node_path == ["B", "C"]
        assert min(pt[0] for pt in node.path_plan) >= 0.24
        node.current_x = 0.0
        node.current_y = 0.0

        # 2. If an avoid_zone disc blocks the wide fillet, Chaikin tightens; if it blocks all fillets, it falls back to exact corner
        node._set_node_path_plan(
            ["A", "B", "C"], "A", 1.0, 1.0,
            extra_avoid=[(0.82, 0.18, 0.18)],
        )
        assert all(
            math.hypot(pt[0] - 0.82, pt[1] - 0.18) >= 0.175
            for pt in node.path_plan
        )
        assert min(math.hypot(pt[0] - 1.0, pt[1] - 0.0) for pt in node.path_plan) <= 0.07

        node._set_node_path_plan(
            ["A", "B", "C"], "A", 1.0, 1.0,
            extra_avoid=[(0.85, 0.15, 0.1495)],
        )
        assert all(
            math.hypot(pt[0] - 0.85, pt[1] - 0.15) >= 0.149
            for pt in node.path_plan
        )
        assert min(math.hypot(pt[0] - 1.0, pt[1] - 0.0) for pt in node.path_plan) <= 0.01

        # 3. If a static wall corner sits inside the fillet, per-corner EDT fallback protects Corner 1 while smoothing Corner 2
        occ_corner = occ.copy()
        # Wall block whose top-right edge reaches near (0.85, 0.15) inside Corner 1 (1.0, 0.0)
        # Keep (0,0)->(1,0)->(1,1) >= 0.25m clear while the corner cut passes < 0.19m from the block
        for gy in range(h):
            wy = -2.0 + (gy + 0.5) * res
            for gx in range(w):
                wx = -2.0 + (gx + 0.5) * res
                if 0.55 <= wx <= 0.75 and 0.25 <= wy <= 0.45:
                    occ_corner[gy, gx] = True
        node._static_wall_edt = distance_transform_edt(~occ_corner).astype(np.float32) * np.float32(res)
        _install_graph_dict(node, {
            "A": (0.0, 0.0, [("B", 1.0)]),
            "B": (1.0, 0.0, [("A", 1.0), ("C", 1.0)]),
            "C": (1.0, 1.2, [("B", 1.0), ("D", 1.0)]),
            "D": (0.0, 1.2, [("C", 1.0)]),
        })
        node._static_wall_edt = distance_transform_edt(~occ_corner).astype(np.float32) * np.float32(res)
        node._set_node_path_plan(["A", "B", "C", "D"], "A", 0.0, 1.2)
        # Every segment in path_plan must maintain >= 0.19m wall clearance
        for (x1, y1, _), (x2, y2, _) in zip(node.path_plan[:-1], node.path_plan[1:]):
            assert node._is_segment_clear_static(x1, y1, x2, y2, min_clearance_m=0.19)
        # Corner 2 at C=(1.0, 1.2) is open, so smoothing rounds C (x < 0.98 near y in [0.85, 1.18])
        c2_curve = [pt for pt in node.path_plan if 0.65 < pt[0] < 0.98 and 0.85 < pt[1] < 1.19]
        assert len(c2_curve) >= 3

        # 4. Soft clearance penalty replaces hard wide_clear (0.24m) drop and relaxed direct_clear (0.19-0.20m) works
        occ_aisle = np.zeros((h, w), dtype=bool)
        occ_aisle[0, :] = True
        occ_aisle[-1, :] = True
        occ_aisle[:, 0] = True
        occ_aisle[:, -1] = True
        # Put a wall pinching the direct aisle to 0.20m clearance (y_wall at y = +0.20m)
        for gx in range(w):
            wx = -2.0 + (gx + 0.5) * res
            if -0.2 <= wx <= 1.7:
                gy_w = int((0.20 - (-2.0)) / res)
                occ_aisle[gy_w, gx] = True
        _install_graph_dict(node, {
            "S_tight": (0.4, 0.0, [("G", 1.1)]),
            "S_wide": (-0.6, -0.6, [("G", 2.2)]),
            "G": (1.5, 0.0, [("S_tight", 1.1), ("S_wide", 2.2)]),
        })
        node._static_wall_edt = distance_transform_edt(~occ_aisle).astype(np.float32) * np.float32(res)
        node.enable_congestion_aware_routing = False
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        # S_tight approach has 0.20m (<0.24m) clearance, S_wide has >=0.50m but adds >1.8m detour:
        # without hard wide_clear drop, _plan_best_node_path picks S_tight!
        path, chosen_start = node._plan_best_node_path("G")
        assert chosen_start == "S_tight"
        assert path == ["S_tight", "G"]

        # Relaxed direct_clear (~0.19-0.20m) allows direct straight path when aisle has 0.20m clearance
        node.goal_callback(SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=1.5, y=0.0))))
        assert node.state == "NAVIGATING"
        assert all(abs(pt[1]) < 0.05 for pt in node.path_plan)
    finally:
        node.destroy_node()


def test_094338_leg_clearance_reroute_no_loop_and_smooth_startup(monkeypatch):
    """Replay 20261210_094338 log regressions: leg flank/pivot safety, bounded compact-room detours, short bypass TTL, smooth startup."""
    now_holder = [2000.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    try:
        _install_real_room_graph(node)
        node._load_static_map_file("my_room_map")
        node.odom_ready = True
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))

        # 1. Regenerated compact my_room_map graph caps cross-room Euclidean chords (<= 1.15m), avoiding 1.7m+ jumps
        max_edge_len = max(
            math.hypot(node.map_data[e["to_node"]]["x"] - n["x"], node.map_data[e["to_node"]]["y"] - n["y"])
            for n in node.map_data.values()
            for e in n["edges"]
        )
        assert max_edge_len <= 1.15, f"Expected compact-room Euclidean edges <= 1.15m, got {max_edge_len:.3f}m"

        # 2. Wheel-flank blind zone (-0.115 <= x_rel < -0.01) & pivot pinch at 0.163m unmapped leg
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        # Leg points right beside left wheel flank at x_rel = -0.06m, y_rel = +0.16m
        node.obstacles = np.array([[-0.06, 0.16], [-0.04, 0.16]], dtype=np.float32)
        d_front, _ = node.check_proximity_and_clearance()
        assert d_front < 0.18, f"Expected wheel-flank obstacle detected in d_front, got {d_front:.3f}m"

        # Standing leg in front-right at 0.163m must NOT permit in-place spin into leg
        node.static_wall_mask = None
        node._static_wall_edt = None
        node.obstacles = np.array([[0.12, -0.11], [0.13, -0.10]], dtype=np.float32)
        assert node._is_pure_pivot_clear_of_forward_pinch(0.163) is False

        # 3. 09:45:23 scenario: Pose=(-0.96, 0.10), Goal=(-0.27, 0.56), obs=(-1.21, -0.21) + (-0.59, -0.27)
        # Replan must not detour backward across the entire room (> 1.4m from goal / > 1.8m path length)
        node._load_static_map_file("my_room_map")
        node.current_x = -0.96
        node.current_y = 0.10
        node.current_yaw = math.radians(150.0)
        node.final_goal_x = -0.27
        node.final_goal_y = 0.56
        node.target_node = node.find_closest_node(node.final_goal_x, node.final_goal_y)
        node._obstacle_memory = [{"pos": (-0.59, -0.27), "radius": 0.34, "expire_time": now_holder[0] + 20.0}]
        path, chosen_start = node._plan_best_node_path(
            node.target_node,
            ox=-1.21,
            oy=-0.21,
            safe_radius=0.34,
            exclude_same_node=True,
            obstacle_centers=[(-1.21, -0.21, 0.34)],
            reject_core_collision=True,
        )
        assert path, "Expected valid avoidance path in compact room"
        if chosen_start in node.map_data:
            s_goal_d = math.hypot(
                node.map_data[chosen_start]["x"] - node.final_goal_x,
                node.map_data[chosen_start]["y"] - node.final_goal_y,
            )
            assert s_goal_d < 1.15, f"Chosen start {chosen_start} regressed across room (dist to goal={s_goal_d:.2f}m)"

        # 4. 09:45:28 scenario: _try_local_detour skips post-pivot (>38 deg) misalignment and expires quickly (<5s)
        node.static_wall_mask = None
        node._static_wall_edt = None
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = math.radians(60.0)
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.current_target_index = 0
        node.active_detour = None
        node._obstacle_memory.clear()
        corridor_obs = {
            "obstacle_pos": (0.75, 0.0),
            "obstacle_radius": 0.18,
            "safe_radius": 0.39,
            "passable": True,
            "best_side": "LEFT",
            "clearance_left": 0.60,
            "clearance_right": 0.45,
            "lateral_offset": 0.40,
            "d_obs_lat": 0.0,
            "block_idx": 7,
            "block_start_idx": 2,
            "block_rejoin_idx": 13,
        }
        assert node._try_local_detour(corridor_obs, now_holder[0]) is False
        node.current_yaw = 0.0
        assert node._try_local_detour(corridor_obs, now_holder[0]) is True
        assert len(node._obstacle_memory) == 1
        assert (node._obstacle_memory[0]["expire_time"] - now_holder[0]) <= 5.0

        # 5. Startup S-curve from rest (last_pub_v = 0.0): must NOT jump straight to min_linear_speed (0.04) on tick 1
        node.active_detour = None
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.final_goal_x = 2.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(21)]
        node.current_target_index = 0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        node._is_pivoting = False
        node.last_cmd_v = 0.0
        node.last_pub_v = 0.0
        node.last_target_v = 0.0
        node._scurve_filter.reset(0.0, 0.0)
        node._scurve_synced_v = 0.0
        node._scurve_synced_w = 0.0
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))

        cmds.clear()
        for tick in range(6):
            now_holder[0] = 2100.0 + 0.1 * tick
            node.control_loop()
        launch_vs = [v for (v, _) in cmds]
        assert launch_vs[0] < 0.025, f"Startup tick-1 jumped abruptly to {launch_vs[0]:.4f} m/s ({launch_vs})"
        assert launch_vs[-1] >= node.min_linear_speed - 1e-6
    finally:
        node.destroy_node()


def test_obstacle_edge_penalty_length_normalized_and_full_path_sharp_turn_guard(monkeypatch):
    """Fix 1: length-normalized obstacle edge penalty & full-path >85 deg sharp-turn guard (12:34:19 Replan 2/3)."""
    now_holder = [2200.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        # 1. Outer/halo length normalization: 3 collinear 0.25m hops vs 1 collinear 0.75m chord -> ratio in [0.9, 1.1]
        hops_3 = [
            (0.00, 0.0, 0.25, 0.0),
            (0.25, 0.0, 0.50, 0.0),
            (0.50, 0.0, 0.75, 0.0),
        ]
        chord_1 = (0.00, 0.0, 0.75, 0.0)
        for obs in [(0.375, 0.28, 0.36), (0.375, 0.36, 0.36), (0.12, 0.28, 0.36)]:
            pen_3 = sum(
                node._compute_obstacle_edge_penalty(x1, y1, x2, y2, centers=[obs])
                for x1, y1, x2, y2 in hops_3
            )
            pen_1 = node._compute_obstacle_edge_penalty(*chord_1, centers=[obs])
            assert pen_1 > 0.0
            ratio = pen_3 / pen_1
            assert 0.9 <= ratio <= 1.1, f"Expected normalized ratio in [0.9, 1.1] for {obs}, got {ratio:.3f} ({pen_3:.3f}/{pen_1:.3f})"

        # Core collision zone (< 0.22m) still enforces >= 10.0 collision barrier even on short edges
        short_core = node._compute_obstacle_edge_penalty(0.0, 0.0, 0.10, 0.0, centers=[(0.05, 0.15, 0.36)])
        mid_core = node._compute_obstacle_edge_penalty(0.0, 0.0, 0.50, 0.0, centers=[(0.25, 0.15, 0.36)])
        assert short_core >= 10.0
        assert mid_core >= 10.0

        # 2. _plan_best_node_path: near-zero-offset start candidate with 165+ deg hairpin loses to smooth <= 45 deg multi-hop path
        # Robot at (0.0, 0.0), target G at (3.00, 0.0).
        # S_hair (0.04, 0.0) -> P_rev (-0.20, 0.04) -> G (3.00, 0.0) is closer (0.04m vs 0.10m) and shorter (3.05m vs 3.15m)
        # than S_smooth (0.08, -0.06) -> M1 -> M2 -> G, so only the >85 deg hairpin penalty flips it!
        _install_graph_dict(node, {
            "S_hair": (0.04, 0.0, [("P_rev", 0.25)]),
            "P_rev": (-0.20, 0.04, [("S_hair", 0.25), ("G", 2.80)]),
            "S_smooth": (0.08, -0.06, [("M1", 1.05)]),
            "M1": (1.08, -0.12, [("S_smooth", 1.05), ("M2", 1.05)]),
            "M2": (2.08, -0.06, [("M1", 1.05), ("G", 1.05)]),
            "G": (3.00, 0.0, [("P_rev", 2.80), ("M2", 1.05)]),
        })
        node.current_x = 0.0
        node.current_y = 0.0
        node.final_goal_x = 3.00
        node.final_goal_y = 0.0
        node.target_node = "G"
        for yaw_deg in (0.0, 170.0):
            node.current_yaw = math.radians(yaw_deg)
            path_hp, start_hp = node._plan_best_node_path("G")
            assert start_hp == "S_smooth"
            assert "P_rev" not in path_hp
            assert path_hp == ["S_smooth", "M1", "M2", "G"]

        # When M1->M2 is blocked by a d_seg < 0.22m obstacle, planner still avoids the core obstacle!
        path_obs, _ = node._plan_best_node_path("G", obstacle_centers=[(1.58, -0.09, 0.36)])
        assert "P_rev" in path_obs

        # 3. Replay 12:34:19 Replan 2/3 on my_room_map: direct southern hallway (N42->N32->N1->N39)
        # must beat 165 deg north hairpin (N42->N44->N39) and north-west detour (N31->N9->N39).
        _install_real_room_graph(node)
        node._load_static_map_file("my_room_map")
        node.current_x = -0.104
        node.current_y = -0.468
        node.current_yaw = math.radians(-90.0)
        node.final_goal_x = -0.104
        node.final_goal_y = -1.268
        node.target_node = "N39"
        # Place side obstacle in east bypass near (0.22, -0.75) so N42->N32->N1->N39 and N44->N39 are both in halo/outer zone
        east_obs = [(0.22, -0.75, 0.36)]
        south_pen = sum(
            node._compute_obstacle_edge_penalty(
                node.map_data[u]["x"], node.map_data[u]["y"],
                node.map_data[v]["x"], node.map_data[v]["y"],
                centers=east_obs,
            )
            for u, v in [("N42", "N32"), ("N32", "N1"), ("N1", "N39")]
        )
        n44_pen = node._compute_obstacle_edge_penalty(
            node.map_data["N44"]["x"], node.map_data["N44"]["y"],
            node.map_data["N39"]["x"], node.map_data["N39"]["y"],
            centers=east_obs,
        )
        assert south_pen < n44_pen

        # Even if robot briefly points north (+72 deg) at N42 after recovery spin, _plan_best_node_path
        # must not take N42->N44->N39 or N31->N9->N39 over the direct southern progression.
        node.current_yaw = math.radians(72.0)
        replan_path, _ = node._plan_best_node_path(
            "N39", exclude_same_node=True, obstacle_centers=east_obs
        )
        assert replan_path
        assert "N44" not in replan_path
        assert "N9" not in replan_path
    finally:
        node.destroy_node()


def test_corner_safe_string_pulling_preserves_n29_clearance_and_tight_aisle(monkeypatch):
    """Fix 2: multi-hop string-pulling preserves >=0.23m corner clearance while keeping 0.19-0.20m tight-aisle fallback."""
    now_holder = [2300.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        _install_real_room_graph(node)
        node._load_static_map_file("my_room_map")
        node.odom_ready = True
        node.cmd_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
        node.mission_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_alert_pub = SimpleNamespace(publish=lambda m: None)
        node.enable_congestion_aware_routing = False
        node.obstacles = np.empty((0, 2), dtype=np.float32)

        # 1. Replay Goal 2 (N59 -> N39 at (-0.02, -1.36)) and Goal 5 (N26 -> N39 at (-0.13, -1.35))
        # Multi-hop shortcuts N16->goal (0.20m) and N26->N41 (0.212m across N29) must NOT erase protective waypoints.
        for start_nid, goal_xy, forbidden_collapsed, expected_bend_nodes in [
            ("N59", (-0.02, -1.36), ["N16"], {"N16"}),
            ("N26", (-0.13, -1.35), ["N41"], {"N16", "N33", "N34"}),
        ]:
            node.current_x = node.map_data[start_nid]["x"]
            node.current_y = node.map_data[start_nid]["y"]
            node.current_yaw = 0.0
            node.state = "IDLE"
            node.goal_callback(SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=goal_xy[0], y=goal_xy[1]))))
            assert node.state == "NAVIGATING"
            assert node.node_path != forbidden_collapsed, (
                f"{start_nid}->{goal_xy} collapsed to {node.node_path}"
            )
            assert "N39" in node.node_path and (set(node.node_path) & expected_bend_nodes), (
                f"Expected protective bend node {expected_bend_nodes} + N39 in {node.node_path}"
            )
            cb_n29_clrs = [
                node._segment_min_clearance_static(p1[0], p1[1], p2[0], p2[1])
                for p1, p2 in zip(node.path_plan[:-1], node.path_plan[1:])
                if min(p1[1], p2[1]) > -1.20
            ]
            assert cb_n29_clrs and min(cb_n29_clrs) >= 0.22, (
                f"Expected goal_callback N29 bend clearance >= 0.22m for {start_nid}->{goal_xy}, got {min(cb_n29_clrs):.4f}m"
            )

            # Also verify direct _set_node_path_plan on the full Dijkstra chain does not collapse
            node._set_node_path_plan([start_nid, "N57", "N16", "N41", "N39"], start_nid, goal_xy[0], goal_xy[1])
            assert node.node_path != forbidden_collapsed
            assert "N16" in node.node_path and "N39" in node.node_path

            # Dense waypoints rounding the N29 corner (y > -1.20) must stay well clear of 0.19-0.212m grazing
            n29_clrs = [
                node._segment_min_clearance_static(p1[0], p1[1], p2[0], p2[1])
                for p1, p2 in zip(node.path_plan[:-1], node.path_plan[1:])
                if min(p1[1], p2[1]) > -1.20
            ]
            assert n29_clrs and min(n29_clrs) >= 0.22, (
                f"Expected N29 bend clearance >= 0.22m for {start_nid}->{goal_xy}, got {min(n29_clrs):.4f}m"
            )

        # 2. Synthetic corner + tight target_node: j == i + 2 only skips tight target_node, never earlier turn node
        res = 0.05
        w, h = 80, 80
        node.static_map_resolution = res
        node.static_map_origin_x = -2.0
        node.static_map_origin_y = -2.0
        node.static_map_width = w
        node.static_map_height = h
        occ = np.zeros((h, w), dtype=bool)
        occ[0, :] = True
        occ[-1, :] = True
        occ[:, 0] = True
        occ[:, -1] = True
        # Corner wall block leaves (0,0)->(1.0,0)->(1.0,1.0) >=0.25m clear,
        # while direct diagonal (0,0)->(1.08, 0.95) passes <0.18m from the block
        for gy in range(h):
            wy = -2.0 + (gy + 0.5) * res
            for gx in range(w):
                wx = -2.0 + (gx + 0.5) * res
                if 0.20 <= wx <= 0.35 and 0.45 <= wy <= 0.60:
                    occ[gy, gx] = True
        # Second wall near y=1.175 so T_tight=(1.0, 1.0) has edt=0.15m (<0.22m), while goal=(1.08, 0.95) has >=0.20m
        for gx in range(w):
            wx = -2.0 + (gx + 0.5) * res
            if 0.70 <= wx <= 1.30:
                gy_w = int((1.16 - (-2.0)) / res)
                occ[gy_w, gx] = True
        _install_graph_dict(node, {
            "S": (0.0, 0.0, [("C", 1.0)]),
            "C": (1.0, 0.0, [("S", 1.0), ("T_tight", 1.0)]),
            "T_tight": (1.0, 1.0, [("C", 1.0)]),
        })
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.current_x = 0.0
        node.current_y = 0.0
        node.target_node = "T_tight"
        node._set_node_path_plan(["S", "C", "T_tight"], "S", 1.08, 0.95)
        assert "C" in node.node_path, f"Turn node C was wrongly erased: {node.node_path}"
        assert "T_tight" not in node.node_path, f"Tight target_node T_tight should be skipped from C: {node.node_path}"

        # 3. Tight 0.20m straight aisle (sub-chain <= 0.21m) STILL allows multi-hop string-pulling at 0.19-0.20m
        occ_aisle = np.zeros((h, w), dtype=bool)
        occ_aisle[0, :] = True
        occ_aisle[-1, :] = True
        occ_aisle[:, 0] = True
        occ_aisle[:, -1] = True
        for gx in range(w):
            wx = -2.0 + (gx + 0.5) * res
            if -0.2 <= wx <= 1.7:
                gy_w = int((0.20 - (-2.0)) / res)
                occ_aisle[gy_w, gx] = True
        _install_graph_dict(node, {
            "A0": (0.0, 0.0, [("A1", 0.5)]),
            "A1": (0.5, 0.0, [("A0", 0.5), ("A2", 0.5)]),
            "A2": (1.0, 0.0, [("A1", 0.5), ("A3", 0.5)]),
            "A3": (1.5, 0.0, [("A2", 0.5)]),
        })
        node.static_wall_mask = occ_aisle
        node._static_wall_edt = distance_transform_edt(~occ_aisle).astype(np.float32) * np.float32(res)
        node.current_x = 0.0
        node.current_y = 0.0
        node._set_node_path_plan(["A0", "A1", "A2", "A3"], "A0", 1.5, 0.0)
        assert node.node_path == ["A3"]
        assert all(abs(pt[1]) < 0.02 for pt in node.path_plan)
    finally:
        node.destroy_node()


def test_recovery_and_reroute_pin_close_pinch_over_distant_background(monkeypatch):
    """Fix 3: close 0.18m corner pinch pins _last_recovery_hazard & _obstacle_memory without promoting 0.60m background."""
    now_holder = [2400.0]
    node = _make_node(monkeypatch, now_holder)
    try:
        _install_graph_dict(node, {
            "S": (0.0, 0.0, [("F", 0.7), ("B", 0.5)]),
            "F": (0.7, 0.0, [("S", 0.7), ("G", 0.8)]),
            "B": (0.1, -0.45, [("S", 0.5), ("B2", 0.7)]),
            "B2": (0.8, -0.45, [("B", 0.7), ("G", 0.6)]),
            "G": (1.5, 0.0, [("F", 0.8), ("B2", 0.6)]),
        })
        res = 0.05
        w, h = 80, 80
        node.static_map_resolution = res
        node.static_map_origin_x = -2.0
        node.static_map_origin_y = -2.0
        node.static_map_width = w
        node.static_map_height = h
        occ = np.zeros((h, w), dtype=bool)
        occ[0, :] = True
        occ[-1, :] = True
        occ[:, 0] = True
        occ[:, -1] = True
        # Static hallway walls + protruding corner at (0.18, 0.02)
        for gy in range(h):
            wy = -2.0 + (gy + 0.5) * res
            for gx in range(w):
                wx = -2.0 + (gx + 0.5) * res
                if (wy >= 0.35 or wy <= -0.75) and -0.4 <= wx <= 1.8:
                    occ[gy, gx] = True
                if 0.15 <= wx <= 0.25 and 0.00 <= wy <= 0.15:
                    occ[gy, gx] = True
        node.static_wall_mask = occ
        node._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
        node.odom_ready = True
        node.cmd_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
        node.mission_pub = SimpleNamespace(publish=lambda m: None)

        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.target_node = "G"
        node.final_goal_x = 1.5
        node.final_goal_y = 0.0
        node.node_path = ["S", "F", "G"]
        node._unpruned_node_path = ["S", "F", "G"]
        node.path_plan = [(0.08 * k, 0.0, 0.0) for k in range(18)]

        # Static corner pinch at ~0.18m ahead AND unmapped background cluster at ~0.60m ahead
        pinch_obs = np.array([[0.18, 0.02]], dtype=np.float32)
        bg_cluster = np.array([[0.60, 0.00], [0.62, 0.04], [0.61, -0.04]], dtype=np.float32)
        node.obstacles = np.vstack([pinch_obs, bg_cluster])

        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.18, 1.0))
        node._recovery_phase = None
        node.hazard_zones = []
        node._obstacle_memory = []
        node._proximity_escape_times = []
        node._proximity_escape_anchor = None

        node._execute_recovery()
        assert node._recovery_phase == "BACKUP"
        assert node.hazard_zones == [], f"Background 0.60m cluster leaked into hazard_zones: {node.hazard_zones}"
        assert node._last_recovery_hazard is not None
        hx, hy = node._last_recovery_hazard["pos"]
        assert math.hypot(hx - 0.18, hy - 0.02) < 0.03
        assert len(node._obstacle_memory) == 1
        assert math.hypot(node._obstacle_memory[0]["pos"][0] - 0.18, node._obstacle_memory[0]["pos"][1] - 0.02) < 0.03
        assert node._obstacle_memory[0]["radius"] <= 0.30
        assert math.isclose(node._obstacle_memory[0]["expire_time"], now_holder[0] + 12.0, abs_tol=1e-6)

        # trigger_reroute must plan around the ~0.18m pinch_pt, NOT the 0.60m background cluster
        seen_replan_xy = []
        orig_replan = node.replan_around_obstacle

        def _spy_replan(ox, oy, r_safe=0.42):
            seen_replan_xy.append((ox, oy, r_safe))
            return orig_replan(ox, oy, r_safe=r_safe)

        monkeypatch.setattr(node, "replan_around_obstacle", _spy_replan)
        node._yield_reroute_attempts = 0
        node.state = "YIELDING"
        node.trigger_reroute()
        assert len(seen_replan_xy) == 1
        assert math.hypot(seen_replan_xy[0][0] - 0.18, seen_replan_xy[0][1] - 0.02) < 0.03
        assert node.state == "NAVIGATING"

        # Without _last_recovery_hazard and without corridor_obs, direct close-pinch scan still beats 0.60m background
        seen_replan_xy.clear()
        node._last_recovery_hazard = None
        node.path_plan = [(0.0, 0.0, 0.0)]  # disable corridor_obs (< 3 pts)
        node.state = "YIELDING"
        node.trigger_reroute()
        assert len(seen_replan_xy) == 1
        assert math.hypot(seen_replan_xy[0][0] - 0.18, seen_replan_xy[0][1] - 0.02) < 0.03

        # Unmapped close cluster (<0.32m) in open corridor still registers 0.45m 30s hazard_zone,
        # while 0.60m cluster on streak==1 does not
        node.current_x = 0.80
        node.current_y = -0.35
        node._recovery_phase = None
        node.hazard_zones = []
        node._obstacle_memory = []
        node._proximity_escape_times = []
        node._proximity_escape_anchor = None
        node.obstacles = np.array([[1.02, -0.37], [1.04, -0.33]], dtype=np.float32)  # unmapped in open corridor
        node._execute_recovery()
        assert len(node.hazard_zones) == 1
        assert math.hypot(node.hazard_zones[0]["pos"][0] - 1.02, node.hazard_zones[0]["pos"][1] + 0.37) < 0.05

        now_holder[0] = 2425.0
        node._recovery_phase = None
        node.hazard_zones = []
        node._obstacle_memory = []
        node._proximity_escape_times = []
        node._proximity_escape_anchor = None
        node.obstacles = np.array([[1.40, -0.35], [1.42, -0.31], [1.41, -0.39]], dtype=np.float32)  # 0.60m away
        node._execute_recovery()
        assert node.hazard_zones == []
    finally:
        node.destroy_node()


def test_164512_smooth_wall_cushion_and_n15_escape_over_n11_detour(monkeypatch):
    """Replay 16:45:12 midway detour: N15 beats north hook N11 when clearing (-0.84,-0.83), and 0.24m wall cushion nudges clear."""
    np.random.seed(0)
    now_holder = [2600.0]
    node = _make_node(monkeypatch, now_holder)
    cmds = []
    try:
        graph_path = os.path.join(WS_ROOT, "maps", "json", "my_room_map_graph.json")
        with open(graph_path, "r", encoding="utf-8") as f:
            raw = json.load(f)
        node.map_data = {
            n["id"]: {
                "x": float(n["x"]),
                "y": float(n["y"]),
                "edges": [],
                **({"clearance": float(n["clearance"])} if "clearance" in n else {}),
            }
            for n in raw["nodes"]
        }
        for e in raw["edges"]:
            bc = float(e.get("base_cost", e["cost"]))
            node.map_data[e["from"]]["edges"].append({
                "to_node": e["to"],
                "base_cost": bc,
                "distance_m": bc,
                "congestion_multiplier": e.get("congestion_multiplier"),
            })
        node.node_ids = list(node.map_data.keys())
        node.node_coords = np.array([[node.map_data[nid]["x"], node.map_data[nid]["y"]] for nid in node.node_ids])
        node.node_kdtree = KDTree(node.node_coords)
        node.enable_congestion_aware_routing = False
        node._load_static_map_file("my_room_map")
        node.odom_ready = True
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))

        # 1. Replan 1 @ (-0.91, -0.63, -19.6 deg) around (-0.84, -0.83) must NOT hook north to N11
        node.current_x = -0.91
        node.current_y = -0.63
        node.current_yaw = math.radians(-19.6)
        node.final_goal_x = -0.53
        node.final_goal_y = -1.29
        node.target_node = "N66"
        node._obstacle_memory = [{"pos": (-0.84, -0.83), "radius": 0.30, "expire_time": now_holder[0] + 12.0}]
        node.hazard_zones = []
        path, chosen_start = node._plan_best_node_path(
            "N66",
            ox=-0.84,
            oy=-0.83,
            safe_radius=0.34,
            exclude_same_node=True,
            obstacle_centers=[(-0.84, -0.83, 0.34)],
            reject_core_collision=True,
        )
        assert path, "Expected valid avoidance path"
        assert chosen_start != "N11", f"Should not detour North to N11 when N15 escapes cleanly; got {path}"
        assert chosen_start in ("N15", "N10", "N3", "N34")

        # 2. Static wall repulsion dist >= 0.24m nudges left away from right-hand wall point (-0.84, -0.83) at 0.20m
        assert node.static_repulsive_dist >= 0.23
        node.state = "NAVIGATING"
        node.current_x = -0.84
        node.current_y = -0.63
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(-0.84 + 0.1 * k, -0.63, 0.0) for k in range(15)]
        node.final_goal_x = 0.56
        node.final_goal_y = -0.63
        # Points at y=-0.83 are near mapped bed wall (static corner) and 0.20m right of path
        node.obstacles = np.array([[-0.84, -0.83], [-0.74, -0.83], [-0.64, -0.83]], dtype=np.float32)
        node.dynamic_obstacles = []
        node._is_pivoting = False
        node.last_cmd_v = 0.10
        node.last_pub_v = 0.10
        node.last_target_v = 0.10
        node._scurve_filter.reset(0.10, 0.0)
        node._scurve_synced_v = 0.10
        node._scurve_synced_w = 0.0
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.20, 2.0))
        cmds.clear()
        for step in range(5):
            now_holder[0] = 2610.0 + 0.1 * step
            node.control_loop()
        assert cmds[-1][1] > 0.01, f"Expected positive left steering cushion from right wall, got {cmds}"
    finally:
        node.destroy_node()
