"""Unit tests for the Deterministic AMCL Covariance Guard in RouteRunner."""

import json
import math
import os
import sys
from types import SimpleNamespace

import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool, String


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


class _FakeFuture:
    def __init__(self, done=False, result=None):
        self._done = done
        self._result = result

    def done(self):
        return self._done

    def result(self):
        return self._result


class _FakeClient:
    def __init__(self, ready=True, future=None):
        self.ready = ready
        self.future = future if future is not None else _FakeFuture(done=False)
        self.calls = 0

    def service_is_ready(self):
        return self.ready

    def call_async(self, req):
        self.calls += 1
        return self.future


def _make_node(monkeypatch, now_holder=None):
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    states_pub = []
    mission_pub = []
    cmds = []

    node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
    node.path_pub = SimpleNamespace(publish=lambda m: None)
    node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
    node.mission_pub = SimpleNamespace(publish=lambda m: mission_pub.append(json.loads(m.data)))
    node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
    node.obs_alert_pub = SimpleNamespace(publish=lambda m: None)
    node.ml_obs_pub = SimpleNamespace(publish=lambda m: None)
    node.health_ml_pub = SimpleNamespace(publish=lambda m: None)
    node.mppi_tuner_pub = SimpleNamespace(publish=lambda m: None)

    monkeypatch.setattr(node, "update_robot_pose", lambda: True)
    monkeypatch.setattr(node, "_check_wheel_slip", lambda: False)
    monkeypatch.setattr(node, "_check_runtime_map_consistency", lambda now: False)
    if now_holder is not None:
        monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])

    return node, states_pub, mission_pub, cmds


def _publish_amcl_cov(node, xx: float, yy: float, yaw: float):
    msg = PoseWithCovarianceStamped()
    cov = [0.0] * 36
    cov[0] = xx
    cov[7] = yy
    cov[35] = yaw
    msg.pose.covariance = cov
    node._amcl_pose_callback(msg)


def test_guard_runs_with_enable_ml_drift_false_and_respects_activity_gating(monkeypatch):
    """Guard executes inside control_loop even with enable_ml_drift=False and gates on state/recovery/amcl."""
    now_holder = [100.0]
    node, _, _, _ = _make_node(monkeypatch, now_holder)
    try:
        node.enable_ml_drift = False
        node.state = "NAVIGATING"
        node._recovery_phase = None
        node._has_amcl_pose = False
        node.path_plan = [(1.0, 0.0, 0.0)]
        node.current_x = 0.0
        node.current_y = 0.0

        # Without AMCL pose, high raw cov fields must not trigger guard
        node._amcl_cov_xx = 0.08
        node._amcl_cov_yy = 0.08
        for k in range(8):
            now_holder[0] = 100.0 + 0.1 * k
            assert node._check_amcl_covariance_guard(now_holder[0]) is False
        assert node._amcl_cov_derated is False

        # Once _amcl_pose_callback sets _has_amcl_pose=True, control_loop triggers Tier 1 derate
        _publish_amcl_cov(node, xx=0.05, yy=0.05, yaw=0.01)  # pos_std = sqrt(0.10) ~= 0.316 > 0.22
        assert node._has_amcl_pose is True
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (2.0, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
        monkeypatch.setattr(node, "_plan_mppi_or_hold", lambda *a, **kw: None, raising=False)
        # Keep control_loop fast after guard check by returning early on empty path_plan
        node.path_plan = []
        for k in range(5):
            now_holder[0] = 101.0 + 0.1 * k
            node.control_loop()
        assert node._amcl_cov_derated is True
        assert math.isclose(node.v_max, node._base_v_max * 0.65, rel_tol=1e-6)

        # Active recovery pauses guard without clearing _amcl_cov_derated, resets ticks
        node._recovery_phase = "BACKUP"
        assert node._check_amcl_covariance_guard(102.0) is False
        assert node._amcl_cov_warn_ticks == 0
        assert node._amcl_cov_crit_ticks == 0
        assert node._amcl_cov_derated is True

        # Transition to IDLE restores _amcl_cov_derated and nominal limits
        node._recovery_phase = None
        node.state = "IDLE"
        assert node._check_amcl_covariance_guard(102.1) is False
        assert node._amcl_cov_derated is False
        assert math.isclose(node.v_max, node._base_v_max, rel_tol=1e-6)
    finally:
        node.destroy_node()


def test_tier1_derate_hysteresis_and_shared_drift_coordination(monkeypatch):
    """Tier 1 derates at 5 ticks, restores after 1.5s clear, and coordinates cleanly with _drift_derated."""
    now_holder = [200.0]
    node, _, _, _ = _make_node(monkeypatch, now_holder)
    try:
        node.enable_ml_drift = True
        node.state = "NAVIGATING"
        node._recovery_phase = None
        base_v = node._base_v_max
        base_c = node._base_cruise_v
        base_la = node._base_lookahead_dist
        expected_la = min(base_la, max(0.18, base_la * 0.80))

        # 4 warn ticks: not yet derated
        _publish_amcl_cov(node, xx=0.04, yy=0.04, yaw=0.01)  # pos_std = 0.2828 > 0.22
        for k in range(4):
            assert node._check_amcl_covariance_guard(200.0 + 0.1 * k) is False
        assert node._amcl_cov_warn_ticks == 4
        assert node._amcl_cov_derated is False
        assert math.isclose(node.v_max, base_v, rel_tol=1e-6)

        # 5th warn tick -> Tier 1 derate engaged
        assert node._check_amcl_covariance_guard(200.4) is False
        assert node._amcl_cov_warn_ticks == 5
        assert node._amcl_cov_derated is True
        assert math.isclose(node.v_max, base_v * 0.65, rel_tol=1e-6)
        assert math.isclose(node.cruise_linear_speed, base_c * 0.65, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, expected_la, rel_tol=1e-6)

        # Covariance in hysteresis deadband (0.73*0.22=0.1606 < 0.18 <= 0.22) must NOT restore
        _publish_amcl_cov(node, xx=0.0162, yy=0.0162, yaw=0.01)  # pos_std = 0.18
        for k in range(20):
            node._check_amcl_covariance_guard(201.0 + 0.1 * k)
        assert node._amcl_cov_derated is True

        # Covariance clears below hysteresis thresholds (pos_std <= 0.73*0.22, yaw_var <= 0.5*0.12)
        _publish_amcl_cov(node, xx=0.005, yy=0.005, yaw=0.02)  # pos_std = 0.10 <= 0.1606, yaw=0.02 <= 0.06
        node._check_amcl_covariance_guard(205.0)
        assert node._amcl_cov_derated is True  # starts 1.5s timer
        node._check_amcl_covariance_guard(206.4)
        assert node._amcl_cov_derated is True  # 1.4s < 1.5s
        node._check_amcl_covariance_guard(206.5)
        assert node._amcl_cov_derated is False
        assert math.isclose(node.v_max, base_v, rel_tol=1e-6)
        assert math.isclose(node.cruise_linear_speed, base_c, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, base_la, rel_tol=1e-6)

        # Shared coordination 1: Both _drift_derated and _amcl_cov_derated active;
        # AMCL clears first -> speed MUST stay derated because _drift_derated is True.
        _publish_amcl_cov(node, xx=0.001, yy=0.001, yaw=0.15)  # yaw_var > 0.12 triggers warn
        for k in range(5):
            node._check_amcl_covariance_guard(210.0 + 0.1 * k)
        assert node._amcl_cov_derated is True
        node._drift_derated = True
        node._sync_speed_derate()

        _publish_amcl_cov(node, xx=0.001, yy=0.001, yaw=0.01)
        node._check_amcl_covariance_guard(211.0)
        node._check_amcl_covariance_guard(212.6)
        assert node._amcl_cov_derated is False
        assert node._drift_derated is True
        assert math.isclose(node.v_max, base_v * 0.65, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, expected_la, rel_tol=1e-6)

        # Shared coordination 2: _amcl_cov_derated=True while _reset_ml_drift_state / _check_ml_drift_and_slip clears _drift_derated
        _publish_amcl_cov(node, xx=0.05, yy=0.05, yaw=0.01)
        for k in range(5):
            node._check_amcl_covariance_guard(215.0 + 0.1 * k)
        assert node._amcl_cov_derated is True
        node._reset_ml_drift_state(restore_limits=True, clear_alert=True)
        assert node._drift_derated is False
        assert math.isclose(node.v_max, base_v * 0.65, rel_tol=1e-6)
        assert math.isclose(node.cruise_linear_speed, base_c * 0.65, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, expected_la, rel_tol=1e-6)

        # Also test _check_ml_drift_and_slip recovery branch while _amcl_cov_derated=True
        node._drift_derated = True
        node.last_pub_v = 0.10
        node._odom_pose = (0.0, 0.0, 0.0)
        monkeypatch.setattr(node.drift_detector, "push_and_evaluate", lambda s: (0.1, "OK", "NONE", {}))
        node._check_ml_drift_and_slip(216.0)
        node._check_ml_drift_and_slip(217.6)
        assert node._drift_derated is False
        assert math.isclose(node.v_max, base_v * 0.65, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, expected_la, rel_tol=1e-6)
    finally:
        node.destroy_node()


def test_tier2_critical_relocalization_success_failure_timeout_and_resets(monkeypatch):
    """Tier 2 stops robot, triggers /trigger_auto_relocalization, handles async results & retry/cooldown limits."""
    now_holder = [300.0]
    node, states_pub, mission_pub, cmds = _make_node(monkeypatch, now_holder)
    try:
        node.enable_ml_drift = False
        node.state = "NAVIGATING"
        node._recovery_phase = None
        node.odom_ready = True
        node.map_data = {"N1": {"x": 0.0, "y": 0.0, "edges": []}}
        node.node_ids = ["N1"]
        node.node_coords = [[0.0, 0.0]]
        from scipy.spatial import KDTree
        node.node_kdtree = KDTree(node.node_coords)

        # Case A: Service ready -> triggers async call at 10 critical ticks, holds robot, resumes on success
        fut = _FakeFuture(done=False)
        client = _FakeClient(ready=True, future=fut)
        node._relocalize_client = client
        _publish_amcl_cov(node, xx=0.10, yy=0.10, yaw=0.05)  # pos_std = 0.447 > 0.35

        for k in range(9):
            assert node._check_amcl_covariance_guard(300.0 + 0.1 * k) is False
        assert client.calls == 0

        # 10th tick triggers relocalization
        assert node._check_amcl_covariance_guard(300.9) is True
        assert client.calls == 1
        assert node._amcl_cov_reloc_pending is True
        assert node._amcl_reloc_attempts_goal == 1
        assert cmds[-1] == (0.0, 0.0)

        # While pending, keeps returning True and stopping robot
        assert node._check_amcl_covariance_guard(301.5) is True
        assert node.state == "NAVIGATING"

        # Future completes with success=True -> clears pending, resets crit ticks, resumes control_loop
        fut._done = True
        fut._result = SimpleNamespace(success=True, message="relocalized")
        assert node._check_amcl_covariance_guard(301.6) is False
        assert node._amcl_cov_reloc_pending is False
        assert node._amcl_cov_crit_ticks == 0
        assert node.state == "NAVIGATING"

        # Case B: Second critical event on same goal -> retry already exhausted -> halts with MAP_MISMATCH
        for k in range(9):
            assert node._check_amcl_covariance_guard(320.0 + 0.1 * k) is False
        assert node._check_amcl_covariance_guard(320.9) is True
        assert client.calls == 1  # not called a second time
        assert node.state == "IDLE"
        assert states_pub[-1] == "MAP_MISMATCH"
        assert mission_pub[-1]["state"] == "MAP_MISMATCH"

        # Case C: Goal reset via goal_callback resets _amcl_reloc_attempts_goal & _amcl_cov_derated
        node._amcl_cov_derated = True
        node._sync_speed_derate()
        goal = PoseStamped()
        goal.pose.position.x = 0.0
        goal.pose.position.y = 0.0
        node.goal_callback(goal)
        assert node._amcl_reloc_attempts_goal == 0
        assert node._amcl_cov_derated is False
        assert math.isclose(node.v_max, node._base_v_max, rel_tol=1e-6)

        # Case D: Async failure (res.success=False) -> immediate MAP_MISMATCH fault
        node.state = "NAVIGATING"
        _publish_amcl_cov(node, xx=0.01, yy=0.01, yaw=0.40)  # yaw_var=0.40 > 0.30
        fut_fail = _FakeFuture(done=False)
        client_fail = _FakeClient(ready=True, future=fut_fail)
        node._relocalize_client = client_fail
        for k in range(10):
            res_guard = node._check_amcl_covariance_guard(340.0 + 0.1 * k)
        assert res_guard is True
        assert client_fail.calls == 1
        fut_fail._done = True
        fut_fail._result = SimpleNamespace(success=False, message="no match")
        assert node._check_amcl_covariance_guard(341.2) is True
        assert node.state == "IDLE"
        assert states_pub[-1] == "MAP_MISMATCH"

        # Case E: E-STOP clear resets attempts and derating; sequence_callback resets attempts;
        # service unavailable halts immediately with MAP_MISMATCH
        node._amcl_reloc_attempts_goal = 1
        node._amcl_cov_derated = True
        node._sync_speed_derate()
        node._estop_callback(Bool(data=False))
        assert node._amcl_reloc_attempts_goal == 0
        assert node._amcl_cov_derated is False

        node._amcl_reloc_attempts_goal = 1
        node._amcl_cov_derated = True
        node.sequence_callback(String(data='["N1"]'))
        assert node._amcl_reloc_attempts_goal == 0
        assert node._amcl_cov_derated is False

        node.state = "NAVIGATING"
        client_unavail = _FakeClient(ready=False)
        node._relocalize_client = client_unavail
        _publish_amcl_cov(node, xx=0.10, yy=0.10, yaw=0.0)
        for k in range(9):
            assert node._check_amcl_covariance_guard(360.0 + 0.1 * k) is False
        assert node._check_amcl_covariance_guard(360.9) is True
        assert client_unavail.calls == 0
        assert node.state == "IDLE"
        assert states_pub[-1] == "MAP_MISMATCH"

        # Case F: Async timeout > 3.0s escalates to MAP_MISMATCH
        node.state = "NAVIGATING"
        node._amcl_reloc_attempts_goal = 0
        fut_slow = _FakeFuture(done=False)
        client_slow = _FakeClient(ready=True, future=fut_slow)
        node._relocalize_client = client_slow
        _publish_amcl_cov(node, xx=0.10, yy=0.10, yaw=0.0)
        for k in range(10):
            node._check_amcl_covariance_guard(380.0 + 0.1 * k)
        assert node._amcl_cov_reloc_pending is True
        assert node._check_amcl_covariance_guard(384.0) is True  # 384.0 - 380.9 = 3.1 > 3.0
        assert node._amcl_cov_reloc_pending is False
        assert node.state == "IDLE"
        assert states_pub[-1] == "MAP_MISMATCH"
    finally:
        node.destroy_node()
