"""Unit tests for bt_manager /cmd_vel ownership removal, state callbacks, and ExecuteMPPINavigation."""

import ast
import inspect
import json
import os
import sys
from types import SimpleNamespace

import py_trees
import pytest
import rclpy
from std_msgs.msg import String

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

from agv_navigation import bt_manager as bt_mod


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _make_fake_node(now_sec=10.0):
    logs = {"info": [], "warn": [], "error": []}

    class _FakeClock:
        def now(self):
            sec = int(now_sec)
            nsec = int((now_sec - sec) * 1e9)
            return SimpleNamespace(
                nanoseconds=int(now_sec * 1e9),
                to_msg=lambda: SimpleNamespace(sec=sec, nanosec=nsec),
            )

    class _FakeLogger:
        def info(self, msg, *a, **kw):
            logs["info"].append(msg)

        def warn(self, msg, *a, **kw):
            logs["warn"].append(msg)

        def error(self, msg, *a, **kw):
            logs["error"].append(msg)

    node = SimpleNamespace(
        get_clock=lambda: _FakeClock(),
        get_logger=lambda: _FakeLogger(),
        logs=logs,
    )
    return node


def _create_bt_node(monkeypatch, tmp_path):
    graph_file = tmp_path / "test_graph.json"
    graph_file.write_text(
        json.dumps(
            {
                "nodes": [
                    {"id": "A", "x": 1.0, "y": 2.0},
                    {"id": "B", "x": 3.0, "y": 4.0},
                ]
            }
        )
    )
    monkeypatch.setattr(bt_mod, "resolve_graph_json", lambda *args, **kwargs: str(graph_file))
    return bt_mod.BTManagerNode()


def test_bt_manager_has_no_cmd_vel_publisher_or_recovery_classes(monkeypatch, tmp_path):
    """Verify Twist is not imported/used, BackUpRecovery/SpinRecovery are gone, and tree is clean."""
    source = inspect.getsource(bt_mod)
    tree_ast = ast.parse(source)
    imported_names = set()
    for node in ast.walk(tree_ast):
        if isinstance(node, ast.ImportFrom):
            for alias in node.names:
                imported_names.add(alias.name)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                imported_names.add(alias.name)

    assert "Twist" not in imported_names
    assert "/cmd_vel" not in source
    assert not hasattr(bt_mod, "BackUpRecovery")
    assert not hasattr(bt_mod, "SpinRecovery")

    bt_node = _create_bt_node(monkeypatch, tmp_path)
    try:
        assert hasattr(bt_node, "cmd_pub") is False
        assert bt_node.blackboard.get("cmd_pub") is None

        pub_topics = [pub.topic_name for pub in bt_node.publishers]
        assert "/cmd_vel" not in pub_topics
        assert "/goal_pose" in pub_topics

        sub_topics = [sub.topic_name for sub in bt_node.subscriptions]
        assert "/goal_sequence" in sub_topics
        assert "/mission_progress" in sub_topics
        assert "/agv_state" in sub_topics
        assert "/motor_fault" in sub_topics

        root = bt_node.root
        assert isinstance(root, py_trees.composites.Sequence)
        child_types = [type(c) for c in root.children]
        assert child_types == [
            bt_mod.CheckLocalization,
            bt_mod.CheckGoalQueue,
            bt_mod.PlanTopologicalPath,
            bt_mod.ExecuteMPPINavigation,
        ]
        child_names = [c.name for c in root.children]
        assert "Nav_Or_Recovery" not in child_names
        assert "Recovery_Sequence" not in child_names
    finally:
        bt_node.destroy_node()


@pytest.mark.parametrize(
    "state",
    ["NAVIGATING", "YIELDING", "PLANNING", "DETOURING", "RE_ROUTING", "RECOVERY", "RECOVERING"],
)
def test_execute_mppi_navigation_running_states(state):
    """Verify active autonomous navigation states keep ExecuteMPPINavigation RUNNING."""
    fake_node = _make_fake_node()
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", (1.0, 2.0))
    bb.set("goal_queue", [(3.0, 4.0)])
    bb.set("mission_status", state)

    beh = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)
    status = beh.update()

    assert status == py_trees.common.Status.RUNNING
    assert bb.get("current_goal") == (1.0, 2.0)
    assert bb.get("goal_queue") == [(3.0, 4.0)]


@pytest.mark.parametrize(
    "fault_state",
    ["WHEEL_SLIP", "MAP_MISMATCH", "OBSTACLE_BLOCKED", "MOTOR_STALL", "ESTOP"],
)
def test_execute_mppi_navigation_aborts_cleanly_on_faults(fault_state):
    """Verify safety fault states log an error, clear goals, and return SUCCESS without /cmd_vel."""
    fake_node = _make_fake_node()
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", (1.5, 2.5))
    bb.set("goal_queue", [(3.0, 4.0)])
    bb.set("awaiting_start_until", 99.0)
    bb.set("mission_status", fault_state)

    beh = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)
    status = beh.update()

    assert status == py_trees.common.Status.SUCCESS
    assert bb.get("current_goal") is None
    assert bb.get("goal_queue") == []
    assert bb.get("awaiting_start_until") == 0.0
    assert len(fake_node.logs["error"]) == 1
    assert fault_state in fake_node.logs["error"][0]


def test_execute_mppi_navigation_clears_goals_on_cancelled():
    """Verify CANCELLED clears active goals and goal_queue and returns SUCCESS."""
    fake_node = _make_fake_node()
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", (1.0, 2.0))
    bb.set("goal_queue", [(3.0, 4.0)])
    bb.set("awaiting_start_until", 15.0)
    bb.set("mission_status", "CANCELLED")

    beh = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)
    status = beh.update()

    assert status == py_trees.common.Status.SUCCESS
    assert bb.get("current_goal") is None
    assert bb.get("goal_queue") == []
    assert bb.get("awaiting_start_until") == 0.0


def test_execute_mppi_navigation_preserves_goal_queue_on_transient_preempted():
    """Verify transient PREEMPTED during multi-goal handoff does NOT wipe remaining goal_queue."""
    fake_node = _make_fake_node(now_sec=10.0)
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", (1.0, 2.0))
    bb.set("goal_queue", [(3.0, 4.0), (5.0, 6.0)])
    bb.set("awaiting_start_until", 11.5)
    bb.set("mission_status", "PREEMPTED")

    beh = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)
    status = beh.update()

    assert status in (py_trees.common.Status.RUNNING, py_trees.common.Status.SUCCESS)
    assert bb.get("goal_queue") == [(3.0, 4.0), (5.0, 6.0)]


def test_bt_manager_agv_state_ignores_transient_preempted_during_handoff(monkeypatch, tmp_path):
    """Verify BTManagerNode ignores transient PREEMPTED while awaiting next goal start."""
    bt_node = _create_bt_node(monkeypatch, tmp_path)
    try:
        bt_node.blackboard.set("current_goal", (1.0, 2.0))
        bt_node.blackboard.set("goal_queue", [(3.0, 4.0)])
        bt_node.blackboard.set("mission_status", "IDLE")
        now_sec = bt_node.get_clock().now().nanoseconds / 1e9
        bt_node.blackboard.set("awaiting_start_until", now_sec + 1.5)

        bt_node.agv_state_cb(String(data="PREEMPTED"))
        assert bt_node.blackboard.get("goal_queue") == [(3.0, 4.0)]

        status = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", bt_node, bt_node.blackboard).update()
        assert status in (py_trees.common.Status.RUNNING, py_trees.common.Status.SUCCESS)
        assert bt_node.blackboard.get("goal_queue") == [(3.0, 4.0)]
    finally:
        bt_node.destroy_node()


@pytest.mark.parametrize("done_state", ["ARRIVED", "MISSION_COMPLETE"])
def test_execute_mppi_navigation_finishes_on_arrived_or_mission_complete(done_state):
    """Verify ARRIVED and MISSION_COMPLETE clear current_goal and return SUCCESS."""
    fake_node = _make_fake_node()
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", (1.0, 2.0))
    bb.set("goal_queue", [(3.0, 4.0)])
    bb.set("awaiting_start_until", 15.0)
    bb.set("mission_status", done_state)

    beh = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)
    status = beh.update()

    assert status == py_trees.common.Status.SUCCESS
    assert bb.get("current_goal") is None
    assert bb.get("goal_queue") == [(3.0, 4.0)]
    assert bb.get("awaiting_start_until") == 0.0


def test_execute_mppi_navigation_idle_grace_period():
    """Verify IDLE waits during awaiting_start_until grace and completes after."""
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", (1.0, 2.0))
    bb.set("awaiting_start_until", 11.0)
    bb.set("mission_status", "IDLE")

    beh_early = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", _make_fake_node(now_sec=10.5), bb)
    assert beh_early.update() == py_trees.common.Status.RUNNING
    assert bb.get("current_goal") == (1.0, 2.0)

    beh_after = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", _make_fake_node(now_sec=11.5), bb)
    assert beh_after.update() == py_trees.common.Status.SUCCESS
    assert bb.get("current_goal") is None
    assert bb.get("awaiting_start_until") == 0.0


def test_bt_manager_callbacks_and_empty_sequence_cancel(monkeypatch, tmp_path):
    """Verify /goal_sequence [], /mission_progress, /agv_state, and /motor_fault callbacks."""
    bt_node = _create_bt_node(monkeypatch, tmp_path)
    try:
        # 1. Load a goal sequence
        bt_node.sequence_cb(String(data=json.dumps(["A", "B"])))
        assert bt_node.blackboard.get("goal_queue") == [(1.0, 2.0), (3.0, 4.0)]
        assert bt_node.blackboard.get("mission_status") == "IDLE"

        # 2. Empty /goal_sequence cancels without cmd_pub
        bt_node.blackboard.set("current_goal", (1.0, 2.0))
        bt_node.blackboard.set("awaiting_start_until", 12.0)
        bt_node.sequence_cb(String(data="[]"))
        assert bt_node.blackboard.get("goal_queue") == []
        assert bt_node.blackboard.get("current_goal") is None
        assert bt_node.blackboard.get("awaiting_start_until") == 0.0
        assert bt_node.blackboard.get("mission_status") == "CANCELLED"

        # 3. /mission_progress updates mission_status and clears grace when != IDLE
        bt_node.blackboard.set("awaiting_start_until", 15.0)
        bt_node.progress_cb(String(data=json.dumps({"state": "NAVIGATING"})))
        assert bt_node.blackboard.get("mission_status") == "NAVIGATING"
        assert bt_node.blackboard.get("awaiting_start_until") == 0.0

        # 4. /agv_state handles arrived/preempted and normalizes whitespace/case
        bt_node.blackboard.set("awaiting_start_until", 15.0)
        bt_node.agv_state_cb(String(data="  arrived \n"))
        assert bt_node.blackboard.get("mission_status") == "ARRIVED"
        assert bt_node.blackboard.get("awaiting_start_until") == 0.0

        bt_node.agv_state_cb(String(data="preempted"))
        assert bt_node.blackboard.get("mission_status") == "ARRIVED"

        # 5. /motor_fault latches MOTOR_STALL and /agv_state MOTOR_STALL remains clean
        fault_payload = {
            "fault": "MOTOR_STALL",
            "side": "left",
            "duty_pct": 85.0,
            "delta_ticks": 0,
            "stall_sec": 0.6,
            "timestamp": 1234.5,
        }
        bt_node.blackboard.set("awaiting_start_until", 20.0)
        bt_node.motor_fault_cb(String(data=json.dumps(fault_payload)))
        assert bt_node.blackboard.get("mission_status") == "MOTOR_STALL"
        assert bt_node.blackboard.get("awaiting_start_until") == 0.0

        bt_node.agv_state_cb(String(data="MOTOR_STALL"))
        assert bt_node.blackboard.get("mission_status") == "MOTOR_STALL"
    finally:
        bt_node.destroy_node()


def test_plan_topological_path_resets_stale_arrived_status_on_next_goal():
    """Verify multi-goal dispatch clears stale ARRIVED status so Goal 2 is not dropped immediately."""
    fake_node = _make_fake_node(now_sec=20.0)
    published = []
    bb = bt_mod.SimpleBlackboard()
    bb.set("current_goal", None)
    bb.set("goal_queue", [(2.0, 3.0)])
    bb.set("mission_status", "ARRIVED")
    bb.set("goal_pub", SimpleNamespace(publish=lambda msg: published.append((msg.pose.position.x, msg.pose.position.y))))

    plan_beh = bt_mod.PlanTopologicalPath("Plan_Topological_Path", fake_node, bb)
    exec_beh = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)

    assert plan_beh.update() == py_trees.common.Status.SUCCESS
    assert published == [(2.0, 3.0)]
    assert bb.get("current_goal") == (2.0, 3.0)
    assert bb.get("mission_status") == "IDLE"
    assert exec_beh.update() == py_trees.common.Status.RUNNING
    assert bb.get("current_goal") == (2.0, 3.0)


def test_route_runner_use_bt_coordinator_prevents_dual_goal_sequence(monkeypatch):
    """Verify RouteRunner defaults use_bt_coordinator=False and ignores /goal_sequence when True."""
    from agv_navigation import route_runner as rr_mod

    ws_root = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
    monkeypatch.setenv("AMR_WS", ws_root)

    # 1. Default use_bt_coordinator must be False
    rr_default = rr_mod.RouteRunner()
    try:
        assert rr_default.has_parameter("use_bt_coordinator")
        assert rr_default.get_parameter("use_bt_coordinator").value is False
    finally:
        rr_default.destroy_node()

    # 2. When use_bt_coordinator=True, RouteRunner ignores /goal_sequence so BTManager owns dispatch
    orig_declare = rr_mod.RouteRunner.declare_parameter

    def _declare_with_bt_true(self, name, value=None, *args, **kwargs):
        if name == "use_bt_coordinator":
            value = True
        return orig_declare(self, name, value, *args, **kwargs)

    monkeypatch.setattr(rr_mod.RouteRunner, "declare_parameter", _declare_with_bt_true)
    rr_bt = rr_mod.RouteRunner()
    try:
        assert rr_bt.get_parameter("use_bt_coordinator").value is True
        rr_bt.state = "IDLE"
        rr_bt.odom_ready = True
        rr_bt.goal_queue = []
        rr_bt.path_plan = []
        states_pub = []
        rr_bt.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))

        node_ids = list(rr_bt.map_data.keys())[:2]
        assert len(node_ids) >= 1
        rr_bt.sequence_callback(String(data=json.dumps(node_ids)))

        assert rr_bt.state == "IDLE"
        assert rr_bt.goal_queue == []
        assert rr_bt.path_plan == []
        assert states_pub == []
    finally:
        rr_bt.destroy_node()
