"""Cross-node interface contract tests aligning bridge_server, route_runner,
bt_manager, amr_hardware_drive_node, auto_localizer, run_logger, and hardware configs.
"""

import asyncio
import csv
import json
import os
import sys
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import py_trees
import pytest
import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
BRIDGE_DIR = os.path.join(WS_ROOT, "app", "bridge")

for _p in (PKG_SRC, HW_DRIVE_DIR, BRIDGE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)


ACTIVE_NAV_STATES = (
    "PLANNING",
    "NAVIGATING",
    "YIELDING",
    "DETOURING",
    "RE_ROUTING",
    "RECOVERY",
    "RECOVERING",
)
FAULT_HALT_STATES = (
    "YIELDING",
    "ESTOP",
    "OBSTACLE_BLOCKED",
    "WHEEL_SLIP",
    "MAP_MISMATCH",
    "MOTOR_STALL",
)
HARD_SAFETY_FAULT_STATES = (
    "ESTOP",
    "MOTOR_STALL",
)
AUTONOMOUS_ABORT_FAULT_STATES = (
    "ESTOP",
    "MOTOR_STALL",
    "WHEEL_SLIP",
    "MAP_MISMATCH",
    "OBSTACLE_BLOCKED",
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


def _import_bridge_server():
    try:
        import bridge_server as bs
        return bs
    except ImportError as exc:
        pytest.skip(f"bridge_server optional dependency unavailable: {exc}")


def test_contract_cmd_vel_and_goal_sequence_ownership(monkeypatch, tmp_path):
    """Verify RouteRunner owns /cmd_vel, BTManager never publishes /cmd_vel, and use_bt_coordinator gates /goal_sequence."""
    from agv_navigation import bt_manager as bt_mod
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)

    graph_file = tmp_path / "contract_graph.json"
    graph_file.write_text(json.dumps({"nodes": [{"id": "N1", "x": 1.0, "y": 1.0}]}))
    monkeypatch.setattr(bt_mod, "resolve_graph_json", lambda *a, **kw: str(graph_file))

    bt_node = bt_mod.BTManagerNode()
    try:
        bt_pubs = [p.topic_name for p in bt_node.publishers]
        assert "/cmd_vel" not in bt_pubs
        assert "/goal_pose" in bt_pubs
    finally:
        bt_node.destroy_node()

    orig_declare = rr_mod.RouteRunner.declare_parameter

    def _declare_bt_true(self, name, value=None, *args, **kwargs):
        if name == "use_bt_coordinator":
            value = True
        return orig_declare(self, name, value, *args, **kwargs)

    monkeypatch.setattr(rr_mod.RouteRunner, "declare_parameter", _declare_bt_true)
    rr_node = rr_mod.RouteRunner()
    try:
        assert "/cmd_vel" in [p.topic_name for p in rr_node.publishers]
        assert rr_node.get_parameter("use_bt_coordinator").value is True
        rr_node.state = "IDLE"
        rr_node.odom_ready = True
        rr_node.goal_queue = []
        first_node = next(iter(rr_node.map_data.keys()))
        rr_node.sequence_callback(String(data=json.dumps([first_node])))
        assert rr_node.state == "IDLE"
        assert rr_node.goal_queue == []
    finally:
        rr_node.destroy_node()

    nav_launch = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_navigation.launch.py")
    with open(nav_launch, "r") as fh:
        assert "use_bt_coordinator" in fh.read()


def test_contract_agv_state_active_and_fault_halt_alignment(monkeypatch):
    """Verify active nav states and fault/halt states align between BTManager and AMRHardwareDriveNode."""
    import amr_hardware_drive_node as hdn
    from agv_navigation import bt_manager as bt_mod

    fake_clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=1_000_000_000, to_msg=lambda: SimpleNamespace(sec=1, nanosec=0)),
    )
    fake_node = SimpleNamespace(
        get_clock=lambda: fake_clock,
        get_logger=lambda: SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None),
    )

    drive_node = hdn.AMRHardwareDriveNode()
    try:
        for state in ACTIVE_NAV_STATES:
            bb = bt_mod.SimpleBlackboard()
            bb.set("current_goal", (1.0, 2.0))
            bb.set("mission_status", state)
            status = bt_mod.ExecuteMPPINavigation("Exec", fake_node, bb).update()
            assert status == py_trees.common.Status.RUNNING, f"BT should stay RUNNING for {state}"

            drive_node.agv_state_callback(String(data=state))
            assert drive_node._nav_active is True, f"Drive node _nav_active should be True for {state}"

        stop_calls = []
        orig_stop = drive_node.stop_motors
        monkeypatch.setattr(drive_node, "stop_motors", lambda: (stop_calls.append(1), orig_stop())[1])

        for fault in FAULT_HALT_STATES:
            drive_node.estop_callback(Bool(data=False))
            drive_node.agv_state_callback(String(data="NAVIGATING"))
            cmd = Twist()
            cmd.linear.x = 0.12
            drive_node.cmd_vel_callback(cmd)
            assert drive_node.target_vx > 0.0

            stop_calls.clear()
            drive_node.agv_state_callback(String(data=fault))
            assert len(stop_calls) >= 1, f"stop_motors() not called for {fault}"
            assert drive_node.target_vx == 0.0 and drive_node.target_wz == 0.0

            if fault in HARD_SAFETY_FAULT_STATES:
                drive_node.cmd_vel_callback(cmd)
                assert drive_node.target_vx == 0.0 and drive_node.target_wz == 0.0

            if fault in AUTONOMOUS_ABORT_FAULT_STATES:
                bb = bt_mod.SimpleBlackboard()
                bb.set("current_goal", (1.0, 2.0))
                bb.set("goal_queue", [(3.0, 4.0)])
                bb.set("mission_status", fault)
                status = bt_mod.ExecuteMPPINavigation("Exec", fake_node, bb).update()
                assert status == py_trees.common.Status.SUCCESS
                assert bb.get("current_goal") is None
                assert bb.get("goal_queue") == []
    finally:
        drive_node.destroy_node()


def test_contract_qos_alignment_initialpose_amcl_and_motor_fault(monkeypatch):
    """Verify /initialpose (TRANSIENT_LOCAL depth=1), /amcl_pose (VOLATILE depth=10), and /motor_fault QoS."""
    import amr_hardware_drive_node as hdn
    from agv_navigation import amr_auto_localizer as al_mod
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    drive_node = hdn.AMRHardwareDriveNode()
    al_node = al_mod.AMRAutoLocalizer()
    rr_node = rr_mod.RouteRunner()
    try:
        mf_qos = drive_node.motor_fault_pub.qos_profile
        assert mf_qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert mf_qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert mf_qos.depth == 1

        al_qos = al_node.initial_pose_pub.qos_profile
        assert al_qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert al_qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert al_qos.depth == 1

        amcl_qos = rr_node.amcl_sub.qos_profile
        assert amcl_qos.durability == QoSDurabilityPolicy.VOLATILE
        assert amcl_qos.depth == 10
    finally:
        rr_node.destroy_node()
        al_node.destroy_node()
        drive_node.destroy_node()

    bs = _import_bridge_server()
    bridge_node = bs.AmrBridgeNode(use_sim_time=True)
    try:
        ip_qos = bridge_node.init_pose_pub.qos_profile
        assert ip_qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert ip_qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert ip_qos.depth == 1

        amcl_subs = [s for s in bridge_node.subscriptions if s.topic_name == "/amcl_pose"]
        assert len(amcl_subs) == 1
        assert amcl_subs[0].qos_profile.durability == QoSDurabilityPolicy.VOLATILE
        assert amcl_subs[0].qos_profile.depth == 10
    finally:
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_contract_physical_constants_and_amcl_transform_tolerance(tmp_path, monkeypatch):
    """Verify URDF radius=0.11m, self-mask=0.115m, speed_cap_ratio=0.70, 38-col CSV, and amcl.transform_tolerance=0.25s."""
    import amr_hardware_drive_node as hdn
    from agv_navigation import run_logger as rl_mod
    from sensor_msgs.msg import LaserScan

    urdf_path = os.path.join(WS_ROOT, "src", "agv_description", "urdf", "warehouse_agv.urdf")
    tree = ET.parse(urdf_path)
    radii = [
        float(el.attrib["radius"])
        for el in tree.getroot().iter("cylinder")
        if "radius" in el.attrib
    ]
    assert 0.11 in radii

    yaml_path = os.path.join(WS_ROOT, "src", "agv_description", "config", "nav2_params_hardware.yaml")
    with open(yaml_path, "r") as fh:
        cfg = yaml.safe_load(fh)
    assert float(cfg["amcl"]["ros__parameters"]["transform_tolerance"]) == pytest.approx(0.25, abs=1e-6)

    drive_node = hdn.AMRHardwareDriveNode()
    try:
        assert float(drive_node.speed_cap_ratio) == pytest.approx(0.70, abs=1e-6)
    finally:
        drive_node.destroy_node()

    bs = _import_bridge_server()
    assert float(bs.HW_NAV_LIMITS["speed_cap_ratio"]) == pytest.approx(0.70, abs=1e-6)

    monkeypatch.setenv("AMR_WS", str(tmp_path))
    logger = rl_mod.AMRRunLogger()
    try:
        scan = LaserScan()
        scan.angle_min = -0.06
        scan.angle_increment = 0.04
        scan.range_min = 0.05
        scan.range_max = 8.0
        scan.ranges = [0.114, 0.116, 0.50, 1.00]
        logger.scan_cb(scan)
        assert logger.valid_beams == 3
        assert logger.min_scan_dist == pytest.approx(0.116, abs=1e-4)
        logger.timer_tick()
        csv_path = logger.csv_path
    finally:
        logger.destroy_node()

    with open(csv_path, "r") as fh:
        rows = list(csv.reader(fh))
    assert len(rows[0]) == 38 and len(rows[1]) == 38


def test_contract_local_pi_mode_and_dashboard_dist():
    """Verify local Pi 5 detection skips loopback DDS lock-in and bridge serves app/web_dashboard/dist/."""
    bs = _import_bridge_server()
    for local_ip in ("127.0.0.1", "localhost", "::1"):
        assert bs._is_local_pi(local_ip) is True
    assert bs._is_local_pi("10.244.248.208") is False

    dist_index = os.path.join(WS_ROOT, "app", "web_dashboard", "dist", "index.html")
    if not os.path.isfile(dist_index):
        pytest.skip("app/web_dashboard/dist/index.html not built")

    async def _asgi_get_root():
        status_code = None
        scope = {
            "type": "http",
            "asgi": {"version": "3.0"},
            "http_version": "1.1",
            "method": "GET",
            "scheme": "http",
            "path": "/",
            "raw_path": b"/",
            "query_string": b"",
            "headers": [],
            "client": ("127.0.0.1", 12345),
            "server": ("127.0.0.1", 8000),
        }

        async def _recv():
            return {"type": "http.request", "body": b"", "more_body": False}

        async def _send(msg):
            nonlocal status_code
            if msg["type"] == "http.response.start":
                status_code = msg["status"]

        await bs.app(scope, _recv, _send)
        return status_code

    assert asyncio.run(_asgi_get_root()) == 200
