"""Targeted unit tests for bridge_server mapping/explore lifecycle, cmd_vel mux routing,
CycloneDDS config, and Pi clock skew warning logic.
"""

import asyncio
import os
import signal
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
BRIDGE_DIR = os.path.join(WS_ROOT, "app", "bridge")

for _p in (PKG_SRC, BRIDGE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _import_bridge():
    import bridge_server as bs
    return bs


def test_hw_mapping_teleop_limits_contract():
    bs = _import_bridge()
    limits = bs.HW_MAPPING_TELEOP_LIMITS
    assert limits["max_linear"] == pytest.approx(0.20)
    assert limits["max_reverse_linear"] == pytest.approx(0.14)
    assert limits["min_linear"] == pytest.approx(0.04)
    assert limits["default_linear"] == pytest.approx(0.16)
    assert limits["linear_step"] == pytest.approx(0.02)
    assert limits["max_angular"] == pytest.approx(0.60)
    assert limits["min_angular"] == pytest.approx(0.20)
    assert limits["default_angular"] == pytest.approx(0.40)
    assert limits["angular_step"] == pytest.approx(0.05)

    presets = {p["label"]: (p["linear"], p["angular"]) for p in limits["presets"]}
    assert presets["Slow"] == pytest.approx((0.12, 0.30))
    assert presets["Normal"] == pytest.approx((0.16, 0.40))
    assert presets["Fast"] == pytest.approx((0.19, 0.55))


def test_mapping_manager_get_status_detects_exited_explore_proc(tmp_path):
    bs = _import_bridge()
    mm = bs.MappingManager(tmp_path)
    mm.state = "MAPPING"
    mm.run_explore = True
    mm.explore_paused = False

    fake_slam = MagicMock()
    fake_slam.poll.return_value = None
    mm.proc = fake_slam

    # 1. Non-zero exit cleans up explore_proc, clears run_explore, and reports error
    fake_explore_err = MagicMock()
    fake_explore_err.poll.return_value = 2
    mm.explore_proc = fake_explore_err

    st = mm.get_status(has_map_data=True)
    assert mm.explore_proc is None
    assert mm.run_explore is False
    assert st["run_explore"] is False
    assert st["explore_paused"] is False
    assert st["state"] == "MAPPING"
    assert st["error"] is not None and "2" in st["error"]

    # 2. Clean exit (rc=0) cleans up explore_proc without setting error
    mm.error_msg = None
    mm.run_explore = True
    fake_explore_ok = MagicMock()
    fake_explore_ok.poll.return_value = 0
    mm.explore_proc = fake_explore_ok

    st_ok = mm.get_status(has_map_data=True)
    assert mm.explore_proc is None
    assert mm.run_explore is False
    assert st_ok["error"] is None


def test_mapping_manager_stop_auto_explore_preserves_slam_proc(monkeypatch, tmp_path):
    bs = _import_bridge()
    mm = bs.MappingManager(tmp_path)
    mm.state = "MAPPING"
    mm.run_explore = True
    mm.explore_paused = True

    slam_proc = MagicMock()
    slam_proc.pid = 11111
    slam_proc.poll.return_value = None
    mm.proc = slam_proc

    explore_proc = MagicMock()
    explore_proc.pid = 22222
    explore_proc.poll.return_value = None
    mm.explore_proc = explore_proc

    killpg_calls = []
    monkeypatch.setattr(os, "getpgid", lambda pid: pid)
    monkeypatch.setattr(os, "killpg", lambda pgid, sig: killpg_calls.append((pgid, sig)))

    fake_node = MagicMock()
    fake_node.explore_resume_pub = MagicMock()

    res = mm.stop_auto_explore(ros_node=fake_node)
    assert res["ok"] is True
    assert mm.explore_proc is None
    assert mm.run_explore is False
    assert mm.explore_paused is False
    # Only explore_proc process group signaled, never slam_proc
    assert (22222, signal.SIGINT) in killpg_calls
    assert all(pgid != 11111 for pgid, _ in killpg_calls)
    assert mm.proc is slam_proc
    assert mm.state == "MAPPING"
    fake_node.cancel_nav2_goal.assert_called_once()
    fake_node.publish_cmd_vel.assert_called_with(0.0, 0.0)


def test_mapping_manager_start_rejects_duplicate_active_proc_with_409(monkeypatch, tmp_path):
    bs = _import_bridge()
    mm = bs.MappingManager(tmp_path)
    monkeypatch.setattr(bs, "system_mgr", SimpleNamespace(state="STOPPED", _is_external_nav_running=lambda: False))

    active_proc = MagicMock()
    active_proc.poll.return_value = None
    mm.proc = active_proc

    res = mm.start(map_name="dup_map")
    assert res["ok"] is False
    assert res["status_code"] == 409
    assert "already running" in res["error"].lower()
    assert mm.proc is active_proc


def test_mapping_manager_pause_and_resume_track_explore_paused(tmp_path):
    bs = _import_bridge()
    mm = bs.MappingManager(tmp_path)
    mm.state = "MAPPING"
    mm.run_explore = True
    fake_node = MagicMock()
    fake_node.is_explore_paused = False
    fake_node.is_exploring = True
    fake_node.explore_raw_status = "exploration_in_progress"
    fake_node.explore_status_label = "Exploring frontier..."
    fake_node.frontiers_count = 3
    fake_node.frontiers = []
    fake_node._estop_latched = False
    fake_node.nav_state = "IDLE"

    assert mm.pause_auto_explore(ros_node=fake_node) is True
    assert mm.run_explore is False
    assert mm.explore_paused is True
    fake_node.publish_explore_resume.assert_called_with(False)
    st = mm.get_status(ros_node=fake_node)
    assert st["explore_paused"] is True
    assert st["exploration"]["is_paused"] is True

    res = mm.resume_auto_explore(ros_node=fake_node)
    assert res["ok"] is True
    assert mm.run_explore is True
    assert mm.explore_paused is False
    fake_node.publish_explore_resume.assert_called_with(True)


def test_publish_cmd_vel_routes_to_teleop_mux_in_hw_explore_and_cmd_vel_otherwise(monkeypatch, tmp_path):
    bs = _import_bridge()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        cmd_msgs = []
        mux_msgs = []
        monkeypatch.setattr(bridge_node.cmd_pub, "publish", lambda msg: cmd_msgs.append(msg))
        monkeypatch.setattr(bridge_node.teleop_mux_pub, "publish", lambda msg: mux_msgs.append(msg))

        mm = bs.MappingManager(tmp_path)
        monkeypatch.setattr(bs, "mapping_mgr", mm)

        # 1. Hardware mode + explore stack running -> /cmd_vel_teleop
        monkeypatch.setattr(bs, "AMR_MODE", "hardware")
        mm.state = "MAPPING"
        fake_explore = MagicMock()
        fake_explore.poll.return_value = None
        mm.explore_proc = fake_explore

        assert bridge_node.publish_cmd_vel(0.15, 0.25) is True
        assert len(mux_msgs) == 1
        assert len(cmd_msgs) == 0
        assert mux_msgs[0].linear.x == pytest.approx(0.15)
        assert mux_msgs[0].angular.z == pytest.approx(0.25)

        # 2. Hardware mode + explore NOT running -> /cmd_vel
        mm.explore_proc = None
        mm.state = "READY"
        mux_msgs.clear()
        cmd_msgs.clear()
        assert bridge_node.publish_cmd_vel(0.12, -0.20) is True
        assert len(cmd_msgs) == 1
        assert len(mux_msgs) == 0
        assert cmd_msgs[0].linear.x == pytest.approx(0.12)

        # 3. Sim mode -> /cmd_vel even if explore_proc is active
        monkeypatch.setattr(bs, "AMR_MODE", "sim")
        mm.state = "MAPPING"
        mm.explore_proc = fake_explore
        mux_msgs.clear()
        cmd_msgs.clear()
        assert bridge_node.publish_cmd_vel(0.30, 0.40) is True
        assert len(cmd_msgs) == 1
        assert len(mux_msgs) == 0
    finally:
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_post_cmd_vel_and_explore_status_and_stop_endpoint(monkeypatch, tmp_path):
    bs = _import_bridge()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        mm = bs.MappingManager(tmp_path)
        mm.state = "MAPPING"
        mm.run_explore = True
        monkeypatch.setattr(bs, "mapping_mgr", mm)
        monkeypatch.setattr(bs, "node", bridge_node)

        cancel_calls = []
        monkeypatch.setattr(bridge_node, "cancel_nav2_goal", lambda: cancel_calls.append(1) or True)
        monkeypatch.setattr(bridge_node, "publish_cmd_vel", lambda l, a: True)

        asyncio.run(bs.post_cmd_vel(bs.CmdVelRequest(linear=0.10, angular=0.0)))
        assert mm.run_explore is False
        assert mm.explore_paused is True
        assert len(cancel_calls) == 1

        # _explore_status_cb syncs run_explore = False on completion/stop when not paused
        bridge_node.is_explore_paused = False
        mm.run_explore = True
        bridge_node._explore_status_cb(SimpleNamespace(status="exploration_complete"))
        assert mm.run_explore is False

        mm.run_explore = True
        bridge_node._explore_status_cb(SimpleNamespace(status="exploration_stopped"))
        assert mm.run_explore is False

        # POST /api/mapping/explore/stop endpoint
        mm.run_explore = True
        mm.explore_paused = True
        res = asyncio.run(bs.post_explore_stop())
        assert res["ok"] is True
        assert res["mapping"]["run_explore"] is False
        assert res["mapping"]["explore_paused"] is False
    finally:
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_pi_remote_manager_clock_skew_warning_logic(monkeypatch):
    bs = _import_bridge()
    mgr = bs.PiRemoteManager(pi_user="amr", pi_dir="~/AMR/AMR-main")

    # Skew > 50 ms after sync -> warning set, clock_synced False
    monkeypatch.setattr(mgr, "_is_local_pi", lambda ip: False)
    offsets = iter([(120.0, 4.0), (85.0, 4.0)])
    monkeypatch.setattr(mgr, "_measure_clock_offset_ms", lambda ip: next(offsets))
    ssh_cmds = []

    def _fake_ssh(ip, cmd, timeout=5.0):
        ssh_cmds.append(cmd)
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(mgr, "_run_ssh", _fake_ssh)

    ok_high = mgr.sync_clock("10.0.0.2", max_skew_ms=50.0)
    assert ok_high is False
    assert any("date -u -s" in c and "@" in c for c in ssh_cmds)
    assert mgr.last_clock_skew_ms == pytest.approx(85.0)
    assert mgr.clock_sync_warning is not None
    assert "85.0 ms" in mgr.clock_sync_warning

    # Skew <= 50 ms -> clock_synced True, warning cleared
    offsets_ok = iter([(12.0, 4.0), (8.5, 4.0)])
    monkeypatch.setattr(mgr, "_measure_clock_offset_ms", lambda ip: next(offsets_ok))
    ok_low = mgr.sync_clock("10.0.0.2", max_skew_ms=50.0)
    assert ok_low is True
    assert mgr.last_clock_skew_ms == pytest.approx(8.5)
    assert mgr.clock_sync_warning is None


def test_write_cyclonedds_xml_includes_multicast_false_and_rcvbuf(tmp_path):
    bs = _import_bridge()
    xml_path = bs._write_cyclonedds_xml(tmp_path, "10.244.248.208")
    text = Path(xml_path).read_text(encoding="utf-8")
    assert "<AllowMulticast>false</AllowMulticast>" in text
    assert '<SocketReceiveBufferSize max="10MB"/>' in text
    assert 'SocketReceiveBufferSize min=' not in text
    assert '<Peer Address="10.244.248.208"/>' in text
