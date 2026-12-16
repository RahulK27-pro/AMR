"""Wave 3 Latency, WebSocket Resilience, Polling/Caching, DDS/Render, and Pi OS Ops Tests."""

import asyncio
import json
import logging
import os
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import rclpy
import requests
import uvicorn
import websockets
from PIL import Image
from websockets.exceptions import ConnectionClosed, InvalidStatus

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
BRIDGE_DIR = os.path.join(WS_ROOT, "app", "bridge")
HW_SCRIPTS_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
WEB_DIR = os.path.join(WS_ROOT, "app", "web_dashboard", "src")

for _p in (PKG_SRC, BRIDGE_DIR, HW_SCRIPTS_DIR):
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


def _find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


@pytest.fixture()
def wave3_bridge(tmp_path, monkeypatch):
    """Spin up a live Uvicorn bridge instance with temp map assets for Wave 3 HTTP/WS tests."""
    import bridge_server as bs

    monkeypatch.setenv("AMR_ALLOWED_ORIGINS", "")

    hw_maps = tmp_path / "hw_maps"
    sim_maps = tmp_path / "sim_maps"
    for root in (hw_maps, sim_maps):
        for sub in ("yaml", "pgm", "png", "json"):
            (root / sub).mkdir(parents=True, exist_ok=True)

    # Create sample test_map (png, yaml, graph json, graph_vis png)
    img_path = sim_maps / "png" / "test_map.png"
    Image.new("RGB", (40, 40), (12, 16, 28)).save(img_path, format="PNG")
    vis_path = sim_maps / "png" / "test_map_graph_vis.png"
    Image.new("RGB", (40, 40), (0, 212, 255)).save(vis_path, format="PNG")
    yaml_path = sim_maps / "yaml" / "test_map.yaml"
    yaml_path.write_text(
        "image: ../png/test_map.png\nresolution: 0.05\norigin: [-1.0, -1.0, 0]\n",
        encoding="utf-8",
    )
    graph_path = sim_maps / "json" / "test_map_graph.json"
    graph_path.write_text(
        json.dumps({
            "nodes": [{"id": "N0", "x": 0.0, "y": 0.0}, {"id": "N1", "x": 1.0, "y": 0.0}],
            "edges": [{"from": "N0", "to": "N1", "cost": 1.0}],
            "places": [],
        }),
        encoding="utf-8",
    )

    monkeypatch.setattr(bs, "_WORKSPACE_ROOT", tmp_path)
    monkeypatch.setattr(bs, "_HW_MAPS_DIR", hw_maps)
    monkeypatch.setattr(bs, "_SIM_MAPS_DIR", sim_maps)
    monkeypatch.setattr(bs, "_APP_MAPS_DIR", tmp_path / "app_maps")
    monkeypatch.setattr(bs, "_DARK_CACHE_DIR", tmp_path / "dark_cache")
    bs._invalidate_saved_maps_cache()

    bs.lease_mgr = bs.MotionLeaseManager(ttl_sec=10.0)
    bs._SHUTDOWN_FLAG.clear()
    bs.active_ws.clear()

    bridge_node = bs.AmrBridgeNode(use_sim_time=True)
    bridge_node.active_map_name = "test_map"
    published_vels = []
    monkeypatch.setattr(
        bridge_node,
        "publish_cmd_vel",
        lambda l, a: published_vels.append((float(l), float(a))) or True,
    )
    monkeypatch.setattr(bs, "node", bridge_node)
    monkeypatch.setattr(bs, "AMR_MODE", "sim")

    port = _find_free_port()
    monkeypatch.setattr(bs, "AMR_BRIDGE_PORT", port)
    config = uvicorn.Config(bs.app, host="127.0.0.1", port=port, log_level="warning")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    base_url = f"http://127.0.0.1:{port}"
    ws_url = f"ws://127.0.0.1:{port}/ws/telemetry"
    for _ in range(50):
        try:
            if requests.get(f"{base_url}/api/mode", timeout=0.5).status_code == 200:
                break
        except Exception:
            time.sleep(0.05)

    try:
        yield SimpleNamespace(
            bs=bs,
            base_url=base_url,
            ws_url=ws_url,
            bridge_node=bridge_node,
            published_vels=published_vels,
            hw_maps=hw_maps,
            sim_maps=sim_maps,
        )
    finally:
        bs._SHUTDOWN_FLAG.set()
        server.should_exit = True
        thread.join(timeout=3.0)
        bs._SHUTDOWN_FLAG.clear()
        bs.active_ws.clear()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


# ── 1. Bounded Non-Blocking WS Telemetry, Caps, Heartbeat & Rate Bounds ─────


def test_ws_concurrent_broadcast_drops_stalled_client_and_zeroes_teleop_owner(monkeypatch):
    """A stalled WS socket must not block healthy clients and must be dropped & zeroed if teleop owner."""
    import bridge_server as bs

    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        published_vel = []
        monkeypatch.setattr(
            bridge_node,
            "publish_cmd_vel",
            lambda l, a: published_vel.append((float(l), float(a))) or True,
        )
        monkeypatch.setattr(bs, "node", bridge_node)
        monkeypatch.setattr(bs, "_WS_SEND_TIMEOUT_SEC", 0.12)
        bs._SHUTDOWN_FLAG.clear()
        bs.active_ws.clear()

        class _StalledOwnerWS:
            def __init__(self):
                self.closed_code = None

            async def send_text(self, payload):
                await asyncio.sleep(1.5)  # would stall sequential fan-out by 1.5s

            async def close(self, code=1000):
                self.closed_code = code

        class _FastWS:
            def __init__(self):
                self.msgs = []

            async def send_text(self, payload):
                self.msgs.append(json.loads(payload))

            async def close(self, code=1000):
                pass

        stalled_ws = _StalledOwnerWS()
        fast_ws = _FastWS()
        bs.active_ws.extend([stalled_ws, fast_ws])
        bridge_node._teleop_ws_owner = stalled_ws
        bridge_node._bridge_teleop_nonzero = True
        bridge_node._last_bridge_teleop_nonzero_ts = time.monotonic()

        t0 = time.monotonic()
        asyncio.run(bs._broadcast_once())
        elapsed = time.monotonic() - t0

        assert elapsed < 0.6, f"Broadcast stalled for {elapsed:.2f}s"
        assert len(fast_ws.msgs) == 1
        assert stalled_ws not in bs.active_ws
        assert fast_ws in bs.active_ws
        assert stalled_ws.closed_code == 1008
        assert bridge_node._teleop_ws_owner is None
        assert bridge_node._bridge_teleop_nonzero is False
        assert (0.0, 0.0) in published_vel
    finally:
        bs.active_ws.clear()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_ws_connection_cap_heartbeat_staleness_and_cmd_vel_rate_bounds(wave3_bridge, monkeypatch):
    """Verify WS connection cap (1013), ping/pong heartbeat, idle staleness close, and cmd_vel rate bounds."""
    bs = wave3_bridge.bs
    ws_uri = f"{wave3_bridge.ws_url}?client_id=ws_ops_1"

    # 1. Ping/pong heartbeat & cmd_vel rate bound (flooding non-zero is bounded; zero stop never dropped)
    monkeypatch.setattr(bs, "_WS_CMD_VEL_MIN_INTERVAL_SEC", 0.05)

    async def _ping_and_rate_check():
        async with websockets.connect(ws_uri) as ws:
            # Receive initial telemetry frame and confirm static bloat excluded
            frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
            assert "limits" not in frame
            assert "mapping_limits" not in frame
            assert "nav_limits" not in frame
            assert "pose" in frame

            # Heartbeat ping -> pong
            await ws.send(json.dumps({"type": "ping", "ts": 987654}))
            pong_msg = None
            for _ in range(10):
                cand = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                if cand.get("type") == "pong":
                    pong_msg = cand
                    break
            assert pong_msg is not None
            assert pong_msg["ts"] == 987654
            assert "server_ts" in pong_msg

            # Burst 12 non-zero cmd_vel frames immediately (<50ms interval), then immediate 0,0 stop
            wave3_bridge.published_vels.clear()
            for i in range(12):
                await ws.send(json.dumps({"type": "cmd_vel", "linear": 0.10 + i * 0.001, "angular": 0.0}))
            await ws.send(json.dumps({"type": "cmd_vel", "linear": 0.0, "angular": 0.0}))
            await asyncio.sleep(0.15)

    asyncio.run(_ping_and_rate_check())
    nonzero_sent = [v for v in wave3_bridge.published_vels if abs(v[0]) > 1e-4 or abs(v[1]) > 1e-4]
    assert 1 <= len(nonzero_sent) < 12, f"Expected rate-limited nonzero commands, got {len(nonzero_sent)}"
    assert wave3_bridge.published_vels[-1] == pytest.approx((0.0, 0.0))

    # 2. Connection cap: set cap=1, open 1 client, second must be rejected with 1013
    monkeypatch.setattr(bs, "_WS_MAX_CLIENTS", 1)

    async def _cap_check():
        async with websockets.connect(ws_uri) as _ws1:
            await asyncio.sleep(0.05)
            with pytest.raises((InvalidStatus, ConnectionClosed)) as exc_info:
                async with websockets.connect(ws_uri) as ws2:
                    await asyncio.wait_for(ws2.recv(), timeout=1.5)
            if isinstance(exc_info.value, ConnectionClosed):
                assert exc_info.value.code == 1013

    asyncio.run(_cap_check())

    # 3. Idle/staleness timeout closes silent socket
    monkeypatch.setattr(bs, "_WS_MAX_CLIENTS", 16)
    monkeypatch.setattr(bs, "_WS_IDLE_TIMEOUT_SEC", 0.35)

    async def _idle_close_check():
        async with websockets.connect(ws_uri) as ws:
            with pytest.raises(ConnectionClosed) as exc:
                for _ in range(10):
                    await asyncio.wait_for(ws.recv(), timeout=1.5)
            assert exc.value.code == 1001

    asyncio.run(_idle_close_check())


def test_payload_trimming_decimates_path_and_bounds_frontiers():
    """telemetry_snapshot(compact=True) excludes heavy static fields and decimates path_waypoints."""
    import bridge_server as bs

    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        bridge_node.path_waypoints = [[float(i) * 0.1, float(i) * 0.05] for i in range(450)]
        bridge_node.frontiers = [{"id": i, "x": float(i), "y": 0.0, "cost": 1.0} for i in range(180)]
        bridge_node.frontiers_count = 180

        full = bridge_node.telemetry_snapshot(compact=False)
        compact = bridge_node.ws_telemetry_snapshot()

        assert "limits" in full and "mapping_limits" in full
        assert "limits" not in compact
        assert "mapping_limits" not in compact
        assert "nav_limits" not in compact
        assert len(compact["path"]) <= 120
        assert compact["path"][0] == [0.0, 0.0]
        assert compact["path"][-1] == [44.9, 22.45]
        assert len(compact["mapping"]["exploration"]["frontiers"]) <= 100
        assert "verification_report" not in compact["mapping"]
        assert "last_extracted_graph" not in compact["mapping"]
        assert "saved_paths" not in compact["mapping"]
    finally:
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


# ── 2. Polling Amplification, Mtime Caching, ETag 304, Graph Blobs, GUI Cap ──


def test_saved_maps_mtime_caching_and_etag_304_and_graph_vis_omission(wave3_bridge, monkeypatch):
    """Verify saved_maps mtime caching, ETag/304 on static map/graph assets, and /api/graph blob omission."""
    bs = wave3_bridge.bs
    hdrs = {"X-AMR-Client-Id": "cache_tester"}

    # 1. saved_maps cached by mtime (not re-scanning on repeat requests until disk changes)
    scan_calls = {"n": 0}
    orig_compute = bs._compute_saved_maps_sync

    def _counting_compute(curr_active):
        scan_calls["n"] += 1
        return orig_compute(curr_active)

    monkeypatch.setattr(bs, "_compute_saved_maps_sync", _counting_compute)
    bs._invalidate_saved_maps_cache()

    r1 = requests.get(f"{wave3_bridge.base_url}/api/mapping/saved_maps", headers=hdrs, timeout=3.0)
    r2 = requests.get(f"{wave3_bridge.base_url}/api/mapping/saved_maps", headers=hdrs, timeout=3.0)
    assert r1.status_code == 200 and r2.status_code == 200
    assert scan_calls["n"] == 1
    assert [m["name"] for m in r1.json()["maps"]] == ["test_map"]

    # Add a new map file -> mtime fingerprint changes -> cache invalidates automatically
    Image.new("RGB", (20, 20), (0, 0, 0)).save(wave3_bridge.sim_maps / "png" / "map_two.png", format="PNG")
    (wave3_bridge.sim_maps / "yaml" / "map_two.yaml").write_text(
        "image: ../png/map_two.png\nresolution: 0.05\norigin: [0.0, 0.0, 0]\n",
        encoding="utf-8",
    )
    r3 = requests.get(f"{wave3_bridge.base_url}/api/mapping/saved_maps", headers=hdrs, timeout=3.0)
    assert r3.status_code == 200
    assert scan_calls["n"] == 2
    assert {m["name"] for m in r3.json()["maps"]} == {"test_map", "map_two"}

    # 2. ETag / Last-Modified -> 304 Not Modified on /api/map/raw, /api/map/metadata, /api/graph
    raw1 = requests.get(f"{wave3_bridge.base_url}/api/map/raw?map_name=test_map&theme=dark", headers=hdrs, timeout=3.0)
    assert raw1.status_code == 200
    assert "ETag" in raw1.headers and "Last-Modified" in raw1.headers
    assert "no-store" not in raw1.headers.get("Cache-Control", "")
    raw304 = requests.get(
        f"{wave3_bridge.base_url}/api/map/raw?map_name=test_map&theme=dark",
        headers={**hdrs, "If-None-Match": raw1.headers["ETag"]},
        timeout=3.0,
    )
    assert raw304.status_code == 304
    assert raw304.content == b""

    meta1 = requests.get(f"{wave3_bridge.base_url}/api/map/metadata?map_name=test_map", headers=hdrs, timeout=3.0)
    assert meta1.status_code == 200 and "ETag" in meta1.headers
    meta304 = requests.get(
        f"{wave3_bridge.base_url}/api/map/metadata?map_name=test_map",
        headers={**hdrs, "If-None-Match": meta1.headers["ETag"]},
        timeout=3.0,
    )
    assert meta304.status_code == 304

    # 3. /api/graph omits heavy vis_image_b64 unless include_vis=true, and supports 304
    g1 = requests.get(f"{wave3_bridge.base_url}/api/graph?map_name=test_map", headers=hdrs, timeout=3.0)
    assert g1.status_code == 200
    assert "vis_image_b64" not in g1.json()
    assert g1.json()["total_nodes"] == 2
    g304 = requests.get(
        f"{wave3_bridge.base_url}/api/graph?map_name=test_map",
        headers={**hdrs, "If-None-Match": g1.headers["ETag"]},
        timeout=3.0,
    )
    assert g304.status_code == 304

    g_vis = requests.get(
        f"{wave3_bridge.base_url}/api/graph?map_name=test_map&include_vis=true",
        headers=hdrs,
        timeout=3.0,
    )
    assert g_vis.status_code == 200
    assert isinstance(g_vis.json().get("vis_image_b64"), str) and len(g_vis.json()["vis_image_b64"]) > 10


def test_no_sync_pgrep_in_telemetry_or_cmd_vel_and_gui_proc_cap(wave3_bridge, monkeypatch):
    """telemetry_snapshot() and publish_cmd_vel() must never invoke subprocess pgrep; _SPAWNED_GUI_PROCS is capped."""
    bs = wave3_bridge.bs

    def _forbid_pgrep(*args, **kwargs):
        raise AssertionError(f"Unexpected synchronous subprocess call: {args}")

    monkeypatch.setattr(bs.subprocess, "run", _forbid_pgrep)
    monkeypatch.setattr(bs, "AMR_MODE", "hardware")
    monkeypatch.setattr(bs, "AMR_PI_IP", "127.0.0.1")

    snap = wave3_bridge.bridge_node.telemetry_snapshot()
    assert isinstance(snap, dict)
    assert "mapping" in snap and "system_status" in snap

    # publish_cmd_vel in hardware mode checks is_explore_stack_running() without calling pgrep
    assert bs.mapping_mgr.is_explore_stack_running() is False

    # GUI process cap test
    hdrs = {"X-AMR-Client-Id": "gui_cap_client"}
    monkeypatch.setattr(bs, "AMR_MODE", "sim")
    monkeypatch.setattr(bs, "_MAX_SPAWNED_GUI_PROCS", 2)

    alive_proc = MagicMock()
    alive_proc.pid = 70001
    alive_proc.poll.return_value = None
    dead_proc = MagicMock()
    dead_proc.pid = 70002
    dead_proc.poll.return_value = 0

    with bs._SPAWNED_GUI_PROCS_LOCK:
        bs._SPAWNED_GUI_PROCS[:] = [dead_proc, alive_proc]

    spawned = []

    class _FakeGuiProc:
        def __init__(self, pid):
            self.pid = pid

        def poll(self):
            return None

    monkeypatch.setattr(
        bs.subprocess,
        "Popen",
        lambda *a, **kw: (spawned.append(1), _FakeGuiProc(70010 + len(spawned)))[1],
    )
    # First launch prunes dead_proc -> 1 alive -> succeeds (now 2 alive)
    r_ok = requests.post(f"{wave3_bridge.base_url}/api/gui/launch", json={"app": "rviz"}, headers=hdrs, timeout=3.0)
    assert r_ok.status_code == 200
    # Second launch hits cap of 2 -> 429
    r_cap = requests.post(f"{wave3_bridge.base_url}/api/gui/launch", json={"app": "rviz"}, headers=hdrs, timeout=3.0)
    assert r_cap.status_code == 429
    with bs._SPAWNED_GUI_PROCS_LOCK:
        bs._SPAWNED_GUI_PROCS.clear()


# ── 3. Frontend Heartbeat, Staleness, No Cache-Busting, Polling Guards ──────


def test_frontend_ws_heartbeat_staleness_no_cache_busting_and_polling_guards():
    """Verify amrBridge.js heartbeat/staleness/ETag-URLs and StatusBar/MappingScreen polling guards."""
    bridge_js = open(os.path.join(WEB_DIR, "services", "amrBridge.js"), encoding="utf-8").read()
    status_jsx = open(os.path.join(WEB_DIR, "components", "StatusBar.jsx"), encoding="utf-8").read()
    mapping_jsx = open(os.path.join(WEB_DIR, "components", "MappingScreen.jsx"), encoding="utf-8").read()

    # No unconditional Date.now() cache-busting on /api/map/raw
    assert "params.set('_t', Date.now())" not in bridge_js
    # No aggressive 8s saved_maps polling in StatusBar.jsx
    assert "setInterval(fetchMaps, 8000)" not in status_jsx
    # In-flight guard on live_map polling in MappingScreen.jsx
    assert "inFlight" in mapping_jsx and "scheduleNext" in mapping_jsx

    node_bin = subprocess.run(["which", "node"], capture_output=True, text=True)
    if node_bin.returncode == 0:
        js_probe = r"""
import assert from 'assert';
global.window = {
  location: { protocol: 'http:', hostname: 'localhost', port: '8000' },
  addEventListener: () => {},
};
global.WebSocket = class FakeWS {
  static OPEN = 1;
  static CLOSED = 3;
  constructor(url) { this.url = url; this.readyState = 1; this.sent = []; }
  send(msg) { this.sent.push(JSON.parse(msg)); }
  close() { this.readyState = 3; if (this.onclose) this.onclose({}); }
};
global.fetch = async () => ({
  ok: true,
  json: async () => ({
    ok: true,
    teleop_limits: { max_linear: 0.45 },
    mapping_limits: { max_linear: 0.20 },
    nav_limits: { max_linear_speed: 0.28 },
  }),
});
import('file://' + process.argv[1]).then(async ({ default: bridge }) => {
  // 1. Raw map URL has no _t= cache-buster
  const rawUrl = bridge.getRawMapUrl('prakash_room', 'dark');
  assert(!rawUrl.includes('_t='), 'Unexpected _t cache-buster in ' + rawUrl);

  // 2. getMode caches limits for compact WS frames
  await bridge.getMode();
  const received = [];
  bridge.onTelemetry((t) => received.push(t));

  bridge._wsHeartbeatIntervalMs = 40;
  bridge._wsStaleTimeoutMs = 150;
  bridge.connect('127.0.0.1', '8000');
  const ws1 = bridge._ws;
  ws1.onopen();

  // Wait for heartbeat ping
  await new Promise((r) => setTimeout(r, 70));
  assert(ws1.sent.some((m) => m.type === 'ping'), 'Expected WS ping heartbeat');

  // Pong must NOT be forwarded to telemetry callbacks, and compact telemetry gets cached limits merged
  ws1.onmessage({ data: JSON.stringify({ type: 'pong', ts: 1 }) });
  assert.strictEqual(received.length, 0);
  ws1.onmessage({ data: JSON.stringify({ mode: 'hardware', pose: { x: 1, y: 2, yaw: 0 } }) });
  assert.strictEqual(received.length, 1);
  assert.strictEqual(received[0].limits.max_linear, 0.45);

  // If no messages arrive beyond _wsStaleTimeoutMs, bridge closes stale socket & resets ramp
  await new Promise((r) => setTimeout(r, 2200));
  assert.strictEqual(ws1.readyState, 3, 'Expected stale WS to be closed');
  bridge.disconnect();
  console.log('NODE_WAVE3_OK');
}).catch((e) => { console.error(e); process.exit(1); });
"""
        res = subprocess.run(
            ["node", "--input-type=module", "-e", js_probe, os.path.join(WEB_DIR, "services", "amrBridge.js")],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert res.returncode == 0, f"Node check failed: {res.stderr}\n{res.stdout}"
        assert "NODE_WAVE3_OK" in res.stdout


# ── 4. DDS Loopback Config, Render Protection, Udev Fallback, Hardening ─────


def test_dds_local_loopback_and_remote_xml_and_render_protection(tmp_path, monkeypatch):
    """Verify unified local loopback DDS XML, remote peer XML preservation, no llvmpipe on Pi, and rviz2 cleanup."""
    import bridge_server as bs

    # 1. Local loopback DDS XML avoids multicast-on-lo warnings
    local_xml = bs._write_cyclonedds_xml(tmp_path, "127.0.0.1")
    local_text = local_xml.read_text(encoding="utf-8")
    assert '<NetworkInterface address="127.0.0.1"/>' in local_text
    assert "<AllowMulticast>false</AllowMulticast>" in local_text
    assert '<Peer Address="127.0.0.1"/>' in local_text
    assert local_text.count("<Peer ") == 1

    # 2. Remote Pi DDS XML preserves remote peer and multicast=false
    remote_xml = bs._write_cyclonedds_xml(tmp_path, "100.94.180.64")
    remote_text = remote_xml.read_text(encoding="utf-8")
    assert "<AllowMulticast>false</AllowMulticast>" in remote_text
    assert '<Peer Address="100.94.180.64"/>' in remote_text

    # 3. _configure_dds_environment sets CYCLONEDDS_URI even for local Pi onboard mode
    orig_env = {k: os.environ.get(k) for k in ("AMR_MODE", "AMR_PI_IP", "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI")}
    try:
        bs._configure_dds_environment("hardware", "127.0.0.1")
        uri = os.environ.get("CYCLONEDDS_URI", "")
        assert uri.startswith("file://") and Path(uri.replace("file://", "")).is_file()
        assert "ROS_LOCALHOST_ONLY" not in os.environ
    finally:
        for k, v in orig_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v

    # 4. run_bridge.sh and bridge_server.py avoid llvmpipe on onboard Pi hardware & rviz2 is cleaned up
    run_bridge_sh = Path(WS_ROOT, "app", "bridge", "run_bridge.sh").read_text(encoding="utf-8")
    assert 'if [ "$AMR_MODE" = "sim" ]; then' in run_bridge_sh
    assert "unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER" in run_bridge_sh

    start_hw_sh = Path(WS_ROOT, "scripts", "hardware", "start_hardware.sh").read_text(encoding="utf-8")
    assert '<NetworkInterface address="127.0.0.1"/>' in start_hw_sh
    assert "<AllowMulticast>false</AllowMulticast>" in start_hw_sh

    start_map_sh = Path(WS_ROOT, "scripts", "hardware", "start_hardware_mapping.sh").read_text(encoding="utf-8")
    assert "cyclonedds_local_pi.xml" in start_map_sh
    assert "StrictHostKeyChecking=no" not in start_map_sh

    sync_sh = Path(WS_ROOT, "scripts", "hardware", "sync_to_pi.sh").read_text(encoding="utf-8")
    assert "StrictHostKeyChecking=no" not in sync_sh
    assert 'eval "PI_WS=' not in sync_sh

    # Verify rviz2 is included in SystemLaunchManager hardware cleanup
    src_bs = Path(WS_ROOT, "app", "bridge", "bridge_server.py").read_text(encoding="utf-8")
    assert "r'rviz2'," in src_bs

    # 5. amr_lidar_node resolves /dev/amr_lidar when present and falls back to /dev/ttyUSB0
    import amr_lidar_node as aln

    monkeypatch.setattr(aln.os.path, "exists", lambda p: p == "/dev/ttyUSB0")
    assert aln._resolve_serial_port("/dev/amr_lidar") == "/dev/ttyUSB0"
    monkeypatch.setattr(aln.os.path, "exists", lambda p: p in ("/dev/amr_lidar", "/dev/ttyUSB0"))
    assert aln._resolve_serial_port("/dev/ttyUSB0") == "/dev/amr_lidar"

    # 6. Pi hardening script checks sudo -n true before blocking and covers required artifacts
    harden_sh = Path(WS_ROOT, "scripts", "hardware", "harden_pi_os.sh").read_text(encoding="utf-8")
    for expected in (
        "sudo -n true",
        "power_save off",
        "99-amr-wifi-powersave.conf",
        "amr_lidar",
        "amr_mcu",
        "/etc/logrotate.d/amr-bridge",
        "Prompt=never",
        "zram",
        "MemoryMax=",
    ):
        assert expected in harden_sh


# ── 5. Log Sanitization & Post-Startup Uvicorn Access-Log Token Redaction ───


def test_log_sanitization_and_post_startup_uvicorn_token_redaction(tmp_path):
    """Verify ANSI/NUL sanitization and that @app.on_event('startup') attaches redaction after uvicorn config.load()."""
    import bridge_server as bs

    dirty = "INFO: ok\x00\x00 \x1b[32mGREEN\x1b[0m\r\nline2\x1b]0;title\x07\n"
    cleaned = bs.sanitize_log_text(dirty)
    assert "\x00" not in cleaned
    assert "\x1b" not in cleaned
    assert "\r" not in cleaned
    assert "INFO: ok GREEN\nline2\n" == cleaned

    log_file = tmp_path / "bridge_service.log"
    log_file.write_bytes(dirty.encode("utf-8"))
    assert bs.sanitize_log_file(log_file) is True
    assert b"\x00" not in log_file.read_bytes()
    assert b"\x1b" not in log_file.read_bytes()

    # Simulate real uvicorn.Config.load() configuring/wiping uvicorn.access filters, then running startup event
    uvicorn_cfg = uvicorn.Config(bs.app, host="127.0.0.1", port=0, log_level="info")
    uvicorn_cfg.load()
    access_logger = logging.getLogger("uvicorn.access")
    access_logger.setLevel(logging.INFO)
    captured = []

    class _CaptureHandler(logging.Handler):
        def emit(self, record):
            captured.append(self.format(record))

    cap_handler = _CaptureHandler()
    access_logger.addHandler(cap_handler)
    try:
        asyncio.run(bs._startup())
        assert any(isinstance(f, bs._RedactTokenFilter) for f in access_logger.filters)
        assert any(isinstance(f, bs._RedactTokenFilter) for f in cap_handler.filters)
        access_logger.info(
            '%s - "%s %s HTTP/%s" %d',
            "100.94.180.64:50000",
            "GET",
            "/ws/telemetry?token=eyJ.secret_payload.sig&client_id=web1",
            "1.1",
            101,
        )
        assert captured, "Expected captured access log record"
        assert "secret_payload" not in captured[-1]
        assert "token=[REDACTED]" in captured[-1]
    finally:
        access_logger.removeHandler(cap_handler)
        bs._SHUTDOWN_FLAG.set()
        bs._SHUTDOWN_FLAG.clear()
