"""Wave 2 Hardening Tests: Direct Unauthenticated Access, Motion Lease, Execution/Path Hardening, and CORS/Origin."""

import ast
import asyncio
import json
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import requests
import uvicorn
import websockets
from websockets.exceptions import InvalidStatus, ConnectionClosed

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
BRIDGE_DIR = os.path.join(WS_ROOT, "app", "bridge")
WEB_DIR = os.path.join(WS_ROOT, "app", "web_dashboard", "src")

for _p in (PKG_SRC, BRIDGE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def _find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


@pytest.fixture()
def live_bridge(tmp_path, monkeypatch):
    """Spin up a real Uvicorn instance of bridge_server.app on an ephemeral localhost port."""
    import bridge_server as bs

    monkeypatch.setenv("AMR_ALLOWED_ORIGINS", "")
    bs.lease_mgr = bs.MotionLeaseManager(ttl_sec=10.0)

    bs._SHUTDOWN_FLAG.clear()
    bs.active_ws.clear()

    published_vels = []
    published_estops = []
    published_goals = []

    fake_node = SimpleNamespace(
        active_map_name="hospital_map",
        nav_state="IDLE",
        pose={"x": 0.0, "y": 0.0, "yaw": 0.0},
        velocity={"linear": 0.0, "angular": 0.0},
        path_waypoints=[],
        localization_status=None,
        motor_fault=None,
        _estop_latched=False,
        _bridge_teleop_nonzero=False,
        _last_bridge_teleop_nonzero_ts=0.0,
        _teleop_ws_owner=None,
        is_exploring=False,
        is_explore_paused=False,
        _has_live_map=False,
        _last_map_time=0.0,
        _cached_graphs={},
        _cached_graph=None,
        active_place_nav=None,
        obstacle_pose=None,
        mission={},
        use_sim_time=True,
        publish_cmd_vel=lambda l, a: published_vels.append((float(l), float(a))) or True,
        publish_estop=lambda active: (
            setattr(fake_node, "_estop_latched", bool(active)),
            setattr(fake_node, "nav_state", "ESTOP" if active else "IDLE"),
            published_estops.append(bool(active)),
        ),
        publish_goal=lambda x, y, yaw=0.0: published_goals.append((x, y, yaw)),
        publish_initial_pose=lambda x, y, theta=0.0: None,
        publish_goal_sequence=lambda nodes: None,
        cancel_nav2_goal=lambda: True,
        get_dispatch_block_error=lambda: None,
        get_live_map_info=lambda: {"width": 0, "height": 0, "resolution": 0.05},
        set_active_map=lambda name: setattr(fake_node, "active_map_name", bs.validate_identifier(name, "map_name")),
        get_graph_data=lambda name=None: {"nodes": [], "edges": [], "places": [], "map_name": bs.validate_identifier(name or "hospital_map", "map_name")},
        get_map_image_b64=lambda name=None, clean=False: "ZmFrZQ==" if bs.validate_identifier(name or "hospital_map", "map_name") else None,
        telemetry_snapshot=lambda: {
            "mode": "sim",
            "nav_state": fake_node.nav_state,
            "estop_active": fake_node._estop_latched,
            "pose": fake_node.pose,
            "active_map": fake_node.active_map_name,
            "lease": bs.lease_mgr.get_status(),
            "ts": round(time.time(), 3),
        },
    )
    monkeypatch.setattr(bs, "node", fake_node)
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
            r = requests.get(f"{base_url}/api/mode", timeout=0.5)
            if r.status_code == 200:
                break
        except Exception:
            time.sleep(0.05)

    try:
        yield SimpleNamespace(
            bs=bs,
            base_url=base_url,
            ws_url=ws_url,
            port=port,
            fake_node=fake_node,
            published_vels=published_vels,
            published_estops=published_estops,
            published_goals=published_goals,
        )
    finally:
        bs._SHUTDOWN_FLAG.set()
        server.should_exit = True
        thread.join(timeout=3.0)
        bs._SHUTDOWN_FLAG.clear()
        bs.active_ws.clear()


# ── 1. Direct Access Without Authentication Layer ────────────────────────────


def test_direct_unauthenticated_http_and_ws_access_with_auth_removed(live_bridge):
    base = live_bridge.base_url
    bs = live_bridge.bs

    assert not hasattr(bs, "OperatorAuthManager")
    assert not hasattr(bs, "auth_mgr")

    # Root UI and core REST endpoints respond directly without any Bearer token
    assert requests.get(f"{base}/", timeout=3.0).status_code == 200
    assert requests.get(f"{base}/api/status", timeout=3.0).status_code == 200
    assert requests.get(f"{base}/api/mode", timeout=3.0).status_code == 200
    assert requests.get(f"{base}/api/lease", timeout=3.0).status_code == 200
    assert requests.get(f"{base}/api/map/raw?map_name=hospital_map&theme=dark", timeout=3.0).status_code == 200

    # Auth endpoints must no longer exist
    assert requests.get(f"{base}/api/auth/status", timeout=3.0).status_code == 404
    assert requests.post(f"{base}/api/auth/login", json={"pin": "246810"}, timeout=3.0).status_code in (404, 405)
    assert requests.post(f"{base}/api/auth/logout", timeout=3.0).status_code in (404, 405)
    assert requests.post(f"{base}/api/auth/pin", json={"current_pin": "1", "new_pin": "2"}, timeout=3.0).status_code in (404, 405)

    # WebSocket telemetry & teleop connect directly without tokens
    async def _direct_ws_check():
        async with websockets.connect(f"{live_bridge.ws_url}?client_id=direct_tablet") as ws:
            frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
            assert frame["mode"] == "sim"
            assert "lease" in frame
            await ws.send(json.dumps({"type": "cmd_vel", "linear": 0.25, "angular": 0.0}))
            await asyncio.sleep(0.1)

    asyncio.run(_direct_ws_check())
    assert (0.25, 0.0) in live_bridge.published_vels


# ── 2. Single-Operator Motion Lease Enforcement ──────────────────────────────


def test_single_operator_motion_lease_conflict_estop_release_reclaim_and_expiry(live_bridge):
    base = live_bridge.base_url
    live_bridge.bs.lease_mgr.set_ttl(1.2)

    hdr_a = {"X-AMR-Client-Id": "wifi_phone_1"}
    hdr_b = {"X-AMR-Client-Id": "tailscale_laptop_2"}

    # Client A acquires exclusive control via teleop
    r_a = requests.post(f"{base}/api/cmd_vel", headers=hdr_a, json={"linear": 0.2, "angular": 0.0}, timeout=3.0)
    assert r_a.status_code == 200

    # Client B is blocked with 409 Conflict on teleop, goals, and lifecycle commands
    for path, body in (
        ("/api/cmd_vel", {"linear": 0.1, "angular": 0.0}),
        ("/api/goal", {"x": 2.0, "y": 1.0, "yaw": 0.0}),
        ("/api/system/start", {"map_name": "hospital_map"}),
        ("/api/mapping/start", {"map_name": "hospital_map"}),
        ("/api/estop/clear", {}),
    ):
        r_b = requests.post(f"{base}{path}", headers=hdr_b, json=body, timeout=3.0)
        assert r_b.status_code == 409, f"Expected 409 on {path}, got {r_b.status_code}"
        j = r_b.json()
        assert j["lease_conflict"] is True
        assert j["lease"]["holder_id"] == "wifi_phone_1"

    # Client B WebSocket cmd_vel is also rejected with lease_conflict without publishing /cmd_vel
    async def _ws_b_conflict():
        async with websockets.connect(f"{live_bridge.ws_url}?client_id=tailscale_laptop_2") as ws:
            _ = await asyncio.wait_for(ws.recv(), timeout=2.0)  # initial telemetry
            await ws.send(json.dumps({"type": "cmd_vel", "linear": 0.3, "angular": 0.2}))
            reply = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
            while reply.get("type") != "lease_conflict":
                reply = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
            assert reply["lease"]["holder_id"] == "wifi_phone_1"

    asyncio.run(_ws_b_conflict())
    assert (0.3, 0.2) not in live_bridge.published_vels

    # Safety invariant: ANY operator can ALWAYS trigger E-STOP even without the lease
    r_estop = requests.post(f"{base}/api/stop", headers=hdr_b, timeout=3.0)
    assert r_estop.status_code == 200
    assert True in live_bridge.published_estops

    # Client B cannot release Client A's lease without force
    assert requests.post(f"{base}/api/lease/release", headers=hdr_b, timeout=3.0).status_code == 409

    # Client A releases -> Client B can acquire immediately
    assert requests.post(f"{base}/api/lease/release", headers=hdr_a, timeout=3.0).status_code == 200
    assert requests.post(f"{base}/api/estop/clear", headers=hdr_b, timeout=3.0).status_code == 200
    assert requests.get(f"{base}/api/lease", headers=hdr_b, timeout=3.0).json()["lease"]["holder_id"] == "tailscale_laptop_2"

    # Client A reclaims with force=True -> Client B is now blocked
    r_reclaim = requests.post(f"{base}/api/lease/acquire", headers=hdr_a, json={"force": True}, timeout=3.0)
    assert r_reclaim.status_code == 200
    assert r_reclaim.json()["lease"]["holder_id"] == "wifi_phone_1"
    assert requests.post(f"{base}/api/cmd_vel", headers=hdr_b, json={"linear": 0.1, "angular": 0.0}, timeout=3.0).status_code == 409

    # Time-bounded lease expires automatically after TTL (1.2s)
    time.sleep(1.35)
    assert requests.post(f"{base}/api/cmd_vel", headers=hdr_b, json={"linear": 0.1, "angular": 0.0}, timeout=3.0).status_code == 200


# ── 3. Command Execution & Path Traversal Hardening ──────────────────────────


def test_zero_shell_true_and_command_injection_rejected(live_bridge, monkeypatch):
    # Static AST audit: ZERO shell=True in bridge_server.py
    src_path = Path(BRIDGE_DIR) / "bridge_server.py"
    tree = ast.parse(src_path.read_text(encoding="utf-8"))
    shell_true_calls = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            for kw in node.keywords:
                if kw.arg == "shell" and isinstance(kw.value, ast.Constant) and kw.value.value is True:
                    shell_true_calls.append(node.lineno)
    assert shell_true_calls == [], f"Found forbidden shell=True at lines: {shell_true_calls}"

    base = live_bridge.base_url
    hdrs = {"X-AMR-Client-Id": "sec_tester"}

    popen_calls = []
    monkeypatch.setattr(live_bridge.bs.subprocess, "Popen", lambda *a, **kw: popen_calls.append((a, kw)))

    # Malicious command-injection payloads must return 400 and never touch Popen
    bad_worlds = ["hospital.world; id", "hospital.world && touch /tmp/pwn", "$(whoami).world", "`id`.world", "../evil.world"]
    for bad_w in bad_worlds:
        r1 = requests.post(f"{base}/api/mapping/start", headers=hdrs, json={"map_name": "hospital_map", "world": bad_w}, timeout=3.0)
        assert r1.status_code == 400, f"Expected 400 for mapping world={bad_w}, got {r1.status_code}"
        r2 = requests.post(f"{base}/api/system/start", headers=hdrs, json={"map_name": "hospital_map", "world": bad_w}, timeout=3.0)
        assert r2.status_code == 400, f"Expected 400 for system world={bad_w}, got {r2.status_code}"

    for bad_gui in ({"app": "rviz;id"}, {"app": "rviz", "mode": "nav && touch /tmp/pwn"}, {"app": "bash"}):
        r_gui = requests.post(f"{base}/api/gui/launch", headers=hdrs, json=bad_gui, timeout=3.0)
        assert r_gui.status_code == 400, f"Expected 400 for gui={bad_gui}, got {r_gui.status_code}"

    for bad_ip in ("127.0.0.1;id", "10.0.0.1 && whoami", "not_an_ip"):
        r_mode = requests.post(f"{base}/api/mode", headers=hdrs, json={"mode": "hardware", "pi_ip": bad_ip}, timeout=3.0)
        assert r_mode.status_code == 400

    non_pgrep_popens = [c for c in popen_calls if c[0] and c[0][0] and c[0][0][0] != "pgrep"]
    assert non_pgrep_popens == []


def test_path_traversal_and_yaml_escape_rejected(live_bridge, tmp_path):
    base = live_bridge.base_url
    bs = live_bridge.bs
    hdrs = {"X-AMR-Client-Id": "path_tester"}

    traversal_ids = [
        "../../etc/passwd",
        "..%2F..%2Fetc%2Fpasswd",
        "../secret",
        "foo/bar",
        "foo\\bar",
        "map.name",
        "bad;id",
        " ",
    ]
    for bad in traversal_ids:
        for method, url, body in (
            ("GET", f"/api/map?map_name={bad}", None),
            ("GET", f"/api/map/raw?map_name={bad}", None),
            ("GET", f"/api/map/metadata?map_name={bad}", None),
            ("GET", f"/api/graph?map_name={bad}", None),
            ("POST", "/api/map/active", {"map_name": bad}),
            ("POST", "/api/mapping/save", {"map_name": bad}),
            ("POST", "/api/mapping/graph/extract", {"map_name": bad}),
            ("GET", f"/api/mapping/graph/latest?map_name={bad}", None),
            ("GET", f"/api/mapping/graph/verify?map_name={bad}", None),
            ("POST", "/api/mapping/graph/plan_route", {"start_node": "N0", "goal_node": "N1", "map_name": bad}),
            ("GET", f"/api/mapping/places?map_name={bad}", None),
            ("POST", "/api/mapping/places/save", {"map_name": bad, "places": []}),
            ("POST", f"/api/mapping/places/default_templates?map_name={bad}", None),
            ("DELETE", f"/api/mapping/places/{bad}?map_name=hospital_map", None),
        ):
            r = requests.request(method, f"{base}{url}", headers=hdrs, json=body, timeout=3.0)
            assert r.status_code in (400, 404, 405, 422), f"{method} {url} unexpectedly returned {r.status_code}"
            assert r.status_code != 200

    # Theme validation
    assert requests.get(f"{base}/api/map/raw?map_name=hospital_map&theme=../evil", headers=hdrs, timeout=3.0).status_code == 400

    # Invalid place_id inside places list rejected
    r_place = requests.post(
        f"{base}/api/mapping/places/save",
        headers=hdrs,
        json={"map_name": "hospital_map", "places": [{"id": "../evil", "name": "X", "node_id": "N0"}]},
        timeout=3.0,
    )
    assert r_place.status_code == 400

    # Directory containment check on YAML 'image:' escape
    map_root = tmp_path / "maps"
    (map_root / "yaml").mkdir(parents=True)
    evil_yaml = map_root / "yaml" / "escape_test.yaml"
    evil_yaml.write_text("image: ../../../../../etc/passwd\nresolution: 0.05\norigin: [0, 0, 0]\n", encoding="utf-8")
    with pytest.raises(ValueError):
        bs._ensure_contained_path(evil_yaml.parent / "../../../../../etc/passwd", [map_root])


# ── 4. CORS & Origin Validation (HTTP & WebSocket) ───────────────────────────


def test_cors_and_origin_enforcement_http_and_websocket(live_bridge):
    base = live_bridge.base_url

    bad_origins = [
        "https://evil.example",
        "http://attacker.local:8000",
        "http://192.168.1.99:3000",
        "http://127.0.0.1:9999",
        "http://evil.com@localhost:8000",
        "http://localhost:8000/evil",
        "http://localhost:8000?a=1",
        "http://localhost:8000#frag",
        "null",
        "*",
    ]
    for origin in bad_origins:
        r_opt = requests.options(f"{base}/api/status", headers={"Origin": origin}, timeout=3.0)
        assert r_opt.status_code == 403, f"OPTIONS allowed bad origin {origin}: {r_opt.status_code}"
        assert r_opt.headers.get("Access-Control-Allow-Origin") != "*"

        r_get = requests.get(
            f"{base}/api/status",
            headers={"Origin": origin},
            timeout=3.0,
        )
        assert r_get.status_code == 403, f"GET allowed bad origin {origin}: {r_get.status_code}"
        assert "Access-Control-Allow-Origin" not in r_get.headers

        async def _try_bad_ws_origin(orig: str):
            with pytest.raises((InvalidStatus, ConnectionClosed)):
                async with websockets.connect(
                    f"{live_bridge.ws_url}?client_id=cors_tester",
                    origin=orig,
                ) as ws:
                    await asyncio.wait_for(ws.recv(), timeout=1.0)

        asyncio.run(_try_bad_ws_origin(origin))

    # Allowed origins (exact bridge origin and Vite dev :5173) echo exact Origin (never '*'), no credentials=true
    for good_origin in (f"http://127.0.0.1:{live_bridge.port}", "http://localhost:5173"):
        r_opt = requests.options(f"{base}/api/status", headers={"Origin": good_origin}, timeout=3.0)
        assert r_opt.status_code == 204
        assert r_opt.headers.get("Access-Control-Allow-Origin") == good_origin
        assert r_opt.headers.get("Access-Control-Allow-Credentials") != "true"

        r_get = requests.get(
            f"{base}/api/status",
            headers={"Origin": good_origin},
            timeout=3.0,
        )
        assert r_get.status_code == 200
        assert r_get.headers.get("Access-Control-Allow-Origin") == good_origin

        async def _good_ws_origin(orig: str):
            async with websockets.connect(
                f"{live_bridge.ws_url}?client_id=cors_tester",
                origin=orig,
            ) as ws:
                frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                assert frame["mode"] == "sim"

        asyncio.run(_good_ws_origin(good_origin))


# ── 5. Frontend Client ID & Lease Header Integration ─────────────────────────


def test_frontend_client_headers_and_lease_via_node():
    node_bin = subprocess.run(["which", "node"], capture_output=True, text=True)
    if node_bin.returncode != 0:
        pytest.skip("node not installed")

    js_probe = r"""
import assert from 'assert';
const sess = new Map();
global.sessionStorage = {
  getItem: (k) => sess.has(k) ? sess.get(k) : null,
  setItem: (k, v) => sess.set(k, String(v)),
  removeItem: (k) => sess.delete(k),
};
global.window = {
  location: { protocol: 'http:', hostname: '100.94.180.64', port: '8000' },
  addEventListener: () => {},
};
global.WebSocket = class FakeWS {
  static OPEN = 1;
  static CLOSED = 3;
  constructor(url) { this.url = url; this.readyState = 1; }
  send() {}
  close() { this.readyState = 3; }
};
const calls = [];
global.fetch = async (url, opts = {}) => {
  calls.push({ url, opts });
  if (url.endsWith('/api/status')) {
    return { ok: true, status: 200, json: async () => ({ mode: 'hardware' }) };
  }
  if (url.endsWith('/api/lease/acquire')) {
    return { ok: false, status: 409, json: async () => ({ ok: false, error: 'Locked', lease_conflict: true }) };
  }
  return { ok: true, status: 200, json: async () => ({ ok: true }) };
};

import('file://' + process.argv[1]).then(async ({ default: bridge }) => {
  assert(bridge.wsUrl.includes('client_id='), 'wsUrl must include client_id');
  assert(!bridge.wsUrl.includes('token='), 'wsUrl must not include token');
  assert.strictEqual(bridge.wsBaseUrl, 'ws://100.94.180.64:8000/ws/telemetry');

  await bridge.getStatus();
  const statusCall = calls.find(c => c.url.endsWith('/api/status'));
  assert(!statusCall.opts.headers.Authorization, 'Must not send Authorization header');
  assert(statusCall.opts.headers['X-AMR-Client-Id'], 'Must send X-AMR-Client-Id header');

  const leaseRes = await bridge.acquireLease(false);
  assert.strictEqual(leaseRes.ok, false);
  assert.strictEqual(leaseRes.status, 409);

  console.log('NODE_WAVE2_NOAUTH_OK');
}).catch((e) => { console.error(e); process.exit(1); });
"""
    res = subprocess.run(
        ["node", "--input-type=module", "-e", js_probe, os.path.join(WEB_DIR, "services", "amrBridge.js")],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert res.returncode == 0, f"Node probe failed: {res.stderr}\n{res.stdout}"
    assert "NODE_WAVE2_NOAUTH_OK" in res.stdout


def test_zero_vel_lease_hygiene_and_graph_extract_yaml_escape_rejected(live_bridge, tmp_path, monkeypatch):
    base = live_bridge.base_url
    bs = live_bridge.bs
    hdrs = {"X-AMR-Client-Id": "ws_hygiene_client"}

    # Zero-velocity cmd_vel when lease is FREE must NOT acquire a 30s lock
    assert requests.post(f"{base}/api/cmd_vel", headers=hdrs, json={"linear": 0.0, "angular": 0.0}, timeout=3.0).status_code == 200
    assert requests.get(f"{base}/api/lease", headers=hdrs, timeout=3.0).json()["lease"]["active"] is False

    async def _ws_zero_vel():
        async with websockets.connect(f"{live_bridge.ws_url}?client_id=ws_hygiene_client") as ws:
            _ = await asyncio.wait_for(ws.recv(), timeout=2.0)
            await ws.send(json.dumps({"type": "cmd_vel", "linear": 0.0, "angular": 0.0}))
            await asyncio.sleep(0.05)
            assert requests.get(f"{base}/api/lease", headers=hdrs, timeout=3.0).json()["lease"]["active"] is False

    asyncio.run(_ws_zero_vel())

    # Craft an evil map YAML inside a temp map dir pointing outside allowed roots
    map_root = tmp_path / "maps"
    (map_root / "yaml").mkdir(parents=True)
    evil_yaml = map_root / "yaml" / "evil_escape.yaml"
    evil_yaml.write_text("image: ../../../../../etc/passwd\nresolution: 0.05\norigin: [0, 0, 0]\n", encoding="utf-8")

    monkeypatch.setattr(bs, "_get_map_search_dirs", lambda mode=None: [map_root])
    monkeypatch.setattr(bs, "graph_extractor", SimpleNamespace(extract_graph=lambda *a, **kw: pytest.fail("extract_graph must not be called on escaping YAML")))

    r_ext = requests.post(
        f"{base}/api/mapping/graph/extract",
        headers={"X-AMR-Client-Id": "yaml_tester"},
        json={"map_name": "evil_escape"},
        timeout=3.0,
    )
    assert r_ext.status_code == 400
