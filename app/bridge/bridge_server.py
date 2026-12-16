"""
AMR Control Bridge Server  (v2.0 — enhanced)
============================================
FastAPI service that sits between the Flutter / web dashboard and ROS 2.
Runs an rclpy node in a background thread; FastAPI runs in the main thread.

REST endpoints:
  GET  /api/status          → one-shot telemetry snapshot
  GET  /api/map             → static warehouse map PNG (base64 JPEG, robot overlay)
  POST /api/cmd_vel         → {linear, angular} → publishes /cmd_vel
  POST /api/goal            → {x, y}            → publishes /goal_pose (PoseStamped)
  POST /api/stop            → zero-velocity + /agv_estop True
  POST /api/estop/clear     → /agv_estop False (resume)
  POST /api/initial_pose    → {x, y, theta}     → /initialpose (AMCL init)
  POST /api/goal_sequence   → {nodes: [...]}     → /goal_sequence (JSON array)

WebSocket:
  /ws/telemetry  → JSON snapshot pushed at 5 Hz

Run (after sourcing ROS 2 workspace):
  source /opt/ros/jazzy/setup.bash
  source ~/AMR/AMR-main/install/setup.bash
  pip install -r requirements.txt
  python3 bridge_server.py
"""

import argparse
import asyncio
import atexit
import base64
import contextvars
import hashlib
import io
import ipaddress
import json
import math
import os
import posixpath
import re
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
import heapq
import logging
import shutil
import urllib.parse
import yaml
from collections import deque
from email.utils import formatdate, parsedate_to_datetime
from pathlib import Path
from typing import List, Optional, Tuple, Dict, Any

logger = logging.getLogger("amr_bridge")
logging.basicConfig(level=logging.INFO)

DEFAULT_PI_IP = (os.environ.get("AMR_DEFAULT_PI_IP") or "100.94.180.64").strip()

_ANSI_CSI_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
_ANSI_OSC_RE = re.compile(r"\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)")
_ANSI_ESC_RE = re.compile(r"\x1b[@-Z\\-_]")
_CTRL_CHARS_RE = re.compile(r"[\x00-\x08\x0b\x0c\x0e-\x1f\x7f]")


def sanitize_log_text(text: str) -> str:
    """Strip NUL bytes, ANSI escape sequences, and stray control characters from logs."""
    if not isinstance(text, str):
        text = str(text)
    cleaned = text.replace("\x00", "")
    cleaned = _ANSI_OSC_RE.sub("", cleaned)
    cleaned = _ANSI_CSI_RE.sub("", cleaned)
    cleaned = _ANSI_ESC_RE.sub("", cleaned)
    cleaned = cleaned.replace("\r\n", "\n").replace("\r", "")
    cleaned = _CTRL_CHARS_RE.sub("", cleaned)
    return cleaned


def sanitize_log_file(log_path: Path) -> bool:
    """In-place sanitize NUL/ANSI/binary sequences in a writable log file while preserving inode."""
    try:
        if not log_path.is_file() or not os.access(log_path, os.R_OK | os.W_OK):
            return False
        raw = log_path.read_bytes()
        if not raw:
            return False
        if b"\x00" not in raw and b"\x1b" not in raw and b"\r" not in raw:
            return False
        cleaned = sanitize_log_text(raw.decode("utf-8", errors="replace")).encode("utf-8")
        if cleaned != raw:
            with open(log_path, "r+b") as f:
                f.seek(0)
                f.write(cleaned)
                f.truncate()
            return True
    except Exception:
        return False
    return False


def _resolve_workspace_root() -> Path:
    env_ws = os.environ.get("AMR_WS", "").strip()
    if env_ws:
        return Path(env_ws).expanduser()
    repo_root = Path(__file__).resolve().parents[2]
    if (repo_root / "src").is_dir():
        return repo_root
    return Path.home() / "AMR" / "AMR-main"


_WS_EARLY = _resolve_workspace_root()


# ---------------------------------------------------------------------------
# Wave 2 Security Primitives — Input Validators, Auth, Motion Lease, Origin
# ---------------------------------------------------------------------------

_SAFE_IDENTIFIER_RE = re.compile(r"^[A-Za-z0-9_-]+$")
_SAFE_WORLD_RE = re.compile(r"^[A-Za-z0-9_-]+(?:\.(?:world|sdf))?$")
_SAFE_PI_HOSTNAME_RE = re.compile(r"^[A-Za-z0-9_-]+$")


def validate_identifier(value: Optional[str], label: str = "identifier") -> str:
    """Strictly validate map names, place IDs, and resource identifiers (^[A-Za-z0-9_-]+$)."""
    if value is None:
        raise ValueError(f"Missing {label}")
    raw = str(value).strip()
    if not raw or not _SAFE_IDENTIFIER_RE.fullmatch(raw):
        raise ValueError(f"Invalid {label}: must match ^[A-Za-z0-9_-]+$")
    return raw


def validate_world_name(value: Optional[str]) -> str:
    """Strictly validate Gazebo world filename against ^[A-Za-z0-9_-]+(.world|.sdf)?$."""
    raw = (value or "hospital.world").strip()
    if not raw or not _SAFE_WORLD_RE.fullmatch(raw):
        raise ValueError("Invalid world name: must match ^[A-Za-z0-9_-]+(.world|.sdf)?$")
    return raw if (raw.endswith(".world") or raw.endswith(".sdf")) else f"{raw}.world"


def validate_pi_ip(value: Optional[str]) -> str:
    """Strictly validate Raspberry Pi address (loopback, localhost, or IPv4)."""
    raw = (value or "").strip()
    if not raw:
        raise ValueError("Empty Pi IP address")
    if raw.lower() in ("127.0.0.1", "localhost", "::1"):
        return raw.lower()
    try:
        ip_obj = ipaddress.ip_address(raw)
        return str(ip_obj)
    except ValueError:
        raise ValueError(f"Invalid Pi IP address '{raw}'")


def _ensure_contained_path(candidate: Path, allowed_roots: List[Path]) -> Path:
    """Resolve candidate path and verify it stays strictly within one of allowed_roots."""
    resolved = candidate.resolve()
    for root in allowed_roots:
        try:
            root_resolved = root.resolve()
            if resolved.is_relative_to(root_resolved):
                return resolved
        except Exception:
            continue
    raise ValueError(f"Path '{candidate}' escapes allowed directories")


def _build_ros_exec_argv(ws_root: Path, cmd_args: List[str]) -> List[str]:
    """Build a shell=False argv that sources ROS 2 + workspace overlay and execs cmd_args via $@."""
    script = (
        "set -e; "
        "source /opt/ros/jazzy/setup.bash; "
        'if [ -f "$1/install/setup.bash" ]; then source "$1/install/setup.bash"; fi; '
        "shift; "
        'exec "$@"'
    )
    return ["/bin/bash", "-c", script, "amr-ros-exec", str(ws_root), *cmd_args]


class MotionLeaseManager:
    """Enforces an exclusive time-bounded single-operator control lease across devices/browsers."""

    def __init__(self, ttl_sec: Optional[float] = None):
        self.lock = threading.Lock()
        self._ttl_sec = self._resolve_ttl(ttl_sec)
        self._holder_id: Optional[str] = None
        self._holder_label: Optional[str] = None
        self._holder_ip: Optional[str] = None
        self._holder_sid: Optional[str] = None
        self._acquired_at: float = 0.0
        self._expires_at: float = 0.0

    @staticmethod
    def _resolve_ttl(explicit: Optional[float]) -> float:
        if explicit is not None:
            return max(0.5, float(explicit))
        try:
            return max(0.5, float(os.environ.get("AMR_LEASE_TTL_SEC", "30.0")))
        except Exception:
            return 30.0

    @property
    def ttl_sec(self) -> float:
        return self._ttl_sec

    def set_ttl(self, ttl_sec: float) -> None:
        with self.lock:
            self._ttl_sec = max(0.5, float(ttl_sec))

    def _expire_if_needed_locked(self, now: float) -> None:
        if self._holder_id is not None and now >= self._expires_at:
            self._holder_id = None
            self._holder_label = None
            self._holder_ip = None
            self._holder_sid = None
            self._acquired_at = 0.0
            self._expires_at = 0.0

    def _snapshot_locked(self, now: float) -> dict:
        self._expire_if_needed_locked(now)
        active = self._holder_id is not None
        remaining = max(0.0, self._expires_at - now) if active else 0.0
        return {
            "active": active,
            "holder_id": self._holder_id,
            "holder_label": self._holder_label,
            "holder_ip": self._holder_ip,
            "acquired_at": round(self._acquired_at, 3) if active else None,
            "expires_at": round(self._expires_at, 3) if active else None,
            "remaining_sec": round(remaining, 2),
            "ttl_sec": round(self._ttl_sec, 2),
        }

    def get_status(self) -> dict:
        with self.lock:
            return self._snapshot_locked(time.monotonic())

    def acquire_or_check(
        self,
        holder_id: str,
        holder_label: Optional[str] = None,
        holder_ip: Optional[str] = None,
        sid: Optional[str] = None,
        force: bool = False,
        acquire: bool = True,
    ) -> Tuple[bool, Optional[str], dict]:
        now = time.monotonic()
        clean_id = (holder_id or "").strip()
        if not clean_id:
            return False, "Missing client lease identity", self.get_status()
        with self.lock:
            self._expire_if_needed_locked(now)
            if self._holder_id is None:
                if not acquire:
                    return True, None, self._snapshot_locked(now)
                self._acquired_at = now
                self._holder_id = clean_id
                self._holder_label = holder_label or clean_id
                self._holder_ip = holder_ip
                self._holder_sid = sid
                self._expires_at = now + self._ttl_sec
                return True, None, self._snapshot_locked(now)
            if self._holder_id == clean_id or force:
                if self._holder_id != clean_id:
                    self._acquired_at = now
                self._holder_id = clean_id
                self._holder_label = holder_label or clean_id
                self._holder_ip = holder_ip
                self._holder_sid = sid
                self._expires_at = now + self._ttl_sec
                return True, None, self._snapshot_locked(now)
            snap = self._snapshot_locked(now)
            err = (
                f"Control lease currently held by {self._holder_label or self._holder_id} "
                f"({snap['remaining_sec']:.0f}s remaining). Release or reclaim control to override."
            )
            return False, err, snap

    def release(self, holder_id: Optional[str] = None, sid: Optional[str] = None, force: bool = False) -> Tuple[bool, Optional[str], dict]:
        now = time.monotonic()
        with self.lock:
            self._expire_if_needed_locked(now)
            if self._holder_id is None:
                return True, None, self._snapshot_locked(now)
            matches_holder = bool(holder_id and self._holder_id == holder_id)
            matches_sid = bool(sid and self._holder_sid == sid)
            if force or matches_holder or matches_sid:
                self._holder_id = None
                self._holder_label = None
                self._holder_ip = None
                self._holder_sid = None
                self._acquired_at = 0.0
                self._expires_at = 0.0
                return True, None, self._snapshot_locked(now)
            snap = self._snapshot_locked(now)
            return False, f"Cannot release lease held by {self._holder_label or self._holder_id}.", snap


lease_mgr = MotionLeaseManager()
_CURRENT_CLIENT_CTX: contextvars.ContextVar[Optional[dict]] = contextvars.ContextVar(
    "amr_current_client_ctx", default=None
)


def _is_loopback_ip(ip_str: Optional[str]) -> bool:
    raw = (ip_str or "").strip().lower()
    if not raw or raw in ("127.0.0.1", "localhost", "::1", "0.0.0.0"):
        return True
    return raw.startswith("127.")


def _get_local_host_ips() -> set:
    ips = {"127.0.0.1", "localhost", "::1"}
    try:
        res = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=1.0)
        if res.returncode == 0:
            for tok in res.stdout.split():
                t = tok.strip()
                if t:
                    ips.add(t)
    except Exception:
        pass
    try:
        hostname = socket.gethostname()
        if hostname:
            ips.add(hostname.lower())
    except Exception:
        pass
    return ips


_LOCAL_HOST_IPS = _get_local_host_ips()
_LOCAL_HOST_IPS_LOCK = threading.Lock()
_LOCAL_HOST_IPS_TS = time.monotonic()


def _refresh_local_host_ips() -> set:
    global _LOCAL_HOST_IPS, _LOCAL_HOST_IPS_TS
    now = time.monotonic()
    with _LOCAL_HOST_IPS_LOCK:
        if (now - _LOCAL_HOST_IPS_TS) < 10.0:
            return _LOCAL_HOST_IPS
    fresh = _get_local_host_ips()
    with _LOCAL_HOST_IPS_LOCK:
        _LOCAL_HOST_IPS = fresh
        _LOCAL_HOST_IPS_TS = time.monotonic()
        return _LOCAL_HOST_IPS


def _is_local_pi(pi_ip: Optional[str]) -> bool:
    raw = (pi_ip or "").strip().lower()
    if _is_loopback_ip(raw):
        return True
    return raw in _refresh_local_host_ips()


def _split_host_port(host_header: Optional[str]) -> Tuple[Optional[str], Optional[int]]:
    if not host_header:
        return None, None
    raw = host_header.strip()
    if not raw:
        return None, None
    try:
        parsed = urllib.parse.urlsplit(f"http://{raw}")
        return (parsed.hostname.lower() if parsed.hostname else None), parsed.port
    except Exception:
        return None, None


def _get_explicit_allowed_origins() -> set:
    raw = os.environ.get("AMR_ALLOWED_ORIGINS", "")
    allowed = set()
    for item in raw.split(","):
        cleaned = item.strip().rstrip("/")
        if not cleaned or cleaned == "*":
            continue
        try:
            p = urllib.parse.urlsplit(cleaned)
            if p.scheme in ("http", "https") and p.hostname:
                port_part = f":{p.port}" if p.port else ""
                host_part = f"[{p.hostname.lower()}]" if ":" in p.hostname else p.hostname.lower()
                allowed.add(f"{p.scheme}://{host_part}{port_part}")
        except Exception:
            continue
    return allowed


def _is_allowed_origin(origin: Optional[str], request_host: Optional[str] = None) -> bool:
    """Strict origin validation for HTTP CORS and WebSocket handshakes (no wildcard)."""
    if not origin:
        return False
    raw = origin.strip().rstrip("/")
    if not raw or raw.lower() == "null" or raw == "*":
        return False
    try:
        p = urllib.parse.urlsplit(raw)
        if (
            p.scheme not in ("http", "https")
            or not p.hostname
            or p.username is not None
            or p.password is not None
            or p.path not in ("", "/")
            or p.query
            or p.fragment
        ):
            return False
        o_host = p.hostname.lower()
        o_port = p.port
    except Exception:
        return False

    host_part = f"[{o_host}]" if ":" in o_host else o_host
    norm_origin = f"{p.scheme}://{host_part}{f':{o_port}' if o_port else ''}"

    # 1. Explicit allowlist via AMR_ALLOWED_ORIGINS (never '*')
    if norm_origin in _get_explicit_allowed_origins():
        return True

    bridge_port = globals().get("AMR_BRIDGE_PORT", 8000)
    allowed_ports = {None, 80, 443, bridge_port, 5173}

    # 2. Loopback origins (localhost / 127.0.0.1 / ::1 on bridge port or Vite dev 5173)
    if o_host in ("localhost", "127.0.0.1", "::1") and o_port in allowed_ports:
        return True

    # 3. Same-origin / Tailscale / Wi-Fi LAN access matching this bridge host
    req_host, req_port = _split_host_port(request_host)
    if req_host and o_host == req_host:
        if o_port in (req_port, bridge_port, 5173):
            if o_host in _refresh_local_host_ips() or o_host == (globals().get("AMR_PI_IP", "") or "").strip().lower():
                return True
            if o_host.endswith(".ts.net"):
                return True
            try:
                ip_obj = ipaddress.ip_address(o_host)
                if ip_obj.is_private or ip_obj.is_link_local or ip_obj in ipaddress.ip_network("100.64.0.0/10"):
                    return True
            except ValueError:
                pass

    return False


def _parse_runtime_args():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--mode", default=os.environ.get("AMR_MODE", "sim"))
    parser.add_argument("--pi-ip", dest="pi_ip", default=os.environ.get("AMR_PI_IP", DEFAULT_PI_IP))
    known, _ = parser.parse_known_args()
    mode = str(known.mode or "sim").strip().lower()
    if mode in ("hw", "hardware"):
        mode = "hardware"
    else:
        mode = "sim"
    pi_ip = str(known.pi_ip or DEFAULT_PI_IP).strip()
    return mode, pi_ip


def _parse_bridge_port() -> int:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--port", type=int, default=None)
    known, _ = parser.parse_known_args()
    raw = known.port if known.port is not None else os.environ.get("AMR_BRIDGE_PORT", "8000")
    try:
        port = int(raw)
        if 1 <= port <= 65535:
            return port
    except (TypeError, ValueError):
        pass
    return 8000


def _detect_local_ip_for_peer(peer_ip: str) -> str:
    if _is_loopback_ip(peer_ip):
        return ""
    try:
        res = subprocess.run(
            ["ip", "route", "get", peer_ip],
            capture_output=True, text=True, timeout=1.5
        )
        if res.returncode == 0:
            tokens = res.stdout.split()
            for idx, tok in enumerate(tokens):
                if tok == "src" and idx + 1 < len(tokens):
                    candidate = tokens[idx + 1]
                    if not _is_loopback_ip(candidate):
                        return candidate
    except Exception:
        pass
    try:
        res = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=1.5)
        if res.returncode == 0 and res.stdout.strip():
            for tok in res.stdout.strip().split():
                if not _is_loopback_ip(tok):
                    return tok
    except Exception:
        pass
    return ""


def _write_cyclonedds_xml(ws_root: Path, pi_ip: str, out_path: Optional[Path] = None) -> Path:
    is_local = _is_local_pi(pi_ip)
    if is_local:
        net_iface_xml = '<NetworkInterface address="127.0.0.1"/>'
        peer_lines = ['        <Peer Address="127.0.0.1"/>']
    else:
        local_ip = _detect_local_ip_for_peer(pi_ip)
        if local_ip and not _is_loopback_ip(local_ip):
            net_iface_xml = f'<NetworkInterface address="{local_ip}"/>'
        else:
            net_iface_xml = '<NetworkInterface autodetermine="true"/>'
        peer_lines = ['        <Peer Address="127.0.0.1"/>']
        if pi_ip:
            peer_lines.append(f'        <Peer Address="{pi_ip}"/>')
    peers_xml = "\n".join(peer_lines)
    xml_path = out_path if out_path is not None else (ws_root / "config" / "cyclonedds.xml")
    xml_path.parent.mkdir(parents=True, exist_ok=True)
    xml_body = (
        '<?xml version="1.0" encoding="UTF-8" ?>\n'
        '<CycloneDDS xmlns="https://cdds.io/config">\n'
        '  <Domain Id="7">\n'
        '    <General>\n'
        '      <Interfaces>\n'
        f'        {net_iface_xml}\n'
        '      </Interfaces>\n'
        '      <AllowMulticast>false</AllowMulticast>\n'
        '    </General>\n'
        '    <Internal>\n'
        '      <SocketReceiveBufferSize max="10MB"/>\n'
        '    </Internal>\n'
        '    <Discovery>\n'
        '      <Peers>\n'
        f'{peers_xml}\n'
        '      </Peers>\n'
        '    </Discovery>\n'
        '  </Domain>\n'
        '</CycloneDDS>\n'
    )
    xml_path.write_text(xml_body, encoding="utf-8")
    return xml_path


_LOCAL_PI_CYCLONEDDS_PATH = Path("/tmp/cyclonedds_local_pi.xml")


def _configure_dds_environment(mode: str, pi_ip: str):
    os.environ["RCUTILS_LOGGING_SEVERITY_THRESHOLD"] = "ERROR"
    os.environ["AMR_MODE"] = mode
    os.environ["AMR_PI_IP"] = pi_ip
    os.environ["ROS_DOMAIN_ID"] = "7"
    os.environ["RMW_IMPLEMENTATION"] = os.environ.get("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    if mode == "hardware":
        os.environ.pop("ROS_LOCALHOST_ONLY", None)
        try:
            if _is_local_pi(pi_ip):
                xml_path = _write_cyclonedds_xml(_WS_EARLY, pi_ip, out_path=_LOCAL_PI_CYCLONEDDS_PATH)
            else:
                xml_path = _write_cyclonedds_xml(_WS_EARLY, pi_ip)
            os.environ["CYCLONEDDS_URI"] = f"file://{xml_path}"
        except Exception as e:
            logger.warning(f"[bridge] Failed to write cyclonedds.xml: {e}")
    else:
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        os.environ.pop("CYCLONEDDS_URI", None)


AMR_MODE, AMR_PI_IP = _parse_runtime_args()
AMR_BRIDGE_PORT = _parse_bridge_port()
os.environ["AMR_BRIDGE_PORT"] = str(AMR_BRIDGE_PORT)
def _resolve_default_pi_dir() -> str:
    env_dir = os.environ.get("AMR_PI_DIR", "").strip()
    if env_dir:
        return env_dir
    home = Path.home()
    if (home / "AMR" / "AMR-main" / "src").is_dir() or (
        home / "AMR" / "AMR-main" / "scripts" / "hardware" / "start_hardware.sh"
    ).is_file():
        return "~/AMR/AMR-main"
    if (home / "AMR" / "src").is_dir() or (
        home / "AMR" / "scripts" / "hardware" / "start_hardware.sh"
    ).is_file():
        return "~/AMR"
    if _WS_EARLY.name == "AMR-main" and _WS_EARLY.parent.name == "AMR":
        return "~/AMR/AMR-main"
    return "~/AMR"


AMR_PI_USER = os.environ.get("AMR_PI_USER", "amr").strip() or "amr"
AMR_PI_DIR = _resolve_default_pi_dir()
if "PYTEST_CURRENT_TEST" not in os.environ:
    _configure_dds_environment(AMR_MODE, AMR_PI_IP)
_PENDING_REEXEC: Optional[Tuple[str, str]] = None
_UVICORN_SERVER: Optional[Any] = None
_SHUTDOWN_FLAG = threading.Event()
_SPAWNED_GUI_PROCS: List[subprocess.Popen] = []
_SPAWNED_GUI_PROCS_LOCK = threading.Lock()
_MAX_SPAWNED_GUI_PROCS = max(1, int(os.environ.get("AMR_MAX_GUI_PROCS", "4")))


def _find_matching_proc_pids(pattern: re.Pattern, require_ros_or_ws: bool = True) -> List[int]:
    """Scan /proc/<pid>/cmdline without forking pgrep; never matches bridge_server or pytest."""
    pids: List[int] = []
    self_pid = os.getpid()
    parent_pid = os.getppid()
    ws_str = str(_WS_EARLY)
    try:
        with os.scandir("/proc") as it:
            for entry in it:
                if not entry.name.isdigit():
                    continue
                pid = int(entry.name)
                if pid <= 1 or pid == self_pid or pid == parent_pid:
                    continue
                try:
                    raw = Path(entry.path, "cmdline").read_bytes()
                except Exception:
                    continue
                if not raw:
                    continue
                cmdline = raw.replace(b"\x00", b" ").decode("utf-8", errors="replace").strip()
                if not cmdline:
                    continue
                if "bridge_server.py" in cmdline or "pytest" in cmdline:
                    continue
                if require_ros_or_ws and (
                    ws_str not in cmdline
                    and "/opt/ros/" not in cmdline
                    and "ros2 " not in cmdline
                    and "gz sim" not in cmdline
                ):
                    continue
                if pattern.search(cmdline):
                    pids.append(pid)
    except Exception:
        pass
    return pids


def _terminate_matching_pids(
    pattern: re.Pattern,
    require_ros_or_ws: bool = True,
    grace_int_sec: float = 0.8,
    grace_term_sec: float = 0.6,
) -> int:
    """Gracefully terminate matching PIDs (SIGINT -> SIGTERM -> SIGKILL) without blind pkill -9 -f."""
    pids = _find_matching_proc_pids(pattern, require_ros_or_ws=require_ros_or_ws)
    if not pids:
        return 0

    def _alive(cand_pids: List[int]) -> List[int]:
        out = []
        for p in cand_pids:
            try:
                os.kill(p, 0)
                out.append(p)
            except OSError:
                continue
        return out

    for sig, wait_s in (
        (signal.SIGINT, grace_int_sec),
        (signal.SIGTERM, grace_term_sec),
    ):
        for p in pids:
            try:
                os.kill(p, sig)
            except OSError:
                pass
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            pids = _alive(pids)
            if not pids:
                return 1
            time.sleep(0.1)
        pids = _alive(pids)
        if not pids:
            return 1

    for p in pids:
        try:
            os.kill(p, signal.SIGKILL)
        except OSError:
            pass
    return 1


class _CachedProcProbe:
    """Non-blocking TTL-cached /proc probe so telemetry_snapshot() never stalls on subprocesses."""

    def __init__(self, pattern: str, ttl_sec: float = 5.0):
        self._regex = re.compile(pattern)
        self._ttl_sec = max(1.0, float(ttl_sec))
        self._lock = threading.Lock()
        self._ts = 0.0
        self._val = False
        self._inflight = False

    def _scan(self) -> bool:
        return bool(_find_matching_proc_pids(self._regex, require_ros_or_ws=False))

    def get_cached(self) -> bool:
        now = time.monotonic()
        trigger_bg = False
        with self._lock:
            val = self._val
            if not self._inflight and (now - self._ts) >= self._ttl_sec:
                self._inflight = True
                trigger_bg = True
        if trigger_bg:
            def _worker():
                try:
                    hit = self._scan()
                    with self._lock:
                        self._val = hit
                        self._ts = time.monotonic()
                finally:
                    with self._lock:
                        self._inflight = False
            threading.Thread(target=_worker, daemon=True).start()
        return val

    def check_sync(self) -> bool:
        hit = self._scan()
        with self._lock:
            self._val = hit
            self._ts = time.monotonic()
        return hit


from PIL import Image, ImageDraw
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, MultiThreadedExecutor
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped, Quaternion
from nav_msgs.msg import Odometry, Path as NavPath, OccupancyGrid
from sensor_msgs.msg import LaserScan, Imu
from std_msgs.msg import String, Bool
try:
    from std_srvs.srv import Trigger
    _STD_SRVS_AVAILABLE = True
except ImportError:
    _STD_SRVS_AVAILABLE = False

try:
    from action_msgs.srv import CancelGoal
    _CANCEL_GOAL_AVAILABLE = True
except ImportError:
    _CANCEL_GOAL_AVAILABLE = False

# Ensure local install packages (like explore_lite_msgs) are on sys.path
_WS_BOOTSTRAP = _WS_EARLY
_py_ver = f"python{sys.version_info.major}.{sys.version_info.minor}"
_explore_site = _WS_BOOTSTRAP / "install" / "explore_lite_msgs" / "lib" / _py_ver / "site-packages"
if _explore_site.exists() and str(_explore_site) not in sys.path:
    sys.path.insert(0, str(_explore_site))

# Exploration messages (explore_lite)
try:
    from explore_lite_msgs.msg import ExploreStatus
    _EXPLORE_MSGS_AVAILABLE = True
except ImportError:
    _EXPLORE_MSGS_AVAILABLE = False

try:
    from visualization_msgs.msg import MarkerArray, Marker
    _MARKER_MSGS_AVAILABLE = True
except ImportError:
    _MARKER_MSGS_AVAILABLE = False

# TF2 for map-frame pose lookup
try:
    import tf2_ros
    _TF2_AVAILABLE = True
except ImportError:
    _TF2_AVAILABLE = False

from fastapi import Body, FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from fastapi.responses import JSONResponse, FileResponse, Response
from pydantic import BaseModel
import uvicorn

# ---------------------------------------------------------------------------
# Config — unified map paths (simulation + hardware coexistence)
# ---------------------------------------------------------------------------
_WORKSPACE_ROOT = _WS_EARLY
_SIM_MAPS_DIR   = _WORKSPACE_ROOT / "src" / "agv_description" / "maps"
_HW_MAPS_DIR    = _WORKSPACE_ROOT / "maps"
_APP_MAPS_DIR   = _WORKSPACE_ROOT / "app" / "src" / "agv_description" / "maps"
_DARK_CACHE_DIR = Path("/tmp/amr_map_dark_cache")

# Floorplan image and graph defaults
_MAP_PNG_PATH       = _SIM_MAPS_DIR / "png" / "warehouse_map.png"
_MAP_PNG_GRAPH_PATH = _SIM_MAPS_DIR / "png" / "warehouse_map_graph_vis.png"
_GRAPH_JSON_PATH    = _SIM_MAPS_DIR / "json" / "warehouse_map_graph.json"

# Calibrated Speed Profiles (matching teleop_wasd.py & hardware_navigation.launch.py)
SIM_TELEOP_LIMITS = {
    'max_linear': 0.80,
    'min_linear': 0.05,
    'default_linear': 0.64,
    'linear_step': 0.05,
    'max_angular': 1.80,
    'min_angular': 0.20,
    'default_angular': 1.44,
    'angular_step': 0.15,
}
HW_TELEOP_LIMITS = {
    'max_linear': 0.45,      # teleop_wasd.py MAX_LINEAR_SPEED
    'min_linear': 0.04,      # teleop_wasd.py MIN_LINEAR_SPEED
    'default_linear': 0.18,  # teleop_wasd.py DEFAULT_LINEAR
    'linear_step': 0.02,     # teleop_wasd.py LINEAR_STEP
    'max_angular': 2.00,     # teleop_wasd.py MAX_ANGULAR_SPEED
    'min_angular': 0.20,     # teleop_wasd.py MIN_ANGULAR_SPEED
    'default_angular': 0.80, # teleop_wasd.py DEFAULT_ANGULAR
    'angular_step': 0.10,    # teleop_wasd.py ANGULAR_STEP
    'presets': [
        {'label': 'Slow', 'linear': 0.10, 'angular': 0.50},
        {'label': 'Normal', 'linear': 0.20, 'angular': 0.80},
        {'label': 'Fast', 'linear': 0.35, 'angular': 1.40},
    ],
}
# Hardware SLAM mapping teleop limits calibrated for ~10 Hz YDLIDAR X2 + 35% PWM cap
HW_MAPPING_TELEOP_LIMITS = {
    'max_linear': 0.20,
    'max_reverse_linear': 0.14,
    'min_linear': 0.04,
    'default_linear': 0.16,
    'linear_step': 0.02,
    'max_angular': 0.60,
    'min_angular': 0.20,
    'default_angular': 0.40,
    'angular_step': 0.05,
    'presets': [
        {'label': 'Slow', 'linear': 0.12, 'angular': 0.30},
        {'label': 'Normal', 'linear': 0.16, 'angular': 0.40},
        {'label': 'Fast', 'linear': 0.19, 'angular': 0.55},
    ],
}
HW_NAV_LIMITS = {
    'max_linear_speed': 0.28,
    'cruise_linear_speed': 0.20,
    'max_angular_speed': 0.45,
    'speed_cap_ratio': 0.70,
    'effective_max_linear_speed': 0.196,
    'effective_cruise_linear_speed': 0.140,
    'lookahead_dist': 0.25,
    'use_bt': False,
}


def _active_teleop_limits() -> dict:
    """Return normal or mapping-restricted teleop limits for the current mode."""
    if AMR_MODE != 'hardware':
        return SIM_TELEOP_LIMITS
    mm = globals().get('mapping_mgr')
    is_hw_mapping = mm is not None and (
        getattr(mm, 'state', None) == 'MAPPING' or mm.is_external_mapping_running()
    )
    return HW_MAPPING_TELEOP_LIMITS if is_hw_mapping else HW_TELEOP_LIMITS


def _mode_map_dir() -> Path:
    return _HW_MAPS_DIR if AMR_MODE == 'hardware' else _SIM_MAPS_DIR


def _mode_sync_dirs() -> List[Path]:
    if AMR_MODE == 'hardware':
        return [_HW_MAPS_DIR]
    install_maps_dir = _WORKSPACE_ROOT / "install" / "agv_description" / "share" / "agv_description" / "maps"
    return [d for d in (_SIM_MAPS_DIR, install_maps_dir) if d.exists()]


def _filter_occupancy_speckles(raw_occ: np.ndarray) -> np.ndarray:
    """Remove isolated <4-cell occupied specks without turning unknown space into false free pockets."""
    out = raw_occ.copy()
    try:
        import cv2
        occ = (out > 50).astype(np.uint8)
        free_mask = (out == 0).astype(np.uint8)
        free_dilated = cv2.dilate(free_mask, np.ones((3, 3), dtype=np.uint8), iterations=1)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 4:
                comp_mask = (labels == i)
                out[comp_mask] = 0 if np.any(free_dilated[comp_mask] > 0) else -1
    except Exception:
        pass
    return out


def _default_mapping_name_for_mode(mode: str) -> str:
    return 'hardware_map' if mode == 'hardware' else 'hospital_map'


_FORMAT_SUBDIRS = {
    '.yaml': 'yaml',
    '.yml': 'yaml',
    '.pgm': 'pgm',
    '.png': 'png',
    '.json': 'json',
}


def _resolve_in_map_dir(base_dir: Path, filename: str) -> Optional[Path]:
    if not filename or "/" in filename or "\\" in filename or ".." in Path(filename).parts:
        raise ValueError(f"Invalid map filename: {filename}")
    base_resolved = base_dir.resolve()
    ext = Path(filename).suffix.lower()
    sub = _FORMAT_SUBDIRS.get(ext)
    candidates = [base_dir / sub / filename] if sub else []
    candidates.append(base_dir / filename)
    for cand in candidates:
        if cand.exists():
            resolved = cand.resolve()
            if resolved.is_relative_to(base_resolved):
                return resolved
    return None


def _target_in_map_dir(base_dir: Path, filename: str) -> Path:
    if not filename or "/" in filename or "\\" in filename or ".." in Path(filename).parts:
        raise ValueError(f"Invalid map filename: {filename}")
    base_resolved = base_dir.resolve()
    ext = Path(filename).suffix.lower()
    sub = _FORMAT_SUBDIRS.get(ext)
    if sub and ((base_dir / sub).is_dir() or base_dir in (_HW_MAPS_DIR, _SIM_MAPS_DIR)):
        target = (base_dir / sub / filename).resolve()
    else:
        target = (base_dir / filename).resolve()
    if not target.is_relative_to(base_resolved):
        raise ValueError(f"Target path '{target}' escapes map directory '{base_dir}'")
    return target


def _iter_yaml_files(base_dir: Path) -> List[Path]:
    found: List[Path] = []
    seen = set()
    for search_dir in (base_dir / "yaml", base_dir):
        if search_dir.is_dir():
            for yf in sorted(search_dir.glob("*.yaml")):
                if yf.stem not in seen:
                    seen.add(yf.stem)
                    found.append(yf)
    return found


def _get_map_search_dirs(mode: Optional[str] = None) -> List[Path]:
    active_mode = mode or AMR_MODE
    if active_mode == 'hardware':
        dirs = [_HW_MAPS_DIR, _SIM_MAPS_DIR, _APP_MAPS_DIR]
    else:
        dirs = [_SIM_MAPS_DIR, _HW_MAPS_DIR, _APP_MAPS_DIR]
    return [d for d in dirs if d.exists()]


def _find_map_file(map_name: str, suffixes: Tuple[str, ...], mode: Optional[str] = None) -> Optional[Path]:
    target = validate_identifier(map_name, "map_name")
    for d in _get_map_search_dirs(mode):
        for suf in suffixes:
            cand = _resolve_in_map_dir(d, f"{target}{suf}")
            if cand is not None:
                return cand
    return None


def _get_primary_map_dir(map_name: str) -> Path:
    target = validate_identifier(map_name, "map_name")
    for suf in (('.yaml',), ('_graph.json', '.json')):
        found = _find_map_file(target, suf)
        if found is not None:
            parent = found.parent
            return parent.parent if parent.name in ('yaml', 'pgm', 'png', 'json') else parent
    return _HW_MAPS_DIR if AMR_MODE == 'hardware' else _SIM_MAPS_DIR


def _default_map_for_mode(mode: str) -> str:
    if mode == 'hardware':
        for candidate in ('prakash_room', 'final_map', 'my_clean_warehouse11_map'):
            if _find_map_file(candidate, ('.yaml', '_graph.json'), mode='hardware'):
                return candidate
        if _HW_MAPS_DIR.exists():
            yamls = _iter_yaml_files(_HW_MAPS_DIR)
            if yamls:
                return yamls[0].stem
    return 'hospital_map'


# Import graph extractor engine
_MAPS_DIR = _SIM_MAPS_DIR
if str(_MAPS_DIR) not in sys.path:
    sys.path.insert(0, str(_MAPS_DIR))
try:
    import graph_extractor
except Exception as e:
    print(f"[bridge] Warning: Failed to import graph_extractor: {e}")
    graph_extractor = None

# Calibrated Map metadata defaults
MAP_RESOLUTION = 0.05          # default 0.05 m/px
MAP_ORIGIN_X   = -7.397        # default map frame X at pixel (0,0)
MAP_ORIGIN_Y   = -6.596        # default map frame Y at pixel (0,0)
MAP_WIDTH_PX   = 329           # default cols
MAP_HEIGHT_PX  = 275           # default rows


def get_map_metadata_by_name(map_name: Optional[str] = None) -> dict:
    """Read map metadata (resolution, origin, width, height) dynamically from <map_name>.yaml and image."""
    target = validate_identifier(map_name or _default_map_for_mode(AMR_MODE), "map_name")
    yaml_path = _find_map_file(target, ('.yaml',))
    if yaml_path is None:
        if target in ('warehouse_map', 'warehouse'):
            yaml_path = _find_map_file('warehouse_map', ('.yaml',))
        elif target == 'hospital_map':
            yaml_path = _find_map_file('hospital_map', ('.yaml',))
        else:
            for d in _get_map_search_dirs():
                matches = [yf for yf in _iter_yaml_files(d) if target in yf.stem]
                if matches:
                    yaml_path = matches[0]
                    break

    # Map-specific calibrated fallbacks
    if target in ('hospital', 'hospital_map'):
        res, ox, oy, width, height = 0.05, -8.5, -6.5, 340, 260
    else:
        res, ox, oy, width, height = 0.05, -7.397, -6.596, 329, 275

    if yaml_path and yaml_path.exists():
        try:
            with open(yaml_path, 'r', encoding='utf-8') as f:
                ydata = yaml.safe_load(f)
            if isinstance(ydata, dict):
                res = float(ydata.get('resolution', res))
                orig = ydata.get('origin', [ox, oy, 0.0])
                if isinstance(orig, list) and len(orig) >= 2:
                    ox = float(orig[0])
                    oy = float(orig[1])
                img_name = str(ydata.get('image', f"{target}.png") or f"{target}.png")
                img_file = None
                try:
                    cand_img = _ensure_contained_path(
                        yaml_path.parent / img_name,
                        _get_map_search_dirs(),
                    )
                    if cand_img.exists():
                        img_file = cand_img
                except ValueError:
                    img_file = None
                if img_file is None:
                    img_file = _find_map_file(target, ('.png', '.pgm'))
                if img_file is None:
                    try:
                        img_file = _find_map_file(yaml_path.stem, ('.png', '.pgm'))
                    except ValueError:
                        img_file = None

                if img_file is not None and img_file.exists():
                    try:
                        with Image.open(img_file) as pimg:
                            width, height = pimg.size
                    except Exception:
                        pass
        except Exception as e:
            logger.warning(f"Error parsing map yaml {yaml_path}: {e}")

    return {
        'map_name': target,
        'resolution': res,
        'origin_x': ox,
        'origin_y': oy,
        'width': width,
        'height': height,
    }


def _synthesize_dark_map_png(src_img_path: Path, map_name: str) -> Optional[Path]:
    """Convert grayscale/light PGM-style PNGs (e.g. hardware maps) to dark-slate/cyan theme in cache."""
    clean_name = validate_identifier(map_name, "map_name")
    try:
        _DARK_CACHE_DIR.mkdir(parents=True, exist_ok=True)
        out_path = _ensure_contained_path(_DARK_CACHE_DIR / f"{clean_name}_dark.png", [_DARK_CACHE_DIR])
        if out_path.exists() and out_path.stat().st_mtime >= src_img_path.stat().st_mtime:
            return out_path

        with Image.open(src_img_path) as im:
            rgb = np.array(im.convert('RGB'))

        # Skip conversion if image already has a dark floor (e.g., warehouse_map.png)
        dark_floor = np.mean((rgb[:, :, 0] < 45) & (rgb[:, :, 1] < 50) & (rgb[:, :, 2] < 70))
        if dark_floor > 0.35:
            return src_img_path

        out = np.zeros_like(rgb)
        gray = np.mean(rgb.astype(np.float32), axis=2)
        out[(gray >= 150) & (gray < 235)] = [26, 32, 46]     # unknown -> dark slate
        out[gray >= 235] = [12, 16, 28]                        # free -> deep navy
        out[gray < 150] = [0, 212, 255]                        # occupied -> cyan wall
        Image.fromarray(out).save(out_path, format='PNG')
        return out_path
    except Exception:
        return src_img_path


def _convert_pgm_to_cached_png(pgm_path: Path, map_name: str) -> Optional[Path]:
    """Convert a .pgm file to .png in _DARK_CACHE_DIR without writing into read-only map directories."""
    clean_name = validate_identifier(map_name, "map_name")
    try:
        _DARK_CACHE_DIR.mkdir(parents=True, exist_ok=True)
        cached_png = _ensure_contained_path(_DARK_CACHE_DIR / f"{clean_name}_raw.png", [_DARK_CACHE_DIR])
        if not cached_png.exists() or cached_png.stat().st_mtime < pgm_path.stat().st_mtime:
            with Image.open(pgm_path) as pimg:
                pimg.save(cached_png, format='PNG')
        return cached_png
    except Exception:
        return None


def resolve_map_image_path(map_name: Optional[str] = None, theme: str = 'dark') -> Optional[Path]:
    """Find or convert the clean floorplan PNG across simulation & hardware map directories."""
    target = validate_identifier(map_name or _default_map_for_mode(AMR_MODE), "map_name")
    clean_theme = (theme or 'dark').strip().lower()
    if clean_theme not in ('dark', 'light'):
        raise ValueError("Invalid theme: must be 'dark' or 'light'")
    search_dirs = _get_map_search_dirs()

    if clean_theme == 'light':
        for d in search_dirs:
            lp = _resolve_in_map_dir(d, f"{target}_light.png")
            if lp is not None:
                return lp

    # 1. Direct png file
    for d in search_dirs:
        dp = _resolve_in_map_dir(d, f"{target}.png")
        if dp is not None:
            if clean_theme == 'dark' and target != 'hospital_map':
                return _synthesize_dark_map_png(dp, target)
            return dp

    # 2. Check yaml
    for d in search_dirs:
        yaml_path = _resolve_in_map_dir(d, f"{target}.yaml")
        if yaml_path is not None:
            try:
                with open(yaml_path, 'r', encoding='utf-8') as f:
                    yd = yaml.safe_load(f)
                if isinstance(yd, dict) and 'image' in yd:
                    im_path = _ensure_contained_path(yaml_path.parent / str(yd['image']), search_dirs)
                    if im_path.suffix.lower() == '.pgm' and im_path.exists():
                        cached_png = _convert_pgm_to_cached_png(im_path, target)
                        if cached_png is not None:
                            return _synthesize_dark_map_png(cached_png, target) if (clean_theme == 'dark' and target != 'hospital_map') else cached_png
                    if im_path.exists() and im_path.suffix.lower() == '.png':
                        return _synthesize_dark_map_png(im_path, target) if (clean_theme == 'dark' and target != 'hospital_map') else im_path
            except Exception:
                pass

    # 3. If .pgm exists, convert to png in cache
    for d in search_dirs:
        pgm_path = _resolve_in_map_dir(d, f"{target}.pgm")
        if pgm_path is not None:
            cached_png = _convert_pgm_to_cached_png(pgm_path, target)
            if cached_png is not None:
                return _synthesize_dark_map_png(cached_png, target) if (clean_theme == 'dark' and target != 'hospital_map') else cached_png

    return None


def world_to_pixel(wx: float, wy: float, map_name: Optional[str] = None):
    """Convert world (x,y) metres → (col, row) pixel in the map image."""
    meta = get_map_metadata_by_name(map_name or (node.active_map_name if 'node' in globals() and node else _default_map_for_mode(AMR_MODE)))
    col = int((wx - meta['origin_x']) / meta['resolution'])
    row = meta['height'] - int((wy - meta['origin_y']) / meta['resolution'])
    return col, row


# ---------------------------------------------------------------------------
# Mapping Process & State Manager (Phase 1)
# ---------------------------------------------------------------------------

class MappingManager:
    """Manages SLAM mapping sessions (Gazebo sim vs physical hardware) and verified map saving."""
    def __init__(self, workspace_root: Path):
        self.ws_root = workspace_root
        self.state = 'READY'  # 'READY' | 'MAPPING' | 'STOPPED' | 'SAVED' | 'ERROR'
        self.map_name = _default_mapping_name_for_mode(AMR_MODE)
        self.start_time: Optional[float] = None
        self.stop_time: Optional[float] = None
        self.proc: Optional[subprocess.Popen] = None
        self.explore_proc: Optional[subprocess.Popen] = None
        self.mapping_log = None
        self.explore_log = None
        self.active_log_path: Optional[str] = None
        self.target_world = 'hospital.world'
        self.run_explore = False
        self.explore_paused = False
        self.is_saved: bool = False
        self.saved_map_name: Optional[str] = None
        self.saved_paths: Dict[str, str] = {}
        self.verification_report: Optional[dict] = None
        self.last_extracted_graph: Optional[dict] = None
        self.error_msg: Optional[str] = None
        self.stage_text: Optional[str] = None
        self._stop_pi_on_stop: bool = False
        self.lock = threading.Lock()

    _EXT_MAP_PROBE = _CachedProcProbe(
        r"hardware_mapping\.launch\.py|start_hardware_mapping\.sh|async_slam_toolbox_node",
        ttl_sec=5.0,
    )
    _EXPLORE_PROBE = _CachedProcProbe(
        r"explore_node|velocity_smoother|collision_monitor",
        ttl_sec=5.0,
    )

    @staticmethod
    def is_external_mapping_running(sync_probe: bool = False) -> bool:
        n = globals().get('node')
        sm = globals().get('system_mgr')
        if AMR_MODE == 'hardware':
            nav_inactive = sm is None or (getattr(sm, 'state', 'STOPPED') == 'STOPPED' and not sm._is_external_nav_running())
            if n is not None and nav_inactive and getattr(n, '_has_live_map', False):
                if (time.time() - getattr(n, '_last_map_time', 0.0)) < 5.0:
                    return True
        if sync_probe:
            return MappingManager._EXT_MAP_PROBE.check_sync()
        return MappingManager._EXT_MAP_PROBE.get_cached()

    @staticmethod
    def _terminate_proc_group(proc: Optional[subprocess.Popen]):
        if proc and proc.poll() is None:
            try:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGINT)
                try:
                    proc.wait(timeout=2.5)
                except subprocess.TimeoutExpired:
                    os.killpg(pgid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=1.5)
                    except subprocess.TimeoutExpired:
                        os.killpg(pgid, signal.SIGKILL)
            except Exception:
                pass

    def is_explore_stack_running(self) -> bool:
        """Return True if explore_node / velocity_smoother / collision_monitor stack is running (non-blocking)."""
        if self.explore_proc is not None and self.explore_proc.poll() is None:
            return True
        if (
            self.state == 'MAPPING'
            and self.proc is not None
            and self.proc.poll() is None
            and (self.run_explore or self.explore_paused)
        ):
            return True
        if AMR_MODE == 'hardware' and (self.state == 'MAPPING' or self.is_external_mapping_running()):
            return MappingManager._EXPLORE_PROBE.get_cached()
        return False

    def _poll_explore_proc_locked(self) -> Optional[str]:
        """Poll managed explore_proc; clean up handle if exited and record non-zero exit error."""
        if self.explore_proc is None:
            return None
        rc = self.explore_proc.poll()
        if rc is None:
            return None
        self.explore_proc = None
        if self.explore_log is not None:
            try:
                self.explore_log.close()
            except Exception:
                pass
            self.explore_log = None
        self.run_explore = False
        self.explore_paused = False
        if rc != 0:
            err = f"Explore process exited unexpectedly with code {rc}."
            self.error_msg = err
            logger.error(f"[MappingManager] {err}")
            return err
        return None

    def _cleanup_processes(self, hold_lock: bool = True):
        if hold_lock:
            with self.lock:
                procs = (self.explore_proc, self.proc)
                logs = (self.explore_log, self.mapping_log)
                self.explore_proc = None
                self.proc = None
                self.explore_log = None
                self.mapping_log = None
        else:
            procs = (self.explore_proc, self.proc)
            logs = (self.explore_log, self.mapping_log)
            self.explore_proc = None
            self.proc = None
            self.explore_log = None
            self.mapping_log = None

        for proc in procs:
            self._terminate_proc_group(proc)

        for log_f in logs:
            if log_f:
                try:
                    log_f.close()
                except Exception:
                    pass

        pat_parts = [
            r'hardware_mapping\.launch\.py', r'mapping_session\.launch\.py',
            r'async_slam_toolbox_node', r'slam_toolbox',
            r'explore_node', r'explore_lite', r'controller_server', r'planner_server',
            r'velocity_smoother', r'collision_monitor',
            r'behavior_server', r'bt_navigator', r'waypoint_follower', r'lifecycle_manager',
            r'rviz2',
        ]
        if AMR_MODE == 'sim':
            pat_parts.extend([r'gz sim', r'parameter_bridge', r'ros_gz_bridge', r'ekf_node', r'robot_state_publisher'])
        _terminate_matching_pids(re.compile("|".join(pat_parts)), require_ros_or_ws=True)

    def start(
        self,
        map_name: Optional[str] = None,
        world: Optional[str] = 'hospital.world',
        run_explore: bool = False,
        headless: bool = True,
        use_rviz: bool = False,
        auto_start_pi: bool = False,
        stop_pi_on_stop: bool = False,
    ) -> dict:
        with self.lock:
            sm = globals().get('system_mgr')
            if sm is not None and (sm.state in ('STARTING', 'RUNNING') or sm._is_external_nav_running()):
                return {
                    'ok': False,
                    'status_code': 409,
                    'error': 'Navigation stack is currently active. Stop navigation before starting SLAM mapping.'
                }
            if self.proc is not None and self.proc.poll() is None:
                return {
                    'ok': False,
                    'status_code': 409,
                    'error': 'Mapping session is already running. Stop the active session before starting a new one.'
                }
            if self.proc is None and self.is_external_mapping_running(sync_probe=True):
                return {
                    'ok': False,
                    'status_code': 409,
                    'error': 'An external hardware mapping session is already running. Use Save Map or stop the terminal session first.'
                }

            try:
                target_name = validate_identifier(
                    map_name or self.map_name or _default_mapping_name_for_mode(AMR_MODE),
                    "map_name",
                )
                target_world = validate_world_name(world) if AMR_MODE != 'hardware' else 'hospital.world'
            except ValueError as ve:
                return {'ok': False, 'status_code': 400, 'error': str(ve)}

            self._cleanup_processes(hold_lock=False)

            if 'node' in globals() and globals()['node'] is not None:
                try:
                    globals()['node'].reset_simulation_state()
                except Exception as e:
                    logger.warning(f"[MappingManager] Node reset warning: {e}")

            self.map_name = target_name
            self.state = 'MAPPING'
            self.start_time = time.time()
            self.stop_time = None
            self.is_saved = False
            self.saved_map_name = None
            self.saved_paths = {}
            self.verification_report = None
            self.last_extracted_graph = None
            self.error_msg = None
            self.stage_text = None
            self.run_explore = bool(run_explore)
            self.explore_paused = False
            self._stop_pi_on_stop = bool(stop_pi_on_stop) if AMR_MODE == 'hardware' else False

            if AMR_MODE == 'hardware':
                return self._start_hardware_mapping_locked(
                    run_explore=bool(run_explore),
                    use_rviz=bool(use_rviz),
                    auto_start_pi=bool(auto_start_pi),
                )

            self.target_world = target_world
            run_sim_flag = 'true'
            run_explore_flag = 'true' if run_explore else 'false'
            headless_flag = 'true' if headless else 'false'
            rviz_flag = 'true' if use_rviz else 'false'
            display_env = os.environ.get('DISPLAY', ':0')
            domain_id = os.environ.get('ROS_DOMAIN_ID', '7')
            rmw_impl = os.environ.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')

            launch_args = [
                'ros2', 'launch', 'agv_description', 'mapping_session.launch.py',
                f'world:={self.target_world}',
                f'run_sim:={run_sim_flag}',
                f'run_explore:={run_explore_flag}',
                f'headless:={headless_flag}',
                f'use_rviz:={rviz_flag}',
            ]
            argv = _build_ros_exec_argv(self.ws_root, launch_args)
            logger.info(f"[MappingManager] Starting simulation mapping_session: {' '.join(launch_args)}")
            try:
                self.mapping_log = open('/tmp/amr_mapping.log', 'w')
                self.active_log_path = '/tmp/amr_mapping.log'
                sub_env = os.environ.copy()
                sub_env['DISPLAY'] = display_env
                sub_env['QT_QPA_PLATFORM'] = 'xcb'
                sub_env['ROS_DOMAIN_ID'] = domain_id
                sub_env['RMW_IMPLEMENTATION'] = rmw_impl
                sub_env['ROS_LOCALHOST_ONLY'] = '1'
                sub_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
                sub_env['GALLIUM_DRIVER'] = 'llvmpipe'
                sub_env['MESA_GL_VERSION_OVERRIDE'] = '4.5'
                self.proc = subprocess.Popen(
                    argv,
                    shell=False,
                    cwd=str(self.ws_root),
                    preexec_fn=os.setsid,
                    stdout=self.mapping_log,
                    stderr=subprocess.STDOUT,
                    env=sub_env
                )
                return {'ok': True}
            except Exception as e:
                self.state = 'ERROR'
                self.error_msg = f"Failed to launch mapping_session: {e}"
                logger.error(f"[MappingManager] {self.error_msg}")
                return {'ok': False, 'status_code': 500, 'error': self.error_msg}

    def _start_hardware_mapping_locked(self, run_explore: bool, use_rviz: bool, auto_start_pi: bool) -> dict:
        """Launch hardware_mapping.launch.py on Domain 7 after ensuring Pi sensors & clock sync."""
        self.stage_text = f"Verifying Pi ({AMR_PI_IP}) sensors for hardware SLAM..."
        ok_sensors, err_msg = _ensure_pi_sensors_ready(
            auto_start_pi=auto_start_pi,
            status_cb=lambda msg: setattr(self, 'stage_text', msg),
        )
        if not ok_sensors:
            self.state = 'ERROR'
            self.error_msg = err_msg
            self.stage_text = err_msg
            return {'ok': False, 'status_code': 503, 'error': err_msg}

        # Clear any remote Pi slam_toolbox / static map->odom TF & sync clock
        pi_remote_mgr.clear_remote_slam_tf(AMR_PI_IP)
        clock_ok = pi_remote_mgr.sync_clock(AMR_PI_IP)
        skew_ms = getattr(pi_remote_mgr, 'last_clock_skew_ms', getattr(pi_remote_mgr, 'clock_skew_ms', None))
        allow_skew = os.environ.get('AMR_ALLOW_CLOCK_SKEW', '0') == '1'
        if not clock_ok and (skew_ms is None or abs(skew_ms) > 500.0) and not allow_skew:
            err_detail = getattr(pi_remote_mgr, 'clock_sync_warning', None) or (
                f"Fatal Pi-to-Laptop clock skew ({skew_ms} ms) > 500 ms against Pi ({AMR_PI_IP}); "
                f"refusing to start SLAM/Nav2 (set AMR_ALLOW_CLOCK_SKEW=1 to override)."
            )
            self.state = 'ERROR'
            self.error_msg = err_detail
            self.stage_text = err_detail
            logger.error(f"[MappingManager] {err_detail}")
            return {'ok': False, 'status_code': 503, 'error': err_detail}

        clock_warn_text: Optional[str] = None
        if not clock_ok or (skew_ms is not None and abs(skew_ms) > 50.0):
            warn_detail = getattr(pi_remote_mgr, 'clock_sync_warning', None) or (
                f"Clock sync failed or residual skew {skew_ms} ms > 50 ms against Pi ({AMR_PI_IP})"
            )
            logger.warning(f"[MappingManager] [WARN] Pi clock sync warning: {warn_detail}")
            clock_warn_text = f"[WARN] {warn_detail}"
            self.stage_text = clock_warn_text
        _terminate_matching_pids(
            re.compile(r"amcl|map_server|lifecycle_manager_localization|static_transform_publisher.*map.*odom"),
            require_ros_or_ws=True,
        )

        _configure_dds_environment('hardware', AMR_PI_IP)
        dds_uri = os.environ.get('CYCLONEDDS_URI', '')
        log_dir = self.ws_root / "logs"
        log_dir.mkdir(parents=True, exist_ok=True)
        ts = time.strftime('%Y%m%d_%H%M%S')
        log_path = log_dir / f"hardware_mapping_{ts}.log"
        self.active_log_path = str(log_path)

        display_env = os.environ.get('DISPLAY', ':0')
        rviz_flag = 'true' if use_rviz else 'false'
        explore_flag = 'true' if run_explore else 'false'
        launch_args = [
            'ros2', 'launch', 'agv_description', 'hardware_mapping.launch.py',
            'use_sim_time:=false',
            f'use_rviz:={rviz_flag}',
            f'run_explore:={explore_flag}',
        ]
        argv = _build_ros_exec_argv(self.ws_root, launch_args)
        logger.info(f"[MappingManager] Starting hardware_mapping: {' '.join(launch_args)}")
        try:
            self.mapping_log = open(log_path, 'w')
            sub_env = os.environ.copy()
            sub_env.pop('ROS_LOCALHOST_ONLY', None)
            sub_env['ROS_DOMAIN_ID'] = '7'
            sub_env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
            if dds_uri:
                sub_env['CYCLONEDDS_URI'] = dds_uri
            if _is_local_pi(AMR_PI_IP):
                sub_env.pop('LIBGL_ALWAYS_SOFTWARE', None)
                sub_env.pop('GALLIUM_DRIVER', None)
            if use_rviz:
                sub_env['DISPLAY'] = display_env
                sub_env['QT_QPA_PLATFORM'] = 'xcb'
                if not _is_local_pi(AMR_PI_IP) and Path('/etc/wsl.conf').exists():
                    sub_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
                    sub_env['GALLIUM_DRIVER'] = 'llvmpipe'
            self.proc = subprocess.Popen(
                argv,
                shell=False,
                cwd=str(self.ws_root),
                preexec_fn=os.setsid,
                stdout=self.mapping_log,
                stderr=subprocess.STDOUT,
                env=sub_env,
            )
            time.sleep(1.2)
            if self.proc.poll() is not None:
                tail = SystemLaunchManager._tail_log(str(log_path))
                self.state = 'ERROR'
                self.error_msg = f"hardware_mapping.launch.py exited early: {tail}"
                self.stage_text = self.error_msg
                return {'ok': False, 'status_code': 500, 'error': self.error_msg}

            base_stage = (
                "Hardware SLAM + speed-capped Auto-Explore active"
                if run_explore
                else "Hardware SLAM Toolbox active (drive slowly via Teleop)"
            )
            self.stage_text = f"{clock_warn_text} | {base_stage}" if clock_warn_text else base_stage
            return {'ok': True}
        except Exception as e:
            self.state = 'ERROR'
            self.error_msg = f"Failed to launch hardware_mapping: {e}"
            self.stage_text = self.error_msg
            return {'ok': False, 'status_code': 500, 'error': self.error_msg}

    def start_auto_explore(self, ros_node=None) -> dict:
        """Dynamically activate explore_lite (and speed-capped HW Nav2 stack if in hardware mode)."""
        if ros_node and (ros_node._estop_latched or ros_node.nav_state == 'ESTOP'):
            return {'ok': False, 'status_code': 409, 'error': 'E-STOP active. Clear E-STOP before starting exploration.'}

        with self.lock:
            if self.state != 'MAPPING':
                return {'ok': False, 'status_code': 409, 'error': 'Start SLAM mapping before activating Auto-Explore.'}

            self._poll_explore_proc_locked()
            self.error_msg = None
            self.run_explore = True
            self.explore_paused = False
            is_running = self.explore_proc is not None and self.explore_proc.poll() is None
            if not is_running:
                try:
                    res = subprocess.run(['pgrep', '-f', '[e]xplore_node'], stdout=subprocess.PIPE)
                    if res.returncode == 0 and res.stdout.strip():
                        is_running = True
                except Exception:
                    pass

            if is_running:
                if ros_node:
                    ros_node.publish_explore_resume(True)
                return {'ok': True}

            if AMR_MODE == 'hardware':
                _configure_dds_environment('hardware', AMR_PI_IP)
                dds_uri = os.environ.get('CYCLONEDDS_URI', '')
                log_dir = self.ws_root / "logs"
                log_dir.mkdir(parents=True, exist_ok=True)
                hw_exp_log = log_dir / f"hardware_explore_{time.strftime('%Y%m%d_%H%M%S')}.log"
                launch_args = [
                    'ros2', 'launch', 'agv_description', 'hardware_mapping.launch.py',
                    'launch_slam:=false', 'use_rviz:=false', 'run_explore:=true', 'use_sim_time:=false',
                ]
                argv = _build_ros_exec_argv(self.ws_root, launch_args)
                try:
                    self.explore_log = open(hw_exp_log, 'a')
                    sub_env = os.environ.copy()
                    sub_env.pop('ROS_LOCALHOST_ONLY', None)
                    sub_env['ROS_DOMAIN_ID'] = '7'
                    sub_env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
                    if dds_uri:
                        sub_env['CYCLONEDDS_URI'] = dds_uri
                    self.explore_proc = subprocess.Popen(
                        argv,
                        shell=False,
                        cwd=str(self.ws_root),
                        preexec_fn=os.setsid,
                        stdout=self.explore_log,
                        stderr=subprocess.STDOUT,
                        env=sub_env,
                    )
                    logger.info("[MappingManager] Dynamically launched speed-capped HW Nav2 + Collision Monitor + explore_lite!")
                    return {'ok': True}
                except Exception as e:
                    self.run_explore = False
                    logger.error(f"[MappingManager] Failed to launch HW explore stack: {e}")
                    return {'ok': False, 'status_code': 500, 'error': str(e)}

            domain_id = os.environ.get('ROS_DOMAIN_ID', '7')
            rmw_impl = os.environ.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
            params_file = str(self.ws_root / "src" / "agv_description" / "config" / "nav2_params_explore.yaml")
            launch_args = [
                'ros2', 'run', 'explore_lite', 'explore', '--ros-args',
                '-r', '__node:=explore_node',
                '--params-file', params_file,
                '-p', 'use_sim_time:=true',
            ]
            argv = _build_ros_exec_argv(self.ws_root, launch_args)
            try:
                self.explore_log = open('/tmp/amr_explore.log', 'a')
                sub_env = os.environ.copy()
                sub_env['ROS_DOMAIN_ID'] = domain_id
                sub_env['RMW_IMPLEMENTATION'] = rmw_impl
                sub_env['ROS_LOCALHOST_ONLY'] = '1'
                self.explore_proc = subprocess.Popen(
                    argv,
                    shell=False,
                    cwd=str(self.ws_root),
                    preexec_fn=os.setsid,
                    stdout=self.explore_log,
                    stderr=subprocess.STDOUT,
                    env=sub_env,
                )
                logger.info("[MappingManager] Spawning explore_node dynamically...")
                return {'ok': True}
            except Exception as e:
                logger.error(f"[MappingManager] Failed to spawn explore_node: {e}")
                return {'ok': False, 'status_code': 500, 'error': str(e)}

    def pause_auto_explore(self, ros_node=None) -> bool:
        """Pause exploration without killing the node, allowing manual driving."""
        with self.lock:
            self.run_explore = False
            self.explore_paused = True
            if ros_node:
                ros_node.publish_explore_resume(False)
            return True

    def resume_auto_explore(self, ros_node=None) -> dict:
        """Resume exploration."""
        if ros_node and (ros_node._estop_latched or ros_node.nav_state == 'ESTOP'):
            return {'ok': False, 'status_code': 409, 'error': 'E-STOP active. Clear E-STOP before resuming exploration.'}
        with self.lock:
            self.run_explore = True
            self.explore_paused = False
            if ros_node:
                ros_node.publish_explore_resume(True)
            return {'ok': True}

    def stop_auto_explore(self, ros_node=None) -> dict:
        """Stop autonomous exploration subprocess without killing SLAM mapping."""
        with self.lock:
            proc = self.explore_proc
            log_f = self.explore_log
            self.explore_proc = None
            self.explore_log = None
            self.run_explore = False
            self.explore_paused = False

        self._terminate_proc_group(proc)
        if log_f:
            try:
                log_f.close()
            except Exception:
                pass

        n = ros_node if ros_node is not None else globals().get('node')
        if n is not None:
            try:
                if hasattr(n, 'explore_resume_pub') and n.explore_resume_pub is not None:
                    b = Bool()
                    b.data = False
                    n.explore_resume_pub.publish(b)
            except Exception:
                pass
            try:
                if hasattr(n, 'cancel_nav2_goal'):
                    n.cancel_nav2_goal()
            except Exception:
                pass
            try:
                n.is_exploring = False
                n.is_explore_paused = False
                n.explore_raw_status = 'idle'
                n.explore_status_label = 'Not started'
                n.frontiers = []
                n.frontiers_count = 0
            except Exception:
                pass
            try:
                if hasattr(n, 'publish_cmd_vel'):
                    n.publish_cmd_vel(0.0, 0.0)
                elif hasattr(n, 'cmd_pub') and n.cmd_pub is not None:
                    n.cmd_pub.publish(Twist())
            except Exception:
                pass
        logger.info("[MappingManager] Stopped auto-explore cleanly while preserving SLAM mapping.")
        return {'ok': True}

    def stop(self, stop_pi: Optional[bool] = None) -> dict:
        with self.lock:
            self.state = 'STOPPED'
            self.stop_time = time.time()
            self.run_explore = False
            self.explore_paused = False
            should_stop_pi = (
                AMR_MODE == 'hardware'
                and (stop_pi if stop_pi is not None else self._stop_pi_on_stop)
            )
            self._stop_pi_on_stop = False

        self._cleanup_processes()
        if 'node' in globals() and globals()['node'] is not None:
            try:
                globals()['node'].publish_cmd_vel(0.0, 0.0)
            except Exception:
                pass
        pi_stopped = False
        if should_stop_pi and 'pi_remote_mgr' in globals():
            pi_res = pi_remote_mgr.stop_hardware(AMR_PI_IP)
            pi_stopped = bool(pi_res and pi_res.get('ok'))
        logger.info("[MappingManager] Mapping session stopped cleanly.")
        return {'ok': True, 'pi_stopped': pi_stopped}

    def redo(self, stop_pi: Optional[bool] = None) -> dict:
        with self.lock:
            self.run_explore = False
            self.explore_paused = False
            should_stop_pi = (
                AMR_MODE == 'hardware'
                and (stop_pi if stop_pi is not None else self._stop_pi_on_stop)
            )
            self._stop_pi_on_stop = False

        self._cleanup_processes()
        if should_stop_pi and 'pi_remote_mgr' in globals():
            pi_remote_mgr.stop_hardware(AMR_PI_IP)

        with self.lock:
            self.state = 'READY'
            self.start_time = None
            self.stop_time = None
            self.is_saved = False
            self.saved_map_name = None
            self.saved_paths = {}
            self.verification_report = None
            self.last_extracted_graph = None
            self.error_msg = None
            self.stage_text = None
        if 'node' in globals() and globals()['node'] is not None:
            try:
                globals()['node'].reset_simulation_state()
            except Exception:
                pass
        logger.info("[MappingManager] Mapping session reset (redo).")
        return {'ok': True}

    def save_map(self, map_name: str, ros_node=None) -> dict:
        """Save active SLAM map to the active mode's map dir with unknown-safe speckle filtering."""
        with self.lock:
            is_ext = self.is_external_mapping_running()
            if self.state not in ('MAPPING', 'STOPPED', 'SAVED') and not is_ext:
                return {
                    'ok': False,
                    'error': 'No active or stopped SLAM mapping session. Start mapping before saving.'
                }
            if not ros_node:
                return {'ok': False, 'error': 'ROS node not ready.'}

            with ros_node._map_lock:
                if not ros_node._has_live_map or ros_node._last_raw_occupancy is None:
                    return {
                        'ok': False,
                        'error': 'No active SLAM map data available to save. Run mapping before saving.'
                    }
                w = ros_node._live_map_width
                h = ros_node._live_map_height
                res = float(ros_node._live_map_resolution)
                ox = float(ros_node._live_map_origin_x)
                oy = float(ros_node._live_map_origin_y)
                raw_copy = ros_node._last_raw_occupancy.copy()

            raw_name = (map_name or self.map_name or _default_mapping_name_for_mode(AMR_MODE)).strip()
            try:
                clean_name = validate_identifier(raw_name, "map_name")
            except ValueError as ve:
                return {'ok': False, 'status_code': 400, 'error': str(ve)}

            category = 'hardware' if AMR_MODE == 'hardware' else 'simulation'
            maps_dir = _mode_map_dir()
            yaml_path = _target_in_map_dir(maps_dir, f"{clean_name}.yaml")
            pgm_path = _target_in_map_dir(maps_dir, f"{clean_name}.pgm")
            png_path = _target_in_map_dir(maps_dir, f"{clean_name}.png")
            yaml_path.parent.mkdir(parents=True, exist_ok=True)
            pgm_path.parent.mkdir(parents=True, exist_ok=True)
            png_path.parent.mkdir(parents=True, exist_ok=True)

            # Apply unknown-safe <4-cell speckle filtering in hardware mode (matches save_hardware_map.sh)
            raw = _filter_occupancy_speckles(raw_copy) if AMR_MODE == 'hardware' else raw_copy

            # 1. Generate PGM data (ROS standard trinary values: free=254, occupied=0, unknown=205)
            pgm_arr = np.full((h, w), 205, dtype=np.uint8)
            pgm_arr[raw == 0] = 254
            pgm_arr[raw > 50] = 0
            pgm_flipped = np.flipud(pgm_arr)
            Image.fromarray(pgm_flipped, mode='L').save(str(pgm_path))

            # 2. Write YAML specification (matching Nav2 / map_server & save_hardware_map.sh)
            image_ref = f"../pgm/{clean_name}.pgm" if yaml_path.parent.name == "yaml" else f"{clean_name}.pgm"
            yaml_content = (
                f"image: {image_ref}\n"
                f"mode: trinary\n"
                f"resolution: {res:.4f}\n"
                f"origin: [{ox:.6f}, {oy:.6f}, 0]\n"
                f"negate: 0\n"
                f"occupied_thresh: 0.65\n"
                f"free_thresh: 0.25\n"
            )
            with open(yaml_path, 'w', encoding='utf-8') as f:
                f.write(yaml_content)

            # 3. Write Clean Dark Preview PNG for browser dashboard
            png_arr = np.zeros((h, w, 3), dtype=np.uint8)
            png_arr[raw == -1] = [26, 32, 46]     # unknown slate
            png_arr[raw == 0]  = [12, 16, 28]     # free space
            png_arr[raw > 50]  = [0, 212, 255]    # wall / occupied cyan
            Image.fromarray(np.flipud(png_arr)).save(str(png_path))

            # 4. On-disk Verification
            yaml_ok = yaml_path.is_file() and yaml_path.stat().st_size > 0
            pgm_ok = pgm_path.is_file() and pgm_path.stat().st_size > 0
            if not (yaml_ok and pgm_ok):
                return {
                    'ok': False,
                    'error': f"Failed to verify saved files on disk: yaml_ok={yaml_ok}, pgm_ok={pgm_ok}"
                }

            pi_synced = None
            pi_sync_error = None
            if AMR_MODE == 'hardware' and 'pi_remote_mgr' in globals():
                sync_res = pi_remote_mgr.sync_maps_to_pi([yaml_path, pgm_path, png_path], AMR_PI_IP)
                pi_synced = bool(sync_res.get('ok'))
                if not pi_synced:
                    pi_sync_error = sync_res.get('error')

            total_cells = w * h
            free_cells = int(np.sum(raw == 0))
            occupied_cells = int(np.sum(raw > 50))
            unknown_cells = int(np.sum(raw == -1))
            free_area = round(free_cells * (res ** 2), 2)
            occupied_area = round(occupied_cells * (res ** 2), 2)
            coverage_pct = round(((free_cells + occupied_cells) / max(1, total_cells)) * 100, 1)

            self.is_saved = True
            self.saved_map_name = clean_name
            self.map_name = clean_name
            self.saved_paths = {
                'yaml': str(yaml_path.relative_to(self.ws_root)),
                'pgm': str(pgm_path.relative_to(self.ws_root)),
                'png': str(png_path.relative_to(self.ws_root)),
            }
            self.state = 'SAVED'

            report = {
                'verified': True,
                'map_name': clean_name,
                'category': category,
                'status': 'VERIFIED & SAVED',
                'pi_synced': pi_synced,
                'pi_sync_error': pi_sync_error,
                'files': {
                    'yaml': self.saved_paths['yaml'],
                    'pgm': self.saved_paths['pgm'],
                    'png': self.saved_paths['png'],
                    'yaml_size_bytes': yaml_path.stat().st_size,
                    'pgm_size_bytes': pgm_path.stat().st_size,
                },
                'metrics': {
                    'width_px': w,
                    'height_px': h,
                    'resolution': res,
                    'origin': [ox, oy, 0.0],
                    'real_width_m': round(w * res, 2),
                    'real_height_m': round(h * res, 2),
                    'free_area_sqm': free_area,
                    'occupied_area_sqm': occupied_area,
                    'coverage_pct': coverage_pct,
                    'free_cells': free_cells,
                    'occupied_cells': occupied_cells,
                    'unknown_cells': unknown_cells,
                    'quality_grade': 'EXCELLENT' if free_cells > 200 and occupied_cells > 30 else 'GOOD',
                }
            }
            self.verification_report = report
            return {'ok': True, 'report': report}

    def get_status(self, has_map_data: bool = False, map_info: Optional[dict] = None, ros_node=None) -> dict:
        with self.lock:
            self._poll_explore_proc_locked()
            if self.state == 'MAPPING' and self.proc and self.proc.poll() is not None:
                log_p = self.active_log_path or '/tmp/amr_mapping.log'
                tail = SystemLaunchManager._tail_log(log_p)
                self.state = 'ERROR'
                self.error_msg = f"Mapping process exited unexpectedly: {tail}"

            external_running = (self.proc is None) and self.is_external_mapping_running()

            elapsed = 0.0
            if self.state == 'MAPPING' and self.start_time:
                elapsed = time.time() - self.start_time
            elif (self.state in ('STOPPED', 'SAVED')) and self.start_time and self.stop_time:
                elapsed = self.stop_time - self.start_time

            mins = int(elapsed // 60)
            secs = int(elapsed % 60)
            elapsed_str = f"{mins:02d}:{secs:02d}"

            if external_running:
                map_status_text = "External hardware SLAM session active (terminal launch detected)."
            elif self.state == 'ERROR' and self.error_msg:
                map_status_text = self.error_msg
            elif has_map_data and self.state == 'MAPPING':
                map_status_text = "Receiving map data... (SLAM Toolbox active)"
            elif self.state == 'MAPPING':
                map_status_text = self.stage_text or "Mapping in progress... Initializing SLAM Toolbox..."
            elif self.state == 'SAVED':
                map_status_text = f"Map '{self.saved_map_name or self.map_name}' verified and saved to disk."
            elif self.state == 'STOPPED':
                map_status_text = "Mapping stopped. Inspect map and verify before saving."
            else:
                map_status_text = "Ready to start mapping"

            is_paused = bool(getattr(self, 'explore_paused', False) or (ros_node.is_explore_paused if ros_node else False))
            exp_info = {
                'active': getattr(self, 'run_explore', False),
                'raw_status': ros_node.explore_raw_status if ros_node else 'idle',
                'status_label': ros_node.explore_status_label if ros_node else ('Exploration paused' if is_paused else 'Not started'),
                'is_paused': is_paused,
                'is_exploring': ros_node.is_exploring if ros_node else False,
                'frontiers_count': ros_node.frontiers_count if ros_node else 0,
                'frontiers': ros_node.frontiers if ros_node else [],
            }

            return {
                'mode': AMR_MODE,
                'state': self.state,
                'external_running': external_running,
                'error': self.error_msg,
                'stage_text': self.stage_text,
                'map_name': self.map_name,
                'world': getattr(self, 'target_world', 'hospital.world'),
                'run_explore': getattr(self, 'run_explore', False),
                'explore_paused': is_paused,
                'elapsed_sec': round(elapsed, 1),
                'elapsed_str': elapsed_str,
                'has_map_data': has_map_data,
                'map_status_text': map_status_text,
                'map_info': map_info or {},
                'exploration': exp_info,
                'is_saved': getattr(self, 'is_saved', False),
                'saved_map_name': getattr(self, 'saved_map_name', None),
                'saved_paths': getattr(self, 'saved_paths', {}),
                'verification_report': getattr(self, 'verification_report', None),
                'last_extracted_graph': getattr(self, 'last_extracted_graph', None),
            }


mapping_mgr = MappingManager(_WORKSPACE_ROOT)


class PiRemoteManager:
    """Optional passwordless-SSH controller for Raspberry Pi ./start_hardware.sh bringup."""

    _PROC_PGREP_PATTERN = (
        r"[h]ardware_bringup\.launch\.py|"
        r"[a]mr_hardware_drive_node|"
        r"[a]mr_imu_node|"
        r"[a]mr_lidar_node"
    )
    _STOP_PGREP_PATTERN = (
        r"[h]ardware_bringup\.launch\.py|"
        r"[a]mr_hardware_drive_node|"
        r"[a]mr_imu_node|"
        r"[a]mr_lidar_node|"
        r"[e]kf_node|"
        r"[r]obot_state_publisher"
    )

    def __init__(self, pi_user: str = AMR_PI_USER, pi_dir: Optional[str] = None):
        self.pi_user = pi_user
        self._pi_dir_explicit = (pi_dir is not None) or bool(os.environ.get("AMR_PI_DIR", "").strip())
        self._pi_dir_probed_ips: set = set()
        self.pi_dir = (pi_dir if pi_dir is not None else AMR_PI_DIR).strip() or "~/AMR"
        self.lock = threading.Lock()
        self.state = 'STOPPED'  # 'STOPPED' | 'STARTING' | 'RUNNING' | 'STOPPING' | 'ERROR'
        self.ssh_ready = False
        self.reachable = False
        self.remote_running = False
        self.managed_pid: Optional[int] = None
        self.pids: List[str] = []
        self.last_error: Optional[str] = None
        self.last_check_time: float = 0.0
        self.start_time: Optional[float] = None
        self.clock_synced: Optional[bool] = None
        self.clock_sync_at: Optional[float] = None
        self.clock_skew_ms: Optional[float] = None
        self.last_clock_skew_ms: Optional[float] = None
        self.clock_sync_warning: Optional[str] = None
        self._refresh_inflight = False
        self._local_proc: Optional[subprocess.Popen] = None
        self._local_log = None

    @staticmethod
    def _is_local_pi(pi_ip: Optional[str]) -> bool:
        return _is_local_pi(pi_ip)

    def _remote_dir_expr(self) -> str:
        raw = self.pi_dir.strip()
        if raw == "~":
            return "$HOME"
        if raw.startswith("~/"):
            return f"$HOME/{shlex.quote(raw[2:])}"
        return shlex.quote(raw)

    def _run_ssh(self, pi_ip: str, remote_cmd: str, timeout: float = 5.0) -> subprocess.CompletedProcess:
        safe_ip = validate_pi_ip(pi_ip)
        cmd = [
            'ssh',
            '-o', 'BatchMode=yes',
            '-o', 'ConnectTimeout=3',
            '-o', 'StrictHostKeyChecking=accept-new',
            f'{self.pi_user}@{safe_ip}',
            remote_cmd,
        ]
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)

    @staticmethod
    def _classify_ssh_error(stderr: str, returncode: int) -> str:
        msg = (stderr or '').strip()
        low = msg.lower()
        if 'permission denied' in low or 'publickey' in low:
            return (
                f"Passwordless SSH key auth failed for {AMR_PI_USER}@{AMR_PI_IP}. "
                f"Run ssh-copy-id {AMR_PI_USER}@{AMR_PI_IP} first."
            )
        if 'timed out' in low or 'no route to host' in low or 'network is unreachable' in low:
            return f"Raspberry Pi ({AMR_PI_IP}) is unreachable on the network."
        if 'connection refused' in low:
            return f"SSH port refused on Raspberry Pi ({AMR_PI_IP})."
        return msg or f"SSH command failed (exit code {returncode})."

    def check_status(self, pi_ip: Optional[str] = None, force: bool = False) -> dict:
        target_ip = (pi_ip or AMR_PI_IP).strip()
        now = time.time()
        with self.lock:
            if not force and (now - self.last_check_time) < 3.5:
                return self._snapshot_locked(target_ip)

        if self._is_local_pi(target_ip):
            pid_file = _WORKSPACE_ROOT / "logs" / "pi_hardware.pid"
            managed_pid: Optional[int] = None
            if pid_file.is_file():
                try:
                    mp_val = int(pid_file.read_text(encoding="utf-8").strip())
                    os.kill(mp_val, 0)
                    managed_pid = mp_val
                except Exception:
                    managed_pid = None
            pids: List[str] = [
                str(p) for p in _find_matching_proc_pids(
                    re.compile(r"hardware_bringup\.launch\.py|amr_hardware_drive_node|amr_imu_node|amr_lidar_node"),
                    require_ros_or_ws=False,
                )
            ]
            script_ok = (
                os.access(_WORKSPACE_ROOT / "scripts" / "hardware" / "start_hardware.sh", os.X_OK)
                or os.access(_WORKSPACE_ROOT / "start_hardware.sh", os.X_OK)
            )
            with self.lock:
                self.last_check_time = time.time()
                self.reachable = True
                self.ssh_ready = True
                self.pids = pids
                self.managed_pid = managed_pid
                self.remote_running = bool(pids or managed_pid)
                if not script_ok:
                    self.last_error = f"start_hardware.sh not found or not executable in {_WORKSPACE_ROOT}/scripts/hardware."
                elif self.last_error and ('ssh' in self.last_error.lower() or 'start_hardware.sh' in self.last_error.lower()):
                    self.last_error = None
                if self.remote_running:
                    if self.state != 'STARTING':
                        self.state = 'RUNNING'
                elif self.state in ('RUNNING', 'STOPPING'):
                    self.state = 'STOPPED'
                    self.start_time = None
                return self._snapshot_locked(target_ip)

        if not self._pi_dir_explicit:
            dir_detect_snippet = (
                'if [ -d "$HOME/AMR/AMR-main/src" ] || [ -f "$HOME/AMR/AMR-main/scripts/hardware/start_hardware.sh" ]; then '
                '  PI_DIR="$HOME/AMR/AMR-main"; PI_DIR_NAME="~/AMR/AMR-main"; '
                'elif [ -d "$HOME/AMR/src" ] || [ -f "$HOME/AMR/scripts/hardware/start_hardware.sh" ]; then '
                '  PI_DIR="$HOME/AMR"; PI_DIR_NAME="~/AMR"; '
                'else '
                '  PI_DIR="$HOME/AMR"; PI_DIR_NAME="~/AMR"; '
                'fi; '
            )
        else:
            dir_expr = self._remote_dir_expr()
            dir_detect_snippet = f'PI_DIR={dir_expr}; PI_DIR_NAME={shlex.quote(self.pi_dir)}; '

        probe_script = (
            dir_detect_snippet
            + f'PID_FILE="$PI_DIR/logs/pi_hardware.pid"; '
            f'MANAGED=""; '
            f'if [ -f "$PID_FILE" ]; then '
            f'  MP=$(cat "$PID_FILE" 2>/dev/null || true); '
            f'  if [ -n "$MP" ] && kill -0 "$MP" 2>/dev/null; then MANAGED="$MP"; fi; '
            f'fi; '
            f'PIDS=$(pgrep -f {shlex.quote(self._PROC_PGREP_PATTERN)} 2>/dev/null | tr "\\n" "," || true); '
            f'SCRIPT_OK=0; ([ -x "$PI_DIR/scripts/hardware/start_hardware.sh" ] || [ -x "$PI_DIR/start_hardware.sh" ]) && SCRIPT_OK=1; '
            f'echo "SSH_OK=1|PI_DIR_NAME=$PI_DIR_NAME|SCRIPT_OK=$SCRIPT_OK|MANAGED=$MANAGED|PIDS=$PIDS"'
        )
        try:
            res = self._run_ssh(target_ip, probe_script, timeout=4.5)
        except subprocess.TimeoutExpired:
            with self.lock:
                self.reachable = False
                self.ssh_ready = False
                self.remote_running = False
                self.pids = []
                self.managed_pid = None
                self.last_check_time = time.time()
                self.last_error = f"SSH connection to {self.pi_user}@{target_ip} timed out."
                return self._snapshot_locked(target_ip)
        except Exception as e:
            with self.lock:
                self.reachable = False
                self.ssh_ready = False
                self.remote_running = False
                self.last_check_time = time.time()
                self.last_error = f"SSH check error: {e}"
                return self._snapshot_locked(target_ip)

        with self.lock:
            self.last_check_time = time.time()
            if res.returncode != 0:
                err = self._classify_ssh_error(res.stderr, res.returncode)
                self.reachable = 'timed out' not in err.lower() and 'unreachable' not in err.lower()
                self.ssh_ready = False
                self.remote_running = False
                self.pids = []
                self.managed_pid = None
                self.last_error = err
                return self._snapshot_locked(target_ip)

            self.reachable = True
            self.ssh_ready = True
            line = (res.stdout or '').strip().splitlines()[-1] if (res.stdout or '').strip() else ''
            parsed: Dict[str, str] = {}
            for part in line.split('|'):
                if '=' in part:
                    k, v = part.split('=', 1)
                    parsed[k.strip()] = v.strip()

            detected_dir = parsed.get('PI_DIR_NAME', '').strip()
            if not self._pi_dir_explicit and detected_dir:
                self.pi_dir = detected_dir
                self._pi_dir_probed_ips.add(target_ip)

            pids = [p for p in parsed.get('PIDS', '').split(',') if p.strip().isdigit()]
            mp_str = parsed.get('MANAGED', '')
            self.pids = pids
            self.managed_pid = int(mp_str) if mp_str.isdigit() else None
            self.remote_running = bool(pids or self.managed_pid)
            if parsed.get('SCRIPT_OK') == '0':
                self.last_error = f"start_hardware.sh not found or not executable in {self.pi_dir}/scripts/hardware (or {self.pi_dir}) on {target_ip}."
            elif self.last_error and 'ssh' in self.last_error.lower():
                self.last_error = None

            if self.remote_running:
                if self.state != 'STARTING':
                    self.state = 'RUNNING'
            elif self.state in ('RUNNING', 'STOPPING'):
                self.state = 'STOPPED'
                self.start_time = None

            return self._snapshot_locked(target_ip)

    def _snapshot_locked(self, pi_ip: Optional[str] = None, sensors_ready: bool = False) -> dict:
        eff_state = self.state
        if sensors_ready and eff_state != 'STOPPING':
            eff_state = 'RUNNING'
        skew_val = self.last_clock_skew_ms if self.last_clock_skew_ms is not None else self.clock_skew_ms
        return {
            'ok': True,
            'pi_ip': (pi_ip or AMR_PI_IP).strip(),
            'pi_user': self.pi_user,
            'pi_dir': self.pi_dir,
            'reachable': self.reachable,
            'ssh_ready': self.ssh_ready,
            'remote_running': self.remote_running,
            'managed_pid': self.managed_pid,
            'pids': list(self.pids),
            'state': eff_state,
            'last_error': self.last_error,
            'clock_synced': self.clock_synced,
            'clock_sync_at': round(self.clock_sync_at, 2) if self.clock_sync_at else None,
            'clock_skew_ms': round(skew_val, 2) if skew_val is not None else None,
            'clock_sync_warning': self.clock_sync_warning,
            'checked_at': round(self.last_check_time, 2) if self.last_check_time else None,
        }

    def get_cached_status(self, sensors_ready: bool = False) -> dict:
        need_bg = False
        with self.lock:
            snap = self._snapshot_locked(AMR_PI_IP, sensors_ready=sensors_ready)
            if AMR_MODE == 'hardware' and not self._refresh_inflight and (time.time() - self.last_check_time) > 5.0:
                self._refresh_inflight = True
                need_bg = True

        if need_bg:
            def _bg():
                try:
                    self.check_status(AMR_PI_IP, force=True)
                finally:
                    with self.lock:
                        self._refresh_inflight = False
            threading.Thread(target=_bg, daemon=True).start()
        return snap

    def _measure_clock_offset_ms(self, pi_ip: str) -> Optional[Tuple[float, float]]:
        """Measure (pi_minus_laptop_ms, rtt_ms) via SSH round-trip midpoint."""
        try:
            t0 = time.time()
            res = self._run_ssh(
                pi_ip,
                "python3 -c 'import time; print(f\"{time.time():.6f}\")' 2>/dev/null || date +%s.%N",
                timeout=3.5,
            )
            t1 = time.time()
            if res.returncode != 0:
                return None
            lines = [ln.strip() for ln in (res.stdout or '').splitlines() if ln.strip()]
            if not lines:
                return None
            pi_epoch = float(lines[-1])
            rtt_s = max(0.0, t1 - t0)
            laptop_mid = t0 + 0.5 * rtt_s
            skew_ms = (pi_epoch - laptop_mid) * 1000.0
            return (skew_ms, rtt_s * 1000.0)
        except Exception:
            return None

    def sync_clock(self, pi_ip: Optional[str] = None, max_skew_ms: float = 50.0, max_attempts: int = 3) -> bool:
        target_ip = (pi_ip or AMR_PI_IP).strip()
        if self._is_local_pi(target_ip):
            with self.lock:
                self.clock_synced = True
                self.clock_skew_ms = 0.0
                self.last_clock_skew_ms = 0.0
                self.clock_sync_warning = None
                self.clock_sync_at = time.time()
            return True
        try:
            attempts = max(1, int(max_attempts))
            best_skew: Optional[float] = None
            best_set_ok = False
            ok = False

            for attempt in range(attempts):
                pre = self._measure_clock_offset_ms(target_ip)
                half_rtt_s = (pre[1] / 2000.0) if pre is not None else 0.0
                epoch_str = f"{time.time() + half_rtt_s:.6f}"
                res = self._run_ssh(target_ip, f"sudo -n date -u -s '@{epoch_str}'", timeout=3.5)
                set_ok = (res.returncode == 0)
                if not set_ok:
                    chrony_res = self._run_ssh(
                        target_ip,
                        "command -v chronyc >/dev/null 2>&1 && (chronyc -a makestep || sudo -n chronyc -a makestep)",
                        timeout=4.0,
                    )
                    if chrony_res.returncode == 0:
                        set_ok = True

                post = self._measure_clock_offset_ms(target_ip)
                measured_skew = post[0] if post is not None else (0.0 if set_ok else (pre[0] if pre is not None else None))
                if measured_skew is not None and (best_skew is None or abs(measured_skew) < abs(best_skew)):
                    best_skew = measured_skew
                    best_set_ok = set_ok
                elif best_skew is None and set_ok:
                    best_set_ok = True

                if measured_skew is not None and abs(measured_skew) <= max_skew_ms:
                    best_skew = measured_skew
                    best_set_ok = set_ok
                    ok = True
                    break

                if attempt < attempts - 1:
                    is_unmocked = (
                        getattr(self._run_ssh, '__func__', None) is PiRemoteManager._run_ssh
                        and getattr(self._measure_clock_offset_ms, '__func__', None) is PiRemoteManager._measure_clock_offset_ms
                    )
                    if is_unmocked:
                        time.sleep(0.15)

            if not ok:
                ok = (abs(best_skew) <= max_skew_ms) if best_skew is not None else best_set_ok

            warn_msg: Optional[str] = None
            if not ok and best_skew is not None and abs(best_skew) > max_skew_ms:
                warn_msg = (
                    f"Pi-to-Laptop clock skew {best_skew:+.1f} ms exceeds {max_skew_ms:.0f} ms "
                    f"(set_ok={best_set_ok}); AMCL/TF scan drops possible. "
                    f"On Pi run: sudo date -u -s '@{time.time():.3f}' (WSL2 host: sudo hwclock -s)."
                )
                logger.warning(f"[PiRemoteManager] {warn_msg}")
            elif not ok:
                warn_msg = (
                    f"Unable to measure or sync clock with Pi ({target_ip}); "
                    f"ensure SSH/passwordless sudo or NTP/chrony is active."
                )
                logger.warning(f"[PiRemoteManager] {warn_msg}")

            with self.lock:
                self.clock_synced = ok
                self.clock_skew_ms = best_skew
                self.last_clock_skew_ms = best_skew
                self.clock_sync_warning = warn_msg
                if ok:
                    self.clock_sync_at = time.time()
            return ok
        except Exception:
            with self.lock:
                self.clock_synced = False
                self.clock_skew_ms = None
                self.last_clock_skew_ms = None
                self.clock_sync_warning = f"Clock sync exception against {target_ip}"
            return False

    def clear_remote_slam_tf(self, pi_ip: Optional[str] = None) -> bool:
        """Stop any remote Pi slam_toolbox / static map->odom publisher so laptop SLAM owns map->odom."""
        target_ip = (pi_ip or AMR_PI_IP).strip()
        try:
            if self._is_local_pi(target_ip):
                _terminate_matching_pids(
                    re.compile(r"slam_toolbox|async_slam_toolbox_node|static_transform_publisher.*map.*odom"),
                    require_ros_or_ws=True,
                    grace_int_sec=0.6,
                    grace_term_sec=0.4,
                )
                return True
            cmd = "pkill -INT -f '[s]lam_toolbox|[a]sync_slam_toolbox_node|[s]tatic_transform_publisher.*map.*odom' 2>/dev/null || true"
            res = self._run_ssh(target_ip, cmd, timeout=4.0)
            return res.returncode == 0
        except Exception:
            return False

    def sync_maps_to_pi(self, file_paths: List[Path], pi_ip: Optional[str] = None) -> dict:
        """Copy saved map/graph/place artifacts to amr@<PI_IP>:~/AMR/maps/{yaml,pgm,png,json}/ via SSH/SCP (or locally)."""
        try:
            target_ip = validate_pi_ip(pi_ip or AMR_PI_IP)
        except ValueError as ve:
            return {'ok': False, 'error': str(ve)}
        existing = [Path(p) for p in file_paths if p and Path(p).is_file()]
        if not existing:
            return {'ok': True, 'count': 0}

        if self._is_local_pi(target_ip):
            try:
                copied = 0
                for p in existing:
                    sub = p.parent.name if p.parent.name in ('yaml', 'pgm', 'png', 'json') else _FORMAT_SUBDIRS.get(p.suffix.lower(), '')
                    dest_dir = (_HW_MAPS_DIR / sub) if sub else _HW_MAPS_DIR
                    dest_dir.mkdir(parents=True, exist_ok=True)
                    dest_file = dest_dir / p.name
                    if p.resolve() != dest_file.resolve():
                        shutil.copy2(p, dest_file)
                    copied += 1
                return {'ok': True, 'count': copied, 'local': True}
            except Exception as e:
                return {'ok': False, 'error': str(e)}

        grouped: Dict[str, List[str]] = {}
        for p in existing:
            sub = p.parent.name if p.parent.name in ('yaml', 'pgm', 'png', 'json') else _FORMAT_SUBDIRS.get(p.suffix.lower(), '')
            grouped.setdefault(sub, []).append(str(p))

        dir_expr = self._remote_dir_expr()
        try:
            mkdir_targets = ' '.join(
                f'{dir_expr}/maps/{sub}' if sub else f'{dir_expr}/maps'
                for sub in grouped.keys()
            )
            mk = self._run_ssh(target_ip, f'mkdir -p {mkdir_targets}', timeout=4.0)
            if mk.returncode != 0:
                return {'ok': False, 'error': self._classify_ssh_error(mk.stderr, mk.returncode)}
            pi_maps_base = self.pi_dir.strip().rstrip('/') + '/maps'
            for sub, paths in grouped.items():
                dest_dir = f'{pi_maps_base}/{sub}/' if sub else f'{pi_maps_base}/'
                cmd = [
                    'scp', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4', '-o', 'StrictHostKeyChecking=accept-new',
                    *paths, f'{self.pi_user}@{target_ip}:{dest_dir}'
                ]
                res = subprocess.run(cmd, capture_output=True, text=True, timeout=12.0)
                if res.returncode != 0:
                    return {'ok': False, 'error': (res.stderr or '').strip() or f'scp failed ({res.returncode})'}
            return {'ok': True, 'count': len(existing)}
        except Exception as e:
            return {'ok': False, 'error': str(e)}

    def get_logs(self, pi_ip: Optional[str] = None, lines: int = 50) -> dict:
        target_ip = (pi_ip or AMR_PI_IP).strip()
        safe_lines = max(5, min(int(lines), 300))
        if self._is_local_pi(target_ip):
            log_path = _WORKSPACE_ROOT / "logs" / "pi_hardware_latest.log"
            try:
                if log_path.is_file():
                    with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
                        tail_lines = f.readlines()[-safe_lines:]
                    return {'ok': True, 'pi_ip': target_ip, 'logs': sanitize_log_text("".join(tail_lines))}
                return {'ok': True, 'pi_ip': target_ip, 'logs': '(no pi_hardware_latest.log found yet)'}
            except Exception as e:
                return {'ok': False, 'error': str(e), 'logs': ''}
        dir_expr = self._remote_dir_expr()
        cmd = (
            f'LOG_FILE={dir_expr}/logs/pi_hardware_latest.log; '
            f'if [ -f "$LOG_FILE" ]; then tail -n {safe_lines} "$LOG_FILE"; '
            f'else echo "(no pi_hardware_latest.log found on Pi yet)"; fi'
        )
        try:
            res = self._run_ssh(target_ip, cmd, timeout=4.5)
            if res.returncode != 0:
                return {'ok': False, 'error': self._classify_ssh_error(res.stderr, res.returncode), 'logs': ''}
            return {'ok': True, 'pi_ip': target_ip, 'logs': sanitize_log_text(res.stdout)}
        except Exception as e:
            return {'ok': False, 'error': str(e), 'logs': ''}

    def start_hardware(self, pi_ip: Optional[str] = None) -> dict:
        target_ip = (pi_ip or AMR_PI_IP).strip()
        status = self.check_status(target_ip, force=True)
        if not status.get('ssh_ready'):
            return {'ok': False, 'error': status.get('last_error') or f"SSH not ready for {target_ip}", **status}
        if status.get('remote_running'):
            with self.lock:
                self.state = 'RUNNING'
                self.last_error = None
            return {
                'ok': True,
                'already_running': True,
                'message': f"Pi hardware stack is already running on {target_ip}.",
                **self.check_status(target_ip, force=True),
            }

        if self._is_local_pi(target_ip):
            start_script = _WORKSPACE_ROOT / "scripts" / "hardware" / "start_hardware.sh"
            if not os.access(start_script, os.X_OK):
                alt_script = _WORKSPACE_ROOT / "start_hardware.sh"
                start_script = alt_script if os.access(alt_script, os.X_OK) else start_script
            if not os.access(start_script, os.X_OK):
                err = f"start_hardware.sh not found or not executable in {_WORKSPACE_ROOT}/scripts/hardware."
                with self.lock:
                    self.state = 'ERROR'
                    self.last_error = err
                return {'ok': False, 'error': err, **self._snapshot_locked(target_ip)}

            log_dir = _WORKSPACE_ROOT / "logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            pid_file = log_dir / "pi_hardware.pid"
            log_file = log_dir / "pi_hardware_latest.log"
            try:
                if pid_file.exists():
                    pid_file.unlink()
            except Exception:
                pass

            with self.lock:
                self.state = 'STARTING'
                self.start_time = time.time()
                self.last_error = None

            logger.info(f"[PiRemoteManager] Starting local {start_script} (pi_ip={target_ip})...")
            try:
                if self._local_log:
                    try:
                        self._local_log.close()
                    except Exception:
                        pass
                self._local_log = open(log_file, 'w', encoding='utf-8')
                _configure_dds_environment('hardware', target_ip)
                sub_env = os.environ.copy()
                sub_env.pop('ROS_LOCALHOST_ONLY', None)
                sub_env['ROS_DOMAIN_ID'] = '7'
                sub_env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
                sub_env.pop('LIBGL_ALWAYS_SOFTWARE', None)
                sub_env.pop('GALLIUM_DRIVER', None)
                self._local_proc = subprocess.Popen(
                    ['/bin/bash', str(start_script)],
                    cwd=str(_WORKSPACE_ROOT),
                    preexec_fn=os.setsid,
                    stdin=subprocess.DEVNULL,
                    stdout=self._local_log,
                    stderr=subprocess.STDOUT,
                    env=sub_env,
                )
                pid_file.write_text(str(self._local_proc.pid), encoding='utf-8')
                time.sleep(0.9)
                if self._local_proc.poll() is not None:
                    tail = SystemLaunchManager._tail_log(str(log_file), max_lines=15)
                    with self.lock:
                        self.state = 'ERROR'
                        self.last_error = f"Local start_hardware.sh exited early: {tail}"
                        return {'ok': False, 'error': self.last_error, **self._snapshot_locked(target_ip)}
                with self.lock:
                    self.managed_pid = self._local_proc.pid
                    self.remote_running = True
                    self.state = 'STARTING'
                    self.last_check_time = time.time()
                    return {
                        'ok': True,
                        'already_running': False,
                        'local': True,
                        'message': f"Launched local {start_script.name}. Calibrating IMU & LiDAR...",
                        **self._snapshot_locked(target_ip),
                    }
            except Exception as e:
                with self.lock:
                    self.state = 'ERROR'
                    self.last_error = f"Failed launching local start_hardware.sh: {e}"
                    return {'ok': False, 'error': self.last_error, **self._snapshot_locked(target_ip)}

        laptop_ip = _detect_local_ip_for_peer(target_ip)
        arg_str = shlex.quote(laptop_ip) if laptop_ip else ""
        dir_expr = self._remote_dir_expr()
        launch_script = (
            f'PI_DIR={dir_expr}; '
            f'START_SCRIPT=""; '
            f'if [ -x "$PI_DIR/scripts/hardware/start_hardware.sh" ]; then '
            f'  START_SCRIPT="$PI_DIR/scripts/hardware/start_hardware.sh"; '
            f'elif [ -x "$PI_DIR/start_hardware.sh" ]; then '
            f'  START_SCRIPT="$PI_DIR/start_hardware.sh"; '
            f'else '
            f'  echo "MISSING_SCRIPT:$PI_DIR/scripts/hardware/start_hardware.sh" >&2; exit 2; '
            f'fi; '
            f'mkdir -p "$PI_DIR/logs"; '
            f'rm -f "$PI_DIR/logs/pi_hardware.pid"; '
            f'cd "$PI_DIR"; '
            f'setsid nohup "$START_SCRIPT" {arg_str} </dev/null > "$PI_DIR/logs/pi_hardware_latest.log" 2>&1 & '
            f'BG_PID=$!; '
            f'echo "$BG_PID" > "$PI_DIR/logs/pi_hardware.pid"; '
            f'sleep 0.9; '
            f'if kill -0 "$BG_PID" 2>/dev/null; then '
            f'  echo "STARTED_PID=$BG_PID"; exit 0; '
            f'else '
            f'  echo "EARLY_EXIT"; tail -n 15 "$PI_DIR/logs/pi_hardware_latest.log" 2>/dev/null || true; exit 3; '
            f'fi'
        )

        with self.lock:
            self.state = 'STARTING'
            self.start_time = time.time()
            self.last_error = None

        logger.info(f"[PiRemoteManager] Starting ./start_hardware.sh {laptop_ip} on {self.pi_user}@{target_ip}...")
        try:
            res = self._run_ssh(target_ip, launch_script, timeout=10.0)
        except Exception as e:
            with self.lock:
                self.state = 'ERROR'
                self.last_error = f"Failed launching start_hardware.sh via SSH: {e}"
                return {'ok': False, 'error': self.last_error, **self._snapshot_locked(target_ip)}

        if res.returncode != 0:
            detail = (res.stdout or res.stderr or '').strip()
            with self.lock:
                self.state = 'ERROR'
                self.last_error = f"Pi start_hardware.sh failed: {detail or f'exit {res.returncode}'}"
                return {'ok': False, 'error': self.last_error, **self._snapshot_locked(target_ip)}

        pid_match = re.search(r'STARTED_PID=(\d+)', res.stdout or '')
        with self.lock:
            self.managed_pid = int(pid_match.group(1)) if pid_match else None
            self.remote_running = True
            self.state = 'STARTING'
            self.last_check_time = time.time()
            return {
                'ok': True,
                'already_running': False,
                'laptop_ip': laptop_ip,
                'message': f"Launched ./start_hardware.sh {laptop_ip} on Pi ({target_ip}). Calibrating IMU & LiDAR...",
                **self._snapshot_locked(target_ip),
            }

    def stop_hardware(self, pi_ip: Optional[str] = None) -> dict:
        target_ip = (pi_ip or AMR_PI_IP).strip()
        with self.lock:
            self.state = 'STOPPING'

        # Zero /cmd_vel immediately from bridge side before tearing down Pi drive node
        n = globals().get('node')
        if n is not None:
            try:
                n.publish_cmd_vel(0.0, 0.0)
            except Exception:
                pass

        if self._is_local_pi(target_ip):
            pid_file = _WORKSPACE_ROOT / "logs" / "pi_hardware.pid"
            proc = self._local_proc
            self._local_proc = None
            mp_val: Optional[int] = None
            if pid_file.is_file():
                try:
                    mp_val = int(pid_file.read_text(encoding='utf-8').strip())
                except Exception:
                    mp_val = None
            if proc and proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                except Exception:
                    pass
            elif mp_val:
                try:
                    os.killpg(mp_val, signal.SIGINT)
                except Exception:
                    try:
                        os.kill(mp_val, signal.SIGINT)
                    except Exception:
                        pass
            _terminate_matching_pids(
                re.compile(r"hardware_bringup\.launch\.py|amr_hardware_drive_node|amr_imu_node|amr_lidar_node|ekf_node|robot_state_publisher"),
                require_ros_or_ws=True,
                grace_int_sec=2.0,
                grace_term_sec=0.8,
            )
            if self._local_log:
                try:
                    self._local_log.close()
                except Exception:
                    pass
                self._local_log = None
            try:
                if pid_file.exists():
                    pid_file.unlink()
            except Exception:
                pass
            with self.lock:
                self.state = 'STOPPED'
                self.remote_running = False
                self.managed_pid = None
                self.pids = []
                self.start_time = None
                self.last_error = None
                self.last_check_time = time.time()
                logger.info(f"[PiRemoteManager] Stopped local Pi hardware stack ({target_ip}).")
                return {
                    'ok': True,
                    'local': True,
                    'message': f"Stopped local Pi hardware stack ({target_ip}).",
                    **self._snapshot_locked(target_ip),
                }

        dir_expr = self._remote_dir_expr()
        stop_script = (
            f'PI_DIR={dir_expr}; '
            f'PID_FILE="$PI_DIR/logs/pi_hardware.pid"; '
            f'if [ -f "$PID_FILE" ]; then '
            f'  MP=$(cat "$PID_FILE" 2>/dev/null || true); '
            f'  if [ -n "$MP" ] && kill -0 "$MP" 2>/dev/null; then '
            f'    kill -INT -"$MP" 2>/dev/null || kill -INT "$MP" 2>/dev/null || true; '
            f'  fi; '
            f'fi; '
            f'pkill -INT -f {shlex.quote(self._STOP_PGREP_PATTERN)} 2>/dev/null || true; '
            f'for _ in 1 2 3 4 5; do '
            f'  if ! pgrep -f {shlex.quote(self._STOP_PGREP_PATTERN)} >/dev/null 2>&1; then break; fi; '
            f'  sleep 0.4; '
            f'done; '
            f'if pgrep -f {shlex.quote(self._STOP_PGREP_PATTERN)} >/dev/null 2>&1; then '
            f'  pkill -TERM -f {shlex.quote(self._STOP_PGREP_PATTERN)} 2>/dev/null || true; '
            f'  sleep 0.6; '
            f'fi; '
            f'if pgrep -f {shlex.quote(self._STOP_PGREP_PATTERN)} >/dev/null 2>&1; then '
            f'  pkill -KILL -f {shlex.quote(self._STOP_PGREP_PATTERN)} 2>/dev/null || true; '
            f'fi; '
            f'rm -f "$PID_FILE"; '
            f'echo "STOPPED_OK"'
        )
        try:
            res = self._run_ssh(target_ip, stop_script, timeout=10.0)
        except Exception as e:
            with self.lock:
                self.state = 'ERROR'
                self.last_error = f"SSH stop error: {e}"
                return {'ok': False, 'error': self.last_error, **self._snapshot_locked(target_ip)}

        with self.lock:
            if res.returncode != 0:
                self.state = 'ERROR'
                self.last_error = self._classify_ssh_error(res.stderr, res.returncode)
                return {'ok': False, 'error': self.last_error, **self._snapshot_locked(target_ip)}
            self.state = 'STOPPED'
            self.remote_running = False
            self.managed_pid = None
            self.pids = []
            self.start_time = None
            self.last_error = None
            self.last_check_time = time.time()
            logger.info(f"[PiRemoteManager] Stopped Pi hardware stack on {target_ip}.")
            return {
                'ok': True,
                'message': f"Stopped Pi hardware stack on {target_ip}.",
                **self._snapshot_locked(target_ip),
            }


pi_remote_mgr = PiRemoteManager()


def _ensure_pi_sensors_ready(
    auto_start_pi: bool = False,
    cancel_evt: Optional[threading.Event] = None,
    stop_check=None,
    status_cb=None,
) -> Tuple[bool, Optional[str]]:
    """Wait for Pi /scan, /odometry/filtered, & /imu/data, optionally launching ./start_hardware.sh via SSH."""
    n = globals().get('node')

    def _aborted() -> bool:
        return bool((cancel_evt and cancel_evt.is_set()) or (stop_check and stop_check()))

    def _sensors_fresh(now_ts: float) -> Tuple[bool, bool, bool]:
        if n is None:
            return False, False, False
        scan_ok = (now_ts - getattr(n, '_last_scan_rx_time', 0.0)) < 3.0
        odom_ok = (now_ts - getattr(n, '_last_odom_rx_time', 0.0)) < 3.0
        imu_ok = (now_ts - getattr(n, '_last_imu_rx_time', 0.0)) < 3.0
        return scan_ok, odom_ok, imu_ok

    def _active_fault_summary() -> str:
        if n is None:
            return ''
        faults = getattr(n, 'sensor_faults', None) or {}
        parts = []
        for s_name, info in faults.items():
            if isinstance(info, dict) and info.get('fault') and not info.get('ok', True):
                parts.append(f"{s_name}: {info.get('message') or info.get('fault')}")
        return ' | '.join(parts)

    def _wait_loop(iterations: int, check_pi_health: bool) -> Tuple[bool, Optional[str]]:
        for idx in range(iterations):
            if _aborted():
                return False, 'Cancelled'
            now = time.time()
            scan_ok, odom_ok, imu_ok = _sensors_fresh(now)
            if scan_ok and odom_ok and imu_ok:
                return True, None
            if check_pi_health and idx > 0 and idx % 8 == 7:
                pi_st = pi_remote_mgr.check_status(AMR_PI_IP, force=True)
                if not pi_st.get('remote_running'):
                    logs = pi_remote_mgr.get_logs(AMR_PI_IP, lines=12).get('logs', '').strip()
                    tail = " | ".join(logs.splitlines()[-4:]) if logs else "no log output"
                    return False, f"Pi start_hardware.sh exited before sensors came online: {tail}"
            if cancel_evt is not None:
                if cancel_evt.wait(0.5):
                    return False, 'Cancelled'
            else:
                time.sleep(0.5)
        return False, None

    ok, err = _wait_loop(6, check_pi_health=False)
    if ok or err:
        return ok, err

    if not auto_start_pi:
        fault_note = _active_fault_summary()
        fault_suffix = f" Active sensor fault(s): {fault_note}." if fault_note else ""
        if _is_local_pi(AMR_PI_IP):
            return (
                False,
                "Local Pi sensors (/scan, /odometry/filtered, /imu/data) not detected. "
                "Start './scripts/hardware/start_hardware.sh' (or enable Auto-Start Pi)." + fault_suffix
            )
        return (
            False,
            f"Pi sensors (/scan, /odometry/filtered, /imu/data) not detected from {AMR_PI_IP}. "
            f"Ensure './start_hardware.sh' is running on the Raspberry Pi 5 (or enable Auto-Start Pi via SSH).{fault_suffix}"
        )

    if status_cb:
        if _is_local_pi(AMR_PI_IP):
            status_cb('Starting local ./start_hardware.sh — keep robot stationary for IMU calibration...')
        else:
            status_cb(
                f'Starting ./start_hardware.sh on Pi ({AMR_PI_IP}) via SSH — '
                f'keep robot stationary for IMU calibration...'
            )
    pi_res = pi_remote_mgr.start_hardware(AMR_PI_IP)
    if not pi_res.get('ok'):
        return False, pi_res.get('error') or f"Failed to start hardware on Pi {AMR_PI_IP}"

    wait_sec = float(os.environ.get('AMR_SENSOR_WAIT_SEC', '40') or '40')
    wait_iters = max(20, int(round(wait_sec / 0.5)))
    ok, err = _wait_loop(wait_iters, check_pi_health=True)
    if ok:
        return True, None
    if err:
        return False, err

    now = time.time()
    scan_ok, odom_ok, imu_ok = _sensors_fresh(now)
    missing_topics = []
    if not scan_ok:
        missing_topics.append('/scan')
    if not odom_ok:
        missing_topics.append('/odometry/filtered')
    if not imu_ok:
        missing_topics.append('/imu/data')
    missing_str = ', '.join(missing_topics) if missing_topics else '/scan, /odometry/filtered, /imu/data'

    log_tail = ''
    try:
        logs_res = pi_remote_mgr.get_logs(AMR_PI_IP, lines=15)
        raw_logs = (logs_res.get('logs') or '').strip()
        if raw_logs:
            lines = [ln.strip() for ln in raw_logs.splitlines() if ln.strip()]
            log_tail = ' | '.join(lines[-4:])
    except Exception:
        pass

    fault_note = _active_fault_summary()
    base_msg = (
        f"Missing Pi sensor topic(s): {missing_str} "
        f"(scan={'OK' if scan_ok else 'NO'}, odom={'OK' if odom_ok else 'NO'}, imu={'OK' if imu_ok else 'NO'}, target={AMR_PI_IP}) "
        f"after {wait_sec:.0f}s."
    )
    if fault_note:
        base_msg += f" Sensor fault(s): {fault_note}."
    if log_tail:
        base_msg += f" Pi log: {log_tail}"
    else:
        base_msg += " Check USB/I2C wiring and Pi logs."
    return False, base_msg


class SystemLaunchManager:
    """Manages the full navigation stack lifecycle for both Simulation and Physical Hardware:
       - sim mode: navigation_launch.py (Gazebo + AMCL) + route_runner + bt_manager + graph_visualizer
       - hardware mode: hardware_navigation.launch.py (map_server + AMCL + auto_localizer + route_runner + run_logger)
    """
    def __init__(self, workspace_root: Path):
        self.ws_root = workspace_root
        self.state = 'STOPPED'  # 'STOPPED' | 'STARTING' | 'RUNNING' | 'STOPPING' | 'ERROR'
        self.active_map = _default_map_for_mode(AMR_MODE)
        self.stage = 0  # 0: Stopped, 1..3: Starting, 4: Running
        self.stage_text = 'Stopped'
        self.start_time: Optional[float] = None
        self.nav_proc: Optional[subprocess.Popen] = None
        self.runner_proc: Optional[subprocess.Popen] = None
        self.bt_proc: Optional[subprocess.Popen] = None
        self.graph_proc: Optional[subprocess.Popen] = None
        self.nav_log = None
        self.runner_log = None
        self.bt_log = None
        self.graph_log = None
        self.active_log_path: Optional[str] = None
        self.error_msg: Optional[str] = None
        self._stop_pi_on_stop: bool = False
        self.lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._worker_thread: Optional[threading.Thread] = None

    @staticmethod
    def _tail_log(filepath: str, max_lines: int = 5) -> str:
        try:
            if not os.path.exists(filepath):
                return "(no log file found)"
            with open(filepath, 'r', errors='replace') as f:
                lines = [l.strip() for l in f.readlines() if l.strip()]
                return " | ".join(lines[-max_lines:]) if lines else "(empty log)"
        except Exception as e:
            return f"(error reading log: {e})"

    _EXT_NAV_PROBE = _CachedProcProbe(
        r"(?:/route_runner|ros2 launch agv_description (?:hardware_navigation|navigation_launch))",
        ttl_sec=5.0,
    )

    @staticmethod
    def _is_external_nav_running(sync_probe: bool = False) -> bool:
        if 'node' in globals() and globals()['node'] is not None:
            n = globals()['node']
            now = time.time()
            state_recent = (now - getattr(n, '_last_state_rx_time', 0.0)) < 3.0
            amcl_recent = (now - getattr(n, '_last_amcl_rx_time', 0.0)) < 5.0
            map_tf_locked = bool(getattr(n, '_using_map_tf', False) and (now - getattr(n, '_last_map_tf_time', 0.0)) < 2.5)
            if getattr(n, '_has_received_nav_state', False) and (state_recent or amcl_recent or map_tf_locked):
                return True
        if sync_probe:
            return SystemLaunchManager._EXT_NAV_PROBE.check_sync()
        return SystemLaunchManager._EXT_NAV_PROBE.get_cached()

    def start(
        self,
        map_name: Optional[str] = None,
        world: Optional[str] = None,
        headless: bool = True,
        use_rviz: bool = False,
        auto_start_pi: bool = False,
        stop_pi_on_stop: bool = False,
        use_bt: bool = False,
        enable_ml_perception: bool = False,
        enable_ml_drift: bool = False,
        enable_rl_mppi_tuner: bool = False,
        enable_congestion_aware_routing: bool = False,
    ) -> dict:
        with self.lock:
            if self.state in ('STARTING', 'RUNNING'):
                return {'ok': False, 'error': f'System is already {self.state.lower()}'}

            if self._is_external_nav_running(sync_probe=True):
                return {
                    'ok': False,
                    'error': 'An external navigation session is already running. Stop it before launching from the Web UI.'
                }

            if 'mapping_mgr' in globals() and globals()['mapping_mgr'].is_external_mapping_running(sync_probe=True):
                return {
                    'ok': False,
                    'error': 'An external hardware mapping session is running. Stop it before launching navigation.'
                }

            try:
                target_map = validate_identifier(
                    map_name or self.active_map or _default_map_for_mode(AMR_MODE),
                    "map_name",
                )
                clean_world = validate_world_name(world) if (AMR_MODE != 'hardware' and world) else None
            except ValueError as ve:
                return {'ok': False, 'status_code': 400, 'error': str(ve)}

            self._cancel_event.set()
            cancel_evt = threading.Event()
            self._cancel_event = cancel_evt

            self.active_map = target_map
            self._stop_pi_on_stop = bool(stop_pi_on_stop) if AMR_MODE == 'hardware' else False
            self.state = 'STARTING'
            self.stage = 1
            if AMR_MODE == 'hardware':
                self.stage_text = f'1/3 Verifying Raspberry Pi sensors & launching hardware nav ({target_map})...'
            else:
                self.stage_text = f'1/3 Initializing simulation and map ({target_map})...'
            self.start_time = time.time()
            self.error_msg = None
            self.active_log_path = None
            ml_flags = {
                'use_bt': bool(use_bt),
                'enable_ml_perception': bool(enable_ml_perception),
                'enable_ml_drift': bool(enable_ml_drift),
                'enable_rl_mppi_tuner': bool(enable_rl_mppi_tuner),
                'enable_congestion_aware_routing': bool(enable_congestion_aware_routing),
            }

            # Clean any old stray processes first
            self._cleanup_processes(hold_lock=False)

            # Reset bridge node telemetry state & TF buffer for fresh run
            if 'node' in globals() and globals()['node'] is not None:
                try:
                    globals()['node'].reset_simulation_state()
                except Exception as e:
                    logger.warning(f"[SystemLaunchManager] Node reset warning: {e}")

            if AMR_MODE == 'hardware':
                self._worker_thread = threading.Thread(
                    target=self._start_hardware_sequence,
                    args=(cancel_evt, target_map, clean_world, headless, use_rviz, bool(auto_start_pi), ml_flags),
                    daemon=True
                )
            else:
                self._worker_thread = threading.Thread(
                    target=self._start_sequence,
                    args=(cancel_evt, target_map, clean_world, headless, use_rviz, ml_flags),
                    daemon=True
                )
            self._worker_thread.start()

            return {'ok': True, 'state': self.state, 'map_name': target_map, 'mode': AMR_MODE}

    def _sync_graph_fallback(self, map_name: str):
        src_graph = _find_map_file(map_name, ('_graph.json', '.json'))
        if src_graph and src_graph.exists():
            for d in _mode_sync_dirs():
                if d.exists():
                    dest_graph = _target_in_map_dir(d, src_graph.name)
                    dest_graph.parent.mkdir(parents=True, exist_ok=True)
                    if src_graph.resolve() == dest_graph.resolve():
                        continue
                    try:
                        shutil.copy2(src_graph, dest_graph)
                    except Exception as e:
                        logger.warning(f"[SystemLaunchManager] Sync graph warning: {e}")

    def _start_hardware_sequence(
        self,
        cancel_evt: threading.Event,
        map_name: str,
        world: Optional[str],
        headless: bool = True,
        use_rviz: bool = False,
        auto_start_pi: bool = False,
        ml_flags: Optional[dict] = None,
    ):
        try:
            if cancel_evt.is_set():
                return

            if 'mapping_mgr' in globals() and globals()['mapping_mgr'] is not None:
                try:
                    if globals()['mapping_mgr'].state in ('MAPPING', 'ERROR'):
                        globals()['mapping_mgr'].stop()
                except Exception as e:
                    logger.warning(f"[SystemLaunchManager] Warning stopping mapping_mgr: {e}")

            if cancel_evt.is_set():
                return

            self._sync_graph_fallback(map_name)

            # 1. Verify Pi sensors (/scan & /odometry/filtered), optionally SSH-starting ./start_hardware.sh
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.stage = 1
                self.stage_text = f'1/3 Checking Pi ({AMR_PI_IP}) /scan & /odometry/filtered...'

            n = globals().get('node')
            sensors_ok, sensor_err = _ensure_pi_sensors_ready(
                auto_start_pi=auto_start_pi,
                cancel_evt=cancel_evt,
                stop_check=lambda: self.state in ('STOPPING', 'STOPPED'),
                status_cb=lambda msg: setattr(self, 'stage_text', f'1/3 {msg}'),
            )
            if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                return
            if not sensors_ok:
                raise RuntimeError(sensor_err or f"Pi sensors not ready on {AMR_PI_IP}")

            if cancel_evt.is_set():
                return

            # 2. Clear any remote Pi SLAM & sync clock before launching hardware navigation
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.stage = 2
                if _is_local_pi(AMR_PI_IP):
                    self.stage_text = f'2/3 Clearing local SLAM TF & launching hardware navigation ({map_name})...'
                else:
                    self.stage_text = f'2/3 Syncing Pi clock & launching hardware navigation ({map_name})...'

            pi_remote_mgr.clear_remote_slam_tf(AMR_PI_IP)
            clock_ok = pi_remote_mgr.sync_clock(AMR_PI_IP)
            skew_ms = getattr(pi_remote_mgr, 'last_clock_skew_ms', getattr(pi_remote_mgr, 'clock_skew_ms', None))
            if not clock_ok or (skew_ms is not None and abs(skew_ms) > 50.0):
                warn_detail = getattr(pi_remote_mgr, 'clock_sync_warning', None) or (
                    f"Clock sync failed or residual skew {skew_ms} ms > 50 ms against Pi ({AMR_PI_IP})"
                )
                logger.error(f"[ERROR] [SystemLaunchManager] [WARN] Pi clock sync warning: {warn_detail}")
                with self.lock:
                    if not cancel_evt.is_set() and self.state not in ('STOPPING', 'STOPPED'):
                        self.stage_text = f"2/3 [WARN] {warn_detail}"

            if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                return

            # Kill lingering SLAM/static map->odom TF so AMCL owns map->odom
            _terminate_matching_pids(
                re.compile(r"slam_toolbox|static_transform_publisher.*map.*odom"),
                require_ros_or_ws=True,
                grace_int_sec=0.6,
                grace_term_sec=0.4,
            )

            # Prepare logs file
            log_dir = self.ws_root / "logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            ts = time.strftime('%Y%m%d_%H%M%S')
            launch_log_path = log_dir / f"hardware_nav_{ts}.log"
            latest_link = log_dir / "latest_launch.log"
            try:
                if latest_link.is_symlink() or latest_link.exists():
                    latest_link.unlink()
                latest_link.symlink_to(launch_log_path)
            except Exception:
                pass
            self.active_log_path = str(launch_log_path)

            # Resolve map YAML or map stem
            yaml_p = _find_map_file(map_name, ('.yaml',), mode='hardware')
            map_arg = str(yaml_p) if yaml_p else map_name

            _configure_dds_environment('hardware', AMR_PI_IP)
            dds_uri = os.environ.get('CYCLONEDDS_URI', '')
            rviz_flag = 'true' if use_rviz else 'false'
            display_env = os.environ.get('DISPLAY', ':0')

            flags = ml_flags or {}
            bt_flag = 'true' if flags.get('use_bt', False) else 'false'
            ml_perc_flag = 'true' if flags.get('enable_ml_perception', False) else 'false'
            ml_drift_flag = 'true' if flags.get('enable_ml_drift', False) else 'false'
            ml_tuner_flag = 'true' if flags.get('enable_rl_mppi_tuner', False) else 'false'
            ml_cong_flag = 'true' if flags.get('enable_congestion_aware_routing', False) else 'false'

            # Keep exact hardware navigation speeds & conservative non-ML defaults unless overridden
            launch_args = [
                'ros2', 'launch', 'agv_description', 'hardware_navigation.launch.py',
                f'map:={map_arg}',
                f"max_linear_speed:={HW_NAV_LIMITS['max_linear_speed']}",
                f"cruise_linear_speed:={HW_NAV_LIMITS['cruise_linear_speed']}",
                f"max_angular_speed:={HW_NAV_LIMITS['max_angular_speed']}",
                f"speed_cap_ratio:={HW_NAV_LIMITS['speed_cap_ratio']}",
                f"lookahead_dist:={HW_NAV_LIMITS['lookahead_dist']}",
                f'use_bt:={bt_flag}',
                f'enable_ml_perception:={ml_perc_flag}',
                f'enable_ml_drift:={ml_drift_flag}',
                f'enable_rl_mppi_tuner:={ml_tuner_flag}',
                f'enable_congestion_aware_routing:={ml_cong_flag}',
                f'use_rviz:={rviz_flag}',
            ]
            hw_argv = _build_ros_exec_argv(self.ws_root, launch_args)
            if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                return

            sub_env = os.environ.copy()
            sub_env.pop('ROS_LOCALHOST_ONLY', None)
            sub_env['ROS_DOMAIN_ID'] = '7'
            sub_env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
            if dds_uri:
                sub_env['CYCLONEDDS_URI'] = dds_uri
            if _is_local_pi(AMR_PI_IP):
                sub_env.pop('LIBGL_ALWAYS_SOFTWARE', None)
                sub_env.pop('GALLIUM_DRIVER', None)
            if use_rviz:
                sub_env['DISPLAY'] = display_env
                sub_env['QT_QPA_PLATFORM'] = 'xcb'
                if not _is_local_pi(AMR_PI_IP) and Path('/etc/wsl.conf').exists():
                    sub_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
                    sub_env['GALLIUM_DRIVER'] = 'llvmpipe'
                    sub_env['MESA_GL_VERSION_OVERRIDE'] = '4.5'

            logger.info(f"[SystemLaunchManager] Starting hardware_navigation: {' '.join(launch_args)}")
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.nav_log = open(launch_log_path, 'w')
                self.nav_proc = subprocess.Popen(
                    hw_argv,
                    shell=False,
                    cwd=str(self.ws_root),
                    preexec_fn=os.setsid,
                    stdout=self.nav_log,
                    stderr=subprocess.STDOUT,
                    env=sub_env,
                )

            # Wait for hardware_navigation nodes (map_server, amcl, auto_localizer, route_runner) to come online
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.stage = 3
                self.stage_text = f'3/3 Waiting for AMCL, Auto-Localizer & Route Runner ({map_name})...'

            for _ in range(10):
                if cancel_evt.wait(0.8) or cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                if self.nav_proc.poll() is not None:
                    tail = self._tail_log(str(launch_log_path))
                    raise RuntimeError(f"hardware_navigation.launch.py exited early: {tail}")
                if n is not None and (time.time() - getattr(n, '_last_state_rx_time', 0.0)) < 2.0:
                    break

            with self.lock:
                if not cancel_evt.is_set() and self.state not in ('STOPPING', 'STOPPED'):
                    self.state = 'RUNNING'
                    self.stage = 4
                    self.stage_text = f'Hardware Nav Online ({map_name})'
                    logger.info(f"[SystemLaunchManager] Hardware navigation stack is RUNNING on {map_name}!")
        except Exception as e:
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    self._cleanup_processes(hold_lock=False)
                    return
                self.state = 'ERROR'
                self.error_msg = str(e)
                self.stage_text = f'Error: {e}'
                logger.error(f"[SystemLaunchManager] Hardware startup failed: {e}")
                self._cleanup_processes(hold_lock=False)

    def _start_sequence(
        self,
        cancel_evt: threading.Event,
        map_name: str,
        world: Optional[str],
        headless: bool = True,
        use_rviz: bool = False,
        ml_flags: Optional[dict] = None,
    ):
        try:
            if cancel_evt.is_set():
                return

            # Stop any active mapping session first
            if 'mapping_mgr' in globals() and globals()['mapping_mgr'] is not None:
                try:
                    globals()['mapping_mgr'].stop()
                except Exception as e:
                    logger.warning(f"[SystemLaunchManager] Warning stopping mapping_mgr: {e}")

            if cancel_evt.is_set():
                return

            self._sync_graph_fallback(map_name)

            # 1. Launch navigation_launch.py
            headless_arg = f"headless:={'true' if headless else 'false'}"
            rviz_arg = f"use_rviz:={'true' if use_rviz else 'false'}"
            nav_launch_args = [
                'ros2', 'launch', 'agv_description', 'navigation_launch.py',
                f'map:={map_name}',
            ]
            if world:
                nav_launch_args.append(f'world:={world}')
            nav_launch_args.extend([headless_arg, rviz_arg])
            nav_argv = _build_ros_exec_argv(self.ws_root, nav_launch_args)
            sim_env = os.environ.copy()
            sim_env['ROS_LOCALHOST_ONLY'] = '1'
            sim_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
            sim_env['MESA_GL_VERSION_OVERRIDE'] = '3.3'
            logger.info(f"[SystemLaunchManager] Starting navigation_launch: {' '.join(nav_launch_args)}")
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.nav_log = open('/tmp/amr_navigation.log', 'w')
                self.active_log_path = '/tmp/amr_navigation.log'
                self.nav_proc = subprocess.Popen(
                    nav_argv,
                    shell=False,
                    cwd=str(self.ws_root),
                    preexec_fn=os.setsid,
                    stdout=self.nav_log,
                    stderr=subprocess.STDOUT,
                    env=sim_env,
                )

            # Wait ~6.0s for Gazebo and map_server to start
            for _ in range(6):
                if cancel_evt.wait(1.0) or cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                if self.nav_proc.poll() is not None:
                    tail = self._tail_log('/tmp/amr_navigation.log')
                    raise RuntimeError(f"navigation_launch.py terminated unexpectedly: {tail}")

            # 2. Launch route_runner
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.stage = 2
                self.stage_text = '2/3 Starting MPPI Route Runner...'

            flags = ml_flags or {}
            use_bt = bool(flags.get('use_bt', False))
            bt_flag = 'true' if use_bt else 'false'
            ml_perc_flag = 'true' if flags.get('enable_ml_perception', False) else 'false'
            ml_drift_flag = 'true' if flags.get('enable_ml_drift', False) else 'false'
            ml_tuner_flag = 'true' if flags.get('enable_rl_mppi_tuner', False) else 'false'
            ml_cong_flag = 'true' if flags.get('enable_congestion_aware_routing', False) else 'false'

            runner_args = [
                'ros2', 'run', 'agv_navigation', 'route_runner', '--ros-args',
                '-p', f'map_name:={map_name}',
                '-p', 'use_sim_time:=true',
                '-p', f'use_bt_coordinator:={bt_flag}',
                '-p', f'enable_ml_perception:={ml_perc_flag}',
                '-p', f'enable_ml_drift:={ml_drift_flag}',
                '-p', f'enable_rl_mppi_tuner:={ml_tuner_flag}',
                '-p', f'enable_congestion_aware_routing:={ml_cong_flag}',
            ]
            runner_argv = _build_ros_exec_argv(self.ws_root, runner_args)
            runner_env = os.environ.copy()
            runner_env['ROS_LOCALHOST_ONLY'] = '1'
            logger.info("[SystemLaunchManager] Starting route_runner...")
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.runner_log = open('/tmp/amr_route_runner.log', 'w')
                self.runner_proc = subprocess.Popen(
                    runner_argv,
                    shell=False,
                    cwd=str(self.ws_root),
                    preexec_fn=os.setsid,
                    stdout=self.runner_log,
                    stderr=subprocess.STDOUT,
                    env=runner_env,
                )

            if cancel_evt.wait(2.0) or cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                return
            if self.runner_proc.poll() is not None:
                tail = self._tail_log('/tmp/amr_route_runner.log')
                raise RuntimeError(f"route_runner terminated unexpectedly: {tail}")

            # 3. Launch bt_manager only when explicitly requested (default False matches hardware)
            if use_bt:
                with self.lock:
                    if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                        return
                    self.stage = 3
                    self.stage_text = '3/3 Starting Behavior Tree Manager...'

                bt_argv = _build_ros_exec_argv(
                    self.ws_root,
                    ['ros2', 'run', 'agv_navigation', 'bt_manager', '--ros-args', '-p', f'map_name:={map_name}', '-p', 'use_sim_time:=true'],
                )
                logger.info("[SystemLaunchManager] Starting bt_manager...")
                with self.lock:
                    if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                        return
                    self.bt_log = open('/tmp/amr_bt_manager.log', 'w')
                    self.bt_proc = subprocess.Popen(
                        bt_argv,
                        shell=False,
                        cwd=str(self.ws_root),
                        preexec_fn=os.setsid,
                        stdout=self.bt_log,
                        stderr=subprocess.STDOUT,
                        env=runner_env,
                    )
            else:
                with self.lock:
                    if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                        return
                    self.stage = 3
                    self.stage_text = '3/3 Starting Graph Visualizer...'

            # 4. Launch graph_visualizer
            graph_argv = _build_ros_exec_argv(
                self.ws_root,
                ['ros2', 'run', 'agv_navigation', 'graph_visualizer', '--ros-args', '-p', f'map_name:={map_name}', '-p', 'use_sim_time:=true'],
            )
            logger.info("[SystemLaunchManager] Starting graph_visualizer...")
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.graph_log = open('/tmp/amr_graph_visualizer.log', 'w')
                self.graph_proc = subprocess.Popen(
                    graph_argv,
                    shell=False,
                    cwd=str(self.ws_root),
                    preexec_fn=os.setsid,
                    stdout=self.graph_log,
                    stderr=subprocess.STDOUT,
                    env=runner_env,
                )

            if cancel_evt.wait(1.0) or cancel_evt.is_set():
                return
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    return
                self.state = 'RUNNING'
                self.stage = 4
                self.stage_text = f'Running ({map_name})'
                logger.info(f"[SystemLaunchManager] Navigation stack is fully RUNNING on {map_name}!")

            # Auto-spawn dynamic obstacle into Gazebo if one was chosen
            if not cancel_evt.is_set() and 'node' in globals() and globals()['node'] is not None:
                n = globals()['node']
                if getattr(n, 'obstacle_pose', None) and n.obstacle_pose.get('active'):
                    try:
                        n.spawn_or_move_obstacle(n.obstacle_pose['x'], n.obstacle_pose['y'], n.obstacle_pose.get('yaw', 0.0))
                    except Exception as err:
                        logger.warning(f"[SystemLaunchManager] Auto-spawn obstacle error: {err}")
        except Exception as e:
            with self.lock:
                if cancel_evt.is_set() or self.state in ('STOPPING', 'STOPPED'):
                    self._cleanup_processes(hold_lock=False)
                    return
                self.state = 'ERROR'
                self.error_msg = str(e)
                self.stage_text = f'Error: {e}'
                logger.error(f"[SystemLaunchManager] Startup failed: {e}")
                self._cleanup_processes(hold_lock=False)

    def stop(self, stop_pi: Optional[bool] = None) -> dict:
        self._cancel_event.set()
        with self.lock:
            self.state = 'STOPPING'
            self.stage_text = 'Stopping navigation stack...'
            should_stop_pi = (
                AMR_MODE == 'hardware'
                and (stop_pi if stop_pi is not None else self._stop_pi_on_stop)
            )
            self._stop_pi_on_stop = False

        self._cleanup_processes()

        pi_stop_res = None
        if should_stop_pi:
            with self.lock:
                self.stage_text = (
                    'Stopping local Pi hardware stack...'
                    if _is_local_pi(AMR_PI_IP)
                    else 'Stopping Raspberry Pi hardware stack via SSH...'
                )
            pi_stop_res = pi_remote_mgr.stop_hardware(AMR_PI_IP)

        with self.lock:
            self.state = 'STOPPED'
            self.stage = 0
            self.stage_text = 'Stopped'
            self.start_time = None
        if 'node' in globals() and globals()['node'] is not None:
            try:
                globals()['node'].reset_simulation_state()
            except Exception as e:
                logger.warning(f"[SystemLaunchManager] Node reset warning: {e}")
        logger.info("[SystemLaunchManager] System stopped successfully.")
        return {'ok': True, 'state': 'STOPPED', 'pi_stopped': bool(pi_stop_res and pi_stop_res.get('ok'))}

    def _cleanup_processes(self, hold_lock: bool = True):
        if hold_lock:
            with self.lock:
                proc_list = [
                    (self.graph_proc, 'graph_visualizer'),
                    (self.bt_proc, 'bt_manager'),
                    (self.runner_proc, 'route_runner'),
                    (self.nav_proc, 'navigation_launch'),
                ]
                log_list = [self.nav_log, self.runner_log, self.bt_log, self.graph_log]
                self.nav_log = None
                self.runner_log = None
                self.bt_log = None
                self.graph_log = None
                self.graph_proc = None
                self.bt_proc = None
                self.runner_proc = None
                self.nav_proc = None
        else:
            proc_list = [
                (self.graph_proc, 'graph_visualizer'),
                (self.bt_proc, 'bt_manager'),
                (self.runner_proc, 'route_runner'),
                (self.nav_proc, 'navigation_launch'),
            ]
            log_list = [self.nav_log, self.runner_log, self.bt_log, self.graph_log]
            self.nav_log = None
            self.runner_log = None
            self.bt_log = None
            self.graph_log = None
            self.graph_proc = None
            self.bt_proc = None
            self.runner_proc = None
            self.nav_proc = None

        for proc, name in proc_list:
            if proc and proc.poll() is None:
                try:
                    pgid = os.getpgid(proc.pid)
                    os.killpg(pgid, signal.SIGINT)
                    try:
                        proc.wait(timeout=3.0)
                    except subprocess.TimeoutExpired:
                        os.killpg(pgid, signal.SIGTERM)
                        try:
                            proc.wait(timeout=2.0)
                        except subprocess.TimeoutExpired:
                            os.killpg(pgid, signal.SIGKILL)
                except Exception as e:
                    logger.warning(f"[SystemLaunchManager] Error terminating {name}: {e}")

        for log_f in log_list:
            if log_f:
                try:
                    log_f.close()
                except Exception:
                    pass

        # Allow run_logger to flush CSV & SESSION_END gracefully via SIGINT/SIGTERM before fallback SIGKILL
        _terminate_matching_pids(
            re.compile(r"run_logger"),
            require_ros_or_ws=True,
            grace_int_sec=1.5,
            grace_term_sec=0.5,
        )

        pat_parts = [
            r'graph_visualizer', r'bt_manager', r'route_runner',
            r'navigation_launch\.py', r'hardware_navigation\.launch\.py',
            r'auto_localizer', r'run_logger',
            r'map_server', r'amcl', r'lifecycle_manager',
            r'rviz2',
        ]
        if AMR_MODE == 'sim':
            pat_parts.extend([r'gz sim', r'parameter_bridge', r'ros_gz_bridge', r'ekf_node', r'robot_state_publisher'])
        _terminate_matching_pids(re.compile("|".join(pat_parts)), require_ros_or_ws=True)

    def get_status(self) -> dict:
        with self.lock:
            if self.state == 'RUNNING':
                if self.nav_proc and self.nav_proc.poll() is not None:
                    self.state = 'ERROR'
                    log_path = self.active_log_path or '/tmp/amr_navigation.log'
                    tail = self._tail_log(log_path)
                    self.error_msg = f'navigation launch terminated: {tail}'
                    logger.error(f"[SystemLaunchManager] {self.error_msg}")
                elif self.runner_proc and self.runner_proc.poll() is not None:
                    self.state = 'ERROR'
                    tail = self._tail_log('/tmp/amr_route_runner.log')
                    self.error_msg = f'route_runner terminated: {tail}'
                    logger.error(f"[SystemLaunchManager] {self.error_msg}")
                elif self.bt_proc and self.bt_proc.poll() is not None:
                    self.state = 'ERROR'
                    tail = self._tail_log('/tmp/amr_bt_manager.log')
                    self.error_msg = f'bt_manager terminated: {tail}'
                    logger.error(f"[SystemLaunchManager] {self.error_msg}")

            external_running = False
            if self.state == 'STOPPED':
                external_running = self._is_external_nav_running()

            uptime = round(time.time() - self.start_time, 1) if (self.start_time and self.state == 'RUNNING') else 0.0

            return {
                'ok': True,
                'mode': AMR_MODE,
                'state': self.state,
                'external_running': external_running,
                'stage': self.stage,
                'stage_text': 'Active (External Session)' if external_running else self.stage_text,
                'active_map': self.active_map,
                'uptime_sec': uptime,
                'error': self.error_msg,
                'processes': {
                    'navigation_launch': self.nav_proc.pid if (self.nav_proc and self.nav_proc.poll() is None) else None,
                    'route_runner': self.runner_proc.pid if (self.runner_proc and self.runner_proc.poll() is None) else None,
                    'bt_manager': self.bt_proc.pid if (self.bt_proc and self.bt_proc.poll() is None) else None,
                }
            }


system_mgr = SystemLaunchManager(_WORKSPACE_ROOT)


def _decimate_path_waypoints(waypoints: Any, max_points: int = 120) -> List[List[float]]:
    if not isinstance(waypoints, list) or not waypoints:
        return []
    n = len(waypoints)
    if n <= max_points:
        out: List[List[float]] = []
        for pt in waypoints:
            if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                out.append([round(float(pt[0]), 3), round(float(pt[1]), 3)])
        return out
    max_pts = max(2, int(max_points))
    step = (n - 1) / float(max_pts - 1)
    indices = [int(round(i * step)) for i in range(max_pts - 1)] + [n - 1]
    seen_idx = -1
    out = []
    for idx in indices:
        if idx == seen_idx:
            continue
        seen_idx = idx
        pt = waypoints[idx]
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            out.append([round(float(pt[0]), 3), round(float(pt[1]), 3)])
    return out


def _trim_ws_telemetry_payload(snap: dict) -> dict:
    """Trim heavy static/unbounded fields from 5 Hz WS frames while preserving all live telemetry."""
    if not isinstance(snap, dict):
        return snap
    trimmed = dict(snap)
    for static_key in ("limits", "mapping_limits", "nav_limits"):
        trimmed.pop(static_key, None)
    if isinstance(trimmed.get("path"), list):
        trimmed["path"] = _decimate_path_waypoints(trimmed["path"], max_points=120)
    if isinstance(trimmed.get("scan"), list) and len(trimmed["scan"]) > 90:
        step = max(1, len(trimmed["scan"]) // 72)
        trimmed["scan"] = trimmed["scan"][::step]
    mapping = trimmed.get("mapping")
    if isinstance(mapping, dict):
        m_trim = dict(mapping)
        m_trim.pop("verification_report", None)
        m_trim.pop("last_extracted_graph", None)
        m_trim.pop("saved_paths", None)
        exp = m_trim.get("exploration")
        if isinstance(exp, dict) and isinstance(exp.get("frontiers"), list) and len(exp["frontiers"]) > 100:
            exp_trim = dict(exp)
            exp_trim["frontiers"] = exp["frontiers"][:100]
            m_trim["exploration"] = exp_trim
        trimmed["mapping"] = m_trim
    return trimmed


# ---------------------------------------------------------------------------
# ROS 2 bridge node
# ---------------------------------------------------------------------------

class AmrBridgeNode(Node):
    def __init__(self, use_sim_time: Optional[bool] = None):
        is_sim = (AMR_MODE == 'sim') if use_sim_time is None else bool(use_sim_time)
        super().__init__(
            'amr_web_bridge',
            parameter_overrides=[
                rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, is_sim)
            ]
        )
        self.use_sim_time = is_sim
        try:
            rclpy.logging.get_logger('tf2_buffer').set_level(rclpy.logging.LoggingSeverity.FATAL)
        except Exception:
            pass

        # --- Publishers ---
        init_pose_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.cmd_pub          = self.create_publisher(Twist,                      '/cmd_vel',       10)
        self.teleop_mux_pub   = self.create_publisher(Twist,                      '/cmd_vel_teleop', 10)
        self.goal_pub         = self.create_publisher(PoseStamped,                '/goal_pose',     10)
        self.estop_pub        = self.create_publisher(Bool,                       '/agv_estop',     10)
        self.init_pose_pub    = self.create_publisher(PoseWithCovarianceStamped,  '/initialpose',   init_pose_qos)
        self.seq_pub          = self.create_publisher(String,                     '/goal_sequence', 10)
        self.obstacle_cmd_pub = self.create_publisher(Twist,                      '/dynamic_obstacle/cmd_vel', 10)
        self.explore_resume_pub = self.create_publisher(Bool,                     '/explore/resume', 10)
        self.auto_localize_client = self.create_client(Trigger, '/trigger_auto_relocalization') if _STD_SRVS_AVAILABLE else None
        self._nav_cancel_client = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal') if _CANCEL_GOAL_AVAILABLE else None

        latched_map_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL, reliability=QoSReliabilityPolicy.RELIABLE)
        explore_status_qos = QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL, reliability=QoSReliabilityPolicy.RELIABLE)

        # --- Subscribers ---
        self.create_subscription(Odometry,      '/dynamic_obstacle/odom', self._obstacle_odom_cb, 10)
        self.create_subscription(Odometry,      '/odometry/filtered', self._odom_cb,    10)
        self.create_subscription(LaserScan,     '/scan',              self._scan_cb,    qos_profile_sensor_data)
        self.create_subscription(String,        '/agv_state',         self._state_cb,   10)
        self.create_subscription(NavPath,       '/agv_dense_path',    self._path_cb,    10)
        self.create_subscription(String,        '/obstacle_alert',    self._alert_cb,   10)
        self.create_subscription(Imu,           '/imu/data',          self._imu_cb,     qos_profile_sensor_data)
        self.create_subscription(String,        '/mission_progress',  self._mission_cb, 10)
        # AMCL pose — authoritative map-frame localization (VOLATILE matches both sim & hw AMCL)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10
        )
        # Live /map subscription from SLAM Toolbox
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, latched_map_qos)
        # Latched map-match & localization verification status from auto_localizer
        self.create_subscription(String, '/localization_status', self._loc_status_cb, latched_map_qos)
        # 50 Hz drive watchdog stall/encoder-disconnect latch
        self.create_subscription(String, '/motor_fault', self._motor_fault_cb, 10)
        # Hardware IMU / LiDAR sensor fault reporting
        self.create_subscription(String, '/sensor_fault', self._sensor_fault_cb, 10)

        # Exploration status & frontiers subscriptions
        if _EXPLORE_MSGS_AVAILABLE:
            try:
                self.create_subscription(
                    ExploreStatus, '/explore/status', self._explore_status_cb, explore_status_qos
                )
            except Exception as e:
                logger.debug(f"[bridge] Skipping /explore/status subscription (typesupport unavailable): {e}")
        if _MARKER_MSGS_AVAILABLE:
            self.create_subscription(
                MarkerArray, '/explore/frontiers', self._explore_frontiers_cb, 10
            )

        # TF2 buffer for map->base_link lookups (real-time localization in map frame)
        self._amcl_pose_received = False
        self._using_map_tf = False
        self._last_map_tf_time = 0.0
        self._last_sim_time = 0.0
        self._last_scan_rx_time = 0.0
        self._last_odom_rx_time = 0.0
        self._last_imu_rx_time = 0.0
        self._last_amcl_rx_time = 0.0
        self._last_state_rx_time = 0.0
        self._has_received_nav_state = False
        self._estop_latched = False
        self.localization_status: Optional[dict] = None
        self._loc_status_rx_time = 0.0
        self.motor_fault: Optional[dict] = None
        self.sensor_faults: Dict[str, dict] = {}
        self._teleop_ws_owner = None
        self._bridge_teleop_nonzero = False
        self._last_bridge_teleop_nonzero_ts = 0.0
        self._tf_buffer   = None
        self._tf_listener = None
        if _TF2_AVAILABLE:
            try:
                self._tf_buffer   = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
                # Timer: TF lookup at 10 Hz
                self.create_timer(0.1, self._tf_pose_cb)
            except Exception as e:
                self.get_logger().warn(f'tf2_ros init failed: {e} — falling back to /odometry/filtered')
        else:
            self.get_logger().warn('tf2_ros not available — falling back to /odometry/filtered')

        # --- Telemetry state ---
        self.pose             = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.velocity         = {'linear': 0.0, 'angular': 0.0}
        self.min_obstacle_dist= float('inf')
        self.scan_ranges: List[float] = []
        self.scan_angle_min   = 0.0
        self.scan_angle_inc   = 0.0
        self.nav_state        = 'IDLE'
        self.path_waypoints: List[List[float]] = []
        self.obstacle_alert: Optional[str] = None
        self.imu              = {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        self.mission          = {}
        self.active_map_name: str = _default_map_for_mode(AMR_MODE)
        self._cached_graphs: Dict[str, dict] = {}
        self._cached_graph: Optional[dict] = None
        self.active_place_nav: Optional[dict] = None
        self.obstacle_pose: Optional[dict] = None
        self._obs_spawn_x: Optional[float] = None
        self._obs_spawn_y: Optional[float] = None
        self._obs_spawn_yaw: float = 0.0

        # --- Autonomous exploration state ---
        self.explore_raw_status: str = 'idle'
        self.explore_status_label: str = 'Not started'
        self.is_exploring: bool = False
        self.is_explore_paused: bool = False
        self.frontiers: List[dict] = []
        self.frontiers_count: int = 0

        # --- Live SLAM map state ---
        self._map_lock = threading.Lock()
        self._live_map_width = 0
        self._live_map_height = 0
        self._live_map_resolution = 0.05
        self._live_map_origin_x = 0.0
        self._live_map_origin_y = 0.0
        self._has_live_map = False
        self._last_map_time = 0.0
        self._map_msg_count = 0
        self._live_map_b64: Optional[str] = None
        self._clean_map_b64: Optional[str] = None
        self._last_raw_occupancy: Optional[np.ndarray] = None

    def reset_simulation_state(self):
        """Reset all telemetry state, live SLAM buffers, waypoints, and TF buffer for a clean run."""
        logger.info("[bridge] Resetting telemetry state and clearing buffers...")
        self.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.velocity = {'linear': 0.0, 'angular': 0.0}
        self.min_obstacle_dist = float('inf')
        self.scan_ranges = []
        self.scan_angle_min = 0.0
        self.scan_angle_inc = 0.0
        self.nav_state = 'IDLE'
        self.path_waypoints = []
        self.obstacle_alert = None
        self.mission = {}
        self.active_place_nav = None
        self.obstacle_pose = None
        self._obs_spawn_x = None
        self._obs_spawn_y = None
        self._obs_spawn_yaw = 0.0
        self._amcl_pose_received = False
        self._using_map_tf = False
        self._last_map_tf_time = 0.0
        self._last_sim_time = 0.0
        self._last_scan_rx_time = 0.0
        self._last_odom_rx_time = 0.0
        self._last_imu_rx_time = 0.0
        self._last_amcl_rx_time = 0.0
        self._last_state_rx_time = 0.0
        self._has_received_nav_state = False
        self._estop_latched = False
        self.localization_status: Optional[dict] = None
        self._loc_status_rx_time = 0.0
        self.motor_fault = None
        self.sensor_faults = {}
        self._bridge_teleop_nonzero = False
        self._last_bridge_teleop_nonzero_ts = 0.0
        self.explore_raw_status = 'idle'
        self.explore_status_label = 'Not started'
        self.is_exploring = False
        self.is_explore_paused = False
        self.frontiers = []
        self.frontiers_count = 0
        with self._map_lock:
            self._has_live_map = False
            self._last_map_time = 0.0
            self._map_msg_count = 0
            self._live_map_width = 0
            self._live_map_height = 0
            self._live_map_b64 = None
            self._clean_map_b64 = None
            self._last_raw_occupancy = None
        if self._tf_buffer is not None:
            try:
                self._tf_buffer.clear()
            except Exception as e:
                logger.warning(f"Error clearing TF buffer: {e}")

    # -------- Subscriber callbacks --------

    def _get_active_gz_world(self) -> str:
        """Dynamically detect running Gazebo world name."""
        try:
            res = subprocess.run(
                ["gz", "service", "-s", "/gazebo/worlds", "--reqtype", "gz.msgs.Empty", "--reptype", "gz.msgs.StringMsg_V", "--timeout", "1000", "--req", ""],
                capture_output=True, text=True, timeout=1.5
            )
            if res.returncode == 0 and "data:" in res.stdout:
                for line in res.stdout.splitlines():
                    if "data:" in line:
                        w = line.split("data:")[-1].strip().strip('"').strip("'")
                        if w:
                            return w
        except Exception:
            pass
        active = getattr(self, 'active_map_name', None)
        if active == 'hospital_map':
            return 'test1'
        if active == 'warehouse_map':
            return 'warehouse'
        return active if active else 'test1'

    def _obstacle_odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        siny_cosp = 2.0 * (o.w * o.z + o.x * o.y)
        cosy_cosp = 1.0 - 2.0 * (o.y * o.y + o.z * o.z)
        local_yaw = math.atan2(siny_cosp, cosy_cosp)
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed = math.hypot(vx, vy)

        # Map local DiffDrive odometry back to global world coordinates
        spawn_x = getattr(self, '_obs_spawn_x', None)
        spawn_y = getattr(self, '_obs_spawn_y', None)
        spawn_yaw = getattr(self, '_obs_spawn_yaw', 0.0) or 0.0

        if spawn_x is None or spawn_y is None:
            # Obstacle has been removed or not yet spawned; do not revive pose
            return

        cos_sy = math.cos(spawn_yaw)
        sin_sy = math.sin(spawn_yaw)
        world_x = spawn_x + (p.x * cos_sy - p.y * sin_sy)
        world_y = spawn_y + (p.x * sin_sy + p.y * cos_sy)
        world_yaw = spawn_yaw + local_yaw

        self.obstacle_pose = {
            'x': round(float(world_x), 3),
            'y': round(float(world_y), 3),
            'yaw': round(float(world_yaw), 3),
            'speed': round(float(speed), 3),
            'active': True,
            'ts': time.time(),
        }

    def _odom_cb(self, msg):
        self._last_odom_rx_time = time.time()
        # Use odom only for velocity; pose comes from AMCL / TF (map frame)
        self.velocity['linear']  = msg.twist.twist.linear.x
        self.velocity['angular'] = msg.twist.twist.angular.z

        # Detect simulation restart (time jump backward > 2.0s) only in sim mode
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.use_sim_time and hasattr(self, '_last_sim_time') and stamp_sec > 0 and self._last_sim_time > 0:
            if stamp_sec < (self._last_sim_time - 2.0):
                logger.warning(f"[bridge] Detected simulation time jump backward ({self._last_sim_time:.2f}s -> {stamp_sec:.2f}s)! Resetting simulation state.")
                self.reset_simulation_state()
        self._last_sim_time = stamp_sec

        # Update velocity always from odom
        self.velocity['linear']  = round(float(msg.twist.twist.linear.x), 3)
        self.velocity['angular'] = round(float(msg.twist.twist.angular.z), 3)

        # Fallback: update pose from odom ONLY if map TF has not been received recently (<2s) and no AMCL
        has_recent_map_tf = (time.time() - getattr(self, '_last_map_tf_time', 0.0)) < 2.0
        if not has_recent_map_tf and not self._amcl_pose_received:
            self.pose['x']   = round(float(msg.pose.pose.position.x), 3)
            self.pose['y']   = round(float(msg.pose.pose.position.y), 3)
            q = msg.pose.pose.orientation
            self.pose['yaw'] = self._quat_to_yaw(q)

    def _amcl_cb(self, msg):
        """AMCL pose — map-frame, highest-confidence source for robot position."""
        self._amcl_pose_received = True
        self._last_amcl_rx_time = time.time()
        self.pose['x']   = round(float(msg.pose.pose.position.x), 3)
        self.pose['y']   = round(float(msg.pose.pose.position.y), 3)
        self.pose['yaw'] = self._quat_to_yaw(msg.pose.pose.orientation)

    def _tf_pose_cb(self):
        """10 Hz TF lookup: map->base_link as authoritative map-frame source."""
        if not _TF2_AVAILABLE or self._tf_buffer is None:
            return
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05)
            )
            t = tf.transform.translation
            self.pose['x']   = round(float(t.x), 3)
            self.pose['y']   = round(float(t.y), 3)
            self.pose['yaw'] = self._quat_to_yaw(tf.transform.rotation)
            self._using_map_tf = True
            self._last_map_tf_time = time.time()
        except Exception:
            self._using_map_tf = False

    def _scan_cb(self, msg):
        self._last_scan_rx_time = time.time()
        self.scan_ranges    = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment
        valid = [r for r in msg.ranges if not math.isnan(r) and not math.isinf(r) and r > 0]
        self.min_obstacle_dist = min(valid) if valid else float('inf')

    def _state_cb(self, msg):
        self._last_state_rx_time = time.time()
        self._has_received_nav_state = True
        self.nav_state = msg.data
        if msg.data == 'ESTOP':
            self._estop_latched = True
        elif self._estop_latched and msg.data in ('IDLE', 'ARRIVED', 'PLANNING', 'NAVIGATING'):
            self._estop_latched = False
        if msg.data in ('IDLE', 'ARRIVED') and not self.active_place_nav:
            self.path_waypoints = []
        if self.active_place_nav:
            self.active_place_nav['nav_state'] = msg.data
            cur_stop = int(self.active_place_nav.get('current_stop') or 1)
            tot_stops = int(self.active_place_nav.get('total_stops') or 1)
            is_seq = bool(self.active_place_nav.get('sequence'))
            if msg.data in ('WHEEL_SLIP', 'MAP_MISMATCH', 'ESTOP', 'MOTOR_STALL', 'OBSTACLE_BLOCKED', 'SCAN_STALE', 'TF_STALE'):
                self.active_place_nav['status'] = msg.data
            elif msg.data == 'ARRIVED':
                if not is_seq or cur_stop >= tot_stops:
                    self.active_place_nav['status'] = 'ARRIVED'
                    self.path_waypoints = []
            elif msg.data == 'IDLE':
                if self.active_place_nav.get('status') in (
                    'NAVIGATING', 'PLANNING', 'YIELDING', 'RECOVERY', 'RECOVERING', 'DETOURING', 'RE_ROUTING'
                ):
                    tx = self.active_place_nav.get('target_x')
                    ty = self.active_place_nav.get('target_y')
                    if tx is not None and ty is not None:
                        d = math.hypot(self.pose['x'] - tx, self.pose['y'] - ty)
                        if d < 0.6 and (not is_seq or cur_stop >= tot_stops):
                            self.active_place_nav['status'] = 'ARRIVED'
                        elif d >= 0.6:
                            self.active_place_nav['status'] = 'FAILED'
                    else:
                        self.active_place_nav['status'] = 'FAILED'
                    self.path_waypoints = []
                elif self.active_place_nav.get('status') == 'ARRIVED':
                    self.path_waypoints = []

    def _loc_status_cb(self, msg):
        try:
            data = json.loads(msg.data)
            self.localization_status = data
            self._loc_status_rx_time = time.time()
        except Exception:
            pass

    def _motor_fault_cb(self, msg):
        try:
            data = json.loads(msg.data)
            self.motor_fault = data
            if isinstance(data, dict) and data.get('fault') == 'MOTOR_STALL':
                self.nav_state = 'MOTOR_STALL'
                if self.active_place_nav:
                    self.active_place_nav['nav_state'] = 'MOTOR_STALL'
                    self.active_place_nav['status'] = 'MOTOR_STALL'
        except Exception:
            pass

    def _sensor_fault_cb(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict) and data.get('sensor'):
                self.sensor_faults[str(data['sensor'])] = data
        except Exception:
            pass

    def get_dispatch_block_error(self) -> Optional[str]:
        if self._estop_latched or self.nav_state == 'ESTOP':
            return 'E-STOP active. Clear E-STOP before dispatching navigation.'
        if self.nav_state in ('WHEEL_SLIP', 'MAP_MISMATCH', 'MOTOR_STALL', 'OBSTACLE_BLOCKED', 'SCAN_STALE', 'TF_STALE'):
            return f'Navigation halted by safety fault ({self.nav_state}). Re-localize or clear fault before dispatching.'
        if isinstance(self.motor_fault, dict) and self.motor_fault.get('fault') == 'MOTOR_STALL':
            return 'Navigation halted by safety fault (MOTOR_STALL). Clear E-STOP before dispatching.'
        loc = self.localization_status
        if loc and not loc.get('verified', True):
            st = loc.get('status', '')
            if st in ('MAP_MISMATCH', 'MAP_MISSING', 'SCAN_MISSING'):
                return loc.get('message') or f'Navigation blocked: localization status is {st}.'
        return None

    def _path_cb(self, msg):
        pts = [
            [round(float(ps.pose.position.x), 3), round(float(ps.pose.position.y), 3)]
            for ps in msg.poses
        ]
        self.path_waypoints = _decimate_path_waypoints(pts, max_points=120)

    def _alert_cb(self, msg):
        self.obstacle_alert = msg.data if msg.data else None

    def _imu_cb(self, msg):
        self._last_imu_rx_time = time.time()
        q = msg.orientation
        # Roll, pitch, yaw from quaternion
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll  = math.atan2(sinr_cosp, cosr_cosp)
        sinp  = 2 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
        yaw   = self._quat_to_yaw(q)
        self.imu = {'roll': round(roll, 4), 'pitch': round(pitch, 4), 'yaw': round(yaw, 4)}

    def _mission_cb(self, msg):
        try:
            self.mission = json.loads(msg.data)
            if self.active_place_nav:
                st = self.mission.get('state')
                if st == 'MISSION_COMPLETE':
                    self.active_place_nav['status'] = 'COMPLETED'
                elif st:
                    self.active_place_nav['status'] = st
                if 'current' in self.mission:
                    cur = int(self.mission['current'] or 0)
                    self.active_place_nav['current_stop'] = cur
                    seq = self.active_place_nav.get('sequence')
                    if isinstance(seq, list) and 1 <= cur <= len(seq):
                        stop = seq[cur - 1]
                        if isinstance(stop, dict):
                            self.active_place_nav['target_place'] = stop.get(
                                'place_name', self.active_place_nav.get('target_place')
                            )
                            self.active_place_nav['target_node'] = stop.get(
                                'node_id', self.active_place_nav.get('target_node')
                            )
                            self.active_place_nav['target_x'] = stop.get('x', self.active_place_nav.get('target_x'))
                            self.active_place_nav['target_y'] = stop.get('y', self.active_place_nav.get('target_y'))
                if 'total' in self.mission:
                    self.active_place_nav['total_stops'] = self.mission['total']
        except Exception:
            pass

    def _explore_status_cb(self, msg):
        status_map = {
            'exploration_started': 'Initializing exploration...',
            'exploration_in_progress': 'Exploring frontier...',
            'exploration_paused': 'Exploration paused',
            'exploration_complete': 'All frontiers explored (Complete)',
            'exploration_stopped': 'Exploration stopped',
            'returning_to_origin': 'Returning to starting pose...',
            'returned_to_origin': 'Returned to starting pose',
        }
        self.explore_raw_status = msg.status
        self.explore_status_label = status_map.get(msg.status, msg.status)
        self.is_exploring = msg.status in ['exploration_started', 'exploration_in_progress']
        self.is_explore_paused = (msg.status == 'exploration_paused')
        mm = globals().get('mapping_mgr')
        if mm is not None and msg.status in ('exploration_complete', 'exploration_stopped') and not self.is_explore_paused:
            mm.run_explore = False
            mm.explore_paused = False

    def _explore_frontiers_cb(self, msg):
        pts = []
        for m in msg.markers:
            m_type = getattr(m, 'type', None)
            if m_type == 2 or (_MARKER_MSGS_AVAILABLE and m_type == Marker.SPHERE):
                pts.append({
                    'id': int(m.id),
                    'x': round(float(m.pose.position.x), 2),
                    'y': round(float(m.pose.position.y), 2),
                    'cost': round(float(getattr(m.scale, 'x', 0.5)), 2)
                })
        self.frontiers = pts
        self.frontiers_count = len(pts)

    def _world_to_map_px(self, wx: float, wy: float) -> Optional[Tuple[int, int]]:
        if self._live_map_width <= 0 or self._live_map_height <= 0 or self._live_map_resolution <= 0:
            return None
        cx = int((wx - self._live_map_origin_x) / self._live_map_resolution)
        cy = int((wy - self._live_map_origin_y) / self._live_map_resolution)
        if 0 <= cx < self._live_map_width and 0 <= cy < self._live_map_height:
            img_x = cx
            img_y = (self._live_map_height - 1) - cy
            return (img_x, img_y)
        return None

    def _map_cb(self, msg: OccupancyGrid):
        """Callback for live /map occupancy grid (from SLAM Toolbox or map_server)."""
        try:
            w = msg.info.width
            h = msg.info.height
            res = msg.info.resolution
            ox = msg.info.origin.position.x
            oy = msg.info.origin.position.y
            raw_copy = None
            clean_b64 = None

            if w > 0 and h > 0 and len(msg.data) == w * h:
                raw_data = np.array(msg.data, dtype=np.int8).reshape((h, w))
                raw_copy = raw_data.copy()

                # -1 = unknown (dark slate), 0 = free (deep blue/black), >50 = occupied (cyan)
                rgb = np.zeros((h, w, 3), dtype=np.uint8)
                rgb[raw_data == -1] = [26, 32, 46]     # unknown
                rgb[raw_data == 0]  = [12, 16, 28]     # free space
                rgb[raw_data > 50]  = [0, 212, 255]    # wall / occupied
                rgb = np.flipud(rgb)
                pil_img = Image.fromarray(rgb)

                clean_buf = io.BytesIO()
                pil_img.save(clean_buf, format='PNG')
                clean_b64 = base64.b64encode(clean_buf.getvalue()).decode()

            with self._map_lock:
                self._live_map_width = w
                self._live_map_height = h
                self._live_map_resolution = res
                self._live_map_origin_x = ox
                self._live_map_origin_y = oy
                self._has_live_map = True
                self._last_map_time = time.time()
                self._map_msg_count += 1
                if raw_copy is not None and clean_b64 is not None:
                    self._last_raw_occupancy = raw_copy
                    self._clean_map_b64 = clean_b64
                    self._live_map_b64 = clean_b64
        except Exception as e:
            self.get_logger().error(f"Error processing /map: {e}")

    # -------- Publisher helpers --------

    def trigger_auto_relocalization(self, timeout_sec: float = 6.0) -> dict:
        if not _STD_SRVS_AVAILABLE or self.auto_localize_client is None:
            return {'ok': False, 'error': 'std_srvs Trigger not available in bridge'}
        if not self.auto_localize_client.wait_for_service(timeout_sec=1.5):
            return {
                'ok': False,
                'error': 'Auto-localizer service (/trigger_auto_relocalization) is not active yet.'
            }
        fut = self.auto_localize_client.call_async(Trigger.Request())
        done_evt = threading.Event()
        fut.add_done_callback(lambda _: done_evt.set())
        if not done_evt.wait(timeout=timeout_sec):
            return {'ok': False, 'error': 'Auto-relocalization request timed out.'}
        try:
            res = fut.result()
            return {'ok': bool(res.success), 'message': res.message}
        except Exception as e:
            return {'ok': False, 'error': str(e)}

    def cancel_nav2_goal(self) -> bool:
        """Send an async CancelGoal request to /navigate_to_pose/_action/cancel_goal if ready."""
        if _CANCEL_GOAL_AVAILABLE and getattr(self, '_nav_cancel_client', None) is not None:
            try:
                if self._nav_cancel_client.service_is_ready():
                    self._nav_cancel_client.call_async(CancelGoal.Request())
                    return True
            except Exception as e:
                logger.debug(f"[bridge] cancel_nav2_goal failed: {e}")
        return False

    def publish_cmd_vel(self, linear: float, angular: float):
        lin = float(linear)
        ang = float(angular)
        if not (math.isfinite(lin) and math.isfinite(ang)):
            lin = 0.0
            ang = 0.0
        is_motor_stall = (
            self.nav_state == 'MOTOR_STALL'
            or (isinstance(self.motor_fault, dict) and self.motor_fault.get('fault') == 'MOTOR_STALL')
        )
        if (self._estop_latched or self.nav_state == 'ESTOP' or is_motor_stall) and (abs(lin) > 1e-4 or abs(ang) > 1e-4):
            return False
        if AMR_MODE == 'hardware':
            limits = _active_teleop_limits()
            min_lin = -limits.get('max_reverse_linear', limits['max_linear'])
            lin = max(min_lin, min(limits['max_linear'], lin))
            ang = max(-limits['max_angular'], min(limits['max_angular'], ang))
        t = Twist()
        t.linear.x  = lin
        t.angular.z = ang
        mm = globals().get('mapping_mgr')
        if AMR_MODE == 'hardware' and mm is not None and mm.is_explore_stack_running():
            self.teleop_mux_pub.publish(t)
        else:
            self.cmd_pub.publish(t)
        return True

    def publish_goal(self, x: float, y: float, yaw: float = 0.0):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation = self._yaw_to_quat(yaw)
        self.goal_pub.publish(ps)

    def publish_explore_resume(self, resume: bool):
        b = Bool()
        b.data = bool(resume)
        self.explore_resume_pub.publish(b)
        if not resume:
            self.is_explore_paused = True
            self.is_exploring = False
            self.explore_raw_status = 'exploration_paused'
            self.explore_status_label = 'Exploration paused'
        else:
            self.is_explore_paused = False
            self.is_exploring = True
            self.explore_raw_status = 'exploration_in_progress'
            self.explore_status_label = 'Exploring frontier...'

    def publish_estop(self, active: bool):
        self._estop_latched = bool(active)
        b = Bool()
        b.data = bool(active)
        self.estop_pub.publish(b)
        if active:
            self.nav_state = 'ESTOP'
            if self.active_place_nav and self.active_place_nav.get('status') not in (
                'ARRIVED', 'COMPLETED', 'CANCELLED', 'FAILED'
            ):
                self.active_place_nav['nav_state'] = 'ESTOP'
                self.active_place_nav['status'] = 'ESTOP'
            try:
                self.cmd_pub.publish(Twist())
                if hasattr(self, 'teleop_mux_pub') and self.teleop_mux_pub is not None:
                    self.teleop_mux_pub.publish(Twist())
            except Exception:
                pass
            mm = globals().get('mapping_mgr')
            if mm is not None and (getattr(mm, 'run_explore', False) or getattr(mm, 'state', None) == 'MAPPING'):
                mm.pause_auto_explore(ros_node=self)
            try:
                self.publish_goal_sequence([])
            except Exception:
                pass
            self.cancel_nav2_goal()
        else:
            self._estop_latched = False
            self.motor_fault = None
            if (
                isinstance(self.localization_status, dict)
                and not self.localization_status.get('verified', True)
                and self.localization_status.get('status') in ('MAP_MISMATCH', 'SCAN_MISSING')
            ):
                self.localization_status = None
            if self.nav_state in ('ESTOP', 'WHEEL_SLIP', 'MAP_MISMATCH', 'MOTOR_STALL', 'OBSTACLE_BLOCKED', 'SCAN_STALE', 'TF_STALE'):
                self.nav_state = 'IDLE'
            if self.active_place_nav and self.active_place_nav.get('status') in (
                'ESTOP', 'WHEEL_SLIP', 'MAP_MISMATCH', 'MOTOR_STALL', 'OBSTACLE_BLOCKED', 'SCAN_STALE', 'TF_STALE'
            ):
                self.active_place_nav['nav_state'] = 'IDLE'
                self.active_place_nav['status'] = 'CANCELLED'

    def publish_initial_pose(self, x: float, y: float, theta: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation = self._yaw_to_quat(theta)
        # Standard AMCL covariance
        cov = [0.0] * 36
        cov[0]  = 0.25   # x
        cov[7]  = 0.25   # y
        cov[35] = 0.0685 # yaw
        msg.pose.covariance = cov
        self.init_pose_pub.publish(msg)

    def publish_goal_sequence(self, nodes: list):
        s = String()
        s.data = json.dumps(nodes)
        self.seq_pub.publish(s)

    def publish_obstacle_cmd_vel(self, linear: float, angular: float):
        t = Twist()
        t.linear.x  = float(linear)
        t.angular.z = float(angular)
        self.obstacle_cmd_pub.publish(t)
        if self.obstacle_pose:
            self.obstacle_pose['speed'] = round(abs(float(linear)), 3)
            self.obstacle_pose['ts'] = time.time()

    def spawn_or_move_obstacle(self, x: float, y: float, yaw: float = 0.0) -> dict:
        """Spawn or relocate dynamic obstacle in Gazebo Harmonic simulation using native gz services."""
        self._obs_spawn_x = float(x)
        self._obs_spawn_y = float(y)
        self._obs_spawn_yaw = float(yaw)

        self.obstacle_pose = {
            'x': round(float(x), 3),
            'y': round(float(y), 3),
            'yaw': round(float(yaw), 3),
            'speed': 0.0,
            'active': True,
            'ts': time.time(),
        }

        # Model SDF path
        sdf_path = _WORKSPACE_ROOT / "src" / "agv_description" / "models" / "dynamic_obstacle" / "model.sdf"
        if not sdf_path.exists():
            sdf_path = _WORKSPACE_ROOT / "install" / "agv_description" / "share" / "agv_description" / "models" / "dynamic_obstacle" / "model.sdf"

        def _worker():
            try:
                # Check if Gazebo Harmonic is running
                pg = subprocess.run(["pgrep", "-f", "gz sim|gz-sim"], capture_output=True, text=True)
                if pg.returncode != 0:
                    logger.info(f"[DynamicObstacle] Gazebo not running. Pose recorded at ({x:.2f}, {y:.2f}).")
                    return

                world = self._get_active_gz_world()
                qz = math.sin(yaw / 2.0)
                qw = math.cos(yaw / 2.0)

                # Remove existing obstacle entity first (takes ~0.05s) to reset odometry & physics momentum
                rem_cmd = [
                    "gz", "service", "-s", f"/world/{world}/remove",
                    "--reqtype", "gz.msgs.Entity",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "1500",
                    "--req", 'name: "dynamic_obstacle", type: MODEL'
                ]
                subprocess.run(rem_cmd, capture_output=True, text=True, timeout=2.0)
                time.sleep(0.1)

                # Spawn dynamic obstacle via native Gazebo service
                create_req = (
                    f'sdf_filename: "{str(sdf_path)}", name: "dynamic_obstacle", '
                    f'pose: {{position: {{x: {x}, y: {y}, z: 0.5}}, orientation: {{z: {qz:.5f}, w: {qw:.5f}}}}}'
                )
                create_cmd = [
                    "gz", "service", "-s", f"/world/{world}/create",
                    "--reqtype", "gz.msgs.EntityFactory",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "3000",
                    "--req", create_req
                ]
                logger.info(f"[DynamicObstacle] Spawning obstacle in world '{world}' at ({x:.2f}, {y:.2f})")
                res = subprocess.run(create_cmd, capture_output=True, text=True, timeout=4.0)

                if res.returncode == 0 and "data: true" in res.stdout:
                    logger.info(f"[DynamicObstacle] Successfully spawned dynamic obstacle in world '{world}' at ({x:.2f}, {y:.2f})")
                else:
                    logger.warning(f"[DynamicObstacle] Create returned: {res.stdout.strip()} {res.stderr.strip()}. Attempting set_pose...")
                    set_req = f'name: "dynamic_obstacle", position: {{x: {x}, y: {y}, z: 0.5}}, orientation: {{z: {qz:.5f}, w: {qw:.5f}}}'
                    set_cmd = [
                        "gz", "service", "-s", f"/world/{world}/set_pose",
                        "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean",
                        "--timeout", "1500",
                        "--req", set_req
                    ]
                    subprocess.run(set_cmd, capture_output=True, text=True, timeout=2.5)
            except Exception as e:
                logger.error(f"[DynamicObstacle] Spawn worker error: {e}")

        threading.Thread(target=_worker, daemon=True).start()
        return {'ok': True, 'msg': f'Dynamic obstacle placed at ({x:.2f}, {y:.2f})', 'obstacle': self.obstacle_pose}

    def remove_obstacle(self) -> dict:
        """Remove dynamic obstacle from simulation."""
        self.obstacle_pose = None
        self._obs_spawn_x = None
        self._obs_spawn_y = None
        self._obs_spawn_yaw = 0.0

        def _worker():
            try:
                world = self._get_active_gz_world()
                rem_cmd = [
                    "gz", "service", "-s", f"/world/{world}/remove",
                    "--reqtype", "gz.msgs.Entity",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "1500",
                    "--req", 'name: "dynamic_obstacle", type: MODEL'
                ]
                res = subprocess.run(rem_cmd, capture_output=True, text=True, timeout=2.5)
                logger.info(f"[DynamicObstacle] Removed dynamic obstacle entity from Gazebo world '{world}': {res.stdout.strip()}")
            except Exception as e:
                logger.warning(f"[DynamicObstacle] Remove obstacle error: {e}")

        threading.Thread(target=_worker, daemon=True).start()
        return {'ok': True, 'msg': 'Dynamic obstacle removed from simulation'}

    def set_active_graph(self, graph_dict: dict):
        map_name = graph_dict.get('map_name', self.active_map_name)
        cached = {
            'nodes': graph_dict.get('nodes', []),
            'edges': graph_dict.get('edges', []),
            'places': graph_dict.get('places', []),
            'total_nodes': graph_dict.get('total_nodes', len(graph_dict.get('nodes', []))),
            'total_edges': graph_dict.get('total_edges', len(graph_dict.get('edges', []))),
            'map_name': map_name,
            'metrics': graph_dict.get('metrics', {}),
            'vis_image_b64': graph_dict.get('vis_image_b64', None),
        }
        self._cached_graphs[map_name] = cached
        if map_name == self.active_map_name:
            self._cached_graph = cached

    def set_active_map(self, map_name: str):
        target_name = validate_identifier(map_name, "map_name")
        found_asset = _find_map_file(target_name, ('.yaml', '_graph.json', '.png', '.pgm'))
        if not found_asset:
            raise FileNotFoundError(f"Map '{target_name}' not found on disk.")

        self.active_map_name = target_name
        # Pre-cache graph for active map
        self.get_graph_data(target_name)

        # Synchronize active graph by its own name to mode-appropriate directories without overwriting warehouse_graph.json
        src_graph = _find_map_file(target_name, ('_graph.json', '.json'))
        if src_graph and src_graph.exists():
            for d in _mode_sync_dirs():
                if d.exists():
                    dest_graph = _target_in_map_dir(d, src_graph.name)
                    dest_graph.parent.mkdir(parents=True, exist_ok=True)
                    if src_graph.resolve() == dest_graph.resolve():
                        continue
                    try:
                        shutil.copy2(src_graph, dest_graph)
                    except Exception as e:
                        self.get_logger().warning(f"Could not sync graph to {dest_graph}: {e}")

    def get_graph_data(self, map_name: Optional[str] = None, include_vis: bool = False) -> dict:
        target_name = validate_identifier(map_name or self.active_map_name or _default_map_for_mode(AMR_MODE), "map_name")
        graph_path = _find_map_file(target_name, ('_graph.json', '.json'))
        if (graph_path is None or not graph_path.exists()) and target_name == 'warehouse':
            graph_path = _find_map_file('warehouse', ('_graph.json', '.json'))

        cur_mtime_ns = None
        if graph_path and graph_path.exists():
            try:
                cur_mtime_ns = graph_path.stat().st_mtime_ns
            except Exception:
                cur_mtime_ns = None

        cached = self._cached_graphs.get(target_name)
        if cached is not None:
            cached_mtime = cached.get('_mtime_ns')
            if cached_mtime is None or cur_mtime_ns is None or cached_mtime == cur_mtime_ns:
                if include_vis and cached.get('vis_image_b64') is None:
                    vis_path = _find_map_file(target_name, ('_graph_vis.png', '_vis.png'))
                    if vis_path and vis_path.exists():
                        try:
                            with open(vis_path, 'rb') as img_f:
                                cached['vis_image_b64'] = base64.b64encode(img_f.read()).decode('utf-8')
                        except Exception:
                            pass
                if include_vis:
                    return {k: v for k, v in cached.items() if k != '_mtime_ns'}
                return {k: v for k, v in cached.items() if k not in ('vis_image_b64', '_mtime_ns')}

        if graph_path and graph_path.exists():
            try:
                with open(graph_path, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                nodes = raw.get('nodes', [])
                edges = raw.get('edges', [])
                places = raw.get('places', [])
                vis_b64 = None
                if include_vis:
                    vis_path = _find_map_file(target_name, ('_graph_vis.png', '_vis.png'))
                    if vis_path and vis_path.exists():
                        try:
                            with open(vis_path, 'rb') as img_f:
                                vis_b64 = base64.b64encode(img_f.read()).decode('utf-8')
                        except Exception:
                            pass
                graph_data = {
                    'nodes': nodes,
                    'edges': edges,
                    'places': places,
                    'total_nodes': len(nodes),
                    'total_edges': len(edges),
                    'vis_image_b64': vis_b64,
                    'map_name': target_name,
                    '_mtime_ns': cur_mtime_ns,
                }
                self._cached_graphs[target_name] = graph_data
                if target_name == self.active_map_name:
                    self._cached_graph = graph_data
                if include_vis:
                    return {k: v for k, v in graph_data.items() if k != '_mtime_ns'}
                return {k: v for k, v in graph_data.items() if k not in ('vis_image_b64', '_mtime_ns')}
            except Exception as e:
                self.get_logger().error(f"Failed to load graph for {target_name}: {e}")
                return {'nodes': [], 'edges': [], 'places': [], 'total_nodes': 0, 'total_edges': 0, 'map_name': target_name}

        return {'nodes': [], 'edges': [], 'places': [], 'total_nodes': 0, 'total_edges': 0, 'map_name': target_name}

    def get_live_map_info(self) -> dict:
        with self._map_lock:
            return {
                'width': self._live_map_width,
                'height': self._live_map_height,
                'resolution': float(self._live_map_resolution),
                'origin_x': float(self._live_map_origin_x),
                'origin_y': float(self._live_map_origin_y),
                'msg_count': self._map_msg_count,
                'last_update': round(self._last_map_time, 2)
            }

    def get_live_map_image_b64(self, clean: bool = False) -> Optional[str]:
        with self._map_lock:
            if clean and self._clean_map_b64:
                return self._clean_map_b64
            return self._live_map_b64

    def get_map_verification_data(self) -> dict:
        with self._map_lock:
            if not self._has_live_map or self._last_raw_occupancy is None:
                return {'has_map': False, 'error': 'No map data available yet'}
            w = self._live_map_width
            h = self._live_map_height
            res = float(self._live_map_resolution)
            ox = float(self._live_map_origin_x)
            oy = float(self._live_map_origin_y)
            raw = self._last_raw_occupancy.copy()
            clean_b64 = self._clean_map_b64
            live_b64 = self._live_map_b64
            msg_count = self._map_msg_count

        total_cells = w * h
        free_cells = int(np.sum(raw == 0))
        occupied_cells = int(np.sum(raw > 50))
        unknown_cells = int(np.sum(raw == -1))

        free_area_sqm = round(free_cells * (res ** 2), 2)
        occupied_area_sqm = round(occupied_cells * (res ** 2), 2)
        total_area_sqm = round(total_cells * (res ** 2), 2)
        coverage_pct = round(((free_cells + occupied_cells) / max(1, total_cells)) * 100, 1)

        has_free_space = free_cells > 50
        has_obstacles = occupied_cells > 10
        is_valid = has_free_space and has_obstacles

        return {
            'has_map': True,
            'width': w,
            'height': h,
            'resolution': res,
            'origin_x': round(ox, 3),
            'origin_y': round(oy, 3),
            'real_width_m': round(w * res, 2),
            'real_height_m': round(h * res, 2),
            'total_cells': total_cells,
            'free_cells': free_cells,
            'occupied_cells': occupied_cells,
            'unknown_cells': unknown_cells,
            'free_area_sqm': free_area_sqm,
            'occupied_area_sqm': occupied_area_sqm,
            'total_area_sqm': total_area_sqm,
            'coverage_pct': coverage_pct,
            'has_free_space': has_free_space,
            'has_obstacles': has_obstacles,
            'is_valid': is_valid,
            'health_status': 'PASS' if is_valid else 'WARNING',
            'clean_image_b64': clean_b64,
            'overlay_image_b64': live_b64,
            'map_msg_count': msg_count
        }

    # -------- Snapshot --------

    def telemetry_snapshot(self, compact: bool = False) -> dict:
        obs_dist = self.min_obstacle_dist if not math.isinf(self.min_obstacle_dist) else None
        # Downsample scan to ~72 points (every ~5°) for the app & scale angle_inc by step
        scan_ds: List[float] = []
        scan_step = 1
        if self.scan_ranges:
            scan_step = max(1, len(self.scan_ranges) // 72)
            for i in range(0, len(self.scan_ranges), scan_step):
                r = self.scan_ranges[i]
                scan_ds.append(round(r, 3) if not (math.isnan(r) or math.isinf(r)) else 0.0)
        dyn_obs = None
        if getattr(self, 'obstacle_pose', None):
            dyn_obs = dict(self.obstacle_pose)
            rx = self.pose.get('x', 0.0)
            ry = self.pose.get('y', 0.0)
            d_robot = math.hypot(dyn_obs['x'] - rx, dyn_obs['y'] - ry)
            dyn_obs['dist_to_robot'] = round(d_robot, 2)
            if d_robot < 0.85:
                dyn_obs['avoidance_status'] = 'TACTICAL_EVASION'
            elif d_robot < 1.5:
                dyn_obs['avoidance_status'] = 'PROXIMITY_SLOWDOWN'
            elif d_robot < 2.5:
                dyn_obs['avoidance_status'] = 'DETECTED'
            else:
                dyn_obs['avoidance_status'] = 'CLEAR'

        now = time.time()
        scan_alive = (now - getattr(self, '_last_scan_rx_time', 0.0)) < 2.5
        odom_alive = (now - getattr(self, '_last_odom_rx_time', 0.0)) < 2.5
        imu_alive = (now - getattr(self, '_last_imu_rx_time', 0.0)) < 2.5
        sensors_ready = scan_alive and odom_alive and (imu_alive if AMR_MODE == 'hardware' else True)
        map_tf_locked = bool(self._using_map_tf and (now - getattr(self, '_last_map_tf_time', 0.0)) < 2.5)
        amcl_alive = bool(self._amcl_pose_received and (now - getattr(self, '_last_amcl_rx_time', 0.0)) < 5.0)
        external_nav_active = bool(
            getattr(self, '_has_received_nav_state', False)
            and (scan_alive or map_tf_locked or (now - getattr(self, '_last_amcl_rx_time', 0.0)) < 5.0)
        )
        teleop_limits = HW_TELEOP_LIMITS if AMR_MODE == 'hardware' else SIM_TELEOP_LIMITS
        mapping_limits = HW_MAPPING_TELEOP_LIMITS if AMR_MODE == 'hardware' else SIM_TELEOP_LIMITS
        pi_ssh_snap = (
            pi_remote_mgr.get_cached_status(sensors_ready=sensors_ready)
            if (AMR_MODE == 'hardware' and 'pi_remote_mgr' in globals())
            else None
        )

        snap = {
            'mode':            AMR_MODE,
            'pi_ip':           AMR_PI_IP,
            'use_sim_time':    self.use_sim_time,
            'estop_active':    bool(self._estop_latched or self.nav_state == 'ESTOP'),
            'hardware_link': {
                'pi_ip':               AMR_PI_IP,
                'local_pi':            _is_local_pi(AMR_PI_IP),
                'scan_alive':          scan_alive,
                'odom_alive':          odom_alive,
                'imu_alive':           imu_alive,
                'sensors_ready':       sensors_ready,
                'sensor_faults':       dict(getattr(self, 'sensor_faults', {})),
                'map_tf_locked':       map_tf_locked,
                'amcl_localized':      amcl_alive or map_tf_locked,
                'external_nav_active': external_nav_active,
                'loc_verified':        bool(self.localization_status.get('verified', True)) if self.localization_status else (amcl_alive or map_tf_locked),
                'clock_synced':        pi_ssh_snap.get('clock_synced') if pi_ssh_snap else None,
                'clock_sync_at':       pi_ssh_snap.get('clock_sync_at') if pi_ssh_snap else None,
                'clock_skew_ms':       pi_ssh_snap.get('clock_skew_ms') if pi_ssh_snap else None,
                'clock_sync_warning':  pi_ssh_snap.get('clock_sync_warning') if pi_ssh_snap else None,
                'pi_ssh':              pi_ssh_snap,
            },
            'localization_status': self.localization_status,
            'motor_fault':         self.motor_fault,
            'pose':            self.pose,
            'velocity':        self.velocity,
            'min_obstacle_dist': round(obs_dist, 3) if obs_dist is not None else None,
            'nav_state':       self.nav_state,
            'path':            _decimate_path_waypoints(self.path_waypoints, max_points=120),
            'obstacle_alert':  self.obstacle_alert,
            'imu':             self.imu,
            'mission':         self.mission,
            'active_map':      getattr(self, 'active_map_name', _default_map_for_mode(AMR_MODE)),
            'active_place_nav': getattr(self, 'active_place_nav', None),
            'dynamic_obstacle': dyn_obs if AMR_MODE == 'sim' else None,
            'scan':            scan_ds,
            'scan_angle_min':  round(self.scan_angle_min, 4),
            'scan_angle_inc':  round(self.scan_angle_inc * scan_step, 5),
            'mapping':         mapping_mgr.get_status(self._has_live_map, self.get_live_map_info(), ros_node=self),
            'system_status':   system_mgr.get_status() if 'system_mgr' in globals() else {},
            'lease':           lease_mgr.get_status(),
            'ts':              round(now, 3),
        }
        if compact:
            return _trim_ws_telemetry_payload(snap)
        snap['limits'] = teleop_limits
        snap['mapping_limits'] = mapping_limits
        snap['nav_limits'] = HW_NAV_LIMITS if AMR_MODE == 'hardware' else None
        return snap

    def ws_telemetry_snapshot(self) -> dict:
        try:
            return self.telemetry_snapshot(compact=True)
        except TypeError:
            return _trim_ws_telemetry_payload(self.telemetry_snapshot())

    # -------- Map PNG with robot overlay --------

    def get_map_image_b64(self, map_name: Optional[str] = None, clean: bool = False) -> Optional[str]:
        """Return base64-encoded JPEG of map PNG (clean or with robot dot overlaid)."""
        target = validate_identifier(map_name or self.active_map_name or 'hospital_map', "map_name")
        img_path = resolve_map_image_path(target)
        if not img_path or not img_path.exists():
            return None

        try:
            from PIL import Image, ImageDraw
            img = Image.open(img_path).convert('RGBA')
            if not clean:
                draw = ImageDraw.Draw(img)

                # Robot position dot (red circle)
                cx, cy = world_to_pixel(self.pose['x'], self.pose['y'], map_name=target)
                r = 6
                draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(255, 60, 60, 230))

                # Robot heading line
                length = 16
                yaw = self.pose['yaw']
                ex = int(cx + length * math.cos(yaw))
                ey = int(cy - length * math.sin(yaw))
                draw.line([cx, cy, ex, ey], fill=(255, 200, 0, 220), width=3)

                # Path overlay (magenta polyline)
                if len(self.path_waypoints) >= 2:
                    pix_path = [world_to_pixel(p[0], p[1], map_name=target) for p in self.path_waypoints]
                    draw.line(pix_path, fill=(255, 80, 220, 200), width=2)

            buf = io.BytesIO()
            img.convert('RGB').save(buf, format='JPEG', quality=85)
            return base64.b64encode(buf.getvalue()).decode()
        except Exception as e:
            self.get_logger().warning(f"Error drawing map overlay for {target}: {e}")
            try:
                with open(img_path, 'rb') as f:
                    return base64.b64encode(f.read()).decode()
            except Exception:
                return None

    # -------- Utils --------

    @staticmethod
    def _quat_to_yaw(q) -> float:
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _yaw_to_quat(yaw: float):
        q = Quaternion()
        q.w = math.cos(yaw / 2)
        q.z = math.sin(yaw / 2)
        return q


# ---------------------------------------------------------------------------
# FastAPI app
# ---------------------------------------------------------------------------

app  = FastAPI(title='AMR Control Bridge', version='2.0')
node: Optional[AmrBridgeNode] = None

_LEASE_PROTECTED_EXACT = {
    ("POST", "/api/estop/clear"),
    ("POST", "/api/goal"),
    ("POST", "/api/goal_sequence"),
    ("POST", "/api/initial_pose"),
    ("POST", "/api/localization/auto"),
    ("POST", "/api/system/start"),
    ("POST", "/api/system/stop"),
    ("POST", "/api/hardware/pi/start"),
    ("POST", "/api/hardware/pi/stop"),
    ("POST", "/api/mode"),
    ("POST", "/api/map/active"),
    ("POST", "/api/gui/launch"),
    ("POST", "/api/mapping/start"),
    ("POST", "/api/mapping/stop"),
    ("POST", "/api/mapping/redo"),
    ("POST", "/api/mapping/explore/start"),
    ("POST", "/api/mapping/explore/pause"),
    ("POST", "/api/mapping/explore/resume"),
    ("POST", "/api/mapping/explore/stop"),
    ("POST", "/api/mapping/save"),
    ("POST", "/api/mapping/graph/extract"),
    ("POST", "/api/mapping/places/save"),
    ("POST", "/api/mapping/navigation/dispatch_place"),
    ("POST", "/api/mapping/navigation/dispatch_sequence"),
    ("POST", "/api/mapping/navigation/cancel"),
    ("POST", "/api/obstacle/cmd_vel"),
    ("POST", "/api/obstacle/spawn"),
    ("POST", "/api/obstacle/remove"),
}


def _resolve_lease_identity(request_or_ws: Any) -> Tuple[str, str, str]:
    headers = getattr(request_or_ws, "headers", {}) or {}
    raw_cid = (headers.get("x-amr-client-id") or "").strip()
    if not raw_cid:
        try:
            raw_cid = (request_or_ws.query_params.get("client_id") or "").strip()
        except Exception:
            raw_cid = ""
    client_obj = getattr(request_or_ws, "client", None)
    client_ip = getattr(client_obj, "host", None) or "unknown"
    if raw_cid and re.fullmatch(r"[A-Za-z0-9_.:-]{4,80}", raw_cid):
        holder_id = raw_cid
    else:
        safe_ip = re.sub(r"[^A-Za-z0-9_.:-]", "_", client_ip)
        holder_id = f"client_{safe_ip}"
    holder_label = f"operator ({client_ip})"
    return holder_id, holder_label, client_ip


def _is_lease_protected_route(method: str, norm_path: str) -> bool:
    if (method, norm_path) in _LEASE_PROTECTED_EXACT:
        return True
    if method == "DELETE" and norm_path.startswith("/api/mapping/places/"):
        return True
    return False


def _attach_cors_headers(resp: Response, origin: Optional[str]) -> Response:
    if origin:
        resp.headers["Access-Control-Allow-Origin"] = origin
        resp.headers["Vary"] = "Origin"
    return resp


@app.middleware("http")
async def _security_and_lease_middleware(request: Request, call_next):
    raw_path = request.url.path or "/"
    collapsed = re.sub(r"/+", "/", raw_path)
    norm_path = posixpath.normpath(collapsed)
    if not norm_path.startswith("/"):
        norm_path = "/" + norm_path
    method = request.method.upper()

    origin = request.headers.get("origin")
    req_host = request.headers.get("host")
    if origin is not None and not _is_allowed_origin(origin, req_host):
        return JSONResponse({"ok": False, "error": "Origin not allowed"}, status_code=403)

    if method == "OPTIONS":
        preflight = Response(status_code=204)
        if origin is not None:
            preflight.headers["Access-Control-Allow-Origin"] = origin
            preflight.headers["Vary"] = "Origin"
            preflight.headers["Access-Control-Allow-Methods"] = "GET, POST, DELETE, OPTIONS"
            preflight.headers["Access-Control-Allow-Headers"] = "Content-Type, X-AMR-Client-Id"
            preflight.headers["Access-Control-Max-Age"] = "600"
        return preflight

    is_api_surface = (
        norm_path == "/api"
        or norm_path.startswith("/api/")
        or norm_path == "/ws"
        or norm_path.startswith("/ws/")
    )

    if is_api_surface:
        holder_id, holder_label, client_ip = _resolve_lease_identity(request)
        if _is_lease_protected_route(method, norm_path):
            ok_lease, err_lease, lease_snap = lease_mgr.acquire_or_check(
                holder_id=holder_id,
                holder_label=holder_label,
                holder_ip=client_ip,
                sid="",
                force=False,
            )
            if not ok_lease:
                return _attach_cors_headers(
                    JSONResponse(
                        {
                            "ok": False,
                            "error": err_lease,
                            "lease_conflict": True,
                            "lease": lease_snap,
                        },
                        status_code=409,
                    ),
                    origin,
                )

        ctx_token = _CURRENT_CLIENT_CTX.set(
            {
                "holder_id": holder_id,
                "holder_label": holder_label,
                "client_ip": client_ip,
            }
        )
        try:
            response = await call_next(request)
        finally:
            _CURRENT_CLIENT_CTX.reset(ctx_token)
        return _attach_cors_headers(response, origin)

    response = await call_next(request)
    return _attach_cors_headers(response, origin)

# -------- Pydantic models --------

class LeaseAcquireRequest(BaseModel):
    force: bool = False

class CmdVelRequest(BaseModel):
    linear:  float = 0.0
    angular: float = 0.0

class SpawnObstacleRequest(BaseModel):
    x:   float
    y:   float
    yaw: float = 0.0
    name: str = 'dynamic_obstacle'

class GoalRequest(BaseModel):
    x:   float
    y:   float
    yaw: float = 0.0

class InitialPoseRequest(BaseModel):
    x:     float
    y:     float
    theta: float = 0.0

class GoalSequenceRequest(BaseModel):
    nodes: list

class SystemStartRequest(BaseModel):
    map_name: Optional[str] = None
    world: Optional[str] = None
    headless: bool = True
    use_rviz: bool = False
    auto_start_pi: bool = False
    stop_pi_on_stop: bool = False
    use_bt: bool = False
    enable_ml_perception: bool = False
    enable_ml_drift: bool = False
    enable_rl_mppi_tuner: bool = False
    enable_congestion_aware_routing: bool = False


class SystemStopRequest(BaseModel):
    stop_pi: Optional[bool] = None

class StartMappingRequest(BaseModel):
    map_name: Optional[str] = None
    world: Optional[str] = 'hospital.world'
    run_explore: bool = False
    headless: bool = True
    use_rviz: bool = False
    auto_start_pi: bool = False
    stop_pi_on_stop: bool = False


class MappingStopRequest(BaseModel):
    stop_pi: Optional[bool] = None

class GuiLaunchRequest(BaseModel):
    app: str = "rviz"  # "rviz" | "gazebo"
    mode: Optional[str] = None  # "nav" | "explore"

class SaveMapRequest(BaseModel):
    map_name: Optional[str] = None

class ExtractGraphRequest(BaseModel):
    map_name: Optional[str] = None
    robot_radius: float = 0.11
    safety_margin: float = 0.09
    search_radius: float = 2.0
    step_corridor: float = 0.15
    step_medium: float = 0.18
    step_open: float = 0.30
    use_ml_segmentation: bool = False
    use_congestion_costs: bool = False
    congestion_weight: float = 1.0

class PlanRouteRequest(BaseModel):
    start_node: str
    goal_node: str
    map_name: Optional[str] = None

class NamedPlace(BaseModel):
    id: str
    name: str
    node_id: str
    type: Optional[str] = "place"
    x: float = 0.0
    y: float = 0.0
    px: int = 0
    py: int = 0
    theta: Optional[float] = 0.0
    icon: Optional[str] = "📍"
    color: Optional[str] = "#06b6d4"
    description: Optional[str] = ""


class SavePlacesRequest(BaseModel):
    map_name: Optional[str] = None
    places: List[NamedPlace]


class DispatchPlaceRequest(BaseModel):
    place_id: Optional[str] = None
    place_name: str
    node_id: str
    x: float
    y: float
    yaw: Optional[float] = 0.0
    map_name: Optional[str] = None


class DispatchSequenceRequest(BaseModel):
    places: List[DispatchPlaceRequest]
    map_name: Optional[str] = None


class SetActiveMapRequest(BaseModel):
    map_name: str


class ModeSwitchRequest(BaseModel):
    mode: str  # 'sim' | 'hardware'
    pi_ip: Optional[str] = None


# -------- Motion Lease endpoints --------


@app.get('/api/lease')
async def get_lease_status():
    return {'ok': True, 'lease': lease_mgr.get_status()}


@app.post('/api/lease/acquire')
async def post_lease_acquire(request: Request, req: LeaseAcquireRequest = LeaseAcquireRequest()):
    ctx = _CURRENT_CLIENT_CTX.get()
    if ctx:
        holder_id, holder_label, client_ip = ctx["holder_id"], ctx["holder_label"], ctx["client_ip"]
    else:
        holder_id, holder_label, client_ip = _resolve_lease_identity(request)
    ok, err, snap = lease_mgr.acquire_or_check(
        holder_id=holder_id,
        holder_label=holder_label,
        holder_ip=client_ip,
        sid="",
        force=bool(req.force),
    )
    if not ok:
        return JSONResponse({'ok': False, 'error': err, 'lease_conflict': True, 'lease': snap}, status_code=409)
    return {'ok': True, 'lease': snap}


@app.post('/api/lease/release')
async def post_lease_release(request: Request):
    ctx = _CURRENT_CLIENT_CTX.get()
    if ctx:
        holder_id = ctx["holder_id"]
    else:
        holder_id, _, _ = _resolve_lease_identity(request)
    ok, err, snap = lease_mgr.release(
        holder_id=holder_id,
        sid="",
        force=False,
    )
    if not ok:
        return JSONResponse({'ok': False, 'error': err, 'lease_conflict': True, 'lease': snap}, status_code=409)
    return {'ok': True, 'lease': snap}


# -------- REST endpoints --------

@app.get('/api/mode')
async def get_mode():
    return {
        'ok': True,
        'mode': AMR_MODE,
        'pi_ip': AMR_PI_IP,
        'local_pi': _is_local_pi(AMR_PI_IP),
        'use_sim_time': (AMR_MODE == 'sim'),
        'teleop_limits': HW_TELEOP_LIMITS if AMR_MODE == 'hardware' else SIM_TELEOP_LIMITS,
        'mapping_limits': HW_MAPPING_TELEOP_LIMITS if AMR_MODE == 'hardware' else SIM_TELEOP_LIMITS,
        'nav_limits': HW_NAV_LIMITS if AMR_MODE == 'hardware' else None,
    }


@app.post('/api/mode')
async def post_mode(req: ModeSwitchRequest):
    """Switch between 'sim' and 'hardware' cleanly by re-execing the bridge process with fresh DDS env."""
    global _PENDING_REEXEC
    target_mode = (req.mode or '').strip().lower()
    if target_mode in ('hw', 'hardware'):
        target_mode = 'hardware'
    elif target_mode in ('sim', 'simulation'):
        target_mode = 'sim'
    else:
        return JSONResponse({'ok': False, 'error': f"Invalid mode '{req.mode}'. Expected 'sim' or 'hardware'."}, status_code=400)

    raw_pi_ip = (req.pi_ip or AMR_PI_IP or DEFAULT_PI_IP).strip()
    try:
        target_pi_ip = validate_pi_ip(raw_pi_ip)
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)

    if target_mode == AMR_MODE and target_pi_ip == AMR_PI_IP:
        return {'ok': True, 'mode': AMR_MODE, 'pi_ip': AMR_PI_IP, 'restarting': False}

    _PENDING_REEXEC = (target_mode, target_pi_ip)
    if node is not None:
        node._bridge_teleop_nonzero = False
        try:
            node.publish_cmd_vel(0.0, 0.0)
        except Exception:
            pass
        try:
            node.publish_estop(True)
        except Exception:
            pass
    _SHUTDOWN_FLAG.set()

    def _trigger_reexec():
        time.sleep(0.15)
        try:
            system_mgr.stop()
        except Exception:
            pass
        try:
            mapping_mgr.stop()
        except Exception:
            pass
        if _UVICORN_SERVER is not None:
            _UVICORN_SERVER.should_exit = True

    threading.Thread(target=_trigger_reexec, daemon=True).start()
    return {
        'ok': True,
        'mode': target_mode,
        'pi_ip': target_pi_ip,
        'restarting': True,
        'message': f"Switching bridge to {target_mode.upper()} mode..."
    }

_RESPONSE_CACHE_LOCK = threading.Lock()
_MAP_IMG_CACHE: Dict[tuple, Tuple[float, str]] = {}
_LIVE_MAP_IMG_CACHE: Dict[tuple, Tuple[float, Optional[str]]] = {}
_SAVED_MAPS_CACHE: Dict[str, Any] = {'ts': 0.0, 'key': None, 'data': None}


def _invalidate_saved_maps_cache():
    with _RESPONSE_CACHE_LOCK:
        _SAVED_MAPS_CACHE['ts'] = 0.0
        _SAVED_MAPS_CACHE['key'] = None
        _SAVED_MAPS_CACHE['data'] = None


def _saved_maps_mtime_signature() -> tuple:
    """Fast directory/file mtime fingerprint for map directories (zero YAML/JSON/PIL reads)."""
    sig_parts = []
    for base_dir in (_HW_MAPS_DIR, _SIM_MAPS_DIR):
        if not base_dir.exists():
            sig_parts.append((str(base_dir), None))
            continue
        for sub in ("", "yaml", "json", "pgm", "png"):
            d = base_dir / sub if sub else base_dir
            if not d.is_dir():
                continue
            try:
                d_stat = d.stat()
                entries = []
                with os.scandir(d) as it:
                    for ent in it:
                        if ent.is_file() and ent.name.endswith((".yaml", ".yml", ".json", ".pgm", ".png")):
                            st = ent.stat()
                            entries.append((ent.name, st.st_mtime_ns, st.st_size))
                entries.sort()
                sig_parts.append((str(d), d_stat.st_mtime_ns, tuple(entries)))
            except Exception:
                sig_parts.append((str(d), -1))
    return tuple(sig_parts)


def _is_not_modified(request: Request, etag: str, mtime_sec: Optional[float] = None) -> bool:
    inm = (request.headers.get("if-none-match") or "").strip()
    if inm:
        if inm == "*":
            return True
        clean_etag = etag.strip()
        if clean_etag.startswith("W/"):
            clean_etag = clean_etag[2:].strip()
        for tok in inm.split(","):
            cand = tok.strip()
            if cand.startswith("W/"):
                cand = cand[2:].strip()
            if cand == clean_etag:
                return True
        return False
    ims = (request.headers.get("if-modified-since") or "").strip()
    if ims and mtime_sec is not None:
        try:
            ims_dt = parsedate_to_datetime(ims)
            if int(mtime_sec) <= int(ims_dt.timestamp()):
                return True
        except Exception:
            pass
    return False


def _http_cache_headers_for_stat(st: os.stat_result, suffix: str = "") -> Tuple[Dict[str, str], str, float]:
    etag = f'"{st.st_mtime_ns:x}-{st.st_size:x}{suffix}"'
    headers = {
        "ETag": etag,
        "Last-Modified": formatdate(st.st_mtime, usegmt=True),
        "Cache-Control": "private, max-age=0, must-revalidate",
    }
    return headers, etag, st.st_mtime


def _handle_teleop_cmd(linear: float, angular: float) -> Tuple[bool, Optional[str]]:
    """Apply E-STOP/MOTOR_STALL check, auto-explore pause on manual takeover, and publish /cmd_vel."""
    if node is None:
        return True, None
    try:
        lin = float(linear)
        ang = float(angular)
    except (TypeError, ValueError):
        lin = 0.0
        ang = 0.0
    if not (math.isfinite(lin) and math.isfinite(ang)):
        node._bridge_teleop_nonzero = False
        node.publish_cmd_vel(0.0, 0.0)
        return False, 'Non-finite cmd_vel rejected; motors zeroed.'
    is_nonzero = abs(lin) > 1e-4 or abs(ang) > 1e-4
    is_motor_stall = (
        getattr(node, 'nav_state', None) == 'MOTOR_STALL'
        or (isinstance(getattr(node, 'motor_fault', None), dict) and node.motor_fault.get('fault') == 'MOTOR_STALL')
    )
    if (node._estop_latched or getattr(node, 'nav_state', None) == 'ESTOP') and is_nonzero:
        return False, 'E-STOP active. Clear E-STOP before driving.'
    if is_motor_stall and is_nonzero:
        return False, 'MOTOR_STALL latched. Clear fault before driving.'
    explore_actively_running = (
        mapping_mgr.run_explore
        or (getattr(node, 'is_exploring', False) and not getattr(node, 'is_explore_paused', False))
    ) and not mapping_mgr.explore_paused
    if is_nonzero and explore_actively_running:
        mapping_mgr.pause_auto_explore(ros_node=node)
        if hasattr(node, 'cancel_nav2_goal'):
            node.cancel_nav2_goal()
    if is_nonzero:
        node._bridge_teleop_nonzero = True
        node._last_bridge_teleop_nonzero_ts = time.monotonic()
    else:
        node._bridge_teleop_nonzero = False
    node.publish_cmd_vel(lin, ang)
    return True, None


@app.get('/api/status')
async def get_status():
    if node is None:
        return {'error': 'ROS node not ready'}
    return await asyncio.to_thread(node.telemetry_snapshot)

@app.get('/api/map/active')
async def get_active_map():
    curr = node.active_map_name if node else 'hospital_map'
    return {'ok': True, 'active_map': curr}

@app.post('/api/map/active')
async def post_active_map(req: SetActiveMapRequest):
    if not node:
        return JSONResponse({'ok': False, 'error': 'ROS node not ready'}, status_code=503)
    try:
        clean_name = validate_identifier(req.map_name, "map_name")
        await asyncio.to_thread(node.set_active_map, clean_name)
        _invalidate_saved_maps_cache()
        return {'ok': True, 'active_map': node.active_map_name}
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    except Exception as e:
        return JSONResponse({'ok': False, 'error': str(e)}, status_code=400)

@app.get('/api/map')
async def get_map(map_name: Optional[str] = None, clean: bool = False):
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    try:
        target = validate_identifier(map_name or node.active_map_name or 'hospital_map', "map_name")
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    pose = node.pose or {}
    cache_key = (
        target,
        bool(clean),
        0 if clean else round(float(pose.get('x', 0.0)), 2),
        0 if clean else round(float(pose.get('y', 0.0)), 2),
        0 if clean else round(float(pose.get('yaw', 0.0)), 2),
        0 if clean else len(node.path_waypoints),
    )
    now_m = time.monotonic()
    with _RESPONSE_CACHE_LOCK:
        cached = _MAP_IMG_CACHE.get(cache_key)
        if cached and (now_m - cached[0]) < 1.0:
            return {'image': cached[1], 'encoding': 'jpeg/base64', 'map_name': target}

    data = await asyncio.to_thread(node.get_map_image_b64, target, clean=clean)
    if data is None:
        return JSONResponse({'error': f'Map image for {target} not found'}, status_code=404)
    with _RESPONSE_CACHE_LOCK:
        if len(_MAP_IMG_CACHE) > 24:
            _MAP_IMG_CACHE.clear()
        _MAP_IMG_CACHE[cache_key] = (time.monotonic(), data)
    return {'image': data, 'encoding': 'jpeg/base64', 'map_name': target}

@app.post('/api/cmd_vel')
async def post_cmd_vel(req: CmdVelRequest):
    ctx = _CURRENT_CLIENT_CTX.get()
    if ctx:
        is_nonzero_req = (
            (not (math.isfinite(req.linear) and math.isfinite(req.angular)))
            or abs(req.linear) > 1e-4
            or abs(req.angular) > 1e-4
        )
        ok_lease, err_lease, lease_snap = lease_mgr.acquire_or_check(
            holder_id=ctx["holder_id"],
            holder_label=ctx["holder_label"],
            holder_ip=ctx["client_ip"],
            sid="",
            force=False,
            acquire=is_nonzero_req,
        )
        if not ok_lease:
            return JSONResponse(
                {
                    "ok": False,
                    "error": err_lease,
                    "lease_conflict": True,
                    "lease": lease_snap,
                },
                status_code=409,
            )
    ok, err = _handle_teleop_cmd(req.linear, req.angular)
    if not ok:
        return JSONResponse({'ok': False, 'error': err}, status_code=409)
    return {'ok': True}

@app.post('/api/localization/auto')
async def post_auto_localize():
    """Trigger zero-prior global scan-matching relocalization on hardware auto_localizer."""
    if node is None:
        return JSONResponse({'ok': False, 'error': 'ROS node not ready'}, status_code=503)
    res = await asyncio.to_thread(node.trigger_auto_relocalization)
    if res.get('ok'):
        if node.nav_state == 'MAP_MISMATCH':
            node.nav_state = 'IDLE'
        if (
            isinstance(node.localization_status, dict)
            and not node.localization_status.get('verified', True)
        ):
            node.localization_status = {'verified': True, 'status': 'VERIFIED', 'message': res.get('message', '')}
    if not res.get('ok'):
        return JSONResponse(res, status_code=400)
    return res

@app.post('/api/goal')
async def post_goal(req: GoalRequest):
    if node:
        block_err = node.get_dispatch_block_error()
        if block_err:
            return JSONResponse({'ok': False, 'error': block_err}, status_code=409)
        node.publish_goal(req.x, req.y, req.yaw)
    return {'ok': True}

@app.post('/api/stop')
async def post_stop():
    if node:
        node.publish_cmd_vel(0.0, 0.0)
        node.publish_estop(True)
    return {'ok': True}

@app.post('/api/estop/clear')
async def post_estop_clear():
    if node:
        node.publish_estop(False)
    return {'ok': True}

@app.post('/api/initial_pose')
async def post_initial_pose(req: InitialPoseRequest):
    if node:
        node.publish_initial_pose(req.x, req.y, req.theta)
        if node.nav_state == 'MAP_MISMATCH':
            node.nav_state = 'IDLE'
        if (
            isinstance(node.localization_status, dict)
            and not node.localization_status.get('verified', True)
            and node.localization_status.get('status') in ('MAP_MISMATCH', 'SCAN_MISSING')
        ):
            node.localization_status = None
    return {'ok': True}

@app.post('/api/goal_sequence')
async def post_goal_sequence(req: GoalSequenceRequest):
    if node:
        block_err = node.get_dispatch_block_error()
        if block_err:
            return JSONResponse({'ok': False, 'error': block_err}, status_code=409)
        node.publish_goal_sequence(req.nodes)
    return {'ok': True}

@app.get('/api/map/metadata')
async def get_map_metadata(request: Request, map_name: Optional[str] = None):
    try:
        target = validate_identifier(map_name or (node.active_map_name if node else None) or 'hospital_map', "map_name")
        meta = get_map_metadata_by_name(target)
        yaml_p = _find_map_file(target, ('.yaml',))
        if yaml_p and yaml_p.exists():
            headers, etag, mtime_s = _http_cache_headers_for_stat(yaml_p.stat(), suffix=f"-{target}")
        else:
            raw_bytes = json.dumps(meta, sort_keys=True).encode("utf-8")
            etag = f'"{hashlib.sha256(raw_bytes).hexdigest()[:16]}"'
            mtime_s = None
            headers = {
                "ETag": etag,
                "Cache-Control": "private, max-age=0, must-revalidate",
            }
        if _is_not_modified(request, etag, mtime_s):
            return Response(status_code=304, headers=headers)
        return JSONResponse(meta, headers=headers)
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)

@app.get('/api/map/raw')
async def get_map_raw(request: Request, map_name: Optional[str] = None, theme: str = 'dark'):
    """Serve the clean architectural floorplan (no graph overlay) for dark or light theme with ETag caching."""
    try:
        target = validate_identifier(map_name or (node.active_map_name if node else None) or 'hospital_map', "map_name")
        img_path = resolve_map_image_path(target, theme=theme)
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    if not img_path or not img_path.exists():
        return JSONResponse({'error': f'Map image for {target} not found'}, status_code=404)
    st = img_path.stat()
    headers, etag, mtime_s = _http_cache_headers_for_stat(st, suffix=f"-{theme}")
    if _is_not_modified(request, etag, mtime_s):
        return Response(status_code=304, headers=headers)
    return FileResponse(img_path, media_type='image/png', headers=headers)

@app.get('/api/map/clean')
async def get_map_clean(request: Request, map_name: Optional[str] = None, theme: str = 'dark'):
    """Alias for /api/map/raw — explicitly returns the clean floorplan."""
    return await get_map_raw(request, map_name=map_name, theme=theme)

@app.get('/api/graph')
async def get_graph(request: Request, map_name: Optional[str] = None, include_vis: bool = False):
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    try:
        target = validate_identifier(map_name or node.active_map_name or 'hospital_map', "map_name")
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    graph_path = _find_map_file(target, ('_graph.json', '.json'))
    if graph_path and graph_path.exists():
        headers, etag, mtime_s = _http_cache_headers_for_stat(
            graph_path.stat(), suffix=f"-vis{int(bool(include_vis))}"
        )
        if _is_not_modified(request, etag, mtime_s):
            return Response(status_code=304, headers=headers)
    else:
        headers = None
        etag = None
        mtime_s = None

    if include_vis:
        try:
            data = node.get_graph_data(target, include_vis=True)
        except TypeError:
            data = node.get_graph_data(target)
    else:
        data = node.get_graph_data(target)
        if isinstance(data, dict) and 'vis_image_b64' in data:
            data = {k: v for k, v in data.items() if k != 'vis_image_b64'}

    if headers is None:
        raw_bytes = json.dumps(data, sort_keys=True).encode("utf-8")
        etag = f'"{hashlib.sha256(raw_bytes).hexdigest()[:16]}"'
        headers = {
            "ETag": etag,
            "Cache-Control": "private, max-age=0, must-revalidate",
        }
        if _is_not_modified(request, etag, None):
            return Response(status_code=304, headers=headers)
    return JSONResponse(data, headers=headers)

@app.post('/api/obstacle/cmd_vel')
async def post_obstacle_cmd_vel(req: CmdVelRequest):
    if node:
        node.publish_obstacle_cmd_vel(req.linear, req.angular)
    return {'ok': True}

@app.post('/api/obstacle/spawn')
async def post_obstacle_spawn(req: SpawnObstacleRequest):
    if not node:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    return node.spawn_or_move_obstacle(req.x, req.y, req.yaw)

@app.post('/api/obstacle/remove')
async def post_obstacle_remove():
    if not node:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    return node.remove_obstacle()

@app.get('/api/obstacle/status')
async def get_obstacle_status():
    if not node:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    return {'ok': True, 'obstacle': getattr(node, 'obstacle_pose', None)}

# -------- Mapping REST endpoints (Phase 1) --------

@app.get('/api/mapping/status')
async def get_mapping_status():
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    return mapping_mgr.get_status(has_map, map_info, ros_node=node)

@app.post('/api/mapping/start')
async def post_mapping_start(req: StartMappingRequest = StartMappingRequest()):
    try:
        target_name = validate_identifier(
            req.map_name or mapping_mgr.map_name or _default_mapping_name_for_mode(AMR_MODE),
            "map_name",
        )
        if AMR_MODE != 'hardware' and req.world:
            validate_world_name(req.world)
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    res = await asyncio.to_thread(
        mapping_mgr.start,
        map_name=target_name,
        world=req.world,
        run_explore=req.run_explore,
        headless=req.headless,
        use_rviz=req.use_rviz,
        auto_start_pi=req.auto_start_pi,
        stop_pi_on_stop=req.stop_pi_on_stop,
    )
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    status_payload = mapping_mgr.get_status(has_map, map_info, ros_node=node)
    if not res.get('ok'):
        return JSONResponse(
            {'ok': False, 'error': res.get('error', 'Failed to start mapping'), 'mapping': status_payload},
            status_code=int(res.get('status_code', 500)),
        )
    if node:
        node.active_map_name = target_name
    return {'ok': True, 'mapping': status_payload}

@app.post('/api/mapping/stop')
async def post_mapping_stop(req: Optional[MappingStopRequest] = Body(default=None)):
    stop_pi = req.stop_pi if req is not None else None
    stop_res = await asyncio.to_thread(mapping_mgr.stop, stop_pi=stop_pi)
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    return {'ok': True, 'pi_stopped': bool(stop_res.get('pi_stopped')), 'mapping': mapping_mgr.get_status(has_map, map_info, ros_node=node)}

@app.post('/api/mapping/redo')
async def post_mapping_redo(req: Optional[MappingStopRequest] = Body(default=None)):
    stop_pi = req.stop_pi if req is not None else None
    await asyncio.to_thread(mapping_mgr.redo, stop_pi=stop_pi)
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    return {'ok': True, 'mapping': mapping_mgr.get_status(has_map, map_info, ros_node=node)}

@app.post('/api/mapping/explore/start')
async def post_explore_start():
    if node is None:
        return JSONResponse({'ok': False, 'error': 'ROS node not ready'}, status_code=503)
    res = mapping_mgr.start_auto_explore(ros_node=node)
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    status_payload = mapping_mgr.get_status(has_map, map_info, ros_node=node)
    if not res.get('ok'):
        return JSONResponse(
            {'ok': False, 'error': res.get('error', 'Failed to start auto-explore'), 'mapping': status_payload},
            status_code=int(res.get('status_code', 400)),
        )
    return {'ok': True, 'mapping': status_payload}

@app.post('/api/mapping/explore/pause')
async def post_explore_pause():
    if node is None:
        return JSONResponse({'ok': False, 'error': 'ROS node not ready'}, status_code=503)
    ok = mapping_mgr.pause_auto_explore(ros_node=node)
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    return {'ok': ok, 'mapping': mapping_mgr.get_status(has_map, map_info, ros_node=node)}

@app.post('/api/mapping/explore/resume')
async def post_explore_resume():
    if node is None:
        return JSONResponse({'ok': False, 'error': 'ROS node not ready'}, status_code=503)
    res = mapping_mgr.resume_auto_explore(ros_node=node)
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    status_payload = mapping_mgr.get_status(has_map, map_info, ros_node=node)
    if not res.get('ok'):
        return JSONResponse(
            {'ok': False, 'error': res.get('error', 'Failed to resume auto-explore'), 'mapping': status_payload},
            status_code=int(res.get('status_code', 409)),
        )
    return {'ok': True, 'mapping': status_payload}


@app.post('/api/mapping/explore/stop')
async def post_explore_stop():
    if node is None:
        return JSONResponse({'ok': False, 'error': 'ROS node not ready'}, status_code=503)
    res = await asyncio.to_thread(mapping_mgr.stop_auto_explore, ros_node=node)
    has_map = node._has_live_map if node else False
    map_info = node.get_live_map_info() if node else {}
    status_payload = mapping_mgr.get_status(has_map, map_info, ros_node=node)
    if not res.get('ok'):
        return JSONResponse(
            {'ok': False, 'error': res.get('error', 'Failed to stop auto-explore'), 'mapping': status_payload},
            status_code=int(res.get('status_code', 500)),
        )
    return {'ok': True, 'mapping': status_payload}

@app.get('/api/mapping/live_map')
async def get_mapping_live_map(clean: bool = False):
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    pose = node.pose or {}
    cache_key = (
        bool(clean),
        round(float(getattr(node, '_last_map_time', 0.0)), 3),
        0 if clean else round(float(pose.get('x', 0.0)), 2),
        0 if clean else round(float(pose.get('y', 0.0)), 2),
        0 if clean else round(float(pose.get('yaw', 0.0)), 2),
    )
    now_m = time.monotonic()
    b64 = None
    hit = False
    with _RESPONSE_CACHE_LOCK:
        cached = _LIVE_MAP_IMG_CACHE.get(cache_key)
        if cached and (now_m - cached[0]) < 0.6:
            b64 = cached[1]
            hit = True
    if not hit:
        b64 = await asyncio.to_thread(node.get_live_map_image_b64, clean=clean)
        with _RESPONSE_CACHE_LOCK:
            if len(_LIVE_MAP_IMG_CACHE) > 8:
                _LIVE_MAP_IMG_CACHE.clear()
            _LIVE_MAP_IMG_CACHE[cache_key] = (time.monotonic(), b64)
    return {
        'has_data': node._has_live_map and b64 is not None,
        'image': b64,
        'is_clean': clean,
        'encoding': 'png/base64',
        'info': node.get_live_map_info(),
        'pose': node.pose
    }

@app.get('/api/mapping/verify')
async def get_mapping_verify():
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    verif = await asyncio.to_thread(node.get_map_verification_data)
    status = mapping_mgr.get_status(node._has_live_map, node.get_live_map_info(), ros_node=node)
    return {'verification': verif, 'mapping': status}

@app.post('/api/mapping/save')
async def post_mapping_save(req: SaveMapRequest = SaveMapRequest()):
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)
    raw_name = (
        req.map_name
        or (mapping_mgr.map_name if mapping_mgr.state == 'MAPPING' else None)
        or (node.active_map_name if node else None)
        or mapping_mgr.map_name
        or _default_map_for_mode(AMR_MODE)
    ).strip()
    try:
        target_name = validate_identifier(raw_name, "map_name")
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    mapping_mgr.map_name = target_name
    res = await asyncio.to_thread(mapping_mgr.save_map, target_name, ros_node=node)
    if not res.get('ok'):
        return JSONResponse(res, status_code=int(res.get('status_code', 400)))
    if node:
        node.active_map_name = target_name
        _invalidate_saved_maps_cache()
    return res

def _compute_saved_maps_sync(curr_active: str) -> dict:
    maps = []
    seen_names = set()
    search_dirs = [
        (_HW_MAPS_DIR, 'hardware'),
        (_SIM_MAPS_DIR, 'simulation'),
    ]
    if AMR_MODE == 'sim':
        search_dirs = [
            (_SIM_MAPS_DIR, 'simulation'),
            (_HW_MAPS_DIR, 'hardware'),
        ]

    for maps_dir, category in search_dirs:
        if not maps_dir.exists():
            continue
        for yaml_file in _iter_yaml_files(maps_dir):
            name = yaml_file.stem
            # Deduplicate only if exact same name already added in active mode's primary list,
            # or allow distinct (category, name) entries; keep unique name within each category
            if (category, name) in seen_names:
                continue
            seen_names.add((category, name))

            pgm_file = _resolve_in_map_dir(maps_dir, f"{name}.pgm") or (maps_dir / "pgm" / f"{name}.pgm")
            png_file = _resolve_in_map_dir(maps_dir, f"{name}.png") or (maps_dir / "png" / f"{name}.png")
            graph_file = _resolve_in_map_dir(maps_dir, f"{name}_graph.json") or (maps_dir / "json" / f"{name}_graph.json")
            places_file = _resolve_in_map_dir(maps_dir, f"{name}_places.json") or (maps_dir / "json" / f"{name}_places.json")
            meta = get_map_metadata_by_name(name)

            node_count = 0
            graph_places_count = 0
            if graph_file.exists():
                try:
                    with open(graph_file, 'r', encoding='utf-8') as gf:
                        gd = json.load(gf)
                        node_count = len(gd.get('nodes', []))
                        if isinstance(gd.get('places'), list):
                            graph_places_count = len(gd['places'])
                except Exception:
                    pass

            place_count = 0
            if places_file.exists():
                try:
                    with open(places_file, 'r', encoding='utf-8') as pf:
                        pd = json.load(pf)
                        place_count = len(pd) if isinstance(pd, list) else 0
                except Exception:
                    pass
            if place_count == 0 and graph_places_count > 0:
                place_count = graph_places_count

            maps.append({
                'name': name,
                'category': category,
                'yaml': str(yaml_file.relative_to(_WORKSPACE_ROOT)),
                'has_pgm': pgm_file.exists(),
                'has_png': png_file.exists() or pgm_file.exists(),
                'has_graph': graph_file.exists(),
                'node_count': node_count,
                'place_count': place_count,
                'resolution': meta['resolution'],
                'dimensions': f"{meta['width']}×{meta['height']}",
                'size_kb': round(yaml_file.stat().st_size / 1024, 2),
                'is_active': (name == curr_active)
            })
    return {'maps': maps, 'active_map': curr_active, 'mode': AMR_MODE}


@app.get('/api/mapping/saved_maps')
async def get_saved_maps():
    curr_active = node.active_map_name if node else _default_map_for_mode(AMR_MODE)
    mtime_sig = _saved_maps_mtime_signature()
    cache_key = (curr_active, AMR_MODE, mtime_sig)
    with _RESPONSE_CACHE_LOCK:
        if (
            _SAVED_MAPS_CACHE['data'] is not None
            and _SAVED_MAPS_CACHE['key'] == cache_key
        ):
            return _SAVED_MAPS_CACHE['data']
    res = await asyncio.to_thread(_compute_saved_maps_sync, curr_active)
    with _RESPONSE_CACHE_LOCK:
        _SAVED_MAPS_CACHE['ts'] = time.monotonic()
        _SAVED_MAPS_CACHE['key'] = cache_key
        _SAVED_MAPS_CACHE['data'] = res
    return res

@app.post('/api/mapping/graph/extract')
async def post_extract_graph(req: ExtractGraphRequest = ExtractGraphRequest()):
    """Phase 3: Extracts topological navigation roadmap (nodes & edges) from map YAML."""
    if graph_extractor is None:
        return JSONResponse({'error': 'Graph extractor module not available'}, status_code=500)

    try:
        target_name = validate_identifier(
            req.map_name or (node.active_map_name if node else None) or mapping_mgr.saved_map_name or mapping_mgr.map_name or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    yaml_path = _find_map_file(target_name, ('.yaml',))
    if yaml_path is None:
        if target_name in ('warehouse_map', 'warehouse'):
            yaml_path = _find_map_file('warehouse_map', ('.yaml',))
        elif target_name == 'hospital_map':
            yaml_path = _find_map_file('hospital_map', ('.yaml',))

    if not yaml_path or not yaml_path.exists():
        return JSONResponse({'error': f'Map YAML file not found for "{target_name}"'}, status_code=404)

    try:
        with open(yaml_path, 'r', encoding='utf-8') as yf:
            ydata = yaml.safe_load(yf)
        if isinstance(ydata, dict) and ydata.get('image'):
            img_ref = str(ydata['image']).strip()
            _ensure_contained_path(yaml_path.parent / img_ref, _get_map_search_dirs())
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': f'Invalid map image path in YAML: {ve}'}, status_code=400)
    except Exception as exc:
        return JSONResponse({'ok': False, 'error': f'Failed validating map YAML: {exc}'}, status_code=400)

    existing_places: List[dict] = []
    try:
        existing_places_file = _find_map_file(target_name, ('_places.json',))
        if existing_places_file and existing_places_file.exists():
            with open(existing_places_file, 'r', encoding='utf-8') as pf:
                pdata = json.load(pf)
            if isinstance(pdata, list) and pdata:
                existing_places = pdata
        if not existing_places:
            existing_graph_file = _find_map_file(target_name, ('_graph.json',))
            if existing_graph_file and existing_graph_file.exists():
                with open(existing_graph_file, 'r', encoding='utf-8') as gf:
                    gdata = json.load(gf)
                if isinstance(gdata, dict) and isinstance(gdata.get('places'), list) and gdata['places']:
                    existing_places = gdata['places']
    except Exception as e:
        logger.warning(f"[bridge] Could not read existing places prior to graph extraction: {e}")

    try:
        report = await asyncio.to_thread(
            graph_extractor.extract_graph,
            str(yaml_path),
            robot_radius=req.robot_radius,
            safety_margin=req.safety_margin,
            global_search_radius=req.search_radius,
            step_corridor=req.step_corridor,
            step_medium=req.step_medium,
            step_open=req.step_open,
            sync_default=False,
            use_ml_segmentation=req.use_ml_segmentation,
            use_congestion_costs=req.use_congestion_costs,
            congestion_weight=req.congestion_weight,
        )

        # Update mode-appropriate directories so downstream ROS nodes see the extracted graph without cross-polluting sim/hw
        json_p = Path(report['json_path'])
        vis_p = Path(report['vis_path']) if report.get('vis_path') else None
        places_p = json_p.parent / f"{report['map_name']}_places.json"
        if not places_p.exists():
            alt_places = _find_map_file(report['map_name'], ('_places.json',))
            if alt_places and alt_places.exists():
                places_p = alt_places

        if existing_places:
            report['places'] = existing_places
            if json_p.exists():
                try:
                    with open(json_p, 'r', encoding='utf-8') as f:
                        new_graph = json.load(f)
                    if isinstance(new_graph, dict):
                        new_graph['places'] = existing_places
                        with open(json_p, 'w', encoding='utf-8') as f:
                            json.dump(new_graph, f, indent=2)
                except Exception as e:
                    logger.warning(f"[bridge] Failed preserving places in {json_p}: {e}")
            if not places_p.exists():
                try:
                    places_p.parent.mkdir(parents=True, exist_ok=True)
                    with open(places_p, 'w', encoding='utf-8') as f:
                        json.dump(existing_places, f, indent=2)
                except Exception as e:
                    logger.warning(f"[bridge] Failed writing preserved places to {places_p}: {e}")

        for sync_dir in _mode_sync_dirs():
            if sync_dir.exists() and json_p.exists():
                dest_named = _target_in_map_dir(sync_dir, json_p.name)
                dest_named.parent.mkdir(parents=True, exist_ok=True)
                if json_p.resolve() != dest_named.resolve():
                    try:
                        shutil.copy2(json_p, dest_named)
                    except Exception as e:
                        print(f"[bridge] Note: Could not copy {json_p.name} to {sync_dir}: {e}")
                if places_p.exists():
                    dest_places = _target_in_map_dir(sync_dir, places_p.name)
                    dest_places.parent.mkdir(parents=True, exist_ok=True)
                    if places_p.resolve() != dest_places.resolve():
                        try:
                            shutil.copy2(places_p, dest_places)
                        except Exception as e:
                            print(f"[bridge] Note: Could not copy {places_p.name} to {sync_dir}: {e}")

        if AMR_MODE == 'hardware' and 'pi_remote_mgr' in globals():
            sync_files = [p for p in (json_p, vis_p, places_p) if p and p.exists()]
            sync_res = await asyncio.to_thread(pi_remote_mgr.sync_maps_to_pi, sync_files, AMR_PI_IP)
            report['pi_synced'] = bool(sync_res.get('ok'))
            if not sync_res.get('ok'):
                report['pi_sync_error'] = sync_res.get('error')

        # Update in-memory graph cache in node
        if node:
            node.set_active_graph(report)

        mapping_mgr.last_extracted_graph = {
            'map_name': report['map_name'],
            'total_nodes': report['total_nodes'],
            'total_edges': report['total_edges'],
            'json_path': str(Path(report['json_path']).relative_to(_WORKSPACE_ROOT)),
            'metrics': report['metrics'],
        }
        _invalidate_saved_maps_cache()

        return {'ok': True, 'report': report}
    except Exception as e:
        return JSONResponse({'error': f'Graph extraction failed: {str(e)}'}, status_code=500)

@app.get('/api/mapping/graph/latest')
async def get_latest_graph(map_name: Optional[str] = None):
    if map_name is not None and map_name != "":
        try:
            clean_name = validate_identifier(map_name, "map_name")
        except ValueError as ve:
            return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
        cand_json = _find_map_file(clean_name, ('_graph.json', '.json'))
        if cand_json and cand_json.exists():
            try:
                with open(cand_json, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                vis_b64 = None
                cand_vis = _find_map_file(clean_name, ('_graph_vis.png', '_vis.png'))
                if cand_vis and cand_vis.exists():
                    try:
                        with open(cand_vis, 'rb') as vf:
                            vis_b64 = base64.b64encode(vf.read()).decode('utf-8')
                    except Exception:
                        pass
                return {
                    'ok': True,
                    'graph': {
                        'map_name': clean_name,
                        'nodes': raw.get('nodes', []),
                        'edges': raw.get('edges', []),
                        'total_nodes': len(raw.get('nodes', [])),
                        'total_edges': len(raw.get('edges', [])),
                        'vis_image_b64': vis_b64,
                        'metrics': {
                            'avg_connectivity': round(len(raw.get('edges', [])) / max(1, len(raw.get('nodes', []))), 2),
                            'connected_components': 1
                        }
                    }
                }
            except Exception as e:
                return JSONResponse({'error': str(e)}, status_code=500)

    if node:
        active = node.get_graph_data()
        if active and active.get('nodes'):
            return {'ok': True, 'graph': active}

    # Fallback to reading active map graph or default graph
    active_name = getattr(node, 'active_map_name', _default_map_for_mode(AMR_MODE))
    fallback_graph = _find_map_file(active_name, ('_graph.json', '.json')) or _GRAPH_JSON_PATH
    if fallback_graph and fallback_graph.exists():
        try:
            with open(fallback_graph, 'r', encoding='utf-8') as f:
                raw = json.load(f)
            vis_b64 = None
            stem = fallback_graph.stem.replace('_graph', '')
            vc = _find_map_file(stem, ('_graph_vis.png', '_vis.png'))
            if vc and vc.exists():
                try:
                    with open(vc, 'rb') as img_f:
                        vis_b64 = base64.b64encode(img_f.read()).decode('utf-8')
                except Exception:
                    pass
            return {
                'ok': True,
                'graph': {
                    'map_name': stem,
                    'nodes': raw.get('nodes', []),
                    'edges': raw.get('edges', []),
                    'total_nodes': len(raw.get('nodes', [])),
                    'total_edges': len(raw.get('edges', [])),
                    'vis_image_b64': vis_b64,
                    'metrics': {
                        'avg_connectivity': round(len(raw.get('edges', [])) / max(1, len(raw.get('nodes', []))), 2),
                        'connected_components': 1
                    }
                }
            }
        except Exception as e:
            return JSONResponse({'error': str(e)}, status_code=500)

    return JSONResponse({'error': 'No graph found'}, status_code=404)

@app.get('/api/mapping/graph/verify')
async def get_graph_verification(map_name: Optional[str] = None):
    """Phase 4: Performs topological, clearance, and routing audits on the graph roadmap."""
    try:
        target_name = validate_identifier(
            map_name or (node.active_map_name if node else None) or mapping_mgr.saved_map_name or mapping_mgr.map_name or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    cand = _find_map_file(target_name, ('_graph.json', '.json'))
    if not cand or not cand.exists():
        return JSONResponse({'error': f'Graph roadmap "{target_name}_graph.json" not found to verify'}, status_code=404)
    target_json = cand

    try:
        with open(target_json, 'r', encoding='utf-8') as f:
            raw = json.load(f)

        nodes = raw.get('nodes', [])
        edges = raw.get('edges', [])
        num_nodes = len(nodes)
        num_edges = len(edges)

        if num_nodes == 0:
            return JSONResponse({'error': 'Graph contains 0 nodes'}, status_code=400)

        node_map = {n['id']: n for n in nodes}
        adj = {n['id']: [] for n in nodes}

        for e in edges:
            u = e['from']
            v = e['to']
            cost = float(e.get('cost', e.get('weight', 1.0)))
            if u in adj and v in adj:
                adj[u].append((v, cost))
                adj[v].append((u, cost))

        # Degree calculations
        degrees = {nid: len(nbrs) for nid, nbrs in adj.items()}
        isolated_nodes = [nid for nid, deg in degrees.items() if deg == 0]
        leaf_nodes = [nid for nid, deg in degrees.items() if deg == 1]
        avg_deg = round(sum(degrees.values()) / max(1, num_nodes), 2)
        min_deg = min(degrees.values()) if degrees else 0
        max_deg = max(degrees.values()) if degrees else 0

        # Connected components via BFS
        visited = set()
        components = []
        for n in adj:
            if n not in visited:
                comp = []
                q = deque([n])
                visited.add(n)
                while q:
                    curr = q.popleft()
                    comp.append(curr)
                    for nb, _ in adj[curr]:
                        if nb not in visited:
                            visited.add(nb)
                            q.append(nb)
                components.append(comp)

        components.sort(key=len, reverse=True)
        num_components = len(components)
        lcc_size = len(components[0]) if components else 0
        connectivity_pct = round((lcc_size / max(1, num_nodes)) * 100, 1)

        # Clearances
        clearances = [float(n.get('clearance', 0.0)) for n in nodes if 'clearance' in n]
        min_c = min(clearances) if clearances else 0.0
        avg_c = round(sum(clearances) / max(1, len(clearances)), 2) if clearances else 0.0
        low_clearance_nodes = [n['id'] for n in nodes if float(n.get('clearance', 0.0)) < 0.18]

        # Automated Navigability Probes (Dijkstra)
        total_probes = 0
        passed_probes = 0
        probe_routes = []

        if lcc_size >= 2:
            main_comp = components[0]
            step = max(1, len(main_comp) // 6)
            test_pairs = []
            for i in range(min(5, len(main_comp) // 2)):
                test_pairs.append((main_comp[i * step], main_comp[-(i * step + 1)]))

            for s, g_node in test_pairs:
                total_probes += 1
                dist = {nid: float('inf') for nid in adj}
                dist[s] = 0
                prev = {nid: None for nid in adj}
                pq = [(0, s)]
                found = False
                while pq:
                    d, u = heapq.heappop(pq)
                    if u == g_node:
                        found = True
                        break
                    if d > dist[u]:
                        continue
                    for v, w in adj[u]:
                        if d + w < dist[v]:
                            dist[v] = d + w
                            prev[v] = u
                            heapq.heappush(pq, (dist[v], v))
                if found:
                    passed_probes += 1
                    path = []
                    curr = g_node
                    while curr:
                        path.append(curr)
                        curr = prev[curr]
                    path.reverse()
                    probe_routes.append({
                        'start': s,
                        'goal': g_node,
                        'distance_m': round(dist[g_node], 2),
                        'hops': len(path) - 1,
                        'path': path[:8] + (['...'] if len(path) > 8 else [])
                    })

        navigability_pct = round((passed_probes / max(1, total_probes)) * 100, 1)

        checks = [
            {
                'name': 'Component Connectivity',
                'passed': num_components == 1,
                'status': 'PASS' if num_components == 1 else 'WARN',
                'detail': f'{lcc_size}/{num_nodes} nodes in main component ({connectivity_pct}%)'
            },
            {
                'name': 'Obstacle Clearance Safety',
                'passed': len(low_clearance_nodes) == 0,
                'status': 'PASS' if len(low_clearance_nodes) == 0 else 'WARN',
                'detail': f'Min clearance {min_c:.2f}m (Safe threshold: 0.18m)'
            },
            {
                'name': 'Dijkstra Navigability Probes',
                'passed': navigability_pct >= 95.0,
                'status': 'PASS' if navigability_pct >= 95.0 else 'WARN',
                'detail': f'{passed_probes}/{total_probes} sample mission routes verified ({navigability_pct}%)'
            },
            {
                'name': 'Network Density & LOS Quality',
                'passed': avg_deg >= 4.0,
                'status': 'PASS' if avg_deg >= 4.0 else 'WARN',
                'detail': f'Average {avg_deg} LOS edges per node (min: {min_deg}, max: {max_deg})'
            }
        ]

        is_verified = all(c['passed'] for c in checks)

        return {
            'ok': True,
            'status': 'VERIFIED' if is_verified else 'WARNING',
            'map_name': target_name,
            'json_file': str(target_json.relative_to(_WORKSPACE_ROOT)),
            'metrics': {
                'total_nodes': num_nodes,
                'total_edges': num_edges,
                'connected_components': num_components,
                'lcc_size': lcc_size,
                'connectivity_pct': connectivity_pct,
                'isolated_nodes_count': len(isolated_nodes),
                'leaf_nodes_count': len(leaf_nodes),
                'avg_degree': avg_deg,
                'min_degree': min_deg,
                'max_degree': max_deg,
                'min_clearance_m': min_c,
                'avg_clearance_m': avg_c,
                'navigability_pct': navigability_pct,
                'total_probes': total_probes,
                'passed_probes': passed_probes
            },
            'checks': checks,
            'probe_routes': probe_routes
        }
    except Exception as e:
        return JSONResponse({'error': f'Verification failed: {str(e)}'}, status_code=500)

@app.post('/api/mapping/graph/plan_route')
async def post_plan_route(req: PlanRouteRequest):
    """Phase 4: Computes shortest path and waypoint metrics between two roadmap nodes."""
    try:
        target_name = validate_identifier(
            req.map_name or (node.active_map_name if node else None) or mapping_mgr.saved_map_name or mapping_mgr.map_name or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    cand = _find_map_file(target_name, ('_graph.json', '.json'))
    if not cand or not cand.exists():
        return JSONResponse({'error': f'Graph roadmap "{target_name}_graph.json" not found for route planning'}, status_code=404)
    target_json = cand

    try:
        with open(target_json, 'r', encoding='utf-8') as f:
            raw = json.load(f)

        nodes = raw.get('nodes', [])
        edges = raw.get('edges', [])
        node_map = {n['id']: n for n in nodes}

        if req.start_node not in node_map:
            return JSONResponse({'error': f'Start node "{req.start_node}" not found'}, status_code=400)
        if req.goal_node not in node_map:
            return JSONResponse({'error': f'Goal node "{req.goal_node}" not found'}, status_code=400)

        adj = {n['id']: [] for n in nodes}
        for e in edges:
            u = e['from']
            v = e['to']
            cost = float(e.get('cost', e.get('weight', 1.0)))
            if u in adj and v in adj:
                adj[u].append((v, cost))
                adj[v].append((u, cost))

        dist = {nid: float('inf') for nid in adj}
        dist[req.start_node] = 0
        prev = {nid: None for nid in adj}
        pq = [(0, req.start_node)]
        found = False

        while pq:
            d, u = heapq.heappop(pq)
            if u == req.goal_node:
                found = True
                break
            if d > dist[u]:
                continue
            for v, w in adj[u]:
                if d + w < dist[v]:
                    dist[v] = d + w
                    prev[v] = u
                    heapq.heappush(pq, (dist[v], v))

        if not found or dist[req.goal_node] == float('inf'):
            return JSONResponse({'error': f'No reachable route between {req.start_node} and {req.goal_node}'}, status_code=404)

        path = []
        curr = req.goal_node
        while curr:
            path.append(curr)
            curr = prev[curr]
        path.reverse()

        waypoints = []
        clearances = []
        for nid in path:
            n = node_map[nid]
            pt = n.get('point', [0, 0])
            px = pt[0] if isinstance(pt, (list, tuple)) and len(pt) >= 2 else n.get('px', 0)
            py = pt[1] if isinstance(pt, (list, tuple)) and len(pt) >= 2 else n.get('py', 0)
            c = float(n.get('clearance', 0.0))
            clearances.append(c)
            waypoints.append({
                'id': nid,
                'x': round(float(n.get('x', n.get('wx', 0.0))), 3),
                'y': round(float(n.get('y', n.get('wy', 0.0))), 3),
                'px': px,
                'py': py,
                'clearance': round(c, 3)
            })

        tot_dist = round(dist[req.goal_node], 2)
        cruise_v = (
            HW_NAV_LIMITS['cruise_linear_speed'] * HW_NAV_LIMITS['speed_cap_ratio']
            if AMR_MODE == 'hardware'
            else 0.315
        )
        return {
            'ok': True,
            'start_node': req.start_node,
            'goal_node': req.goal_node,
            'path': path,
            'waypoints': waypoints,
            'total_distance_m': tot_dist,
            'hop_count': len(path) - 1,
            'est_time_sec': round(tot_dist / max(0.05, cruise_v), 1),
            'min_clearance_m': round(min(clearances), 3) if clearances else 0.0
        }
    except Exception as e:
        return JSONResponse({'error': f'Routing calculation failed: {str(e)}'}, status_code=500)

# -------- Phase 5: Name Places / Nodes Endpoints --------

@app.get('/api/mapping/places')
async def get_named_places(map_name: Optional[str] = None):
    """Phase 5: Retrieve all named places and stations for a roadmap."""
    try:
        target_name = validate_identifier(
            map_name or (node.active_map_name if node else None) or mapping_mgr.saved_map_name or mapping_mgr.map_name or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)

    candidates = []
    for d in _get_map_search_dirs():
        p = _resolve_in_map_dir(d, f"{target_name}_places.json")
        if p is not None:
            candidates.append(p)
    for d in _get_map_search_dirs():
        g = _resolve_in_map_dir(d, f"{target_name}_graph.json")
        if g is not None:
            candidates.append(g)

    for cand in candidates:
        if cand.exists():
            try:
                with open(cand, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                if isinstance(data, list) and len(data) > 0:
                    return {'ok': True, 'map_name': target_name, 'places': data, 'source_file': cand.name}
                elif isinstance(data, dict) and 'places' in data and isinstance(data['places'], list) and len(data['places']) > 0:
                    return {'ok': True, 'map_name': target_name, 'places': data['places'], 'source_file': cand.name}
            except Exception as e:
                logger.warning(f"Failed to read places from {cand}: {e}")

    return {'ok': True, 'map_name': target_name, 'places': [], 'source_file': None}


@app.post('/api/mapping/places/save')
async def post_save_named_places(req: SavePlacesRequest):
    """Phase 5: Persist named places into active graph and dedicated places files."""
    active_now = node.active_map_name if node else _default_map_for_mode(AMR_MODE)
    try:
        target_name = validate_identifier(req.map_name or active_now, "map_name")
        for p in req.places:
            validate_identifier(p.id, "place_id")
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    maps_dir = _get_primary_map_dir(target_name)
    maps_dir.mkdir(parents=True, exist_ok=True)
    places_data = [p.dict() for p in req.places]

    saved_files = []

    # 1. Save dedicated <target_name>_places.json in primary map dir (json/ subdir when structured)
    places_file = _target_in_map_dir(maps_dir, f"{target_name}_places.json")
    places_file.parent.mkdir(parents=True, exist_ok=True)
    with open(places_file, 'w', encoding='utf-8') as f:
        json.dump(places_data, f, indent=2)
    saved_files.append(str(places_file.relative_to(_WORKSPACE_ROOT)))

    # 2. Inject places into corresponding <target_name>_graph.json in mode-appropriate dirs
    sync_paths: List[Path] = [places_file]
    for d in _mode_sync_dirs():
        target_graph = _resolve_in_map_dir(d, f"{target_name}_graph.json") or _target_in_map_dir(d, f"{target_name}_graph.json")
        if target_graph.exists():
            try:
                with open(target_graph, 'r', encoding='utf-8') as f:
                    raw_graph = json.load(f)
                if isinstance(raw_graph, dict):
                    raw_graph['places'] = places_data
                    with open(target_graph, 'w', encoding='utf-8') as f:
                        json.dump(raw_graph, f, indent=2)
                    saved_files.append(str(target_graph.relative_to(_WORKSPACE_ROOT)))
                    sync_paths.append(target_graph)
            except Exception as e:
                logger.error(f"Error injecting places into {target_graph}: {e}")

    pi_synced = None
    if AMR_MODE == 'hardware' and 'pi_remote_mgr' in globals():
        pi_res = await asyncio.to_thread(pi_remote_mgr.sync_maps_to_pi, sync_paths, AMR_PI_IP)
        pi_synced = bool(pi_res.get('ok'))

    if node and hasattr(node, '_cached_graphs') and target_name in node._cached_graphs:
        node._cached_graphs[target_name]['places'] = places_data
    if node and hasattr(node, '_cached_graph') and node.active_map_name == target_name:
        if isinstance(node._cached_graph, dict):
            node._cached_graph['places'] = places_data
    _invalidate_saved_maps_cache()

    return {
        'ok': True,
        'map_name': target_name,
        'count': len(places_data),
        'places': places_data,
        'pi_synced': pi_synced,
        'saved_files': list(set(saved_files))
    }


@app.post('/api/mapping/places/default_templates')
async def post_generate_default_templates(map_name: Optional[str] = None):
    """Phase 5: Auto-generate intelligent default warehouse stations based on roadmap topology."""
    try:
        target_name = validate_identifier(
            map_name or (node.active_map_name if node else None) or mapping_mgr.saved_map_name or mapping_mgr.map_name or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)

    # Load roadmap nodes strictly from target map
    target_graph = _find_map_file(target_name, ('_graph.json',))
    if not target_graph or not target_graph.exists():
        return JSONResponse({'error': f'Graph roadmap "{target_name}_graph.json" not found to generate place templates'}, status_code=404)

    try:
        with open(target_graph, 'r', encoding='utf-8') as f:
            raw = json.load(f)
        nodes = raw.get('nodes', [])
        if not nodes:
            return JSONResponse({'error': 'Graph contains no nodes'}, status_code=400)
            
        total_n = len(nodes)
        
        n0 = nodes[0]
        idx_in = min(total_n - 1, max(1, total_n // 4))
        n_in = nodes[idx_in]
        idx_mid = min(total_n - 1, max(1, total_n // 2))
        n_mid = nodes[idx_mid]
        idx_out = min(total_n - 1, max(1, (3 * total_n) // 4))
        n_out = nodes[idx_out]
        idx_last = total_n - 1
        n_last = nodes[idx_last]
        
        templates = [
            {
                'id': 'place_charging_dock',
                'name': 'Home Charging Station',
                'node_id': n0['id'],
                'type': 'charging',
                'x': round(float(n0.get('x', n0.get('wx', 0.0))), 3),
                'y': round(float(n0.get('y', n0.get('wy', 0.0))), 3),
                'px': n0.get('px', 0),
                'py': n0.get('py', 0),
                'theta': 0.0,
                'icon': '⚡',
                'color': '#10b981',
                'description': 'Primary automated battery dock and fleet base'
            },
            {
                'id': 'place_inbound_pickup',
                'name': 'Inbound Intake Bay',
                'node_id': n_in['id'],
                'type': 'pickup',
                'x': round(float(n_in.get('x', n_in.get('wx', 0.0))), 3),
                'y': round(float(n_in.get('y', n_in.get('wy', 0.0))), 3),
                'px': n_in.get('px', 0),
                'py': n_in.get('py', 0),
                'theta': 1.57,
                'icon': '📦',
                'color': '#38bdf8',
                'description': 'Receiving dock for incoming materials'
            },
            {
                'id': 'place_assembly_staging',
                'name': 'Assembly WIP Staging',
                'node_id': n_mid['id'],
                'type': 'staging',
                'x': round(float(n_mid.get('x', n_mid.get('wx', 0.0))), 3),
                'y': round(float(n_mid.get('y', n_mid.get('wy', 0.0))), 3),
                'px': n_mid.get('px', 0),
                'py': n_mid.get('py', 0),
                'theta': 3.14,
                'icon': '🏢',
                'color': '#a855f7',
                'description': 'Intermediate buffer staging for sub-assemblies'
            },
            {
                'id': 'place_outbound_dispatch',
                'name': 'Outbound Dispatch Bay',
                'node_id': n_out['id'],
                'type': 'dropoff',
                'x': round(float(n_out.get('x', n_out.get('wx', 0.0))), 3),
                'y': round(float(n_out.get('y', n_out.get('wy', 0.0))), 3),
                'px': n_out.get('px', 0),
                'py': n_out.get('py', 0),
                'theta': 4.71,
                'icon': '📤',
                'color': '#f59e0b',
                'description': 'Outbound packaging and pallet dispatch area'
            },
            {
                'id': 'place_quality_waypoint',
                'name': 'Inspection Checkpoint',
                'node_id': n_last['id'],
                'type': 'waypoint',
                'x': round(float(n_last.get('x', n_last.get('wx', 0.0))), 3),
                'y': round(float(n_last.get('y', n_last.get('wy', 0.0))), 3),
                'px': n_last.get('px', 0),
                'py': n_last.get('py', 0),
                'theta': 0.0,
                'icon': '🎯',
                'color': '#ec4899',
                'description': 'Automated optical inspection and barcode scanning'
            }
        ]
        
        return {'ok': True, 'templates': templates, 'map_name': target_name, 'total_nodes': total_n}
    except Exception as e:
        return JSONResponse({'error': f'Failed to generate templates: {str(e)}'}, status_code=500)


@app.delete('/api/mapping/places/{place_id}')
async def delete_named_place(place_id: str, map_name: Optional[str] = None):
    """Phase 5: Remove a named place from the saved places list."""
    try:
        clean_place_id = validate_identifier(place_id, "place_id")
        target_name = validate_identifier(
            map_name or (node.active_map_name if node else None) or mapping_mgr.saved_map_name or mapping_mgr.map_name or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)

    places = None
    places_file = _find_map_file(target_name, ('_places.json',))
    if places_file and places_file.exists():
        try:
            with open(places_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, list) and len(data) > 0:
                places = data
        except Exception as e:
            logger.warning(f"Failed reading {places_file}: {e}")

    if places is None:
        graph_file = _find_map_file(target_name, ('_graph.json',))
        if graph_file and graph_file.exists():
            try:
                with open(graph_file, 'r', encoding='utf-8') as f:
                    gdata = json.load(f)
                if isinstance(gdata, dict) and isinstance(gdata.get('places'), list) and len(gdata['places']) > 0:
                    places = gdata['places']
            except Exception as e:
                logger.warning(f"Failed reading places from {graph_file}: {e}")

    if places is None:
        return JSONResponse({'error': f'No places found for map "{target_name}"'}, status_code=404)

    try:
        orig_len = len(places)
        places = [p for p in places if p.get('id') != clean_place_id]

        if len(places) == orig_len:
            return JSONResponse({'error': f'Place ID "{clean_place_id}" not found in map "{target_name}"'}, status_code=404)

        req = SavePlacesRequest(map_name=target_name, places=[NamedPlace(**p) for p in places])
        return await post_save_named_places(req)
    except Exception as e:
        return JSONResponse({'error': f'Delete failed: {str(e)}'}, status_code=500)


# ---------------------------------------------------------------------------
# Phase 6: Navigation Using Place Names REST Endpoints
# ---------------------------------------------------------------------------

def _resolve_place_node_id(req_node_id: str, x: float, y: float, map_name: Optional[str] = None) -> str:
    """Verify node_id against the active graph; re-snap to closest node if stale after re-extraction."""
    if node is None:
        return req_node_id
    try:
        g = node.get_graph_data(map_name)
        g_nodes = g.get('nodes', []) if isinstance(g, dict) else []
        if not g_nodes:
            return req_node_id
        by_id = {str(n['id']): n for n in g_nodes if 'id' in n}
        if req_node_id in by_id:
            cur = by_id[req_node_id]
            if math.hypot(float(cur['x']) - float(x), float(cur['y']) - float(y)) <= 1.25:
                return req_node_id
        best = min(
            g_nodes,
            key=lambda n: (float(n['x']) - float(x)) ** 2 + (float(n['y']) - float(y)) ** 2,
        )
        return str(best['id'])
    except Exception:
        return req_node_id


@app.post('/api/mapping/navigation/dispatch_place')
async def post_dispatch_place(req: DispatchPlaceRequest):
    """Phase 6: Dispatch AMR to a named place using its topological node and world coordinates."""
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)

    clean_map_name: Optional[str] = None
    if req.map_name:
        try:
            clean_map_name = validate_identifier(req.map_name, "map_name")
        except ValueError as ve:
            return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)

    block_err = node.get_dispatch_block_error()
    if block_err:
        return JSONResponse({'ok': False, 'error': block_err}, status_code=409)

    if clean_map_name and clean_map_name != node.active_map_name:
        try:
            node.set_active_map(clean_map_name)
        except Exception as e:
            logger.warning(f"Could not switch active map to {clean_map_name}: {e}")

    resolved_node_id = _resolve_place_node_id(req.node_id, req.x, req.y, clean_map_name) if req.node_id else ''

    # Publish to /goal_sequence (route_runner handles single-stop and multi-stop sequences cleanly)
    if resolved_node_id:
        node.publish_goal_sequence([resolved_node_id])
    else:
        node.publish_goal(req.x, req.y, req.yaw or 0.0)

    # 3. Track active place navigation
    node.active_place_nav = {
        'target_place': req.place_name,
        'target_node': resolved_node_id,
        'target_x': float(req.x),
        'target_y': float(req.y),
        'status': 'NAVIGATING',
        'is_sequence': False,
        'dispatched_at': time.time(),
        'total_stops': 1,
        'current_stop': 1,
    }
    logger.info(f"Dispatched AMR to place '{req.place_name}' (node {resolved_node_id}) at ({req.x:.2f}, {req.y:.2f})")
    return {
        'ok': True,
        'target_place': req.place_name,
        'node_id': resolved_node_id,
        'x': req.x,
        'y': req.y,
        'status': 'NAVIGATING'
    }


@app.post('/api/mapping/navigation/dispatch_sequence')
async def post_dispatch_sequence(req: DispatchSequenceRequest):
    """Phase 6: Dispatch AMR to a multi-stop sequence of named places."""
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)

    clean_seq_map: Optional[str] = None
    if req.map_name:
        try:
            clean_seq_map = validate_identifier(req.map_name, "map_name")
        except ValueError as ve:
            return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    clean_place_maps: List[Optional[str]] = []
    for p in req.places:
        if p.map_name:
            try:
                clean_place_maps.append(validate_identifier(p.map_name, "map_name"))
            except ValueError as ve:
                return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
        else:
            clean_place_maps.append(None)

    block_err = node.get_dispatch_block_error()
    if block_err:
        return JSONResponse({'ok': False, 'error': block_err}, status_code=409)

    if not req.places:
        return JSONResponse({'error': 'Places sequence cannot be empty'}, status_code=400)

    if clean_seq_map and clean_seq_map != node.active_map_name:
        try:
            node.set_active_map(clean_seq_map)
        except Exception as e:
            logger.warning(f"Could not switch active map to {clean_seq_map}: {e}")

    node_ids = [
        _resolve_place_node_id(p.node_id, p.x, p.y, pm or clean_seq_map)
        for p, pm in zip(req.places, clean_place_maps)
    ]
    node.publish_goal_sequence(node_ids)

    first = req.places[0]
    first_node_id = node_ids[0]

    node.active_place_nav = {
        'target_place': first.place_name,
        'target_node': first_node_id,
        'target_x': float(first.x),
        'target_y': float(first.y),
        'sequence': [p.dict() for p in req.places],
        'total_stops': len(req.places),
        'current_stop': 1,
        'status': 'NAVIGATING',
        'is_sequence': True,
        'dispatched_at': time.time(),
    }
    names = ' -> '.join(p.place_name for p in req.places)
    logger.info(f"Dispatched AMR multi-stop mission [{names}] ({len(req.places)} stops)")
    return {
        'ok': True,
        'total_stops': len(req.places),
        'first_target': first.place_name,
        'status': 'NAVIGATING'
    }


@app.post('/api/mapping/navigation/cancel')
async def post_cancel_navigation():
    """Phase 6: Cancel active navigation, halt robot motors, and clear mission queue."""
    if node:
        node.publish_cmd_vel(0.0, 0.0)
        node.publish_goal_sequence([])
        node.path_waypoints = []
        if hasattr(node, 'active_place_nav') and node.active_place_nav:
            node.active_place_nav['status'] = 'CANCELLED'
    return {'ok': True, 'status': 'CANCELLED'}


@app.get('/api/mapping/navigation/status')
async def get_navigation_status():
    """Phase 6: Return real-time navigation status, active place destination, and distance."""
    if node is None:
        return JSONResponse({'error': 'ROS node not ready'}, status_code=503)

    active = getattr(node, 'active_place_nav', None)
    dist = None
    if active and 'target_x' in active and 'target_y' in active:
        dist = math.hypot(node.pose['x'] - active['target_x'], node.pose['y'] - active['target_y'])

    return {
        'ok': True,
        'nav_state': node.nav_state,
        'pose': node.pose,
        'active_nav': active,
        'distance_to_target_m': round(dist, 2) if dist is not None else None,
        'mission': node.mission,
    }


# ---------------------------------------------------------------------------
# Navigation System Stack Master Control Endpoints
# ---------------------------------------------------------------------------

@app.post('/api/system/start')
async def post_system_start(req: SystemStartRequest = SystemStartRequest()):
    """Start full AMR navigation stack (navigation_launch + route_runner + bt_manager)."""
    try:
        curr_map = validate_identifier(
            req.map_name or (node.active_map_name if node else None) or _default_map_for_mode(AMR_MODE),
            "map_name",
        )
        if AMR_MODE != 'hardware' and req.world:
            validate_world_name(req.world)
    except ValueError as ve:
        return JSONResponse({'ok': False, 'error': str(ve)}, status_code=400)
    if node and not _find_map_file(curr_map, ('.yaml', '_graph.json', '.png', '.pgm')):
        return JSONResponse({'ok': False, 'error': f"Map '{curr_map}' not found on disk."}, status_code=404)
    res = await asyncio.to_thread(
        system_mgr.start,
        map_name=curr_map,
        world=req.world,
        headless=req.headless,
        use_rviz=req.use_rviz,
        auto_start_pi=req.auto_start_pi,
        stop_pi_on_stop=req.stop_pi_on_stop,
        use_bt=req.use_bt,
        enable_ml_perception=req.enable_ml_perception,
        enable_ml_drift=req.enable_ml_drift,
        enable_rl_mppi_tuner=req.enable_rl_mppi_tuner,
        enable_congestion_aware_routing=req.enable_congestion_aware_routing,
    )
    if not res.get('ok'):
        return JSONResponse(res, status_code=int(res.get('status_code', 400)))
    if res.get('ok') and node:
        try:
            await asyncio.to_thread(node.set_active_map, curr_map)
        except Exception as e:
            logger.warning(f"[post_system_start] set_active_map warning for {curr_map}: {e}")
    return res


@app.post('/api/system/stop')
async def post_system_stop(req: Optional[SystemStopRequest] = Body(default=None)):
    """Stop the full AMR navigation stack cleanly (optionally stops Pi hardware stack via SSH)."""
    stop_pi = req.stop_pi if req is not None else None
    return await asyncio.to_thread(system_mgr.stop, stop_pi=stop_pi)


@app.get('/api/system/status')
async def get_system_status():
    """Get current lifecycle status of the navigation stack."""
    return system_mgr.get_status()


@app.get('/api/hardware/pi/status')
async def get_pi_hardware_status(force: bool = True):
    """Check Raspberry Pi SSH reachability and ./start_hardware.sh process state."""
    return await asyncio.to_thread(pi_remote_mgr.check_status, AMR_PI_IP, force=force)


@app.post('/api/hardware/pi/start')
async def post_pi_hardware_start():
    """Optionally start ./start_hardware.sh on the Raspberry Pi via passwordless SSH."""
    if AMR_MODE != 'hardware':
        return JSONResponse({'ok': False, 'error': 'Switch to HARDWARE mode before starting Pi hardware.'}, status_code=400)
    res = await asyncio.to_thread(pi_remote_mgr.start_hardware, AMR_PI_IP)
    status_code = 200 if res.get('ok') else 500
    return JSONResponse(res, status_code=status_code)


@app.post('/api/hardware/pi/stop')
async def post_pi_hardware_stop():
    """Stop ./start_hardware.sh and its hardware ROS 2 nodes cleanly on the Raspberry Pi via SSH."""
    if AMR_MODE != 'hardware':
        return JSONResponse({'ok': False, 'error': 'Switch to HARDWARE mode before stopping Pi hardware.'}, status_code=400)
    res = await asyncio.to_thread(pi_remote_mgr.stop_hardware, AMR_PI_IP)
    status_code = 200 if res.get('ok') else 500
    return JSONResponse(res, status_code=status_code)


@app.get('/api/hardware/pi/logs')
async def get_pi_hardware_logs(lines: int = 60):
    """Fetch recent lines of ~/AMR/logs/pi_hardware_latest.log from the Raspberry Pi."""
    return await asyncio.to_thread(pi_remote_mgr.get_logs, AMR_PI_IP, lines=lines)


_ALLOWED_GUI_APPS = {"rviz", "gazebo", "gz"}
_ALLOWED_RVIZ_MODES = {"nav", "explore", "hw_nav", "hw_explore"}


@app.post('/api/gui/launch')
async def post_gui_launch(req: GuiLaunchRequest):
    """Launch Gazebo GUI or RViz2 visualizer client in the current display."""
    target_app = (req.app or "").lower().strip()
    if target_app not in _ALLOWED_GUI_APPS:
        return JSONResponse({'ok': False, 'error': f"Unsupported GUI app '{req.app}'. Allowed: rviz, gazebo."}, status_code=400)
    if AMR_MODE == 'hardware' and target_app in ('gazebo', 'gz'):
        return JSONResponse({'ok': False, 'error': 'Gazebo 3D is disabled in Real Hardware mode.'}, status_code=400)

    env = os.environ.copy()
    env['DISPLAY'] = os.environ.get('DISPLAY', ':0')
    env['QT_QPA_PLATFORM'] = 'xcb'
    env['ROS_DOMAIN_ID'] = os.environ.get('ROS_DOMAIN_ID', '7')
    env['RMW_IMPLEMENTATION'] = os.environ.get('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    env['AMR_MODE'] = AMR_MODE
    env['AMR_PI_IP'] = AMR_PI_IP
    if AMR_MODE == 'sim':
        env['ROS_LOCALHOST_ONLY'] = '1'
        env['LIBGL_ALWAYS_SOFTWARE'] = '1'
        env['GALLIUM_DRIVER'] = 'llvmpipe'
        env['MESA_GL_VERSION_OVERRIDE'] = '4.5'
    else:
        env.pop('ROS_LOCALHOST_ONLY', None)
        if _is_local_pi(AMR_PI_IP):
            env.pop('LIBGL_ALWAYS_SOFTWARE', None)
            env.pop('GALLIUM_DRIVER', None)
        elif Path('/etc/wsl.conf').exists():
            env['LIBGL_ALWAYS_SOFTWARE'] = '1'
            env['GALLIUM_DRIVER'] = 'llvmpipe'
            env['MESA_GL_VERSION_OVERRIDE'] = '4.5'

    if target_app in ('gazebo', 'gz'):
        script = _WORKSPACE_ROOT / "scripts" / "sim" / "view_gazebo.sh"
        argv = ["/bin/bash", str(script)]
    else:
        is_mapping_now = (mapping_mgr.state == 'MAPPING' or mapping_mgr.is_external_mapping_running())
        if req.mode is not None and str(req.mode).strip():
            mode_arg = str(req.mode).strip()
            if mode_arg not in _ALLOWED_RVIZ_MODES:
                return JSONResponse(
                    {'ok': False, 'error': f"Unsupported RViz mode '{req.mode}'. Allowed: {sorted(_ALLOWED_RVIZ_MODES)}."},
                    status_code=400,
                )
        elif AMR_MODE == 'hardware':
            mode_arg = "hw_explore" if is_mapping_now else "hw_nav"
        else:
            mode_arg = "explore" if is_mapping_now else "nav"
        script = _WORKSPACE_ROOT / "scripts" / "sim" / "view_rviz.sh"
        argv = ["/bin/bash", str(script), mode_arg]

    with _SPAWNED_GUI_PROCS_LOCK:
        _SPAWNED_GUI_PROCS[:] = [p for p in _SPAWNED_GUI_PROCS if p is not None and p.poll() is None]
        if len(_SPAWNED_GUI_PROCS) >= _MAX_SPAWNED_GUI_PROCS:
            return JSONResponse(
                {'ok': False, 'error': f'Maximum active GUI processes ({_MAX_SPAWNED_GUI_PROCS}) reached.'},
                status_code=429,
            )

    logger.info(f"[bridge] Launching GUI: {' '.join(argv)}")
    try:
        proc = subprocess.Popen(
            argv,
            shell=False,
            cwd=str(_WORKSPACE_ROOT),
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid
        )
        with _SPAWNED_GUI_PROCS_LOCK:
            _SPAWNED_GUI_PROCS[:] = [p for p in _SPAWNED_GUI_PROCS if p is not None and p.poll() is None]
            _SPAWNED_GUI_PROCS.append(proc)
        return {'ok': True, 'pid': proc.pid, 'app': target_app}
    except Exception as e:
        logger.error(f"[bridge] Error launching GUI: {e}")
        return JSONResponse({'ok': False, 'error': str(e)}, status_code=500)


# -------- WebSocket --------

active_ws: list = []
_TELEOP_WATCHDOG_SEC = 0.45
_WS_MAX_CLIENTS = max(1, int(os.environ.get("AMR_WS_MAX_CLIENTS", "16")))
_WS_SEND_TIMEOUT_SEC = max(0.05, float(os.environ.get("AMR_WS_SEND_TIMEOUT_SEC", "0.35")))
_WS_IDLE_TIMEOUT_SEC = max(1.0, float(os.environ.get("AMR_WS_IDLE_TIMEOUT_SEC", "25.0")))
_WS_CMD_VEL_MIN_INTERVAL_SEC = max(0.0, float(os.environ.get("AMR_WS_CMD_VEL_MIN_INTERVAL_SEC", "0.02")))
_WS_MAX_MSG_BYTES = 8192

def _zero_bridge_teleop_if_active():
    n = globals().get('node')
    if n is None:
        return
    if getattr(n, '_bridge_teleop_nonzero', False):
        n._bridge_teleop_nonzero = False
        try:
            n.publish_cmd_vel(0.0, 0.0)
        except Exception:
            pass

class _RedactTokenFilter(logging.Filter):
    _TOKEN_RE = re.compile(r"([?&]token=)[^&\s\"']+")
    _BEARER_RE = re.compile(r"(Bearer\s+)[A-Za-z0-9_=-]+\.[A-Za-z0-9_=-]+")

    @classmethod
    def _scrub(cls, val: Any) -> Any:
        if isinstance(val, str):
            out = cls._TOKEN_RE.sub(r"\1[REDACTED]", val)
            out = cls._BEARER_RE.sub(r"\1[REDACTED]", out)
            return sanitize_log_text(out)
        return val

    def filter(self, record: logging.LogRecord) -> bool:
        try:
            record.msg = self._scrub(record.msg)
            if isinstance(record.args, tuple):
                record.args = tuple(self._scrub(a) for a in record.args)
            elif isinstance(record.args, dict):
                record.args = {k: self._scrub(v) for k, v in record.args.items()}
        except Exception:
            pass
        return True


def _install_access_log_redaction() -> None:
    flt = _RedactTokenFilter()
    for log_name in ("uvicorn.access", "uvicorn.error", "amr_bridge", ""):
        lg = logging.getLogger(log_name) if log_name else logging.getLogger()
        if not any(isinstance(f, _RedactTokenFilter) for f in lg.filters):
            lg.addFilter(flt)
        for h in lg.handlers:
            if not any(isinstance(f, _RedactTokenFilter) for f in h.filters):
                h.addFilter(flt)


_install_access_log_redaction()


def _prune_stale_ws_clients() -> None:
    kept = []
    for w in list(active_ws):
        cstate = getattr(w, "client_state", None)
        if cstate is not None and getattr(cstate, "name", "") == "DISCONNECTED":
            continue
        kept.append(w)
    if len(kept) != len(active_ws):
        active_ws[:] = kept


@app.websocket('/ws/telemetry')
async def ws_telemetry(websocket: WebSocket):
    is_real_asgi_ws = getattr(websocket, "scope", None) is not None
    ws_holder_id = None
    ws_holder_label = None
    ws_client_ip = "unknown"

    if is_real_asgi_ws:
        ws_headers = getattr(websocket, "headers", {}) or {}
        origin = ws_headers.get("origin")
        req_host = ws_headers.get("host")
        if origin is not None and not _is_allowed_origin(origin, req_host):
            await websocket.close(code=4403)
            return

        ws_holder_id, ws_holder_label, ws_client_ip = _resolve_lease_identity(websocket)

    if _SHUTDOWN_FLAG.is_set():
        await websocket.close(code=1012)
        return

    _prune_stale_ws_clients()
    if len(active_ws) >= _WS_MAX_CLIENTS:
        await websocket.close(code=1013)
        return

    await websocket.accept()
    active_ws.append(websocket)
    ws_sent_teleop = False
    last_rx_ts = time.monotonic()
    last_nonzero_cmd_ts = 0.0
    try:
        while not _SHUTDOWN_FLAG.is_set():
            try:
                raw_msg = await asyncio.wait_for(websocket.receive_text(), timeout=0.25)
                last_rx_ts = time.monotonic()
                if raw_msg and len(raw_msg) <= _WS_MAX_MSG_BYTES:
                    try:
                        msg = json.loads(raw_msg)
                        if isinstance(msg, dict):
                            msg_type = msg.get('type')
                            if msg_type == 'ping':
                                try:
                                    await asyncio.wait_for(
                                        websocket.send_text(json.dumps({
                                            "type": "pong",
                                            "ts": msg.get("ts"),
                                            "server_ts": round(time.time(), 3),
                                        })),
                                        timeout=_WS_SEND_TIMEOUT_SEC,
                                    )
                                except Exception:
                                    break
                                continue
                            if msg_type == 'pong':
                                continue
                            if msg_type == 'cmd_vel':
                                lin = float(msg.get('linear', 0.0))
                                ang = float(msg.get('angular', 0.0))
                                is_finite = math.isfinite(lin) and math.isfinite(ang)
                                is_nonzero_req = (
                                    (not is_finite)
                                    or abs(lin) > 1e-4
                                    or abs(ang) > 1e-4
                                )
                                if is_real_asgi_ws and ws_holder_id:
                                    ok_lease, err_lease, lease_snap = lease_mgr.acquire_or_check(
                                        holder_id=ws_holder_id,
                                        holder_label=ws_holder_label,
                                        holder_ip=ws_client_ip,
                                        sid="",
                                        force=False,
                                        acquire=is_nonzero_req,
                                    )
                                    if not ok_lease:
                                        try:
                                            await asyncio.wait_for(
                                                websocket.send_text(json.dumps({
                                                    "type": "lease_conflict",
                                                    "error": err_lease,
                                                    "lease": lease_snap,
                                                })),
                                                timeout=_WS_SEND_TIMEOUT_SEC,
                                            )
                                        except Exception:
                                            pass
                                        continue
                                if not is_finite:
                                    ws_sent_teleop = False
                                    _handle_teleop_cmd(lin, ang)
                                    continue
                                if is_nonzero_req and _WS_CMD_VEL_MIN_INTERVAL_SEC > 0.0:
                                    now_cmd = time.monotonic()
                                    if (now_cmd - last_nonzero_cmd_ts) < _WS_CMD_VEL_MIN_INTERVAL_SEC:
                                        if node is not None and getattr(node, '_teleop_ws_owner', None) is websocket:
                                            node._last_bridge_teleop_nonzero_ts = now_cmd
                                        continue
                                    last_nonzero_cmd_ts = now_cmd
                                if node is not None and (abs(lin) > 1e-4 or abs(ang) > 1e-4):
                                    ws_sent_teleop = True
                                    node._teleop_ws_owner = websocket
                                elif abs(lin) <= 1e-4 and abs(ang) <= 1e-4:
                                    ws_sent_teleop = False
                                _handle_teleop_cmd(lin, ang)
                    except Exception:
                        pass
            except asyncio.TimeoutError:
                now_m = time.monotonic()
                if (
                    node is not None
                    and getattr(node, '_bridge_teleop_nonzero', False)
                    and getattr(node, '_teleop_ws_owner', None) is websocket
                    and (now_m - getattr(node, '_last_bridge_teleop_nonzero_ts', 0.0)) > _TELEOP_WATCHDOG_SEC
                ):
                    _zero_bridge_teleop_if_active()
                    ws_sent_teleop = False
                if (now_m - last_rx_ts) > _WS_IDLE_TIMEOUT_SEC:
                    try:
                        await websocket.close(code=1001)
                    except Exception:
                        pass
                    break
                continue
        try:
            await websocket.close(code=1012)
        except Exception:
            pass
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        if websocket in active_ws:
            active_ws.remove(websocket)
        is_owner = node is not None and getattr(node, '_teleop_ws_owner', None) is websocket
        if is_owner:
            node._teleop_ws_owner = None
        if node is not None and ((ws_sent_teleop and is_owner) or (not active_ws and getattr(node, '_bridge_teleop_nonzero', False))):
            _zero_bridge_teleop_if_active()


def _build_ws_telemetry_json(n: Any) -> str:
    if hasattr(n, 'ws_telemetry_snapshot'):
        snap = n.ws_telemetry_snapshot()
    else:
        snap = _trim_ws_telemetry_payload(n.telemetry_snapshot())
    return json.dumps(snap)


async def _broadcast_once() -> None:
    if (
        node is not None
        and getattr(node, '_bridge_teleop_nonzero', False)
        and (time.monotonic() - getattr(node, '_last_bridge_teleop_nonzero_ts', 0.0)) > _TELEOP_WATCHDOG_SEC
    ):
        _zero_bridge_teleop_if_active()
    if not active_ws or node is None:
        return

    send_targets = list(active_ws)
    dead = []

    if send_targets:
        payload = await asyncio.to_thread(_build_ws_telemetry_json, node)

        async def _send_one(ws_client):
            try:
                await asyncio.wait_for(ws_client.send_text(payload), timeout=_WS_SEND_TIMEOUT_SEC)
                return None
            except Exception:
                return ws_client

        results = await asyncio.gather(*(_send_one(w) for w in send_targets), return_exceptions=True)
        for res in results:
            if res is not None and not isinstance(res, Exception):
                dead.append(res)
                try:
                    await asyncio.wait_for(res.close(code=1008), timeout=0.2)
                except Exception:
                    pass

    for ws in dead:
        if ws in active_ws:
            active_ws.remove(ws)
        if node is not None and getattr(node, '_teleop_ws_owner', None) is ws:
            node._teleop_ws_owner = None
            _zero_bridge_teleop_if_active()
    if node is not None and not active_ws and getattr(node, '_bridge_teleop_nonzero', False):
        _zero_bridge_teleop_if_active()


async def _broadcast_loop():
    """Push compact telemetry concurrently to all connected WebSocket clients at 5 Hz."""
    while not _SHUTDOWN_FLAG.is_set():
        await asyncio.sleep(0.2)
        if _SHUTDOWN_FLAG.is_set():
            break
        await _broadcast_once()


_CLEANUP_DONE = False
_CLEANUP_LOCK = threading.Lock()


def _cleanup_all_managed_processes():
    global _CLEANUP_DONE
    with _CLEANUP_LOCK:
        if _CLEANUP_DONE:
            return
        _CLEANUP_DONE = True
    try:
        n = globals().get('node')
        if n is not None:
            n._bridge_teleop_nonzero = False
            try:
                n.publish_cmd_vel(0.0, 0.0)
            except Exception:
                pass
            try:
                n.publish_estop(True)
            except Exception:
                pass
            time.sleep(0.05)
    except Exception as e:
        logger.warning(f"[bridge] Shutdown motion-zero error: {e}")
    _SHUTDOWN_FLAG.set()
    try:
        sm = globals().get('system_mgr')
        if sm is not None and (
            any(p is not None for p in (sm.nav_proc, sm.runner_proc, sm.bt_proc, sm.graph_proc))
            or sm.state in ('STARTING', 'RUNNING', 'STOPPING')
        ):
            sm._cleanup_processes()
    except Exception as e:
        logger.warning(f"[bridge] SystemLaunchManager shutdown cleanup error: {e}")
    try:
        mm = globals().get('mapping_mgr')
        if mm is not None and (
            any(p is not None for p in (mm.proc, mm.explore_proc))
            or mm.state == 'MAPPING'
        ):
            mm._cleanup_processes()
    except Exception as e:
        logger.warning(f"[bridge] MappingManager shutdown cleanup error: {e}")
    try:
        prm = globals().get('pi_remote_mgr')
        if prm is not None and _is_local_pi(AMR_PI_IP) and (
            prm._local_proc is not None or prm.remote_running
        ):
            prm.stop_hardware(AMR_PI_IP)
    except Exception as e:
        logger.warning(f"[bridge] Local Pi hardware shutdown cleanup error: {e}")
    for proc in list(_SPAWNED_GUI_PROCS):
        if proc and proc.poll() is None:
            try:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGINT)
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    os.killpg(pgid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        os.killpg(pgid, signal.SIGKILL)
            except Exception:
                pass
    _SPAWNED_GUI_PROCS.clear()


atexit.register(_cleanup_all_managed_processes)


@app.on_event('startup')
async def _startup():
    _install_access_log_redaction()
    sanitize_log_file(_WORKSPACE_ROOT / "logs" / "bridge_service.log")
    asyncio.create_task(_broadcast_loop())


@app.on_event('shutdown')
async def _shutdown():
    _cleanup_all_managed_processes()


# ---------------------------------------------------------------------------
# Built web dashboard static files & SPA fallback (registered AFTER /api & /ws)
# ---------------------------------------------------------------------------

_WEB_DIST_DIR = _WORKSPACE_ROOT / "app" / "web_dashboard" / "dist"
if not _WEB_DIST_DIR.is_dir():
    _WEB_DIST_DIR = Path(__file__).resolve().parents[1] / "web_dashboard" / "dist"
_WEB_ASSETS_DIR = _WEB_DIST_DIR / "assets"
if _WEB_ASSETS_DIR.is_dir():
    app.mount("/assets", StaticFiles(directory=str(_WEB_ASSETS_DIR)), name="web_assets")


@app.get("/")
async def serve_spa_root():
    index_file = _WEB_DIST_DIR / "index.html"
    if index_file.is_file():
        return FileResponse(index_file)
    return JSONResponse({"ok": True, "service": "AMR Control Bridge", "ui_built": False})


@app.get("/{full_path:path}")
async def serve_spa_fallback(full_path: str):
    norm = posixpath.normpath("/" + re.sub(r"/+", "/", full_path or ""))
    clean = norm.lstrip("/")
    if clean == "api" or clean.startswith("api/") or clean == "ws" or clean.startswith("ws/"):
        return JSONResponse({"detail": "Not Found"}, status_code=404)
    if clean and ".." not in Path(clean).parts:
        cand = (_WEB_DIST_DIR / clean).resolve()
        try:
            if cand.is_file() and cand.is_relative_to(_WEB_DIST_DIR.resolve()):
                return FileResponse(cand)
        except Exception:
            pass
    index_file = _WEB_DIST_DIR / "index.html"
    if index_file.is_file():
        return FileResponse(index_file)
    return JSONResponse({"detail": "Not Found"}, status_code=404)


# ---------------------------------------------------------------------------
# Entry point — spin ROS 2 in a daemon thread
# ---------------------------------------------------------------------------

def _ros_thread():
    global node
    executor = None
    try:
        os.environ['RCUTILS_LOGGING_SEVERITY_THRESHOLD'] = 'ERROR'
        if not rclpy.ok():
            rclpy.init(args=sys.argv)
        try:
            rclpy.logging.set_logger_level('', rclpy.logging.LoggingSeverity.ERROR)
        except Exception:
            pass
        node = AmrBridgeNode()
        logger.info("[bridge] AmrBridgeNode initialized and ready.")
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        try:
            while rclpy.ok() and not _SHUTDOWN_FLAG.is_set():
                executor.spin_once(timeout_sec=0.1)
        except Exception:
            pass
        finally:
            # Null out tf2 listener BEFORE destroying node to prevent core dump
            try:
                if node._tf_listener is not None:
                    node._tf_listener = None
                    node._tf_buffer   = None
            except Exception:
                pass
            try:
                if executor is not None:
                    executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass
    except Exception as e:
        print(f'[bridge] ROS thread error: {e}')
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    t = threading.Thread(target=_ros_thread, daemon=True)
    t.start()
    time.sleep(1.0)  # Give ROS a moment to initialise
    config = uvicorn.Config(
        app,
        host='0.0.0.0',
        port=AMR_BRIDGE_PORT,
        log_level='info',
        timeout_graceful_shutdown=1.5,
    )
    _UVICORN_SERVER = uvicorn.Server(config)
    _install_access_log_redaction()
    try:
        _UVICORN_SERVER.run()
    finally:
        _cleanup_all_managed_processes()
    _SHUTDOWN_FLAG.set()
    t.join(timeout=2.0)
    if _PENDING_REEXEC is not None:
        next_mode, next_pi_ip = _PENDING_REEXEC
        _configure_dds_environment(next_mode, next_pi_ip)
        script_path = str(Path(__file__).resolve())
        logger.info(f"[bridge] Re-execing bridge server in '{next_mode}' mode (pi_ip={next_pi_ip}, port={AMR_BRIDGE_PORT})...")
        os.execv(sys.executable, [
            sys.executable, script_path,
            '--mode', next_mode,
            '--pi-ip', next_pi_ip,
            '--port', str(AMR_BRIDGE_PORT),
        ])
