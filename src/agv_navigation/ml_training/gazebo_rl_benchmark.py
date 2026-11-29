#!/usr/bin/env python3
"""Automated Headless Gazebo Harmonic A/B Benchmark Runner.

Compares two navigation controller modes end-to-end in Gazebo Harmonic:
  - Mode A (``baseline``): Classical Dijkstra + Fixed MPPI (``enable_rl_mppi_tuner:=false``)
  - Mode B (``rl_adaptive``): Classical Dijkstra + RL-Adaptive MPPI (``enable_rl_mppi_tuner:=true``)

For each mode, starts a fresh headless ``agv_description/navigation_launch.py``
session (Gazebo + ros_gz_bridge + RSP + EKF + map_server + AMCL), launches
``run_logger`` and ``route_runner`` with ``use_sim_time:=true``, waits for
``/tf`` (``map -> base_link``) and ``/scan``, runs a multi-waypoint patrol
mission spanning open floor, the warehouse doorway (``x=3.0, y=2.0..3.75``),
storage alcove, and shelf aisles, records ``/agv_mppi_tuner`` adaptation
samples, tears down every process group cleanly, and generates an A/B report
via ``analyze_benchmark_logs.py``.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

import analyze_benchmark_logs as analyzer  # noqa: E402

DEFAULT_WAYPOINTS: List[Tuple[float, float]] = [
    (1.80, 2.70),
    (4.10, 2.60),
    (5.60, -0.90),
    (4.10, 2.60),
    (1.80, 2.70),
    (-2.60, 1.90),
    (0.10, 0.10),
]

MODE_SPECS: Dict[str, Dict[str, Any]] = {
    "baseline": {
        "label": "Classical Dijkstra + Fixed MPPI",
        "enable_rl_mppi_tuner": False,
    },
    "rl_adaptive": {
        "label": "Classical Dijkstra + RL-Adaptive MPPI",
        "enable_rl_mppi_tuner": True,
    },
}

_STRAY_PROC_PATTERNS: Tuple[str, ...] = (
    "gz sim",
    "ruby.*gz",
    "parameter_bridge",
    "nav2_amcl",
    "nav2_map_server",
    "nav2_lifecycle_manager",
    "ekf_node",
    "robot_state_publisher",
    "agv_navigation/route_runner",
    "agv_navigation/run_logger",
    "route_runner",
    "run_logger",
)


def _detect_workspace_root(explicit: Optional[str] = None) -> str:
    if explicit:
        return os.path.abspath(explicit)
    env_ws = os.environ.get("AMR_WS", "").strip()
    if env_ws:
        return os.path.abspath(env_ws)
    return os.path.abspath(os.path.join(_THIS_DIR, "..", "..", ".."))


def _build_ros_env(ws_root: str) -> Dict[str, str]:
    """Source ROS 2 Jazzy + workspace install/setup.bash and capture env dict."""
    ros_setup = "/opt/ros/jazzy/setup.bash"
    ws_setup = os.path.join(ws_root, "install", "setup.bash")
    cmd = (
        f'set -e; '
        f'if [ -f "{ros_setup}" ]; then source "{ros_setup}"; fi; '
        f'if [ -f "{ws_setup}" ]; then source "{ws_setup}"; fi; '
        f'env -0'
    )
    proc = subprocess.run(
        ["bash", "-c", cmd],
        capture_output=True,
        check=True,
    )
    env: Dict[str, str] = {}
    for entry in proc.stdout.split(b"\x00"):
        if not entry or b"=" not in entry:
            continue
        k, v = entry.split(b"=", 1)
        env[k.decode("utf-8", errors="replace")] = v.decode("utf-8", errors="replace")
    env["AMR_WS"] = ws_root
    env.setdefault("PYTHONUNBUFFERED", "1")
    return env


def _spawn_pgrp(
    cmd: Sequence[str],
    env: Dict[str, str],
    log_path: str,
) -> subprocess.Popen:
    os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    log_fh = open(log_path, "w", encoding="utf-8", buffering=1)
    proc = subprocess.Popen(
        list(cmd),
        env=env,
        stdout=log_fh,
        stderr=subprocess.STDOUT,
        stdin=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )
    proc._bench_log_fh = log_fh  # type: ignore[attr-defined]
    return proc


def _terminate_pgrp(
    proc: Optional[subprocess.Popen],
    name: str,
    first_signal: int = signal.SIGTERM,
    grace_sec: float = 4.0,
) -> None:
    if proc is None:
        return
    try:
        if proc.poll() is None:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, first_signal)
            deadline = time.monotonic() + grace_sec
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    break
                time.sleep(0.15)
            if proc.poll() is None and first_signal != signal.SIGTERM:
                os.killpg(pgid, signal.SIGTERM)
                deadline2 = time.monotonic() + 2.0
                while time.monotonic() < deadline2:
                    if proc.poll() is not None:
                        break
                    time.sleep(0.15)
            if proc.poll() is None:
                os.killpg(pgid, signal.SIGKILL)
                proc.wait(timeout=3.0)
    except ProcessLookupError:
        pass
    except Exception as exc:
        print(f"[WARN] Error terminating {name}: {exc}", file=sys.stderr)
    finally:
        fh = getattr(proc, "_bench_log_fh", None)
        if fh is not None:
            try:
                fh.close()
            except Exception:
                pass


def _cleanup_stray_processes() -> None:
    """Kill any leftover Gazebo / Nav2 / route_runner / run_logger processes."""
    self_pid = os.getpid()
    parent_pid = os.getppid()
    for sig in (signal.SIGTERM, signal.SIGKILL):
        any_found = False
        for pat in _STRAY_PROC_PATTERNS:
            res = subprocess.run(
                ["pgrep", "-f", pat],
                capture_output=True,
                text=True,
            )
            if res.returncode != 0:
                continue
            for line in res.stdout.splitlines():
                line = line.strip()
                if not line.isdigit():
                    continue
                pid = int(line)
                if pid in (self_pid, parent_pid):
                    continue
                # Never kill this benchmark script itself
                try:
                    with open(f"/proc/{pid}/cmdline", "rb") as cf:
                        cmdline = cf.read().decode("utf-8", errors="replace")
                    if "gazebo_rl_benchmark.py" in cmdline:
                        continue
                    os.kill(pid, sig)
                    any_found = True
                except (ProcessLookupError, PermissionError, FileNotFoundError):
                    continue
        if not any_found:
            break
        if sig == signal.SIGTERM:
            time.sleep(1.5)


def _is_doorway_zone(x: float, y: float) -> bool:
    """warehouse.world doorway spans x=3.0, y=2.0..3.75 (plus immediate approach)."""
    return (1.8 <= x <= 4.3) and (1.5 <= y <= 4.0)


def _summarize_tuner_samples(samples: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    if not samples:
        return {"total_samples": 0, "doorway": {}, "open_floor": {}}

    def _agg(subset: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
        if not subset:
            return {"count": 0}
        keys = (
            "cruise_linear_speed",
            "lookahead_dist",
            "w_cross_track",
            "w_heading",
            "static_rep_dist",
            "static_w_rep",
            "infer_ms",
        )
        out: Dict[str, Any] = {"count": len(subset)}
        for k in keys:
            vals = [float(s[k]) for s in subset if k in s and s[k] is not None]
            if vals:
                out[f"mean_{k}"] = round(sum(vals) / len(vals), 4)
        out["evading_ticks"] = sum(1 for s in subset if s.get("is_evading"))
        out["drift_derated_ticks"] = sum(1 for s in subset if s.get("drift_derated"))
        return out

    doorway = [s for s in samples if _is_doorway_zone(float(s.get("x", 0.0)), float(s.get("y", 0.0)))]
    open_floor = [s for s in samples if not _is_doorway_zone(float(s.get("x", 0.0)), float(s.get("y", 0.0)))]
    return {
        "total_samples": len(samples),
        "overall": _agg(samples),
        "doorway": _agg(doorway),
        "open_floor": _agg(open_floor),
    }


def _run_ros_driver_subprocess(
    mode_name: str,
    waypoints: Sequence[Tuple[float, float]],
    startup_timeout: float,
    goal_timeout: float,
    out_json_path: str,
    ros_env: Dict[str, str],
) -> Dict[str, Any]:
    """Invoke this script in ``--_ros-driver`` mode with sourced ROS 2 env."""
    payload = {
        "mode": mode_name,
        "waypoints": [[float(x), float(y)] for x, y in waypoints],
        "startup_timeout": float(startup_timeout),
        "goal_timeout": float(goal_timeout),
        "out_json_path": out_json_path,
    }
    cmd = [
        sys.executable,
        os.path.abspath(__file__),
        "--_ros-driver",
        json.dumps(payload),
        "--ros-args",
        "-p",
        "use_sim_time:=true",
    ]
    proc = subprocess.run(cmd, env=ros_env)
    if os.path.isfile(out_json_path):
        with open(out_json_path, "r", encoding="utf-8") as f:
            return json.load(f)
    return {
        "ready": False,
        "error": f"ROS driver exited with code {proc.returncode} without writing output JSON.",
        "waypoints": [],
        "tuner_samples": [],
    }


def _ros_driver_entry(payload_json: str, ros_args: Sequence[str]) -> int:
    """ROS 2 client node running inside a clean sourced subprocess per mode."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    cfg = json.loads(payload_json)
    mode_name: str = cfg["mode"]
    waypoints: List[Tuple[float, float]] = [(float(x), float(y)) for x, y in cfg["waypoints"]]
    startup_timeout: float = float(cfg["startup_timeout"])
    goal_timeout: float = float(cfg["goal_timeout"])
    out_json_path: str = cfg["out_json_path"]

    rclpy.init(args=list(ros_args))

    class BenchmarkDriverNode(Node):
        def __init__(self) -> None:
            super().__init__(f"gazebo_benchmark_driver_{mode_name}")
            if not self.has_parameter("use_sim_time"):
                self.declare_parameter("use_sim_time", True)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

            self.has_scan = False
            self.has_tf = False
            self.pose_x = 0.0
            self.pose_y = 0.0

            self.agv_state = "IDLE"
            self.state_seq = 0
            self.state_history: List[Tuple[int, str, float]] = []
            self.tuner_samples: List[Dict[str, Any]] = []

            scan_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            self.create_subscription(LaserScan, "/scan", self._scan_cb, scan_qos)
            self.create_subscription(String, "/agv_state", self._state_cb, 10)
            self.create_subscription(String, "/agv_mppi_tuner", self._tuner_cb, 10)

        def _scan_cb(self, _msg: LaserScan) -> None:
            self.has_scan = True

        def _state_cb(self, msg: String) -> None:
            st = msg.data.strip().upper()
            self.agv_state = st
            self.state_seq += 1
            self.state_history.append((self.state_seq, st, time.monotonic()))

        def _tuner_cb(self, msg: String) -> None:
            self.poll_tf()
            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            data["x"] = round(self.pose_x, 3)
            data["y"] = round(self.pose_y, 3)
            data["wall_time"] = round(time.monotonic(), 3)
            self.tuner_samples.append(data)

        def poll_tf(self) -> bool:
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    "map",
                    "base_link",
                    rclpy.time.Time(),
                )
                self.pose_x = float(tf_msg.transform.translation.x)
                self.pose_y = float(tf_msg.transform.translation.y)
                self.has_tf = True
                return True
            except TransformException:
                return False

        def publish_goal(self, gx: float, gy: float) -> None:
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = float(gx)
            msg.pose.position.y = float(gy)
            msg.pose.position.z = 0.0
            msg.pose.orientation.w = 1.0
            self.goal_pub.publish(msg)

    node = BenchmarkDriverNode()
    result: Dict[str, Any] = {
        "mode": mode_name,
        "ready": False,
        "error": None,
        "waypoints": [],
        "tuner_samples": [],
    }

    try:
        # 1. Wait for /tf (map -> base_link), /scan, and /goal_pose subscriber (route_runner)
        t_wait_start = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t_wait_start) < startup_timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            tf_ok = node.poll_tf()
            sub_ok = node.goal_pub.get_subscription_count() >= 1
            if tf_ok and node.has_scan and sub_ok:
                result["ready"] = True
                break

        if not result["ready"]:
            result["error"] = (
                f"Startup timeout ({startup_timeout:.1f}s): "
                f"tf={node.has_tf}, scan={node.has_scan}, "
                f"goal_subs={node.goal_pub.get_subscription_count()}"
            )
            print(f"[{mode_name}] {result['error']}", flush=True)
            return 1

        # Brief settle so route_runner completes odom_callback / TF warm-up
        settle_until = time.monotonic() + 1.5
        while rclpy.ok() and time.monotonic() < settle_until:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.poll_tf()

        print(
            f"[{mode_name}] Ready! TF pose=({node.pose_x:.2f}, {node.pose_y:.2f}). "
            f"Executing {len(waypoints)} waypoints...",
            flush=True,
        )

        # 2. Sequential waypoint execution
        for idx, (gx, gy) in enumerate(waypoints, start=1):
            start_seq = node.state_seq
            t_goal_start = time.monotonic()
            node.publish_goal(gx, gy)
            last_pub = t_goal_start
            retries = 0

            saw_active = False
            goal_status = "TIMEOUT"
            final_state = node.agv_state

            while rclpy.ok() and (time.monotonic() - t_goal_start) < goal_timeout:
                rclpy.spin_once(node, timeout_sec=0.1)
                node.poll_tf()

                # Check any state transitions recorded since goal was published
                new_events = [ev for ev in node.state_history if ev[0] > start_seq]
                if new_events:
                    start_seq = new_events[-1][0]
                    for _, st, _ in new_events:
                        final_state = st
                        if st in ("PLANNING", "NAVIGATING", "YIELDING", "DETOURING", "RE_ROUTING", "RECOVERY"):
                            saw_active = True
                        elif st in ("ESTOP", "MAP_MISMATCH"):
                            goal_status = f"FAULT:{st}"
                            break
                        elif st == "ARRIVED":
                            goal_status = "ARRIVED"
                            break
                        elif st == "IDLE" and saw_active:
                            goal_status = "IDLE_DONE"
                            break
                    if goal_status != "TIMEOUT":
                        break

                # Retry goal publish once or twice if route_runner didn't acknowledge within 2.5s
                if not saw_active and retries < 2 and (time.monotonic() - last_pub) > 2.5:
                    retries += 1
                    node.publish_goal(gx, gy)
                    last_pub = time.monotonic()

            elapsed = round(time.monotonic() - t_goal_start, 2)
            node.poll_tf()
            dist_err = round(math.hypot(gx - node.pose_x, gy - node.pose_y), 3)
            wp_rec = {
                "index": idx,
                "goal_x": gx,
                "goal_y": gy,
                "status": goal_status,
                "final_state": final_state,
                "elapsed_sec": elapsed,
                "end_pose_x": round(node.pose_x, 3),
                "end_pose_y": round(node.pose_y, 3),
                "dist_to_target_m": dist_err,
            }
            result["waypoints"].append(wp_rec)
            print(
                f"[{mode_name}] Waypoint {idx}/{len(waypoints)} ({gx:.2f}, {gy:.2f}) -> "
                f"{goal_status} in {elapsed:.1f}s (dist_err={dist_err:.3f}m)",
                flush=True,
            )
            if goal_status.startswith("FAULT:"):
                result["error"] = f"Aborted on {goal_status} at waypoint {idx}"
                break

        result["tuner_samples"] = node.tuner_samples
        return 0
    finally:
        with open(out_json_path, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _find_session_csv(
    logs_dir: str,
    before_csvs: set,
    launch_start_epoch: float,
) -> Optional[str]:
    after_csvs = set(glob.glob(os.path.join(logs_dir, "navigation_run_*.csv")))
    new_csvs = sorted(after_csvs - before_csvs)
    if new_csvs:
        return new_csvs[-1]
    latest_link = os.path.join(logs_dir, "latest_run.csv")
    if os.path.exists(latest_link):
        real_p = os.path.realpath(latest_link)
        if os.path.isfile(real_p) and os.path.getmtime(real_p) >= (launch_start_epoch - 1.0):
            return real_p
    return None


def run_single_mode(
    mode_name: str,
    map_name: str,
    waypoints: Sequence[Tuple[float, float]],
    startup_timeout: float,
    goal_timeout: float,
    ws_root: str,
    ros_env: Dict[str, str],
) -> Dict[str, Any]:
    """Launch a fresh Gazebo + Nav2 localization + route_runner + run_logger session for one mode."""
    spec = MODE_SPECS[mode_name]
    enable_rl = bool(spec["enable_rl_mppi_tuner"])
    logs_dir = os.path.join(ws_root, "logs")
    os.makedirs(logs_dir, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")

    print("\n" + "=" * 72, flush=True)
    print(f"STARTING MODE: {mode_name} ({spec['label']})", flush=True)
    print(f"  map: {map_name} | enable_rl_mppi_tuner: {enable_rl}", flush=True)
    print("=" * 72, flush=True)

    _cleanup_stray_processes()
    before_csvs = set(glob.glob(os.path.join(logs_dir, "navigation_run_*.csv")))
    launch_start_epoch = time.time()

    nav_proc: Optional[subprocess.Popen] = None
    logger_proc: Optional[subprocess.Popen] = None
    runner_proc: Optional[subprocess.Popen] = None

    with tempfile.NamedTemporaryFile(
        prefix=f"bench_{mode_name}_", suffix=".json", delete=False
    ) as tmp_f:
        driver_json_path = tmp_f.name

    try:
        nav_cmd = [
            "ros2", "launch", "agv_description", "navigation_launch.py",
            f"map:={map_name}",
            "headless:=true",
            "use_rviz:=false",
        ]
        nav_proc = _spawn_pgrp(
            nav_cmd,
            ros_env,
            os.path.join(logs_dir, f"benchmark_{mode_name}_nav_{ts}.log"),
        )
        time.sleep(3.0)

        logger_cmd = [
            "ros2", "run", "agv_navigation", "run_logger",
            "--ros-args", "-p", "use_sim_time:=true",
        ]
        logger_proc = _spawn_pgrp(
            logger_cmd,
            ros_env,
            os.path.join(logs_dir, f"benchmark_{mode_name}_logger_{ts}.log"),
        )

        rl_str = "true" if enable_rl else "false"
        runner_cmd = [
            "ros2", "run", "agv_navigation", "route_runner",
            "--ros-args",
            "-p", "use_sim_time:=true",
            "-p", f"map_name:={map_name}",
            "-p", f"enable_rl_mppi_tuner:={rl_str}",
        ]
        runner_proc = _spawn_pgrp(
            runner_cmd,
            ros_env,
            os.path.join(logs_dir, f"benchmark_{mode_name}_runner_{ts}.log"),
        )

        driver_res = _run_ros_driver_subprocess(
            mode_name=mode_name,
            waypoints=waypoints,
            startup_timeout=startup_timeout,
            goal_timeout=goal_timeout,
            out_json_path=driver_json_path,
            ros_env=ros_env,
        )
    finally:
        # Send SIGINT first to run_logger so destroy_node() flushes CSV & SESSION_END cleanly
        _terminate_pgrp(logger_proc, "run_logger", first_signal=signal.SIGINT, grace_sec=4.0)
        _terminate_pgrp(runner_proc, "route_runner", first_signal=signal.SIGTERM, grace_sec=4.0)
        _terminate_pgrp(nav_proc, "navigation_launch", first_signal=signal.SIGTERM, grace_sec=5.0)
        _cleanup_stray_processes()
        if os.path.isfile(driver_json_path):
            try:
                os.remove(driver_json_path)
            except OSError:
                pass

    csv_path = _find_session_csv(logs_dir, before_csvs, launch_start_epoch)
    csv_metrics = analyzer.analyze_csv(csv_path, label=mode_name) if csv_path else None
    tuner_summary = _summarize_tuner_samples(driver_res.get("tuner_samples", []))

    wp_list = driver_res.get("waypoints", [])
    arrived_count = sum(1 for w in wp_list if w.get("status") in ("ARRIVED", "IDLE_DONE"))

    return {
        "mode": mode_name,
        "label": spec["label"],
        "enable_rl_mppi_tuner": enable_rl,
        "ready": bool(driver_res.get("ready", False)),
        "error": driver_res.get("error"),
        "waypoints_completed": arrived_count,
        "waypoints_total": len(waypoints),
        "waypoints": wp_list,
        "csv_path": csv_path,
        "metrics": csv_metrics,
        "tuner_summary": tuner_summary,
    }


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Automated headless Gazebo Harmonic A/B benchmark: Baseline MPPI vs RL-Adaptive MPPI."
    )
    parser.add_argument(
        "--map",
        type=str,
        default="warehouse_map",
        help="Map name passed to navigation_launch.py and route_runner (default: warehouse_map).",
    )
    parser.add_argument(
        "--goal-timeout",
        type=float,
        default=45.0,
        help="Per-waypoint timeout in seconds (default: 45).",
    )
    parser.add_argument(
        "--startup-timeout",
        type=float,
        default=45.0,
        help="Timeout waiting for /tf (map->base_link) and /scan in seconds (default: 45).",
    )
    parser.add_argument(
        "--output-json",
        type=str,
        default="logs/rl_benchmark_summary.json",
        help="Output summary JSON path (default: logs/rl_benchmark_summary.json).",
    )
    parser.add_argument(
        "--modes",
        nargs="+",
        choices=list(MODE_SPECS.keys()),
        default=["baseline", "rl_adaptive"],
        help="Benchmark modes to execute (default: baseline rl_adaptive).",
    )
    parser.add_argument(
        "--workspace",
        type=str,
        default=None,
        help="Optional path to AMR workspace root (defaults to AMR_WS or repo root).",
    )
    # Internal flag used to run the per-mode rclpy driver inside sourced ROS 2 env
    parser.add_argument(
        "--_ros-driver",
        type=str,
        default=None,
        help=argparse.SUPPRESS,
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args, unknown = parser.parse_known_args(argv)

    if args._ros_driver is not None:
        return _ros_driver_entry(args._ros_driver, unknown)

    if unknown:
        parser.error(f"Unrecognized arguments: {' '.join(unknown)}")

    ws_root = _detect_workspace_root(args.workspace)
    output_json = (
        args.output_json
        if os.path.isabs(args.output_json)
        else os.path.join(ws_root, args.output_json)
    )

    ros_env = _build_ros_env(ws_root)

    mode_results: Dict[str, Dict[str, Any]] = {}
    for mode_name in args.modes:
        mode_results[mode_name] = run_single_mode(
            mode_name=mode_name,
            map_name=args.map,
            waypoints=DEFAULT_WAYPOINTS,
            startup_timeout=args.startup_timeout,
            goal_timeout=args.goal_timeout,
            ws_root=ws_root,
            ros_env=ros_env,
        )

    summary: Dict[str, Any] = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "workspace": ws_root,
        "map": args.map,
        "goal_timeout_sec": args.goal_timeout,
        "startup_timeout_sec": args.startup_timeout,
        "waypoints": [{"x": x, "y": y} for x, y in DEFAULT_WAYPOINTS],
        "modes": mode_results,
    }

    base_res = mode_results.get("baseline")
    rl_res = mode_results.get("rl_adaptive")
    if base_res and rl_res and base_res.get("metrics") and rl_res.get("metrics"):
        ab_report = analyzer.compare_runs(base_res["metrics"], rl_res["metrics"])
        summary["ab_comparison"] = ab_report["comparison"]
        print("\n" + analyzer.format_comparison_table(ab_report))
        print("\n% --- LaTeX Table Rows ---")
        print(analyzer.format_latex_rows(ab_report))
    else:
        valid_runs = [r["metrics"] for r in mode_results.values() if r.get("metrics")]
        if valid_runs:
            print("\n" + analyzer.format_single_run_table(valid_runs))

    if rl_res and rl_res.get("tuner_summary", {}).get("total_samples", 0) > 0:
        tsum = rl_res["tuner_summary"]
        print("\nRL-Adaptive MPPI Tuner Behavior (Doorway vs Open Floor):")
        print(json.dumps(tsum, indent=2))

    os.makedirs(os.path.dirname(os.path.abspath(output_json)), exist_ok=True)
    with open(output_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"\nBenchmark summary saved to: {output_json}")

    any_failed = any(not r.get("ready") or r.get("error") for r in mode_results.values())
    return 1 if any_failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
