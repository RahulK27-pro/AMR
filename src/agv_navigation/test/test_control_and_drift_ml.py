"""Unit, parity, latency, and integration tests for ML motor feedforward,
early slip/drift detection, RouteRunner two-tier mitigation, BT safe abort,
and 38-column run_logger CSV compatibility.
"""

import csv
import importlib
import json
import math
import os
import platform
import site
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
ML_TRAIN_DIR = os.path.join(PKG_SRC, "ml_training")

for _p in (PKG_SRC, HW_DRIVE_DIR, ML_TRAIN_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

try:
    import py_trees  # noqa: F401
except ImportError:
    _user_site = site.getusersitepackages()
    if os.path.isdir(_user_site) and _user_site not in sys.path:
        sys.path.append(_user_site)

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from agv_navigation.ml_perception import (
    CLASS_PERSON,
    DRIFT_FEATURE_NAMES,
    DRIFT_WINDOW_SIZE,
    DriftDetectorRuntime,
    TrackedObstacle,
    extract_drift_window_features,
)

try:
    import torch
    HAS_TORCH = True
except ImportError:
    HAS_TORCH = False


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _load_hw_drive_module():
    import amr_hardware_drive_node as hdn
    return hdn


def _eval_npz_ff(npz_data, feat7):
    x = np.asarray(feat7, dtype=np.float32)[None, :]
    z = (x - npz_data["mean"]) / npz_data["std"]
    h1 = np.maximum(0.0, z @ npz_data["w1"].T + npz_data["b1"])
    h2 = np.maximum(0.0, h1 @ npz_data["w2"].T + npz_data["b2"])
    raw = float((h2 @ npz_data["w3"].T + npz_data["b3"]).reshape(-1)[0])
    anchor = float(npz_data["ff_offset"]) + float(npz_data["ff_slope"]) * float(x[0, 1])
    pred = anchor + float(npz_data["residual_bound"]) * math.tanh(raw)
    return float(max(0.0, min(float(npz_data["max_pwm_cap"]), pred)))


def _make_sample15(
    t_sec: float,
    cmd_v: float,
    cmd_w: float,
    ekf_vx: float,
    ekf_wz: float,
    ekf_x: float,
    ekf_y: float,
    map_x: float,
    map_y: float,
    map_yaw_rad: float,
    cov_xx: float = 0.0005,
    cov_yy: float = 0.0005,
    cov_yaw: float = 0.004,
    min_scan: float = 1.2,
    valid_beams: float = 220.0,
) -> np.ndarray:
    return np.array(
        [
            t_sec, cmd_v, cmd_w, ekf_vx, ekf_wz, ekf_x, ekf_y,
            map_x, map_y, map_yaw_rad, cov_xx, cov_yy, cov_yaw,
            min_scan, valid_beams,
        ],
        dtype=np.float64,
    )


def _read_csv_segments(csv_path: str, require_beams_80: bool = True):
    """Lightweight segment reader matching train_drift_detector._extract_segments_from_csv."""
    segments = []
    cur_seg = []
    prev_t = None
    prev_ekf = None
    prev_map = None
    with open(csv_path, "r") as fh:
        for row in csv.DictReader(fh):
            if row.get("state") != "NAVIGATING":
                if len(cur_seg) >= DRIFT_WINDOW_SIZE:
                    segments.append(np.asarray(cur_seg, dtype=np.float64))
                cur_seg = []
                prev_t = None
                continue
            try:
                t_sec = float(row["ros_time_sec"])
                cmd_v = float(row["cmd_v"])
                cmd_w = float(row["cmd_w"])
                ekf_vx = float(row["ekf_vx"])
                ekf_wz = float(row["ekf_wz"])
                ekf_x = float(row["ekf_x"])
                ekf_y = float(row["ekf_y"])
                map_x = float(row["map_x"])
                map_y = float(row["map_y"])
                map_yaw_rad = math.radians(float(row["map_yaw_deg"]))
                cov_xx = float(row["amcl_cov_xx"])
                cov_yy = float(row["amcl_cov_yy"])
                cov_yaw = float(row["amcl_cov_yaw"])
                min_scan = float(row["min_scan_dist_m"])
                num_beams = float(row["num_valid_beams"])
            except (KeyError, TypeError, ValueError):
                if len(cur_seg) >= DRIFT_WINDOW_SIZE:
                    segments.append(np.asarray(cur_seg, dtype=np.float64))
                cur_seg = []
                prev_t = None
                continue

            active = (cov_xx > 0.0) and (abs(cmd_v) >= 0.02 or abs(cmd_w) >= 0.10)
            if require_beams_80:
                active = active and (num_beams >= 80.0)
            continuous = True
            if prev_t is not None and prev_ekf is not None and prev_map is not None:
                dt = t_sec - prev_t
                if dt <= 0.0 or dt > 0.25:
                    continuous = False
                if math.hypot(ekf_x - prev_ekf[0], ekf_y - prev_ekf[1]) > 0.25:
                    continuous = False
                if math.hypot(map_x - prev_map[0], map_y - prev_map[1]) > 0.25:
                    continuous = False

            s15 = _make_sample15(
                t_sec, cmd_v, cmd_w, ekf_vx, ekf_wz, ekf_x, ekf_y,
                map_x, map_y, map_yaw_rad, cov_xx, cov_yy, cov_yaw, min_scan, num_beams,
            )
            if not active or not continuous:
                if len(cur_seg) >= DRIFT_WINDOW_SIZE:
                    segments.append(np.asarray(cur_seg, dtype=np.float64))
                cur_seg = [s15] if active else []
            else:
                cur_seg.append(s15)
            prev_t = t_sec
            prev_ekf = (ekf_x, ekf_y)
            prev_map = (map_x, map_y)

    if len(cur_seg) >= DRIFT_WINDOW_SIZE:
        segments.append(np.asarray(cur_seg, dtype=np.float64))
    return segments


# ── 1. Pure-Python Motor Feedforward Node Tests ──────────────────────────────


def test_hardware_drive_node_zero_heavy_deps_and_no_ament_fallback(monkeypatch):
    """Verify amr_hardware_drive_node runs with zero numpy/torch/sklearn and without ament_index_python."""
    hw_script = os.path.join(HW_DRIVE_DIR, "amr_hardware_drive_node.py")
    with open(hw_script, "r") as f:
        src = f.read()
    for forbidden in ("import numpy", "from numpy", "import torch", "from torch", "import sklearn", "from sklearn"):
        assert forbidden not in src

    hdn = _load_hw_drive_module()
    monkeypatch.setitem(sys.modules, "ament_index_python", None)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", None)

    node = hdn.AMRHardwareDriveNode()
    try:
        assert node.mock_mode is True
        assert node.ml_ff_active is True
        assert node._ff_model is not None
    finally:
        node.destroy_node()


def test_hardware_drive_mlp_ff_parity_and_safety_bounds():
    """Verify <1e-5% PWM parity vs motor_feedforward.npz across all motion regimes, deadband, and cap."""
    hdn = _load_hw_drive_module()
    npz_path = os.path.join(PKG_SRC, "models", "motor_feedforward.npz")
    json_path = os.path.join(WS_ROOT, "src", "agv_description", "config", "motor_feedforward.json")
    assert os.path.exists(npz_path) and os.path.exists(json_path)

    with np.load(npz_path, allow_pickle=False) as npz:
        npz_dict = {k: npz[k] for k in npz.files}

    node = hdn.AMRHardwareDriveNode()
    try:
        assert node.ml_ff_active is True
        sigma = float(npz_dict["still_blend_sigma"])

        # Forward, reverse, pivot, acceleration, deceleration, and high-speed saturation envelope
        scenarios = [
            ("left",  0.10, 0.00,  0.10,  0.08,  0.00, 0.02),   # forward cruise
            ("right", 0.13, 0.00,  0.002, 0.02,  0.01, 0.02),   # breakaway start
            ("left", -0.10, 0.00, -0.09, -0.05, -0.01, 0.02),   # reverse accel
            ("right", -0.12, 0.00, -0.12, -0.15, 0.02, 0.02),   # reverse decel
            ("left", -0.06, 0.50, -0.05,  0.00,  0.00, 0.02),   # pivot left wheel
            ("right", 0.06, 0.50,  0.05,  0.00,  0.00, 0.02),   # pivot right wheel
            ("right", 0.28, 0.20,  0.28,  0.20,  0.12, 0.02),   # >30% PWM regime
            ("left",  0.40, 0.00,  0.40,  0.40,  0.15, 0.02),   # 35% max_pwm_cap clamp
        ]
        for side, tv, wz, vf, prev_tv, slow_b, dt in scenarios:
            node.target_wz = wz
            st = node._wheel_pi[side]
            sign = 1 if tv >= 0.0 else -1
            st["v_filt"] = vf
            st["integ"] = 0.0
            st["prev_sign"] = sign
            st["prev_target_v"] = prev_tv
            st["slow_integ_bias"] = slow_b

            node._compute_wheel_duty(side, tv, dt)
            node_ff = st["last_ff"]

            speed_tgt = abs(tv)
            dv_tgt = max(-1.5, min(1.5, (speed_tgt - abs(prev_tv)) / max(0.005, dt)))
            still_blend = math.exp(-((vf / sigma) ** 2))
            feat7 = [
                -1.0 if side == "left" else 1.0,
                speed_tgt,
                float(sign),
                abs(wz),
                dv_tgt,
                still_blend,
                slow_b,
            ]
            npz_ff = _eval_npz_ff(npz_dict, feat7)
            assert abs(node_ff - npz_ff) < 1e-5, f"Parity mismatch for {side} tv={tv}: {node_ff} vs {npz_ff}"

        # Zero-velocity deadband (< 0.005 m/s -> 0.0% duty)
        duty_zero = node._compute_wheel_duty("left", 0.004, 0.02)
        assert duty_zero == 0.0
        assert node._wheel_pi["left"]["last_ff"] == 0.0

        # Safety clamp max_pwm_cap
        node.max_pwm_cap = 22.0
        node._wheel_pi["left"]["v_filt"] = 0.0
        node._wheel_pi["left"]["integ"] = 0.15
        duty_clamped = node._compute_wheel_duty("left", 0.30, 0.02)
        assert duty_clamped <= 22.0
        assert node._wheel_pi["left"]["last_ff"] <= 22.0

        # Latency budget check (< 0.2 ms x86, 4x relaxed on ARM64) + deterministic output
        sample = [1.0, 0.10, 1.0, 0.20, 0.10, 0.10, 0.02]
        out_ref = node._eval_ff_mlp(sample)
        assert math.isfinite(out_ref) and 0.0 <= out_ref <= node.max_pwm_cap
        for _ in range(50):
            assert node._eval_ff_mlp(sample) == out_ref
        t0 = time.perf_counter()
        for _ in range(2000):
            node._eval_ff_mlp(sample)
        infer_ms = (time.perf_counter() - t0) * 1000.0 / 2000.0
        is_arm = platform.machine().lower().startswith(("aarch64", "arm"))
        assert infer_ms < (0.2 * 4.0 if is_arm else 0.2)
    finally:
        node.destroy_node()


def test_hardware_drive_fallbacks_and_telemetry_mock_publish():
    """Verify linear FF fallback (disabled & missing file) and /motor_telemetry JSON publishing in mock mode."""
    hdn = _load_hw_drive_module()

    # 1. Disabled via use_ml_feedforward=False
    node_off = hdn.AMRHardwareDriveNode()
    try:
        node_off.use_ml_feedforward = False
        node_off._load_ff_model()
        assert node_off.ml_ff_active is False
        node_off._wheel_pi["left"]["v_filt"] = 0.001
        node_off._compute_wheel_duty("left", 0.10, 0.02)
        base_ff = max(node_off.ff_offset + node_off.ff_slope * 0.10, 6.0)
        still_blend = math.exp(-((0.001 / 0.015) ** 2))
        expected_lin = max(0.0, node_off.breakaway_pwm - base_ff) * still_blend
        expected_total = base_ff + expected_lin
        assert math.isclose(node_off._wheel_pi["left"]["last_ff"], expected_total, abs_tol=1e-6)
    finally:
        node_off.destroy_node()

    # 2. Missing explicit ff_model_path
    node_miss = hdn.AMRHardwareDriveNode()
    try:
        node_miss.use_ml_feedforward = True
        node_miss.ff_model_path_param = "/tmp/nonexistent_motor_ff_xyz_12345.json"
        node_miss._load_ff_model()
        assert node_miss.ml_ff_active is False
        assert node_miss._ff_model is None
    finally:
        node_miss.destroy_node()

    # 3. Mock mode /motor_telemetry publishing
    node = hdn.AMRHardwareDriveNode()
    published = []
    try:
        node.motor_telemetry_pub = SimpleNamespace(publish=lambda m: published.append(json.loads(m.data)))
        cmd = Twist()
        cmd.linear.x = 0.10
        cmd.angular.z = 0.20
        node.cmd_vel_callback(cmd)
        # Force 50 Hz odometry ticks with non-zero dt so the S-curve ramps past the 0.005 m/s deadband
        for idx in range(10):
            node.last_odom_time = rclpy.time.Time(
                nanoseconds=max(0, node.get_clock().now().nanoseconds - 20_000_000),
                clock_type=node.get_clock().clock_type,
            )
            node.last_cmd_time = node.get_clock().now()
            if idx == 9:
                published.clear()
                node._last_telemetry_sec = 0.0
            else:
                node._last_telemetry_sec = node.get_clock().now().nanoseconds / 1e9
            node.update_odometry()
        assert len(published) == 1
        tel = published[0]
        for k in ("v_tgt_l", "v_tgt_r", "v_meas_l", "v_meas_r", "duty_l", "duty_r", "ff_l", "ff_r", "integ_l", "integ_r", "ml_ff_active"):
            assert k in tel
        assert tel["ml_ff_active"] is True
        assert tel["duty_l"] > 0.0 and tel["duty_r"] > 0.0
    finally:
        node.destroy_node()


# ── 2. End-to-End Real Hardware CSV Ingestion in train_motor_ff.py ──────────


def test_train_motor_ff_real_hardware_ingestion_from_run_logger_csv(tmp_path):
    """Verify train_motor_ff ingests a 38-column run_logger CSV and enters real_hardware mode."""
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir(parents=True)
    csv_path = logs_dir / "navigation_run_20261129_010000.csv"

    header = [
        "ros_time_sec", "state", "map_x", "map_y", "map_yaw_deg",
        "amcl_x", "amcl_y", "amcl_yaw_deg", "amcl_cov_xx", "amcl_cov_yy", "amcl_cov_yaw",
        "ekf_x", "ekf_y", "ekf_vx", "ekf_wz", "cmd_v", "cmd_w",
        "path_len", "current_target_idx", "dist_to_goal",
        "min_scan_dist_m", "num_valid_beams",
        "ml_person_count", "ml_clutter_count", "ml_wall_count", "ml_infer_ms",
        "v_tgt_l", "v_tgt_r", "v_meas_l", "v_meas_r",
        "duty_l", "duty_r", "ff_l", "ff_r", "integ_l", "integ_r",
        "drift_score", "drift_level",
    ]
    assert len(header) == 38

    with open(csv_path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        for i in range(260):
            t = 100.0 + 0.1 * i
            cmd_v = 0.08 + 0.05 * math.sin(i * 0.08)
            cmd_w = 0.20 * math.cos(i * 0.05)
            v_l = cmd_v - 0.12 * cmd_w
            v_r = cmd_v + 0.12 * cmd_w
            # Inject clean asymmetric motor plant (+2.4% higher duty on left wheel)
            duty_l = 10.5 + 55.0 * abs(v_l) + 2.4
            duty_r = 10.5 + 55.0 * abs(v_r) - 1.2
            w.writerow([
                f"{t:.3f}", "NAVIGATING", "1.0", "1.0", "0.0",
                "1.0", "1.0", "0.0", "0.001", "0.001", "0.002",
                "1.0", "1.0", f"{cmd_v:.3f}", f"{cmd_w:.3f}", f"{cmd_v:.3f}", f"{cmd_w:.3f}",
                "10", "3", "1.2", "1.5", "220",
                "0", "0", "4", "1.2",
                f"{v_l:.4f}", f"{v_r:.4f}", f"{v_l:.4f}", f"{v_r:.4f}",
                f"{duty_l:.3f}", f"{duty_r:.3f}", f"{duty_l:.3f}", f"{duty_r:.3f}",
                "0.02", "-0.01", "0.20", "OK",
            ])

    if HAS_TORCH:
        import train_motor_ff
        meta = train_motor_ff.train_and_export(str(tmp_path), epochs=18)
    else:
        venv_py = os.path.join(WS_ROOT, ".venv_ml", "bin", "python")
        if not os.path.exists(venv_py):
            pytest.skip("Neither torch in current Python nor .venv_ml available")
        cmd = [
            venv_py, "-c",
            (
                f"import sys; sys.path.insert(0, {ML_TRAIN_DIR!r}); "
                f"import train_motor_ff; train_motor_ff.train_and_export({str(tmp_path)!r}, epochs=18)"
            ),
        ]
        res = subprocess.run(cmd, check=True, capture_output=True, text=True)
        assert "Operating mode = 'real_hardware'" in res.stdout
        with open(tmp_path / "src" / "agv_navigation" / "models" / "model_metadata.json") as f:
            meta = json.load(f)["motor_feedforward"]

    assert meta["mode"] == "real_hardware"
    assert meta["real_telemetry_rows_found"] >= 400
    assert meta["numpy_vs_json_max_diff_pwm"] < 1e-4

    json_out = tmp_path / "src" / "agv_description" / "config" / "motor_feedforward.json"
    npz_out = tmp_path / "src" / "agv_navigation" / "models" / "motor_feedforward.npz"
    assert json_out.exists() and npz_out.exists()

    with np.load(str(npz_out), allow_pickle=False) as d:
        assert str(d["mode"].item()) == "real_hardware"
        left_pwm = _eval_npz_ff(d, [-1.0, 0.10, 1.0, 0.0, 0.0, 0.0, 0.0])
        right_pwm = _eval_npz_ff(d, [1.0, 0.10, 1.0, 0.0, 0.0, 0.0, 0.0])
        assert left_pwm > right_pwm + 1.5


# ── 3. DriftDetectorRuntime Parity, Real-Log Replay & Fault Detection ───────


def test_drift_detector_npz_parity_security_and_latency():
    """Verify allow_pickle=False load, exact NumPy AE parity, heuristic fallback, and <0.5ms latency."""
    npz_path = os.path.join(PKG_SRC, "models", "drift_detector.npz")
    assert os.path.exists(npz_path)

    # Strict allow_pickle=False check
    with np.load(npz_path, allow_pickle=False) as d:
        raw = {k: d[k] for k in d.files}

    rt = DriftDetectorRuntime(npz_path)
    assert rt.loaded is True
    assert rt.model_type in ("autoencoder", "mahalanobis", "isolation_forest")

    # Build a synthetic healthy window & check raw AE parity
    win = np.stack([
        _make_sample15(
            t_sec=k * 0.1, cmd_v=0.10, cmd_w=0.0, ekf_vx=0.10, ekf_wz=0.0,
            ekf_x=0.10 * k * 0.1, ekf_y=0.0, map_x=0.10 * k * 0.1, map_y=0.0, map_yaw_rad=0.0,
        )
        for k in range(DRIFT_WINDOW_SIZE)
    ], axis=0)
    feat13 = extract_drift_window_features(win)
    rt_score = rt.score(feat13)

    if rt.model_type == "autoencoder":
        x_n = (feat13 - raw["mean"]) / np.maximum(raw["std"], 1e-5)
        h1 = np.maximum(0.0, x_n @ raw["enc1_w"].T + raw["enc1_b"])
        z = h1 @ raw["enc2_w"].T + raw["enc2_b"]
        h2 = np.maximum(0.0, z @ raw["dec1_w"].T + raw["dec1_b"])
        x_hat = h2 @ raw["dec2_w"].T + raw["dec2_b"]
        ref_score = float(np.sqrt(np.mean(raw["feat_weights"] * ((x_n - x_hat) ** 2))))
        assert abs(rt_score - ref_score) < 1e-5

        if HAS_TORCH:
            x_t = torch.from_numpy(x_n.astype(np.float32))
            h1_t = torch.relu(x_t @ torch.from_numpy(raw["enc1_w"]).T + torch.from_numpy(raw["enc1_b"]))
            z_t = h1_t @ torch.from_numpy(raw["enc2_w"]).T + torch.from_numpy(raw["enc2_b"])
            h2_t = torch.relu(z_t @ torch.from_numpy(raw["dec1_w"]).T + torch.from_numpy(raw["dec1_b"]))
            xhat_t = h2_t @ torch.from_numpy(raw["dec2_w"]).T + torch.from_numpy(raw["dec2_b"])
            torch_score = float(torch.sqrt(torch.mean(torch.from_numpy(raw["feat_weights"]) * ((x_t - xhat_t) ** 2))))
            assert abs(rt_score - torch_score) < 1e-5

    # Heuristic fallback test when no model loaded
    rt_heur = DriftDetectorRuntime(None)
    assert rt_heur.loaded is False and rt_heur.model_type == "heuristic"
    heur_score = rt_heur.score(feat13)
    assert 0.0 <= heur_score < 0.3

    # Latency benchmark (< 0.5 ms per push_and_evaluate on x86, 4x relaxed on ARM64) + deterministic output
    rt.reset()
    for row in win:
        rt.push_and_evaluate(row)
    ref_eval = rt.push_and_evaluate(win[-1])
    assert math.isfinite(ref_eval[0]) and ref_eval[1] in ("OK", "WARN", "FAULT")
    t0 = time.perf_counter()
    for _ in range(1000):
        rt.push_and_evaluate(win[-1])
    per_tick_ms = (time.perf_counter() - t0) * 1000.0 / 1000.0
    is_arm = platform.machine().lower().startswith(("aarch64", "arm"))
    assert per_tick_ms < (0.5 * 4.0 if is_arm else 0.5)
    assert rt.push_and_evaluate(win[-1])[0] == pytest.approx(ref_eval[0], abs=1e-6)


def test_drift_detector_real_healthy_and_degraded_log_replay():
    """Replay real calibrated healthy runs (<2% warn, <0.5% fault) and historical degraded runs."""
    npz_path = os.path.join(PKG_SRC, "models", "drift_detector.npz")
    rt = DriftDetectorRuntime(npz_path)

    healthy_files = [
        "navigation_run_20261128_121103.csv",
        "navigation_run_20261125_153636.csv",
        "navigation_run_20261125_153730.csv",
        "navigation_run_20261125_154324.csv",
        "navigation_run_20261128_050533.csv",
    ]
    total_h, warn_h, fault_h = 0, 0, 0
    for fn in healthy_files:
        p = os.path.join(WS_ROOT, "logs", fn)
        if not os.path.exists(p):
            continue
        for seg in _read_csv_segments(p, require_beams_80=True):
            rt.reset()
            for row in seg:
                _, lvl, _, _ = rt.push_and_evaluate(row)
                if len(rt._buf) == DRIFT_WINDOW_SIZE:
                    total_h += 1
                    if lvl in ("WARN", "FAULT"):
                        warn_h += 1
                    if lvl == "FAULT":
                        fault_h += 1
    if total_h == 0:
        pytest.skip("Historical healthy logs not present in WS_ROOT/logs")
    assert total_h >= 500
    assert (warn_h / total_h) < 0.02
    assert (fault_h / total_h) < 0.005

    # Historical degraded runs (high slip/lag/drift before calibration)
    for fn in ("navigation_run_20261124_171701.csv", "navigation_run_20261124_172004.csv"):
        p = os.path.join(WS_ROOT, "logs", fn)
        if not os.path.exists(p):
            continue
        tot_d, warn_d, fault_d = 0, 0, 0
        for seg in _read_csv_segments(p, require_beams_80=False):
            rt.reset()
            for row in seg:
                _, lvl, _, _ = rt.push_and_evaluate(row)
                if len(rt._buf) == DRIFT_WINDOW_SIZE:
                    tot_d += 1
                    if lvl in ("WARN", "FAULT"):
                        warn_d += 1
                    if lvl == "FAULT":
                        fault_d += 1
        assert tot_d > 50
        assert (warn_d / tot_d) > 0.90
        assert (fault_d / tot_d) > 0.90


def test_drift_detector_synthetic_fault_scenarios_and_yaw_units():
    """Verify stand spin, partial slip, AMCL drift detection, and rad vs deg yaw consistency."""
    rt = DriftDetectorRuntime(os.path.join(PKG_SRC, "models", "drift_detector.npz"))

    # Healthy baseline rotation: map_yaw in radians matches integrated ekf_wz
    healthy_rot = np.stack([
        _make_sample15(
            t_sec=k * 0.1, cmd_v=0.0, cmd_w=0.40, ekf_vx=0.0, ekf_wz=0.40,
            ekf_x=0.0, ekf_y=0.0, map_x=0.0, map_y=0.0, map_yaw_rad=0.40 * k * 0.1,
        )
        for k in range(DRIFT_WINDOW_SIZE)
    ], axis=0)
    f_rad = extract_drift_window_features(healthy_rot)
    assert f_rad[7] < 0.05  # yaw_res_1s near zero when map_yaw is in radians

    # If degrees were erroneously passed instead of radians, yaw_res_1s explodes
    bad_deg = healthy_rot.copy()
    bad_deg[:, 9] = np.degrees(bad_deg[:, 9])
    f_deg = extract_drift_window_features(bad_deg)
    assert f_deg[7] > 1.0

    # 1. Elevated stand spin (EKF moves at cmd_v=0.12, map frozen)
    rt.reset()
    stand_res = None
    for k in range(DRIFT_WINDOW_SIZE):
        stand_res = rt.push_and_evaluate(_make_sample15(
            t_sec=k * 0.1, cmd_v=0.12, cmd_w=0.0, ekf_vx=0.12, ekf_wz=0.0,
            ekf_x=0.12 * k * 0.1, ekf_y=0.0, map_x=0.0, map_y=0.0, map_yaw_rad=0.0,
        ))
    assert stand_res[1] == "FAULT"
    assert stand_res[3]["disp_ratio_1s"] < -0.5

    # 2. Partial one-wheel slip (ekf_vx drops 50%, ekf_wz drifts +0.26, map displacement lags)
    rt.reset()
    slip_res = None
    for k in range(DRIFT_WINDOW_SIZE):
        slip_res = rt.push_and_evaluate(_make_sample15(
            t_sec=k * 0.1, cmd_v=0.12, cmd_w=0.0, ekf_vx=0.06, ekf_wz=0.26,
            ekf_x=0.06 * k * 0.1, ekf_y=0.0, map_x=0.045 * k * 0.1, map_y=0.0, map_yaw_rad=0.16 * k * 0.1,
        ))
    assert slip_res[1] in ("WARN", "FAULT")

    # 3. AMCL drift (covariance ramps up + map_yaw diverges)
    rt.reset()
    amcl_res = None
    for k in range(DRIFT_WINDOW_SIZE):
        t = k * 0.1
        amcl_res = rt.push_and_evaluate(_make_sample15(
            t_sec=t, cmd_v=0.10, cmd_w=0.0, ekf_vx=0.10, ekf_wz=0.0,
            ekf_x=0.10 * t, ekf_y=0.0, map_x=0.15 * t, map_y=0.05 * t, map_yaw_rad=0.35 * t,
            cov_xx=0.002 + 0.04 * t, cov_yy=0.002 + 0.04 * t, cov_yaw=0.02 + 0.35 * t,
        ))
    assert amcl_res[1] == "FAULT"
    assert amcl_res[2] == "AMCL_DRIFT"


# ── 4. RouteRunner Two-Tier Mitigation, Hot Reload & Non-Clobbering Alerts ───


def test_route_runner_two_tier_mitigation_hot_reload_and_alerts(monkeypatch):
    """Verify RouteRunner WARN derating/restoration, corroborated FAULT halt, reload, and alerts."""
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    states_pub = []
    health_pub = []
    alerts_pub = []
    mission_pub = []

    try:
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.health_ml_pub = SimpleNamespace(publish=lambda m: health_pub.append(json.loads(m.data)))
        node.obs_alert_pub = SimpleNamespace(publish=lambda m: alerts_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: mission_pub.append(json.loads(m.data)))
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
        node.ml_obs_pub = SimpleNamespace(publish=lambda m: None)

        base_v = node._base_v_max
        base_c = node._base_cruise_v
        base_la = node._base_lookahead_dist

        # Setup active driving pose
        node.state = "NAVIGATING"
        node._recovery_phase = None
        node.last_pub_v = 0.11
        node.last_pub_w = 0.0
        node._odom_pose = (0.0, 0.0, 0.0)
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0

        # A. WARN tier: 5+ WARN ticks -> 65% speed derating + DRIFT_WARN alert
        monkeypatch.setattr(
            node.drift_detector, "push_and_evaluate",
            lambda s: (0.70, "WARN", "SLIP_SUSPECT", {"disp_ratio_1s": -0.20, "disp_diff_1s": 0.03}),
        )
        for k in range(6):
            halted = node._check_ml_drift_and_slip(100.0 + 0.1 * k)
            assert halted is False
        assert node._drift_derated is True
        assert math.isclose(node.v_max, base_v * 0.65, rel_tol=1e-6)
        assert math.isclose(node.cruise_linear_speed, base_c * 0.65, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, min(base_la, max(0.18, base_la * 0.80)), rel_tol=1e-6)
        assert node._active_drift_alert_msg.startswith("DRIFT_WARN: SLIP_SUSPECT")
        assert health_pub[-1]["derated"] is True and health_pub[-1]["level"] == "WARN"

        # Non-clobbering /obstacle_alert composition with empty & non-empty ml_obstacles
        node.ml_obstacles = []
        node._last_obs_alert_text = ""
        node._publish_ml_obstacle_outputs(100.6)
        assert alerts_pub[-1] == node._active_drift_alert_msg

        tr = TrackedObstacle(
            track_id=7,
            pos=np.array([1.2, 0.0], dtype=np.float32),
            vel=np.array([0.4, 0.0], dtype=np.float32),
            speed=0.40,
            radius=0.25,
            age=4,
            misses=0,
            displacement=0.60,
            class_id=CLASS_PERSON,
            class_name="PERSON",
            class_probs=np.array([0.05, 0.10, 0.85], dtype=np.float32),
            features=np.zeros(20, dtype=np.float32),
        )
        node.ml_obstacles = [tr]
        node._publish_ml_obstacle_outputs(100.7)
        assert "DRIFT_WARN: SLIP_SUSPECT" in alerts_pub[-1]
        assert "PERSON detected at" in alerts_pub[-1]
        assert " | " in alerts_pub[-1]

        # Recovery from WARN after >= 1.5s of OK ticks restores _base_* limits & clears alert
        monkeypatch.setattr(
            node.drift_detector, "push_and_evaluate",
            lambda s: (0.20, "OK", "NONE", {"disp_ratio_1s": 0.0}),
        )
        for k in range(18):
            node._check_ml_drift_and_slip(101.0 + 0.1 * k)
        assert node._drift_derated is False
        assert math.isclose(node.v_max, base_v, rel_tol=1e-6)
        assert math.isclose(node.cruise_linear_speed, base_c, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, base_la, rel_tol=1e-6)
        assert node._active_drift_alert_msg == ""

        # YIELDING while derated must restore limits AND clear DRIFT_WARN alert cleanly
        monkeypatch.setattr(
            node.drift_detector, "push_and_evaluate",
            lambda s: (0.72, "WARN", "AMCL_DRIFT", {"disp_ratio_1s": 0.0}),
        )
        for k in range(5):
            node._check_ml_drift_and_slip(105.0 + 0.1 * k)
        assert node._drift_derated is True
        node.state = "YIELDING"
        node._check_ml_drift_and_slip(105.6)
        assert node._drift_derated is False
        assert math.isclose(node.v_max, base_v, rel_tol=1e-6)
        assert node._active_drift_alert_msg == ""

        # B. Uncorroborated FAULT does NOT halt (stays derated)
        node.state = "NAVIGATING"
        node.last_pub_v = 0.11
        monkeypatch.setattr(
            node.drift_detector, "push_and_evaluate",
            lambda s: (1.20, "FAULT", "SLIP_SUSPECT", {"disp_ratio_1s": 0.10, "disp_diff_1s": 0.02, "yaw_res_1s": 0.02, "amcl_cov_pos": 0.02, "amcl_cov_yaw": 0.01}),
        )
        for k in range(14):
            assert node._check_ml_drift_and_slip(110.0 + 0.1 * k) is False
        assert node.state == "NAVIGATING"

        # C. Corroborated FAULT >= 12 ticks triggers _halt_with_fault -> WHEEL_SLIP
        node._drift_warn_ticks = 0
        node._drift_fault_ticks = 0
        monkeypatch.setattr(
            node.drift_detector, "push_and_evaluate",
            lambda s: (1.85, "FAULT", "SLIP_SUSPECT", {"disp_ratio_1s": -0.75, "disp_diff_1s": 0.12, "yaw_res_1s": 0.02, "amcl_cov_pos": 0.02, "amcl_cov_yaw": 0.01}),
        )
        halted = False
        for k in range(12):
            halted = node._check_ml_drift_and_slip(120.0 + 0.1 * k)
        assert halted is True
        assert node.state == "IDLE"
        assert states_pub[-1] == "WHEEL_SLIP"
        assert mission_pub[-1]["state"] == "WHEEL_SLIP"
        assert math.isclose(node.v_max, base_v, rel_tol=1e-6)
        assert node._active_drift_alert_msg.startswith("FAULT_WHEEL_SLIP:")

        # D. Hot reload callback & disabled-drift non-crash
        node._reload_ml_models_cb(String(data="unit_test_reload"))
        assert node.drift_detector.loaded is True
        node.enable_ml_drift = False
        node.ml_obstacles = []
        node._active_drift_alert_msg = ""
        node._publish_ml_obstacle_outputs(125.0)
        assert alerts_pub[-1] == ""
    finally:
        node.destroy_node()


def test_ros2_topic_qos_compatibility():
    """Verify RELIABLE + VOLATILE QoS across /amcl_pose, /motor_telemetry, /agv_health_ml, and bridge topics."""
    from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy
    from agv_navigation import route_runner as rr_mod
    from agv_navigation import run_logger as rl_mod
    hdn = _load_hw_drive_module()

    hw_node = hdn.AMRHardwareDriveNode()
    rr_node = rr_mod.RouteRunner()
    try:
        assert hw_node.motor_telemetry_pub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert hw_node.motor_telemetry_pub.qos_profile.durability == QoSDurabilityPolicy.VOLATILE
        assert rr_node.amcl_sub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert rr_node.amcl_sub.qos_profile.durability == QoSDurabilityPolicy.VOLATILE
        assert rr_node.health_ml_pub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert rr_node.health_ml_pub.qos_profile.durability == QoSDurabilityPolicy.VOLATILE
        assert rr_node.obs_alert_pub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert rr_node.agv_state_pub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert rr_node.path_pub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert rr_node.reload_ml_sub.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        assert hasattr(rl_mod.AMRRunLogger, "motor_telemetry_cb")
        assert hasattr(rl_mod.AMRRunLogger, "health_ml_cb")
    finally:
        rr_node.destroy_node()
        hw_node.destroy_node()


# ── 5. BTManager Safe Abort on Safety Faults ────────────────────────────────


def test_bt_manager_aborts_safely_without_recovery():
    """Verify ExecuteMPPINavigation in a Sequence aborts cleanly without /cmd_vel or BackUp/Spin."""
    import py_trees
    from agv_navigation import bt_manager as bt_mod

    assert not hasattr(bt_mod, "BackUpRecovery")
    assert not hasattr(bt_mod, "SpinRecovery")

    class _FakeClock:
        def now(self):
            return SimpleNamespace(nanoseconds=1_000_000_000)

    class _FakeLogger:
        def info(self, *a, **kw): pass
        def warn(self, *a, **kw): pass
        def error(self, *a, **kw): pass

    class _FakeNode:
        def get_clock(self): return _FakeClock()
        def get_logger(self): return _FakeLogger()

    for fault_status in ("WHEEL_SLIP", "MAP_MISMATCH", "OBSTACLE_BLOCKED", "MOTOR_STALL"):
        bb = bt_mod.SimpleBlackboard()
        published_twists = []
        published_goals = []
        bb.set("cmd_pub", SimpleNamespace(publish=lambda msg: published_twists.append(msg)))
        bb.set("goal_pub", SimpleNamespace(publish=lambda msg: published_goals.append(msg)))
        bb.set("current_goal", (1.5, 2.5))
        bb.set("goal_queue", [(3.0, 4.0)])
        bb.set("mission_status", fault_status)

        fake_node = _FakeNode()
        nav_seq = py_trees.composites.Sequence(name="AGV_BT_Root", memory=True)
        plan_path = bt_mod.PlanTopologicalPath("Plan_Topological_Path", fake_node, bb)
        exec_nav = bt_mod.ExecuteMPPINavigation("Execute_MPPI_Nav", fake_node, bb)
        nav_seq.add_children([plan_path, exec_nav])

        nav_seq.tick_once()
        assert nav_seq.status == py_trees.common.Status.SUCCESS
        assert exec_nav.status == py_trees.common.Status.SUCCESS
        assert bb.get("current_goal") is None
        assert bb.get("goal_queue") == []
        assert len(published_twists) == 0
        assert len(published_goals) == 0


def test_route_runner_motor_fault_latch_and_estop_clear():
    """Verify RouteRunner latches MOTOR_STALL from /motor_fault, refuses goals, and clears on /agv_estop False."""
    from agv_navigation import route_runner as rr_mod
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Bool

    node = rr_mod.RouteRunner()
    try:
        states_pub = []
        mission_pub = []
        cmd_pub = []
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states_pub.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: mission_pub.append(json.loads(m.data)))
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmd_pub.append(m))
        node.publish_active_path = lambda: None

        node.state = "NAVIGATING"
        node.odom_ready = True
        node.goal_queue = [(2.0, 2.0)]
        node.path_plan = [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0)]

        assert node._motor_stall_active is False
        fault_payload = {
            "fault": "MOTOR_STALL",
            "side": "left",
            "duty_pct": 45.0,
            "delta_ticks": 0,
            "stall_sec": 0.85,
            "timestamp": 1234.5,
        }
        node._motor_fault_callback(String(data=json.dumps(fault_payload)))

        assert node._motor_stall_active is True
        assert node.state == "IDLE"
        assert node.goal_queue == []
        assert node.path_plan == []
        assert states_pub[-1] == "MOTOR_STALL"
        assert mission_pub[-1]["state"] == "MOTOR_STALL"
        assert len(cmd_pub) >= 1 and cmd_pub[-1].linear.x == 0.0 and cmd_pub[-1].angular.z == 0.0

        # Subsequent goal & goal_sequence must be refused while MOTOR_STALL is latched
        goal_msg = PoseStamped()
        goal_msg.pose.position.x = 1.0
        goal_msg.pose.position.y = 1.0
        node.goal_callback(goal_msg)
        assert node.state == "IDLE"
        assert states_pub[-1] == "MOTOR_STALL"

        first_node = next(iter(node.map_data.keys()))
        node.sequence_callback(String(data=json.dumps([first_node])))
        assert node.state == "IDLE"
        assert states_pub[-1] == "MOTOR_STALL"

        # /agv_estop False clears the latch and restores IDLE
        node._estop_callback(Bool(data=False))
        assert node._motor_stall_active is False
        assert states_pub[-1] == "IDLE"
    finally:
        node.destroy_node()


# ── 6. RunLogger 38-Column CSV Compatibility Tests ──────────────────────────


def test_run_logger_38_column_csv_with_and_without_ml_topics(tmp_path, monkeypatch):
    """Verify 38-col CSV schema compatibility both with and without /motor_telemetry and /agv_health_ml."""
    from agv_navigation import run_logger as rl_mod

    monkeypatch.setenv("AMR_WS", str(tmp_path))

    # Case 1: Without /motor_telemetry or /agv_health_ml
    logger_plain = rl_mod.AMRRunLogger()
    try:
        logger_plain.timer_tick()
        csv_plain = logger_plain.csv_path
    finally:
        logger_plain.destroy_node()

    with open(csv_plain, "r") as fh:
        rows = list(csv.reader(fh))
    assert len(rows) == 2
    assert len(rows[0]) == 38 and len(rows[1]) == 38
    assert rows[0][-1] == "drift_level"
    assert rows[1][-2] == "0.0000" and rows[1][-1] == "OK"

    # Case 2: With /motor_telemetry, /agv_health_ml, /amcl_pose, /odometry/filtered, /cmd_vel, /agv_state
    time.sleep(1.05)  # ensure distinct second-resolution filename
    logger_full = rl_mod.AMRRunLogger()
    try:
        logger_full.state_cb(String(data="NAVIGATING"))
        amcl = PoseWithCovarianceStamped()
        amcl.pose.pose.position.x = 1.2
        amcl.pose.pose.position.y = 0.8
        amcl.pose.pose.orientation.w = 1.0
        amcl.pose.covariance[0] = 0.0025
        amcl.pose.covariance[7] = 0.0025
        amcl.pose.covariance[35] = 0.0050
        logger_full.amcl_cb(amcl)

        odom = Odometry()
        odom.pose.pose.position.x = 1.19
        odom.pose.pose.position.y = 0.81
        odom.twist.twist.linear.x = 0.11
        odom.twist.twist.angular.z = 0.15
        logger_full.ekf_cb(odom)

        cmd = Twist()
        cmd.linear.x = 0.11
        cmd.angular.z = 0.15
        logger_full.cmd_vel_cb(cmd)

        logger_full.motor_telemetry_cb(String(data=json.dumps({
            "v_tgt_l": 0.092, "v_tgt_r": 0.128,
            "v_meas_l": 0.091, "v_meas_r": 0.127,
            "duty_l": 16.2, "duty_r": 18.1,
            "ff_l": 15.6, "ff_r": 17.5,
            "integ_l": 0.012, "integ_r": 0.008,
        })))
        logger_full.health_ml_cb(String(data=json.dumps({
            "score": 0.6842, "level": "WARN", "cause": "SLIP_SUSPECT",
        })))

        for _ in range(12):
            logger_full.timer_tick()
            time.sleep(0.05)
        csv_full = logger_full.csv_path
    finally:
        logger_full.destroy_node()

    with open(csv_full, "r") as fh:
        dict_rows = list(csv.DictReader(fh))
    assert len(dict_rows) == 12
    last = dict_rows[-1]
    assert len(last) == 38
    assert last["state"] == "NAVIGATING"
    assert math.isclose(float(last["duty_l"]), 16.2, abs_tol=1e-3)
    assert math.isclose(float(last["duty_r"]), 18.1, abs_tol=1e-3)
    assert math.isclose(float(last["drift_score"]), 0.6842, abs_tol=1e-4)
    assert last["drift_level"] == "WARN"

    # Confirm train_motor_ff._load_real_motor_telemetry parses run_logger output cleanly (if torch present)
    if HAS_TORCH:
        import train_motor_ff
        feats, targets, rids, n_rows = train_motor_ff._load_real_motor_telemetry(str(tmp_path))
        assert n_rows > 0 and feats.shape[1] == 7 and len(targets) == n_rows

    # Confirm drift segment extraction parses run_logger output cleanly
    segs = _read_csv_segments(csv_full, require_beams_80=False)
    assert len(segs) == 1 and len(segs[0]) == 12
