"""Unit tests for localization config, auto-localizer, drift detector pivot false-positive, and run_logger fixes."""

import csv
import math
import os
import re
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from agv_navigation.ml_perception.drift_detector_runtime import (
    DRIFT_WINDOW_SIZE,
    DriftDetectorRuntime,
    extract_drift_window_features,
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
    cov_xx: float = 0.002,
    cov_yy: float = 0.002,
    cov_yaw: float = 0.008,
    min_scan: float = 0.50,
    valid_beams: float = 235.0,
) -> np.ndarray:
    return np.array(
        [
            t_sec, cmd_v, cmd_w, ekf_vx, ekf_wz, ekf_x, ekf_y,
            map_x, map_y, map_yaw_rad, cov_xx, cov_yy, cov_yaw,
            min_scan, valid_beams,
        ],
        dtype=np.float64,
    )


# ── 1. AMCL Hardware Config Tests ──────────────────────────────────────────────


def test_nav2_params_hardware_amcl_weights_and_transform_tolerance():
    """Verify AMCL likelihood weights sum to 1.0 and transform_tolerance is 0.25s (Pi 5 jitter + 10 Hz scan backdating)."""
    yaml_path = os.path.join(WS_ROOT, "src", "agv_description", "config", "nav2_params_hardware.yaml")
    with open(yaml_path, "r") as fh:
        cfg = yaml.safe_load(fh)

    amcl_params = cfg["amcl"]["ros__parameters"]
    z_sum = (
        float(amcl_params["z_hit"])
        + float(amcl_params["z_max"])
        + float(amcl_params["z_rand"])
        + float(amcl_params["z_short"])
    )
    assert z_sum == pytest.approx(1.0, abs=1e-6)
    assert float(amcl_params["transform_tolerance"]) == pytest.approx(0.25, abs=1e-6)


# ── 2. Auto-Localizer Fine Grid, Pass-Through, and Dispatch Logging Tests ─────


def _build_synthetic_room_map(width_m: float = 4.0, height_m: float = 3.0, res: float = 0.05):
    w = int(round(width_m / res))
    h = int(round(height_m / res))
    arr = np.full((h, w), 254, dtype=np.uint8)
    # Outer walls (2 cells thick)
    arr[:2, :] = 0
    arr[-2:, :] = 0
    arr[:, :2] = 0
    arr[:, -2:] = 0
    # Internal partition wall at x = 2.0m (leaving a doorway at y in [1.0, 2.0])
    wx = int(round(2.0 / res))
    arr[:int(round(1.0 / res)), wx:wx + 2] = 0
    arr[int(round(2.0 / res)):, wx:wx + 2] = 0
    # Asymmetric feature in the right room so left/right rooms are geometrically distinct
    arr[int(round(0.4 / res)):int(round(0.9 / res)), int(round(2.8 / res)):int(round(3.3 / res))] = 0
    return arr, w, h, res


def _raycast_synthetic_scan(arr: np.ndarray, res: float, rx: float, ry: float, ryaw: float, n_beams: int = 180) -> LaserScan:
    h, w = arr.shape
    angles = np.linspace(-math.pi, math.pi, n_beams, endpoint=False)
    ranges = np.full(n_beams, 6.0, dtype=np.float32)
    for idx, ang in enumerate(angles):
        world_ang = ryaw + ang
        dx = math.cos(world_ang)
        dy = math.sin(world_ang)
        for dist in np.arange(0.18, 6.0, 0.02):
            gx = int((rx + dist * dx) / res)
            gy = int((ry + dist * dy) / res)
            if not (0 <= gx < w and 0 <= gy < h) or arr[gy, gx] < 50:
                ranges[idx] = float(dist)
                break
    scan = LaserScan()
    scan.angle_min = -math.pi
    scan.angle_increment = 2.0 * math.pi / n_beams
    scan.range_min = 0.12
    scan.range_max = 8.0
    scan.ranges = ranges.tolist()
    return scan


def test_auto_localizer_fine_grid_and_dispatch_logging(monkeypatch):
    """Verify fine-grid step matches code, pass-through filtering rejects wall penetration, and logs match transport."""
    from agv_navigation.amr_auto_localizer import AMRAutoLocalizer

    node = AMRAutoLocalizer()
    try:
        arr, w, h, res = _build_synthetic_room_map()
        node.map_res = res
        node.map_origin_x = 0.0
        node.map_origin_y = 0.0
        node.map_w = w
        node.map_h = h
        node._build_likelihood_field(arr)

        true_x, true_y, true_yaw = 1.15, 1.50, 0.35
        node.latest_scan = _raycast_synthetic_scan(arr, res, true_x, true_y, true_yaw)

        # Verify source fine-grid linspace matches 0.02m (11 pts over +-0.10m) and 1.5 deg (15 pts over +-10.5 deg)
        import inspect
        src = inspect.getsource(AMRAutoLocalizer.find_and_publish_global_pose)
        assert "np.linspace(bx - 0.10, bx + 0.10, 11)" in src
        assert "np.linspace(by - 0.10, by + 0.10, 11)" in src
        assert "np.linspace(byaw - np.radians(10.5), byaw + np.radians(10.5), 15)" in src

        # Case A: /set_initial_pose service is ready -> must call service, NOT publish topic, and log service dispatch
        srv_calls = []
        pub_calls = []
        info_logs = []
        monkeypatch.setattr(node.set_initial_pose_client, "service_is_ready", lambda: True)
        monkeypatch.setattr(node.set_initial_pose_client, "call_async", lambda req: srv_calls.append(req))
        monkeypatch.setattr(node.initial_pose_pub, "publish", lambda msg: pub_calls.append(msg))
        monkeypatch.setattr(node, "get_logger", lambda: SimpleNamespace(
            info=lambda m: info_logs.append(str(m)),
            warn=lambda m: None,
            error=lambda m: None,
        ))

        ok, _ = node.find_and_publish_global_pose()
        assert ok is True
        assert len(srv_calls) == 1
        assert len(pub_calls) == 0
        assert any("/set_initial_pose service" in line for line in info_logs)
        assert not any("published to /initialpose" in line for line in info_logs)

        # Case B: /set_initial_pose service not ready -> must publish /initialpose topic and log topic publish
        srv_calls.clear()
        pub_calls.clear()
        info_logs.clear()
        monkeypatch.setattr(node.set_initial_pose_client, "service_is_ready", lambda: False)

        ok, _ = node.find_and_publish_global_pose()
        assert ok is True
        assert len(srv_calls) == 0
        assert len(pub_calls) == 1
        assert any("published to /initialpose (TRANSIENT_LOCAL latched)" in line for line in info_logs)
        solved_x = pub_calls[0].pose.pose.position.x
        solved_y = pub_calls[0].pose.pose.position.y
        assert math.hypot(solved_x - true_x, solved_y - true_y) < 0.15
    finally:
        node.destroy_node()


def test_auto_localizer_fine_refinement_enforces_pass_through_ratio(monkeypatch):
    """Fine refinement must not select a pose with higher raw score that violates max_pass_through_ratio."""
    from agv_navigation.amr_auto_localizer import AMRAutoLocalizer

    node = AMRAutoLocalizer()
    try:
        arr, w, h, res = _build_synthetic_room_map()
        node.map_res = res
        node.map_origin_x = 0.0
        node.map_origin_y = 0.0
        node.map_w = w
        node.map_h = h
        node._build_likelihood_field(arr)
        true_x, true_y, true_yaw = 1.15, 1.50, 0.0
        node.latest_scan = _raycast_synthetic_scan(arr, res, true_x, true_y, true_yaw)

        orig_eval = node._evaluate_scan_fit

        def mock_eval(px, py, yaw, local_x, local_y, ranges, beam_weights):
            sc, hr, pt, oob, nsc = orig_eval(px, py, yaw, local_x, local_y, ranges, beam_weights)
            # Inject an artificial wall pass-through violation when px > 1.18
            if px > 1.18:
                pt = 0.40
                nsc = sc * (1.0 - pt)
            return sc, hr, pt, oob, nsc

        monkeypatch.setattr(node, "_evaluate_scan_fit", mock_eval)
        pub_calls = []
        monkeypatch.setattr(node.set_initial_pose_client, "service_is_ready", lambda: False)
        monkeypatch.setattr(node.initial_pose_pub, "publish", lambda msg: pub_calls.append(msg))

        ok, _ = node.find_and_publish_global_pose()
        assert ok is True
        assert pub_calls[0].pose.pose.position.x <= 1.18
    finally:
        node.destroy_node()


# ── 3. DriftDetectorRuntime Stationary-Pivot False-Positive Tests ─────────────


def test_drift_detector_stationary_pivot_no_false_slip_fault():
    """Stationary pivot (ds_ekf=0.0) with 0.044m AMCL correction must not spike disp_ratio_1s or SLIP_SUSPECT."""
    win = np.stack([
        _make_sample15(
            t_sec=k * 0.1,
            cmd_v=0.0,
            cmd_w=0.35,
            ekf_vx=0.0,
            ekf_wz=0.35,
            ekf_x=0.0,
            ekf_y=0.0,
            map_x=0.044 * (k / (DRIFT_WINDOW_SIZE - 1)),
            map_y=0.0,
            map_yaw_rad=0.35 * k * 0.1,
        )
        for k in range(DRIFT_WINDOW_SIZE)
    ], axis=0)

    feat13 = extract_drift_window_features(win)
    assert feat13[5] == pytest.approx(0.044, abs=1e-4)  # disp_diff_1s
    assert feat13[6] == 0.0  # disp_ratio_1s zeroed below 0.06m physical translation diff

    rt_heur = DriftDetectorRuntime(None)
    for row in win:
        score, level, cause, ch = rt_heur.push_and_evaluate(row)
    assert level == "OK"
    assert cause != "SLIP_SUSPECT"
    assert ch["disp_ratio_1s"] == 0.0

    # Also verify direct score_batch heuristic gating even if disp_ratio is pre-populated
    manual_feat = feat13.copy()
    manual_feat[6] = 1.50
    scores, contribs = rt_heur.score_batch(manual_feat[None, :])
    assert contribs[0, 6] == 0.0
    assert scores[0] < rt_heur.threshold_fault


def test_drift_detector_replay_165639_zero_pivot_slip_faults():
    """Replay logs/navigation_run_20261207_165639.csv: zero SLIP_SUSPECT FAULTs on pivot rows while real faults fire."""
    csv_path = os.path.join(WS_ROOT, "logs", "navigation_run_20261207_165639.csv")
    if not os.path.exists(csv_path):
        pytest.skip("navigation_run_20261207_165639.csv not present")

    npz_path = os.path.join(PKG_SRC, "models", "drift_detector.npz")
    for model_path in (None, npz_path):
        rt = DriftDetectorRuntime(model_path)
        slip_fault_rows = []
        with open(csv_path, "r") as fh:
            for row_idx, row in enumerate(csv.DictReader(fh), start=2):
                if row.get("state") != "NAVIGATING":
                    rt.reset()
                    continue
                s15 = _make_sample15(
                    t_sec=float(row["ros_time_sec"]),
                    cmd_v=float(row["cmd_v"]),
                    cmd_w=float(row["cmd_w"]),
                    ekf_vx=float(row["ekf_vx"]),
                    ekf_wz=float(row["ekf_wz"]),
                    ekf_x=float(row["ekf_x"]),
                    ekf_y=float(row["ekf_y"]),
                    map_x=float(row["map_x"]),
                    map_y=float(row["map_y"]),
                    map_yaw_rad=math.radians(float(row["map_yaw_deg"])),
                    cov_xx=float(row["amcl_cov_xx"]),
                    cov_yy=float(row["amcl_cov_yy"]),
                    cov_yaw=float(row["amcl_cov_yaw"]),
                    min_scan=float(row["min_scan_dist_m"]),
                    valid_beams=float(row["num_valid_beams"]),
                )
                _, level, cause, _ = rt.push_and_evaluate(s15)
                if level == "FAULT" and cause == "SLIP_SUSPECT":
                    slip_fault_rows.append(row_idx)
        assert slip_fault_rows == []

    # Real elevated stand-spin fault (>= 0.06m displacement difference) must still trigger FAULT
    for model_path in (None, npz_path):
        rt = DriftDetectorRuntime(model_path)
        res = None
        for k in range(DRIFT_WINDOW_SIZE):
            res = rt.push_and_evaluate(_make_sample15(
                t_sec=k * 0.1, cmd_v=0.12, cmd_w=0.0, ekf_vx=0.12, ekf_wz=0.0,
                ekf_x=0.12 * k * 0.1, ekf_y=0.0, map_x=0.0, map_y=0.0, map_yaw_rad=0.0,
            ))
        assert res[1] == "FAULT"


# ── 4. RunLogger Self-Mask, Non-Blocking TF, and Milestone Metadata Tests ─────


def test_run_logger_scan_self_mask_and_milestone_metadata(tmp_path, monkeypatch):
    """Verify 0.115m chassis/wheel self-mask in scan_cb, monotonic+TF metadata in .log, and 38-col CSV."""
    from agv_navigation import run_logger as rl_mod

    monkeypatch.setenv("AMR_WS", str(tmp_path))

    logger = rl_mod.AMRRunLogger()
    try:
        # 1. Self-masking in scan_cb: 0.09m chassis and 0.13m wheel at 90 deg must be masked; 0.15m obstacle kept
        scan = LaserScan()
        scan.angle_min = 0.0
        scan.angle_increment = math.pi / 2.0  # 0, 90, 180, 270 deg
        scan.range_min = 0.05
        scan.range_max = 8.0
        scan.ranges = [
            0.09,   # 0 deg: inside 0.115m chassis radius -> masked
            0.13,   # 90 deg: (ox=0.0, oy=0.13) inside wheel box -> masked
            0.15,   # 180 deg: external obstacle outside 0.115m -> kept
            0.50,   # 270 deg: external obstacle -> kept
        ]
        logger.scan_cb(scan)
        assert logger.valid_beams == 2
        assert logger.min_scan_dist == pytest.approx(0.15, abs=1e-4)

        # 2. Pre-TF state transition must log UNLOCALIZED rather than fake (0,0,0) pose
        logger.state_cb(String(data="NAVIGATING"))

        # 3. timer_tick without TF must be non-blocking (< 15ms per tick)
        t0 = time.perf_counter()
        logger.timer_tick()
        tick_ms = (time.perf_counter() - t0) * 1000.0
        assert tick_ms < 15.0

        # 4. Simulate TF lock and verify milestone switches to has_map_tf=True
        tf_msg = TransformStamped()
        tf_msg.header.frame_id = "map"
        tf_msg.child_frame_id = "base_link"
        tf_msg.transform.translation.x = 1.25
        tf_msg.transform.translation.y = -0.40
        tf_msg.transform.rotation.w = 1.0
        monkeypatch.setattr(logger.tf_buffer, "lookup_transform", lambda *a, **kw: tf_msg)
        logger.timer_tick()

        csv_path = logger.csv_path
        log_path = logger.log_path
    finally:
        logger.destroy_node()

    # Check 38-column CSV intact
    with open(csv_path, "r") as fh:
        rows = list(csv.reader(fh))
    assert len(rows) == 3
    assert len(rows[0]) == 38 and len(rows[1]) == 38 and len(rows[2]) == 38

    # Check milestone .log contains monotonic timestamp, has_map_tf, has_amcl_pose, and UNLOCALIZED pre-TF
    with open(log_path, "r") as fh:
        log_text = fh.read()
    assert re.search(r"\[mono=\d+\.\d{3}s\]", log_text)
    assert "has_map_tf=False has_amcl_pose=False" in log_text
    assert "Pose=UNLOCALIZED" in log_text
    assert "has_map_tf=True has_amcl_pose=False" in log_text
    assert "TF_LOCALIZATION_OK" in log_text

    # 5. Same-second collision safety: creating two loggers back-to-back produces distinct files
    l1 = rl_mod.AMRRunLogger()
    l2 = rl_mod.AMRRunLogger()
    try:
        assert l1.csv_path != l2.csv_path
        assert l1.log_path != l2.log_path
    finally:
        l1.destroy_node()
        l2.destroy_node()
