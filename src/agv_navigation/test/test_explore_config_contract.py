"""Contract tests for hardware exploration Nav2 config, BT XML, LiDAR range_min, and launch wiring."""

import ast
import importlib.util
import json
import os
import re
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
AGV_DESC_DIR = os.path.join(WS_ROOT, "src", "agv_description")
CONFIG_DIR = os.path.join(AGV_DESC_DIR, "config")
LAUNCH_DIR = os.path.join(AGV_DESC_DIR, "launch")

NAV2_EXPLORE_YAML = os.path.join(CONFIG_DIR, "nav2_params_hardware_explore.yaml")
MAPPER_HW_YAML = os.path.join(CONFIG_DIR, "mapper_params_hardware.yaml")
YDLIDAR_YAML = os.path.join(CONFIG_DIR, "ydlidar_x2.yaml")
EXPLORE_BT_XML = os.path.join(CONFIG_DIR, "nav2_explore_bt.xml")
HW_MAPPING_LAUNCH = os.path.join(LAUNCH_DIR, "hardware_mapping.launch.py")
HW_BRINGUP_LAUNCH = os.path.join(LAUNCH_DIR, "hardware_bringup.launch.py")


def _load_yaml(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    assert isinstance(data, dict), f"Expected YAML dict in {path}"
    return data


def test_yaml_and_xml_files_parse_cleanly():
    """Verify all hardware explore YAML configs and BT XML parse without errors."""
    nav2_cfg = _load_yaml(NAV2_EXPLORE_YAML)
    mapper_cfg = _load_yaml(MAPPER_HW_YAML)
    lidar_cfg = _load_yaml(YDLIDAR_YAML)

    assert "bt_navigator" in nav2_cfg
    assert "controller_server" in nav2_cfg
    assert "slam_toolbox" in mapper_cfg
    assert "ydlidar_ros2_driver_node" in lidar_cfg

    tree = ET.parse(EXPLORE_BT_XML)
    root = tree.getroot()
    assert root.tag == "root"
    assert root.attrib.get("BTCPP_format") == "4"
    assert root.attrib.get("main_tree_to_execute") == "MainTree"


def test_explore_bt_xml_recovery_and_backup_speed_alignment():
    """Verify nav2_explore_bt.xml sets FollowPath retries=0 and aligns BackUp speed with velocity_smoother."""
    tree = ET.parse(EXPLORE_BT_XML)
    root = tree.getroot()
    nav2_cfg = _load_yaml(NAV2_EXPLORE_YAML)
    smooth_params = nav2_cfg["velocity_smoother"]["ros__parameters"]

    follow_recovery = root.find(".//RecoveryNode[@name='FollowPath']")
    assert follow_recovery is not None
    assert follow_recovery.attrib.get("number_of_retries") == "0"

    round_robin = root.find(".//RoundRobin[@name='RecoveryActions']")
    assert round_robin is not None

    clear_local = round_robin.find(".//ClearEntireCostmap[@name='ClearLocalCostmap-Subtree']")
    clear_global = round_robin.find(".//ClearEntireCostmap[@name='ClearGlobalCostmap-Subtree']")
    spin = round_robin.find("./Spin")
    wait = round_robin.find("./Wait")
    backup = round_robin.find("./BackUp")

    assert clear_local is not None
    assert clear_global is not None
    assert spin is not None and float(spin.attrib["spin_dist"]) == pytest.approx(1.57)
    assert wait is not None and float(wait.attrib["wait_duration"]) == pytest.approx(2.0)
    assert backup is not None
    assert float(backup.attrib["backup_dist"]) == pytest.approx(0.20)
    assert float(backup.attrib["backup_speed"]) == pytest.approx(0.10)
    assert float(backup.attrib["backup_speed"]) == pytest.approx(
        abs(smooth_params["min_velocity"][0]), abs=1e-6
    )


def test_nav2_hardware_explore_params_contract():
    """Verify bt_navigator, MPPI controller, costmaps, velocity_smoother, collision_monitor, and explore_node."""
    cfg = _load_yaml(NAV2_EXPLORE_YAML)

    bt_params = cfg["bt_navigator"]["ros__parameters"]
    assert bt_params["error_code_names"] == [
        "compute_path_error_code",
        "follow_path_error_code",
    ]

    ctrl_params = cfg["controller_server"]["ros__parameters"]
    assert ctrl_params["current_progress_checker"] == "progress_checker"
    assert ctrl_params["current_goal_checker"] == "general_goal_checker"
    assert "verbose" not in ctrl_params

    prog = ctrl_params["progress_checker"]
    assert prog["movement_time_allowance"] == pytest.approx(15.0)
    assert prog["required_movement_radius"] == pytest.approx(0.15)

    mppi = ctrl_params["FollowPath"]
    assert mppi["ax_max"] == pytest.approx(0.35)
    assert mppi["ax_min"] == pytest.approx(-0.45)
    assert mppi["az_max"] == pytest.approx(1.0)
    assert mppi["batch_size"] == 200
    assert mppi["time_steps"] == 28
    assert "GoalAngleCritic" not in mppi["critics"]
    assert mppi["GoalAngleCritic"]["cost_weight"] == pytest.approx(0.0)
    assert mppi["TwirlingCritic"]["cost_weight"] == pytest.approx(1.0)
    assert mppi["PreferForwardCritic"]["cost_weight"] == pytest.approx(3.0)
    assert mppi["PathAngleCritic"]["cost_weight"] == pytest.approx(2.5)
    assert mppi["CostCritic"]["cost_weight"] == pytest.approx(5.0)
    assert "max_heuristic_cost" not in mppi["PathAlignCritic"]

    smooth = cfg["velocity_smoother"]["ros__parameters"]
    assert smooth["deadband_velocity"] == [0.0, 0.0, 0.0]
    assert smooth["deadband_velocity"][2] <= 0.02
    assert smooth["min_velocity"] == pytest.approx([-0.10, 0.0, -0.45])

    cm = cfg["collision_monitor"]["ros__parameters"]
    assert cm["cmd_vel_in_topic"] == "cmd_vel_smoothed"
    assert cm["cmd_vel_out_topic"] == "cmd_vel_explore"
    assert cm["base_shift_correction"] is True
    assert cm["FootprintApproach"]["time_before_collision"] == pytest.approx(0.35)
    rot_pts = json.loads(cm["VelocityPolygonStop"]["rotation"]["points"])
    assert rot_pts == [[0.145, 0.145], [0.145, -0.145], [-0.145, -0.145], [-0.145, 0.145]]
    assert all(abs(coord) < 0.15 for pt in rot_pts for coord in pt)

    local_cm = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local_cm["robot_radius"] == pytest.approx(0.145)
    assert local_cm["inflation_layer"]["inflation_radius"] == pytest.approx(0.20)
    assert local_cm["plugins"] == ["obstacle_layer", "inflation_layer"]
    assert local_cm["obstacle_layer"]["scan"]["topic"] == "/scan"
    assert local_cm["obstacle_layer"]["scan"]["obstacle_min_range"] == pytest.approx(0.15)
    assert local_cm["obstacle_layer"]["scan"]["raytrace_min_range"] == pytest.approx(0.15)

    global_cm = cfg["global_costmap"]["global_costmap"]["ros__parameters"]
    assert global_cm["robot_radius"] == pytest.approx(0.145)
    assert global_cm["inflation_layer"]["inflation_radius"] == pytest.approx(0.22)
    assert global_cm["plugins"] == ["static_layer", "inflation_layer"]
    assert "obstacle_layer" not in global_cm

    explore = cfg["explore_node"]["ros__parameters"]
    assert explore["min_frontier_size"] == pytest.approx(0.40)
    assert explore["min_target_distance"] == pytest.approx(0.45)
    assert explore["progress_timeout"] == pytest.approx(25.0)
    assert explore["planner_frequency"] == pytest.approx(0.3)
    assert explore["gain_scale"] == pytest.approx(2.5)
    assert explore["momentum_scale"] == pytest.approx(1.2)


def test_lidar_range_min_and_ml_feedforward_consistency():
    """Verify standardized range_min=0.15 across hardware configs and use_ml_feedforward default=true."""
    nav2_cfg = _load_yaml(NAV2_EXPLORE_YAML)
    mapper_cfg = _load_yaml(MAPPER_HW_YAML)
    lidar_cfg = _load_yaml(YDLIDAR_YAML)

    assert lidar_cfg["ydlidar_ros2_driver_node"]["ros__parameters"]["range_min"] == pytest.approx(0.15)
    assert mapper_cfg["slam_toolbox"]["ros__parameters"]["min_laser_range"] == pytest.approx(0.15)
    assert nav2_cfg["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]["obstacle_min_range"] == pytest.approx(0.15)
    assert nav2_cfg["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]["raytrace_min_range"] == pytest.approx(0.15)
    assert nav2_cfg["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"] == ["static_layer", "inflation_layer"]
    assert "obstacle_layer" not in nav2_cfg["global_costmap"]["global_costmap"]["ros__parameters"]

    with open(HW_BRINGUP_LAUNCH, "r", encoding="utf-8") as fh:
        bringup_src = fh.read()
    assert re.search(r"'range_min'\s*:\s*0\.15\b", bringup_src)
    assert re.search(r"'use_ml_feedforward'\s*,\s*default_value\s*=\s*'true'", bringup_src)


def _extract_node_calls(launch_path: str) -> list[dict]:
    """Parse Node(...) call keyword arguments from a Python launch file via AST."""
    with open(launch_path, "r", encoding="utf-8") as fh:
        tree = ast.parse(fh.read(), filename=launch_path)

    nodes = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "Node":
            kw = {k.arg: ast.unparse(k.value) for k in node.keywords if k.arg is not None}
            nodes.append(kw)
    return nodes


def test_hardware_mapping_launch_pipeline_and_gating_contract(monkeypatch):
    """Verify cmd_vel_nav -> velocity_smoother -> (scurve) -> collision_monitor -> cmd_vel_mux -> /cmd_vel."""
    spec = importlib.util.spec_from_file_location("hardware_mapping_launch", HW_MAPPING_LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    monkeypatch.setattr(
        mod,
        "get_package_share_directory",
        lambda pkg: AGV_DESC_DIR if pkg == "agv_description" else f"/opt/ros/jazzy/share/{pkg}",
    )
    ld = mod.generate_launch_description()
    assert ld is not None

    node_calls = _extract_node_calls(HW_MAPPING_LAUNCH)
    by_exec = {}
    for kw in node_calls:
        exe = ast.literal_eval(kw["executable"])
        by_exec.setdefault(exe, []).append(kw)

    # controller_server & behavior_server remap /cmd_vel -> cmd_vel_nav
    assert "('/cmd_vel', 'cmd_vel_nav')" in by_exec["controller_server"][0]["remappings"]
    assert "('/cmd_vel', 'cmd_vel_nav')" in by_exec["behavior_server"][0]["remappings"]

    # velocity_smoother consumes cmd_vel_nav -> cmd_vel_smoothed
    assert len(by_exec["velocity_smoother"]) == 1
    vs_remap = by_exec["velocity_smoother"][0]["remappings"]
    assert "('cmd_vel', 'cmd_vel_nav')" in vs_remap
    assert "('cmd_vel_smoothed', 'cmd_vel_smoothed')" in vs_remap

    # scurve_smoother consumes cmd_vel_smoothed -> cmd_vel_scurve
    assert len(by_exec["scurve_smoother"]) == 1
    sc_remap = by_exec["scurve_smoother"][0]["remappings"]
    assert "('cmd_vel_in', 'cmd_vel_smoothed')" in sc_remap
    assert "('cmd_vel_out', 'cmd_vel_scurve')" in sc_remap

    # collision_monitor consumes cmd_vel_smoothed (scurve false) or remaps to cmd_vel_scurve (scurve true)
    cm_nodes = by_exec["collision_monitor"]
    assert len(cm_nodes) == 2
    assert any("remappings" not in cm and "not in ['true', '1']" in cm["condition"] for cm in cm_nodes)
    assert any(
        "('cmd_vel_smoothed', 'cmd_vel_scurve')" in cm.get("remappings", "")
        and "not in" not in cm["condition"]
        for cm in cm_nodes
    )

    # cmd_vel_mux launched when run_explore:=true with teleop_timeout_sec=1.2
    assert len(by_exec["cmd_vel_mux"]) == 1
    mux = by_exec["cmd_vel_mux"][0]
    assert "IfCondition(run_explore)" in mux["condition"]
    assert "1.2" in mux["parameters"]
    assert "cmd_vel_mux" not in by_exec["lifecycle_manager"][0]["parameters"]

    # bt_navigator wired with nav2_explore_bt.xml
    bt_nav = by_exec["bt_navigator"][0]
    assert "default_nav_to_pose_bt_xml" in bt_nav["parameters"]
    with open(HW_MAPPING_LAUNCH, "r", encoding="utf-8") as fh:
        launch_src = fh.read()
    assert "nav2_explore_bt.xml" in launch_src

    # LogInfo calls gated by run_explore / launch_slam
    tree = ast.parse(launch_src, filename=HW_MAPPING_LAUNCH)
    log_calls = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "LogInfo"
    ]
    assert len(log_calls) == 6
    for lc in log_calls:
        kw = {k.arg: ast.unparse(k.value) for k in lc.keywords if k.arg is not None}
        assert "condition" in kw, f"Ungated LogInfo found: {ast.unparse(lc)}"
        assert "IfCondition(run_explore)" in kw["condition"] or "IfCondition(launch_slam)" in kw["condition"]


def test_pi_build_and_sync_scripts_include_explore_lite_packages():
    """Verify Pi setup, sync, and startup scripts rebuild explore_lite_msgs and explore_lite."""
    hw_scripts_dir = os.path.join(WS_ROOT, "scripts", "hardware")
    for name in ("sync_to_pi.sh", "install_pi_services.sh", "start_hardware.sh", "start_hardware_mapping.sh"):
        with open(os.path.join(hw_scripts_dir, name), "r", encoding="utf-8") as fh:
            text = fh.read()
        assert "explore_lite_msgs" in text, f"{name} must rebuild explore_lite_msgs"
        assert "explore_lite" in text, f"{name} must rebuild explore_lite"
        assert "package.xml" not in text or "package.dsv" in text or name == "start_hardware_mapping.sh", (
            f"{name} should use non-symlinked package.dsv stamp instead of symlinked package.xml"
        )
