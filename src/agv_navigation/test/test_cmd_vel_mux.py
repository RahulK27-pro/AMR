"""Unit and ROS 2 pub/sub tests for agv_navigation.cmd_vel_mux."""

import math
import os
import sys
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

from agv_navigation.cmd_vel_mux import CmdVelMuxNode


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _make_twist(vx: float = 0.0, wz: float = 0.0) -> Twist:
    msg = Twist()
    msg.linear.x = float(vx)
    msg.angular.z = float(wz)
    return msg


def _attach_spy_publisher(node: CmdVelMuxNode) -> list[Twist]:
    published: list[Twist] = []
    orig_publish = node.cmd_pub.publish

    def _spy_publish(msg: Twist) -> None:
        published.append(msg)
        orig_publish(msg)

    node.cmd_pub.publish = _spy_publish
    return published


def test_cmd_vel_mux_parameters_topics_and_setup_entry_point():
    """Verify default parameters, pub/sub topics, and setup.py console script."""
    setup_path = os.path.join(PKG_SRC, "setup.py")
    with open(setup_path, "r") as fh:
        setup_src = fh.read()
    assert "cmd_vel_mux = agv_navigation.cmd_vel_mux:main" in setup_src

    node = CmdVelMuxNode()
    try:
        assert node.teleop_topic == "/cmd_vel_teleop"
        assert node.explore_topic == "/cmd_vel_explore"
        assert node.output_topic == "/cmd_vel"
        assert node.explore_resume_topic == "/explore/resume"
        assert node.estop_topic == "/agv_estop"
        assert math.isclose(node.teleop_timeout_sec, 1.2, abs_tol=1e-9)
        assert node.publish_zero_on_pause is True

        pub_topics = {p.topic_name for p in node.publishers}
        sub_topics = {s.topic_name for s in node.subscriptions}
        assert "/cmd_vel" in pub_topics
        assert {
            "/cmd_vel_teleop",
            "/cmd_vel_explore",
            "/explore/resume",
            "/agv_estop",
        }.issubset(sub_topics)
    finally:
        node.destroy_node()


def test_teleop_priority_and_1_2s_hold_blocks_velocity_smoother_bleed_through():
    """Teleop overrides explore and blocks 20 Hz velocity_smoother zero/nav msgs for 1.2s."""
    node = CmdVelMuxNode()
    try:
        published = _attach_spy_publisher(node)

        # Before any teleop, explore commands flow through.
        node._explore_callback(_make_twist(0.14, 0.25), now_sec=10.0)
        assert len(published) == 1
        assert math.isclose(published[-1].linear.x, 0.14, abs_tol=1e-9)
        assert math.isclose(published[-1].angular.z, 0.25, abs_tol=1e-9)

        # Manual teleop arrives at t=10.50 -> published immediately.
        node._teleop_callback(_make_twist(0.16, -0.30), now_sec=10.50)
        assert len(published) == 2
        assert math.isclose(published[-1].linear.x, 0.16, abs_tol=1e-9)
        assert math.isclose(published[-1].angular.z, -0.30, abs_tol=1e-9)

        # Simulated 20 Hz velocity_smoother/collision_monitor stops (0,0) and explore msgs
        # within the 1.2s hold window [10.50, 11.70] must be completely ignored.
        for t in (10.55, 10.60, 11.00, 11.69, 11.70):
            assert node.is_teleop_active(t) is True
            assert node.arbitrate_twist("explore", _make_twist(0.0, 0.0), now_sec=t) is None
            node._explore_callback(_make_twist(0.0, 0.0), now_sec=t)
            node._explore_callback(_make_twist(0.18, 0.40), now_sec=t)
            selected = node.select_cmd_vel(now_sec=t, explore_twist=_make_twist(0.0, 0.0))
            assert math.isclose(selected.linear.x, 0.16, abs_tol=1e-9)
            assert math.isclose(selected.angular.z, -0.30, abs_tol=1e-9)

        # No extra messages published while explore was suppressed during teleop hold.
        assert len(published) == 2

        # Once > 1.2s has elapsed since last teleop, explore regains control.
        assert node.is_teleop_active(11.71) is False
        node._explore_callback(_make_twist(0.12, 0.15), now_sec=11.71)
        assert len(published) == 3
        assert math.isclose(published[-1].linear.x, 0.12, abs_tol=1e-9)
        assert math.isclose(published[-1].angular.z, 0.15, abs_tol=1e-9)
    finally:
        node.destroy_node()


def test_explore_resume_false_suppresses_explore_immediately_and_publishes_single_zero():
    """Verify /explore/resume=False suppresses explore immediately without stomping active teleop."""
    node = CmdVelMuxNode()
    try:
        published = _attach_spy_publisher(node)

        # Transition into paused while teleop is NOT active -> publishes one zero Twist.
        node._explore_resume_callback(Bool(data=False), now_sec=20.0)
        assert node._explore_paused is True
        assert len(published) == 1
        assert published[-1].linear.x == 0.0 and published[-1].angular.z == 0.0

        # Repeated False does not spam duplicate zero Twists.
        node._explore_resume_callback(Bool(data=False), now_sec=20.1)
        assert len(published) == 1

        # Explore Twist is suppressed while paused.
        assert node.arbitrate_twist("explore", _make_twist(0.15, 0.2), now_sec=20.2) is None
        node._explore_callback(_make_twist(0.15, 0.2), now_sec=20.2)
        assert len(published) == 1
        selected = node.select_cmd_vel(now_sec=20.2, explore_twist=_make_twist(0.15, 0.2))
        assert selected.linear.x == 0.0 and selected.angular.z == 0.0

        # Manual teleop still works while explore is paused.
        node._teleop_callback(_make_twist(-0.10, 0.0), now_sec=20.3)
        assert len(published) == 2
        assert math.isclose(published[-1].linear.x, -0.10, abs_tol=1e-9)

        # Resume explore -> explore commands forward again once teleop window expires.
        node._explore_resume_callback(Bool(data=True), now_sec=20.4)
        assert node._explore_paused is False
        node._explore_callback(_make_twist(0.14, 0.0), now_sec=22.0)
        assert len(published) == 3
        assert math.isclose(published[-1].linear.x, 0.14, abs_tol=1e-9)

        # If teleop IS active when /explore/resume=False arrives, do NOT stomp teleop with zero.
        node._teleop_callback(_make_twist(0.16, 0.0), now_sec=30.0)
        count_before_pause = len(published)
        node._explore_resume_callback(Bool(data=False), now_sec=30.1)
        assert node._explore_paused is True
        assert len(published) == count_before_pause
    finally:
        node.destroy_node()


def test_agv_estop_blocks_both_inputs_and_clears_stale_teleop():
    """Verify /agv_estop=True outputs zero Twist and blocks both teleop and explore."""
    node = CmdVelMuxNode()
    try:
        published = _attach_spy_publisher(node)

        node._teleop_callback(_make_twist(0.16, 0.20), now_sec=40.0)
        assert len(published) == 1

        # Assert estop -> immediately publishes zero and invalidates teleop hold.
        node._estop_callback(Bool(data=True))
        assert node._estop_active is True
        assert len(published) == 2
        assert published[-1].linear.x == 0.0 and published[-1].angular.z == 0.0

        # Both teleop and explore triggers output zero while estop is active.
        out_teleop = node.arbitrate_twist("teleop", _make_twist(0.20, 0.5), now_sec=40.1)
        assert out_teleop.linear.x == 0.0 and out_teleop.angular.z == 0.0
        node._teleop_callback(_make_twist(0.20, 0.5), now_sec=40.1)
        assert published[-1].linear.x == 0.0 and published[-1].angular.z == 0.0

        node._explore_callback(_make_twist(0.18, -0.3), now_sec=40.2)
        assert published[-1].linear.x == 0.0 and published[-1].angular.z == 0.0

        selected = node.select_cmd_vel(now_sec=40.2, explore_twist=_make_twist(0.18, 0.3))
        assert selected.linear.x == 0.0 and selected.angular.z == 0.0

        # Clearing estop must not replay stale pre-estop teleop twist.
        node._estop_callback(Bool(data=False))
        assert node._estop_active is False
        assert node.is_teleop_active(40.3) is False
        node._explore_callback(_make_twist(0.11, 0.0), now_sec=40.3)
        assert math.isclose(published[-1].linear.x, 0.11, abs_tol=1e-9)
    finally:
        node.destroy_node()


def test_non_finite_twist_sanitized_to_zero():
    """Non-finite linear/angular commands must be sanitized to zero Twist."""
    node = CmdVelMuxNode()
    try:
        published = _attach_spy_publisher(node)
        bad = _make_twist(float("nan"), float("inf"))
        node._teleop_callback(bad, now_sec=50.0)
        assert len(published) == 1
        assert published[-1].linear.x == 0.0 and published[-1].angular.z == 0.0
    finally:
        node.destroy_node()


def test_ros_pubsub_roundtrip_teleop_explore_pause_and_estop():
    """Verify live ROS 2 topic pub/sub arbitration through SingleThreadedExecutor."""
    mux = CmdVelMuxNode(
        parameter_overrides=[
            rclpy.parameter.Parameter(
                "teleop_timeout_sec", rclpy.parameter.Parameter.Type.DOUBLE, 0.25
            )
        ]
    )
    tester = rclpy.create_node("cmd_vel_mux_test_harness")
    received: list[Twist] = []
    executor = SingleThreadedExecutor()
    try:
        teleop_pub = tester.create_publisher(Twist, "/cmd_vel_teleop", 10)
        explore_pub = tester.create_publisher(Twist, "/cmd_vel_explore", 10)
        resume_pub = tester.create_publisher(Bool, "/explore/resume", 10)
        estop_pub = tester.create_publisher(Bool, "/agv_estop", 10)
        tester.create_subscription(Twist, "/cmd_vel", received.append, 10)

        executor.add_node(mux)
        executor.add_node(tester)

        def _spin_for(duration_sec: float) -> None:
            deadline = time.monotonic() + duration_sec
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)

        _spin_for(0.1)

        # 1. Explore passes when idle.
        explore_pub.publish(_make_twist(0.13, 0.0))
        _spin_for(0.12)
        assert any(math.isclose(m.linear.x, 0.13, abs_tol=1e-6) for m in received)

        # 2. Teleop overrides and suppresses subsequent explore stop within 0.25s.
        received.clear()
        teleop_pub.publish(_make_twist(0.17, -0.20))
        _spin_for(0.05)
        explore_pub.publish(_make_twist(0.0, 0.0))
        _spin_for(0.08)
        assert any(math.isclose(m.linear.x, 0.17, abs_tol=1e-6) for m in received)
        assert not any(
            math.isclose(m.linear.x, 0.0, abs_tol=1e-6)
            and math.isclose(m.angular.z, 0.0, abs_tol=1e-6)
            for m in received
        )

        # 3. After teleop timeout expires, /explore/resume=False suppresses explore.
        _spin_for(0.28)
        received.clear()
        resume_pub.publish(Bool(data=False))
        _spin_for(0.08)
        assert len(received) >= 1
        assert received[-1].linear.x == 0.0 and received[-1].angular.z == 0.0

        received.clear()
        explore_pub.publish(_make_twist(0.15, 0.10))
        _spin_for(0.10)
        assert received == []

        # 4. Resume and then assert estop blocks teleop.
        resume_pub.publish(Bool(data=True))
        estop_pub.publish(Bool(data=True))
        _spin_for(0.08)
        received.clear()
        teleop_pub.publish(_make_twist(0.19, 0.0))
        _spin_for(0.10)
        assert len(received) >= 1
        assert all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in received)
    finally:
        executor.remove_node(tester)
        executor.remove_node(mux)
        tester.destroy_node()
        mux.destroy_node()

