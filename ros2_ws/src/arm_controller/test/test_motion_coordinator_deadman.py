"""Deadman and auto-mode exit behaviour of motion_coordinator_node.

Needs a sourced ROS 2 workspace with arm_interfaces and rover_description installed (the node reads
physical_params.yaml from rover_description); skipped otherwise. The node's clock is replaced with a
fake one so the tests do not sleep.
"""
import math

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('arm_interfaces')

from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool, Float32  # noqa: E402

import arm_controller.motion_coordinator_node as mcn  # noqa: E402


class FakeTime:
    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now


class RecordingPublisher:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture
def node(monkeypatch):
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('rover_description')
    except Exception:
        pytest.skip('rover_description is not installed in this environment')
    clock = FakeTime()
    monkeypatch.setattr(mcn, 'time', clock)
    rclpy.init()
    n = mcn.MotionCoordinatorNode()
    n.cmd_vel_pub = RecordingPublisher()
    n.clock = clock
    yield n
    n.destroy_node()
    rclpy.shutdown()


def step(n, dt):
    n.clock.now += dt
    n.update_loop()


def test_manual_arm_stops_after_timeout(node):
    node.arm_manual_vel_cb(Float32(data=0.3))
    for _ in range(3):                       # 0.1 .. 0.3 s after the command: still moving
        step(node, 0.1)
    moved = node.wrist.angle_y
    assert math.isclose(moved, 0.09, abs_tol=1e-6)

    step(node, 0.2)                          # 0.5 s: past the 0.4 s timeout
    assert node.arm_manual_vel == 0.0
    assert node.wrist.angle_y == moved


def test_leaving_auto_mode_sends_one_zero_twist(node):
    node.allow_base_motion = True
    node.auto_mode_cb(Bool(data=True))
    node.cmd_linear_x, node.cmd_angular_z = 0.5, 0.2   # as if IK had been driving the base
    node.cmd_vel_pub.msgs.clear()

    node.auto_mode_cb(Bool(data=False))
    node.auto_mode_cb(Bool(data=False))      # repeated "manual" messages send nothing more
    assert len(node.cmd_vel_pub.msgs) == 1
    stop = node.cmd_vel_pub.msgs[0]
    assert isinstance(stop, Twist)
    assert stop.linear.x == 0.0 and stop.angular.z == 0.0


def test_manual_command_from_before_auto_mode_does_not_resume(node):
    node.arm_manual_vel_cb(Float32(data=0.3))
    node.auto_mode_cb(Bool(data=True))
    node.auto_mode_cb(Bool(data=False))
    start = node.wrist.angle_y
    step(node, 0.1)
    assert node.wrist.angle_y == start
