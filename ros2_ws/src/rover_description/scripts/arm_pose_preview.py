#!/usr/bin/env python3
"""Lightweight /joint_states publisher for previewing the front-mounted arm in RViz."""

import math
import os
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml

WHEELS = ('front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint')


def _load_presets():
    cfg_path = os.path.join(get_package_share_directory('rover_description'), 'config', 'arm_config.yaml')
    with open(cfg_path, 'r', encoding='utf-8') as fh:
        raw = yaml.safe_load(fh)
    presets = {'zero': (0.0, 0.0, 0.0, 0.0)}
    for name, vals in (raw.get('presets') or {}).items():
        presets[name] = (
            float(vals.get('shoulder_pitch', 0.0)),
            float(vals.get('elbow_pitch', 0.0)),
            float(vals.get('wrist_roll', 0.0)),
            float(vals.get('gripper', 0.0)),
        )
    return presets


class ArmPosePreview(Node):
    """Publishes wheel and arm /joint_states for RViz visualization and preset/demo previews."""

    def __init__(self):
        super().__init__('arm_pose_preview')
        self._presets = _load_presets()  # loaded directly from rover_description/config/arm_config.yaml
        self.declare_parameter('enable_arm', True)
        self.declare_parameter('preset', 'ready')  # preset name from arm_config.yaml, 'zero', 'demo', or 'custom'
        self.declare_parameter('shoulder_pitch_deg', -45.0)
        self.declare_parameter('elbow_pitch_deg', 65.0)
        self.declare_parameter('wrist_roll_deg', 0.0)
        self.declare_parameter('gripper_m', 0.05)
        self._pub = self.create_publisher(JointState, '/joint_states', 10)
        self._t0 = self.get_clock().now().nanoseconds * 1e-9  # start time for smooth 'demo' animation
        self.create_timer(0.05, self._tick)

    def _arm_angles(self):
        preset = str(self.get_parameter('preset').value).strip().lower()
        if preset in self._presets:
            sh, el, wr, gr = self._presets[preset]
        elif preset == 'demo':
            # smooth sinusoidal sweep across all 4 DOFs inside safe keep-out-free workspace
            t = self.get_clock().now().nanoseconds * 1e-9 - self._t0
            sh = -45.0 - 30.0 * math.sin(0.6 * t)
            el = 80.0 + 35.0 * math.sin(0.6 * t)
            wr = 90.0 * math.sin(1.2 * t)
            gr = 0.05 + 0.04 * math.sin(1.5 * t)
        else:
            sh = float(self.get_parameter('shoulder_pitch_deg').value)
            el = float(self.get_parameter('elbow_pitch_deg').value)
            wr = float(self.get_parameter('wrist_roll_deg').value)
            gr = float(self.get_parameter('gripper_m').value)
        return math.radians(sh), math.radians(el), math.radians(wr), max(0.0, min(0.10, gr))

    def _tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        names = list(WHEELS)
        positions = [0.0] * len(WHEELS)
        if bool(self.get_parameter('enable_arm').value):
            sh, el, wr, gr = self._arm_angles()
            names.extend(['shoulder_pitch', 'elbow_pitch', 'wrist_roll', 'gripper',
                          'left_finger_joint', 'right_finger_joint'])
            positions.extend([sh, el, wr, gr, 0.5 * gr, -0.5 * gr])
        msg.name = names
        msg.position = positions
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArmPosePreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
