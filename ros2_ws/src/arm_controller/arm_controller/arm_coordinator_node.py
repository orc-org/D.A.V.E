"""Config-driven ROS 2 arm coordinator: presets, Cartesian IK/jog, keep-out guard, gravity t_ff."""

import json
from typing import Dict, Optional, Tuple
from geometry_msgs.msg import Point, Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from arm_controller.arm_config import ArmConfig, load_arm_config
from arm_controller.arm_kinematics import ArmKinematics


class ArmMotionPlanner:
    """Pure-Python velocity-limited arm motion planner with keep-out blocking and gravity t_ff."""

    def __init__(self, cfg: ArmConfig, initial_preset: str = 'stowed', jog_timeout_s: float = 0.5):
        self.cfg, self.kin = cfg, ArmKinematics(cfg)
        self.jog_timeout_s = float(jog_timeout_s)  # deadman timeout for /arm/cartesian_jog
        self.cmd_q: Dict[str, float] = self.kin.clamp_joints(cfg.presets.get(initial_preset, {}))  # current smoothed pose
        self.goal_q: Dict[str, float] = dict(self.cmd_q)  # target pose being ramped toward
        self.estop: bool = False  # latches active-hold mode when True
        self.active_preset: str = initial_preset if initial_preset in cfg.presets else ''
        self.ik_reached: bool = True  # whether last IK request stayed within reach and limits
        self.keepout_hit: Optional[str] = None  # last keep-out box name that blocked a command
        self._jog = (0.0, 0.0, 0.0, 0.0)  # (vx_m_s, vz_m_s, v_roll_rad_s, v_grip_m_s)
        self._last_jog_s: float = -1e9  # monotonic timestamp of most recent jog twist
        self._jog_tip_xz: Optional[Tuple[float, float]] = None  # integrated Cartesian jog target

    def sync_from_measured(self, measured_q: Dict[str, float]) -> None:
        """Snap planner state once to live hardware positions on startup."""
        self.cmd_q = self.kin.clamp_joints({**self.cmd_q, **measured_q})
        self.goal_q, self._jog_tip_xz = dict(self.cmd_q), None

    def set_estop(self, engaged: bool) -> None:
        self.estop = bool(engaged)
        if self.estop:
            # freeze goal at current position so releasing E-stop never jumps to an old target
            self.goal_q, self._jog, self._jog_tip_xz = dict(self.cmd_q), (0.0, 0.0, 0.0, 0.0), None

    def _accept_goal(self, cand: Dict[str, float], preset: str = '', reached: bool = True) -> bool:
        hit = self.kin.check_keepout(cand)
        if hit is not None:
            self.keepout_hit = hit
            return False
        self.goal_q, self.active_preset, self.ik_reached, self.keepout_hit, self._jog_tip_xz = cand, preset, reached, None, None
        return True

    def set_preset(self, name: str) -> bool:
        return (not self.estop) and (name in self.cfg.presets) and self._accept_goal(self.kin.clamp_joints(self.cfg.presets[name]), preset=name)

    def set_target_pose(self, target_x: float, target_z: float, tool_pitch_rad: float = 0.0) -> bool:
        if self.estop:
            return False
        cand, reached = self.kin.solve_planar_ik(target_x, target_z, current_q=self.goal_q, tool_pitch_rad=tool_pitch_rad)
        return self._accept_goal(cand, reached=reached)

    def set_joint_target(self, q_partial: Dict[str, float]) -> bool:
        return (not self.estop) and self._accept_goal(self.kin.clamp_joints({**self.goal_q, **q_partial}))

    def set_cartesian_jog(self, vx: float, vz: float, v_roll: float, v_grip: float, now_s: float) -> None:
        self._jog, self._last_jog_s = (float(vx), float(vz), float(v_roll), float(v_grip)), float(now_s)

    def _apply_jog(self, dt: float, now_s: float) -> None: # move the carrot (self.goal_q)
        if (now_s - self._last_jog_s) > self.jog_timeout_s or not any(abs(v) > 1e-6 for v in self._jog):
            self._jog_tip_xz = None
            return
        vx, vz, v_roll, v_grip = self._jog
        if self._jog_tip_xz is None:
            tx, _, tz = self.kin.tool_position(self.cmd_q)
            self._jog_tip_xz = (tx, tz)
        nx, nz = self._jog_tip_xz[0] + vx * dt, self._jog_tip_xz[1] + vz * dt
        cand, reached = self.kin.solve_planar_ik(nx, nz, current_q=self.goal_q)
        for j in self.cfg.joints:
            if j.role in ('wrist_roll', 'gripper'):
                delta = v_roll * dt if j.role == 'wrist_roll' else v_grip * dt
                cand[j.name] = max(j.min_pos, min(j.max_pos, self.goal_q[j.name] + delta))
        hit = self.kin.check_keepout(cand)
        if hit is not None:
            self.keepout_hit = hit
            return
        self.ik_reached, self.keepout_hit, self.active_preset, self.goal_q = reached, None, '', cand
        if reached:
            self._jog_tip_xz = (nx, nz)

    def step(self, dt: float, now_s: float) -> Tuple[Dict[str, float], Dict[str, float], Dict[str, float], str]: # chase the carrot
        """Advance smoothed command by dt seconds; return (q_des, v_des, t_ff, mode)."""
        dt = max(1e-4, float(dt))
        v_zero = {j.name: 0.0 for j in self.cfg.joints}
        if self.estop:
            return dict(self.cmd_q), v_zero, self.kin.gravity_torques(self.cmd_q), 'estop'
        self._apply_jog(dt, now_s)
        cand, v_des = {}, {}
        for j in self.cfg.joints:
            step = max(-j.max_vel * dt, min(j.max_vel * dt, self.goal_q[j.name] - self.cmd_q[j.name]))
            cand[j.name] = max(j.min_pos, min(j.max_pos, self.cmd_q[j.name] + step))
            v_des[j.name] = (cand[j.name] - self.cmd_q[j.name]) / dt
        # defense-in-depth keep-out check along the interpolated trajectory
        hit = self.kin.check_keepout(cand)
        if hit is not None:
            self.keepout_hit = hit
            return dict(self.cmd_q), v_zero, self.kin.gravity_torques(self.cmd_q), 'hold'
        self.cmd_q = cand
        return dict(self.cmd_q), v_des, self.kin.gravity_torques(self.cmd_q), 'track'


class ArmCoordinatorNode(Node):
    """ROS 2 wrapper exposing preset, Cartesian target, jog, joint target, and E-stop topics."""

    def __init__(self):
        super().__init__('arm_coordinator')
        self.declare_parameter('arm_config_path', '')
        self.declare_parameter('initial_preset', 'stowed')
        self.declare_parameter('rate_hz', 50.0)
        cfg = load_arm_config(str(self.get_parameter('arm_config_path').value).strip() or None)
        self._planner = ArmMotionPlanner(cfg, initial_preset=str(self.get_parameter('initial_preset').value))
        self._synced_hw, self._tick_count = False, 0  # snaps planner once to first live /arm/hw_state
        self._rate_hz = max(10.0, float(self.get_parameter('rate_hz').value))
        self._cmd_pub, self._status_pub = self.create_publisher(JointState, '/arm/joint_cmd', 10), self.create_publisher(String, '/arm/status', 10)
        self.create_subscription(String, '/arm/preset', self._on_preset, 10)
        self.create_subscription(Point, '/arm/target_pose', self._on_target_pose, 10)
        self.create_subscription(Twist, '/arm/cartesian_jog', lambda m: self._planner.set_cartesian_jog(m.linear.x, m.linear.z, m.angular.x, m.angular.y, self._now_s()), 10)
        self.create_subscription(JointState, '/arm/joint_target', lambda m: len(m.name) == len(m.position) and m.name and self._planner.set_joint_target(dict(zip(m.name, m.position))), 10)
        self.create_subscription(Bool, '/arm/estop', lambda m: self._planner.set_estop(m.data), 10)
        self.create_subscription(JointState, '/arm/hw_state', self._on_hw_state, 10)
        self.create_timer(1.0 / self._rate_hz, self._on_timer)
        self.get_logger().info(f'arm_coordinator ready ({len(cfg.joints)} joints @ {self._rate_hz:.0f} Hz)')

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_hw_state(self, msg: JointState) -> None:
        if not self._synced_hw and msg.name and len(msg.name) == len(msg.position):
            self._planner.sync_from_measured(dict(zip(msg.name, msg.position)))
            self._synced_hw = True

    def _on_preset(self, msg: String) -> None:
        if not self._planner.set_preset(msg.data.strip()):
            self.get_logger().warn(f'rejected preset {msg.data!r} (hit={self._planner.keepout_hit}, estop={self._planner.estop})')

    def _on_target_pose(self, msg: Point) -> None:
        if not self._planner.set_target_pose(msg.x, msg.z, tool_pitch_rad=msg.y):
            self.get_logger().warn(f'rejected target_pose ({msg.x:.2f}, {msg.z:.2f}) hit={self._planner.keepout_hit}')

    def _on_timer(self) -> None:
        q_des, v_des, t_ff, mode = self._planner.step(1.0 / self._rate_hz, self._now_s())
        cmd = JointState()
        cmd.header.stamp, cmd.header.frame_id = self.get_clock().now().to_msg(), mode  # mode -> arm_hw_bridge
        cmd.name = [j.name for j in self._planner.cfg.joints]
        cmd.position, cmd.velocity, cmd.effort = [q_des[n] for n in cmd.name], [v_des[n] for n in cmd.name], [t_ff.get(n, 0.0) for n in cmd.name]
        self._cmd_pub.publish(cmd)
        self._tick_count += 1
        if self._tick_count % 5 == 0:  # publish JSON status at 10 Hz
            tx, ty, tz = self._planner.kin.tool_position(q_des)
            self._status_pub.publish(String(data=json.dumps({
                'mode': mode, 'estop': self._planner.estop, 'active_preset': self._planner.active_preset,
                'ik_reached': self._planner.ik_reached, 'keepout_hit': self._planner.keepout_hit,
                'tip_xyz': [round(tx, 4), round(ty, 4), round(tz, 4)],
            })))


def main(args=None):
    rclpy.init(args=args)
    node = ArmCoordinatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
