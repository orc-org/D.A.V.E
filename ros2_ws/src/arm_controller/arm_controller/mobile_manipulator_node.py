"""Mobile manipulation coordinator: aligns/approaches 3D targets with rover wheels, then reaches with the planar arm."""

import json
import math
import time
from typing import Dict, Optional, Tuple
from geometry_msgs.msg import Point, PointStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from arm_controller.arm_config import ArmConfig, load_arm_config
from arm_controller.arm_kinematics import ArmKinematics


def wrap_angle(rad: float) -> float:
    """Wrap angle in radians into [-pi, pi]."""
    return math.atan2(math.sin(rad), math.cos(rad))


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> Optional[float]:
    """Extract planar yaw (rad) from quaternion if finite and non-zero."""
    vals = (qx, qy, qz, qw)
    if not all(map(math.isfinite, vals)) or sum(v * v for v in vals) < 1e-12:
        return None
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def choose_standoff_x(kin: ArmKinematics, target_z_base: float, preferred_x: float = 0.95) -> Optional[float]:
    """Pick a comfortable, keep-out-free horizontal standoff X (m in base_link) for target_z_base."""
    if not math.isfinite(target_z_base):
        return None
    # derive scan bounds from arm_config.yaml mount and total link reach (2 cm steps, < 2 ms total)
    x_min = kin.cfg.base_mount_xyz[0] + 0.15
    x_max = kin.cfg.base_mount_xyz[0] + ((kin._l1 + kin._l2 + kin._l3) or 0.95)
    n_steps = max(2, int(round((x_max - x_min) / 0.02)) + 1)
    valid = []
    for k in range(n_steps):
        x = x_min + 0.02 * k
        q_sol, reached = kin.solve_planar_ik(x, target_z_base)
        if reached and kin.check_keepout(q_sol) is None:
            valid.append(x)
    if not valid:
        return None
    # stay centered in the reachable band (biased toward preferred_x) so wheel stopping error has margin both ways
    lo, hi = valid[0], valid[-1]
    margin = min(0.06, 0.25 * (hi - lo))
    ideal = max(lo + margin, min(hi - margin, float(preferred_x)))
    return min(valid, key=lambda x: abs(x - ideal))


class MobileManipulatorPlanner:
    """Pure-Python approach-then-reach state machine for a planar rover arm (zero ROS deps)."""

    def __init__(self, cfg: ArmConfig, **overrides):
        self.cfg, self.kin = cfg, ArmKinematics(cfg)
        m = {**cfg.mobile_manipulation, **overrides}  # YAML defaults from arm_config.yaml, overrideable in tests
        self.preferred_standoff_x, self.base_link_z_offset = float(m.get('preferred_standoff_x', 0.95)), float(m.get('base_link_z_offset', 0.15))
        self.max_lin_vel, self.max_ang_vel = max(0.05, float(m.get('max_lin_vel', 0.30))), max(0.1, float(m.get('max_ang_vel', 0.60)))
        self.min_ang_vel = max(0.0, min(self.max_ang_vel, float(m.get('min_ang_vel', 0.20))))  # breaks skid-steer static friction
        self.dist_tol_m, self.settle_s = float(m.get('dist_tol_m', 0.06)), float(m.get('settle_s', 0.35))
        self.align_tol_rad = float(m['align_tol_rad']) if 'align_tol_rad' in m else math.radians(float(m.get('align_tol_deg', 7.0)))
        self.final_yaw_tol_rad = float(m['final_yaw_tol_rad']) if 'final_yaw_tol_rad' in m else math.radians(float(m.get('final_yaw_tol_deg', 2.3)))
        self.reach_y_tol_m, self.reach_pos_tol_m = float(m.get('reach_y_tol_m', 0.08)), float(m.get('reach_pos_tol_m', 0.045))
        self.stow_timeout_s, self.approach_timeout_s = float(m.get('stow_timeout_s', 8.0)), float(m.get('approach_timeout_s', 45.0))
        self.reach_timeout_s, self.feedback_timeout_s = float(m.get('reach_timeout_s', 10.0)), float(m.get('feedback_timeout_s', cfg.feedback_timeout_s))
        self.rover_pose: Optional[Tuple[float, float, float, float]] = None  # (x, y, z, yaw) in odom
        self.last_odom_s, self.last_arm_s = -math.inf, -math.inf
        self.arm_mode, self.arm_estop = 'no_feedback', False
        self.arm_tip_xz: Optional[Tuple[float, float]] = None
        self.arm_q: Optional[Dict[str, float]] = None
        self.state, self.reason = 'IDLE', ''  # IDLE, STOW, ALIGN, APPROACH, SETTLE, REACH, DONE, ABORTED
        self.target_odom: Optional[Tuple[float, float, float]] = None  # (tx, ty, target_z_base)
        self.standoff_x, self.reach_cmd_xz = self.preferred_standoff_x, None
        self._state_enter_s = self._mission_start_s = 0.0
        self._stow_sent = self._reach_sent = False

    def update_odom(self, x: float, y: float, z: float, yaw: float, now_s: float) -> None:
        if all(map(math.isfinite, (x, y, z, yaw))):
            self.rover_pose, self.last_odom_s = (float(x), float(y), float(z), float(yaw)), float(now_s)

    def update_arm_status(self, mode: str, estop: bool, tip_xyz: Optional[Tuple[float, float, float]], now_s: float) -> None:
        self.arm_mode, self.arm_estop, self.last_arm_s = str(mode), bool(estop), float(now_s)
        if tip_xyz is not None and len(tip_xyz) == 3 and all(map(math.isfinite, tip_xyz)):
            self.arm_tip_xz = (float(tip_xyz[0]), float(tip_xyz[2]))

    def update_arm_joints(self, q_map: Dict[str, float]) -> None:
        if q_map and all(map(math.isfinite, q_map.values())):
            self.arm_q = dict(q_map)

    def _feedback_error(self, now_s: float) -> Optional[str]:
        if self.rover_pose is None or (now_s - self.last_odom_s) > self.feedback_timeout_s:
            return 'stale or missing odom'
        if (now_s - self.last_arm_s) > self.feedback_timeout_s or self.arm_mode == 'no_feedback':
            return 'stale or offline arm feedback'
        if self.arm_estop or self.arm_mode == 'estop':
            return 'arm estop active'
        return None

    def _target_in_base(self) -> Tuple[float, float, float]:
        """Express stored target (tx, ty, target_z_base) in rover base_link frame (+X forward, +Y left)."""
        assert self.rover_pose is not None and self.target_odom is not None
        rx, ry, _, ryaw = self.rover_pose
        tx, ty, tz_base = self.target_odom
        dx, dy = tx - rx, ty - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        return (c * dx + s * dy, -s * dx + c * dy, tz_base)

    def _arm_is_stowed(self) -> bool:
        stowed = self.cfg.presets.get('stowed')
        if not stowed or not self.arm_q:
            return False
        return all(abs(self.arm_q.get(k, math.inf) - v) <= 0.16 for k, v in stowed.items() if k != 'gripper')

    def _enter(self, new_state: str, now_s: float, reason: str = '') -> None:
        self.state, self._state_enter_s, self.reason = new_state, float(now_s), reason

    def set_target(self, x: float, y: float, z: float, frame_id: str, now_s: float) -> Tuple[bool, str]:
        """Validate a 3D goal in 'odom', 'base_footprint', or 'base_link' and start approach-then-reach."""
        if not all(map(math.isfinite, (x, y, z))):
            return False, 'non-finite target coordinates'
        err = self._feedback_error(now_s)
        if err is not None:
            return False, err
        assert self.rover_pose is not None
        rx, ry, rz, ryaw = self.rover_pose
        fid = frame_id.strip().lstrip('/') or 'odom'
        if fid in ('base_link', 'base_footprint'):
            c, s = math.cos(ryaw), math.sin(ryaw)
            tx, ty = rx + c * x - s * y, ry + s * x + c * y
            tz_base = float(z) if fid == 'base_link' else float(z) - self.base_link_z_offset
        elif fid == 'odom':
            tx, ty, tz_base = float(x), float(y), (float(z) - rz) - self.base_link_z_offset
        else:
            return False, f'unsupported frame_id {frame_id!r} (use odom, base_footprint, or base_link)'

        standoff = choose_standoff_x(self.kin, tz_base, self.preferred_standoff_x)
        if standoff is None:
            return False, f'target height z_base={tz_base:.2f} m is outside arm workspace'

        self.target_odom, self.standoff_x = (tx, ty, tz_base), standoff
        self.reach_cmd_xz, self._mission_start_s = None, float(now_s)
        self._stow_sent = self._reach_sent = False

        # if the target is already squarely inside the arm's reach, skip wheel motion and reach directly
        x_rel, y_rel, z_rel = self._target_in_base()
        q_now, ok_now = self.kin.solve_planar_ik(x_rel, z_rel)
        if abs(y_rel) <= self.reach_y_tol_m and ok_now and self.kin.check_keepout(q_now) is None:
            self._enter('REACH', now_s, 'already in reach')
        else:
            self._enter('STOW', now_s, 'stowing arm before driving')
        return True, f'accepted ({self.state}, standoff_x={standoff:.2f} m)'

    def cancel(self, now_s: float, reason: str = 'cancelled') -> None:
        if self.state not in ('IDLE', 'DONE', 'ABORTED'):
            self._enter('ABORTED', now_s, reason)

    def step(self, now_s: float) -> Tuple[float, float, Optional[str], Optional[Tuple[float, float]]]:
        """Advance state machine; returns (vx, wz, preset_to_send, target_pose_xz_to_send)."""
        if self.state in ('IDLE', 'DONE', 'ABORTED'):
            return 0.0, 0.0, None, None
        err = self._feedback_error(now_s)
        if err is not None:
            self._enter('ABORTED', now_s, err)
            return 0.0, 0.0, None, None
        if (now_s - self._mission_start_s) > self.approach_timeout_s and self.state in ('STOW', 'ALIGN', 'APPROACH', 'SETTLE'):
            self._enter('ABORTED', now_s, 'approach timeout')
            return 0.0, 0.0, None, None

        if self.state == 'STOW':
            if self._arm_is_stowed():
                self._enter('ALIGN', now_s, 'aligning heading')
                return 0.0, 0.0, None, None
            if (now_s - self._state_enter_s) > self.stow_timeout_s:
                self._enter('ABORTED', now_s, 'arm stow timeout')
                return 0.0, 0.0, None, None
            preset = None if self._stow_sent else 'stowed'
            self._stow_sent = True
            return 0.0, 0.0, preset, None

        x_rel, y_rel, z_rel = self._target_in_base()
        dist = math.hypot(x_rel, y_rel)
        yaw_err = math.atan2(y_rel, x_rel)  # bearing to target in base_link (+ left, - right)
        dist_err = dist - self.standoff_x

        if self.state == 'ALIGN':
            if abs(yaw_err) <= self.align_tol_rad:
                self._enter('APPROACH', now_s, 'driving to standoff')
                return 0.0, 0.0, None, None
            wz = max(-self.max_ang_vel, min(self.max_ang_vel, 1.4 * yaw_err))
            if abs(wz) < self.min_ang_vel:
                wz = math.copysign(self.min_ang_vel, yaw_err)
            return 0.0, wz, None, None

        if self.state == 'APPROACH':
            if abs(yaw_err) > 0.5:  # re-align in place if heading drifted wide
                self._enter('ALIGN', now_s, 're-aligning heading')
                return 0.0, 0.0, None, None
            if abs(dist_err) <= self.dist_tol_m and abs(yaw_err) <= self.final_yaw_tol_rad:
                self._enter('SETTLE', now_s, 'settling chassis')
                return 0.0, 0.0, None, None
            vx = 0.0 if abs(dist_err) <= self.dist_tol_m else max(-self.max_lin_vel, min(self.max_lin_vel, 0.7 * dist_err))
            wz = max(-self.max_ang_vel, min(self.max_ang_vel, 1.6 * yaw_err))
            if abs(vx) < 1e-3 and abs(wz) < self.min_ang_vel:
                wz = math.copysign(self.min_ang_vel, yaw_err)
            return vx, wz, None, None

        if self.state == 'SETTLE':
            if (now_s - self._state_enter_s) >= self.settle_s:
                self._enter('REACH', now_s, 'reaching target')
            return 0.0, 0.0, None, None

        if self.state == 'REACH':
            if not self._reach_sent:
                q_sol, reached = self.kin.solve_planar_ik(x_rel, z_rel)
                if abs(y_rel) > self.reach_y_tol_m or (not reached) or self.kin.check_keepout(q_sol) is not None:
                    self._enter('ABORTED', now_s, f'target out of reach after stop (x={x_rel:.2f}, y={y_rel:.2f}, z={z_rel:.2f})')
                    return 0.0, 0.0, None, None
                self.reach_cmd_xz, self._reach_sent = (x_rel, z_rel), True
                return 0.0, 0.0, None, self.reach_cmd_xz
            tip = self.kin.tool_position(self.arm_q) if self.arm_q else (None if self.arm_tip_xz is None else (self.arm_tip_xz[0], 0.0, self.arm_tip_xz[1]))
            if tip is not None and self.reach_cmd_xz is not None:
                if math.hypot(tip[0] - self.reach_cmd_xz[0], tip[2] - self.reach_cmd_xz[1]) <= self.reach_pos_tol_m:
                    self._enter('DONE', now_s, 'target reached')
                    return 0.0, 0.0, None, None
            if (now_s - self._state_enter_s) > self.reach_timeout_s:
                self._enter('ABORTED', now_s, 'arm reach timeout')
            return 0.0, 0.0, None, None

        return 0.0, 0.0, None, None

    def status_dict(self) -> Dict[str, object]:
        rel = self._target_in_base() if (self.rover_pose is not None and self.target_odom is not None) else None
        return {
            'state': self.state, 'reason': self.reason, 'standoff_x': round(self.standoff_x, 3),
            'target_odom': [round(v, 3) for v in self.target_odom] if self.target_odom else None,
            'rel_xyz': [round(v, 3) for v in rel] if rel else None,
            'reach_cmd_xz': [round(v, 3) for v in self.reach_cmd_xz] if self.reach_cmd_xz else None,
        }


class MobileManipulatorNode(Node):
    """ROS 2 wrapper bridging /arm/mobile_target to /cmd_vel (or /cmd_vel_nav) and /arm/target_pose."""

    def __init__(self, **kwargs):
        super().__init__('mobile_manipulator', **kwargs)
        for k, v in (('arm_config_path', ''), ('cmd_vel_topic', '/cmd_vel'), ('odom_topic', '/odom'), ('rate_hz', 20.0)):
            self.declare_parameter(k, v)
        p = lambda k: self.get_parameter(k).value
        cfg = load_arm_config(str(p('arm_config_path')).strip() or None)
        self._planner = MobileManipulatorPlanner(cfg)
        self._rate_hz = max(5.0, float(p('rate_hz')))
        self._was_driving, self._tick = False, 0
        self._cmd_vel_pub = self.create_publisher(Twist, str(p('cmd_vel_topic')), 10)
        self._preset_pub = self.create_publisher(String, '/arm/preset', 10)
        self._pose_pub = self.create_publisher(Point, '/arm/target_pose', 10)
        self._status_pub = self.create_publisher(String, '/arm/mobile_status', 10)
        self.create_subscription(Odometry, str(p('odom_topic')), self._on_odom, 10)
        self.create_subscription(String, '/arm/status', self._on_arm_status, 10)
        self.create_subscription(JointState, '/arm/hw_state', self._on_hw_state, 10)
        self.create_subscription(PointStamped, '/arm/mobile_target', self._on_target, 10)
        self.create_subscription(Bool, '/arm/mobile_cancel', lambda m: m.data and self._planner.cancel(self._now_s(), 'cancelled by operator'), 10)
        self.create_subscription(Bool, '/arm/estop', lambda m: m.data and self._planner.cancel(self._now_s(), 'arm estop engaged'), 10)
        self.create_timer(1.0 / self._rate_hz, self._on_timer)
        self.get_logger().info(f'mobile_manipulator ready (cmd_vel={p("cmd_vel_topic")}, odom={p("odom_topic")})')

    def _now_s(self) -> float:
        return time.monotonic()

    def _pub_twist(self, vx: float, wz: float) -> None:
        tw = Twist()
        tw.linear.x, tw.angular.z = float(vx), float(wz)
        self._cmd_vel_pub.publish(tw)

    def _on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        if yaw is not None:
            self._planner.update_odom(p.x, p.y, p.z, yaw, self._now_s())

    def _on_arm_status(self, msg: String) -> None:
        try:
            st = json.loads(msg.data)
            tip = st.get('tip_xyz')
            tip_t = (float(tip[0]), float(tip[1]), float(tip[2])) if isinstance(tip, list) and len(tip) == 3 else None
            self._planner.update_arm_status(str(st.get('mode', 'no_feedback')), bool(st.get('estop', False)), tip_t, self._now_s())
        except Exception:
            pass

    def _on_hw_state(self, msg: JointState) -> None:
        if msg.name and len(msg.name) == len(msg.position):
            self._planner.update_arm_joints(dict(zip(msg.name, msg.position)))

    def _on_target(self, msg: PointStamped) -> None:
        ok, info = self._planner.set_target(msg.point.x, msg.point.y, msg.point.z, msg.header.frame_id, self._now_s())
        (self.get_logger().info if ok else self.get_logger().warn)(f'mobile_target: {info}')

    def _on_timer(self) -> None:
        vx, wz, preset, target_xz = self._planner.step(self._now_s())
        driving = (abs(vx) > 1e-6) or (abs(wz) > 1e-6)
        # publish Twist while driving AND send one explicit zero-Twist when stopping (never fights manual teleop when idle)
        if driving or self._was_driving:
            self._pub_twist(vx, wz)
        self._was_driving = driving
        if preset is not None:
            self._preset_pub.publish(String(data=preset))
        if target_xz is not None:
            self._pose_pub.publish(Point(x=float(target_xz[0]), y=0.0, z=float(target_xz[1])))
        self._tick += 1
        if self._tick % max(1, int(round(self._rate_hz / 5.0))) == 0:
            self._status_pub.publish(String(data=json.dumps(self._planner.status_dict())))

    def destroy_node(self):
        if self._was_driving:
            self._pub_twist(0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MobileManipulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
