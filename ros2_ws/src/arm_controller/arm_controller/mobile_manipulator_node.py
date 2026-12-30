"""Mobile manipulation coordinator: aligns/approaches 3D targets with rover wheels, then reaches with the planar arm."""

import json
import math
import time
from typing import Dict, Optional, Tuple
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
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


def roll_yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> Optional[Tuple[float, float]]:
    """Extract intrinsic ZYX (roll_rad, yaw_rad) from quaternion if finite and non-zero."""
    quat_values = (qx, qy, qz, qw)
    if not all(map(math.isfinite, quat_values)) or sum(val * val for val in quat_values) < 1e-12:
        return None
    roll_rad = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    yaw_rad = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return roll_rad, yaw_rad


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> Optional[float]:
    """Extract planar yaw (rad) from quaternion if finite and non-zero."""
    angles = roll_yaw_from_quat(qx, qy, qz, qw)
    return None if angles is None else angles[1]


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
        mobile_cfg = {**cfg.mobile_manipulation, **overrides}  # YAML defaults from arm_config.yaml, overrideable in tests
        self.preferred_standoff_x = float(mobile_cfg.get('preferred_standoff_x', 0.95))
        self.base_link_z_offset = float(mobile_cfg.get('base_link_z_offset', 0.15))
        self.max_lin_vel = max(0.05, float(mobile_cfg.get('max_lin_vel', 0.30)))
        self.max_ang_vel = max(0.1, float(mobile_cfg.get('max_ang_vel', 0.60)))
        self.min_ang_vel = max(0.0, min(self.max_ang_vel, float(mobile_cfg.get('min_ang_vel', 0.20))))  # breaks skid-steer static friction
        self.dist_tol_m = float(mobile_cfg.get('dist_tol_m', 0.06))
        self.park_tol_m = float(mobile_cfg.get('park_tol_m', 0.06))
        self.settle_s = float(mobile_cfg.get('settle_s', 0.35))
        self.align_tol_rad = float(mobile_cfg['align_tol_rad']) if 'align_tol_rad' in mobile_cfg else math.radians(float(mobile_cfg.get('align_tol_deg', 7.0)))
        self.final_yaw_tol_rad = float(mobile_cfg['final_yaw_tol_rad']) if 'final_yaw_tol_rad' in mobile_cfg else math.radians(float(mobile_cfg.get('final_yaw_tol_deg', 2.3)))
        self.reach_y_tol_m = float(mobile_cfg.get('reach_y_tol_m', 0.08))
        self.reach_pos_tol_m = float(mobile_cfg.get('reach_pos_tol_m', 0.045))
        self.wrist_roll_tol_rad = float(mobile_cfg['wrist_roll_tol_rad']) if 'wrist_roll_tol_rad' in mobile_cfg else math.radians(float(mobile_cfg.get('wrist_roll_tol_deg', 5.0)))
        self.stow_timeout_s = float(mobile_cfg.get('stow_timeout_s', 8.0))
        self.approach_timeout_s = float(mobile_cfg.get('approach_timeout_s', 45.0))
        self.reach_timeout_s = float(mobile_cfg.get('reach_timeout_s', 10.0))
        self.feedback_timeout_s = float(mobile_cfg.get('feedback_timeout_s', cfg.feedback_timeout_s))
        self._wrist_roll_joint = next((joint for joint in cfg.joints if joint.role == 'wrist_roll'), None)
        self.rover_pose: Optional[Tuple[float, float, float, float]] = None  # (rover_x, rover_y, rover_z, rover_yaw) in odom
        self.last_odom_s, self.last_arm_s = -math.inf, -math.inf
        self.arm_mode, self.arm_estop = 'no_feedback', False
        self.arm_tip_xz: Optional[Tuple[float, float]] = None
        self.arm_q: Optional[Dict[str, float]] = None
        self.state, self.reason = 'IDLE', ''  # IDLE, STOW, TRANSIT_ALIGN, TRANSIT, FINAL_ALIGN, ALIGN, APPROACH, SETTLE, REACH, DONE, ABORTED
        self.target_odom: Optional[Tuple[float, float, float]] = None  # (target_x, target_y, target_z_base)
        self.park_odom: Optional[Tuple[float, float]] = None  # standoff park point (park_x, park_y) for oriented docking
        self.approach_yaw: Optional[float] = None  # desired rover heading in odom (rad), None = approach from any angle
        self.target_wrist_roll: Optional[float] = None  # optional wrist_roll target (rad) for oriented docking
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

    def _point_in_base(self, world_x: float, world_y: float) -> Tuple[float, float]:
        """Express an odom-frame (world_x, world_y) point in rover base_link (+X forward, +Y left)."""
        assert self.rover_pose is not None
        rover_x, rover_y, _, rover_yaw = self.rover_pose
        delta_x, delta_y = world_x - rover_x, world_y - rover_y
        cos_yaw, sin_yaw = math.cos(rover_yaw), math.sin(rover_yaw)
        return (cos_yaw * delta_x + sin_yaw * delta_y, -sin_yaw * delta_x + cos_yaw * delta_y)

    def _target_in_base(self) -> Tuple[float, float, float]:
        """Express stored target (target_x, target_y, target_z_base) in rover base_link frame."""
        assert self.target_odom is not None
        target_x, target_y, target_z_base = self.target_odom
        x_rel, y_rel = self._point_in_base(target_x, target_y)
        return (x_rel, y_rel, target_z_base)

    def _turn_cmd(self, yaw_err: float, gain: float = 1.4) -> float:
        """Compute bounded in-place angular velocity that breaks skid-steer static friction."""
        angular_vel = max(-self.max_ang_vel, min(self.max_ang_vel, gain * yaw_err))
        if abs(angular_vel) < self.min_ang_vel:
            angular_vel = math.copysign(self.min_ang_vel, yaw_err)
        return angular_vel

    def _arm_is_stowed(self) -> bool:
        stowed = self.cfg.presets.get('stowed')
        if not stowed or not self.arm_q:
            return False
        return all(abs(self.arm_q.get(k, math.inf) - v) <= 0.16 for k, v in stowed.items() if k != 'gripper')

    def _enter(self, new_state: str, now_s: float, reason: str = '') -> None:
        self.state, self._state_enter_s, self.reason = new_state, float(now_s), reason

    def set_target(
        self, x: float, y: float, z: float, frame_id: str, now_s: float,
        approach_yaw: Optional[float] = None, wrist_roll: Optional[float] = None,
    ) -> Tuple[bool, str]:
        """Validate a 3D point or oriented pose in 'odom', 'base_footprint', or 'base_link'."""
        if not all(map(math.isfinite, (x, y, z))):
            return False, 'non-finite target coordinates'
        if approach_yaw is not None and not math.isfinite(approach_yaw):
            return False, 'non-finite approach_yaw'
        if wrist_roll is not None and not math.isfinite(wrist_roll):
            return False, 'non-finite wrist_roll'
        feedback_err = self._feedback_error(now_s)
        if feedback_err is not None:
            return False, feedback_err
        assert self.rover_pose is not None
        rover_x, rover_y, rover_z, rover_yaw = self.rover_pose
        frame_name = frame_id.strip().lstrip('/') or 'odom'
        if frame_name in ('base_link', 'base_footprint'):
            cos_yaw, sin_yaw = math.cos(rover_yaw), math.sin(rover_yaw)
            target_x = rover_x + cos_yaw * x - sin_yaw * y
            target_y = rover_y + sin_yaw * x + cos_yaw * y
            target_z_base = float(z) if frame_name == 'base_link' else float(z) - self.base_link_z_offset
            goal_approach_yaw = None if approach_yaw is None else wrap_angle(rover_yaw + float(approach_yaw))
        elif frame_name == 'odom':
            target_x, target_y = float(x), float(y)
            target_z_base = (float(z) - rover_z) - self.base_link_z_offset
            goal_approach_yaw = None if approach_yaw is None else wrap_angle(float(approach_yaw))
        else:
            return False, f'unsupported frame_id {frame_id!r} (use odom, base_footprint, or base_link)'

        standoff = choose_standoff_x(self.kin, target_z_base, self.preferred_standoff_x)
        if standoff is None:
            return False, f'target height z_base={target_z_base:.2f} m is outside arm workspace'

        clamped_roll: Optional[float] = None
        if wrist_roll is not None and self._wrist_roll_joint is not None:
            clamped_roll = max(self._wrist_roll_joint.min_pos, min(self._wrist_roll_joint.max_pos, float(wrist_roll)))

        self.target_odom, self.standoff_x = (target_x, target_y, target_z_base), standoff
        self.approach_yaw, self.target_wrist_roll = goal_approach_yaw, clamped_roll
        if goal_approach_yaw is not None:
            self.park_odom = (
                target_x - standoff * math.cos(goal_approach_yaw),
                target_y - standoff * math.sin(goal_approach_yaw),
            )
        else:
            self.park_odom = None
        self.reach_cmd_xz, self._mission_start_s = None, float(now_s)
        self._stow_sent = self._reach_sent = False

        # if already squarely inside the arm's reach (and aligned with approach_yaw when given), skip wheel motion
        x_rel, y_rel, z_rel = self._target_in_base()
        q_now, ok_now = self.kin.solve_planar_ik(x_rel, z_rel)
        heading_ok = (goal_approach_yaw is None) or (abs(wrap_angle(goal_approach_yaw - rover_yaw)) <= self.final_yaw_tol_rad)
        if heading_ok and abs(y_rel) <= self.reach_y_tol_m and ok_now and self.kin.check_keepout(q_now) is None:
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
        drive_states = ('STOW', 'TRANSIT_ALIGN', 'TRANSIT', 'FINAL_ALIGN', 'ALIGN', 'APPROACH', 'SETTLE')
        if (now_s - self._mission_start_s) > self.approach_timeout_s and self.state in drive_states:
            self._enter('ABORTED', now_s, 'approach timeout')
            return 0.0, 0.0, None, None

        if self.state == 'STOW':
            if self._arm_is_stowed():
                if self.park_odom is not None:
                    park_x_rel, park_y_rel = self._point_in_base(*self.park_odom)
                    if math.hypot(park_x_rel, park_y_rel) <= self.park_tol_m:
                        self._enter('FINAL_ALIGN', now_s, 'aligning to approach heading')
                    else:
                        self._enter('TRANSIT_ALIGN', now_s, 'aligning toward park point')
                else:
                    self._enter('ALIGN', now_s, 'aligning heading')
                return 0.0, 0.0, None, None
            if (now_s - self._state_enter_s) > self.stow_timeout_s:
                self._enter('ABORTED', now_s, 'arm stow timeout')
                return 0.0, 0.0, None, None
            preset = None if self._stow_sent else 'stowed'
            self._stow_sent = True
            return 0.0, 0.0, preset, None

        if self.state in ('TRANSIT_ALIGN', 'TRANSIT'):
            assert self.park_odom is not None
            park_x_rel, park_y_rel = self._point_in_base(*self.park_odom)
            park_dist = math.hypot(park_x_rel, park_y_rel)
            park_yaw_err = math.atan2(park_y_rel, park_x_rel)
            if park_dist <= self.park_tol_m:
                self._enter('FINAL_ALIGN', now_s, 'aligning to approach heading')
                return 0.0, 0.0, None, None
            if self.state == 'TRANSIT_ALIGN':
                if abs(park_yaw_err) <= self.align_tol_rad:
                    self._enter('TRANSIT', now_s, 'driving to park point')
                    return 0.0, 0.0, None, None
                return 0.0, self._turn_cmd(park_yaw_err), None, None
            if abs(park_yaw_err) > 0.5:
                self._enter('TRANSIT_ALIGN', now_s, 're-aligning toward park point')
                return 0.0, 0.0, None, None
            linear_vel = min(self.max_lin_vel, 0.7 * park_dist)
            angular_vel = max(-self.max_ang_vel, min(self.max_ang_vel, 1.6 * park_yaw_err))
            return linear_vel, angular_vel, None, None

        if self.state == 'FINAL_ALIGN':
            assert self.rover_pose is not None and self.approach_yaw is not None
            heading_err = wrap_angle(self.approach_yaw - self.rover_pose[3])
            if abs(heading_err) <= self.align_tol_rad:
                self._enter('APPROACH', now_s, 'fine docking to standoff')
                return 0.0, 0.0, None, None
            return 0.0, self._turn_cmd(heading_err), None, None

        x_rel, y_rel, z_rel = self._target_in_base()
        dist = math.hypot(x_rel, y_rel)
        yaw_err = math.atan2(y_rel, x_rel)  # bearing to target in base_link (+ left, - right)
        dist_err = dist - self.standoff_x

        if self.state == 'ALIGN':
            if abs(yaw_err) <= self.align_tol_rad:
                self._enter('APPROACH', now_s, 'driving to standoff')
                return 0.0, 0.0, None, None
            return 0.0, self._turn_cmd(yaw_err), None, None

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
                tip_ok = math.hypot(tip[0] - self.reach_cmd_xz[0], tip[2] - self.reach_cmd_xz[1]) <= self.reach_pos_tol_m
                roll_ok = True
                if self.target_wrist_roll is not None and self._wrist_roll_joint is not None and self.arm_q is not None:
                    cur_roll = self.arm_q.get(self._wrist_roll_joint.name, math.nan)
                    roll_ok = math.isfinite(cur_roll) and abs(cur_roll - self.target_wrist_roll) <= self.wrist_roll_tol_rad
                if tip_ok and roll_ok:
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
            'park_odom': [round(v, 3) for v in self.park_odom] if self.park_odom else None,
            'approach_yaw_deg': None if self.approach_yaw is None else round(math.degrees(self.approach_yaw), 1),
            'wrist_roll_deg': None if self.target_wrist_roll is None else round(math.degrees(self.target_wrist_roll), 1),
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
        self._joint_pub = self.create_publisher(JointState, '/arm/joint_target', 10)
        self._status_pub = self.create_publisher(String, '/arm/mobile_status', 10)
        self.create_subscription(Odometry, str(p('odom_topic')), self._on_odom, 10)
        self.create_subscription(String, '/arm/status', self._on_arm_status, 10)
        self.create_subscription(JointState, '/arm/hw_state', self._on_hw_state, 10)
        self.create_subscription(PointStamped, '/arm/mobile_target', self._on_target, 10)
        self.create_subscription(PoseStamped, '/arm/mobile_pose', self._on_pose_target, 10)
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

    def _on_pose_target(self, msg: PoseStamped) -> None:
        quat = msg.pose.orientation
        angles = roll_yaw_from_quat(quat.x, quat.y, quat.z, quat.w)
        if angles is None:
            self.get_logger().warn('mobile_pose: invalid quaternion orientation')
            return
        wrist_roll_rad, approach_yaw_rad = angles
        pos = msg.pose.position
        ok, info = self._planner.set_target(
            pos.x, pos.y, pos.z, msg.header.frame_id, self._now_s(),
            approach_yaw=approach_yaw_rad, wrist_roll=wrist_roll_rad,
        )
        (self.get_logger().info if ok else self.get_logger().warn)(f'mobile_pose: {info}')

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
            if self._planner.target_wrist_roll is not None and self._planner._wrist_roll_joint is not None:
                self._joint_pub.publish(JointState(
                    name=[self._planner._wrist_roll_joint.name],
                    position=[float(self._planner.target_wrist_roll)],
                ))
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
