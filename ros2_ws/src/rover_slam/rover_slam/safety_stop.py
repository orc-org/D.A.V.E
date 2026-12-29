"""Independent bumper-corridor, tilt, and SLAM-health safety watchdog for autonomous drive."""

from collections import deque
import inspect
import math
import os
from typing import Optional, Tuple

import numpy as np

from rover_slam.arm_mask import ArmMask
from rover_slam.slam_odom_bridge import quat_to_rot
from rover_slam.traversability_node import read_xyz_from_pointcloud2


def tilt_and_pitch_deg_from_quat(q_xyzw) -> Tuple[Optional[float], Optional[float]]:
    """Return (total_tilt_deg, pitch_deg) for quaternion [x, y, z, w]; nose-up pitch is negative."""
    rot = quat_to_rot(q_xyzw)
    if rot is None:
        return None, None
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[2, 2])))))
    # +X forward axis world-Z equals -sin(pitch) in ROS right-hand frame
    pitch = -math.degrees(math.asin(max(-1.0, min(1.0, float(rot[2, 0])))))
    return tilt, pitch


def tilt_deg_from_quat(q_xyzw) -> Optional[float]:
    """Return total 3D tilt angle from vertical (degrees) for a quaternion [x, y, z, w]."""
    return tilt_and_pitch_deg_from_quat(q_xyzw)[0]


def retreat_permitted(goal_active: bool, last_cmd_moving: bool, moving_cmd_age_sec: Optional[float]) -> bool:
    """Return True while autonomous drive still wants to move, so a retreat may start or carry on.

    During an active Nav2 goal a retreat may run through a short Nav2 pause (zero commands for up to 5 s).
    With no active goal (cancelled, finished, or no Nav2) the last command itself must be recent motion.
    """
    if moving_cmd_age_sec is None:
        return False
    if goal_active:
        return moving_cmd_age_sec <= 5.0
    return last_cmd_moving and moving_cmd_age_sec <= 0.5


class SafeBreadcrumbRetreat:
    """Records verified low-tilt poses and backs out to the last safe spot along the way the rover came."""

    def __init__(
        self,
        safe_tilt_deg: float = 15.0,
        trigger_tilt_deg: float = 22.5,
        spacing_m: float = 0.45,
        speed: float = 0.32,
        timeout_sec: float = 8.0,
        downhill_speed: float = 0.20,
    ):
        self.safe_tilt_deg = float(safe_tilt_deg)  # tilt threshold to record safe poses and finish retreat (deg)
        self.trigger_tilt_deg = float(trigger_tilt_deg)  # 3D tilt that triggers automatic retreat to last safe pose (deg)
        self.spacing_m = max(0.15, float(spacing_m))  # minimum spacing between stored safe breadcrumbs (m)
        self.speed = max(0.10, float(speed))  # retreat linear speed back toward safe breadcrumb (m/s)
        self.downhill_speed = min(self.speed, max(0.10, float(downhill_speed)))  # slower when the way out is downhill (m/s)
        self.timeout_sec = max(1.0, float(timeout_sec))  # hard time cap on one retreat attempt (s)
        self.trail: deque = deque(maxlen=25)  # recent verified safe (x, y) positions in odom
        self.active = False
        self.start_t = 0.0
        self.target: Optional[Tuple[float, float]] = None
        self.x = self.y = self.yaw = 0.0
        self.has_pose = False

    def reset(self):
        self.active = False
        self.target = None

    def update_pose(self, x: float, y: float, rot: np.ndarray, tilt_deg: float, now_sec: float):
        self.x, self.y = float(x), float(y)
        self.yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
        self.has_pose = True
        if not self.active:
            if tilt_deg <= self.safe_tilt_deg:
                if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) >= self.spacing_m:
                    self.trail.append((self.x, self.y))
            return
        # finish retreat once back on low-tilt ground near target (or after safety timeout)
        dist = math.hypot(self.target[0] - self.x, self.target[1] - self.y) if self.target else 0.0
        elapsed = float(now_sec) - self.start_t
        if (tilt_deg <= self.safe_tilt_deg and (dist <= 0.45 or elapsed >= 1.5)) or elapsed > self.timeout_sec:
            self.reset()

    def maybe_start(self, tilt_deg: float, now_sec: float) -> bool:
        if self.active:
            return True
        if not (self.has_pose and self.trail and self.trigger_tilt_deg <= tilt_deg < 38.0):
            return False
        # pick the latest safe pose at least 0.50 m away: the rover has just driven the ground in between,
        # and 0.50 m pulls it clear of the brow
        far_enough = [p for p in self.trail if math.hypot(p[0] - self.x, p[1] - self.y) >= 0.50]
        self.target = (far_enough or list(self.trail))[-1]
        self.active = True
        self.start_t = float(now_sec)
        return True

    def compute_cmd(
        self, up_body: np.ndarray, front_blocked: bool, rear_blocked: bool
    ) -> Tuple[float, float, bool, str]:
        if not self.active or self.target is None:
            return 0.0, 0.0, True, 'no retreat target'
        dx_w, dy_w = self.target[0] - self.x, self.target[1] - self.y
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        # transform safe target into rover body frame (+x forward, +y left)
        dx_b = cy * dx_w + sy * dy_w
        dy_b = -sy * dx_w + cy * dy_w
        direction = 1.0 if dx_b >= 0.0 else -1.0
        # after climbing onto a slope the safe pose is below, so the way out is slowly back down; driving
        # on uphill would only take the rover further onto the slope
        downhill = (float(up_body[0]) * direction) < -0.15
        vx = direction * (self.downhill_speed if downhill else self.speed)
        # steer the leading end (nose if forward, tail if reversing) gently toward the safe pose
        max_wz = 0.35 if abs(float(up_body[0])) > 0.35 else 0.60
        err = math.atan2(dy_b if direction > 0.0 else -dy_b, max(0.30, abs(dx_b)))
        wz = max(-max_wz, min(max_wz, 1.2 * err))
        if (vx > 0.0 and front_blocked) or (vx < 0.0 and rear_blocked):
            return 0.0, 0.0, True, 'retreat blocked by bumper corridor'
        return vx, wz, False, f'retreating to safe pose ({self.target[0]:.1f}, {self.target[1]:.1f})'


class SafetyStopFilter:
    """Evaluates raw LiDAR bumper corridors, rover tilt, and SLAM health to gate /cmd_vel_nav."""

    def __init__(
        self,
        corridor_x_min_m: float, corridor_x_max_m: float,
        corridor_half_y_m: float, corridor_z_min_m: float, corridor_z_max_m: float,
        min_scan_points: int, lidar_height_m: float, ramp_start_x_m: float,
        ramp_max_deg: float, ramp_margin_m: float,
        min_obstacle_points: int, max_tilt_deg: float,
        lidar_timeout_sec: float, health_timeout_sec: float,
        max_downhill_pitch_deg: float = 22.5,
        crest_x_min_m: float = 2.2, crest_x_max_m: float = 4.5,
        crest_half_y_m: float = 0.50, crest_z_min_m: float = -1.05, crest_z_max_m: float = 1.50,
        crest_min_ground_points: int = 4, crest_confirm_scans: int = 3,
        crest_max_linear_vel: float = 0.20,
        retreat_safe_tilt_deg: float = 15.0, retreat_trigger_tilt_deg: float = 22.5,
        retreat_breadcrumb_spacing_m: float = 0.45, retreat_speed: float = 0.32,
        retreat_timeout_sec: float = 8.0, retreat_downhill_speed: float = 0.20,
    ):
        self.min_scan_pts = max(1, int(min_scan_points))  # fewer valid returns than this = blind LiDAR
        # a drivable ramp starting at the wheels rises above z_min inside the box, so the box floor follows it
        self.ramp_z0 = float(ramp_margin_m) - float(lidar_height_m)
        self.ramp_x0, self.ramp_k = float(ramp_start_x_m), math.tan(math.radians(float(ramp_max_deg)))
        self.lidar_blind = False
        self.x_min = float(corridor_x_min_m)  # closest distance ahead/behind lidar_link (past bumper)
        self.x_max = float(corridor_x_max_m)  # stopping corridor reach ahead/behind lidar_link
        self.half_y = float(corridor_half_y_m)  # corridor half-width (covers 0.60 m chassis + margin)
        self.z_min = float(corridor_z_min_m)  # bottom of box in lidar_link (above flat ground at -0.55 m)
        self.z_max = float(corridor_z_max_m)  # top of box in lidar_link (below high overhangs)
        self.min_pts, self.max_tilt_deg = max(1, int(min_obstacle_points)), float(max_tilt_deg)
        self.max_downhill_pitch_deg = float(max_downhill_pitch_deg)  # blocks driving further downhill while allowing uphill escape
        self.lidar_timeout, self.health_timeout = float(lidar_timeout_sec), float(health_timeout_sec)
        self.crest_x_min, self.crest_x_max = float(crest_x_min_m), float(crest_x_max_m)  # forward ground-support band (m)
        self.crest_half_y = float(crest_half_y_m)  # half-width of ground-support check (m)
        self.crest_z_min, self.crest_z_max = float(crest_z_min_m), float(crest_z_max_m)  # valid ground z band in level lidar_link
        self.crest_min_pts = max(1, int(crest_min_ground_points))  # min ground hits confirming terrain ahead
        self.crest_confirm_scans = max(1, int(crest_confirm_scans))  # consecutive empty scans before capping speed
        self.crest_max_vx = max(0.05, float(crest_max_linear_vel))  # cautious forward crawl speed over blind crests (m/s)
        self.front_blocked = self.rear_blocked = self.slam_healthy = self.crest_caution = False
        self._crest_missing = 0  # consecutive scans missing forward ground support
        self.tilt_deg = 0.0
        self.pitch_deg = 0.0  # negative = nose up (climbing), positive = nose down (descending)
        self.up_body = np.array([0.0, 0.0, 1.0], dtype=np.float64)  # world +Z in body frame (up_body[0]>0 = uphill ahead)
        self.retreat = SafeBreadcrumbRetreat(
            safe_tilt_deg=retreat_safe_tilt_deg, trigger_tilt_deg=retreat_trigger_tilt_deg,
            spacing_m=retreat_breadcrumb_spacing_m, speed=retreat_speed, timeout_sec=retreat_timeout_sec,
            downhill_speed=retreat_downhill_speed,
        )
        self.last_lidar_t: Optional[float] = None
        self.last_health_t: Optional[float] = None

    def update_lidar(self, pts_xyz: np.ndarray, now_sec: float) -> Tuple[bool, bool]:
        """Count raw lidar_link points inside front/rear bumper corridors and forward ground band."""
        self.last_lidar_t = float(now_sec)
        pts = np.asarray(pts_xyz, dtype=np.float64)
        pts = pts[np.all(np.isfinite(pts), axis=1)] if pts.size > 0 else np.empty((0, 3))
        self.lidar_blind = pts.shape[0] < self.min_scan_pts
        z_floor = np.maximum(self.z_min, self.ramp_z0 + self.ramp_k * (np.abs(pts[:, 0]) - self.ramp_x0))
        in_yz = (np.abs(pts[:, 1]) <= self.half_y) & (pts[:, 2] >= z_floor) & (pts[:, 2] <= self.z_max)
        x = pts[in_yz, 0]
        self.front_blocked = int(np.sum((x >= self.x_min) & (x <= self.x_max))) >= self.min_pts
        self.rear_blocked = int(np.sum((x <= -self.x_min) & (x >= -self.x_max))) >= self.min_pts
        # detect blind drop-off ahead when level/descending (skip while pitched nose-up climbing a hill,
        # since upward chassis pitch makes a flat hilltop ahead look below the LiDAR horizontal plane)
        climbing_uphill = self.pitch_deg < -4.0
        in_ground = (
            (pts[:, 0] >= self.crest_x_min) & (pts[:, 0] <= self.crest_x_max)
            & (np.abs(pts[:, 1]) <= self.crest_half_y)
            & (pts[:, 2] >= self.crest_z_min) & (pts[:, 2] <= self.crest_z_max)
        )
        if (not self.front_blocked) and (not climbing_uphill) and int(np.sum(in_ground)) < self.crest_min_pts:
            self._crest_missing += 1
        else:
            self._crest_missing = 0
        self.crest_caution = self._crest_missing >= self.crest_confirm_scans
        return self.front_blocked, self.rear_blocked

    def update_tilt(self, q_xyzw) -> Optional[float]:
        rot = quat_to_rot(q_xyzw)
        if rot is None:
            return None
        self.up_body = rot[2, :].copy()
        self.tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[2, 2])))))
        self.pitch_deg = -math.degrees(math.asin(max(-1.0, min(1.0, float(rot[2, 0])))))
        return self.tilt_deg

    def update_pose(self, x: float, y: float, q_xyzw, now_sec: float) -> Optional[float]:
        """Update 3D tilt, body uphill vector, and verified safe-breadcrumb trail from /odom/slam."""
        rot = quat_to_rot(q_xyzw)
        if rot is None:
            return None
        self.up_body = rot[2, :].copy()
        self.tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(rot[2, 2])))))
        self.pitch_deg = -math.degrees(math.asin(max(-1.0, min(1.0, float(rot[2, 0])))))
        self.retreat.update_pose(x, y, rot, self.tilt_deg, now_sec)
        return self.tilt_deg

    def update_health(self, healthy: bool, now_sec: float):
        self.slam_healthy = bool(healthy)
        self.last_health_t = float(now_sec)

    def hard_stop_reason(self, now_sec: float) -> str:
        """Return non-empty reason if all autonomous motion must halt immediately."""
        if self.last_health_t is None or (now_sec - self.last_health_t) > self.health_timeout:
            return 'SLAM health timed out'
        if not self.slam_healthy:
            return 'SLAM unhealthy'
        if self.last_lidar_t is None or (now_sec - self.last_lidar_t) > self.lidar_timeout:
            return 'LiDAR stream timed out'
        if self.lidar_blind:
            return 'LiDAR blind (too few valid returns)'
        if self.tilt_deg >= self.max_tilt_deg:
            return f'tilt {self.tilt_deg:.1f} deg >= {self.max_tilt_deg:.1f} deg'
        return ''

    def filter_cmd(self, vx: float, wz: float, now_sec: float) -> Tuple[float, float, bool, str]:
        """Gate autonomous (vx, wz); returns (out_vx, out_wz, stopped, reason)."""
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return 0.0, 0.0, True, 'non-finite velocity command'
        reason = self.hard_stop_reason(now_sec)
        # non-tilt hard stops (SLAM unhealthy / LiDAR stale / extreme >= 38 deg rollover) halt everything
        if reason and (not reason.startswith('tilt ') or self.tilt_deg >= 38.0):
            self.retreat.reset()
            return 0.0, 0.0, True, reason
        # trigger or continue safe-breadcrumb retreat when tilted into a restricted slope
        if self.retreat.active or ((vx != 0.0 or wz != 0.0) and self.retreat.maybe_start(self.tilt_deg, now_sec)):
            return self.retreat.compute_cmd(self.up_body, self.front_blocked, self.rear_blocked)
        if reason:
            # without breadcrumbs, still allow slow uphill motion (up_body[0]*vx > 0) to escape < 38 deg tilt
            uphill_rescue = (
                (float(self.up_body[0]) * vx) > 0.02 and abs(wz) <= 0.65
                and not (vx > 0.0 and self.front_blocked) and not (vx < 0.0 and self.rear_blocked)
            )
            if not uphill_rescue:
                return 0.0, 0.0, True, reason
        # directional bumper gating blocks driving into an obstacle while still allowing escape
        if self.front_blocked and vx > 0.0:
            return 0.0, wz, True, 'front bumper corridor blocked'
        if self.rear_blocked and vx < 0.0:
            return 0.0, wz, True, 'rear bumper corridor blocked'
        # directional downhill pitch guard locks both vx and wz (preventing tire-scrub gravity slide)
        # while still permitting straight uphill reversing so Nav2 BackUp can pull off the slope
        if self.pitch_deg >= self.max_downhill_pitch_deg and (vx > 0.0 or abs(wz) >= 0.05):
            return 0.0, 0.0, True, f'steep downhill pitch {self.pitch_deg:.1f} deg'
        if self.pitch_deg <= -self.max_downhill_pitch_deg and vx < 0.0:
            return 0.0, 0.0, True, f'steep reverse downhill pitch {self.pitch_deg:.1f} deg'
        # cap forward speed over blind crests so LiDAR sees down the far slope before wheels cross
        if self.crest_caution and vx > self.crest_max_vx:
            return self.crest_max_vx, wz, False, 'crest drop-off caution'
        return vx, wz, False, ''


def main(args=None):
    from ament_index_python.packages import get_package_share_directory
    import rclpy
    import yaml
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray

    class SafetyStopNode(Node):
        def __init__(self):
            super().__init__('safety_stop')
            # load config/safety_stop.yaml as the single source of default parameter values
            cfg_path = os.path.join(get_package_share_directory('rover_slam'), 'config', 'safety_stop.yaml')
            with open(cfg_path, 'r', encoding='utf-8') as fh:
                defaults = yaml.safe_load(fh)['safety_stop']['ros__parameters']
            for k, v in defaults.items():
                self.declare_parameter(k, v)
            p = lambda k: self.get_parameter(k).value
            filt_keys = [k for k in inspect.signature(SafetyStopFilter.__init__).parameters if k != 'self']
            self.lidar_frame = p('lidar_frame')
            self.base_frame = p('base_frame')
            self.filt = SafetyStopFilter(**{k: p(k) for k in filt_keys})
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.arm_mask = ArmMask(self.tf_buffer, p('arm_frames'), p('arm_mask_radius_m'), p('arm_tf_max_age_sec'))
            self._r_base_from_lidar: Optional[np.ndarray] = None  # static leveling rotation for tilted physical L2 mounts
            self.cmd_pub = self.create_publisher(Twist, p('cmd_out_topic'), 10)
            self.stop_pub = self.create_publisher(Bool, p('stop_topic'), 10)
            self.marker_pub = self.create_publisher(MarkerArray, p('marker_topic'), 10)
            self.create_subscription(Twist, p('cmd_in_topic'), self._on_cmd, 10)
            self.create_subscription(PointCloud2, p('cloud_topic'), self._on_cloud, qos_profile_sensor_data)
            self.create_subscription(
                Odometry, p('odom_topic'),
                lambda m: self.filt.update_pose(
                    m.pose.pose.position.x, m.pose.pose.position.y,
                    [m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w],
                    self._now(),
                ),
                10,
            )
            self.create_subscription(Bool, p('health_topic'), lambda m: self.filt.update_health(m.data, self._now()), 10)
            self.last_vx, self.last_wz, self.nav_active, self.last_reason = 0.0, 0.0, False, ''
            self._last_nav_t: Optional[float] = None  # last time Nav2 commanded non-zero motion
            self._last_cmd_moving = False
            self._goal_active = {}  # goal status topic -> True while one of its goals is running
            for topic in p('goal_status_topics'):
                self.create_subscription(
                    GoalStatusArray, topic, lambda m, t=topic: self._on_goal_status(t, m), qos_profile_action_status_default
                )
            self.create_timer(0.1, self._watchdog)

        def _on_goal_status(self, topic: str, msg: GoalStatusArray):
            running = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
            self._goal_active[topic] = any(s.status in running for s in msg.status_list)
            self._end_retreat_if_not_wanted()

        def _retreat_permitted(self) -> bool:
            age = None if self._last_nav_t is None else self._now() - self._last_nav_t
            return retreat_permitted(any(self._goal_active.values()), self._last_cmd_moving, age)

        def _end_retreat_if_not_wanted(self) -> bool:
            """Stop the rover if a retreat is running but the goal was cancelled or finished."""
            if not self.filt.retreat.active or self._retreat_permitted():
                return False
            self.filt.retreat.reset()
            self._publish_cmd(0.0, 0.0, True, 'retreat ended: no active goal')
            return True

        def _on_cmd(self, msg: Twist):
            now = self._now()
            self._last_cmd_moving = msg.linear.x != 0.0 or msg.angular.z != 0.0
            if self._last_cmd_moving:
                self._last_nav_t = now
            if self._end_retreat_if_not_wanted():
                return
            self._publish_cmd(*self.filt.filter_cmd(msg.linear.x, msg.angular.z, now))

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_cloud(self, msg: PointCloud2):
            if msg.header.frame_id:
                self.lidar_frame = msg.header.frame_id
            pts = self.arm_mask.apply(read_xyz_from_pointcloud2(msg), self.lidar_frame, msg.header.stamp)
            # cache static base_footprint -> lidar_link rotation once so tilted L2 mounts stay level
            if self._r_base_from_lidar is None and self.base_frame and self.lidar_frame != self.base_frame:
                try:
                    tf = self.tf_buffer.lookup_transform(self.base_frame, self.lidar_frame, Time())
                    q = tf.transform.rotation
                    self._r_base_from_lidar = quat_to_rot([q.x, q.y, q.z, q.w])
                except Exception:
                    pass
            if self._r_base_from_lidar is not None and pts.size > 0:
                pts = pts[np.all(np.isfinite(pts), axis=1)]
                if pts.size > 0:
                    pts = pts @ self._r_base_from_lidar.T
            self.filt.update_lidar(pts, self._now())

        def _publish_cmd(self, vx: float, wz: float, stopped: bool, reason: str):
            out = Twist()
            out.linear.x, out.angular.z = float(vx), float(wz)
            self.cmd_pub.publish(out)
            self.last_vx, self.last_wz, self.nav_active = vx, wz, (vx != 0.0) or (wz != 0.0)
            if stopped and reason != self.last_reason:
                self.get_logger().warn(f'safety_stop active: {reason}')
            elif reason and reason != self.last_reason:
                self.get_logger().info(f'safety_stop caution: {reason}')
            self.last_reason = reason

        def _publish_markers(self, hard_stop: bool):
            # publish translucent front/rear bumper boxes in lidar_link (green=clear, amber=hard stop, red=blocked)
            f = self.filt
            cx, cz = 0.5 * (f.x_min + f.x_max), 0.5 * (f.z_min + f.z_max)
            sx, sy, sz = f.x_max - f.x_min, 2.0 * f.half_y, f.z_max - f.z_min
            arr = MarkerArray()
            for mid, sign, blocked in ((0, 1.0, f.front_blocked), (1, -1.0, f.rear_blocked)):
                m = Marker()
                m.header.frame_id = self.lidar_frame
                m.ns, m.id, m.type, m.action = 'safety_corridors', mid, Marker.CUBE, Marker.ADD
                m.frame_locked = True
                m.pose.position.x, m.pose.position.z = sign * cx, cz
                m.pose.orientation.w = 1.0
                m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
                caution = (mid == 0) and f.crest_caution
                r, g, b, a = (
                    (1.0, 0.15, 0.15, 0.35) if blocked else
                    ((0.75, 0.20, 1.0, 0.35) if f.retreat.active else
                     ((1.0, 0.70, 0.10, 0.30) if hard_stop else
                      ((0.15, 0.75, 1.0, 0.30) if caution else (0.15, 0.90, 0.25, 0.22))))
                )
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
                arr.markers.append(m)
            self.marker_pub.publish(arr)

        def _watchdog(self):
            now = self._now()
            hard = self.filt.hard_stop_reason(now)
            self.stop_pub.publish(Bool(data=bool(hard) or self.filt.front_blocked or self.filt.rear_blocked))
            # while a goal is running (even if Nav2 paused on collision-ahead), trigger safe-breadcrumb
            # retreat immediately whenever tilt enters the restricted zone
            if self._retreat_permitted() and not self.filt.retreat.active and (not hard or hard.startswith('tilt ')):
                self.filt.retreat.maybe_start(self.filt.tilt_deg, now)
            self._publish_markers(bool(hard))
            # pump active safe-breadcrumb retreat at 10 Hz until back on safe ground or the goal ends
            if self._end_retreat_if_not_wanted():
                return
            if self.filt.retreat.active:
                self._publish_cmd(*self.filt.filter_cmd(self.last_vx, self.last_wz, now))
                return
            # if autonomous drive is moving and a hazard trips, clamp/zero velocity immediately
            if self.nav_active:
                vx, wz, stopped, reason = self.filt.filter_cmd(self.last_vx, self.last_wz, now)
                if stopped or self.filt.retreat.active:
                    self._publish_cmd(vx, wz, stopped, reason)

    rclpy.init(args=args)
    node = SafetyStopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
