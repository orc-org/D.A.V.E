"""Independent bumper-corridor, tilt, and SLAM-health safety watchdog for autonomous drive."""

import inspect
import math
import os
from typing import Optional, Tuple

import numpy as np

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
        tilt, pitch = tilt_and_pitch_deg_from_quat(q_xyzw)
        if tilt is not None:
            self.tilt_deg = tilt
            self.pitch_deg = pitch
        return tilt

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
        if reason:
            # allow pure straight uphill reversing if nose-down momentum briefly pushed past max_tilt_deg
            uphill_rescue = (
                reason.startswith('tilt ') and self.tilt_deg < 38.0
                and self.pitch_deg >= self.max_downhill_pitch_deg
                and vx < 0.0 and abs(wz) < 0.05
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
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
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
            self._r_base_from_lidar: Optional[np.ndarray] = None  # static leveling rotation for tilted physical L2 mounts
            self.cmd_pub = self.create_publisher(Twist, p('cmd_out_topic'), 10)
            self.stop_pub = self.create_publisher(Bool, p('stop_topic'), 10)
            self.marker_pub = self.create_publisher(MarkerArray, p('marker_topic'), 10)
            self.create_subscription(Twist, p('cmd_in_topic'), lambda m: self._publish_cmd(*self.filt.filter_cmd(m.linear.x, m.angular.z, self._now())), 10)
            self.create_subscription(PointCloud2, p('cloud_topic'), self._on_cloud, qos_profile_sensor_data)
            self.create_subscription(Odometry, p('odom_topic'), lambda m: self.filt.update_tilt([m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w]), 10)
            self.create_subscription(Bool, p('health_topic'), lambda m: self.filt.update_health(m.data, self._now()), 10)
            self.last_vx, self.last_wz, self.nav_active, self.last_reason = 0.0, 0.0, False, ''
            self.create_timer(0.1, self._watchdog)

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_cloud(self, msg: PointCloud2):
            if msg.header.frame_id:
                self.lidar_frame = msg.header.frame_id
            pts = read_xyz_from_pointcloud2(msg)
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
                    ((1.0, 0.70, 0.10, 0.30) if hard_stop else
                     ((0.15, 0.75, 1.0, 0.30) if caution else (0.15, 0.90, 0.25, 0.22)))
                )
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
                arr.markers.append(m)
            self.marker_pub.publish(arr)

        def _watchdog(self):
            now = self._now()
            hard = self.filt.hard_stop_reason(now)
            self.stop_pub.publish(Bool(data=bool(hard) or self.filt.front_blocked or self.filt.rear_blocked))
            self._publish_markers(bool(hard))
            # if autonomous drive is moving and a hazard trips, clamp/zero velocity immediately
            if self.nav_active:
                vx, wz, stopped, reason = self.filt.filter_cmd(self.last_vx, self.last_wz, now)
                if stopped:
                    self._publish_cmd(vx, wz, True, reason)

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
