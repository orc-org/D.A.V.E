"""Publish global map -> odom TF by aligning 6-DoF SLAM odometry to WGS-84 /gps/fix ENU."""

from collections import deque
import inspect
import math
import os
from typing import Optional, Tuple

import numpy as np

WGS84_A = 6378137.0
WGS84_E2 = 0.0066943799901413165


def _wrap_pi(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def wgs84_to_enu(lat_deg: float, lon_deg: float, lat0_deg: float, lon0_deg: float) -> Tuple[float, float]:
    """Convert WGS-84 (lat, lon) in degrees to local tangent-plane (east_m, north_m) from datum."""
    lat0 = math.radians(lat0_deg)
    sin_lat = math.sin(lat0)
    denom_sq = 1.0 - WGS84_E2 * sin_lat * sin_lat
    r_n = WGS84_A / math.sqrt(denom_sq)
    r_m = WGS84_A * (1.0 - WGS84_E2) / (denom_sq ** 1.5)
    north_m = math.radians(lat_deg - lat0_deg) * r_m
    east_m = math.radians(lon_deg - lon0_deg) * r_n * max(math.cos(lat0), 1e-6)
    return float(east_m), float(north_m)


class GnssMapAligner:
    """Maintains a smooth 2D (tx, ty, yaw) map -> odom transform anchored to a WGS-84 ENU datum.

    Heading is a least-squares fit between the last heading_window_m of SLAM track and the GPS track.
    It is used once the track is long enough for the GPS noise (see _fit_heading), so the rover
    has to drive a few metres before the map frame points the right way.
    """

    def __init__(
        self,
        use_fixed_datum: bool, datum_latitude: float, datum_longitude: float,
        initial_yaw_deg: float, pos_alpha: float, yaw_alpha: float,
        min_baseline_m: float, max_gps_std_m: float,
        track_spacing_m: float = 1.0, heading_window_m: float = 60.0, max_heading_std_deg: float = 10.0,
        default_gps_std_m: float = 2.5, misfit_base_m: float = 1.0, misfit_per_gps_std: float = 4.0,
        new_track_min_m: float = 15.0,
    ):
        self.datum: Optional[Tuple[float, float]] = (float(datum_latitude), float(datum_longitude)) if use_fixed_datum else None
        self.tx = self.ty = 0.0  # map -> odom translation (m, East/North)
        self.yaw = _wrap_pi(math.radians(float(initial_yaw_deg)))  # map -> odom yaw (rad)
        self.pos_alpha, self.yaw_alpha = max(0.01, min(1.0, float(pos_alpha))), max(0.01, min(1.0, float(yaw_alpha)))
        self.min_baseline, self.max_gps_std = max(0.5, float(min_baseline_m)), max(0.1, float(max_gps_std_m))
        self.aligned = False
        self.heading_locked = False  # True once yaw comes from driven track instead of initial_yaw_deg
        self.track_spacing = max(0.1, float(track_spacing_m))
        self.max_heading_std = math.radians(float(max_heading_std_deg))
        self.default_gps_std = max(0.01, float(default_gps_std_m))  # assumed when a fix carries no covariance (m)
        # a point further than misfit_base + misfit_per_std * GPS std from the fit does not belong to the track
        self.misfit_base, self.misfit_per_std = max(0.0, float(misfit_base_m)), max(0.0, float(misfit_per_gps_std))
        # rows of (odom x, odom y, east, north, gps std)
        self._track: deque = deque(maxlen=max(3, int(round(float(heading_window_m) / self.track_spacing))))
        self._misfits: deque = deque(maxlen=self._track.maxlen)  # latest points in a row that do not fit the track
        # misfits needed before they replace the track; capped at the window so SLAM jumps always recover
        self.new_track_points = min(self._track.maxlen, max(2, int(round(float(new_track_min_m) / self.track_spacing))))

    def _fit_heading(self, rows):
        """Fit ENU = R(yaw) * odom + t. Returns (yaw, largest residual, tolerance, predict) or None.

        None means the track is too short for the GPS noise. predict(row) is how far a point is from the fit.
        """
        if len(rows) < 2:
            return None
        a = np.array(rows)
        odom_c, enu_c = a[:, :2].mean(axis=0), a[:, 2:4].mean(axis=0)
        odom, enu = a[:, :2] - odom_c, a[:, 2:4] - enu_c
        spread = math.sqrt(float((odom ** 2).sum(axis=1).mean()))  # RMS distance from the track centre (m)
        if float(np.ptp(odom, axis=0).max()) < self.min_baseline:
            return None
        # GPS error drifts slowly, so more points do not average it out: only a longer track helps
        gps_std = math.sqrt(float((a[:, 4] ** 2).mean()))
        if gps_std > self.max_heading_std * math.sqrt(2.0) * spread:
            return None
        yaw = math.atan2(
            float((odom[:, 0] * enu[:, 1] - odom[:, 1] * enu[:, 0]).sum()), float((odom * enu).sum())
        )
        rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])

        def predict(row) -> float:
            return float(np.linalg.norm(np.array(row[2:4]) - enu_c - rot @ (np.array(row[:2]) - odom_c)))

        tolerance = self.misfit_base + self.misfit_per_std * gps_std
        return yaw, float(np.linalg.norm(enu - odom @ rot.T, axis=1).max()), tolerance, predict

    def _update_heading(self, ox: float, oy: float, east: float, north: float, std_m: float):
        """Take a track point every track_spacing_m and refit yaw once the track supports it."""
        last = self._misfits[-1] if self._misfits else self._track[-1] if self._track else None
        if last is not None and math.hypot(ox - last[0], oy - last[1]) < self.track_spacing:
            return
        row = (ox, oy, east, north, std_m)
        fit = self._fit_heading(self._track)
        gain = self.yaw_alpha if self.heading_locked else 1.0
        if fit is None or fit[3](row) <= fit[2]:
            self._track.append(row)
            self._misfits.clear()
        else:
            # GPS multipath, or SLAM re-localised: keep the good track and collect the points that do not fit
            # it. They only take over once they make a usable track of their own, so no fit spans the jump
            self._misfits.append(row)
            fit = self._fit_heading(self._misfits) if len(self._misfits) >= self.new_track_points else None
            if fit is None:
                return
            if fit[1] > fit[2]:
                self._misfits.popleft()
                return
            self._track = deque(self._misfits, maxlen=self._track.maxlen)
            self._misfits.clear()
            gain = 1.0
        fit = self._fit_heading(self._track)
        while fit is not None and fit[1] > fit[2]:  # bad fixes from before the track was long enough to judge them
            self._track.popleft()
            fit = self._fit_heading(self._track)
        if fit is None:
            return
        self.yaw = _wrap_pi(self.yaw + gain * _wrap_pi(fit[0] - self.yaw))
        self.heading_locked = True

    def update(
        self, lat_deg: float, lon_deg: float, status: int,
        odom_xy: Tuple[float, float], gps_std_m: Optional[float] = None,
    ) -> bool:
        """Ingest one GNSS fix + matched odom (x, y); returns True if map -> odom updated."""
        if status < 0 or not (math.isfinite(lat_deg) and math.isfinite(lon_deg)):
            return False
        if gps_std_m is not None and (not math.isfinite(gps_std_m) or gps_std_m > self.max_gps_std):
            return False
        ox, oy = float(odom_xy[0]), float(odom_xy[1])
        if not (math.isfinite(ox) and math.isfinite(oy)):
            return False

        if self.datum is None:
            self.datum = (float(lat_deg), float(lon_deg))
        east, north = wgs84_to_enu(lat_deg, lon_deg, self.datum[0], self.datum[1])

        # where the current transform puts the rover, before the heading changes
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        map_x, map_y = self.tx + c * ox - s * oy, self.ty + s * ox + c * oy
        was_locked = self.heading_locked
        self._update_heading(ox, oy, east, north, self.default_gps_std if gps_std_m is None else float(gps_std_m))

        if self.aligned and not self.heading_locked:
            return True  # following GPS with an unknown heading would slide the map under everything drawn in it

        # pull the rover's map position towards the fix, then solve the translation for the new heading.
        # Doing it in this order turns the map about the rover, so a heading change cannot move the rover
        gain = self.pos_alpha if self.aligned and was_locked else 1.0  # first fix and heading lock: go straight there
        map_x += gain * (east - map_x)
        map_y += gain * (north - map_y)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.tx, self.ty = map_x - (c * ox - s * oy), map_y - (s * ox + c * oy)
        self.aligned = True
        return True


def main(args=None):
    from ament_index_python.packages import get_package_share_directory
    import rclpy
    import yaml
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from tf2_ros import TransformBroadcaster

    class GnssMapAlignNode(Node):
        def __init__(self):
            super().__init__('gnss_map_align')
            # load config/gnss_map_align.yaml as the single source of default parameter values
            cfg_path = os.path.join(get_package_share_directory('rover_slam'), 'config', 'gnss_map_align.yaml')
            with open(cfg_path, 'r', encoding='utf-8') as fh:
                defaults = yaml.safe_load(fh)['gnss_map_align']['ros__parameters']
            for k, v in defaults.items():
                self.declare_parameter(k, v)
            p = lambda k: self.get_parameter(k).value
            keys = [k for k in inspect.signature(GnssMapAligner.__init__).parameters if k != 'self']
            self.aligner = GnssMapAligner(**{k: p(k) for k in keys})
            self.map_frame, self.odom_frame = p('map_frame'), p('odom_frame')
            self.heading_logged = False
            self.latest_odom_xy: Optional[Tuple[float, float]] = None
            self.datum_published = False
            self.tf_pub = TransformBroadcaster(self)
            datum_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.datum_pub = self.create_publisher(NavSatFix, p('datum_topic'), datum_qos)
            self.create_subscription(Odometry, p('odom_topic'), lambda m: setattr(self, 'latest_odom_xy', (float(m.pose.pose.position.x), float(m.pose.pose.position.y))), 10)
            self.create_subscription(NavSatFix, p('gps_topic'), self._on_gps, 10)
            self.create_timer(1.0 / max(1.0, float(p('publish_rate_hz'))), self._publish_tf)

        def _on_gps(self, msg: NavSatFix):
            if self.latest_odom_xy is None:
                return
            std_m = None
            if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
                std_m = math.sqrt(max(0.0, float(msg.position_covariance[0]), float(msg.position_covariance[4])))
            updated = self.aligner.update(msg.latitude, msg.longitude, int(msg.status.status), self.latest_odom_xy, std_m)
            if self.aligner.heading_locked and not self.heading_logged:
                self.heading_logged = True
                self.get_logger().info(f'map heading locked from GPS track: odom is {math.degrees(self.aligner.yaw):.1f} deg from east')
            if updated and not self.aligner.heading_locked:
                self.get_logger().warn(
                    'map heading not known yet: drive a longer, straighter track before sending GPS goals',
                    throttle_duration_sec=30.0,
                )
            if updated and not self.datum_published and self.aligner.datum is not None:
                d = NavSatFix()
                d.header.stamp, d.header.frame_id = msg.header.stamp, self.map_frame
                d.status.status = NavSatStatus.STATUS_FIX
                d.latitude, d.longitude, d.altitude = self.aligner.datum[0], self.aligner.datum[1], float(msg.altitude)
                self.datum_pub.publish(d)
                self.datum_published = True
                self.get_logger().info(f'locked map datum at ({d.latitude:.6f}, {d.longitude:.6f})')

        def _publish_tf(self):
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = self.get_clock().now().to_msg(), self.map_frame, self.odom_frame
            tf.transform.translation.x, tf.transform.translation.y = self.aligner.tx, self.aligner.ty
            half = 0.5 * self.aligner.yaw
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(half), math.cos(half)
            self.tf_pub.sendTransform(tf)

    rclpy.init(args=args)
    node = GnssMapAlignNode()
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
