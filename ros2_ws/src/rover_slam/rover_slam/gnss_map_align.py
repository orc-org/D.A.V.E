"""Publish global map -> odom TF by aligning 6-DoF SLAM odometry to WGS-84 /gps/fix ENU."""

import inspect
import math
import os
from typing import Optional, Tuple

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
    """Maintains a smooth 2D (tx, ty, yaw) map -> odom transform anchored to a WGS-84 ENU datum."""

    def __init__(
        self,
        use_fixed_datum: bool, datum_latitude: float, datum_longitude: float,
        initial_yaw_deg: float, pos_alpha: float, yaw_alpha: float,
        min_baseline_m: float, max_gps_std_m: float,
    ):
        self.datum: Optional[Tuple[float, float]] = (float(datum_latitude), float(datum_longitude)) if use_fixed_datum else None
        self.tx = self.ty = 0.0  # map -> odom translation (m, East/North)
        self.yaw = _wrap_pi(math.radians(float(initial_yaw_deg)))  # map -> odom yaw (rad)
        self.pos_alpha, self.yaw_alpha = max(0.01, min(1.0, float(pos_alpha))), max(0.01, min(1.0, float(yaw_alpha)))
        self.min_baseline, self.max_gps_std = max(0.5, float(min_baseline_m)), max(0.1, float(max_gps_std_m))
        self.aligned = False
        self._anchor_enu: Optional[Tuple[float, float]] = None
        self._anchor_odom: Optional[Tuple[float, float]] = None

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

        # estimate map -> odom heading once the rover has driven at least min_baseline_m
        if self._anchor_enu is None:
            self._anchor_enu, self._anchor_odom = (east, north), (ox, oy)
        else:
            de, dn = east - self._anchor_enu[0], north - self._anchor_enu[1]
            dox, doy = ox - self._anchor_odom[0], oy - self._anchor_odom[1]
            if math.hypot(de, dn) >= self.min_baseline and math.hypot(dox, doy) >= self.min_baseline:
                meas_yaw = _wrap_pi(math.atan2(dn, de) - math.atan2(doy, dox))
                self.yaw = _wrap_pi(self.yaw + self.yaw_alpha * _wrap_pi(meas_yaw - self.yaw))
                self._anchor_enu, self._anchor_odom = (east, north), (ox, oy)

        # solve T_map_odom so T_map_odom * odom_xy == (east, north)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        target_tx = east - (c * ox - s * oy)
        target_ty = north - (s * ox + c * oy)
        if not self.aligned:
            self.tx, self.ty, self.aligned = target_tx, target_ty, True
        else:
            self.tx += self.pos_alpha * (target_tx - self.tx)
            self.ty += self.pos_alpha * (target_ty - self.ty)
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
            if self.aligner.update(msg.latitude, msg.longitude, int(msg.status.status), self.latest_odom_xy, std_m) and not self.datum_published and self.aligner.datum is not None:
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
