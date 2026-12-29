"""Backend-agnostic 6-DoF SLAM odometry TF bridge and divergence watchdog."""

import math
from typing import Optional, Tuple

import numpy as np


def quat_to_rot(q) -> Optional[np.ndarray]:
    """Convert quaternion (x, y, z, w) to a 3x3 rotation matrix, or None if invalid."""
    arr = np.asarray(q, dtype=np.float64)
    if arr.shape != (4,) or not np.all(np.isfinite(arr)):
        return None
    norm = float(np.linalg.norm(arr))
    if norm < 1e-6:
        return None
    x, y, z, w = arr / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),       2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w),       2.0 * (y * z + x * w),       1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def rot_to_quat(rot: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to a unit quaternion (x, y, z, w)."""
    tr = float(rot[0, 0] + rot[1, 1] + rot[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (rot[2, 1] - rot[1, 2]) / s
        y = (rot[0, 2] - rot[2, 0]) / s
        z = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        w = (rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = (rot[0, 1] + rot[1, 0]) / s
        z = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        w = (rot[0, 2] - rot[2, 0]) / s
        x = (rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        w = (rot[1, 0] - rot[0, 1]) / s
        x = (rot[0, 2] + rot[2, 0]) / s
        y = (rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    return q / np.linalg.norm(q)


def compose_se3(t1: np.ndarray, r1: np.ndarray, t2: np.ndarray, r2: np.ndarray):
    return t1 + r1 @ t2, r1 @ r2


def invert_se3(t: np.ndarray, r: np.ndarray):
    return -(r.T @ t), r.T


def rotation_angle_rad(r1: np.ndarray, r2: np.ndarray) -> float:
    cos_val = (float(np.trace(r1.T @ r2)) - 1.0) * 0.5
    return math.acos(max(-1.0, min(1.0, cos_val)))


def sensor_to_base_pose(
    t_slam: np.ndarray,
    r_slam: np.ndarray,
    t_base_to_sensor: np.ndarray,
    r_base_to_sensor: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Convert sensor-origin SLAM pose to base pose: T_b2s * T_slam * inv(T_b2s)."""
    t_mid, r_mid = compose_se3(t_base_to_sensor, r_base_to_sensor, t_slam, r_slam)
    t_s2b, r_s2b = invert_se3(t_base_to_sensor, r_base_to_sensor)
    return compose_se3(t_mid, r_mid, t_s2b, r_s2b)


def sensor_to_base_twist(
    v_sensor: np.ndarray,
    w_sensor: np.ndarray,
    t_base_to_sensor: np.ndarray,
    r_base_to_sensor: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Transform body-frame twist from sensor_frame to base_frame."""
    w_base = r_base_to_sensor @ w_sensor
    v_base = (r_base_to_sensor @ v_sensor) - np.cross(w_base, t_base_to_sensor)
    return v_base, w_base


def rot_to_rotvec(rot: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to its axis-angle rotation vector (rad)."""
    cos_val = max(-1.0, min(1.0, (float(np.trace(rot)) - 1.0) * 0.5))
    theta = math.acos(cos_val)
    # skew-symmetric entries equal 2 * sin(theta) * axis
    skew = np.array([
        rot[2, 1] - rot[1, 2],
        rot[0, 2] - rot[2, 0],
        rot[1, 0] - rot[0, 1],
    ], dtype=np.float64)
    sin_t = math.sin(theta)
    if theta < 1e-4 or abs(sin_t) < 1e-6:
        # small-angle limit: theta / (2 * sin(theta)) -> 0.5
        return 0.5 * skew
    return (theta / (2.0 * sin_t)) * skew


class PoseTwistEstimator:
    """Estimate body-frame linear and angular velocity from consecutive 6-DoF poses."""

    def __init__(self, alpha: float = 0.5, max_dt_sec: float = 1.0):
        self.alpha = max(0.05, min(1.0, float(alpha)))  # exponential moving average blend weight for new velocity samples (1.0 = unsmoothed)
        self.max_dt_sec = float(max_dt_sec)  # reset velocity to zero if gap between scans exceeds this (s)
        self.prev_t: Optional[np.ndarray] = None  # previous base position [x, y, z] in odom frame
        self.prev_r: Optional[np.ndarray] = None  # previous 3x3 odom -> base rotation matrix
        self.prev_sec: Optional[float] = None  # timestamp (s) of previous pose
        self.v = np.zeros(3, dtype=np.float64)  # smoothed body-frame linear velocity [vx, vy, vz] (m/s)
        self.w = np.zeros(3, dtype=np.float64)  # smoothed body-frame angular velocity [wx, wy, wz] (rad/s)

    def update(self, t: np.ndarray, r: np.ndarray, stamp_sec: float) -> Tuple[np.ndarray, np.ndarray]:
        if self.prev_sec is None or self.prev_t is None or self.prev_r is None:
            self.prev_t, self.prev_r, self.prev_sec = t.copy(), r.copy(), float(stamp_sec)
            return self.v.copy(), self.w.copy()
        dt = float(stamp_sec) - self.prev_sec
        if dt <= 1e-3 or dt > self.max_dt_sec:
            # reject duplicate/backwards stamps or long dropouts instead of dividing into spikes
            self.prev_t, self.prev_r, self.prev_sec = t.copy(), r.copy(), float(stamp_sec)
            self.v[:] = 0.0
            self.w[:] = 0.0
            return self.v.copy(), self.w.copy()
        # rotate world displacement into rover body frame (+X forward) for nav_msgs/Odometry twist
        v_raw = (r.T @ (t - self.prev_t)) / dt
        # body-frame relative rotation from prev_r to r converted to axis-angle rate
        w_raw = rot_to_rotvec(self.prev_r.T @ r) / dt
        a = self.alpha
        self.v = a * v_raw + (1.0 - a) * self.v
        self.w = a * w_raw + (1.0 - a) * self.w
        self.prev_t, self.prev_r, self.prev_sec = t.copy(), r.copy(), float(stamp_sec)
        return self.v.copy(), self.w.copy()


class SlamPoseGuard:
    """Rejects non-finite poses, steps the rover could not have driven, and stale streams.

    The allowed step grows with the time since the last accepted pose, so a pose that comes back
    after a SLAM gap is judged by how far the rover could have moved, not by a fixed distance.
    """

    def __init__(
        self, max_jump_m: float = 0.5, max_jump_rad: float = 1.0, timeout_sec: float = 1.0,
        max_speed_mps: float = 3.0, max_yaw_rate_rps: float = 3.0, recovery_poses: int = 5,
    ):
        self.max_jump_m = float(max_jump_m)  # SLAM correction allowed on top of the driven distance (m)
        self.max_jump_rad = float(max_jump_rad)  # same for rotation (rad)
        self.timeout_sec = float(timeout_sec)
        self.max_speed_mps = float(max_speed_mps)
        self.max_yaw_rate_rps = float(max_yaw_rate_rps)
        self.recovery_poses = max(1, int(recovery_poses))  # agreeing poses needed after a gap
        self._recovery: Optional[Tuple[np.ndarray, np.ndarray, float]] = None  # last pose seen while recovering
        self._recovery_count = 0
        self.last_t: Optional[np.ndarray] = None
        self.last_r: Optional[np.ndarray] = None
        self.last_rx_sec: Optional[float] = None

    def _step_error(self, t0: np.ndarray, r0: np.ndarray, t: np.ndarray, r: np.ndarray, dt_sec: float) -> str:
        """Return why the step (t0, r0) -> (t, r) is not drivable in dt_sec, or '' if it is."""
        dt_sec = max(0.0, dt_sec)
        d_m, lim_m = float(np.linalg.norm(t - t0)), self.max_jump_m + self.max_speed_mps * dt_sec
        if d_m > lim_m:
            return f'translation jump {d_m:.2f} m > {lim_m:.2f} m in {dt_sec:.2f} s'
        d_rad, lim_rad = rotation_angle_rad(r0, r), self.max_jump_rad + self.max_yaw_rate_rps * dt_sec
        if d_rad > lim_rad:
            return f'rotation jump {d_rad:.2f} rad > {lim_rad:.2f} rad in {dt_sec:.2f} s'
        return ''

    def validate(self, t: np.ndarray, r: Optional[np.ndarray], now_sec: float) -> Tuple[bool, str]:
        if r is None or not np.all(np.isfinite(t)) or not np.all(np.isfinite(r)):
            self._recovery, self._recovery_count = None, 0
            return False, 'non-finite pose or invalid quaternion'
        if self.last_t is not None and self.last_r is not None:
            error = self._step_error(self.last_t, self.last_r, t, r, now_sec - self.last_rx_sec)
            if error:
                self._recovery, self._recovery_count = None, 0
                return False, error
            if self.is_stale(now_sec):
                # after a gap one plausible pose is not enough: wait for a few that agree with each other
                prev = self._recovery
                agrees = prev is not None and not self._step_error(prev[0], prev[1], t, r, now_sec - prev[2])
                self._recovery_count = self._recovery_count + 1 if agrees else 1
                self._recovery = (t.copy(), r.copy(), float(now_sec))
                if self._recovery_count < self.recovery_poses:
                    return False, f'recovering after SLAM gap ({self._recovery_count}/{self.recovery_poses})'
        self._recovery, self._recovery_count = None, 0
        self.last_t = t.copy()
        self.last_r = r.copy()
        self.last_rx_sec = float(now_sec)
        return True, 'ok'

    def is_stale(self, now_sec: float) -> bool:
        if self.last_rx_sec is None:
            return True
        return (now_sec - self.last_rx_sec) > self.timeout_sec


def main(args=None):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.time import Time
    from std_msgs.msg import Bool
    from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener

    class SlamOdomBridge(Node):
        def __init__(self):
            super().__init__('slam_odom_bridge')
            self.declare_parameter('input_topic', '/slam/odometry')
            self.declare_parameter('output_topic', '/odom/slam')
            self.declare_parameter('health_topic', '/slam/health')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('base_frame', 'base_footprint')
            self.declare_parameter('sensor_frame', 'lidar_imu_link')
            self.declare_parameter('publish_slam_origin_tf', True)
            self.declare_parameter('max_jump_m', 0.5)
            self.declare_parameter('max_jump_rad', 1.0)
            self.declare_parameter('max_speed_mps', 3.0)
            self.declare_parameter('max_yaw_rate_rps', 3.0)
            self.declare_parameter('recovery_poses', 5)
            self.declare_parameter('timeout_sec', 1.0)

            self.odom_frame = self.get_parameter('odom_frame').value
            self.base_frame = self.get_parameter('base_frame').value
            self.sensor_frame = self.get_parameter('sensor_frame').value
            self.publish_origin_tf = bool(self.get_parameter('publish_slam_origin_tf').value)

            self.guard = SlamPoseGuard(
                max_jump_m=self.get_parameter('max_jump_m').value,
                max_jump_rad=self.get_parameter('max_jump_rad').value,
                max_speed_mps=self.get_parameter('max_speed_mps').value,
                max_yaw_rate_rps=self.get_parameter('max_yaw_rate_rps').value,
                recovery_poses=self.get_parameter('recovery_poses').value,
                timeout_sec=self.get_parameter('timeout_sec').value,
            )
            self.twist_est = PoseTwistEstimator()

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_broadcaster = StaticTransformBroadcaster(self)

            self.extrinsic: Optional[Tuple[np.ndarray, np.ndarray]] = None
            if not self.sensor_frame or self.sensor_frame == self.base_frame:
                self.extrinsic = (np.zeros(3), np.eye(3))
            self.origin_tf_sent = False
            self.last_healthy: Optional[bool] = None

            self.odom_pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, 10)
            self.health_pub = self.create_publisher(Bool, self.get_parameter('health_topic').value, 10)
            self.create_subscription(Odometry, self.get_parameter('input_topic').value, self._on_slam_odom, 10)
            self.create_timer(0.2, self._check_health)

        def _now_sec(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _set_health(self, ok: bool, reason: str = ''):
            msg = Bool()
            msg.data = ok
            self.health_pub.publish(msg)
            if self.last_healthy is not ok:
                if ok:
                    self.get_logger().info('SLAM odometry bridge healthy')
                else:
                    self.get_logger().warn(f'SLAM odometry unhealthy: {reason}')
                self.last_healthy = ok

        def _ensure_extrinsic(self) -> bool:
            if self.extrinsic is not None:
                return True
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, self.sensor_frame, Time())
            except Exception as exc:
                self.get_logger().warn(
                    f'waiting for static TF {self.base_frame} -> {self.sensor_frame}: {exc}',
                    throttle_duration_sec=2.0,
                )
                return False
            tr = tf.transform.translation
            q = tf.transform.rotation
            rot = quat_to_rot([q.x, q.y, q.z, q.w])
            if rot is None:
                return False
            self.extrinsic = (np.array([tr.x, tr.y, tr.z], dtype=np.float64), rot)
            self.get_logger().info(
                f'cached extrinsic {self.base_frame} -> {self.sensor_frame}: '
                f't=({tr.x:.3f}, {tr.y:.3f}, {tr.z:.3f})'
            )
            return True

        def _maybe_publish_origin_tf(self, slam_frame: str, stamp):
            if not self.publish_origin_tf or self.origin_tf_sent:
                return
            if not slam_frame or slam_frame == self.odom_frame or self.extrinsic is None:
                self.origin_tf_sent = True
                return
            t_b2s, r_b2s = self.extrinsic
            q_b2s = rot_to_quat(r_b2s)
            st = TransformStamped()
            st.header.stamp = stamp
            st.header.frame_id = self.odom_frame
            st.child_frame_id = slam_frame
            st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = t_b2s.tolist()
            st.transform.rotation.x, st.transform.rotation.y, st.transform.rotation.z, st.transform.rotation.w = q_b2s.tolist()
            self.static_broadcaster.sendTransform(st)
            self.origin_tf_sent = True

        def _on_slam_odom(self, msg: Odometry):
            if not self._ensure_extrinsic():
                return
            t_b2s, r_b2s = self.extrinsic
            self._maybe_publish_origin_tf(msg.header.frame_id, msg.header.stamp)

            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            t_slam = np.array([p.x, p.y, p.z], dtype=np.float64)
            r_slam = quat_to_rot([q.x, q.y, q.z, q.w])

            if r_slam is None or not np.all(np.isfinite(t_slam)):
                self._set_health(False, 'non-finite incoming SLAM pose')
                return

            t_base, r_base = sensor_to_base_pose(t_slam, r_slam, t_b2s, r_b2s)
            ok, reason = self.guard.validate(t_base, r_base, self._now_sec())
            if not ok:
                self._set_health(False, reason)
                return

            q_base = rot_to_quat(r_base)
            # broadcast 6-DoF odom -> base_footprint transform
            tf_msg = TransformStamped()
            tf_msg.header.stamp = msg.header.stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x, tf_msg.transform.translation.y, tf_msg.transform.translation.z = t_base.tolist()
            tf_msg.transform.rotation.x, tf_msg.transform.rotation.y, tf_msg.transform.rotation.z, tf_msg.transform.rotation.w = q_base.tolist()
            self.tf_broadcaster.sendTransform(tf_msg)

            # republish normalized odometry in odom -> base_frame (fall back to pose-differenced twist
            # when SLAM leaves twist zeroed out, e.g. FAST-LIO2, so Nav2 velocity regulation works)
            stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            v_est, w_est = self.twist_est.update(t_base, r_base, stamp_sec if stamp_sec > 0.0 else self._now_sec())
            v_s = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z], dtype=np.float64)
            w_s = np.array([msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z], dtype=np.float64)
            has_twist = (
                np.all(np.isfinite(v_s)) and np.all(np.isfinite(w_s))
                and (float(np.linalg.norm(v_s)) > 1e-6 or float(np.linalg.norm(w_s)) > 1e-6)
            )
            if has_twist:
                v_base, w_base = sensor_to_base_twist(v_s, w_s, t_b2s, r_b2s)
            else:
                v_base, w_base = v_est, w_est

            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.odom_frame
            out.child_frame_id = self.base_frame
            out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = t_base.tolist()
            out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z, out.pose.pose.orientation.w = q_base.tolist()
            out.pose.covariance = msg.pose.covariance
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = v_base.tolist()
            out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = w_base.tolist()
            out.twist.covariance = msg.twist.covariance
            self.odom_pub.publish(out)
            self._set_health(True)

        def _check_health(self):
            now = self._now_sec()
            if now <= 0.0:
                return
            if self.guard.is_stale(now):
                self._set_health(False, f'no valid SLAM odometry for > {self.guard.timeout_sec:.1f} s')

    rclpy.init(args=args)
    node = SlamOdomBridge()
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
