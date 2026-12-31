"""Leaves the rover's own arm out of a LiDAR scan, using the arm pose from TF."""

from typing import Optional, Sequence

import numpy as np


def drop_points_near_chain(pts: np.ndarray, joints: np.ndarray, radius_m: float) -> np.ndarray:
    """Return finite points further than radius_m from the line through joints (Mx3, same frame as pts)."""
    finite_pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(finite_pts) == 0:
        return finite_pts
    near = np.zeros(len(finite_pts), dtype=bool)
    for joint_a, joint_b in zip(joints[:-1], joints[1:]):
        segment = joint_b - joint_a
        proj = np.clip((finite_pts - joint_a) @ segment / max(float(segment @ segment), 1e-12), 0.0, 1.0)
        near |= np.sum((finite_pts - joint_a - proj[:, None] * segment) ** 2, axis=1) <= radius_m ** 2
    return finite_pts[~near]


class ArmMask:
    """Looks up where the arm is and drops the points on it.

    Without a recent arm pose nothing is dropped. An arm nobody can locate then stops the rover, as any
    other object in front of it would, and a rover without an arm works as before.
    """

    def __init__(self, tf_buffer, frames: Sequence[str], radius_m: float, max_age_sec: float):
        self.tf_buffer, self.frames = tf_buffer, list(frames)  # arm links from the shoulder to the claw
        self.radius_m, self.max_age_sec = float(radius_m), float(max_age_sec)

    def _joints(self, cloud_frame: str, stamp_sec: float) -> Optional[np.ndarray]:
        from rclpy.time import Time
        joints = []
        for frame in self.frames:
            try:
                tf = self.tf_buffer.lookup_transform(cloud_frame, frame, Time())
            except Exception:
                return None  # no arm on this rover, or its pose is not known yet
            if abs(stamp_sec - (tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9)) > self.max_age_sec:
                return None
            joints.append([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z])
        return np.array(joints)

    def apply(self, pts: np.ndarray, cloud_frame: str, stamp) -> np.ndarray:
        if self.radius_m <= 0.0 or len(self.frames) < 2 or len(pts) == 0:
            return pts
        joints = self._joints(cloud_frame, stamp.sec + stamp.nanosec * 1e-9)
        return pts if joints is None else drop_points_near_chain(pts, joints, self.radius_m)
