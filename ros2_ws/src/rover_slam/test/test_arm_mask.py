"""The rover's own arm must not count as an obstacle, everything else still has to."""

import inspect
import os

import numpy as np
import pytest
import yaml

pytest.importorskip('rclpy')
from builtin_interfaces.msg import Time as TimeMsg  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rover_slam.arm_mask import ArmMask, drop_points_near_chain  # noqa: E402
from rover_slam.safety_stop import SafetyStopFilter  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'safety_stop.yaml')
with open(CONFIG, encoding='utf-8') as fh:
    PARAMS = yaml.safe_load(fh)['safety_stop']['ros__parameters']
FRAMES, RADIUS, MAX_AGE = PARAMS['arm_frames'], PARAMS['arm_mask_radius_m'], PARAMS['arm_tf_max_age_sec']
# stowed arm (-80 / 125 deg) in lidar_link: shoulder, elbow, wrist, claw
STOWED = np.array([[0.35, 0.0, -0.18], [0.43, 0.0, 0.26], [0.71, 0.0, -0.02], [0.81, 0.0, -0.12]])


class FakeTf:
    def __init__(self, joints, stamp_sec):
        self.joints, self.stamp_sec = dict(zip(FRAMES, joints)), stamp_sec

    def lookup_transform(self, _target, frame, _time):
        if frame not in self.joints:
            raise LookupError(frame)
        tf = TransformStamped()
        tf.header.stamp.sec = self.stamp_sec
        t = tf.transform.translation
        t.x, t.y, t.z = map(float, self.joints[frame])
        return tf


def arm_points(joints):
    """Points on the surface of a 7 cm thick arm with an open 14 cm claw."""
    along = np.vstack([a + (b - a) * np.linspace(0, 1, 40)[:, None] for a, b in zip(joints, joints[1:])])
    claw = joints[-1] + np.array([[x, y, 0.0] for x in (-0.05, 0.0, 0.015) for y in (-0.067, 0.067)])
    return np.vstack([along + [0, 0.035, 0], along - [0, 0.035, 0], along + [0, 0, 0.035], claw])


def front_blocked(pts, tf, now=10):
    filt = SafetyStopFilter(**{k: PARAMS[k] for k in inspect.signature(SafetyStopFilter).parameters})
    ground = np.array([[x, y, -0.55] for x in np.linspace(-4, 4, 60) for y in np.linspace(-3, 3, 30)])
    pts = np.vstack([ground, pts])
    mask = ArmMask(tf, FRAMES, RADIUS, MAX_AGE)
    return filt.update_lidar(mask.apply(pts, 'lidar_link', TimeMsg(sec=now)), 0.0)[0]


def test_own_arm_does_not_block_the_rover():
    arm = arm_points(STOWED)
    assert front_blocked(arm, FakeTf([], 10))  # this is why the rover never drove with the arm on
    assert not front_blocked(arm, FakeTf(STOWED, 10))


@pytest.mark.parametrize('y', [-0.30, 0.0, 0.30])
def test_post_next_to_or_behind_the_arm_still_blocks(y):
    post = np.array([[0.98, y, z] for z in np.linspace(-0.35, 0.45, 25)])
    assert front_blocked(np.vstack([arm_points(STOWED), post]), FakeTf(STOWED, 10))


def test_arm_with_an_old_or_unknown_pose_blocks():
    arm = arm_points(STOWED)
    assert front_blocked(arm, FakeTf(STOWED, 9))  # 1 s old
    assert front_blocked(arm, FakeTf(STOWED[:2], 10))  # one half of the arm isn't in TF


def test_mask_without_an_arm_changes_nothing():
    pts = np.random.default_rng(0).uniform(-3, 3, (500, 3))
    for tf, frames, radius in ((FakeTf([], 10), FRAMES, RADIUS), (FakeTf(STOWED, 10), [], RADIUS), (FakeTf(STOWED, 10), FRAMES, 0.0)):
        assert ArmMask(tf, frames, radius, MAX_AGE).apply(pts, 'lidar_link', TimeMsg(sec=10)) is pts


def test_only_points_close_to_the_links_are_dropped():
    joints = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    pts = np.array([[0.5, 0.11, 0.0], [0.5, 0.13, 0.0], [-0.11, 0.0, 0.0], [-0.13, 0.0, 0.0], [1.0, 0.0, 0.13]])
    assert drop_points_near_chain(pts, joints, 0.12).tolist() == pts[[1, 3, 4]].tolist()


def test_non_finite_sky_rays_are_dropped_without_numpy_warnings():
    import warnings
    joints = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    pts = np.array([[np.inf, 0.0, 0.0], [-np.inf, np.nan, 0.0], [0.5, 0.05, 0.0], [0.5, 0.50, 0.0]])
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        kept = drop_points_near_chain(pts, joints, 0.12)
    assert not caught and kept.tolist() == [[0.5, 0.50, 0.0]]
