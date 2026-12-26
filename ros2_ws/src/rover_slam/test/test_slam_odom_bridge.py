import math
import numpy as np

from rover_slam.slam_odom_bridge import (
    PoseTwistEstimator,
    SlamPoseGuard,
    quat_to_rot,
    rot_to_quat,
    rot_to_rotvec,
    rotation_angle_rad,
    sensor_to_base_pose,
    sensor_to_base_twist,
)


def _rot_z(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rot_y(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def test_quat_rotation_round_trip_and_invalid():
    for r in (np.eye(3), _rot_z(math.pi / 2), _rot_z(math.pi), _rot_y(0.4) @ _rot_z(-1.1)):
        q = rot_to_quat(r)
        assert abs(np.linalg.norm(q) - 1.0) < 1e-9
        r_back = quat_to_rot(q)
        assert r_back is not None
        assert np.allclose(r_back, r, atol=1e-7)

    assert quat_to_rot([0.0, 0.0, 0.0, 0.0]) is None
    assert quat_to_rot([float('nan'), 0.0, 0.0, 1.0]) is None


def test_sensor_to_base_pose_cancels_lever_arm_on_yaw_and_pitch():
    # sensor mounted forward (+0.3 m) and high (+0.53 m) relative to base_footprint
    t_b2s = np.array([0.3, 0.0, 0.53])
    r_b2s = np.eye(3)

    # at rest: identity SLAM pose -> base sits at (0, 0, 0)
    t_base, r_base = sensor_to_base_pose(np.zeros(3), np.eye(3), t_b2s, r_b2s)
    assert np.allclose(t_base, np.zeros(3), atol=1e-9)
    assert np.allclose(r_base, np.eye(3), atol=1e-9)

    # pure +90 deg yaw around base_footprint origin: sensor moves (-0.3, +0.3, 0) in camera_init
    r_yaw = _rot_z(math.pi / 2.0)
    t_slam_yaw = (r_yaw @ t_b2s) - t_b2s
    t_base, r_base = sensor_to_base_pose(t_slam_yaw, r_yaw, t_b2s, r_b2s)
    assert np.allclose(t_base, np.zeros(3), atol=1e-9)
    assert rotation_angle_rad(r_base, r_yaw) < 1e-9

    # pure +20 deg pitch up a ramp around base_footprint origin
    r_pitch = _rot_y(math.radians(20.0))
    t_slam_pitch = (r_pitch @ t_b2s) - t_b2s
    t_base, r_base = sensor_to_base_pose(t_slam_pitch, r_pitch, t_b2s, r_b2s)
    assert np.allclose(t_base, np.zeros(3), atol=1e-9)
    assert rotation_angle_rad(r_base, r_pitch) < 1e-9


def test_sensor_to_base_twist_removes_lever_arm_velocity():
    t_b2s = np.array([0.3, 0.0, 0.5])
    r_b2s = np.eye(3)
    w_s = np.array([0.0, 0.0, 2.0])
    # pure rotation around base origin induces v_sensor = w x r = (0, +0.6, 0)
    v_s = np.cross(w_s, t_b2s)
    v_base, w_base = sensor_to_base_twist(v_s, w_s, t_b2s, r_b2s)
    assert np.allclose(v_base, np.zeros(3), atol=1e-9)
    assert np.allclose(w_base, w_s, atol=1e-9)


def test_pose_guard_rejects_nan_jumps_and_detects_staleness():
    guard = SlamPoseGuard(max_jump_m=2.0, max_jump_rad=1.0, timeout_sec=1.0)
    assert guard.is_stale(0.5)

    ok, _ = guard.validate(np.array([0.0, 0.0, 0.0]), np.eye(3), now_sec=10.0)
    assert ok and not guard.is_stale(10.5)

    # smooth step accepted
    ok, _ = guard.validate(np.array([0.5, 0.0, 0.0]), _rot_z(0.2), now_sec=10.2)
    assert ok

    # non-finite pose rejected without corrupting last valid pose
    ok, reason = guard.validate(np.array([float('nan'), 0.0, 0.0]), np.eye(3), now_sec=10.3)
    assert not ok and 'non-finite' in reason

    # translation teleport rejected
    ok, reason = guard.validate(np.array([50.0, 0.0, 0.0]), _rot_z(0.2), now_sec=10.4)
    assert not ok and 'translation jump' in reason

    # rotation jump rejected
    ok, reason = guard.validate(np.array([0.6, 0.0, 0.0]), _rot_z(2.5), now_sec=10.5)
    assert not ok and 'rotation jump' in reason

    # next valid frame near last accepted pose succeeds
    ok, _ = guard.validate(np.array([0.7, 0.0, 0.0]), _rot_z(0.25), now_sec=10.6)
    assert ok
    assert not guard.is_stale(11.5)
    assert guard.is_stale(11.7)


def test_pose_twist_estimator_linear_angular_and_gap_reset():
    # rot_to_rotvec recovers exact axis-angle for small and moderate rotations
    assert np.allclose(rot_to_rotvec(_rot_z(0.2)), [0.0, 0.0, 0.2], atol=1e-6)
    assert np.allclose(rot_to_rotvec(_rot_y(-1e-5)), [0.0, -1e-5, 0.0], atol=1e-9)

    est = PoseTwistEstimator(alpha=1.0, max_dt_sec=1.0)
    # first sample returns zero
    v, w = est.update(np.zeros(3), _rot_z(math.pi / 2.0), stamp_sec=1.0)
    assert np.allclose(v, 0.0) and np.allclose(w, 0.0)

    # drive 0.08 m along +Y while facing +Y (90 deg yaw) in 0.1 s -> +0.8 m/s body forward (+X)
    v, w = est.update(np.array([0.0, 0.08, 0.0]), _rot_z(math.pi / 2.0), stamp_sec=1.1)
    assert np.allclose(v, [0.8, 0.0, 0.0], atol=1e-6)
    assert np.allclose(w, [0.0, 0.0, 0.0], atol=1e-6)

    # spin +0.15 rad CCW in 0.1 s -> +1.5 rad/s body yaw rate
    v, w = est.update(np.array([0.0, 0.08, 0.0]), _rot_z(math.pi / 2.0 + 0.15), stamp_sec=1.2)
    assert np.allclose(v, [0.0, 0.0, 0.0], atol=1e-6)
    assert np.allclose(w, [0.0, 0.0, 1.5], atol=1e-6)

    # stale gap > max_dt_sec or zero dt resets estimate cleanly to zero
    v, w = est.update(np.array([1.0, 1.0, 0.0]), _rot_z(0.0), stamp_sec=5.0)
    assert np.allclose(v, 0.0) and np.allclose(w, 0.0)
    v, w = est.update(np.array([1.1, 1.0, 0.0]), _rot_z(0.0), stamp_sec=5.0)
    assert np.allclose(v, 0.0) and np.allclose(w, 0.0)
