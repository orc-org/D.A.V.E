import numpy as np

from rover_slam.slam_odom_bridge import SlamPoseGuard


def test_pose_guard_recovers_after_slam_gap_while_driving():
    guard = SlamPoseGuard()
    assert guard.validate(np.zeros(3), np.eye(3), now_sec=0.0)[0]
    # SLAM silent for 4 s while the rover drives 3 m, then a steady 10 Hz stream again
    results = [guard.validate(np.array([3.0 + 0.075 * i, 0.0, 0.0]), np.eye(3), 4.0 + 0.1 * i) for i in range(10)]
    assert [ok for ok, _ in results] == [False] * 4 + [True] * 6
    assert 'recovering' in results[0][1]


def test_pose_guard_recovery_needs_agreeing_poses_and_a_drivable_distance():
    guard = SlamPoseGuard()
    guard.validate(np.zeros(3), np.eye(3), now_sec=0.0)
    # poses that hop 4 m between scans never agree, so they are never accepted
    assert not any(guard.validate(np.array([4.0 * (i % 2), 0.0, 0.0]), np.eye(3), 4.0 + 0.1 * i)[0] for i in range(30))
    # 100 m away after 8 s is not drivable
    ok, reason = guard.validate(np.array([100.0, 0.0, 0.0]), np.eye(3), now_sec=8.0)
    assert not ok and 'translation jump' in reason


def test_pose_guard_step_limit_scales_with_time():
    guard = SlamPoseGuard()
    guard.validate(np.zeros(3), np.eye(3), now_sec=0.0)
    assert not guard.validate(np.array([1.9, 0.0, 0.0]), np.eye(3), now_sec=0.1)[0]  # 19 m/s
    assert guard.validate(np.array([0.1, 0.0, 0.0]), np.eye(3), now_sec=0.2)[0]
