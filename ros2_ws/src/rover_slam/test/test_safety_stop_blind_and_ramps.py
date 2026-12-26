import math

import numpy as np

from test_safety_stop import _healthy_filter


def test_blind_lidar_halts_all_motion_and_recovers():
    filt = _healthy_filter()
    filt.min_scan_pts = 100
    for cloud in (np.empty((0, 3)), np.full((2880, 3), np.nan), np.array([[3.0, 0.0, -0.55]] * 99)):
        filt.update_lidar(cloud, now_sec=10.1)
        vx, wz, stopped, reason = filt.filter_cmd(0.5, 0.3, now_sec=10.2)
        assert (vx, wz, stopped) == (0.0, 0.0, True) and 'blind' in reason
    filt.update_lidar(np.array([[3.0, 0.0, -0.55]] * 100), now_sec=10.3)
    assert filt.filter_cmd(0.5, 0.3, now_sec=10.4)[:3] == (0.5, 0.3, False)


def test_non_finite_command_is_stopped():
    filt = _healthy_filter()
    for vx, wz in ((math.nan, 0.0), (0.3, math.nan), (math.inf, 0.0)):
        assert filt.filter_cmd(vx, wz, now_sec=10.2)[:3] == (0.0, 0.0, True)


def test_drivable_ramp_ahead_is_clear_but_obstacles_and_steep_ramps_block():
    x = np.linspace(0.42, 1.10, 40)
    for foot in (0.28, 0.40, 0.60, 0.90):
        for deg, blocked in ((15.0, False), (21.0, False), (40.0, True)):
            if foot > 0.40 and blocked:
                continue  # a steep ramp starting further out has not risen into the box yet
            filt = _healthy_filter()
            z = -0.55 + np.maximum(0.0, x - foot) * math.tan(math.radians(deg))
            cloud = np.column_stack([x, np.zeros_like(x), z])
            assert filt.update_lidar(cloud, now_sec=10.1)[0] == blocked, (foot, deg)
            assert filt.update_lidar(cloud * [-1.0, 1.0, 1.0], now_sec=10.1)[1] == blocked, (foot, deg)
    # a 0.25 m box is still seen well before the bumper (0.35 m) reaches it
    filt = _healthy_filter()
    assert filt.update_lidar(np.array([[0.70, 0.0, -0.31]] * 6), now_sec=10.1)[0]
