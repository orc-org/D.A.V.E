import math

from test_safety_stop import _healthy_filter

from rover_slam.safety_stop import retreat_permitted


def _pitch(deg):
    rad = math.radians(deg)
    return [0.0, math.sin(rad / 2.0), 0.0, math.cos(rad / 2.0)]


def _drive(height_deg, x, steps=600, dt=0.05):
    """Command 0.5 m/s forward along +x over a slope profile; returns the x positions."""
    filt, xs = _healthy_filter(), []
    for i in range(steps):
        now = 10.0 + i * dt
        filt.update_health(True, now)
        filt.last_lidar_t = now
        slope = height_deg(x)
        filt.update_pose(x, 0.0, _pitch(-slope), now)
        vx = filt.filter_cmd(0.5, 0.0, now)[0]
        x += vx * math.cos(math.radians(slope)) * dt
        xs.append(x)
        if len(xs) > 1 and filt.retreat.active:
            break
    start = x
    while filt.retreat.active and len(xs) < steps:
        now += dt
        filt.update_health(True, now)
        filt.last_lidar_t = now
        slope = height_deg(x)
        filt.update_pose(x, 0.0, _pitch(-slope), now)
        if not filt.retreat.active:
            break
        vx = filt.filter_cmd(0.5, 0.0, now)[0]
        assert abs(vx) <= (0.20 if vx < 0.0 and slope > 9.0 else 0.32) + 1e-9
        x += vx * math.cos(math.radians(slope)) * dt
        xs.append(x)
    return start, xs, height_deg(x)


def test_retreat_backs_down_after_climbing_onto_a_steep_slope():
    for deg in (24.0, 27.0, 31.0):
        # flat, slope growing to deg over 1.5 m, then steep for good
        start, xs, end_slope = _drive(lambda x: deg * min(1.0, max(0.0, x / 1.5)), -2.0)
        assert max(xs) < start + 0.05 and xs[-1] < start - 0.25, deg
        assert end_slope <= 15.0, deg


def test_retreat_climbs_back_up_after_sliding_over_a_crest():
    for deg in (24.0, 27.0):
        start, xs, end_slope = _drive(lambda x: -deg * min(1.0, max(0.0, x / 1.0)), -2.0)
        assert max(xs) < start + 0.05 and xs[-1] < start - 0.25, deg
        assert end_slope >= -15.0, deg


def test_retreat_targets_the_latest_breadcrumb_not_the_nearest():
    filt = _healthy_filter()
    # out along y = 0, then back along y = 1.2: the nearest breadcrumb is across untested ground
    for x, y in ((0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (3.0, 1.2), (2.0, 1.2), (1.0, 1.2)):
        filt.update_pose(x, y, _pitch(0.0), 10.0)
    filt.update_pose(0.0, 0.9, _pitch(25.0), 10.1)
    filt.filter_cmd(0.5, 0.0, 10.1)
    assert filt.retreat.target == (1.0, 1.2)


def test_retreat_permitted_follows_the_goal():
    assert retreat_permitted(True, False, 3.0)  # Nav2 paused during a goal
    assert not retreat_permitted(True, False, 6.0)
    assert not retreat_permitted(False, False, 0.1)  # cancelled: zero command, goal gone
    assert not retreat_permitted(False, True, 1.0)  # cancelled without a final zero command
    assert retreat_permitted(False, True, 0.1)  # driven on /cmd_vel_nav without Nav2
    assert not retreat_permitted(True, True, None)
