import inspect
import math
from pathlib import Path

import yaml

from rover_slam.gnss_map_align import GnssMapAligner, WGS84_A, WGS84_E2, wgs84_to_enu


def _enu_to_wgs84(east_m: float, north_m: float, lat0: float, lon0: float):
    lat0_r = math.radians(lat0)
    denom = 1.0 - WGS84_E2 * math.sin(lat0_r) ** 2
    r_n = WGS84_A / math.sqrt(denom)
    r_m = WGS84_A * (1.0 - WGS84_E2) / (denom ** 1.5)
    return lat0 + math.degrees(north_m / r_m), lon0 + math.degrees(east_m / (r_n * math.cos(lat0_r)))


def _make_aligner(**overrides) -> GnssMapAligner:
    cfg = Path(__file__).resolve().parents[1] / 'config' / 'gnss_map_align.yaml'
    params = yaml.safe_load(cfg.read_text(encoding='utf-8'))['gnss_map_align']['ros__parameters']
    keys = [k for k in inspect.signature(GnssMapAligner.__init__).parameters if k != 'self']
    kw = {k: params[k] for k in keys}
    kw.update(overrides)
    return GnssMapAligner(**kw)


def test_wgs84_to_enu_round_trip():
    lat, lon = _enu_to_wgs84(25.0, -14.5, 51.46, -112.70)
    east, north = wgs84_to_enu(lat, lon, 51.46, -112.70)
    assert abs(east - 25.0) < 1e-4 and abs(north - (-14.5)) < 1e-4


def test_aligner_corrects_slam_translation_drift():
    al = _make_aligner(pos_alpha=0.5)
    # first fix locks datum at (51.46, -112.70) with odom (0, 0)
    assert al.update(51.46, -112.70, status=0, odom_xy=(0.0, 0.0), gps_std_m=0.5)
    assert abs(al.tx) < 1e-6 and abs(al.ty) < 1e-6

    # rover really moved to ENU (10.0, 0.0) while SLAM drifted to odom (8.5, 0.5)
    lat, lon = _enu_to_wgs84(10.0, 0.0, 51.46, -112.70)
    for _ in range(15):
        al.update(lat, lon, status=0, odom_xy=(8.5, 0.5), gps_std_m=0.5)
    # applying map -> odom to the drifted odom pose must recover true ENU (10.0, 0.0)
    c, s = math.cos(al.yaw), math.sin(al.yaw)
    map_x = al.tx + c * 8.5 - s * 0.5
    map_y = al.ty + s * 8.5 + c * 0.5
    assert abs(map_x - 10.0) < 0.05 and abs(map_y - 0.0) < 0.05


def test_aligner_estimates_90deg_yaw_offset_after_baseline():
    # odom +X points North (90 deg CCW from East)
    al = _make_aligner(initial_yaw_deg=0.0, yaw_alpha=1.0, min_baseline_m=3.0)
    assert al.update(51.46, -112.70, status=0, odom_xy=(0.0, 0.0), gps_std_m=0.5)
    lat, lon = _enu_to_wgs84(0.0, 5.0, 51.46, -112.70)  # moved 5 m North
    assert al.update(lat, lon, status=0, odom_xy=(5.0, 0.0), gps_std_m=0.5)
    assert abs(math.degrees(al.yaw) - 90.0) < 0.5


def test_aligner_rejects_no_fix_and_high_std():
    al = _make_aligner(max_gps_std_m=5.0)
    assert not al.update(51.46, -112.70, status=-1, odom_xy=(0.0, 0.0), gps_std_m=0.5)
    assert not al.update(51.46, -112.70, status=0, odom_xy=(0.0, 0.0), gps_std_m=12.0)
    assert al.datum is None and not al.aligned


def _drive(al, start_yaw_deg, dist_m, gps_std=0.02, gps_error=lambda s: (0.0, 0.0), x0=0.0):
    """Drive a gentle S; odom +X is start_yaw_deg from east. Returns (heading error deg, largest map jump after the heading lock m)."""
    yaw, step = math.radians(start_yaw_deg), 0.15
    east = north = s = jump = 0.0
    while s < dist_m:
        course = yaw + 0.6 * math.sin(s / 15.0)
        east, north, s = east + step * math.cos(course), north + step * math.sin(course), s + step
        odom = (x0 + math.cos(yaw) * east + math.sin(yaw) * north, -math.sin(yaw) * east + math.cos(yaw) * north)

        def rover_in_map():
            c, sn = math.cos(al.yaw), math.sin(al.yaw)
            return al.tx + c * odom[0] - sn * odom[1], al.ty + sn * odom[0] + c * odom[1]

        before = rover_in_map() if al.heading_locked else None
        de, dn = gps_error(s)
        al.update(*_enu_to_wgs84(east + de, north + dn, 51.46, -112.70), 0, odom, gps_std)
        if before is not None:
            jump = max(jump, math.dist(before, rover_in_map()))
    return abs(math.degrees((al.yaw - yaw + math.pi) % (2.0 * math.pi) - math.pi)), jump


def test_heading_is_right_within_10_m_whatever_way_the_rover_starts():
    for start in (0.0, 45.0, 90.0, 180.0, -135.0):
        al = _make_aligner()
        error, _ = _drive(al, start, 10.0)
        assert al.heading_locked and error < 1.0, (start, error)


def test_map_stays_still_until_the_heading_locks_and_then_moves_once():
    al, frames, rover = _make_aligner(), [], None
    for i in range(400):  # facing north, so the unlocked map (heading east) is 90 deg wrong
        s = 0.15 * i
        al.update(*_enu_to_wgs84(0.0, s, 51.46, -112.70), 0, (s, 0.0), 1.0)
        c, sn = math.cos(al.yaw), math.sin(al.yaw)
        rover = (al.tx + c * s, al.ty + sn * s)
        frames.append((al.heading_locked, al.tx, al.ty))
        if al.heading_locked:
            assert math.dist(rover, (0.0, s)) < 0.05, s  # right place from the first locked fix on
    before = {f[1:] for f in frames if not f[0]}
    assert len(before) == 1 and frames[-1][0]


def test_heading_waits_for_a_longer_track_when_gps_is_noisy():
    al = _make_aligner()
    _drive(al, 90.0, 5.0, gps_std=2.0)
    assert not al.heading_locked and al.yaw == 0.0
    al = _make_aligner()
    _drive(al, 90.0, 60.0, gps_std=2.0)
    assert al.heading_locked


def test_rover_does_not_jump_in_map_when_heading_changes():
    # slow 1.5 m GPS wander, rover 500 m from the odom origin so any heading change has a long lever arm
    al = _make_aligner()
    _, jump = _drive(al, 0.0, 150.0, 1.5, lambda s: (1.5 * math.sin(s / 20.0), 1.5 * math.cos(s / 13.0)), x0=500.0)
    assert al.heading_locked and jump < 0.6, jump


def test_track_restarts_after_slam_relocalises():
    al = _make_aligner()
    _drive(al, 0.0, 30.0)
    # SLAM frame jumps 100 m and turns 90 deg while the rover keeps driving east
    for i in range(200):
        s = 40.0 + 0.15 * i
        al.update(*_enu_to_wgs84(s, 0.0, 51.46, -112.70), 0, (100.0, 100.0 - s), 0.02)
    assert abs(math.degrees(al.yaw) - 90.0) < 2.0


def test_one_bad_gps_fix_does_not_turn_the_heading():
    for spike in (3.0, 5.0, 10.0):
        al, worst, spiked = _make_aligner(), 0.0, False
        for i in range(500):
            s = 0.15 * i
            bad = not spiked and s >= 40.0
            # a fix is only sampled once per metre, so keep the spike up until the track has taken it
            spiked = spiked or (bad and s >= 41.0)
            al.update(*_enu_to_wgs84(s, spike if bad else 0.0, 51.46, -112.70), 0, (s, 0.0), 0.3)
            worst = max(worst, abs(math.degrees(al.yaw)))
        assert al.heading_locked and worst < 2.0, (spike, worst)


def _drive_east(al, dist_m, std, offset):
    """Straight drive east, true heading 0. offset(s) is the sideways GPS error; returns heading error per step (deg)."""
    errors = []
    for i in range(int(dist_m / 0.15)):
        s = 0.15 * i
        al.update(*_enu_to_wgs84(s, offset(s), 51.46, -112.70), 0, (s, 0.0), std)
        errors.append(abs(math.degrees(al.yaw)))
    return errors


def test_gps_multipath_burst_does_not_turn_the_heading():
    for std, off, length in ((0.3, 4.0, 4.0), (1.0, 8.0, 4.0), (1.0, 15.0, 10.0), (2.5, 15.0, 10.0), (0.3, 5.0, 25.0)):
        errors = _drive_east(_make_aligner(), 160.0, std, lambda s: off if 60.0 <= s < 60.0 + length else 0.0)
        assert max(errors) < 5.0, (std, off, length, max(errors))


def test_changing_gps_error_does_not_turn_the_heading():
    for size, rate in ((3.0, 0.7), (5.0, 0.3)):
        def wander(s):
            return 12.0 + size * math.sin(rate * (s - 60.0)) if 60.0 <= s < 78.0 else 0.0

        errors = _drive_east(_make_aligner(), 130.0, 0.3, wander)
        assert max(errors) < 5.0, (size, rate, max(errors))


def test_bad_fixes_at_the_start_are_forgotten():
    errors = _drive_east(_make_aligner(), 60.0, 0.3, lambda s: 5.0 if s < 4.0 else 0.0)
    assert max(errors[int(30.0 / 0.15):]) < 5.0


def test_heading_stays_unlocked_when_the_work_area_is_small_for_the_gps_noise():
    # circles of 5 m radius with no covariance (2.5 m assumed): too small to tell the heading
    al = _make_aligner()
    for i in range(1500):
        a = 0.03 * i
        x, y = 5.0 * math.sin(a), 5.0 * (1.0 - math.cos(a))
        al.update(*_enu_to_wgs84(-y, x, 51.46, -112.70), 0, (x, y), None)
    assert not al.heading_locked


def test_new_track_length_is_tunable():
    def relocalised_error(**overrides):
        al = _make_aligner(**overrides)
        _drive_east(al, 30.0, 0.3, lambda s: 0.0)
        for i in range(int(10.0 / 0.15)):  # SLAM frame jumps 100 m and turns 90 deg, rover keeps driving east
            s = 40.0 + 0.15 * i
            al.update(*_enu_to_wgs84(s, 0.0, 51.46, -112.70), 0, (100.0, 100.0 - s), 0.3)
        return abs(math.degrees(al.yaw) - 90.0)

    assert relocalised_error(new_track_min_m=6.0) < 2.0
    assert relocalised_error(new_track_min_m=15.0) > 80.0
    # longer than the whole window still recovers
    assert relocalised_error(new_track_min_m=500.0, heading_window_m=6.0) < 2.0


def test_misfit_limit_and_default_gps_error_are_tunable():
    def worst(**overrides):
        return max(_drive_east(_make_aligner(**overrides), 80.0, 0.3, lambda s: 5.0 if 40.0 <= s < 44.0 else 0.0))

    assert worst() < 1.0 < worst(misfit_base_m=20.0) and worst(misfit_per_gps_std=60.0) > 1.0
    for std, locks in ((0.3, True), (4.0, False)):
        al = _make_aligner(default_gps_std_m=std)
        _drive_east(al, 10.0, None, lambda s: 0.0)
        assert al.heading_locked == locks, std

