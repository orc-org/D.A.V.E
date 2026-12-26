import math
import numpy as np

from rover_slam.traversability_node import ElevationTraversabilityMap, up_vector_tilt_rate


def _sample_surface(x_range, y_range, z_fn, step=0.05):
    xs = np.arange(x_range[0], x_range[1], step)
    ys = np.arange(y_range[0], y_range[1], step)
    xx, yy = np.meshgrid(xs, ys)
    zz = z_fn(xx, yy)
    return np.column_stack([xx.ravel(), yy.ravel(), zz.ravel()])


def _cell_val(tmap: ElevationTraversabilityMap, grid: np.ndarray, x: float, y: float) -> int:
    gx = int(math.floor((x - tmap.origin_x) / tmap.cs))
    gy = int(math.floor((y - tmap.origin_y) / tmap.cs))
    return int(grid[gy, gx])


def test_flat_ground_is_free_and_unobserved_is_unknown():
    tmap = ElevationTraversabilityMap(cell_size_m=0.25, size_x_m=10.0, size_y_m=10.0)
    pts = _sample_surface((1.0, 3.0), (-1.0, 1.0), lambda x, y: np.zeros_like(x))
    tmap.update(pts, robot_xyz=(0.0, 0.0, 0.0))
    grid = tmap.compute_occupancy()

    assert _cell_val(tmap, grid, 2.0, 0.0) == 0
    assert _cell_val(tmap, grid, -3.0, 0.0) == -1


def test_gentle_slope_traversable_and_steep_slope_lethal():
    tmap = ElevationTraversabilityMap(
        cell_size_m=0.25, size_x_m=16.0, size_y_m=16.0,
        free_slope_deg=5.0, max_slope_deg=22.0,
    )
    # gentle 12 deg ramp in +x (x=1..5) and steep 31 deg ramp in -x (x=-5..-1)
    gentle = _sample_surface((1.0, 5.0), (-1.0, 1.0), lambda x, y: (x - 1.0) * math.tan(math.radians(12.0)))
    steep = _sample_surface((-5.0, -1.0), (-1.0, 1.0), lambda x, y: (-1.0 - x) * math.tan(math.radians(31.0)))
    tmap.update(np.vstack([gentle, steep]), robot_xyz=(0.0, 0.0, 0.0))
    grid = tmap.compute_occupancy()

    gentle_cost = _cell_val(tmap, grid, 3.0, 0.0)
    steep_cost = _cell_val(tmap, grid, -3.0, 0.0)
    assert 15 <= gentle_cost <= 70, f'expected moderate cost for 12 deg slope, got {gentle_cost}'
    assert steep_cost == 100, f'expected lethal 100 for 31 deg slope, got {steep_cost}'


def test_vertical_step_and_roughness_marked_lethal():
    tmap = ElevationTraversabilityMap(
        cell_size_m=0.25, size_x_m=12.0, size_y_m=12.0, max_step_m=0.20, max_roughness_m=0.08,
    )
    # 0.35 m curb at x = 2.0
    step_pts = _sample_surface((1.0, 3.0), (-1.0, 1.0), lambda x, y: np.where(x >= 2.0, 0.35, 0.0))
    # jagged +-0.12 m rubble patch around (x=-2.0, y=0.0)
    rng = np.random.default_rng(42)
    rx = rng.uniform(-2.5, -1.5, size=400)
    ry = rng.uniform(-0.5, 0.5, size=400)
    rz = rng.choice([-0.12, 0.12], size=400)
    rubble = np.column_stack([rx, ry, rz])

    tmap.update(np.vstack([step_pts, rubble]), robot_xyz=(0.0, 0.0, 0.0))
    grid = tmap.compute_occupancy()

    assert _cell_val(tmap, grid, 1.25, 0.0) == 0
    assert _cell_val(tmap, grid, 1.85, 0.0) == 0  # flat floor right next to curb stays clean
    assert _cell_val(tmap, grid, 2.05, 0.0) == 100
    assert _cell_val(tmap, grid, -2.0, 0.0) == 100


def test_self_filter_masks_rover_body_and_rolling_shift_preserves_obstacles():
    tmap = ElevationTraversabilityMap(
        cell_size_m=0.25, size_x_m=10.0, size_y_m=10.0,
        self_filter_x_m=0.50, self_filter_y_m=0.45, self_filter_z_m=0.90,
    )
    # points on rover's own body (should be ignored) + tall pole at (3.0, 0.0)
    body_pts = np.array([[0.1, 0.0, 0.4], [0.1, 0.1, 0.6], [-0.2, 0.0, 0.5]])
    pole_pts = np.array([[3.0, 0.0, 0.0], [3.0, 0.0, 0.5], [3.0, 0.0, 1.0]])
    tmap.update(np.vstack([body_pts, pole_pts]), robot_xyz=(0.0, 0.0, 0.0))
    grid1 = tmap.compute_occupancy()

    assert _cell_val(tmap, grid1, 0.1, 0.0) == -1
    assert _cell_val(tmap, grid1, 3.0, 0.0) == 100

    # drive robot forward by 2.0 m: pole at (3.0, 0.0) must still map to lethal 100
    tmap.update(np.empty((0, 3)), robot_xyz=(2.0, 0.0, 0.0))
    grid2 = tmap.compute_occupancy()
    assert _cell_val(tmap, grid2, 3.0, 0.0) == 100


def test_transient_glitch_heals_back_to_free():
    tmap = ElevationTraversabilityMap(cell_size_m=0.30, size_x_m=12.0, size_y_m=12.0, max_hits_per_cell=10.0)
    flat = _sample_surface((1.0, 3.0), (-1.0, 1.0), lambda x, y: np.zeros_like(x), step=0.10)
    glitch = _sample_surface((1.0, 3.0), (-1.0, 1.0), lambda x, y: np.full_like(x, 0.60), step=0.10)
    tmap.update(flat, robot_xyz=(0.0, 0.0, 0.0))
    tmap.update(glitch, robot_xyz=(0.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), 2.0, 0.0) == 100
    # repeated clean flat scans should heal z_min/z_max and restore free (0)
    for _ in range(15):
        tmap.update(flat, robot_xyz=(0.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), 2.0, 0.0) == 0


def test_non_rolling_global_map_retains_distant_obstacles():
    tmap = ElevationTraversabilityMap(cell_size_m=0.50, size_x_m=40.0, size_y_m=40.0, rolling=False)
    pole = np.array([[-15.0, 0.0, 0.0], [-15.0, 0.0, 0.5], [-15.0, 0.0, 1.0]])
    # scan pole from 3 m away, then drive 30 m away: global map must keep origin fixed and remember pole
    tmap.update(pole, robot_xyz=(-12.0, 0.0, 0.0))
    origin_initial = (tmap.origin_x, tmap.origin_y)
    tmap.update(np.empty((0, 3)), robot_xyz=(18.0, 0.0, 0.0))
    assert (tmap.origin_x, tmap.origin_y) == origin_initial
    assert _cell_val(tmap, tmap.compute_occupancy(), -15.0, 0.0) == 100


def test_range_gating_and_tilt_rate_shrinking():
    # up-vector tilt rate ignores pure yaw and measures exact pitch/roll angular rate
    u0 = np.array([0.0, 0.0, 1.0])
    assert up_vector_tilt_rate(u0, u0, dt=0.1) == 0.0
    u1 = np.array([math.sin(0.1), 0.0, math.cos(0.1)])
    assert abs(up_vector_tilt_rate(u0, u1, dt=0.1) - 1.0) < 1e-6

    tmap = ElevationTraversabilityMap(
        cell_size_m=0.50, size_x_m=40.0, size_y_m=40.0,
        max_range_m=12.0, min_dynamic_range_m=4.5, tilt_rate_range_gain=5.0,
    )
    assert tmap.effective_range(0.02) == 12.0  # within 0.05 rad/s noise deadband
    assert tmap.effective_range(0.60) == 4.5   # clamped to min_dynamic_range_m on sharp bump

    # points beyond max_range_m (15 m) are ignored even when smooth
    far_pole = np.array([[15.0, 0.0, 0.0], [15.0, 0.0, 0.5], [15.0, 0.0, 1.0]])
    tmap.update(far_pole, robot_xyz=(0.0, 0.0, 0.0), tilt_rate_rad_s=0.0)
    assert _cell_val(tmap, tmap.compute_occupancy(), 15.0, 0.0) == -1

    # while pitching rapidly (0.5 rad/s -> r_eff ~ 4.5 m), 8 m scan is dropped while 3 m scan is kept
    mid_pole = np.array([[8.0, 0.0, 0.0], [8.0, 0.0, 0.5], [8.0, 0.0, 1.0]])
    near_pole = np.array([[3.0, 0.0, 0.0], [3.0, 0.0, 0.5], [3.0, 0.0, 1.0]])
    tmap.update(np.vstack([mid_pole, near_pole]), robot_xyz=(0.0, 0.0, 0.0), tilt_rate_rad_s=0.5)
    grid = tmap.compute_occupancy()
    assert _cell_val(tmap, grid, 8.0, 0.0) == -1
    assert _cell_val(tmap, grid, 3.0, 0.0) == 100


def test_unconfirmed_far_noisy_tile_stays_explorable_and_heals_when_closer():
    tmap = ElevationTraversabilityMap(
        cell_size_m=0.30, size_x_m=30.0, size_y_m=30.0,
        max_range_m=12.0, confirm_range_m=7.0, range_weight_half_m=4.0,
    )
    # 20 noisy scans of a patch 10 m away (> confirm_range_m): accumulates weight, looks rough/lethal
    noisy_hi = _sample_surface((9.4, 10.6), (-0.6, 0.6), lambda x, y: np.full_like(x, 0.25), step=0.15)
    noisy_lo = _sample_surface((9.4, 10.6), (-0.6, 0.6), lambda x, y: np.full_like(x, -0.25), step=0.15)
    for _ in range(10):
        tmap.update(noisy_hi, robot_xyz=(0.0, 0.0, 0.0))
        tmap.update(noisy_lo, robot_xyz=(0.0, 0.0, 0.0))
    # must cap at 95 (high cost, still explorable) instead of 100 (hard lethal wall)
    assert _cell_val(tmap, tmap.compute_occupancy(), 10.0, 0.0) == 95

    # drive closer (x = 7.5 m -> 2.5 m away): crisp flat scans rapidly override old far noise -> free (0)
    flat = _sample_surface((9.4, 10.6), (-0.6, 0.6), lambda x, y: np.zeros_like(x), step=0.10)
    for _ in range(4):
        tmap.update(flat, robot_xyz=(7.5, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), 10.0, 0.0) == 0

    # conversely, a real obstacle at x = -10 m stays 95 from afar, then confirms to 100 within 7 m
    real_pole = np.array([[-10.0, 0.0, 0.0], [-10.0, 0.0, 0.6], [-10.0, 0.0, 1.2]])
    for _ in range(4):
        tmap.update(real_pole, robot_xyz=(0.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), -10.0, 0.0) == 95
    tmap.update(real_pole, robot_xyz=(-5.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), -10.0, 0.0) == 100


def test_blind_dropoff_sector_paints_caution_and_clears_on_ground():
    tmap = ElevationTraversabilityMap(
        cell_size_m=0.30, size_x_m=16.0, size_y_m=16.0,
        dropoff_caution_cost=75, dropoff_confirm_scans=3,
    )
    # +x sector: hilltop ground at x=0.9..1.4 m, empty beyond (blind drop-off)
    near_lip = _sample_surface((0.9, 1.4), (-0.4, 0.4), lambda x, y: np.zeros_like(x), step=0.10)
    # -x sector: tall wall at x=-1.1 m blocks sightline (must NOT be misflagged as drop-off shadow)
    near_wall = np.array([[-1.1, 0.0, 0.0], [-1.1, 0.0, 0.8], [-1.1, 0.0, 1.2]])
    scan = np.vstack([near_lip, near_wall])

    # 2 scans not enough to confirm (guards non-repetitive L2 scan jitter)
    for _ in range(2):
        tmap.update(scan, robot_xyz=(0.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), 3.0, 0.0) == -1

    # 3rd scan confirms blind drop-off -> unobserved (3.0, 0.0) gets soft caution 75; far behind wall stays -1
    tmap.update(scan, robot_xyz=(0.0, 0.0, 0.0))
    grid = tmap.compute_occupancy()
    assert _cell_val(tmap, grid, 3.0, 0.0) == 75
    assert _cell_val(tmap, grid, -1.7, 0.0) == 75  # unobserved cell within 0.9 m of lethal wall bleeds caution
    assert _cell_val(tmap, grid, -3.0, 0.0) == -1

    # once real flat ground appears in outer band (2.2..4.2 m), caution clears and real cells become free (0)
    mid_flat = _sample_surface((2.2, 4.2), (-0.6, 0.6), lambda x, y: np.zeros_like(x), step=0.10)
    tmap.update(np.vstack([near_lip, mid_flat]), robot_xyz=(0.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), 3.0, 0.0) == 0


def test_slope_cost_exponent_discounts_mild_grades_relative_to_steep():
    mild = _sample_surface((1.0, 4.0), (-1.0, 1.0), lambda x, y: (x - 1.0) * math.tan(math.radians(10.0)))
    steep = _sample_surface((-4.0, -1.0), (-1.0, 1.0), lambda x, y: (-1.0 - x) * math.tan(math.radians(18.0)))
    lin = ElevationTraversabilityMap(cell_size_m=0.25, size_x_m=14.0, size_y_m=14.0, slope_cost_exponent=1.0)
    pow_m = ElevationTraversabilityMap(cell_size_m=0.25, size_x_m=14.0, size_y_m=14.0, slope_cost_exponent=1.5)
    pts = np.vstack([mild, steep])
    lin.update(pts, robot_xyz=(0.0, 0.0, 0.0))
    pow_m.update(pts, robot_xyz=(0.0, 0.0, 0.0))
    g_lin, g_pow = lin.compute_occupancy(), pow_m.compute_occupancy()
    assert _cell_val(pow_m, g_pow, 2.5, 0.0) < _cell_val(lin, g_lin, 2.5, 0.0)
    assert 55 <= _cell_val(pow_m, g_pow, -2.5, 0.0) < 100


def _l2_scan(ground, x, rng, slope_deg=0.0):
    """Non-repeating L2-like scan of z = ground(x) from a rover at x on a slope of slope_deg along +X."""
    n, a = 2800, math.radians(slope_deg)
    az, el = rng.uniform(-math.pi, math.pi, n), rng.uniform(-math.radians(48), math.radians(48), n)
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)
    d = d @ np.array([[math.cos(a), 0.0, -math.sin(a)], [0.0, 1.0, 0.0], [math.sin(a), 0.0, math.cos(a)]]).T
    origin = np.array([x - 0.55 * math.sin(a), 0.0, float(ground(np.array([x]))[0]) + 0.55 * math.cos(a)])
    hit = np.full(n, np.nan)
    for t in np.arange(0.1, 7.0, 0.02):
        below = np.isnan(hit) & (origin[2] + d[:, 2] * t <= ground(origin[0] + d[:, 0] * t))
        hit[below] = t
    ok = np.isfinite(hit)
    return origin + d[ok] * (hit[ok] + rng.normal(0.0, 0.02, ok.sum()))[:, None]


def _drive_l2(ground, slope_deg=0.0, extra=None, **kwargs):
    tmap, rng = ElevationTraversabilityMap(**kwargs), np.random.default_rng(1)
    for x in np.arange(0.0, 1.6, 0.1):
        pts = _l2_scan(ground, x, rng, slope_deg)
        tmap.update(pts if extra is None else np.vstack([pts, extra(rng)]), (x, 0.0, float(ground(np.array([x]))[0])))
    return tmap, tmap.compute_occupancy()


def _tiles(tmap, grid, x0, x1, y1=0.9):
    col = lambda x: int((x - tmap.origin_x) // tmap.cs)
    row = lambda y: int((y - tmap.origin_y) // tmap.cs)
    return grid[row(-y1):row(y1) + 1, col(x0):col(x1) + 1]


def test_overhead_object_is_ignored_but_walls_are_not():
    def branch(rng):
        return np.column_stack([rng.uniform(2.4, 3.6, 200), rng.uniform(-0.9, 0.9, 200), rng.normal(2.5, 0.02, 200)])

    def flat(x):
        return np.zeros_like(x)

    tmap, grid = _drive_l2(flat, extra=branch)
    assert not (_tiles(tmap, grid, 2.4, 3.6) == 100).any()
    # branch seen before the ground below it
    tmap = ElevationTraversabilityMap()
    tmap.update(branch(np.random.default_rng(2)), (0.0, 0.0, 0.0))
    rng = np.random.default_rng(1)
    for x in np.arange(0.0, 1.6, 0.1):
        tmap.update(_l2_scan(flat, x, rng), (x, 0.0, 0.0))
    assert not (_tiles(tmap, tmap.compute_occupancy(), 2.4, 3.6) == 100).any()
    # a 3 m wall stays lethal
    tmap, grid = _drive_l2(lambda x: np.where(x >= 3.1, 3.0, 0.0))
    assert (_tiles(tmap, grid, 2.8, 3.4) == 100).any(axis=1).all()


def test_stray_return_below_ground_does_not_hide_the_ground():
    # before and after the tile has seen ground
    for when in (0, 5):
        tmap, rng = ElevationTraversabilityMap(), np.random.default_rng(0)
        for i in range(80):
            pts = np.column_stack([rng.uniform(-5.0, 5.0, (4000, 2)), rng.normal(0.0, 0.02, 4000)])
            if i == when:
                pts = np.vstack([pts, [[3.05, 0.05, -2.0]]])
            tmap.update(pts, robot_xyz=(0.0, 0.0, 0.0))
        assert 0 <= _cell_val(tmap, tmap.compute_occupancy(), 3.05, 0.05) < 100, when


def _flat_scan(rng, z=0.0, box=None, n=4000):
    pts = np.column_stack([rng.uniform(-5.0, 5.0, (n, 2)), rng.normal(z, 0.02, n)])
    if box is not None:  # 0.8 m tall box filling the tile at (3.05, 0.05)
        pts = np.vstack([pts, np.column_stack([np.full((12, 2), (3.05, 0.05)), z + np.linspace(0.05, box, 12)])])
    return pts


def test_obstacle_is_seen_after_the_slam_height_shifts():
    for shift in (-3.0, 1.6, 3.0):
        tmap, rng = ElevationTraversabilityMap(rolling=False), np.random.default_rng(0)
        for _ in range(30):
            tmap.update(_flat_scan(rng), robot_xyz=(0.0, 0.0, 0.0))
        for _ in range(60):
            tmap.update(_flat_scan(rng, shift, box=0.8), robot_xyz=(0.0, 0.0, shift))
        assert _cell_val(tmap, tmap.compute_occupancy(), 3.05, 0.05) == 100, shift


def test_obstacle_is_seen_after_repeated_returns_below_ground():
    tmap, rng = ElevationTraversabilityMap(), np.random.default_rng(0)
    for _ in range(2):
        tmap.update(np.array([[3.05, 0.05, -2.0]] * 3), robot_xyz=(0.0, 0.0, 0.0))
    for _ in range(60):
        tmap.update(_flat_scan(rng, box=0.8), robot_xyz=(0.0, 0.0, 0.0))
    assert _cell_val(tmap, tmap.compute_occupancy(), 3.05, 0.05) == 100


def test_tall_post_stays_lethal_after_driving_away():
    for z0 in (0.0, 4.0):
        tmap = ElevationTraversabilityMap(rolling=False)
        post = np.column_stack([np.full((12, 2), (3.05, 0.05)), z0 + np.linspace(0.3, 3.0, 12)])
        for _ in range(5):
            tmap.update(post, robot_xyz=(0.0, 0.0, z0))
        assert _cell_val(tmap, tmap.compute_occupancy(), 3.05, 0.05) == 100
        # from 10 m away only one return, low on the post
        tmap.update(np.array([[3.05, 0.05, z0 + 0.2]]), robot_xyz=(-7.0, 0.0, z0))
        assert _cell_val(tmap, tmap.compute_occupancy(), 3.05, 0.05) == 100, z0


def test_curb_above_wheel_radius_is_found_wherever_it_falls_in_a_tile():
    for height in (0.16, 0.20, 0.25):
        for edge in (3.0, 3.1, 3.2):
            tmap, grid = _drive_l2(lambda x: np.where(x >= edge, height, 0.0), curb_cost=100)
            rows = (_tiles(tmap, grid, edge - 0.3, edge + 0.3) == 100).any(axis=1)
            assert rows.mean() >= 0.8, (height, edge)
    tmap, grid = _drive_l2(lambda x: np.where(x >= 3.1, 0.10, 0.0), curb_cost=100)
    assert not (_tiles(tmap, grid, 2.5, 3.7) == 100).any()


def test_curb_costs_extra_but_can_still_be_climbed():
    def curb(x):
        return np.where(x >= 3.1, 0.16, 0.0)

    tmap, grid = _drive_l2(curb)
    near = _tiles(tmap, grid, 2.8, 3.4)
    assert (near >= 80).any(axis=1).mean() >= 0.8 and not (near == 100).any()
    # 0 turns the check off
    tmap, grid = _drive_l2(curb, curb_cost=0)
    assert (_tiles(tmap, grid, 2.8, 3.4) >= 80).any(axis=1).mean() < 0.3
    # a rise the step check already blocks stays blocked, whatever a curb costs
    tmap, grid = _drive_l2(lambda x: np.where(x >= 3.1, 0.40, 0.0))
    assert (_tiles(tmap, grid, 2.8, 3.4) == 100).any(axis=1).all()


def test_curb_check_leaves_ramps_and_their_foot_and_crest_alone():
    k = math.tan(math.radians(18.0))
    tmap, grid = _drive_l2(lambda x: k * x, slope_deg=18.0, curb_cost=100)
    assert (_tiles(tmap, grid, 1.0, 4.0) == 100).mean() < 0.03
    # flat, then an 18 deg ramp from 2.5 to 4.0 m, then flat
    tmap, grid = _drive_l2(lambda x: k * np.clip(x - 2.5, 0.0, 1.5), curb_cost=100)
    assert (_tiles(tmap, grid, 1.0, 4.5) == 100).mean() < 0.03
    # a short steep ramp looks like a curb, but at the default cost it stays drivable
    for length in (0.6, 0.9):
        tmap, grid = _drive_l2(lambda x: k * np.clip(x - 2.5, 0.0, length))
        assert not (_tiles(tmap, grid, 2.2, 3.7) == 100).any(), length


def test_curb_along_y_is_found():
    # edge in the middle of a tile, so neither the slope nor the step check sees it
    tmap, rng = ElevationTraversabilityMap(curb_cost=100), np.random.default_rng(1)
    for _ in range(16):
        x, y = rng.uniform(-5.0, 5.0, (2, 4000))
        z = np.where(y >= 3.15, 0.16, 0.0) + rng.normal(0.0, 0.005, 4000)
        tmap.update(np.column_stack([x, y, z]), robot_xyz=(0.0, 0.0, 0.0))
    grid = tmap.compute_occupancy()
    row = int((3.15 - tmap.origin_y) // tmap.cs)
    col = int((0.0 - tmap.origin_x) // tmap.cs)
    assert (grid[row - 1:row + 2, col - 6:col + 7] == 100).any(axis=0).mean() >= 0.8
