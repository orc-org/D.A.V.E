import math
import numpy as np

from rover_slam.traversability_node import ElevationTraversabilityMap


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
    tmap.update(pole, robot_xyz=(0.0, 0.0, 0.0))
    origin_initial = (tmap.origin_x, tmap.origin_y)
    # drive 18 m away: persistent global map must keep origin fixed and remember pole at x=-15
    tmap.update(np.empty((0, 3)), robot_xyz=(18.0, 0.0, 0.0))
    assert (tmap.origin_x, tmap.origin_y) == origin_initial
    assert _cell_val(tmap, tmap.compute_occupancy(), -15.0, 0.0) == 100
