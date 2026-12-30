"""Layer 2 2.5D terrain traversability mapper publishing nav_msgs/OccupancyGrid."""

from collections import deque
import math
from typing import Optional, Tuple

import numpy as np

from rover_slam.arm_mask import ArmMask
from rover_slam.slam_odom_bridge import quat_to_rot


def up_vector_tilt_rate(prev_u: Optional[np.ndarray], curr_u: np.ndarray, dt: float) -> float:
    """Estimate pitch/roll angular rate (rad/s) from consecutive body up-vectors, ignoring yaw."""
    if prev_u is None or dt <= 1e-3 or dt > 1.0:
        return 0.0
    cos_val = max(-1.0, min(1.0, float(np.dot(prev_u, curr_u))))
    return math.acos(cos_val) / float(dt)


class ElevationTraversabilityMap:
    """Rolling 2.5D elevation grid scoring slope, step height, and roughness."""

    def __init__(
        self,
        cell_size_m: float = 0.30, size_x_m: float = 36.0, size_y_m: float = 36.0,
        min_points_per_cell: int = 1, max_hits_per_cell: float = 20.0,
        free_slope_deg: float = 5.0, max_slope_deg: float = 22.0,
        slope_cost_exponent: float = 1.5,
        max_step_m: float = 0.22, max_roughness_m: float = 0.08,
        self_filter_x_m: float = 0.50, self_filter_y_m: float = 0.45, self_filter_z_m: float = 0.90,
        rolling: bool = True,
        max_range_m: float = 12.0, min_dynamic_range_m: float = 4.5,
        confirm_range_m: float = 7.0, range_weight_half_m: float = 4.0,
        tilt_rate_range_gain: float = 5.0,
        dropoff_caution_cost: int = 85, dropoff_confirm_scans: int = 3,
        overhead_clearance_m: float = 1.5,
    ):
        self.cs = float(cell_size_m)  # side length of one square grid tile (m)
        self.nx = max(4, int(round(size_x_m / self.cs)))  # grid width in tiles along x
        self.ny = max(4, int(round(size_y_m / self.cs)))  # grid height in tiles along y
        self.min_points = max(1, int(min_points_per_cell))  # min effective weight before a tile leaves unknown (-1)
        self.max_hits = max(1.0, float(max_hits_per_cell))  # rolling confidence cap (temporal memory window)
        self.free_slope_deg = float(free_slope_deg)  # slopes below this score 0 (free)
        self.max_slope_deg = max(self.free_slope_deg + 1.0, float(max_slope_deg))  # slopes at/above this score 100 (lethal)
        self.slope_cost_exp = max(0.5, float(slope_cost_exponent))  # >1 keeps mild slopes cheap and steep ramps costly
        self.max_step_m = float(max_step_m)  # vertical step or single-tile height span cutoff for lethal (m)
        self.overhead_m = max(0.5, float(overhead_clearance_m))  # returns this far above a tile's ground are overhead (m)
        self.max_roughness_m = max(1e-3, float(max_roughness_m))  # height std-dev cutoff for lethal rubble (m)
        # chassis self-mask half-extents (x, y) and height cap (z)
        self.self_x, self.self_y, self.self_z = float(self_filter_x_m), float(self_filter_y_m), float(self_filter_z_m)
        self.rolling = bool(rolling)  # when true, slides with rover; when false, locks origin for persistent global map
        self.max_range_m = max(1.0, float(max_range_m))  # hard horizontal range ceiling for accepted points (m)
        self.min_dynamic_range_m = min(self.max_range_m, max(1.0, float(min_dynamic_range_m)))  # floor when bumpy (m)
        self.confirm_range_m = max(0.5, float(confirm_range_m))  # max distance allowed to snap extremes or mark 100 lethal (m)
        self.range_weight_half_m = max(0.5, float(range_weight_half_m))  # half-weight distance r0 in 1/(1+(r/r0)^2) (m)
        self.tilt_rate_range_gain = max(0.0, float(tilt_rate_range_gain))  # range-shrinking sensitivity to roll/pitch rate (s/rad)
        self.dropoff_cost = int(np.clip(dropoff_caution_cost, 0, 99))  # soft caution cost for blind drop-off shadows (0 disables)
        self.dropoff_confirm_scans = max(1, int(dropoff_confirm_scans))  # consecutive empty-band scans before flagging a sector
        self._dropoff_n_sectors = 16  # 22.5-deg radial sectors (wide enough for non-repetitive L2 scans)
        self._sector_missing = np.zeros(self._dropoff_n_sectors, dtype=np.int32)
        self._last_robot_xy: Optional[Tuple[float, float]] = None
        self.origin_x: Optional[float] = None  # world x of the grid's bottom-left corner (snapped to cell_size_m)
        self.origin_y: Optional[float] = None  # world y of the grid's bottom-left corner (snapped to cell_size_m)
        self._reset_arrays()

    def _reset_arrays(self):
        shape = (self.ny, self.nx)
        self.hits = np.zeros(shape, dtype=np.float32)
        self.z_mean = np.zeros(shape, dtype=np.float32)
        self.z_sq_mean = np.zeros(shape, dtype=np.float32)
        self.z_min = np.full(shape, np.inf, dtype=np.float32)
        self.z_max = np.full(shape, -np.inf, dtype=np.float32)
        self.min_obs_range = np.full(shape, np.inf, dtype=np.float32)  # closest horizontal scan distance per tile (m)
        self._sector_missing = np.zeros(self._dropoff_n_sectors, dtype=np.int32)

    def _update_dropoff_sectors(self, pts: np.ndarray, r_xy: np.ndarray, rx: float, ry: float, rz: float):
        """Detect radial sectors with near ground (0.65..2.1 m) but missing outer ground (2.1..4.5 m)."""
        n = self._dropoff_n_sectors
        ang = np.arctan2(pts[:, 1] - ry, pts[:, 0] - rx)
        sec = np.floor(((ang + math.pi) / (2.0 * math.pi)) * n).astype(np.int32) % n
        dz = pts[:, 2] - rz
        # 2.1..4.5 m catches ring -9.6 deg (~3.1 m on flat ground) and gentle ramps, but empties over rounded crests
        near_gnd = (r_xy >= 0.65) & (r_xy <= 2.10) & (dz >= -0.60) & (dz <= 0.60)
        near_wall = (r_xy >= 0.65) & (r_xy <= 2.10) & (dz > 0.60)
        mid_gnd = (r_xy > 2.10) & (r_xy <= 4.50) & (dz >= -0.60) & (dz <= 1.80)
        has_near = np.bincount(sec[near_gnd], minlength=n) > 0
        has_wall = np.bincount(sec[near_wall], minlength=n) > 0
        has_mid = np.bincount(sec[mid_gnd], minlength=n) > 0
        # only flag drop-off shadow when near ground is visible without a wall blocking line-of-sight
        missing = has_near & (~has_wall) & (~has_mid)
        self._sector_missing = np.where(missing, self._sector_missing + 1, 0)

    def effective_range(self, tilt_rate_rad_s: float = 0.0) -> float:
        """Compute active horizontal range limit shrunk by rapid roll/pitch motion."""
        # ignore <= 0.05 rad/s (~3 deg/s) IMU bias/noise floor during smooth driving
        excess = max(0.0, abs(float(tilt_rate_rad_s)) - 0.05)
        r = self.max_range_m / (1.0 + self.tilt_rate_range_gain * excess)
        return max(self.min_dynamic_range_m, min(self.max_range_m, r))

    def clear(self):
        """Forget every tile; the next update() centers a new grid on the rover."""
        self.origin_x = self.origin_y = None
        self._reset_arrays()

    def _recenter(self, rx: float, ry: float):
        # snap grid origin to cell multiples so cells stay aligned while rolling
        new_ox = math.floor((rx - 0.5 * self.nx * self.cs) / self.cs) * self.cs
        new_oy = math.floor((ry - 0.5 * self.ny * self.cs) / self.cs) * self.cs
        if self.origin_x is None or self.origin_y is None:
            self.origin_x, self.origin_y = new_ox, new_oy
            return
        if not self.rolling:
            return

        dx = int(round((new_ox - self.origin_x) / self.cs))
        dy = int(round((new_oy - self.origin_y) / self.cs))
        if dx == 0 and dy == 0:
            return
        self.origin_x, self.origin_y = new_ox, new_oy

        if abs(dx) >= self.nx or abs(dy) >= self.ny:
            self._reset_arrays()
            return

        src_x0, src_x1 = max(0, dx), min(self.nx, self.nx + dx)
        dst_x0, dst_x1 = max(0, -dx), min(self.nx, self.nx - dx)
        src_y0, src_y1 = max(0, dy), min(self.ny, self.ny + dy)
        dst_y0, dst_y1 = max(0, -dy), min(self.ny, self.ny - dy)

        for name, fill in (
            ('hits', 0.0), ('z_mean', 0.0), ('z_sq_mean', 0.0),
            ('z_min', np.inf), ('z_max', -np.inf), ('min_obs_range', np.inf),
        ):
            old = getattr(self, name)
            fresh = np.full((self.ny, self.nx), fill, dtype=np.float32)
            fresh[dst_y0:dst_y1, dst_x0:dst_x1] = old[src_y0:src_y1, src_x0:src_x1]
            setattr(self, name, fresh)

    def update(self, pts_xyz: np.ndarray, robot_xyz: Tuple[float, float, float], tilt_rate_rad_s: float = 0.0):
        """Ingest Nx3 points in the map/odom frame and update rolling cell stats."""
        rx, ry, rz = robot_xyz
        self._recenter(rx, ry)
        if pts_xyz.size == 0:
            return

        pts = np.asarray(pts_xyz, dtype=np.float64)
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        if pts.shape[0] == 0:
            return
        # mask out rover chassis footprint and points past the tilt-adjusted horizontal range
        r_xy = np.hypot(pts[:, 0] - rx, pts[:, 1] - ry)
        in_self = (
            (np.abs(pts[:, 0] - rx) <= self.self_x)
            & (np.abs(pts[:, 1] - ry) <= self.self_y)
            & (pts[:, 2] <= rz + self.self_z)
        )
        keep = (~in_self) & (r_xy <= self.effective_range(tilt_rate_rad_s))
        pts, r_xy = pts[keep], r_xy[keep]
        self._last_robot_xy = (float(rx), float(ry))
        if pts.shape[0] == 0:
            return
        if self.dropoff_cost > 0:
            self._update_dropoff_sectors(pts, r_xy, rx, ry, rz)

        gx = np.floor((pts[:, 0] - self.origin_x) / self.cs).astype(np.int32)  # grid tile index per point
        gy = np.floor((pts[:, 1] - self.origin_y) / self.cs).astype(np.int32)
        in_grid = (gx >= 0) & (gx < self.nx) & (gy >= 0) & (gy < self.ny)
        if not np.any(in_grid):
            return

        flat = gy[in_grid] * self.nx + gx[in_grid]
        z = pts[in_grid, 2]
        r_in = r_xy[in_grid]
        keep = self._drop_overhead(flat, z, float(rz))
        flat, z, r_in = flat[keep], z[keep], r_in[keep]
        # inverse-distance confidence weight so close scans rapidly override older far grazing hits
        w_pt = 1.0 / (1.0 + (r_in / self.range_weight_half_m) ** 2)
        n_cells = self.ny * self.nx

        scan_w = np.bincount(flat, weights=w_pt, minlength=n_cells).astype(np.float32)
        touched = scan_w > 0
        scan_sum = np.bincount(flat, weights=w_pt * z, minlength=n_cells).astype(np.float32)
        scan_sq = np.bincount(flat, weights=w_pt * z * z, minlength=n_cells).astype(np.float32)
        scan_min = np.full(n_cells, np.inf, dtype=np.float32)
        scan_max = np.full(n_cells, -np.inf, dtype=np.float32)
        scan_rmin = np.full(n_cells, np.inf, dtype=np.float32)
        np.minimum.at(scan_min, flat, z.astype(np.float32))
        np.maximum.at(scan_max, flat, z.astype(np.float32))
        np.minimum.at(scan_rmin, flat, r_in.astype(np.float32))

        hits_f, zm_f, zsq_f = self.hits.ravel(), self.z_mean.ravel(), self.z_sq_mean.ravel()
        zmin_f, zmax_f, rmin_f = self.z_min.ravel(), self.z_max.ravel(), self.min_obs_range.ravel()

        close_hit = scan_rmin[touched] <= self.confirm_range_m
        # on a tile's first close-range scan, drop stale far-only stats so noisy far history
        # cannot briefly flash lethal (100) before healing
        first_close = close_hit & (rmin_f[touched] > self.confirm_range_m)
        w_old = np.where(first_close, 0.0, np.minimum(hits_f[touched], self.max_hits))
        w_new = scan_w[touched]
        w_tot = w_old + w_new
        old_h = (hits_f[touched] > 0) & (~first_close)
        zm_f[touched] = (w_old * zm_f[touched] + scan_sum[touched]) / w_tot
        zsq_f[touched] = (w_old * zsq_f[touched] + scan_sq[touched]) / w_tot
        rmin_f[touched] = np.minimum(rmin_f[touched], scan_rmin[touched])
        # snap min/max immediately only for close confirmed hits; far hits blend gently so single
        # grazing outliers during downhill pitching cannot latch flat ground lethal
        zmin_cur = np.where(old_h, zmin_f[touched], scan_min[touched])
        zmax_cur = np.where(old_h, zmax_f[touched], scan_max[touched])
        zmin_f[touched] = np.where(
            close_hit & (scan_min[touched] < zmin_cur),
            scan_min[touched],
            (w_old * zmin_cur + w_new * scan_min[touched]) / w_tot,
        )
        zmax_f[touched] = np.where(
            close_hit & (scan_max[touched] > zmax_cur),
            scan_max[touched],
            (w_old * zmax_cur + w_new * scan_max[touched]) / w_tot,
        )
        hits_f[touched] = np.minimum(w_tot, self.max_hits)

    def _drop_overhead(self, flat: np.ndarray, z: np.ndarray, rz: float) -> np.ndarray:
        """Return a mask of points that are not overhead (branch, bridge) above ground seen in the same tile.

        Nothing within overhead_m of the rover's own height counts as overhead, so a tile whose stored
        ground is too low (stray returns, ledge, SLAM height drift) cannot hide what stands there now.
        """
        cells, idx = np.unique(flat, return_inverse=True)
        low = np.full(cells.size, np.inf)
        np.minimum.at(low, idx, z)
        hits, zmean, zmin = self.hits.ravel()[cells], self.z_mean.ravel()[cells], self.z_min.ravel()[cells]
        # tiles that had only seen the overhead object so far: forget it now that there is ground below
        only_overhead = (hits > 0) & (zmin > np.maximum(low, rz) + self.overhead_m)
        self.hits.ravel()[cells[only_overhead]] = 0.0
        known = (hits >= 2.0) & ~only_overhead
        ground = np.maximum(np.minimum(low, np.where(known, zmean, np.inf)), rz)
        return z <= ground[idx] + self.overhead_m

    def compute_occupancy(self) -> np.ndarray:
        """Compute OccupancyGrid int8 values: -1 unknown, 0 free, 1-99 cost, 100 lethal."""
        valid = self.hits >= self.min_points
        z = self.z_mean
        # raw internal vertical span; only sheer walls (>= 1.5x max_step_m) are excluded from slope pairs
        # so smooth 15-20 deg ramps with +-2 cm LiDAR noise are not misclassified as vertical walls
        cell_span_raw = np.where(valid, self.z_max - self.z_min, 0.0)
        is_wall = valid & (cell_span_raw >= 1.5 * self.max_step_m)

        # edge-preserving 3x3 elevation smoothing for slope estimation: cuts single-cell +-2 cm LiDAR noise
        # by ~3x on smooth hills without blurring across sharp curbs/walls (ignores neighbors >= max_step_m away)
        smooth_m = valid & ~is_wall
        z_pad = np.pad(z, 1, mode='edge')
        m_pad = np.pad(smooth_m, 1, mode='constant')
        z_acc, w_acc = np.zeros_like(z), np.zeros_like(z)
        for dy in range(3):
            for dx in range(3):
                zn = z_pad[dy:dy + self.ny, dx:dx + self.nx]
                ok = m_pad[dy:dy + self.ny, dx:dx + self.nx] & (np.abs(zn - z) < self.max_step_m)
                z_acc += np.where(ok, zn, 0.0)
                w_acc += ok.astype(np.float32)
        z_smooth = np.where(w_acc > 0, z_acc / np.maximum(w_acc, 1.0), z)

        # local surface gradient along x and y using the nearest non-wall neighbor up to 4 cells
        # away (bridges sparse far-range LiDAR rings on hills without bleeding walls onto flat ground)
        def _axis_grad_and_step(arr_z: np.ndarray, raw_z: np.ndarray, arr_v: np.ndarray, axis: int):
            g, has_g, step = np.zeros_like(arr_z), np.zeros_like(arr_v), np.zeros_like(arr_z)
            smooth = arr_v & ~is_wall
            for k in range(1, 5):
                dist = k * self.cs
                sl_a = (slice(None), slice(None, -k)) if axis == 1 else (slice(None, -k), slice(None)) # pair every tile with another tile exactly k tiles away
                sl_b = (slice(None), slice(k, None)) if axis == 1 else (slice(k, None), slice(None))
                dz_p = arr_z[sl_b] - arr_z[sl_a] # change in height from a to b
                # 1-cell vertical step uses unsmoothed z so curbs, walls, and cliff lips stay sharp
                if k == 1:
                    dz_raw = raw_z[sl_b] - raw_z[sl_a]
                    pair_all = arr_v[sl_a] & arr_v[sl_b]
                    sa = np.zeros_like(arr_z); sa[sl_a] = np.where(pair_all & (dz_raw < 0), -dz_raw, 0.0)
                    sb = np.zeros_like(arr_z); sb[sl_b] = np.where(pair_all & (dz_raw > 0), dz_raw, 0.0)
                    step = np.maximum(sa, sb)
                # ignore wall cells and sheer steps when estimating smooth ground slope
                pair = smooth[sl_a] & smooth[sl_b] & (np.abs(dz_p) < (self.max_step_m if k == 1 else np.inf))
                vp = np.zeros_like(arr_v); vp[sl_a] = pair
                vm = np.zeros_like(arr_v); vm[sl_b] = pair
                dzp = np.zeros_like(arr_z); dzp[sl_a] = dz_p
                dzm = np.zeros_like(arr_z); dzm[sl_b] = dz_p
                both = vp & vm
                g_k = np.zeros_like(arr_z)
                g_k[vp & ~both] = dzp[vp & ~both] / dist
                g_k[vm & ~both] = dzm[vm & ~both] / dist
                g_k[both] = 0.5 * (dzp[both] + dzm[both]) / dist
                g[(vp | vm) & ~has_g] = g_k[(vp | vm) & ~has_g]
                has_g |= (vp | vm)
            return g, has_g, step

        gx, has_gx, step_x = _axis_grad_and_step(z_smooth, z, valid, axis=1)
        gy, has_gy, step_y = _axis_grad_and_step(z_smooth, z, valid, axis=0)
        grad_mag = np.hypot(gx, gy)
        slope_deg = np.degrees(np.arctan(grad_mag))
        max_dz = np.maximum(step_x, step_y)
        # subtract expected smooth-ramp rise across the tile diagonal before step-height check
        cell_span = np.maximum(0.0, cell_span_raw - self.cs * 1.414 * grad_mag)

        # height roughness residual (subtract expected smooth-slope variance across one cell)
        raw_var = np.maximum(0.0, self.z_sq_mean - z * z)
        slope_var = ((self.cs * grad_mag) ** 2) / 12.0
        roughness = np.sqrt(np.maximum(0.0, raw_var - slope_var))

        # power curve (>1) keeps gentle 5..10 deg hills cheap while steeply penalizing 15..21 deg climbs
        slope_norm = np.clip((slope_deg - self.free_slope_deg) / (self.max_slope_deg - self.free_slope_deg), 0.0, 1.0)
        slope_cost = 99.0 * (slope_norm ** self.slope_cost_exp)
        # ignore sub-25% roughness floor caused by normal LiDAR range noise on flat ground
        rough_free = 0.25 * self.max_roughness_m
        rough_cost = 99.0 * np.clip((roughness - rough_free) / (self.max_roughness_m - rough_free), 0.0, 1.0)
        cost = np.clip(np.rint(np.maximum(slope_cost, rough_cost)), 0, 99).astype(np.int8)

        lethal = (
            (slope_deg >= self.max_slope_deg) | (max_dz >= self.max_step_m)
            | (cell_span >= self.max_step_m) | (roughness >= self.max_roughness_m)
        )
        # cap tiles only seen beyond confirm_range_m at 95 (high cost, non-lethal) so distant noisy
        # scans never permanently wall off flat ground before the rover drives closer to verify
        confirmed = self.min_obs_range <= self.confirm_range_m
        cost[lethal] = np.where(confirmed[lethal], 100, 95)

        # require neighbors along both axes before marking a cell traversable so 1-cell contour
        # lines on walls or bluffs are never misclassified as flat; lethal cells always publish
        classified = valid & ((has_gx & has_gy) | lethal)
        grid = np.full((self.ny, self.nx), -1, dtype=np.int8)
        grid[classified] = cost[classified]
        # bleed soft caution into unobserved (-1) cells within ~0.9 m of confirmed lethal (100) walls/cliffs
        # so SmacPlanner2D stops treating blind pockets next to a steep cliff as flat (0) shortcuts
        if self.dropoff_cost > 0 and np.any(grid == 100):
            rad = max(1, int(round(0.90 / self.cs)))
            near_h = (grid == 100)
            for k in range(1, rad + 1):
                near_h[:, k:] |= (grid[:, :-k] == 100)
                near_h[:, :-k] |= (grid[:, k:] == 100)
            near_lethal = near_h.copy()
            for k in range(1, rad + 1):
                near_lethal[k:, :] |= near_h[:-k, :]
                near_lethal[:-k, :] |= near_h[k:, :]
            grid[(grid == -1) & near_lethal] = self.dropoff_cost
        # paint soft drop-off caution only onto unobserved (-1) cells in confirmed blind-crest sectors
        if self.dropoff_cost > 0 and self._last_robot_xy is not None:
            active = self._sector_missing >= self.dropoff_confirm_scans
            if np.any(active):
                rx, ry = self._last_robot_xy
                r_max = 4.2
                x0 = max(0, int(math.floor((rx - r_max - self.origin_x) / self.cs)))
                x1 = min(self.nx, int(math.ceil((rx + r_max - self.origin_x) / self.cs)))
                y0 = max(0, int(math.floor((ry - r_max - self.origin_y) / self.cs)))
                y1 = min(self.ny, int(math.ceil((ry + r_max - self.origin_y) / self.cs)))
                if x1 > x0 and y1 > y0:
                    cx = self.origin_x + (np.arange(x0, x1) + 0.5) * self.cs - rx
                    cy = self.origin_y + (np.arange(y0, y1) + 0.5) * self.cs - ry
                    xx, yy = np.meshgrid(cx, cy)
                    rc = np.hypot(xx, yy)
                    sc = np.floor(((np.arctan2(yy, xx) + math.pi) / (2.0 * math.pi)) * self._dropoff_n_sectors).astype(np.int32) % self._dropoff_n_sectors
                    sub = grid[y0:y1, x0:x1]
                    sub[(sub == -1) & (rc >= 2.1) & (rc <= r_max) & active[sc]] = self.dropoff_cost
        return grid


def read_xyz_from_pointcloud2(msg) -> np.ndarray:
    """Extract Nx3 float64 XYZ points from a sensor_msgs/PointCloud2 message."""
    n = int(msg.width) * int(msg.height)
    if n <= 0 or msg.point_step <= 0:
        return np.empty((0, 3), dtype=np.float64)
    offsets = {f.name: f.offset for f in msg.fields if f.name in ('x', 'y', 'z')}
    if len(offsets) < 3:
        return np.empty((0, 3), dtype=np.float64)
    dtype = np.dtype('>f4' if msg.is_bigendian else '<f4')
    raw = bytes(msg.data)
    count = min(n, len(raw) // msg.point_step)
    pts = np.empty((count, 3), dtype=np.float64)
    for col, axis in enumerate(('x', 'y', 'z')):
        pts[:, col] = np.ndarray(
            shape=(count,), dtype=dtype, buffer=raw, offset=offsets[axis], strides=(msg.point_step,)
        )
    return pts


def frame_shift(old_tf, new_tf, robot_xyz) -> Tuple[float, float]:
    """How far the grid frame moved between two (translation, rotation) grid <- local transforms.

    Returns (turn in degrees, shift at the rover in meters). robot_xyz is in the local frame.
    """
    (t0, r0), (t1, r1) = old_tf, new_tf
    robot = np.asarray(robot_xyz, dtype=np.float64)
    turn, shift = r1 @ r0.T, (r1 @ robot + t1) - (r0 @ robot + t0)
    return abs(math.degrees(math.atan2(turn[1, 0], turn[0, 0]))), float(np.hypot(*shift[:2]))


def main(args=None):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, PointCloud2
    from tf2_ros import Buffer, TransformListener

    class TraversabilityNode(Node):
        def __init__(self):
            super().__init__('traversability_node')
            for k, v in (
                ('arm_frames', ['upper_arm_link', 'forearm_link', 'wrist_link', 'tool_tip_link']),
                ('arm_mask_radius_m', 0.12), ('arm_tf_max_age_sec', 0.5),
                ('cloud_topic', '/lidar/points'), ('imu_topic', '/lidar/imu'),
                ('output_topic', '/terrain/traversability'),
                ('odom_frame', 'odom'), ('base_frame', 'base_footprint'), ('publish_rate_hz', 4.0),
                ('local_frame', 'odom'), ('realign_yaw_deg', 0.0), ('realign_shift_m', 0.0),
            ):
                self.declare_parameter(k, v)
            map_defaults = {
                'cell_size_m': 0.30, 'size_x_m': 36.0, 'size_y_m': 36.0,
                'min_points_per_cell': 1, 'max_hits_per_cell': 20.0,
                'free_slope_deg': 5.0, 'max_slope_deg': 22.0, 'slope_cost_exponent': 1.5,
                'max_step_m': 0.22, 'max_roughness_m': 0.08,
                'overhead_clearance_m': 1.5,
                'self_filter_x_m': 0.50, 'self_filter_y_m': 0.45, 'self_filter_z_m': 0.90,
                'rolling': True,
                'max_range_m': 12.0, 'min_dynamic_range_m': 4.5,
                'confirm_range_m': 7.0, 'range_weight_half_m': 4.0,
                'tilt_rate_range_gain': 5.0,
                'dropoff_caution_cost': 85, 'dropoff_confirm_scans': 3,
            }
            for k, v in map_defaults.items():
                self.declare_parameter(k, v)

            self.odom_frame = self.get_parameter('odom_frame').value
            self.base_frame = self.get_parameter('base_frame').value
            self.tmap = ElevationTraversabilityMap(**{k: self.get_parameter(k).value for k in map_defaults})
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.arm_mask = ArmMask(
                self.tf_buffer, *(self.get_parameter(k).value for k in ('arm_frames', 'arm_mask_radius_m', 'arm_tf_max_age_sec')))
            self.pending: deque = deque(maxlen=4)
            self.local_frame = self.get_parameter('local_frame').value
            self.realign_yaw = float(self.get_parameter('realign_yaw_deg').value)
            self.realign_shift = float(self.get_parameter('realign_shift_m').value)
            self.drawn_tf = None  # grid <- local transform the current tiles were drawn with
            self.has_data, self.last_stamp = False, None
            self._prev_up_vec: Optional[np.ndarray] = None  # last base up-vector for TF tilt-rate fallback
            self._prev_tf_sec: Optional[float] = None
            self._imu_peak_tilt_rate = 0.0  # peak 200 Hz IMU roll/pitch rate since last LiDAR scan (rad/s)
            self._tilt_rate_env = 0.0  # decaying peak-hold envelope so range stays tight while chassis settles

            # transient-local QoS works for both RViz Map display and Nav2 StaticLayer
            map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.grid_pub = self.create_publisher(OccupancyGrid, self.get_parameter('output_topic').value, map_qos)
            self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value, self._on_cloud, qos_profile_sensor_data)
            imu_topic = self.get_parameter('imu_topic').value
            if imu_topic:
                self.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
            self.create_timer(1.0 / max(0.5, float(self.get_parameter('publish_rate_hz').value)), self._publish_grid)

        def _on_imu(self, msg: Imu):
            # capture sharp roll/pitch jolts at 200 Hz that could slip between 10 Hz LiDAR scans
            gx, gy = float(msg.angular_velocity.x), float(msg.angular_velocity.y)
            if math.isfinite(gx) and math.isfinite(gy):
                rate = math.hypot(gx, gy)
                if rate > self._imu_peak_tilt_rate:
                    self._imu_peak_tilt_rate = rate

        def _lookup_se3(self, target: str, source: str, stamp: Time):
            if not source or source == target:
                return np.zeros(3), np.eye(3)
            tf = self.tf_buffer.lookup_transform(target, source, stamp)
            tr, q = tf.transform.translation, tf.transform.rotation
            rot = quat_to_rot([q.x, q.y, q.z, q.w])
            return None if rot is None else (np.array([tr.x, tr.y, tr.z], dtype=np.float64), rot)

        def _realigned(self, tf, robot_xyz):
            """Return (turn, shift) of the grid frame since the map was drawn if past a limit, else None."""
            turn, shift = frame_shift(self.drawn_tf, tf, robot_xyz)
            return (turn, shift) if (0.0 < self.realign_yaw < turn) or (0.0 < self.realign_shift < shift) else None

        def _fits_map(self, stamp: Time) -> bool:
            """Start the grid over when its frame jumped (GPS heading lock), so nothing is drawn twice.

            False = leave this scan out: TF blends from the old to the new frame during the jump, and a scan from
            that moment would be drawn somewhere in between.
            """
            if self.realign_yaw <= 0.0 and self.realign_shift <= 0.0:
                return True
            scan_tf = self._lookup_se3(self.odom_frame, self.local_frame, stamp)
            newest_tf = self._lookup_se3(self.odom_frame, self.local_frame, Time())
            robot = self._lookup_se3(self.local_frame, self.base_frame, stamp)
            if scan_tf is None or newest_tf is None or robot is None:
                return True
            if self.drawn_tf is None:
                self.drawn_tf = newest_tf
            moved = self._realigned(newest_tf, robot[0])
            if moved is not None:
                self.tmap.clear()
                self.drawn_tf = newest_tf
                self.get_logger().info(f'{self.odom_frame} frame moved {moved[0]:.1f} deg / {moved[1]:.1f} m, starting a new map')
            return self._realigned(scan_tf, robot[0]) is None

        def _on_cloud(self, msg: PointCloud2):
            self.pending.append(msg)
            self._drain_pending()

        def _drain_pending(self):
            # match each scan to its exact timestamped TF so rapid pitch/roll on hills never smears points
            still_waiting = deque(maxlen=self.pending.maxlen)
            while self.pending:
                msg = self.pending.popleft()
                stamp, cframe = Time.from_msg(msg.header.stamp), msg.header.frame_id
                have_cloud = (not cframe) or (cframe == self.odom_frame) or self.tf_buffer.can_transform(self.odom_frame, cframe, stamp)
                have_base = (self.base_frame == self.odom_frame) or self.tf_buffer.can_transform(self.odom_frame, self.base_frame, stamp)
                if not (have_cloud and have_base):
                    still_waiting.append(msg)
                    continue
                try:
                    cloud_tf = self._lookup_se3(self.odom_frame, cframe, stamp)
                    base_tf = self._lookup_se3(self.odom_frame, self.base_frame, stamp)
                    if base_tf is not None and not self._fits_map(stamp):
                        continue
                except Exception as exc:
                    self.get_logger().warn(f'TF lookup failed ({self.odom_frame} -> {cframe}): {exc}', throttle_duration_sec=2.0)
                    continue
                if cloud_tf is None or base_tf is None:
                    continue
                pts = read_xyz_from_pointcloud2(msg)
                pts = pts[np.all(np.isfinite(pts), axis=1)] if pts.shape[0] > 0 else pts
                pts = self.arm_mask.apply(pts, cframe, msg.header.stamp)
                if pts.shape[0] == 0:
                    continue
                t_c, r_c = cloud_tf
                t_b, r_b = base_tf
                stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                up_vec = r_b[:, 2]
                dt = 0.0 if self._prev_tf_sec is None else (stamp_sec - self._prev_tf_sec)
                tf_rate = up_vector_tilt_rate(self._prev_up_vec, up_vec, dt)
                self._prev_up_vec, self._prev_tf_sec = up_vec.copy(), stamp_sec
                # combine TF up-vector rate and 200 Hz IMU peak, with a 0.7 decay hold while settling
                raw_rate = max(tf_rate, self._imu_peak_tilt_rate)
                self._imu_peak_tilt_rate = 0.0
                self._tilt_rate_env = max(raw_rate, 0.7 * self._tilt_rate_env)
                self.tmap.update(
                    (pts @ r_c.T) + t_c,
                    (float(t_b[0]), float(t_b[1]), float(t_b[2])),
                    tilt_rate_rad_s=self._tilt_rate_env,
                )
                self.last_stamp, self.has_data = msg.header.stamp, True
            self.pending = still_waiting
            if not self.has_data and self.pending:
                self.get_logger().warn(
                    f'waiting for timestamped TF ({self.odom_frame} -> {self.pending[0].header.frame_id})',
                    throttle_duration_sec=2.0,
                )

        def _publish_grid(self):
            self._drain_pending()
            if not self.has_data or self.tmap.origin_x is None:
                return
            msg = OccupancyGrid()
            msg.header.stamp = self.last_stamp if self.last_stamp is not None else self.get_clock().now().to_msg()
            msg.header.frame_id = self.odom_frame
            msg.info.resolution = float(self.tmap.cs)
            msg.info.width, msg.info.height = int(self.tmap.nx), int(self.tmap.ny)
            msg.info.origin.position.x, msg.info.origin.position.y = float(self.tmap.origin_x), float(self.tmap.origin_y)
            msg.info.origin.orientation.w = 1.0
            msg.data = self.tmap.compute_occupancy().ravel().tolist()
            self.grid_pub.publish(msg)

    rclpy.init(args=args)
    node = TraversabilityNode()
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
