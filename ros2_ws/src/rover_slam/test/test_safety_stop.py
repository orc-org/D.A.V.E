import inspect
import math
from pathlib import Path

import numpy as np
import yaml

from rover_slam.safety_stop import SafetyStopFilter, tilt_deg_from_quat


def _healthy_filter() -> SafetyStopFilter:
    cfg = Path(__file__).resolve().parents[1] / 'config' / 'safety_stop.yaml'
    params = yaml.safe_load(cfg.read_text(encoding='utf-8'))['safety_stop']['ros__parameters']
    keys = [k for k in inspect.signature(SafetyStopFilter.__init__).parameters if k != 'self']
    params['min_scan_points'] = 1  # the hand-made clouds below only have a few points
    filt = SafetyStopFilter(**{k: params[k] for k in keys})
    filt.update_health(True, now_sec=10.0)
    # flat ground points well below corridor z_min (-0.35 m)
    ground = np.array([[0.8, 0.0, -0.55]] * 10)
    filt.update_lidar(ground, now_sec=10.0)
    filt.update_tilt([0.0, 0.0, 0.0, 1.0])
    return filt


def test_clear_passes_velocity_through():
    filt = _healthy_filter()
    vx, wz, stopped, reason = filt.filter_cmd(0.5, 0.2, now_sec=10.2)
    assert (vx, wz, stopped, reason) == (0.5, 0.2, False, '')


def test_front_and_rear_corridors_gate_directionally():
    filt = _healthy_filter()
    front_obs = np.array([[0.75, 0.10, 0.0]] * 6)
    filt.update_lidar(front_obs, now_sec=10.1)
    # forward blocked, but turning and reversing out stay allowed
    assert filt.filter_cmd(0.5, 0.3, now_sec=10.2)[:3] == (0.0, 0.3, True)
    assert filt.filter_cmd(-0.4, 0.0, now_sec=10.2)[:3] == (-0.4, 0.0, False)

    rear_obs = np.array([[-0.75, -0.10, 0.0]] * 6)
    filt.update_lidar(rear_obs, now_sec=10.3)
    assert filt.filter_cmd(-0.4, 0.2, now_sec=10.4)[:3] == (0.0, 0.2, True)
    assert filt.filter_cmd(0.4, 0.0, now_sec=10.4)[:3] == (0.4, 0.0, False)


def test_excessive_tilt_halts_all_motion():
    filt = _healthy_filter()
    # 35 deg roll around x-axis exceeds 28 deg cutoff
    rad = math.radians(35.0)
    q = [math.sin(rad / 2.0), 0.0, 0.0, math.cos(rad / 2.0)]
    assert abs(tilt_deg_from_quat(q) - 35.0) < 1e-3
    filt.update_tilt(q)
    vx, wz, stopped, reason = filt.filter_cmd(0.5, 0.4, now_sec=10.2)
    assert (vx, wz, stopped) == (0.0, 0.0, True) and 'tilt' in reason


def test_unhealthy_slam_or_stale_lidar_halts_all_motion():
    filt = _healthy_filter()
    filt.update_health(False, now_sec=10.2)
    assert filt.filter_cmd(0.5, 0.3, now_sec=10.3)[:3] == (0.0, 0.0, True)

    filt.update_health(True, now_sec=12.0)
    # LiDAR was last updated at t=10.0 (> 1.5 s stale)
    vx, wz, stopped, reason = filt.filter_cmd(0.5, 0.3, now_sec=12.0)
    assert (vx, wz, stopped) == (0.0, 0.0, True) and 'LiDAR' in reason


def test_crest_dropoff_caps_forward_speed_after_confirm_scans():
    filt = _healthy_filter()
    # _healthy_filter already fed 1 scan missing 1.0..3.6 m ground; 2nd scan still not confirmed
    near_only = np.array([[0.8, 0.0, -0.55]] * 10)
    filt.update_lidar(near_only, now_sec=10.1)
    assert filt.filter_cmd(0.75, 0.2, now_sec=10.1)[:3] == (0.75, 0.2, False)

    # 3rd consecutive scan missing forward ground triggers soft forward speed cap (not a hard stop)
    filt.update_lidar(near_only, now_sec=10.2)
    vx, wz, stopped, reason = filt.filter_cmd(0.75, 0.2, now_sec=10.2)
    assert (vx, wz, stopped) == (0.20, 0.2, False) and 'crest' in reason
    # reversing off the crest remains unrestricted
    assert filt.filter_cmd(-0.4, 0.0, now_sec=10.2)[:3] == (-0.4, 0.0, False)

    # pitched nose-up (-10 deg climbing uphill) suppresses crest slowdown so hill climbs keep full speed
    rad = math.radians(-10.0)
    filt.update_tilt([0.0, math.sin(rad / 2.0), 0.0, math.cos(rad / 2.0)])
    filt.update_lidar(near_only, now_sec=10.25)
    assert filt.filter_cmd(0.75, 0.2, now_sec=10.25) == (0.75, 0.2, False, '')
    filt.update_tilt([0.0, 0.0, 0.0, 1.0])

    # once ground returns appear in x=2.2..4.5 m, full forward speed resumes immediately
    flat_ahead = np.array([[3.0, 0.0, -0.55]] * 6)
    filt.update_lidar(flat_ahead, now_sec=10.3)
    assert filt.filter_cmd(0.75, 0.2, now_sec=10.3) == (0.75, 0.2, False, '')


def test_downhill_pitch_blocks_forward_but_allows_uphill_backup():
    filt = _healthy_filter()
    flat_ahead = np.array([[3.0, 0.0, -0.55]] * 6)
    filt.update_lidar(flat_ahead, now_sec=10.1)
    # +23 deg nose-down pitch locks both vx and wz (prevents gravity slide), while straight uphill backup stays allowed
    rad = math.radians(23.0)
    filt.update_tilt([0.0, math.sin(rad / 2.0), 0.0, math.cos(rad / 2.0)])
    vx, wz, stopped, reason = filt.filter_cmd(0.5, 0.3, now_sec=10.2)
    assert (vx, wz, stopped) == (0.0, 0.0, True) and 'downhill pitch' in reason
    assert filt.filter_cmd(0.0, 0.5, now_sec=10.2)[:3] == (0.0, 0.0, True)
    assert filt.filter_cmd(-0.3, 0.0, now_sec=10.2)[:3] == (-0.3, 0.0, False)

    # safe 18 deg descent (< max_downhill_pitch_deg = 22.5) passes through freely
    rad18 = math.radians(18.0)
    filt.update_tilt([0.0, math.sin(rad18 / 2.0), 0.0, math.cos(rad18 / 2.0)])
    assert filt.filter_cmd(0.5, 0.2, now_sec=10.25) == (0.5, 0.2, False, '')

    # even if momentum pushes nose-down pitch to 30 deg (>= max_tilt_deg), straight uphill backup escapes
    rad30 = math.radians(30.0)
    filt.update_tilt([0.0, math.sin(rad30 / 2.0), 0.0, math.cos(rad30 / 2.0)])
    assert filt.filter_cmd(0.3, 0.0, now_sec=10.3)[:3] == (0.0, 0.0, True)
    assert filt.filter_cmd(-0.3, 0.0, now_sec=10.3)[:3] == (-0.3, 0.0, False)

    # -23 deg nose-up climbing forward is allowed, while reversing tail-down is blocked
    rad_up = math.radians(-23.0)
    filt.update_tilt([0.0, math.sin(rad_up / 2.0), 0.0, math.cos(rad_up / 2.0)])
    assert filt.filter_cmd(0.5, 0.0, now_sec=10.4)[:3] == (0.5, 0.0, False)
    assert filt.filter_cmd(-0.3, 0.0, now_sec=10.4)[:3] == (0.0, 0.0, True)


def test_safe_breadcrumb_retreat_escapes_nose_down_tail_down_and_diagonal_tilt():
    filt = _healthy_filter()
    flat_ahead = np.array([[3.0, 0.0, -0.55]] * 6)
    filt.update_lidar(flat_ahead, now_sec=10.0)
    # record safe breadcrumbs along +x while flat on hilltop (x=0.0, 0.6, 1.2)
    q_flat = [0.0, 0.0, 0.0, 1.0]
    for i, x in enumerate((0.0, 0.6, 1.2)):
        filt.update_pose(x, 0.0, q_flat, now_sec=10.0 + 0.1 * i)
    assert len(filt.retreat.trail) == 3

    # slide nose-down (+25 deg) onto steep lip at (2.0, 0.3) -> reverses uphill and steers tail right (wz > 0)
    rad25 = math.radians(25.0)
    q_down = [0.0, math.sin(rad25 / 2.0), 0.0, math.cos(rad25 / 2.0)]
    filt.update_pose(2.0, 0.3, q_down, now_sec=10.4)
    vx, wz, stopped, reason = filt.filter_cmd(0.5, 0.0, now_sec=10.4)
    assert filt.retreat.active and not stopped and 'retreating' in reason
    assert vx < -0.25 and wz > 0.0  # safe spot (1.2, 0.0) is behind-right -> nose swings left (wz > 0) to pull tail right

    # rear obstacle during reverse retreat must still halt safely
    rear_obs = np.array([[-0.75, 0.0, 0.0]] * 6)
    filt.update_lidar(np.vstack([flat_ahead, rear_obs]), now_sec=10.5)
    assert filt.filter_cmd(0.5, 0.0, now_sec=10.5)[:3] == (0.0, 0.0, True)
    filt.update_lidar(flat_ahead, now_sec=10.6)

    # once back on safe ground near (1.2, 0.0) with low tilt, retreat exits cleanly
    filt.update_pose(1.3, 0.05, q_flat, now_sec=11.0)
    assert not filt.retreat.active
    assert filt.filter_cmd(0.5, 0.0, now_sec=11.0) == (0.5, 0.0, False, '')

    # tail-down (-29 deg >= max_tilt_deg) with safe spot ahead at (1.2, 0.0) drives forward uphill instead of freezing
    rad_m29 = math.radians(-29.0)
    q_tail_down = [0.0, math.sin(rad_m29 / 2.0), 0.0, math.cos(rad_m29 / 2.0)]
    filt.update_pose(0.4, 0.0, q_tail_down, now_sec=11.2)
    vx, wz, stopped, _ = filt.filter_cmd(-0.3, 0.0, now_sec=11.2)
    assert filt.retreat.active and not stopped and vx > 0.25

    # extreme rollover tilt (>= 38 deg) always hard-stops and aborts retreat
    rad40 = math.radians(40.0)
    filt.update_pose(0.4, 0.0, [0.0, math.sin(rad40 / 2.0), 0.0, math.cos(rad40 / 2.0)], now_sec=11.3)
    assert filt.filter_cmd(0.3, 0.0, now_sec=11.3)[:3] == (0.0, 0.0, True)
    assert not filt.retreat.active
