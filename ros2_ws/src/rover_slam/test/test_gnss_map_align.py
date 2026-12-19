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
