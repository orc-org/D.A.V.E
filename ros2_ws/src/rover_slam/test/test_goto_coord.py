import math
import pytest

from rover_slam.goto_coord import parse_cli_args, parse_coord_line, yaw_deg_to_quat


def test_yaw_deg_to_quat_matches_z_rotation():
    qx, qy, qz, qw = yaw_deg_to_quat(90.0)
    assert qx == 0.0 and qy == 0.0
    assert abs(qz - math.sqrt(0.5)) < 1e-6
    assert abs(qw - math.sqrt(0.5)) < 1e-6
    assert yaw_deg_to_quat(0.0) == (0.0, 0.0, 0.0, 1.0)


def test_parse_coord_line_variants_and_errors():
    assert parse_coord_line('12 0') == (12.0, 0.0, 0.0)
    assert parse_coord_line(' 4.5, -2.25, 45 ') == (4.5, -2.25, 45.0)
    assert parse_coord_line('q') is None
    assert parse_coord_line('exit') is None
    with pytest.raises(ValueError):
        parse_coord_line('12')
    with pytest.raises(ValueError):
        parse_coord_line('nan 0')


def test_parse_cli_args_one_shot_and_interactive():
    a = parse_cli_args(['12', '0', '--yaw', '45', '--frame', 'map'])
    assert a.coords == ['12', '0'] and a.yaw == 45.0 and a.frame == 'map'
    b = parse_cli_args([])
    assert b.coords == [] and b.frame == 'odom'
    with pytest.raises(SystemExit):
        parse_cli_args(['12'])
