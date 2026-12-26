import math
import pytest

from rover_slam.goto_coord import (
    parse_cli_args, parse_coord_line, parse_goal_line, validate_gps_coords, yaw_deg_to_quat,
)


def test_yaw_deg_to_quat_matches_z_rotation():
    qx, qy, qz, qw = yaw_deg_to_quat(90.0)
    assert qx == 0.0 and qy == 0.0
    assert abs(qz - math.sqrt(0.5)) < 1e-6
    assert abs(qw - math.sqrt(0.5)) < 1e-6
    assert yaw_deg_to_quat(0.0) == (0.0, 0.0, 0.0, 1.0)


def test_parse_coord_and_gps_goal_lines():
    assert parse_coord_line('12 0') == (12.0, 0.0, 0.0)
    assert parse_coord_line(' 4.5, -2.25, 45 ') == (4.5, -2.25, 45.0)
    assert parse_coord_line('q') is None
    assert parse_goal_line('gps 51.4601 -112.6998 90') == ('gps', 51.4601, -112.6998, 90.0)
    assert parse_goal_line('3.5, 1.0') == ('xy', 3.5, 1.0, 0.0)
    assert parse_goal_line('exit') is None
    with pytest.raises(ValueError):
        parse_coord_line('12')
    with pytest.raises(ValueError):
        parse_coord_line('nan 0')
    with pytest.raises(ValueError):
        validate_gps_coords(95.0, -112.7)
    with pytest.raises(ValueError):
        parse_goal_line('gps 51.46 200.0')


def test_parse_cli_args_one_shot_gps_and_interactive():
    a = parse_cli_args(['12', '0', '--yaw', '45', '--frame', 'odom'])
    assert a.coords == ['12', '0'] and a.yaw == 45.0 and a.frame == 'odom' and not a.gps
    g = parse_cli_args(['--gps', '51.4601', '-112.6998'])
    assert g.gps and g.coords == ['51.4601', '-112.6998']
    b = parse_cli_args([])
    assert b.coords == [] and b.frame == 'map'
    with pytest.raises(SystemExit):
        parse_cli_args(['12'])
    with pytest.raises(SystemExit):
        parse_cli_args(['--gps'])
