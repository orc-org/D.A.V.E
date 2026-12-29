import ast
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]


def test_nav2_params_contract():
    cfg = yaml.safe_load((PKG_ROOT / 'config' / 'nav2_params.yaml').read_text(encoding='utf-8'))
    assert cfg['bt_navigator']['ros__parameters']['global_frame'] == 'map'
    assert cfg['bt_navigator']['ros__parameters']['robot_base_frame'] == 'base_footprint'
    planner = cfg['planner_server']['ros__parameters']['GridBased']
    assert planner['plugin'] == 'nav2_smac_planner/SmacPlanner2D'
    assert planner['allow_unknown'] is True
    assert planner['cost_travel_multiplier'] >= 10.0
    ctrl = cfg['controller_server']['ros__parameters']['FollowPath']
    assert ctrl['plugin'] == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert ctrl['use_rotate_to_heading'] is True
    assert ctrl['max_angular_accel'] >= 10.0
    assert ctrl['use_cost_regulated_linear_velocity_scaling'] is False

    expected = {
        'global_costmap': ('map', '/terrain/traversability_global'),
        'local_costmap': ('odom', '/terrain/traversability'),
    }
    for cmap_name, (frame, topic) in expected.items():
        p = cfg[cmap_name][cmap_name]['ros__parameters']
        assert p['global_frame'] == frame
        assert p['robot_base_frame'] == 'base_footprint'
        assert p['trinary_costmap'] is False
        assert p['static_layer']['map_topic'] == topic
        assert p['static_layer']['map_subscribe_transient_local'] is True
        assert p['static_layer']['footprint_clearing_enabled'] is True


    g_p = cfg['global_costmap']['global_costmap']['ros__parameters']
    l_p = cfg['local_costmap']['local_costmap']['ros__parameters']
    # global radius must exceed tile size to seal 1-tile cracks; local stays tighter for controller margin
    assert g_p['robot_radius'] > g_p['resolution']
    assert l_p['robot_radius'] < g_p['robot_radius']


def test_nav2_launch_remaps_cmd_vel_and_loads_custom_bt():
    src = (PKG_ROOT / 'launch' / 'nav2.launch.py').read_text(encoding='utf-8')
    ast.parse(src)
    assert "'/cmd_vel_nav'" in src
    assert 'lifecycle_manager_navigation' in src
    assert 'navigate_to_pose_bt.xml' in src
    assert 'default_nav_to_pose_bt_xml' in src

    tree = ET.parse(PKG_ROOT / 'config' / 'navigate_to_pose_bt.xml')
    backup = tree.find('.//BackUp')
    assert backup is not None
    assert float(backup.attrib['backup_speed']) >= 0.25
    assert float(backup.attrib['backup_dist']) >= 0.50
