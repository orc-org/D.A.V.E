"""Launch Nav2 stack wired to /terrain/traversability and /cmd_vel_nav -> safety_stop."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_dir = get_package_share_directory('rover_slam')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    bt_xml = os.path.join(pkg_dir, 'config', 'navigate_to_pose_bt.xml')

    # rewrite use_sim_time across all Nav2 nodes from the launch argument
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={'use_sim_time': use_sim_time},
        convert_types=True,
    )
    # route every Nav2 velocity publisher through PR 5's safety_stop watchdog
    vel_remap = [('cmd_vel', '/cmd_vel_nav')]
    lifecycle_nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg_dir, 'config', 'nav2_params.yaml')),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[configured_params], remappings=vel_remap),
        Node(package='nav2_planner', executable='planner_server', output='screen',
             parameters=[configured_params]),
        Node(package='nav2_behaviors', executable='behavior_server', output='screen',
             parameters=[configured_params], remappings=vel_remap),
        Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen',
             parameters=[configured_params, {'default_nav_to_pose_bt_xml': bt_xml}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': use_sim_time, 'autostart': True, 'node_names': lifecycle_nodes}]),
    ])
