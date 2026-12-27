"""Launch live RViz visualization driven by arm_coordinator + arm_hw_bridge (mock_sim)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rover_share = get_package_share_directory('rover_description')
    use_rviz, backend, bb_host, initial_preset = LaunchConfiguration('use_rviz'), LaunchConfiguration('backend'), LaunchConfiguration('bb_host'), LaunchConfiguration('initial_preset')
    robot_description = ParameterValue(Command(['xacro ', os.path.join(rover_share, 'urdf', 'rover.urdf.xacro'), ' enable_arm:=true']), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true', description='Launch RViz2 GUI'),
        DeclareLaunchArgument('backend', default_value='mock_sim', description="Bridge backend: 'mock_sim' or 'udp'"),
        DeclareLaunchArgument('bb_host', default_value='', description='Optional BeagleBone host override (e.g. 127.0.0.1 for local mock-can)'),
        DeclareLaunchArgument('initial_preset', default_value='stowed', description='Startup preset from arm_config.yaml'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='preview_odom_tf',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_footprint']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='arm_controller', executable='arm_coordinator', name='arm_coordinator',
             output='screen', parameters=[{'initial_preset': initial_preset}]),
        Node(package='arm_controller', executable='arm_hw_bridge', name='arm_hw_bridge', output='screen',
             parameters=[{'backend': backend, 'bb_host': bb_host, 'initial_preset': initial_preset, 'publish_wheel_zeros': True}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(rover_share, 'rviz', 'default.rviz')], condition=IfCondition(use_rviz)),
    ])
