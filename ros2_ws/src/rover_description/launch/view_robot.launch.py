import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_description')
    use_rviz = LaunchConfiguration('use_rviz')
    enable_arm = LaunchConfiguration('enable_arm')
    arm_preset = LaunchConfiguration('arm_preset')

    xacro_path = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'default.rviz')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_path, ' enable_arm:=', enable_arm]), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz2 GUI'),
        DeclareLaunchArgument('enable_arm', default_value='true', description='Attach front-mounted robotic arm'),
        DeclareLaunchArgument(
            'arm_preset', default_value='ready',
            description="Initial arm preview pose: 'stowed', 'ready', 'ground_pickup', 'zero', 'demo', or 'custom'",
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='preview_odom_tf',
            arguments=['--frame-id', 'odom', '--child-frame-id', 'base_footprint'],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rover_description',
            executable='arm_pose_preview.py',
            name='arm_pose_preview',
            parameters=[{'enable_arm': enable_arm, 'preset': arm_preset}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_path],
            condition=IfCondition(use_rviz),
        ),
    ])
