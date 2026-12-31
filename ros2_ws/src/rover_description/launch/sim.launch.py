import os
import xml.etree.ElementTree as ET
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _resolve_world(pkg_share: str, value: str) -> str:
    expanded = os.path.expanduser(value)
    if os.path.isfile(expanded):
        return os.path.abspath(expanded)
    worlds_dir = os.path.join(pkg_share, 'worlds')
    for name in (value, f'{value}.sdf'):
        candidate = os.path.join(worlds_dir, name)
        if os.path.isfile(candidate):
            return candidate
    raise RuntimeError(f"world '{value}' not found in {worlds_dir}")


def _world_name(sdf_path: str) -> str:
    try:
        root = ET.parse(sdf_path).getroot()
        elem = root if root.tag == 'world' else root.find('world')
        if elem is not None and elem.attrib.get('name'):
            return elem.attrib['name']
    except (ET.ParseError, OSError):
        pass
    return 'default'


def generate_launch_description():
    pkg_rover_description = get_package_share_directory('rover_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    # Wheel geometry from the file the URDF reads. No fallback: a missing file or key stops the launch,
    # and sim_sensor_bridge / rover_ekf refuse to start on a non-finite or non-positive value.
    with open(os.path.join(pkg_rover_description, 'config', 'physical_params.yaml'), encoding='utf-8') as f:
        dims = yaml.safe_load(f)['robot_dimensions']
    wheel_radius = float(dims['wheel_radius'])
    wheel_separation = 2.0 * float(dims['wheel_y_offset'])

    # launch configurations
    use_rviz = LaunchConfiguration('use_rviz')
    use_drive_node = LaunchConfiguration('use_drive_node')
    use_sim_stack = LaunchConfiguration('use_sim_stack')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # default world path (sdf for modern gazebo)
    default_world_path = os.path.join(pkg_rover_description, 'worlds', 'empty.sdf')

    # path to rviz config
    rviz_config_path = os.path.join(pkg_rover_description, 'rviz', 'default.rviz')

    def dynamic_sim_nodes(context):
        sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
        en_arm = _as_bool(LaunchConfiguration('enable_arm').perform(context))
        en_lidar = _as_bool(LaunchConfiguration('enable_lidar').perform(context))
        en_imu = _as_bool(LaunchConfiguration('enable_imu').perform(context))
        en_camera = _as_bool(LaunchConfiguration('enable_camera').perform(context))
        en_ptz_cameras = _as_bool(LaunchConfiguration('enable_ptz_cameras').perform(context))
        en_wrist_camera = _as_bool(LaunchConfiguration('enable_wrist_camera').perform(context))
        pub_odom_tf = _as_bool(LaunchConfiguration('publish_odom_tf').perform(context))
        gz_flags_val = LaunchConfiguration('gz_flags').perform(context).strip()
        world_path = _resolve_world(pkg_rover_description, LaunchConfiguration('world').perform(context).strip())
        w_name = _world_name(world_path)

        # expand xacro with requested sensor and tf toggles
        xacro_path = os.path.join(pkg_rover_description, 'urdf', 'rover.urdf.xacro')
        robot_description_raw = xacro.process_file(
            xacro_path,
            mappings={
                'enable_arm': 'true' if en_arm else 'false',
                'enable_lidar': 'true' if en_lidar else 'false',
                'enable_imu': 'true' if en_imu else 'false',
                'enable_camera': 'true' if en_camera else 'false',
                'enable_ptz_cameras': 'true' if en_ptz_cameras else 'false',
                'enable_wrist_camera': 'true' if en_wrist_camera else 'false',
                'publish_odom_tf': 'true' if pub_odom_tf else 'false',
            },
        ).toxml()

        gt_topic = f'/world/{w_name}/pose/info'
        bridge_args = [
            '/cmd_vel_sim@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            f'{gt_topic}@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
        ]
        if pub_odom_tf:
            bridge_args.append('/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V')
        bridge_remaps = [(gt_topic, '/sim/ground_truth_poses')]
        if en_arm:
            with open(os.path.join(pkg_rover_description, 'config', 'arm_config.yaml'), encoding='utf-8') as f:
                arm_joints = [str(j['name']) for j in yaml.safe_load(f).get('joints', [])]
            if 'gripper' in arm_joints:
                arm_joints.extend(['left_finger_joint', 'right_finger_joint'])
            # bridge ROS 2 Float64 joint setpoints -> Ignition Gazebo JointPositionController Double topics
            bridge_args.extend(f'/arm/{n}/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double' for n in arm_joints)
        if en_lidar:
            bridge_args.append('/lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked')
        if en_imu:
            bridge_args.append('/lidar/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU')
        if en_camera:
            bridge_args.extend([
                '/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            ])
            bridge_remaps.extend([
                ('/camera/image', '/camera/color/image'),
                ('/camera/depth_image', '/camera/depth/image'),
                ('/camera/camera_info', '/camera/color/camera_info'),
            ])
        if en_ptz_cameras:
            for ptz_name in ('front_ptz', 'rear_ptz'):
                bridge_args.extend([
                    f'/camera/{ptz_name}/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                    f'/camera/{ptz_name}/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                    f'/camera/{ptz_name}/pan/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
                    f'/camera/{ptz_name}/tilt/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
                ])
        if en_arm and en_wrist_camera:
            bridge_args.extend([
                '/camera/wrist/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/camera/wrist/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            ])

        actions = [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
                launch_arguments={'gz_args': f'{gz_flags_val} {world_path}'.strip()}.items(),
            ),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                output='screen',
                parameters=[{'robot_description': robot_description_raw, 'use_sim_time': sim_time}],
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-string', robot_description_raw, '-name', 'dave_rover', '-z', '0.25'],
                output='screen',
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                arguments=bridge_args,
                remappings=bridge_remaps,
                output='screen',
            ),
        ]
        if en_camera:
            actions.append(Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='depth_info_bridge',
                arguments=['/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo'],
                remappings=[('/camera/camera_info', '/camera/depth/camera_info')],
                output='screen',
            ))
        if en_arm:
            actions.extend([
                Node(
                    package='arm_controller',
                    executable='arm_coordinator',
                    name='arm_coordinator',
                    output='screen',
                    parameters=[{'use_sim_time': sim_time}],
                ),
                Node(
                    package='arm_controller',
                    executable='arm_hw_bridge',
                    name='arm_hw_bridge',
                    output='screen',
                    parameters=[{'use_sim_time': sim_time, 'backend': 'gazebo', 'initial_preset': 'stowed'}],
                ),
                Node(
                    package='arm_controller',
                    executable='mobile_manipulator',
                    name='mobile_manipulator',
                    output='screen',
                    parameters=[{'use_sim_time': sim_time}],
                ),
            ])
        return actions

    # rviz2 visualization
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz)
    )

    # drive node (from drive_package)
    drive_node = Node(
        package='drive_package',
        executable='drive_node',
        name='drive_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_drive_node)
    )

    # simulation drive bridge (reads /motor/* when drive_node runs, or /cmd_vel directly if use_drive_node:=false)
    sim_drive_bridge = Node(
        package='rover_description',
        executable='sim_drive_bridge.py',
        name='sim_drive_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'subscribe_cmd_vel': ParameterValue(
                PythonExpression(["'false' if '", use_drive_node, "'.lower() == 'true' else 'true'"]),
                value_type=bool,
            ),
        }],
    )

    # optional simulated autonomy sensor/state stack (sensor bridge -> rover_ekf -> NAVnode)
    sim_sensor_bridge = Node(
        package='rover_description',
        executable='sim_sensor_bridge.py',
        name='sim_sensor_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'wheel_radius': wheel_radius,
            'wheel_separation': wheel_separation,
            'datum_latitude': 51.46,
            'datum_longitude': -112.70,
        }],
        condition=IfCondition(use_sim_stack)
    )

    ekf_sim_node = Node(
        package='rover_ekf',
        executable='ekf_node',
        name='rover_ekf_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'wheel_radius': wheel_radius,
            'imu_yaw_offset_deg': 0.0,
            'datum_latitude': 51.46,
            'datum_longitude': -112.70,
            # Gazebo DiffDrive publishes odom -> base_footprint -> base_link; disable EKF TF broadcast in sim
            'publish_tf': False,
        }],
        condition=IfCondition(use_sim_stack)
    )

    nav_sim_node = Node(
        package='navigation_system',
        executable='NAVnode',
        name='NAVnode',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'use_gps_fix_topic': True,
            'gps_fix_topic': '/gps/fix',
        }],
        condition=IfCondition(use_sim_stack)
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock from Gazebo'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 along with Gazebo'
        ),
        DeclareLaunchArgument(
            'use_drive_node',
            default_value='true',
            description='Start drive_node and simulation bridge to control the rover'
        ),
        DeclareLaunchArgument(
            'use_sim_stack',
            default_value='false',
            description='Start sim_sensor_bridge, rover_ekf (publish_tf:=false), and NAVnode (use_gps_fix_topic:=true)'
        ),
        DeclareLaunchArgument(
            'gz_flags',
            default_value='-r',
            description="Gazebo flags: '-r' (GUI) or '-r -s --headless-rendering' (server only)"
        ),
        DeclareLaunchArgument(
            'enable_arm',
            default_value='false',
            description='Attach front-mounted robotic arm in Gazebo (default false keeps SLAM LiDAR FOV clear)'
        ),
        DeclareLaunchArgument('enable_lidar', default_value='true', description='Enable simulated 3D LiDAR'),
        DeclareLaunchArgument('enable_imu', default_value='true', description='Enable simulated LiDAR IMU'),
        DeclareLaunchArgument('enable_camera', default_value='true', description='Enable simulated RGB-D camera'),
        DeclareLaunchArgument(
            'enable_ptz_cameras',
            default_value='false',
            description='Enable simulated front and rear 2-DOF PoE PTZ cameras'
        ),
        DeclareLaunchArgument(
            'enable_wrist_camera',
            default_value='true',
            description='Enable simulated wrist USB camera when enable_arm:=true'
        ),
        DeclareLaunchArgument(
            'publish_odom_tf',
            default_value='true',
            description='Bridge Gazebo DiffDrive odom -> base_footprint TF (set false when SLAM owns odom TF)',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='World preset name in worlds/ (e.g. empty, slam_yard) or path to SDF file'
        ),

        OpaqueFunction(function=dynamic_sim_nodes),
        rviz_node,
        drive_node,
        sim_drive_bridge,
        sim_sensor_bridge,
        ekf_sim_node,
        nav_sim_node,
    ])
