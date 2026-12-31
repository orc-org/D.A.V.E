"""Verify simulated PoE PTZ and wrist cameras in rover.urdf.xacro match physical_params.yaml."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
import xacro


def _load_sensor_params() -> dict:
    params_path = Path(get_package_share_directory('rover_description')) / 'config' / 'physical_params.yaml'
    with open(params_path, encoding='utf-8') as params_file:
        return yaml.safe_load(params_file)['sensors']


def _render_urdf(**mappings) -> ET.Element:
    xacro_path = Path(get_package_share_directory('rover_description')) / 'urdf' / 'rover.urdf.xacro'
    str_mappings = {key: ('true' if value else 'false') for key, value in mappings.items()}
    xml_str = xacro.process_file(str(xacro_path), mappings=str_mappings).toxml()
    return ET.fromstring(xml_str)


def _joint_origin_xyz(joint_elem: ET.Element):
    origin = joint_elem.find('origin')
    return tuple(float(coord) for coord in origin.attrib['xyz'].split()) if origin is not None else (0.0, 0.0, 0.0)


def _joint_origin_rpy(joint_elem: ET.Element):
    origin = joint_elem.find('origin')
    return tuple(float(angle) for angle in origin.attrib['rpy'].split()) if origin is not None else (0.0, 0.0, 0.0)


def test_default_urdf_excludes_ptz_and_wrist_cameras():
    # default configuration keeps SLAM RGB-D camera and leaves PTZ/wrist cameras off
    root = _render_urdf()
    link_names = {link.attrib['name'] for link in root.findall('link')}
    joint_names = {joint.attrib['name'] for joint in root.findall('joint')}

    assert 'camera_link' in link_names
    assert 'camera_optical_frame' in link_names
    assert 'front_ptz_tilt_link' not in link_names
    assert 'rear_ptz_tilt_link' not in link_names
    assert 'wrist_camera_link' not in link_names
    assert 'front_ptz_pan_joint' not in joint_names
    assert 'wrist_camera_joint' not in joint_names


def test_ptz_cameras_add_2dof_joints_optical_frames_and_plugins():
    sensor_params = _load_sensor_params()
    root = _render_urdf(enable_ptz_cameras=True)
    joints = {joint.attrib['name']: joint for joint in root.findall('joint')}
    links = {link.attrib['name'] for link in root.findall('link')}

    pan_limit_rad = math.radians(float(sensor_params['ptz_pan_limit_deg']))
    tilt_min_rad = math.radians(float(sensor_params['ptz_tilt_min_deg']))
    tilt_max_rad = math.radians(float(sensor_params['ptz_tilt_max_deg']))

    for prefix, expected_yaw in (
        ('front_ptz', float(sensor_params['front_ptz_yaw_rad'])),
        ('rear_ptz', float(sensor_params['rear_ptz_yaw_rad'])),
    ):
        assert f'{prefix}_camera_optical_frame' in links

        base_joint = joints[f'{prefix}_base_joint']
        assert base_joint.find('parent').attrib['link'] == 'base_link'
        assert math.isclose(_joint_origin_rpy(base_joint)[2], expected_yaw, abs_tol=1e-4)

        pan_joint = joints[f'{prefix}_pan_joint']
        assert pan_joint.attrib['type'] == 'revolute'
        assert pan_joint.find('axis').attrib['xyz'] == '0 0 1'
        pan_limits = pan_joint.find('limit').attrib
        assert math.isclose(float(pan_limits['lower']), -pan_limit_rad, abs_tol=1e-4)
        assert math.isclose(float(pan_limits['upper']), pan_limit_rad, abs_tol=1e-4)

        tilt_joint = joints[f'{prefix}_tilt_joint']
        assert tilt_joint.attrib['type'] == 'revolute'
        assert tilt_joint.find('axis').attrib['xyz'] == '0 1 0'
        tilt_limits = tilt_joint.find('limit').attrib
        assert math.isclose(float(tilt_limits['lower']), tilt_min_rad, abs_tol=1e-4)
        assert math.isclose(float(tilt_limits['upper']), tilt_max_rad, abs_tol=1e-4)

        # verify standard ROS optical frame rotation (-pi/2, 0, -pi/2)
        optical_rpy = _joint_origin_rpy(joints[f'{prefix}_camera_optical_joint'])
        assert math.isclose(optical_rpy[0], -math.pi / 2.0, abs_tol=1e-4)
        assert math.isclose(optical_rpy[1], 0.0, abs_tol=1e-4)
        assert math.isclose(optical_rpy[2], -math.pi / 2.0, abs_tol=1e-4)

    sensor_topics = {
        sensor.findtext('topic')
        for gazebo_tag in root.findall('gazebo')
        for sensor in gazebo_tag.findall('sensor')
    }
    assert 'camera/front_ptz/image' in sensor_topics
    assert 'camera/rear_ptz/image' in sensor_topics

    controller_topics = {
        plugin.findtext('topic')
        for gazebo_tag in root.findall('gazebo')
        for plugin in gazebo_tag.findall('plugin')
        if plugin.attrib.get('name') == 'ignition::gazebo::systems::JointPositionController'
    }
    for expected_topic in (
        '/camera/front_ptz/pan/cmd_pos',
        '/camera/front_ptz/tilt/cmd_pos',
        '/camera/rear_ptz/pan/cmd_pos',
        '/camera/rear_ptz/tilt/cmd_pos',
    ):
        assert expected_topic in controller_topics


def test_wrist_camera_attaches_to_wrist_link_only_when_arm_enabled():
    sensor_params = _load_sensor_params()

    # arm disabled -> wrist camera must be omitted even if enable_wrist_camera is true
    no_arm_root = _render_urdf(enable_arm=False, enable_wrist_camera=True)
    assert 'wrist_camera_link' not in {link.attrib['name'] for link in no_arm_root.findall('link')}

    # arm enabled + wrist camera disabled -> wrist camera omitted
    arm_only_root = _render_urdf(enable_arm=True, enable_wrist_camera=False)
    assert 'wrist_camera_link' not in {link.attrib['name'] for link in arm_only_root.findall('link')}

    # arm enabled + wrist camera enabled -> attached to wrist_link with close near clip
    arm_wrist_root = _render_urdf(enable_arm=True, enable_wrist_camera=True)
    joints = {joint.attrib['name']: joint for joint in arm_wrist_root.findall('joint')}
    wrist_joint = joints['wrist_camera_joint']
    assert wrist_joint.find('parent').attrib['link'] == 'wrist_link'
    expected_xyz = (
        float(sensor_params['wrist_camera_x']),
        float(sensor_params['wrist_camera_y']),
        float(sensor_params['wrist_camera_z']),
    )
    for got_coord, expected_coord in zip(_joint_origin_xyz(wrist_joint), expected_xyz):
        assert math.isclose(got_coord, expected_coord, abs_tol=1e-4)

    wrist_optical_rpy = _joint_origin_rpy(joints['wrist_camera_optical_joint'])
    assert math.isclose(wrist_optical_rpy[0], -math.pi / 2.0, abs_tol=1e-4)
    assert math.isclose(wrist_optical_rpy[1], 0.0, abs_tol=1e-4)
    assert math.isclose(wrist_optical_rpy[2], -math.pi / 2.0, abs_tol=1e-4)

    wrist_sensors = [
        sensor
        for gazebo_tag in arm_wrist_root.findall('gazebo')
        for sensor in gazebo_tag.findall('sensor')
        if sensor.attrib.get('name') == 'wrist_camera'
    ]
    assert len(wrist_sensors) == 1
    assert wrist_sensors[0].findtext('topic') == 'camera/wrist/image'
    assert math.isclose(
        float(wrist_sensors[0].find('camera/clip/near').text),
        float(sensor_params['wrist_camera_near']),
        abs_tol=1e-4,
    )
