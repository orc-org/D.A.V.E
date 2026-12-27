"""Verify rover_arm.xacro URDF geometry and joint limits stay synced with arm_config.yaml."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import xacro

from arm_controller.arm_config import load_arm_config
from arm_controller.arm_kinematics import ArmKinematics


def _render_urdf(enable_arm: bool) -> ET.Element:
    xacro_path = Path(get_package_share_directory('rover_description')) / 'urdf' / 'rover.urdf.xacro'
    xml_str = xacro.process_file(str(xacro_path), mappings={'enable_arm': 'true' if enable_arm else 'false'}).toxml()
    return ET.fromstring(xml_str)


def _xyz(joint_elem: ET.Element):
    origin = joint_elem.find('origin')
    return tuple(float(v) for v in origin.attrib['xyz'].split()) if origin is not None else (0.0, 0.0, 0.0)


def test_urdf_arm_disabled_by_default_excludes_arm_joints():
    root = _render_urdf(enable_arm=False)
    names = {j.attrib['name'] for j in root.findall('joint')}
    assert 'shoulder_pitch' not in names and 'elbow_pitch' not in names


def test_urdf_arm_matches_arm_config_yaml():
    cfg = load_arm_config()
    root = _render_urdf(enable_arm=True)
    joints = {j.attrib['name']: j for j in root.findall('joint')}

    # base mount offset and tool_tip offset match arm_config.yaml
    for got, exp in zip(_xyz(joints['arm_base_joint']), cfg.base_mount_xyz):
        assert math.isclose(got, exp, abs_tol=1e-4)
    for got, exp in zip(_xyz(joints['tool_tip_joint']), cfg.tool_tip_xyz):
        assert math.isclose(got, exp, abs_tol=1e-4)

    # every configured joint matches URDF type, origin, axis, limits, effort, and velocity
    for jc in cfg.joints:
        elem = joints[jc.name]
        assert elem.attrib['type'] == jc.joint_type
        for got, exp in zip(_xyz(elem), jc.xyz):
            assert math.isclose(got, exp, abs_tol=1e-4)
        ax = tuple(float(v) for v in elem.find('axis').attrib['xyz'].split())
        for got, exp in zip(ax, jc.axis):
            assert math.isclose(got, exp, abs_tol=1e-4)
        lim = elem.find('limit').attrib
        assert math.isclose(float(lim['lower']), jc.min_pos, abs_tol=1e-4)
        assert math.isclose(float(lim['upper']), jc.max_pos, abs_tol=1e-4)
        assert math.isclose(float(lim['velocity']), jc.max_vel, abs_tol=1e-4)
        assert math.isclose(float(lim['effort']), jc.max_torque_nm, abs_tol=1e-4)

    # zero-pose tip position from summing URDF chain origins equals ArmKinematics.tool_position({})
    urdf_tip_x = sum(_xyz(joints[n])[0] for n in ('arm_base_joint', 'shoulder_pitch', 'elbow_pitch', 'wrist_roll', 'tool_tip_joint'))
    kin_x, _, _ = ArmKinematics(cfg).tool_position({})
    assert math.isclose(urdf_tip_x, kin_x, abs_tol=1e-4)
