"""Unit tests for MobileManipulatorPlanner and MobileManipulatorNode safety and approach-then-reach flow."""

import json
import math
import pytest
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from arm_controller.arm_config import load_arm_config
from arm_controller.arm_kinematics import ArmKinematics
from arm_controller.mobile_manipulator_node import (
    MobileManipulatorNode, MobileManipulatorPlanner, choose_standoff_x, roll_yaw_from_quat, wrap_angle, yaw_from_quat,
)


def _quat_from_yaw_roll(yaw_rad: float, roll_rad: float):
    """Build intrinsic ZYX quaternion q_z(yaw) * q_x(roll) -> (qx, qy, qz, qw)."""
    cy, sy = math.cos(0.5 * yaw_rad), math.sin(0.5 * yaw_rad)  # half-yaw cos/sin
    cr, sr = math.cos(0.5 * roll_rad), math.sin(0.5 * roll_rad)  # half-roll cos/sin
    return (cy * sr, sy * sr, sy * cr, cy * cr)


def _seed_ready_planner(x=0.0, y=0.0, z=0.0, yaw=0.0, preset='ready', now_s=10.0):
    cfg = load_arm_config()
    p = MobileManipulatorPlanner(cfg)
    p.update_odom(x, y, z, yaw, now_s)
    tip = p.kin.tool_position(cfg.presets[preset])
    p.update_arm_status('track', False, tip, now_s)
    p.update_arm_joints(cfg.presets[preset])
    return p


def test_choose_standoff_x_finds_clear_band_and_rejects_unreachable():
    cfg = load_arm_config()
    kin = ArmKinematics(cfg)
    assert cfg.mobile_manipulation.get('preferred_standoff_x') == pytest.approx(0.95)
    x = choose_standoff_x(kin, target_z_base=0.25)
    assert x is not None and 0.65 <= x <= 1.15
    q, ok = kin.solve_planar_ik(x, 0.25)
    assert ok and kin.check_keepout(q) is None
    assert choose_standoff_x(kin, target_z_base=3.0) is None
    assert choose_standoff_x(kin, target_z_base=math.nan) is None
    assert yaw_from_quat(0.0, 0.0, math.sin(0.5), math.cos(0.5)) == pytest.approx(1.0, abs=1e-6)
    assert yaw_from_quat(0.0, 0.0, 0.0, 0.0) is None and yaw_from_quat(math.nan, 0.0, 0.0, 1.0) is None


def test_planner_stows_aligns_approaches_settles_and_reaches_off_axis_target():
    p = _seed_ready_planner(0.0, 0.0, 0.0, 0.0, preset='ready', now_s=10.0)
    ok, _ = p.set_target(2.2, 1.1, 0.35, 'odom', now_s=10.0)  # z_base = 0.35 - 0.15 = 0.20 m
    assert ok and p.state == 'STOW'

    # first tick emits 'stowed' preset and holds wheels at zero until arm reaches stowed
    vx, wz, preset, target_xz = p.step(10.05)
    assert (vx, wz) == (0.0, 0.0) and preset == 'stowed' and target_xz is None
    p.update_arm_joints(p.cfg.presets['stowed'])

    # simulate closed-loop unicycle driving through ALIGN -> APPROACH -> SETTLE -> REACH -> DONE
    rx, ry, ryaw, t = 0.0, 0.0, 0.0, 10.1
    seen_states, reach_cmd = {p.state}, None
    for _ in range(400):
        t += 0.05
        p.update_odom(rx, ry, 0.0, ryaw, t)
        p.update_arm_status('track', False, None, t)
        vx, wz, preset, cmd_xz = p.step(t)
        seen_states.add(p.state)
        rx += vx * math.cos(ryaw) * 0.05
        ry += vx * math.sin(ryaw) * 0.05
        ryaw = math.atan2(math.sin(ryaw + wz * 0.05), math.cos(ryaw + wz * 0.05))
        if cmd_xz is not None:
            reach_cmd = cmd_xz
            # simulate arm arriving at the commanded (x, z)
            q_reach, _ = p.kin.solve_planar_ik(cmd_xz[0], cmd_xz[1])
            p.update_arm_joints(q_reach)
            p.update_arm_status('track', False, (cmd_xz[0], 0.0, cmd_xz[1]), t)
        if p.state == 'DONE':
            break
    assert p.state == 'DONE' and reach_cmd is not None
    assert {'STOW', 'ALIGN', 'APPROACH', 'SETTLE', 'REACH', 'DONE'}.issubset(seen_states)
    # verify rover actually aligned target near centerline y=0 at standoff distance
    x_rel, y_rel, z_rel = p._target_in_base()
    assert abs(y_rel) <= p.reach_y_tol_m and math.isclose(z_rel, 0.20, abs_tol=1e-6)
    assert math.isclose(reach_cmd[0], x_rel, abs_tol=1e-3)


def test_planner_skips_driving_when_already_in_reach_and_backs_up_when_too_close():
    # already directly in front in base_link -> skip STOW/driving and go straight to REACH
    p = _seed_ready_planner(0.0, 0.0, 0.0, 0.0, preset='ready', now_s=5.0)
    ok, _ = p.set_target(0.95, 0.01, 0.30, 'base_link', now_s=5.0)
    assert ok and p.state == 'REACH'
    vx, wz, preset, cmd_xz = p.step(5.05)
    assert (vx, wz) == (0.0, 0.0) and preset is None and cmd_xz == pytest.approx((0.95, 0.30))

    # too close (0.40 m ahead) -> stows then reverses (vx < 0) to standoff distance
    p2 = _seed_ready_planner(0.0, 0.0, 0.0, 0.0, preset='stowed', now_s=5.0)
    ok2, _ = p2.set_target(0.40, 0.0, 0.30, 'base_link', now_s=5.0)
    assert ok2 and p2.state == 'STOW'
    p2.step(5.05)  # STOW -> ALIGN
    p2.step(5.10)  # ALIGN -> APPROACH (yaw_err = 0)
    vx, wz, _, _ = p2.step(5.15)
    assert p2.state == 'APPROACH' and vx < 0.0 and abs(wz) < 1e-6


def test_planner_rejects_bad_inputs_and_aborts_on_estop_cancel_or_stale_odom():
    p = _seed_ready_planner(now_s=1.0)
    assert not p.set_target(math.nan, 0.0, 0.3, 'odom', 1.0)[0]
    assert not p.set_target(1.5, 0.0, 0.3, 'world_unknown', 1.0)[0]
    assert not p.set_target(1.5, 0.0, 4.0, 'odom', 1.0)[0]  # too high
    p.update_arm_status('no_feedback', False, None, 1.0)
    assert not p.set_target(1.5, 0.0, 0.3, 'odom', 1.0)[0]
    p.update_arm_status('track', True, (0.9, 0.0, 0.3), 1.0)
    assert not p.set_target(1.5, 0.0, 0.3, 'odom', 1.0)[0]

    # stale odom mid-approach aborts immediately with zero velocity
    p = _seed_ready_planner(preset='stowed', now_s=2.0)
    assert p.set_target(2.5, 0.0, 0.35, 'odom', 2.0)[0]
    p.step(2.05)  # STOW -> ALIGN
    p.step(2.10)  # ALIGN -> APPROACH
    vx, wz, _, _ = p.step(3.0)  # odom 1.0 s old > 0.6 s timeout
    assert p.state == 'ABORTED' and (vx, wz) == (0.0, 0.0)

    # explicit cancel aborts cleanly
    p2 = _seed_ready_planner(preset='stowed', now_s=2.0)
    assert p2.set_target(2.5, 0.5, 0.35, 'odom', 2.0)[0]
    p2.cancel(2.1, 'operator cancel')
    assert p2.state == 'ABORTED' and p2.step(2.15)[:2] == (0.0, 0.0)


def test_node_publishes_zero_twist_once_on_cancel_and_stays_silent_when_idle():
    ctx = rclpy.Context()
    ctx.init()
    node = MobileManipulatorNode(context=ctx)
    twists, poses, presets = [], [], []
    node._cmd_vel_pub.publish, node._pose_pub.publish, node._preset_pub.publish = twists.append, poses.append, presets.append
    try:
        node._on_timer()
        assert not twists  # idle node stays silent on /cmd_vel (never fights manual teleop)
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        node._on_odom(odom)
        stowed = node._planner.cfg.presets['stowed']
        node._on_hw_state(JointState(name=list(stowed), position=[stowed[n] for n in stowed]))
        node._on_arm_status(String(data=json.dumps({'mode': 'track', 'estop': False, 'tip_xyz': [0.5, 0.0, 0.3]})))
        tgt = PointStamped(point=Point(x=2.0, y=1.0, z=0.35))
        tgt.header.frame_id = 'odom'
        node._on_target(tgt)
        node._on_timer()  # STOW -> ALIGN
        node._on_timer()  # ALIGN emits non-zero angular velocity
        assert len(twists) == 1 and abs(twists[-1].angular.z) > 0.1
        node._planner.cancel(node._now_s(), 'arm estop engaged')
        node._on_timer()  # sends one explicit zero Twist on cancel/estop, then goes silent
        assert len(twists) == 2 and twists[-1].linear.x == 0.0 and twists[-1].angular.z == 0.0
        node._on_timer()
        assert len(twists) == 2
    finally:
        node.destroy_node()
        ctx.shutdown()


def test_oriented_docking_parks_at_approach_yaw_and_commands_wrist_roll():
    # verify intrinsic ZYX roll + yaw extraction across quadrants
    qx, qy, qz, qw = _quat_from_yaw_roll(math.radians(90.0), math.radians(-35.0))
    roll_out, yaw_out = roll_yaw_from_quat(qx, qy, qz, qw)
    assert roll_out == pytest.approx(math.radians(-35.0), abs=1e-6)
    assert yaw_out == pytest.approx(math.radians(90.0), abs=1e-6)
    assert roll_yaw_from_quat(0.0, 0.0, 0.0, 0.0) is None

    # approach (2.0, 0.0, 0.35) from the South (+90 deg heading) with +45 deg wrist roll
    planner = _seed_ready_planner(0.0, 0.0, 0.0, 0.0, preset='ready', now_s=10.0)
    desired_yaw = math.radians(90.0)
    desired_roll = math.radians(45.0)
    ok, _ = planner.set_target(2.0, 0.0, 0.35, 'odom', now_s=10.0, approach_yaw=desired_yaw, wrist_roll=desired_roll)
    assert ok and planner.state == 'STOW'
    assert planner.park_odom == pytest.approx((2.0, -planner.standoff_x), abs=1e-3)

    # finish stow, then close the unicycle loop until DONE
    planner.step(10.05)
    planner.update_arm_joints(planner.cfg.presets['stowed'])
    rover_x, rover_y, rover_yaw, sim_time = 0.0, 0.0, 0.0, 10.1
    seen_states, reach_cmd = {planner.state}, None
    for _ in range(600):
        sim_time += 0.05
        planner.update_odom(rover_x, rover_y, 0.0, rover_yaw, sim_time)
        planner.update_arm_status('track', False, None, sim_time)
        vx, wz, _, cmd_xz = planner.step(sim_time)
        seen_states.add(planner.state)
        rover_x += vx * math.cos(rover_yaw) * 0.05
        rover_y += vx * math.sin(rover_yaw) * 0.05
        rover_yaw = wrap_angle(rover_yaw + wz * 0.05)
        if cmd_xz is not None:
            reach_cmd = cmd_xz
            q_reach, _ = planner.kin.solve_planar_ik(cmd_xz[0], cmd_xz[1])
            # arm tip reaches first while wrist_roll is still 0 -> must NOT finish yet
            q_reach['wrist_roll'] = 0.0
            planner.update_arm_joints(q_reach)
            planner.step(sim_time + 0.01)
            assert planner.state == 'REACH'
            # once wrist_roll arrives, transitions to DONE
            q_reach['wrist_roll'] = desired_roll
            planner.update_arm_joints(q_reach)
        if planner.state == 'DONE':
            break
    assert planner.state == 'DONE' and reach_cmd is not None
    assert {'STOW', 'TRANSIT_ALIGN', 'TRANSIT', 'FINAL_ALIGN', 'APPROACH', 'SETTLE', 'REACH', 'DONE'}.issubset(seen_states)
    assert abs(wrap_angle(rover_yaw - desired_yaw)) <= math.radians(6.0)
    assert abs(planner._target_in_base()[1]) <= planner.reach_y_tol_m

    # already at standoff distance but wrong approach heading -> must NOT skip driving
    planner_wrong_yaw = _seed_ready_planner(0.0, 0.0, 0.0, 0.0, preset='ready', now_s=20.0)
    ok_wy, _ = planner_wrong_yaw.set_target(0.95, 0.0, 0.30, 'base_link', now_s=20.0, approach_yaw=math.radians(90.0))
    assert ok_wy and planner_wrong_yaw.state == 'STOW'


def test_node_mobile_pose_publishes_target_pose_and_wrist_roll():
    ctx = rclpy.Context()
    ctx.init()
    node = MobileManipulatorNode(context=ctx)
    poses, joints = [], []
    node._pose_pub.publish, node._joint_pub.publish = poses.append, joints.append
    try:
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.0
        node._on_odom(odom)
        ready = node._planner.cfg.presets['ready']
        node._on_hw_state(JointState(name=list(ready), position=[ready[n] for n in ready]))
        node._on_arm_status(String(data=json.dumps({'mode': 'track', 'estop': False, 'tip_xyz': [0.8, 0.0, 0.3]})))

        # invalid zero quaternion is rejected safely
        bad_pose = PoseStamped()
        bad_pose.header.frame_id = 'base_link'
        bad_pose.pose.position = Point(x=0.95, y=0.0, z=0.25)
        bad_pose.pose.orientation.w = 0.0
        node._on_pose_target(bad_pose)
        assert node._planner.state == 'IDLE'

        # valid already-aligned pose in base_link with +30 deg wrist roll skips driving and publishes pose + wrist_roll
        good_pose = PoseStamped()
        good_pose.header.frame_id = 'base_link'
        good_pose.pose.position = Point(x=0.95, y=0.0, z=0.25)
        qx, qy, qz, qw = _quat_from_yaw_roll(0.0, math.radians(30.0))
        good_pose.pose.orientation.x, good_pose.pose.orientation.y = qx, qy
        good_pose.pose.orientation.z, good_pose.pose.orientation.w = qz, qw
        node._on_pose_target(good_pose)
        assert node._planner.state == 'REACH'
        node._on_timer()
        assert len(poses) == 1 and len(joints) == 1
        assert joints[0].name == ['wrist_roll'] and joints[0].position[0] == pytest.approx(math.radians(30.0), abs=1e-4)
    finally:
        node.destroy_node()
        ctx.shutdown()
