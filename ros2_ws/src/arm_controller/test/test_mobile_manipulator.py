"""Unit tests for MobileManipulatorPlanner and MobileManipulatorNode safety and approach-then-reach flow."""

import json
import math
import pytest
import rclpy
from geometry_msgs.msg import Point, PointStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from arm_controller.arm_config import load_arm_config
from arm_controller.arm_kinematics import ArmKinematics
from arm_controller.mobile_manipulator_node import (
    MobileManipulatorNode, MobileManipulatorPlanner, choose_standoff_x, yaw_from_quat,
)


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
