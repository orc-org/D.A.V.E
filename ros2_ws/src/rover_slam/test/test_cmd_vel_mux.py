"""Unit tests for CmdVelMuxCore velocity arbitration, preemption, and pause/resume."""

import math
import pytest
from rover_slam.cmd_vel_mux import CmdVelMuxCore, _quat_from_yaw_roll_deg


def test_priority_order_and_idle_teleop_heartbeats_do_not_interrupt_autonomy():
    mux = CmdVelMuxCore(use_safety_stop=False)
    mux.on_nav_goal('nav_goal_A')
    mux.on_nav_status(goal_running=True)
    mux.on_auto_cmd('nav2', 0.40, 0.10, now_s=1.0)

    # idle zero heartbeats from open dashboard tab must NOT hijack or pause Nav2
    cancel_nav, cancel_dock = mux.on_teleop_cmd(0.0, 0.0, now_s=1.05)
    assert not cancel_nav and not cancel_dock and mux.paused_goal is None
    final_cmd, auto_cmd, active = mux.step(1.05)
    assert final_cmd == pytest.approx((0.40, 0.10)) and auto_cmd is None and active == 'nav2'

    # docking command (priority 50) preempts Nav2 (priority 10) and requests Nav2 cancel
    assert mux.on_auto_cmd('dock', 0.25, -0.30, now_s=1.10) is True
    final_cmd, _, active = mux.step(1.10)
    assert final_cmd == pytest.approx((0.25, -0.30)) and active == 'dock'

    # non-zero teleop (priority 100) wins immediately over dock
    mux.on_teleop_cmd(-0.30, 0.20, now_s=1.15)
    final_cmd, _, active = mux.step(1.15)
    assert final_cmd == pytest.approx((-0.30, 0.20)) and active == 'teleop'

    # releasing teleop sends one explicit zero-Twist after timeout, then goes silent
    mux.on_auto_cmd('dock', 0.0, 0.0, now_s=1.20)
    mux.on_auto_cmd('nav2', 0.0, 0.0, now_s=1.20)
    mux.on_teleop_cmd(0.0, 0.0, now_s=1.20)
    final_cmd, _, active = mux.step(1.25)
    assert final_cmd == (0.0, 0.0) and active == 'idle'
    assert mux.step(1.30)[0] is None


def test_manual_override_pauses_nav2_and_allows_clean_resume():
    mux = CmdVelMuxCore(use_safety_stop=False)
    mux.on_nav_goal('pose_map_10_5')
    mux.on_nav_status(goal_running=True)
    mux.on_auto_cmd('nav2', 0.50, 0.0, now_s=2.0)

    # operator grabs WASD -> cancels Nav2 and pauses the goal instead of discarding it
    cancel_nav, cancel_dock = mux.on_teleop_cmd(0.0, 0.40, now_s=2.1)
    assert cancel_nav is True and cancel_dock is False
    assert mux.step(2.15)[0] == pytest.approx((0.0, 0.40))
    assert mux.paused_source == 'nav2' and mux.paused_goal == ('nav2', 'pose_map_10_5')

    # cannot resume while operator is still holding manual controls
    ok, _, _ = mux.request_resume(2.2)
    assert not ok and mux.status_dict(2.2)['can_resume'] is False

    # once operator releases controls, rover stops and RESUME becomes available
    mux.on_teleop_cmd(0.0, 0.0, now_s=2.3)
    assert mux.step(2.35)[0] == (0.0, 0.0)
    assert mux.status_dict(2.35) == {'active': 'idle', 'paused': 'nav2', 'can_resume': True, 'use_safety_stop': False}

    ok, goal_entry, _ = mux.request_resume(2.4)
    assert ok and goal_entry == ('nav2', 'pose_map_10_5')
    assert not mux.request_resume(2.45)[0]  # second resume is a no-op


def test_manual_override_pauses_docking_using_world_odom_and_dock_cancels_nav2():
    mux = CmdVelMuxCore(use_safety_stop=False, base_link_z_offset=0.15)
    mux.on_nav_goal('pose_map_20_0')
    mux.on_nav_status(goal_running=True)

    # starting a docking goal cancels active Nav2 (Choice 2A)
    assert mux.on_dock_goal('pose', 'raw_base_link_pose') is True
    mux.on_nav_status(goal_running=False)
    mux.on_dock_status('APPROACH', target_odom=[2.0, 0.8, 0.20], approach_yaw_deg=90.0, wrist_roll_deg=30.0)

    # operator grabs WASD -> cancels mobile_manipulator and saves world-pinned odom pose
    cancel_nav, cancel_dock = mux.on_teleop_cmd(-0.20, 0.0, now_s=5.0)
    assert cancel_dock is True and cancel_nav is False
    mux.on_teleop_cmd(0.0, 0.0, now_s=5.2)

    ok, goal_entry, _ = mux.request_resume(5.3)
    assert ok and goal_entry[0] == 'dock'
    kind, payload = goal_entry[1]
    assert kind == 'odom_pose'
    assert payload['x'] == pytest.approx(2.0) and payload['y'] == pytest.approx(0.8)
    assert payload['z'] == pytest.approx(0.35)  # 0.20 z_base + 0.15 base_link_z_offset
    assert payload['approach_yaw_deg'] == pytest.approx(90.0) and payload['wrist_roll_deg'] == pytest.approx(30.0)
    qx, qy, qz, qw = _quat_from_yaw_roll_deg(90.0, 30.0)
    assert math.isclose(qx * qx + qy * qy + qz * qz + qw * qw, 1.0, abs_tol=1e-6)


def test_safety_stop_two_lane_routing_and_nan_rejection():
    mux = CmdVelMuxCore(use_safety_stop=True)
    # non-finite commands are rejected without changing state
    assert mux.on_teleop_cmd(math.nan, 0.0, now_s=1.0) == (False, False)
    assert mux.on_auto_cmd('nav2', math.inf, 0.0, now_s=1.0) is False

    # Nav2 routes to auto_out (/cmd_vel_auto); final_out (/cmd_vel) follows safe_auto (/cmd_vel_safe)
    mux.on_auto_cmd('nav2', 0.45, 0.0, now_s=1.0)
    mux.on_auto_cmd('safe_auto', 0.20, 0.0, now_s=1.0)  # e.g. crest-caution clamped by safety_stop
    final_cmd, auto_cmd, active = mux.step(1.05)
    assert auto_cmd == pytest.approx((0.45, 0.0))
    assert final_cmd == pytest.approx((0.20, 0.0)) and active == 'nav2'

    # manual teleop bypasses safety_stop straight to final_out and zeroes auto_out
    mux.on_teleop_cmd(-0.35, 0.15, now_s=1.10)
    final_cmd, auto_cmd, active = mux.step(1.12)
    assert final_cmd == pytest.approx((-0.35, 0.15)) and auto_cmd == (0.0, 0.0) and active == 'teleop'
