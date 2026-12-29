"""Unit and localhost-UDP loopback tests for arm_coordinator, arm_hw_bridge, and UDP protocol."""

import dataclasses
import json
import math
import socket
import time
import pytest
import rclpy
from sensor_msgs.msg import JointState
from arm_controller.arm_config import KeepoutBox, load_arm_config
from arm_controller.arm_coordinator_node import ArmCoordinatorNode, ArmMotionPlanner
from arm_controller.arm_hw_bridge_node import ArmHwBridgeNode, GazeboArmBackend, MockArmBackend, UdpArmBackend
from arm_controller.arm_udp_protocol import decode_cmd_packet, decode_state_packet, encode_cmd_packet, encode_state_packet


def test_udp_protocol_roundtrip_and_malformed_rejection():
    pkt = encode_cmd_packet(7, 1234, 'track', {'shoulder_pitch': -0.5}, {'shoulder_pitch': 0.1}, {'shoulder_pitch': -6.2})
    dec = decode_cmd_packet(pkt)
    assert dec['seq'] == 7 and dec['mode'] == 'track' and math.isclose(dec['joints']['shoulder_pitch']['t_ff'], -6.2)
    assert decode_cmd_packet(b'not-json') is None and decode_cmd_packet(b'{"mode":"bad","joints":{}}') is None
    spkt = encode_state_packet(9, 'hold', True, {'shoulder_pitch': {'p': -0.5, 'v': 0.0, 'c': 1.2, 'temp': 33.0, 'err': 0}})
    seq, mode, wd_ok, joints = decode_state_packet(spkt)
    assert seq == 9 and mode == 'hold' and wd_ok and math.isclose(joints['shoulder_pitch']['p'], -0.5)
    assert decode_state_packet(b'{}') is None


def test_planner_velocity_ramps_preset_and_computes_gravity_tff():
    cfg = load_arm_config()
    planner = ArmMotionPlanner(cfg, initial_preset='stowed')
    assert planner.set_preset('ready')
    q0 = dict(planner.cmd_q)
    # one 20 ms tick must respect joint max_vel and output lifting gravity feedforward
    q1, _, tff1, mode = planner.step(0.02, 0.02)
    assert mode == 'track' and tff1['shoulder_pitch'] < 0.0
    assert abs(q1['shoulder_pitch'] - q0['shoulder_pitch']) <= cfg.joint_by_name('shoulder_pitch').max_vel * 0.02 + 1e-6
    for i in range(200):
        q_end, _, _, _ = planner.step(0.02, 0.04 + i * 0.02)
    assert math.isclose(q_end['shoulder_pitch'], cfg.presets['ready']['shoulder_pitch'], abs_tol=1e-4) and math.isclose(q_end['elbow_pitch'], cfg.presets['ready']['elbow_pitch'], abs_tol=1e-4)


def test_planner_cartesian_target_and_keepout_blocking():
    planner = ArmMotionPlanner(load_arm_config(), initial_preset='ready')
    assert planner.set_target_pose(0.95, 0.35) and planner.ik_reached
    for i in range(150):
        q, _, _, _ = planner.step(0.02, i * 0.02)
    tx, _, tz = planner.kin.tool_position(q)
    assert math.hypot(tx - 0.95, tz - 0.35) < 2e-3
    # commanding a pose folded back into chassis keep-out must be rejected
    safe_goal = dict(planner.goal_q)
    assert not planner.set_joint_target({'shoulder_pitch': math.radians(25.0), 'elbow_pitch': math.radians(145.0)})
    assert planner.keepout_hit == 'chassis' and planner.goal_q == safe_goal


def test_planner_jog_deadman_and_estop_hold():
    planner = ArmMotionPlanner(load_arm_config(), initial_preset='ready', jog_timeout_s=0.5)
    x_start, _, _ = planner.kin.tool_position(planner.cmd_q)
    planner.set_cartesian_jog(0.10, 0.0, 0.5, 0.02, now_s=1.0)
    for i in range(10):
        q, _, _, _ = planner.step(0.02, 1.0 + i * 0.02)
    assert planner.kin.tool_position(q)[0] > x_start + 0.005
    # once deadman expires (> 0.5 s), motion stops cleanly
    q_stop, _, _, _ = planner.step(0.02, 2.0)
    q_later, _, _, _ = planner.step(0.02, 2.5)
    assert math.isclose(q_stop['shoulder_pitch'], q_later['shoulder_pitch'], abs_tol=1e-3)
    # estop freezes target, sets zero velocity, and rejects new presets until cleared
    planner.set_preset('ground_pickup')
    planner.set_estop(True)
    _, v_es, _, mode_es = planner.step(0.02, 2.6)
    assert mode_es == 'estop' and all(v == 0.0 for v in v_es.values()) and not planner.set_preset('stowed')


def test_mock_backend_tracks_and_holds_on_watchdog_expiry():
    cfg = load_arm_config()
    be = MockArmBackend(cfg, initial_preset='stowed', tau_s=0.04)
    target = cfg.presets['ready']
    for _ in range(40):
        be.step(target, {}, {}, 'track', 0.02, cmd_fresh=True)
    assert math.isclose(be.pos['shoulder_pitch'], target['shoulder_pitch'], abs_tol=0.05)
    # stale command -> active-hold freezes current position even if a new target arrives
    held = be.pos['shoulder_pitch']
    be.step(cfg.presets['stowed'], {}, {}, 'track', 0.02, cmd_fresh=False)
    assert be.mode == 'hold' and not be.watchdog_ok and math.isclose(be.pos['shoulder_pitch'], held, abs_tol=1e-6)


def test_udp_backend_localhost_loopback():
    cfg = load_arm_config()
    bb_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    bb_sock.bind(('127.0.0.1', 0))
    bb_sock.settimeout(1.0)
    be = UdpArmBackend(cfg, host='127.0.0.1', cmd_port=bb_sock.getsockname()[1], state_port=0)
    try:
        be.step(cfg.presets['ready'], {}, {'shoulder_pitch': -8.0}, 'track', 0.02, cmd_fresh=True, ts_ms=500)
        dec = decode_cmd_packet(bb_sock.recvfrom(4096)[0])
        assert dec is not None and dec['mode'] == 'track' and dec['ts_ms'] == 500
        bb_sock.sendto(encode_state_packet(dec['seq'], 'track', True, {'shoulder_pitch': {'p': -0.77, 'v': 0.05, 'c': 2.1, 'temp': 36.0, 'err': 0}}), ('127.0.0.1', be.bound_port))
        telem = be.step(cfg.presets['ready'], {}, {}, 'track', 0.02, cmd_fresh=True, ts_ms=520)
        assert be.rx_count == 1 and be.watchdog_ok and math.isclose(be.pos['shoulder_pitch'], -0.77, abs_tol=1e-5) and telem['shoulder_pitch']['temp'] == 36.0
    finally:
        be.close(); bb_sock.close()


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Coordinator:
    """The real coordinator node with a clock we set by hand and its publishers captured."""

    def __init__(self):
        self.node, self.now, self.cmds, self.status = ArmCoordinatorNode(), 100.0, [], []
        self.node._now_s = lambda: self.now
        self.node._cmd_pub.publish = self.cmds.append
        self.node._status_pub.publish = lambda m: self.status.append(json.loads(m.data))
        self.names = [j.name for j in self.node._planner.cfg.joints]

    def hw(self, q, mode='track', sag=0.0):
        held = JointState(name=self.names, position=[float(q[n]) for n in self.names])
        msg = JointState(name=self.names, position=[float(q[n]) + sag for n in self.names])
        msg.header.frame_id = mode
        held.header.stamp.nanosec = msg.header.stamp.nanosec = round(self.now * 1000) % 1000000
        self.node._on_hw_setpoint(held)
        self.node._on_hw_state(msg)

    def run(self, seconds, q=None, mode='track', follow=False, sag=0.0):
        for _ in range(round(seconds / 0.02)):
            self.now += 0.02
            if q is not None:
                self.hw(q, mode, sag)
            self.node._on_timer()
            if follow and self.cmds:
                q = dict(zip(self.cmds[-1].name, self.cmds[-1].position))
        return q


def test_coordinator_waits_for_feedback_and_does_not_move_on_startup(ros):
    c = Coordinator()
    try:
        ground = c.node._planner.cfg.presets['ground_pickup']
        c.run(1.0)
        assert not c.cmds and c.status[-1]['mode'] == 'no_feedback'
        c.run(1.0, {**ground, 'elbow_pitch': math.nan})  # one joint never measured
        assert not c.cmds
        c.run(2.0, ground, follow=True)  # the arm rests at ground_pickup, not at the stowed default
        assert c.cmds and all(math.isclose(m.position[0], ground['shoulder_pitch'], abs_tol=1e-9) for m in c.cmds)
    finally:
        c.node.destroy_node()


@pytest.mark.parametrize('outage', ['silent', 'hold'])
def test_old_goal_is_dropped_after_an_outage(ros, outage):
    c = Coordinator()
    try:
        presets = c.node._planner.cfg.presets
        c.run(0.1, presets['stowed'])
        assert c.node._planner.set_preset('ground_pickup')
        q = c.run(0.3, presets['stowed'], follow=True)
        assert q['shoulder_pitch'] > presets['stowed']['shoulder_pitch'] + 0.1
        # link dead, or the BeagleBone answers but holds (lost our packets, motor fault, E-stop)
        c.run(1.0, None if outage == 'silent' else q, mode='hold')
        assert c.status[-1]['mode'] == ('no_feedback' if outage == 'silent' else 'hold')
        c.cmds.clear()
        end = c.run(3.0, q, follow=True)
        assert math.isclose(end['shoulder_pitch'], q['shoulder_pitch'], abs_tol=1e-6)
    finally:
        c.node.destroy_node()


def test_short_hiccup_does_not_drop_the_goal(ros):
    c = Coordinator()
    try:
        presets = c.node._planner.cfg.presets
        c.run(0.1, presets['stowed'])
        c.node._planner.set_preset('ready')
        q = c.run(0.3, presets['stowed'], follow=True)
        c.run(0.2, q, mode='hold')
        end = c.run(4.0, q, follow=True)
        assert math.isclose(end['shoulder_pitch'], presets['ready']['shoulder_pitch'], abs_tol=1e-6)
    finally:
        c.node.destroy_node()


def test_planner_rejects_nan():
    planner = ArmMotionPlanner(load_arm_config(), initial_preset='ready')
    goal = dict(planner.goal_q)
    assert not planner.set_target_pose(math.nan, 0.3) and not planner.set_target_pose(0.9, math.inf)
    assert not planner.set_joint_target({'shoulder_pitch': math.nan}) and planner.goal_q == goal
    planner.set_cartesian_jog(math.nan, 0.0, 0.0, 0.0, 0.0)
    planner.step(0.02, 0.0)
    assert planner.goal_q == goal


def test_arm_can_reach_below_the_wheels():
    planner = ArmMotionPlanner(load_arm_config(), initial_preset='ready')  # wheels touch the ground at z = -0.15
    assert planner.set_target_pose(0.95, -0.4) and planner.ik_reached
    for i in range(300):
        q, _, _, _ = planner.step(0.02, i * 0.02)
    assert math.isclose(planner.kin.tool_position(q)[2], -0.4, abs_tol=2e-3)


def config_with_low_box():
    """The real config plus a box in front of the rover that the arm can start in."""
    cfg = load_arm_config()
    low = KeepoutBox(name='low', min_xyz=(-1.5, -1.5, -2.0), max_xyz=(2.0, 1.5, -0.2))
    return dataclasses.replace(cfg, keepout_boxes=(*cfg.keepout_boxes, low))


def test_arm_that_starts_inside_a_box_can_still_drive_out():
    cfg = config_with_low_box()
    planner = ArmMotionPlanner(cfg)
    planner.sync_from_hardware({'shoulder_pitch': math.radians(25.0), 'elbow_pitch': math.radians(20.0)})
    assert planner.kin.check_keepout(planner.cmd_q) == 'low'
    assert planner.set_preset('ready')
    for i in range(300):
        q, _, _, _ = planner.step(0.02, i * 0.02)
    assert math.isclose(q['shoulder_pitch'], cfg.presets['ready']['shoulder_pitch'], abs_tol=1e-6)


def test_arm_inside_a_box_can_be_jogged_out_but_not_deeper():
    planner = ArmMotionPlanner(config_with_low_box())
    planner.sync_from_hardware({'shoulder_pitch': math.radians(18.0), 'elbow_pitch': math.radians(20.0)})
    z0 = planner.kin.tool_position(planner.cmd_q)[2]
    assert planner.kin.check_keepout(planner.cmd_q) == 'low'
    for i in range(50):  # the claw can still let go in there
        planner.set_cartesian_jog(0.0, 0.0, 0.0, 1.0, i * 0.02)
        q, _, _, _ = planner.step(0.02, i * 0.02)
    assert q['gripper'] > 0.01
    for vz, moves in ((-0.1, False), (0.1, True)):
        for i in range(150):
            planner.set_cartesian_jog(0.0, vz, 0.0, 0.0, i * 0.02)
            q, _, _, _ = planner.step(0.02, i * 0.02)
        assert (planner.kin.tool_position(q)[2] > z0 + 0.1) == moves and planner.kin.tool_position(q)[2] > z0 - 1e-3
    assert planner.kin.check_keepout(q) is None


def test_path_through_another_box_is_still_blocked_while_inside_one():
    planner = ArmMotionPlanner(config_with_low_box())
    lidar = {'shoulder_pitch': math.radians(-145.0), 'elbow_pitch': math.radians(15.0)}
    assert planner.kin.keepout_depths(lidar).keys() == {'lidar'}
    planner.sync_from_hardware({'shoulder_pitch': math.radians(25.0), 'elbow_pitch': math.radians(20.0)})
    planner.goal_q = {**planner.cmd_q, **lidar}
    for i in range(400):
        q, _, _, _ = planner.step(0.02, i * 0.02)
        assert 'lidar' not in planner.kin.keepout_depths(q)
    assert planner.keepout_hit == 'lidar'


def test_joint_resting_past_its_limit_does_not_move_until_commanded(ros):
    c = Coordinator()
    try:
        rest = {**c.node._planner.cfg.presets['ground_pickup'], 'shoulder_pitch': math.radians(45.0)}
        end = c.run(2.0, rest, follow=True)
        assert end == rest
    finally:
        c.node.destroy_node()


def test_loaded_arm_does_not_sink_with_every_estop_or_outage(ros):
    c = Coordinator()
    try:
        q = dict(c.node._planner.cfg.presets['ready'])
        sag = 0.12  # a payload keeps every joint this far (rad) below its setpoint
        c.run(1.0, q, sag=sag)
        for _ in range(4):
            c.node._planner.set_estop(True)
            c.run(1.0, q, mode='estop', sag=sag)
            c.node._planner.set_estop(False)
            c.run(0.2, q, sag=sag)
            c.run(1.0, sag=sag)  # link lost
            c.run(0.2, q, sag=sag)
        assert dict(zip(c.cmds[-1].name, c.cmds[-1].position)) == q
    finally:
        c.node.destroy_node()


def test_coordinator_ignores_a_setpoint_from_another_moment(ros):
    c = Coordinator()
    try:
        c.hw(c.node._planner.cfg.presets['ready'])
        c.node._last_hw_s = None  # feedback was lost, and the first hw_state overtakes its setpoint
        late = JointState(name=c.names, position=[0.0] * len(c.names))
        late.header.stamp.sec = 7
        c.node._on_hw_state(late)
        assert c.node._last_hw_s is None
    finally:
        c.node.destroy_node()


def test_sync_stops_an_active_jog():
    planner = ArmMotionPlanner(load_arm_config(), initial_preset='ready')
    planner.set_cartesian_jog(0.2, 0.0, 0.0, 0.0, 0.0)
    planner.step(0.02, 0.0)
    planner.sync_from_hardware(dict(planner.cmd_q))
    before = dict(planner.cmd_q)
    assert planner.step(0.02, 0.02)[0] == before


def test_udp_backend_has_no_pose_until_measured_and_notices_a_dead_link():
    cfg = load_arm_config()
    bb = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    bb.bind(('127.0.0.1', 0))
    bb.settimeout(1.0)
    be = UdpArmBackend(cfg, host='127.0.0.1', cmd_port=bb.getsockname()[1], state_port=0)

    def reply(joints):
        bb.sendto(encode_state_packet(1, 'track', True, joints), ('127.0.0.1', be.bound_port))
        time.sleep(0.02)
        return be.step({}, {}, {}, 'hold', 0.02, cmd_fresh=False)
    try:
        be.step({}, {}, {}, 'hold', 0.02, cmd_fresh=False)
        first = decode_cmd_packet(bb.recvfrom(4096)[0])
        assert first['mode'] == 'hold' and first['joints'] == {}  # says hello, but makes up no pose and no torque
        assert not be.link_ok and not be.watchdog_ok
        full = {j.name: {'p': 0.1, 'v': 0.0, 'c': 0.0} for j in cfg.joints}
        telem = reply({**full, 'elbow_pitch': {'p': None, 'online': False}})
        assert not be.link_ok and telem['elbow_pitch'] == {'p': None, 'online': False, 'v': 0.0, 'c': 0.0}
        json.dumps(telem, allow_nan=False)  # the dashboard can't parse NaN
        reply(full)
        assert be.link_ok and be.watchdog_ok
        time.sleep(be._link_timeout_s + 0.05)
        be.step({}, {}, {}, 'hold', 0.02, cmd_fresh=False)
        assert not be.link_ok and not be.watchdog_ok and be.mode == 'no_link'
        assert decode_state_packet(b'{"seq":1,"joints":{"a":3}}') is None and decode_state_packet(b'{"seq":1,"joints":{"a":{"p":NaN}}}') is None
    finally:
        be.close(); bb.close()


def test_udp_backend_keeps_gravity_torque_in_a_hold_only_once_it_has_one():
    cfg = load_arm_config()
    bb = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    bb.bind(('127.0.0.1', 0))
    bb.settimeout(1.0)
    be = UdpArmBackend(cfg, host='127.0.0.1', cmd_port=bb.getsockname()[1], state_port=0)
    try:
        be.pos = {j.name: 0.1 for j in cfg.joints}
        be.step({}, {}, {}, 'hold', 0.02, cmd_fresh=False)
        assert decode_cmd_packet(bb.recvfrom(4096)[0])['joints'] == {}  # zeros here would switch gravity support off
        be.step({}, {}, {'shoulder_pitch': -6.0}, 'track', 0.02, cmd_fresh=False)
        pkt = decode_cmd_packet(bb.recvfrom(4096)[0])
        assert pkt['mode'] == 'hold' and pkt['joints']['shoulder_pitch']['t_ff'] == -6.0
    finally:
        be.close(); bb.close()


def test_bridge_publishes_mode_and_setpoint_only_with_a_live_link(ros):
    node, hw, held = ArmHwBridgeNode(), [], []
    node._hw_pub.publish, node._setpoint_pub.publish = hw.append, held.append
    cfg = node._cfg
    node._backend = UdpArmBackend(cfg, host='127.0.0.1', cmd_port=9, state_port=0)
    bb = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def reply(joints):
        bb.sendto(encode_state_packet(1, 'estop', True, joints), ('127.0.0.1', node._backend.bound_port))
        time.sleep(0.02)
        node._on_timer()
    try:
        node._on_timer()
        assert not hw and not held
        full = {j.name: {'p': 0.1, 'v': 0.0, 'c': 0.0, 'cmd': 0.15} for j in cfg.joints}
        reply(full)
        assert hw[-1].header.frame_id == 'estop' and set(hw[-1].position) == {0.1}
        assert held[-1].header.stamp == hw[-1].header.stamp and set(held[-1].position) == {0.15}
        reply({**full, 'elbow_pitch': {'p': None, 'cmd': None}})  # one motor off: no pose at all
        assert len(hw) == 1
        reply({n: {'p': 0.2} for n in full})  # daemon without 'cmd': the measured angle is the best we have
        assert set(held[-1].position) == {0.2}
    finally:
        node.destroy_node(); bb.close()


def test_bridge_ignores_bad_commands(ros):
    node = ArmHwBridgeNode()
    try:
        good = JointState(name=['shoulder_pitch'], position=[-0.5], effort=[-6.0])
        good.header.frame_id = 'track'
        node._on_cmd(good)
        node._on_cmd(JointState(name=['shoulder_pitch'], position=[math.nan]))
        assert node._last_cmd_q == {'shoulder_pitch': -0.5} and node._last_cmd_mode == 'track'
        good.header.frame_id = 'base_link'
        node._on_cmd(good)
        assert node._last_cmd_mode == 'hold'
        node._on_timer()
    finally:
        node.destroy_node()


def test_gazebo_backend_gates_feedback_tracks_fingers_and_holds_setpoint():
    cfg = load_arm_config()
    sent: dict = {}
    names = [j.name for j in cfg.joints] + ['left_finger_joint', 'right_finger_joint']
    be = GazeboArmBackend(cfg, {n: (lambda v, k=n: sent.__setitem__(k, v)) for n in names}, link_timeout_s=0.2)

    # no /joint_states yet -> stays offline, publishes nothing, emits JSON-safe telemetry
    telem = be.step(cfg.presets['ready'], {}, {}, 'track', 0.02, cmd_fresh=True)
    assert not be.link_ok and be.mode == 'no_link' and sent == {}
    json.dumps(telem, allow_nan=False)

    # wheel-only or partial arm /joint_states must not mark link_ok
    be.update_joint_state(JointState(name=['front_left_wheel_joint'], position=[1.0]))
    assert not be.link_ok
    be.update_joint_state(JointState(name=['shoulder_pitch'], position=[-1.0]))
    assert not be.link_ok

    # full arm /joint_states marks link_ok and seeds hold setpoint from Gazebo pose
    stowed = cfg.presets['stowed']
    be.update_joint_state(JointState(name=list(stowed), position=[stowed[n] for n in stowed]))
    assert be.link_ok

    # track publishes clamped targets plus symmetric +-0.5 parallel finger positions (and gravity t_ff/p_gain bias)
    ready = cfg.presets['ready']
    telem = be.step(ready, {}, {'shoulder_pitch': -10.0}, 'track', 0.02, cmd_fresh=True)
    assert be.mode == 'track' and be.watchdog_ok and telem['shoulder_pitch']['online'] is True
    assert math.isclose(be.setpoint['shoulder_pitch'], ready['shoulder_pitch'])  # reported setpoint stays unbiased
    assert math.isclose(sent['shoulder_pitch'], ready['shoulder_pitch'] - 10.0 / be._p_gain['shoulder_pitch'])
    assert math.isclose(sent['left_finger_joint'], 0.5 * ready['gripper'])
    assert math.isclose(sent['right_finger_joint'], -0.5 * ready['gripper'])

    # estop and stale watchdog freeze setpoint AND retain gravity feedforward instead of chasing sag
    be.update_joint_state(JointState(name=list(ready), position=[ready[n] - 0.05 for n in ready]))
    be.step(stowed, {}, {}, 'estop', 0.02, cmd_fresh=True)
    assert be.mode == 'estop' and math.isclose(sent['shoulder_pitch'], ready['shoulder_pitch'] - 10.0 / be._p_gain['shoulder_pitch'])
    be.step(stowed, {}, {}, 'track', 0.02, cmd_fresh=False)
    assert be.mode == 'hold' and not be.watchdog_ok and math.isclose(sent['shoulder_pitch'], ready['shoulder_pitch'] - 10.0 / be._p_gain['shoulder_pitch'])

    # stale /joint_states drops link_ok back to no_link
    time.sleep(0.25)
    be.step(ready, {}, {}, 'track', 0.02, cmd_fresh=True)
    assert not be.link_ok and be.mode == 'no_link'


def test_bridge_gazebo_backend_does_not_republish_joint_states(ros):
    from rclpy.parameter import Parameter
    node = ArmHwBridgeNode(parameter_overrides=[Parameter('backend', value='gazebo')])
    hw, held = [], []
    node._hw_pub.publish, node._setpoint_pub.publish = hw.append, held.append
    try:
        assert node._js_pub is None and isinstance(node._backend, GazeboArmBackend)
        node._on_timer()
        assert not hw and not held  # silent until Gazebo publishes real arm joint states
        ready = node._cfg.presets['ready']
        node._backend.update_joint_state(JointState(name=list(ready), position=[ready[n] for n in ready]))
        node._on_timer()
        assert len(hw) == 1 and len(held) == 1 and held[-1].header.stamp == hw[-1].header.stamp
        assert hw[-1].header.frame_id == 'hold'
        # default gazebo initial_preset='' holds the live pose on restart instead of swinging back to stowed
        assert math.isclose(held[-1].position[0], ready[held[-1].name[0]], abs_tol=1e-4)
    finally:
        node.destroy_node()
