"""Unit and localhost-UDP loopback tests for arm_coordinator, arm_hw_bridge, and UDP protocol."""

import math
import socket
from arm_controller.arm_config import load_arm_config
from arm_controller.arm_coordinator_node import ArmMotionPlanner
from arm_controller.arm_hw_bridge_node import MockArmBackend, UdpArmBackend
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
