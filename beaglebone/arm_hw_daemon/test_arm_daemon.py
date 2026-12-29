"""Unit and full Jetson-to-BeagleBone UDP+CAN loopback tests for arm_hw_daemon."""

import json
import math
from pathlib import Path
import sys

DAEMON_DIR = Path(__file__).resolve().parent
REPO_ROOT = DAEMON_DIR.parents[1]
CFG_PATH = REPO_ROOT / 'ros2_ws' / 'src' / 'rover_description' / 'config' / 'arm_config.yaml'
sys.path.insert(0, str(DAEMON_DIR))
sys.path.insert(0, str(REPO_ROOT / 'ros2_ws' / 'src' / 'arm_controller'))

from arm_daemon import ArmHardwareDaemon, parse_command
from can_transport import MockCanBus
from cubemars_mit import (
    ENTER_MOTOR_MODE, MitLimits, joint_to_motor, motor_to_joint,
    pack_mit_command, pack_mit_reply, unpack_mit_command, unpack_mit_reply,
)
from arm_controller.arm_config import load_arm_config
from arm_controller.arm_hw_bridge_node import UdpArmBackend


def test_cubemars_mit_command_and_reply_roundtrip():
    lim = MitLimits()
    cmd = pack_mit_command(-1.23, 2.5, 35.0, 2.5, -9.4, lim)
    assert len(cmd) == 8
    p, v, kp, kd, t = unpack_mit_command(cmd, lim)
    assert math.isclose(p, -1.23, abs_tol=1e-3) and math.isclose(v, 2.5, abs_tol=0.05)
    assert math.isclose(kp, 35.0, abs_tol=0.2) and math.isclose(kd, 2.5, abs_tol=0.01)
    assert math.isclose(t, -9.4, abs_tol=0.02)

    rep = pack_mit_reply(2, 0.85, -1.2, 4.5, temp_c=47.0, err=3, lim=lim)
    cid, rp, rv, rt, temp, err = unpack_mit_reply(rep, lim)
    assert cid == 2 and err == 3 and math.isclose(temp, 47.0, abs_tol=0.5)
    assert math.isclose(rp, 0.85, abs_tol=1e-3) and math.isclose(rv, -1.2, abs_tol=0.05) and math.isclose(rt, 4.5, abs_tol=0.02)

    # sign=-1 and non-zero zero_offset_rad must invert cleanly
    pm, vm, tm = joint_to_motor(-0.6, 0.4, -5.0, sign=-1, zero_offset_rad=0.15)
    pj, vj, tj = motor_to_joint(pm, vm, tm, sign=-1, zero_offset_rad=0.15)
    assert math.isclose(pj, -0.6, abs_tol=1e-6) and math.isclose(vj, 0.4, abs_tol=1e-6) and math.isclose(tj, -5.0, abs_tol=1e-6)


def test_daemon_slew_limit_watchdog_and_thermal_fault():
    daemon = ArmHardwareDaemon(CFG_PATH, mock_can=True, bind_host='127.0.0.1', cmd_port=0, state_port=0)
    try:
        daemon.start()
        daemon.step(now_s=10.0, dt=0.005)  # first step reads where the motors are
        p0 = daemon.cmd_pos['shoulder_pitch']
        # inject huge jump target; daemon slew limiter must cap single 5 ms step to max_vel * dt
        daemon._rx_mode, daemon._last_rx_s = 'track', 10.0
        daemon._rx_joints = {'shoulder_pitch': {'p': 10.0, 'v': 5.0, 't_ff': -5.0}}
        daemon.step(now_s=10.005, dt=0.005)
        assert daemon.mode == 'track' and daemon.watchdog_ok
        assert abs(daemon.cmd_pos['shoulder_pitch'] - p0) <= 0.6 * 0.005 + 1e-6

        # expire 200 ms watchdog -> must hold, and keep the same setpoint tick after tick
        held = daemon.cmd_pos['shoulder_pitch']
        for i in range(10):
            daemon.step(now_s=10.30 + 0.005 * i, dt=0.005)
            assert daemon.mode == 'hold' and not daemon.watchdog_ok and daemon.cmd_pos['shoulder_pitch'] == held

        # thermal trip (>= 75 C) must latch fault and force 'hold' even with fresh track packets
        daemon.bus.temp_c[1] = 80.0
        daemon._last_rx_s = 10.35
        daemon.step(now_s=10.355, dt=0.005)
        daemon.step(now_s=10.360, dt=0.005)
        assert daemon.fault_latched and daemon.mode == 'hold'
    finally:
        daemon.close()


def test_full_jetson_udp_to_beaglebone_can_loopback():
    cfg = load_arm_config(CFG_PATH)
    # bind Jetson UdpArmBackend on an ephemeral port, then point daemon's state_port at it
    jetson = UdpArmBackend(cfg, host='127.0.0.1', cmd_port=0, state_port=0)
    daemon = ArmHardwareDaemon(CFG_PATH, mock_can=True, bind_host='127.0.0.1', cmd_port=0, state_port=jetson.bound_port)
    jetson.dest = ('127.0.0.1', daemon.bound_cmd_port)
    try:
        daemon.start()
        target = cfg.presets['ready']
        t_sim = 1.0
        for step_idx in range(160):
            if step_idx % 4 == 0:  # Jetson streams at 50 Hz
                jetson.step(target, {}, {'shoulder_pitch': -6.0}, 'track', 0.02, cmd_fresh=True, ts_ms=int(t_sim * 1000))
            daemon.step(now_s=t_sim, dt=0.005)  # BeagleBone runs at 200 Hz
            t_sim += 0.005
        # one final Jetson drain to pick up newest BeagleBone reply
        telem = jetson.step(target, {}, {'shoulder_pitch': -6.0}, 'track', 0.02, cmd_fresh=True, ts_ms=int(t_sim * 1000))
        assert daemon.bus.tx_count > 100 and jetson.rx_count > 10 and jetson.watchdog_ok
        # shoulder_pitch moved smoothly from stowed (-1.396 rad) toward ready (-0.785 rad) through real MIT CAN bytes
        assert jetson.pos['shoulder_pitch'] > cfg.presets['stowed']['shoulder_pitch'] + 0.3
        assert math.isclose(jetson.pos['gripper'], target['gripper'], abs_tol=0.01)
        assert telem['shoulder_pitch']['temp'] == 32.0 and jetson.hw_armed is True
    finally:
        jetson.close()
        daemon.close()


def test_cape_watchdog_heartbeat_disarm_and_pca9685_servo():
    from cape_io import CapeSafetyIO
    from bench_check import _send_and_read
    from can_transport import MockCanBus
    from cubemars_mit import ENTER_MOTOR_MODE

    daemon = ArmHardwareDaemon(CFG_PATH, mock_can=True, bind_host='127.0.0.1', cmd_port=0, state_port=0)
    try:
        daemon.start()
        # 20 Hz square wave (25 ms half-period = 40 edges/s) over 250 ms should emit ~10 edges
        t = 1.0
        for _ in range(50):
            daemon._rx_mode, daemon._last_rx_s = 'track', t
            daemon.step(now_s=t, dt=0.005)
            t += 0.005
        assert daemon.cape.hb_toggles >= 9 and daemon.cape.disarm_n == 1

        # physical ARM button disarmed (P8.27 low) must force 'hold' even with fresh track commands
        daemon.cape.mock_hw_armed = False
        daemon._rx_mode, daemon._last_rx_s = 'track', t
        daemon.step(now_s=t, dt=0.005)
        assert daemon.hw_armed is False and daemon.mode == 'hold'

        # software E-stop freezes in software without tripping P8.16 SW_DISARM# (recoverable remotely); keeps 'estop' if disarmed
        daemon._rx_mode, daemon._last_rx_s = 'estop', t + 0.005
        daemon.step(now_s=t + 0.005, dt=0.005)
        assert daemon.cape.disarm_n == 1 and daemon.hw_armed is False and daemon.mode == 'estop'

        # real-hardware CapeSafetyIO without bound GPIO must fail closed (hw_armed=False); --no-cape mocks cape I/O
        real_cape = CapeSafetyIO(mock=False)
        assert real_cape.tick(now_s=2.0, sw_disarm=False) is False
        real_cape.close()
        no_cape_d = ArmHardwareDaemon(CFG_PATH, mock_can=True, bind_host='127.0.0.1', cmd_port=0, state_port=0, no_cape=True)
        assert no_cape_d.cape.mock is True and no_cape_d.hw_armed is True
        no_cape_d.close()

        # verify cape GPIO pin map and PCA9685 servo settings loaded from arm_config.yaml
        assert daemon.cape.pins == {'hb': 'P8_23', 'disarm': 'P8_16', 'armed': 'P8_27'} and daemon.servo.freq_hz == 50.0
        # PCA9685 50 Hz servo math: 1500 us out of 20000 us -> ~307 ticks
        assert abs(daemon.servo.us_to_ticks(1500.0) - 307) <= 1
        assert 0 in daemon.servo.last_ticks

        # bench_check filters replies by target CAN ID and ignores unrelated motors
        bus = MockCanBus(initial_positions={1: 0.2, 2: -0.5})
        bus.send(2, ENTER_MOTOR_MODE)  # queue an unrelated motor-2 reply first
        rep = _send_and_read(bus, 1, ENTER_MOTOR_MODE, MitLimits(), timeout_s=0.0)
        assert rep is not None and rep[0] == 1 and math.isclose(rep[1], 0.2, abs_tol=0.02)
    finally:
        daemon.close()


def test_mit_scaling_matches_the_ak45_36_row_of_the_cubemars_manual():
    daemon = _daemon()
    try:
        assert daemon.lim == MitLimits(p_max=12.5, v_max=6.0, kp_max=500.0, kd_max=5.0, t_max=34.0)
        assert pack_mit_command(12.5, 6.0, 500.0, 5.0, 34.0, daemon.lim) == bytes([0xFF] * 8)
        assert pack_mit_command(0.0, 0.0, 0.0, 0.0, 17.0, daemon.lim)[6:] == bytes([0x0B, 0xFF])  # half of full torque
    finally:
        daemon.close()


def _daemon():
    return ArmHardwareDaemon(CFG_PATH, mock_can=True, bind_host='127.0.0.1', cmd_port=0, state_port=0)


def _track(daemon, now_s, q, t_ff=None):
    daemon._rx_mode, daemon._last_rx_s = 'track', now_s
    daemon._rx_joints = {n: {'p': p} for n, p in q.items()}
    daemon._t_ff.update(t_ff or {})


class SaggingBus(MockCanBus):
    """Motor whose output settles where the spring torque kp*(p_des - p) + t_ff balances a constant load."""
    load = 0.0

    def send(self, can_id, data):
        if can_id != 1 or data[:7] == bytes([0xFF] * 7):
            return super().send(can_id, data)
        p_des, _, kp, _, t_ff = unpack_mit_command(data, self.lim)
        self.pos[1] += 0.2 * (p_des + (t_ff + self.load) / kp - self.pos[1])
        self._rx_queue.append((1, pack_mit_reply(1, self.pos[1], 0.0, 0.0, 32.0, 0, self.lim)))


def test_hold_does_not_creep_down_under_an_unmodelled_payload():
    daemon = _daemon()
    daemon.bus.__class__ = SaggingBus
    try:
        daemon.start()
        q = {'shoulder_pitch': -0.5}
        t = 10.0
        for _ in range(600):  # 3 s: drive out and settle under 5 N*m the gravity model doesn't know about
            _track(daemon, t, q)
            daemon.bus.load = 5.0
            daemon.step(t, 0.005)
            t += 0.005
        settled = daemon.measured['shoulder_pitch']['p']
        assert settled > -0.5 + 0.1  # it does sag a bit while tracking
        for _ in range(1000):  # link lost, 5 s of hold
            daemon.step(t + 1.0, 0.005)
            t += 0.005
        assert daemon.mode == 'hold'
        assert abs(daemon.measured['shoulder_pitch']['p'] - settled) < 0.005
    finally:
        daemon.close()


def test_hold_stops_pushing_far_past_an_obstacle():
    daemon = _daemon()
    try:
        daemon.start()
        daemon.step(10.0, 0.005)
        daemon.mode, here = 'track', daemon.measured['shoulder_pitch']['p']
        daemon.cmd_pos['shoulder_pitch'] = here + 1.0  # setpoint ran away while the arm was blocked
        daemon.step(11.0, 0.005)
        assert daemon.mode == 'hold'
        assert math.isclose(daemon.cmd_pos['shoulder_pitch'] - here, daemon.hold_max_lead, abs_tol=0.02)
    finally:
        daemon.close()


def test_no_setpoint_before_a_motor_reports_and_no_jump_when_it_returns():
    daemon = _daemon()
    silent, sent, real_send = {2}, [], daemon.bus.send

    def send(cid, data):
        sent.append((cid, bytes(data)))
        if cid not in silent:
            real_send(cid, data)
    daemon.bus.send = send
    try:
        daemon.start()
        t = 10.0
        for _ in range(50):
            _track(daemon, t, {'shoulder_pitch': 0.0, 'elbow_pitch': 0.0})
            daemon.step(t, 0.005)
            t += 0.005
        assert daemon.mode == 'hold' and daemon.measured['elbow_pitch'] | {'v': 0.0} == {'p': None, 'v': 0.0, 'c': 0.0, 'temp': 0.0, 'err': 0, 'online': False}
        assert all(d == ENTER_MOTOR_MODE for c, d in sent if c == 2)

        def run(n):
            nonlocal t
            for _ in range(n):
                _track(daemon, t, {'shoulder_pitch': 0.0, 'elbow_pitch': 0.0})
                daemon.step(t, 0.005)
                t += 0.005
        silent.clear()
        run(100)
        assert daemon.mode == 'track' and daemon.measured['elbow_pitch']['online']
        # motor loses power, the joint drops, power comes back: the setpoint starts from the dropped position
        silent.add(2)
        run(10)
        assert daemon.mode == 'track'  # less than motor_timeout_ms, not offline yet
        run(30)
        assert daemon.mode == 'hold' and daemon.measured['elbow_pitch']['p'] is None  # no stale pose for the Jetson
        daemon.bus.pos[2] = 2.3
        silent.clear()
        run(2)
        assert abs(daemon.cmd_pos['elbow_pitch'] - 2.3) < 0.02
    finally:
        daemon.close()


def test_can_errors_and_bad_packets_do_not_stop_the_daemon():
    good = {'seq': 5, 'mode': 'track', 'joints': {'shoulder_pitch': {'p': -1.0, 'v': 0.0, 't_ff': 1.0}}}
    assert parse_command(json.dumps(good).encode())['joints']['shoulder_pitch']['p'] == -1.0
    for bad in ({'p': None}, {'p': 'x'}, {'p': float('nan')}, {'t_ff': float('inf')}, 3, None, [1]):
        assert parse_command(json.dumps({**good, 'joints': {'shoulder_pitch': bad}}).encode()) is None, bad
    for raw in (b'[' * 3900, b'', b'[]', b'null', b'\xff', b'{"mode":"track"}', b'{"mode":["track"],"joints":{}}'):
        assert parse_command(raw) is None, raw

    daemon = _daemon()
    try:
        daemon.start()
        daemon.step(10.0, 0.005)
        held, real_send = daemon.cmd_pos['shoulder_pitch'], daemon.bus.send

        def broken(*_a):
            raise OSError(105, 'No buffer space available')
        daemon.bus.send = broken
        for i in range(40):
            _track(daemon, 10.0 + 0.005 * i, {'shoulder_pitch': held})
            daemon.step(10.0 + 0.005 * i, 0.005)
        assert daemon.mode == 'hold' and not daemon.measured['shoulder_pitch']['online']
        daemon.bus.send = real_send
        for i in range(3):
            _track(daemon, 10.5, {'shoulder_pitch': held})
            daemon.step(10.5, 0.005)
        assert daemon.mode == 'track'
    finally:
        daemon.close()


def test_old_packets_are_ignored_but_a_restarted_jetson_is_not():
    import socket
    daemon, tx = _daemon(), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(seq, now_s):
        pkt = {'seq': seq, 'mode': 'track', 'joints': {'shoulder_pitch': {'p': seq / 1000.0}}}
        tx.sendto(json.dumps(pkt).encode(), ('127.0.0.1', daemon.bound_cmd_port))
        for _ in range(200):  # loopback delivery is not instant on every OS
            daemon._drain_udp_commands(now_s)
            if daemon._rx_seq == seq:
                return True
        return False
    try:
        assert send(100, 10.0) and not send(5, 10.05) and daemon._rx_seq == 100
        assert send(1, 11.0)
    finally:
        tx.close(); daemon.close()


def _sent_to(daemon, can_id):
    out, real = [], daemon.bus.send

    def send(cid, data):
        if cid == can_id:
            out.append(bytes(data))
        real(cid, data)
    daemon.bus.send = send
    return out


def test_gravity_torque_is_kept_through_a_hold_and_limited():
    daemon = _daemon()
    try:
        daemon.start()
        sent = _sent_to(daemon, 1)
        for t_ff, expect in ((-6.0, -6.0), (-99.0, -18.0)):
            _track(daemon, 10.0, {'shoulder_pitch': -1.0}, {'shoulder_pitch': t_ff})
            for now in (10.0, 10.005, 11.0, 12.0):  # last two: Jetson gone
                daemon.step(now, 0.005)
                assert math.isclose(unpack_mit_command(sent[-1], daemon.lim)[4], expect, abs_tol=0.02)
            assert daemon.mode == 'hold'
    finally:
        daemon.close()


def test_gravity_torque_from_a_real_packet_outlives_the_jetson():
    import socket
    import time
    daemon, tx = _daemon(), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        daemon.start()
        sent = _sent_to(daemon, 1)
        pkt = {'seq': 1, 'mode': 'track', 'joints': {'shoulder_pitch': {'p': -1.0, 't_ff': -6.0}}}
        tx.sendto(json.dumps(pkt).encode(), ('127.0.0.1', daemon.bound_cmd_port))
        time.sleep(0.05)
        daemon.step(10.0, 0.005)
        assert daemon.mode == 'track'
        daemon.step(12.0, 0.005)
        assert daemon.mode == 'hold' and math.isclose(unpack_mit_command(sent[-1], daemon.lim)[4], -6.0, abs_tol=0.02)
    finally:
        daemon.close(); tx.close()


def test_overheated_motor_keeps_its_setpoint_when_the_fault_is_cleared():
    daemon = _daemon()
    try:
        daemon.start()
        daemon.step(10.0, 0.005)
        held = daemon.cmd_pos['shoulder_pitch'] = daemon.measured['shoulder_pitch']['p'] - 0.12  # sags under a load
        sent = _sent_to(daemon, 1)
        for temp in (80, 74, 80, 74):
            daemon.bus.temp_c[1] = temp
            for _ in range(3):
                daemon._rx_mode, daemon._last_rx_s = 'estop', 10.1
                daemon.step(10.1, 0.005)
            assert daemon.fault_latched == (temp == 80)
        assert daemon.cmd_pos['shoulder_pitch'] == held and ENTER_MOTOR_MODE not in sent
    finally:
        daemon.close()


def test_estop_does_not_clear_a_fault_while_a_motor_is_off():
    daemon = _daemon()
    try:
        daemon.start()
        daemon.step(10.0, 0.005)
        daemon.bus.recv = lambda: None
        for _ in range(60):
            daemon.step(10.1, 0.005)
        daemon.fault_latched, daemon._rx_mode = True, 'estop'
        daemon.step(10.1, 0.005)
        assert daemon.fault_latched
    finally:
        daemon.close()


def test_state_packet_reports_the_held_setpoint():
    import socket
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', 0))
    rx.settimeout(1.0)
    daemon = _daemon()
    daemon._jetson_ip, daemon.state_port = '127.0.0.1', rx.getsockname()[1]
    real_recv, daemon.bus.recv = daemon.bus.recv, lambda: None  # no motor has answered yet
    try:
        daemon.step(10.0, 0.005)
        first = json.loads(rx.recvfrom(4096)[0])['joints']
        assert first['elbow_pitch']['p'] is None and first['elbow_pitch']['cmd'] is None
        daemon.bus.recv = real_recv
        daemon.step(10.005, 0.005)
        rx.recvfrom(4096)
        daemon.cmd_pos['elbow_pitch'] = 1.5
        daemon.step(10.01, 0.005)
        assert json.loads(rx.recvfrom(4096)[0])['joints']['elbow_pitch']['cmd'] == 1.5
    finally:
        daemon.close(); rx.close()


def test_joint_resting_past_its_limit_stays_and_a_stall_does_not_jump():
    daemon = _daemon()
    try:
        daemon.bus.pos[1] = math.radians(45.0)  # limit is 25
        daemon.start()
        for i in range(100):
            _track(daemon, 10.0 + i * 0.005, {'shoulder_pitch': math.radians(45.0)})
            daemon.step(10.0 + i * 0.005, 0.005)
        assert abs(daemon.cmd_pos['shoulder_pitch'] - math.radians(45.0)) < 1e-3
        _track(daemon, 10.5, {'shoulder_pitch': math.radians(60.0)})
        daemon.step(10.5, 0.005)
        assert daemon.cmd_pos['shoulder_pitch'] <= math.radians(45.0) + 1e-3
        before = daemon.cmd_pos['shoulder_pitch']
        _track(daemon, 11.0, {'shoulder_pitch': 0.0})
        daemon.step(11.0, 0.5)  # the BeagleBone was stuck for half a second
        assert abs(daemon.cmd_pos['shoulder_pitch'] - before) <= 0.6 * 0.05 + 1e-6
    finally:
        daemon.close()


def test_estop_restarts_a_motor_that_switched_itself_off():
    daemon = _daemon()
    try:
        daemon.start()
        daemon.step(10.0, 0.005)
        daemon.bus.err[1], daemon.bus.enabled[1] = 2, False  # over-current, driver off but still answering
        for _ in range(3):
            daemon._rx_mode, daemon._last_rx_s = 'estop', 10.1
            daemon.step(10.1, 0.005)
        assert daemon.fault_latched and not daemon.bus.enabled[1]  # error still there
        daemon.bus.err[1], daemon.bus.pos[1] = 0, 0.2
        for _ in range(3):
            daemon.step(10.1, 0.005)
        assert not daemon.fault_latched and daemon.bus.enabled[1]
        assert abs(daemon.cmd_pos['shoulder_pitch'] - 0.2) < 1e-3
    finally:
        daemon.close()


def test_estop_clears_a_fault_once_the_motor_is_fine():
    daemon = _daemon()
    try:
        daemon.start()
        daemon.bus.temp_c[1] = 80.0
        for i in range(3):
            daemon._rx_mode, daemon._last_rx_s = 'estop', 10.0 + i * 0.005
            daemon.step(10.0 + i * 0.005, 0.005)
        assert daemon.fault_latched and daemon.mode == 'hold'  # still hot, E-stop alone doesn't clear it
        daemon.bus.temp_c[1] = 50.0
        for i in range(3):
            daemon._rx_mode, daemon._last_rx_s = 'track', 10.1
            daemon.step(10.1, 0.005)
        assert daemon.fault_latched  # cooled down, but nobody acknowledged it
        for i in range(2):
            daemon._rx_mode = 'estop'
            daemon.step(10.1, 0.005)
        assert not daemon.fault_latched and daemon.mode == 'estop'
    finally:
        daemon.close()


def test_bench_zero_clears_stiffness_and_sends_zero_target():
    import bench_check
    from cubemars_mit import ENTER_MOTOR_MODE, SET_ZERO_POSITION, unpack_mit_command
    lim, sent, bus = MitLimits(), [], MockCanBus(initial_positions={1: 0.25})
    orig = bus.send; bus.send = lambda cid, data: (sent.append((cid, data)), orig(cid, data))[1]
    bus.send(1, ENTER_MOTOR_MODE); sent.clear()
    rep = bench_check.zero_bench_motor(bus, 1, 5.0, 0.5, lim)
    assert len(sent) == 3 and sent[1][1] == SET_ZERO_POSITION and unpack_mit_command(sent[0][1], lim)[2:4] == (0.0, 0.0)
    p2, _, kp2, kd2, _ = unpack_mit_command(sent[2][1], lim)
    assert abs(p2) < 1e-2 and abs(kp2 - 5.0) < 0.2 and abs(kd2 - 0.5) < 0.05 and rep is not None and abs(rep[1]) < 1e-2
