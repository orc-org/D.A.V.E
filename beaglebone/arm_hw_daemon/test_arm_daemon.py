"""Unit and full Jetson-to-BeagleBone UDP+CAN loopback tests for arm_hw_daemon."""

import math
from pathlib import Path
import sys

DAEMON_DIR = Path(__file__).resolve().parent
REPO_ROOT = DAEMON_DIR.parents[1]
CFG_PATH = REPO_ROOT / 'ros2_ws' / 'src' / 'rover_description' / 'config' / 'arm_config.yaml'
sys.path.insert(0, str(DAEMON_DIR))
sys.path.insert(0, str(REPO_ROOT / 'ros2_ws' / 'src' / 'arm_controller'))

from arm_daemon import ArmHardwareDaemon
from cubemars_mit import (
    MitLimits, joint_to_motor, motor_to_joint,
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
        p0 = daemon.cmd_pos['shoulder_pitch']
        # inject huge jump target; daemon slew limiter must cap single 5 ms step to max_vel * dt
        daemon._rx_mode, daemon._last_rx_s = 'track', 10.0
        daemon._rx_joints = {'shoulder_pitch': {'p': 10.0, 'v': 5.0, 't_ff': -5.0}}
        daemon.step(now_s=10.005, dt=0.005)
        assert daemon.mode == 'track' and daemon.watchdog_ok
        assert abs(daemon.cmd_pos['shoulder_pitch'] - p0) <= 0.6 * 0.005 + 1e-6

        # expire 200 ms watchdog -> must switch to active-hold at measured position
        daemon.step(now_s=10.30, dt=0.005)
        assert daemon.mode == 'hold' and not daemon.watchdog_ok
        assert math.isclose(daemon.cmd_pos['shoulder_pitch'], daemon.measured['shoulder_pitch']['p'], abs_tol=1e-5)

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

        # software E-stop pulls P8.16 low and must keep reporting 'estop' even after ARMED_MON drops low
        daemon._rx_mode, daemon._last_rx_s = 'estop', t + 0.005
        daemon.step(now_s=t + 0.005, dt=0.005)
        assert daemon.cape.disarm_n == 0 and daemon.hw_armed is False and daemon.mode == 'estop'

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
