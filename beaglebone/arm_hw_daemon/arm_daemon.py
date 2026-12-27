#!/usr/bin/env python3
"""Standalone 200 Hz BeagleBone AI-64 arm daemon (UDP <-> CubeMars AK45-36 SocketCAN, zero ROS deps)."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import signal
import socket
import sys
import time
from typing import Any, Dict, List, Optional, Tuple
import yaml

# allow running directly as a script on BeagleBone Debian without installing a wheel
sys.path.insert(0, str(Path(__file__).resolve().parent))
from can_transport import MockCanBus, SocketCanBus
from cape_io import CapeSafetyIO, Pca9685Servo
from cubemars_mit import ENTER_MOTOR_MODE, EXIT_MOTOR_MODE, MitLimits, joint_to_motor, motor_to_joint, pack_mit_command, unpack_mit_reply

VALID_MODES = ('track', 'hold', 'estop')


@dataclass(frozen=True)
class MotorSpec:
    """Per-joint actuator parameters parsed directly from arm_config.yaml."""
    name: str              # joint name matching arm_config.yaml and UDP packet keys
    driver_type: str       # 'cubemars_mit' (CAN motor) or 'pwm_servo' (gripper)
    min_pos: float         # lower soft limit (rad for revolute, m for prismatic)
    max_pos: float         # upper soft limit (rad for revolute, m for prismatic)
    max_vel: float         # per-tick slew speed cap (rad/s or m/s)
    max_torque_nm: float   # feedforward torque clamp ceiling (N*m)
    can_id: int = 0        # 11-bit CubeMars CAN node ID on can0
    kp: float = 0.0        # CubeMars MIT position stiffness gain (N*m/rad)
    kd: float = 0.0        # CubeMars MIT velocity damping gain (N*m*s/rad)
    sign: int = 1          # +1 or -1 to align motor rotation direction with ROS axis
    zero_offset_rad: float = 0.0  # mechanical zero-angle offset (rad)
    pwm_chip: int = 0      # Linux sysfs /sys/class/pwm/pwmchipN index for gripper
    min_us: int = 600      # servo pulse width at min_pos (microseconds)
    max_us: int = 2400     # servo pulse width at max_pos (microseconds)


def _write_pwm_us(pwm_chip: int, pulse_us: int) -> None:
    """Write pulse width (microseconds) to Linux sysfs PWM on BeagleBone (no-op if sysfs absent)."""
    duty_path = Path(f'/sys/class/pwm/pwmchip{pwm_chip}/pwm0/duty_cycle')
    if duty_path.exists():
        try:
            duty_path.write_text(str(int(pulse_us) * 1000), encoding='utf-8')  # sysfs expects nanoseconds
        except OSError:
            pass


def load_daemon_config(path: Path) -> Tuple[Dict[str, Any], float, List[MotorSpec], Dict[str, float]]:
    """Parse network, thermal ceiling, joint motor specs, and stowed preset from arm_config.yaml."""
    raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    net, max_temp_c = dict(raw.get('network') or {}), float((raw.get('safety') or {}).get('max_temp_c', 75.0))
    stowed_raw, specs, stowed = (raw.get('presets') or {}).get('stowed') or {}, [], {}
    for e in raw['joints']:
        name, drv = str(e['name']), (e.get('driver') or {})
        if e.get('type', 'revolute') == 'revolute':
            lo, hi = e['limits_deg']
            min_p, max_p, max_v = math.radians(float(lo)), math.radians(float(hi)), float(e.get('max_vel_rad_s', 0.5))
            stowed[name] = math.radians(float(stowed_raw.get(name, 0.0)))
        else:
            lo, hi = e['limits_m']
            min_p, max_p, max_v = float(lo), float(hi), float(e.get('max_vel_m_s', 0.05))
            stowed[name] = float(stowed_raw.get(name, 0.0))
        specs.append(MotorSpec(
            name=name, driver_type=str(drv.get('type', 'cubemars_mit')),
            min_pos=min_p, max_pos=max_p, max_vel=max_v, max_torque_nm=float(e.get('max_torque_nm', 10.0)),
            can_id=int(drv.get('can_id', 0)), kp=float(drv.get('kp', 25.0)), kd=float(drv.get('kd', 2.0)),
            sign=int(drv.get('sign', 1)), zero_offset_rad=float(drv.get('zero_offset_rad', 0.0)),
            pwm_chip=int(drv.get('pwm_chip', 0)), min_us=int(drv.get('min_us', 600)), max_us=int(drv.get('max_us', 2400)),
        ))
    return net, max_temp_c, specs, stowed


class ArmHardwareDaemon:
    """Real-time UDP <-> CubeMars MIT SocketCAN daemon with 200 ms active-hold watchdog."""

    def __init__(
        self, config_path: Path, mock_can: bool = False, bind_host: str = '0.0.0.0',
        cmd_port: Optional[int] = None, state_port: Optional[int] = None,
        can_iface: str = 'can0', lim: MitLimits = MitLimits(), no_cape: bool = False,
    ):
        net, self.max_temp_c, self.specs, stowed = load_daemon_config(config_path)
        self.lim, self.mock_can = lim, bool(mock_can)
        self.rate_hz = max(20.0, float(net.get('control_rate_hz', 200)))
        self.watchdog_s = float(net.get('watchdog_timeout_ms', 200)) * 1e-3  # active-hold timeout (s)
        self.state_port = int(state_port if state_port is not None else net.get('state_port', 5501))
        self._by_id = {s.can_id: s for s in self.specs if s.driver_type == 'cubemars_mit'}

        # initialize CAN transport (seed MockCanBus motors at stowed preset in motor coordinates)
        if self.mock_can:
            init_m = {s.can_id: joint_to_motor(stowed.get(s.name, 0.0), 0.0, 0.0, s.sign, s.zero_offset_rad)[0] for s in self._by_id.values()}
            self.bus = MockCanBus(initial_positions=init_m, lim=self.lim)
        else:
            self.bus = SocketCanBus(can_iface)

        # non-blocking UDP socket listening for Jetson commands on cmd_port
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((bind_host, int(cmd_port if cmd_port is not None else net.get('cmd_port', 5500))))
        self._sock.setblocking(False)
        self.bound_cmd_port: int = self._sock.getsockname()[1]  # actual port (useful when cmd_port=0)

        self.measured = {s.name: {'p': stowed.get(s.name, 0.0), 'v': 0.0, 'c': 0.0, 'temp': 25.0, 'err': 0} for s in self.specs}
        self.cmd_pos = {s.name: stowed.get(s.name, 0.0) for s in self.specs}  # setpoint that goes to the motors on each tick
        self._rx_joints: Dict[str, Dict[str, float]] = {}  # latest raw targets from Jetson UDP packet
        self._rx_mode, self._rx_seq, self._last_rx_s = 'hold', 0, -1e9  # monotonic time of newest valid UDP packet
        self._jetson_ip: Optional[str] = None  # auto-learned from incoming Jetson command packets
        cape_cfg = dict((yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}).get('cape') or {})
        cape_mock = self.mock_can or bool(no_cape)  # allow real-CAN bench testing before cape PCB is installed
        self.mode, self.watchdog_ok, self.fault_latched, self.hw_armed = 'hold', False, False, bool(cape_mock)
        self.cape = CapeSafetyIO(
            mock=cape_mock, heartbeat_hz=float(cape_cfg.get('heartbeat_hz', 20.0)),
            heartbeat_pin=str(cape_cfg.get('heartbeat_pin', 'P8_23')),
            disarm_pin=str(cape_cfg.get('disarm_pin', 'P8_16')), armed_pin=str(cape_cfg.get('armed_pin', 'P8_27')),
        )
        self.servo = Pca9685Servo(
            bus_num=int(cape_cfg.get('pca9685_i2c_bus', 2)), addr=int(cape_cfg.get('pca9685_addr', 0x40)),
            freq_hz=float(cape_cfg.get('servo_freq_hz', 50.0)), mock=cape_mock,
        )

    def start(self) -> None:
        """Enable all CubeMars motors in MIT mode and seed cmd_pos from initial encoder feedback."""
        for s in self._by_id.values():
            self.bus.send(s.can_id, ENTER_MOTOR_MODE)
        self._drain_can_replies()
        for s in self.specs:
            self.cmd_pos[s.name] = self.measured[s.name]['p']

    def _drain_udp_commands(self, now_s: float) -> None:
        while True:
            try:
                raw, addr = self._sock.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                data = json.loads(raw.decode('utf-8'))
                if not isinstance(data, dict) or data.get('mode') not in VALID_MODES or not isinstance(data.get('joints'), dict):
                    continue
                self._rx_seq, self._rx_mode, self._rx_joints, self._last_rx_s, self._jetson_ip = int(data['seq']), str(data['mode']), data['joints'], now_s, addr[0]
            except Exception:
                continue

    def _drain_can_replies(self) -> None:
        while True:
            item = self.bus.recv()
            if item is None:
                break
            try:
                cid, pm, vm, tm, temp_c, err = unpack_mit_reply(item[1], self.lim) # m is for motor-frame
            except ValueError:
                continue
            spec = self._by_id.get(cid)
            if spec is None:
                continue
            pj, vj, tj = motor_to_joint(pm, vm, tm, spec.sign, spec.zero_offset_rad) # j is for joint-frame
            self.measured[spec.name] = {'p': round(pj, 5), 'v': round(vj, 4), 'c': round(tj, 3), 'temp': round(temp_c, 1), 'err': int(err)}
            if temp_c >= self.max_temp_c or err != 0:
                self.fault_latched = True

    def step(self, now_s: float, dt: float) -> None:
        """Execute one deterministic control tick: UDP RX -> safety/slew -> CAN TX/RX -> UDP TX."""
        dt = max(1e-4, float(dt))
        self._drain_udp_commands(now_s)
        self.watchdog_ok = (now_s - self._last_rx_s) <= self.watchdog_s
        sw_disarm = self.fault_latched or (self._rx_mode == 'estop')
        self.hw_armed = self.cape.tick(now_s, sw_disarm=sw_disarm)
        if self._rx_mode == 'estop':
            self.mode = 'estop'  # preserve estop telemetry even after SW_DISARM# drops ARMED_MON
        elif not self.hw_armed or self.fault_latched or not self.watchdog_ok or self._rx_mode == 'hold':
            self.mode = 'hold'
        else:
            self.mode = 'track'
        for s in self.specs:
            rx = self._rx_joints.get(s.name) or {}
            t_ff = max(-s.max_torque_nm, min(s.max_torque_nm, float(rx.get('t_ff', 0.0))))
            if self.mode == 'track' and 'p' in rx:
                # clamp to soft joint limits and per-tick slew rate so bad packets can never snap the arm
                target = max(s.min_pos, min(s.max_pos, float(rx['p'])))
                self.cmd_pos[s.name] += max(-s.max_vel * dt, min(s.max_vel * dt, target - self.cmd_pos[s.name]))
                v_des = max(-s.max_vel, min(s.max_vel, float(rx.get('v', 0.0))))
            else:
                # active position hold against gravity at last measured encoder angle (never go limp)
                self.cmd_pos[s.name], v_des = self.measured[s.name]['p'], 0.0
            if s.driver_type == 'cubemars_mit':
                pm, vm, tff_m = joint_to_motor(self.cmd_pos[s.name], v_des, t_ff, s.sign, s.zero_offset_rad)
                self.bus.send(s.can_id, pack_mit_command(pm, vm, s.kp, s.kd, tff_m, self.lim))
            elif s.driver_type == 'pwm_servo':
                self.measured[s.name]['p'] = round(self.cmd_pos[s.name], 5)
                frac = (self.cmd_pos[s.name] - s.min_pos) / max(1e-6, s.max_pos - s.min_pos)
                pulse_us = s.min_us + frac * (s.max_us - s.min_us)
                self.servo.set_pulse_us(s.pwm_chip, pulse_us)
                if (not self.mock_can) and (not self.servo.is_open):
                    _write_pwm_us(s.pwm_chip, int(pulse_us))
        self._drain_can_replies()
        if self._jetson_ip is not None:
            pkt = json.dumps({'seq': self._rx_seq, 'mode': self.mode, 'watchdog_ok': self.watchdog_ok, 'hw_armed': self.hw_armed, 'joints': self.measured}, separators=(',', ':')).encode('utf-8')
            try:
                self._sock.sendto(pkt, (self._jetson_ip, self.state_port))
            except OSError:
                pass

    def close(self) -> None:
        for s in self._by_id.values():
            try:
                self.bus.send(s.can_id, EXIT_MOTOR_MODE)
            except OSError:
                pass
        self.cape.close()
        self.servo.close()
        self.bus.close()
        self._sock.close()


def main() -> None:
    default_cfg = Path(__file__).resolve().parents[2] / 'ros2_ws' / 'src' / 'rover_description' / 'config' / 'arm_config.yaml'
    ap = argparse.ArgumentParser(description='BeagleBone AI-64 CubeMars AK45-36 real-time arm daemon')
    ap.add_argument('--config', type=Path, default=default_cfg)
    ap.add_argument('--mock-can', action='store_true', help='Use in-memory MockCanBus instead of SocketCAN can0')
    ap.add_argument('--no-cape', action='store_true', help='Bypass ORC-CTRL-COMP cape GPIO/PCA9685 for bare bench testing')
    ap.add_argument('--can-iface', default='can0')
    ap.add_argument('--cmd-port', type=int, default=None)
    ap.add_argument('--state-port', type=int, default=None)
    args = ap.parse_args()
    daemon = ArmHardwareDaemon(args.config, mock_can=args.mock_can, cmd_port=args.cmd_port, state_port=args.state_port, can_iface=args.can_iface, no_cape=args.no_cape)
    running = True
    def _stop(_sig, _frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, _stop); signal.signal(signal.SIGTERM, _stop)
    daemon.start()
    print(f'arm_hw_daemon running @ {daemon.rate_hz:.0f} Hz (mock_can={daemon.mock_can}, udp_in={daemon.bound_cmd_port}, udp_out={daemon.state_port})')
    period, last_t = 1.0 / daemon.rate_hz, time.monotonic()
    try:
        while running:
            t0 = time.monotonic()
            daemon.step(t0, t0 - last_t)
            last_t = t0
            rem = period - (time.monotonic() - t0)
            if rem > 0.0:
                time.sleep(rem)
    finally:
        daemon.close()


if __name__ == '__main__':
    main()
