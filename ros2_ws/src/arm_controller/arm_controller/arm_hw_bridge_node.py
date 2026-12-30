"""Hardware bridge for the robotic arm: mock_sim, Ignition Gazebo, or BeagleBone AI-64 UDP link."""

import json
import math
import socket
import time
from typing import Callable, Dict, Optional, Tuple
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from arm_controller.arm_config import ArmConfig, load_arm_config
from arm_controller.arm_udp_protocol import VALID_MODES, decode_state_packet, encode_cmd_packet

WHEELS = ('front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint')
FINGERS = (('left_finger_joint', 0.5), ('right_finger_joint', -0.5))  # symmetric gripper mimic multipliers


class MockArmBackend:
    """In-process first-order actuator simulator for RViz testing without BeagleBone hardware."""

    def __init__(self, cfg: ArmConfig, initial_preset: str = 'stowed', tau_s: float = 0.08):
        self.cfg, self.tau_s = cfg, max(0.01, float(tau_s))  # first-order actuator tracking time constant (s)
        init_q = cfg.presets.get(initial_preset, {})
        self.pos = {j.name: float(init_q.get(j.name, 0.0)) for j in cfg.joints}
        self.vel, self.effort = {j.name: 0.0 for j in cfg.joints}, {j.name: 0.0 for j in cfg.joints}
        self.setpoint = dict(self.pos)
        self.mode, self.watchdog_ok, self.link_ok = 'hold', True, True

    def step(self, q_des: Dict[str, float], v_des: Dict[str, float], t_ff: Dict[str, float], mode: str, dt: float, cmd_fresh: bool, ts_ms: int = 0) -> Dict[str, Dict[str, float]]:
        # active-hold on stale command or non-track mode: freeze target at current measured position
        self.watchdog_ok, self.mode = bool(cmd_fresh), (mode if cmd_fresh else 'hold')
        alpha, telem = min(1.0, dt / (self.tau_s + dt)), {}
        for j in self.cfg.joints:
            target = max(j.min_pos, min(j.max_pos, float(q_des.get(j.name, self.pos[j.name]) if (cmd_fresh and mode == 'track') else self.pos[j.name])))
            new_pos = self.pos[j.name] + alpha * (target - self.pos[j.name])
            self.vel[j.name], self.pos[j.name], self.effort[j.name] = (new_pos - self.pos[j.name]) / max(1e-4, dt), new_pos, float(t_ff.get(j.name, 0.0))
            self.setpoint[j.name] = target
            telem[j.name] = {'p': round(new_pos, 5), 'v': round(self.vel[j.name], 4), 'c': round(abs(self.effort[j.name]) * 0.25, 3), 'temp': 32.0, 'err': 0}
        return telem

    def close(self) -> None:
        pass


class UdpArmBackend:
    """Non-blocking Ethernet UDP client speaking arm_udp_protocol to the BeagleBone AI-64."""

    def __init__(self, cfg: ArmConfig, host: Optional[str] = None, cmd_port: Optional[int] = None, state_port: Optional[int] = None):
        self.cfg, net = cfg, cfg.network
        self.dest: Tuple[str, int] = (str(host or net.get('bb_host', '192.168.1.50')), int(cmd_port if cmd_port is not None else net.get('cmd_port', 5500)))
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(('0.0.0.0', int(state_port if state_port is not None else net.get('state_port', 5501)))) # silksong reference
        self._sock.setblocking(False)
        self.bound_port: int = self._sock.getsockname()[1]  # actual local port (useful when state_port=0)
        self._seq, self.rx_count, self.mode, self.watchdog_ok = 0, 0, 'no_link', False
        self._link_timeout_s, self._last_rx_s = float(net.get('watchdog_timeout_ms', 200)) * 1e-3, -math.inf
        self.pos = {j.name: math.nan for j in cfg.joints}  # NaN = the BeagleBone doesn't know, don't guess a pose
        self.setpoint = dict(self.pos)  # what the BeagleBone is holding each joint at
        self.hw_armed: Optional[bool] = None  # P8.27 ARMED_MON reported by BeagleBone cape
        self.vel, self.effort = {j.name: 0.0 for j in cfg.joints}, {j.name: 0.0 for j in cfg.joints}
        self._last_telem: Dict[str, Dict[str, float]] = {}

    @property
    def link_ok(self) -> bool:
        """True while telemetry is recent and every joint has a real reading."""
        return (time.monotonic() - self._last_rx_s) <= self._link_timeout_s and all(map(math.isfinite, self.pos.values()))

    def step(self, q_des: Dict[str, float], v_des: Dict[str, float], t_ff: Dict[str, float], mode: str, dt: float, cmd_fresh: bool, ts_ms: int = 0) -> Dict[str, Dict[str, float]]:
        self._seq += 1
        active = cmd_fresh and mode == 'track'
        # in a hold only send joints we have a torque for, so the BeagleBone keeps its own last t_ff for the rest
        eff_q, eff_v = (q_des, v_des) if active else ({n: p for n, p in self.pos.items() if n in t_ff and math.isfinite(p)}, {})
        try:
            self._sock.sendto(encode_cmd_packet(self._seq, ts_ms, mode if cmd_fresh else 'hold', eff_q, eff_v, t_ff), self.dest)
        except OSError:
            pass
        # drain socket so we always keep the newest telemetry packet
        while True:
            try:
                raw, _ = self._sock.recvfrom(4096)
            except BlockingIOError:
                break
            decoded = decode_state_packet(raw)
            if decoded is None:
                continue
            _, self.mode, self.watchdog_ok, joints = decoded
            try:
                raw_dict = json.loads(raw.decode('utf-8'))
                if 'hw_armed' in raw_dict:
                    self.hw_armed = bool(raw_dict['hw_armed'])
            except Exception:
                pass
            self.rx_count, self._last_telem, self._last_rx_s = self.rx_count + 1, joints, time.monotonic()
            for j in self.cfg.joints:
                if j.name in joints:
                    p = joints[j.name]['p']
                    self.pos[j.name] = math.nan if p is None else p
                    self.setpoint[j.name] = joints[j.name].get('cmd', self.pos[j.name]) if p is not None else math.nan
                    self.vel[j.name], self.effort[j.name] = joints[j.name]['v'], joints[j.name]['c']
        if time.monotonic() - self._last_rx_s > self._link_timeout_s:
            self.mode, self.watchdog_ok = 'no_link', False  # old telemetry says nothing about now
        return dict(self._last_telem)

    def close(self) -> None:
        self._sock.close()


class GazeboArmBackend:
    """Ignition Gazebo backend: reads live /joint_states and publishes /arm/<joint>/cmd_pos targets."""

    def __init__(
        self, cfg: ArmConfig, cmd_pubs: Dict[str, Callable[[float], None]],
        link_timeout_s: Optional[float] = None, initial_preset: str = '',
    ):
        self.cfg, self._cmd_pubs = cfg, dict(cmd_pubs)
        self._joint_names = {j.name for j in cfg.joints}
        self._link_timeout_s = max(0.2, float(cfg.feedback_timeout_s if link_timeout_s is None else link_timeout_s))
        self._last_rx_s: float = -math.inf  # monotonic timestamp of newest finite arm /joint_states message
        self.pos = {j.name: math.nan for j in cfg.joints}  # NaN until Gazebo reports each joint's real pose
        init_q = cfg.presets.get(initial_preset, {}) if initial_preset else {}
        # match Gazebo's JointPositionController <initial_position> when provided; otherwise seed from first reading
        self.setpoint = {j.name: float(init_q.get(j.name, math.nan)) for j in cfg.joints}
        self.vel, self.effort = {j.name: 0.0 for j in cfg.joints}, {j.name: 0.0 for j in cfg.joints}
        self._last_tff = {j.name: 0.0 for j in cfg.joints}  # retained gravity torque across holds/outages
        # match rover_arm.xacro's JointPositionController p_gain so t_ff/p_gain cancels gravity droop exactly
        self._p_gain = {j.name: float(j.driver.get('sim_kp', j.driver.get('kp', 0.0))) for j in cfg.joints}
        self.mode, self.watchdog_ok = 'no_link', False

    @property
    def link_ok(self) -> bool:
        """True while Gazebo /joint_states is fresh and every configured arm joint has reported."""
        return (time.monotonic() - self._last_rx_s) <= self._link_timeout_s and all(map(math.isfinite, self.pos.values()))

    def update_joint_state(self, msg: JointState, now_s: Optional[float] = None) -> None:
        """Ingest simulated arm joint angles/velocities/efforts from Ignition Gazebo /joint_states."""
        seen = False
        for i, name in enumerate(msg.name):
            if name not in self._joint_names or i >= len(msg.position):
                continue
            p = float(msg.position[i])
            if not math.isfinite(p):
                continue
            self.pos[name] = p
            if not math.isfinite(self.setpoint[name]):
                self.setpoint[name] = p  # seed initial hold setpoint from live Gazebo pose
            if i < len(msg.velocity) and math.isfinite(msg.velocity[i]):
                self.vel[name] = float(msg.velocity[i])
            if i < len(msg.effort) and math.isfinite(msg.effort[i]):
                self.effort[name] = float(msg.effort[i])
            seen = True
        if seen:
            self._last_rx_s = time.monotonic() if now_s is None else float(now_s)

    def step(self, q_des: Dict[str, float], v_des: Dict[str, float], t_ff: Dict[str, float], mode: str, dt: float, cmd_fresh: bool, ts_ms: int = 0) -> Dict[str, Dict[str, float]]:
        if not self.link_ok:
            self.mode, self.watchdog_ok = 'no_link', False
            return {j.name: {'p': None if not math.isfinite(self.pos[j.name]) else round(self.pos[j.name], 5), 'v': 0.0, 'c': 0.0, 'temp': 30.0, 'err': 0, 'online': False} for j in self.cfg.joints}
        self.watchdog_ok, self.mode = bool(cmd_fresh), (mode if cmd_fresh else 'hold')
        active, telem = (cmd_fresh and mode == 'track'), {}
        for j in self.cfg.joints:
            if active and j.name in q_des and math.isfinite(q_des[j.name]):
                self.setpoint[j.name] = max(j.min_pos, min(j.max_pos, float(q_des[j.name])))
            elif not math.isfinite(self.setpoint[j.name]):
                self.setpoint[j.name] = self.pos[j.name]
            if j.name in t_ff and math.isfinite(t_ff[j.name]):
                self._last_tff[j.name] = max(-j.max_torque_nm, min(j.max_torque_nm, float(t_ff[j.name])))
            # algebraically inject MIT gravity feedforward into Gazebo's position controller: P*(q + t_ff/P - pos) = P*(q - pos) + t_ff
            pg = self._p_gain.get(j.name, 0.0)
            ff_bias = (self._last_tff[j.name] / pg) if pg > 1e-3 else 0.0
            if j.name in self._cmd_pubs:
                self._cmd_pubs[j.name](self.setpoint[j.name] + ff_bias)
            if j.name == 'gripper':
                for fname, mult in FINGERS:
                    if fname in self._cmd_pubs:
                        self._cmd_pubs[fname](mult * self.setpoint[j.name])
            telem[j.name] = {'p': round(self.pos[j.name], 5), 'v': round(self.vel[j.name], 4), 'c': round(abs(self.effort[j.name]) * 0.25, 3), 'temp': 30.0, 'err': 0, 'online': True}
        return telem

    def close(self) -> None:
        pass


class ArmHwBridgeNode(Node):
    """Bridges /arm/joint_cmd to mock_sim, Gazebo, or BeagleBone UDP and publishes /arm/hw_state."""

    def __init__(self, **kwargs):
        super().__init__('arm_hw_bridge', **kwargs)
        self.declare_parameter('arm_config_path', '')
        self.declare_parameter('backend', 'mock_sim')  # 'mock_sim', 'gazebo', or 'udp'
        self.declare_parameter('bb_host', '')  # optional override for arm_config.yaml network.bb_host
        self.declare_parameter('initial_preset', '')  # 'stowed' default for mock_sim; empty for gazebo so restarts hold live pose
        self.declare_parameter('publish_wheel_zeros', False)  # true for standalone RViz without Gazebo
        self.declare_parameter('rate_hz', 50.0)
        cfg = load_arm_config(str(self.get_parameter('arm_config_path').value).strip() or None)
        self._cfg, self._backend_name = cfg, str(self.get_parameter('backend').value).strip().lower()
        self._watchdog_s = float(cfg.network.get('watchdog_timeout_ms', 200)) * 1e-3
        self._rate_hz = max(10.0, float(self.get_parameter('rate_hz').value))
        self._pub_wheels = bool(self.get_parameter('publish_wheel_zeros').value)
        self._pub_joint_states = self._backend_name != 'gazebo'  # Gazebo's ros_gz_bridge owns /joint_states
        bb_host = str(self.get_parameter('bb_host').value).strip() or None
        if self._backend_name == 'udp':
            self._backend = UdpArmBackend(cfg, host=bb_host)
        elif self._backend_name == 'gazebo':
            gz_names = [j.name for j in cfg.joints] + ([f for f, _ in FINGERS] if any(j.name == 'gripper' for j in cfg.joints) else [])
            self._gz_pubs = {n: self.create_publisher(Float64, f'/arm/{n}/cmd_pos', 10) for n in gz_names}
            cmd_cbs = {n: (lambda v, pub=p: pub.publish(Float64(data=float(v)))) for n, p in self._gz_pubs.items()}
            self._backend = GazeboArmBackend(cfg, cmd_cbs, link_timeout_s=cfg.feedback_timeout_s, initial_preset=str(self.get_parameter('initial_preset').value).strip())
            self.create_subscription(JointState, '/joint_states', self._backend.update_joint_state, 10)
        else:
            self._backend = MockArmBackend(cfg, str(self.get_parameter('initial_preset').value).strip() or 'stowed')
        self._last_cmd_q = dict(self._backend.pos)
        self._last_cmd_v, self._last_cmd_tff = {}, {}
        self._last_cmd_mode, self._last_cmd_s, self._tick = 'hold', -1e9, 0  # latest /arm/joint_cmd tracking
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10) if self._pub_joint_states else None
        self._hw_pub = self.create_publisher(JointState, '/arm/hw_state', 10)
        self._setpoint_pub = self.create_publisher(JointState, '/arm/hw_setpoint', 10)
        self._tel_pub = self.create_publisher(String, '/arm/hw_telemetry', 10)
        self.create_subscription(JointState, '/arm/joint_cmd', self._on_cmd, 10)
        self.create_timer(1.0 / self._rate_hz, self._on_timer)
        self.get_logger().info(f'arm_hw_bridge ready (backend={self._backend_name}, watchdog={self._watchdog_s*1e3:.0f} ms)')

    def _now_s(self) -> float:
        return time.monotonic()  # only used for timeouts, which must survive the system clock being set

    def _on_cmd(self, msg: JointState) -> None:
        if not msg.name or len(msg.name) != len(msg.position) or not all(map(math.isfinite, [*msg.position, *msg.velocity, *msg.effort])):
            return
        self._last_cmd_q = dict(zip(msg.name, msg.position))
        self._last_cmd_v = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        self._last_cmd_tff = dict(zip(msg.name, msg.effort)) if len(msg.effort) == len(msg.name) else {}
        mode = msg.header.frame_id or 'track'
        self._last_cmd_mode, self._last_cmd_s = (mode if mode in VALID_MODES else 'hold'), self._now_s()

    def _on_timer(self) -> None:
        now_s = self._now_s()
        cmd_fresh = (now_s - self._last_cmd_s) <= self._watchdog_s
        telem = self._backend.step(self._last_cmd_q, self._last_cmd_v, self._last_cmd_tff, self._last_cmd_mode, 1.0 / self._rate_hz, cmd_fresh, ts_ms=int(now_s * 1000))
        self._tick += 1
        if self._tick % 5 == 0:
            payload = {'backend': self._backend_name, 'mode': self._backend.mode, 'watchdog_ok': self._backend.watchdog_ok, 'cmd_fresh': cmd_fresh, 'joints': telem}
            if getattr(self._backend, 'hw_armed', None) is not None:
                payload['hw_armed'] = self._backend.hw_armed
            self._tel_pub.publish(String(data=json.dumps(payload)))
        if not self._backend.link_ok:
            return  # nobody gets a joint state we didn't measure
        stamp, arm_names = self.get_clock().now().to_msg(), [j.name for j in self._cfg.joints]
        hw = JointState()
        hw.header.stamp, hw.header.frame_id, hw.name = stamp, self._backend.mode, arm_names  # mode -> arm_coordinator
        hw.position, hw.velocity, hw.effort = [self._backend.pos[n] for n in arm_names], [self._backend.vel[n] for n in arm_names], [self._backend.effort[n] for n in arm_names]
        held = JointState(name=arm_names, position=[self._backend.setpoint[n] for n in arm_names])
        held.header.stamp = stamp  # same stamp as hw_state, so arm_coordinator can pair them
        self._setpoint_pub.publish(held)
        self._hw_pub.publish(hw)
        # publish /joint_states with symmetric mimic fingers (skipped in Gazebo mode where ros_gz_bridge owns it)
        if self._js_pub is not None:
            js = JointState()
            js.header.stamp = stamp
            js.name = (list(WHEELS) if self._pub_wheels else []) + list(arm_names)
            js.position = ([0.0] * len(WHEELS) if self._pub_wheels else []) + list(hw.position)
            if 'gripper' in self._backend.pos:
                gr = self._backend.pos['gripper']
                js.name.extend(['left_finger_joint', 'right_finger_joint'])
                js.position.extend([0.5 * gr, -0.5 * gr])
            self._js_pub.publish(js)

    def destroy_node(self):
        self._backend.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArmHwBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
