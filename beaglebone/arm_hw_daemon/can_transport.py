"""Linux SocketCAN transport and in-memory MockCanBus for CubeMars AK45-36 motors."""

from collections import deque
import socket
import struct
from typing import Deque, Dict, Optional, Tuple
from cubemars_mit import ENTER_MOTOR_MODE, EXIT_MOTOR_MODE, SET_ZERO_POSITION, MitLimits, pack_mit_reply, unpack_mit_command

# Linux struct can_frame: uint32 can_id, uint8 dlc, 3 pad bytes, 8 data bytes (16 bytes total)
CAN_FRAME_FMT = '=IB3x8s'
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)
CAN_SFF_MASK = 0x7FF  # 11-bit standard CAN identifier mask


class SocketCanBus:
    """Zero-dependency non-blocking Linux SocketCAN bus (e.g. can0 @ 1 Mbps on BeagleBone AI-64)."""

    def __init__(self, interface: str = 'can0'):
        self.interface = str(interface)
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._sock.bind((self.interface,))
        self._sock.setblocking(False)

    def send(self, can_id: int, data: bytes) -> None:
        payload = bytes(data[:8]).ljust(8, b'\x00')
        self._sock.send(struct.pack(CAN_FRAME_FMT, int(can_id) & CAN_SFF_MASK, len(data[:8]), payload))

    def recv(self) -> Optional[Tuple[int, bytes]]:
        try:
            raw = self._sock.recv(CAN_FRAME_SIZE)
        except BlockingIOError:
            return None
        if len(raw) < CAN_FRAME_SIZE:
            return None
        can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, raw)
        return int(can_id & CAN_SFF_MASK), bytes(data[:dlc])

    def close(self) -> None:
        self._sock.close()


class MockCanBus:
    """In-memory CubeMars AK45-36 bus simulator for testing real MIT CAN framing without hardware."""

    def __init__(self, initial_positions: Optional[Dict[int, float]] = None, lim: MitLimits = MitLimits()):
        self.lim = lim
        self.enabled: Dict[int, bool] = {}  # motor can_id -> True once ENTER_MOTOR_MODE received
        self.pos: Dict[int, float] = {int(k): float(v) for k, v in (initial_positions or {}).items()}
        self.vel, self.torque, self.temp_c, self.err = {}, {}, {}, {}  # temp_c/err overrideable in tests
        self.tx_count: int = 0
        self._rx_queue: Deque[Tuple[int, bytes]] = deque()

    def send(self, can_id: int, data: bytes) -> None:
        cid = int(can_id)
        self.tx_count += 1
        cur_p, cur_v, cur_t = self.pos.get(cid, 0.0), self.vel.get(cid, 0.0), self.torque.get(cid, 0.0)
        if data == ENTER_MOTOR_MODE:
            self.enabled[cid] = True
        elif data == EXIT_MOTOR_MODE:
            self.enabled[cid] = False
        elif data == SET_ZERO_POSITION:
            cur_p = self.pos[cid] = 0.0
        elif len(data) == 8:
            p_des, v_des, kp, kd, t_ff = unpack_mit_command(data, self.lim)
            if self.enabled.get(cid, False) and kp > 0.0:
                # first-order tracking step mimicking an AK45-36 inner PD controller at 200 Hz
                new_p = cur_p + 0.15 * (p_des - cur_p)
                cur_v, cur_p = (new_p - cur_p) / 0.005, new_p
                cur_t = max(-self.lim.t_max, min(self.lim.t_max, kp * (p_des - cur_p) + kd * (v_des - cur_v) + t_ff))
                self.pos[cid], self.vel[cid], self.torque[cid] = cur_p, cur_v, cur_t
        self._rx_queue.append((cid, pack_mit_reply(cid, cur_p, cur_v, cur_t, self.temp_c.get(cid, 32.0), self.err.get(cid, 0), self.lim)))

    def recv(self) -> Optional[Tuple[int, bytes]]:
        return self._rx_queue.popleft() if self._rx_queue else None

    def close(self) -> None:
        self._rx_queue.clear()
