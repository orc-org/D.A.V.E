"""CubeMars AK-series (AK45-36) MIT-mode 8-byte CAN frame codec (pure Python, zero ROS deps)."""

from dataclasses import dataclass
from typing import Tuple

# standard CubeMars AK-series MIT-mode special control payloads (11-bit CAN ID = motor can_id)
ENTER_MOTOR_MODE = bytes([0xFF] * 7 + [0xFC])
EXIT_MOTOR_MODE = bytes([0xFF] * 7 + [0xFD])
SET_ZERO_POSITION = bytes([0xFF] * 7 + [0xFE])


@dataclass(frozen=True)
class MitLimits:
    """Scaling bounds of the CubeMars AK45-36 (AK series manual V1.0.17, 5.3); arm_config.yaml mit_limits overrides them."""
    p_max: float = 12.5    # max position magnitude (rad)
    v_max: float = 6.0     # max velocity magnitude (rad/s)
    kp_max: float = 500.0  # max position stiffness (N*m/rad)
    kd_max: float = 5.0    # max velocity damping (N*m*s/rad)
    t_max: float = 34.0    # max torque magnitude (N*m)


def _float_to_uint(val: float, v_min: float, v_max: float, bits: int) -> int:
    clamped = max(v_min, min(v_max, float(val)))
    return int(round((clamped - v_min) * ((1 << bits) - 1) / (v_max - v_min)))


def _uint_to_float(raw: int, v_min: float, v_max: float, bits: int) -> float:
    return float(raw) * (v_max - v_min) / float((1 << bits) - 1) + v_min


def pack_mit_command(p_des: float, v_des: float, kp: float, kd: float, t_ff: float, lim: MitLimits = MitLimits()) -> bytes:
    """Pack (p_des, v_des, kp, kd, t_ff) into the CubeMars 8-byte MIT CAN payload (16/12/12/12/12 bits)."""
    p_i = _float_to_uint(p_des, -lim.p_max, lim.p_max, 16)
    v_i = _float_to_uint(v_des, -lim.v_max, lim.v_max, 12)
    kp_i = _float_to_uint(kp, 0.0, lim.kp_max, 12)
    kd_i = _float_to_uint(kd, 0.0, lim.kd_max, 12)
    t_i = _float_to_uint(t_ff, -lim.t_max, lim.t_max, 12)
    return bytes([
        (p_i >> 8) & 0xFF, p_i & 0xFF, (v_i >> 4) & 0xFF,
        ((v_i & 0x0F) << 4) | ((kp_i >> 8) & 0x0F), kp_i & 0xFF, (kd_i >> 4) & 0xFF,
        ((kd_i & 0x0F) << 4) | ((t_i >> 8) & 0x0F), t_i & 0xFF,
    ])


def unpack_mit_command(data: bytes, lim: MitLimits = MitLimits()) -> Tuple[float, float, float, float, float]:
    """Decode an 8-byte MIT command frame back to (p_des, v_des, kp, kd, t_ff)."""
    if len(data) < 8:
        raise ValueError('MIT command frame must be 8 bytes')
    p_i = (data[0] << 8) | data[1]
    v_i = (data[2] << 4) | (data[3] >> 4)
    kp_i = ((data[3] & 0x0F) << 8) | data[4]
    kd_i = (data[5] << 4) | (data[6] >> 4)
    t_i = ((data[6] & 0x0F) << 8) | data[7]
    return (
        _uint_to_float(p_i, -lim.p_max, lim.p_max, 16), _uint_to_float(v_i, -lim.v_max, lim.v_max, 12),
        _uint_to_float(kp_i, 0.0, lim.kp_max, 12), _uint_to_float(kd_i, 0.0, lim.kd_max, 12),
        _uint_to_float(t_i, -lim.t_max, lim.t_max, 12),
    )


def pack_mit_reply(can_id: int, pos: float, vel: float, torque: float, temp_c: float = 30.0, err: int = 0, lim: MitLimits = MitLimits()) -> bytes:
    """Encode a CubeMars 8-byte MIT reply payload (motor_id, pos16, vel12, torque12, temp+40, err)."""
    p_i = _float_to_uint(pos, -lim.p_max, lim.p_max, 16)
    v_i = _float_to_uint(vel, -lim.v_max, lim.v_max, 12)
    t_i = _float_to_uint(torque, -lim.t_max, lim.t_max, 12)
    temp_byte = max(0, min(255, int(round(float(temp_c) + 40.0))))
    return bytes([
        int(can_id) & 0xFF, (p_i >> 8) & 0xFF, p_i & 0xFF, (v_i >> 4) & 0xFF,
        ((v_i & 0x0F) << 4) | ((t_i >> 8) & 0x0F), t_i & 0xFF, temp_byte, int(err) & 0xFF,
    ])


def unpack_mit_reply(data: bytes, lim: MitLimits = MitLimits()) -> Tuple[int, float, float, float, float, int]:
    """Decode a CubeMars 6-to-8-byte MIT reply into (can_id, pos_rad, vel_rad_s, torque_nm, temp_c, err_code)."""
    if len(data) < 6:
        raise ValueError('MIT reply frame must be at least 6 bytes')
    p_i = (data[1] << 8) | data[2]
    v_i = (data[3] << 4) | (data[4] >> 4)
    t_i = ((data[4] & 0x0F) << 8) | data[5]
    # byte 6 stores temperature offset by +40 C; byte 7 stores hardware fault code
    return (
        int(data[0]), _uint_to_float(p_i, -lim.p_max, lim.p_max, 16),
        _uint_to_float(v_i, -lim.v_max, lim.v_max, 12), _uint_to_float(t_i, -lim.t_max, lim.t_max, 12),
        float(data[6]) - 40.0 if len(data) >= 7 else 25.0, int(data[7]) if len(data) >= 8 else 0,
    )


def joint_to_motor(pos_j: float, vel_j: float, tff_j: float, sign: int, zero_offset_rad: float) -> Tuple[float, float, float]:
    """Convert joint-frame (rad, rad/s, N*m) -> motor-frame values using sign and zero offset."""
    s = -1.0 if int(sign) < 0 else 1.0
    return s * (float(pos_j) + float(zero_offset_rad)), s * float(vel_j), s * float(tff_j)


def motor_to_joint(pos_m: float, vel_m: float, torque_m: float, sign: int, zero_offset_rad: float) -> Tuple[float, float, float]:
    """Convert motor-frame encoder readings -> joint-frame (rad, rad/s, N*m)."""
    s = -1.0 if int(sign) < 0 else 1.0
    return s * float(pos_m) - float(zero_offset_rad), s * float(vel_m), s * float(torque_m)
