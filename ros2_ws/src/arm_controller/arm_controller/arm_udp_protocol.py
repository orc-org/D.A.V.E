"""Shared Jetson <-> BeagleBone AI-64 UDP wire protocol (pure Python, zero ROS deps)."""

import json
import math
from typing import Any, Dict, Optional, Tuple

VALID_MODES = ('track', 'hold', 'estop')


def encode_cmd_packet(seq: int, ts_ms: int, mode: str, q_des: Dict[str, float], v_des: Dict[str, float], t_ff: Dict[str, float]) -> bytes:
    """Serialize a Jetson -> BeagleBone joint command packet to UTF-8 JSON bytes."""
    if mode not in VALID_MODES:
        raise ValueError(f'invalid arm mode: {mode!r}')
    joints = {n: {'p': round(float(p), 5), 'v': round(float(v_des.get(n, 0.0)), 5), 't_ff': round(float(t_ff.get(n, 0.0)), 4)} for n, p in q_des.items()}
    return json.dumps({'seq': int(seq), 'ts_ms': int(ts_ms), 'mode': mode, 'joints': joints}, separators=(',', ':')).encode('utf-8')


def decode_cmd_packet(raw: bytes) -> Optional[Dict[str, Any]]:
    """Decode and validate a Jetson -> BeagleBone command packet; return None if malformed."""
    try:
        data = json.loads(raw.decode('utf-8'))
        if not isinstance(data, dict) or data.get('mode') not in VALID_MODES or not isinstance(data.get('joints'), dict):
            return None
        return {'seq': int(data['seq']), 'ts_ms': int(data['ts_ms']), 'mode': data['mode'], 'joints': data['joints']}
    except Exception:
        return None


def encode_state_packet(seq: int, mode: str, watchdog_ok: bool, joints: Dict[str, Dict[str, float]]) -> bytes:
    """Serialize a BeagleBone -> Jetson telemetry packet to UTF-8 JSON bytes."""
    return json.dumps({'seq': int(seq), 'mode': str(mode), 'watchdog_ok': bool(watchdog_ok), 'joints': joints}, separators=(',', ':')).encode('utf-8')


def decode_state_packet(raw: bytes) -> Optional[Tuple[int, str, bool, Dict[str, Dict[str, float]]]]:
    """Decode a BeagleBone -> Jetson telemetry packet into (seq, mode, watchdog_ok, joints)."""
    try:
        data = json.loads(raw.decode('utf-8'))
        if not isinstance(data, dict) or not isinstance(data.get('joints'), dict):
            return None
        joints = {}
        for name, j in data['joints'].items():
            nums = {k: float(j.get(k, 0.0)) for k in ('v', 'c')}
            nums['p'] = None if j.get('p') is None else float(j['p'])  # null = the motor is not answering
            if j.get('cmd') is not None:
                nums['cmd'] = float(j['cmd'])  # setpoint the BeagleBone is holding
            if not all(v is None or math.isfinite(v) for v in nums.values()):
                return None
            joints[name] = {**j, **nums}
        return (int(data['seq']), str(data.get('mode', 'hold')), bool(data.get('watchdog_ok', False)), joints)
    except Exception:
        return None
