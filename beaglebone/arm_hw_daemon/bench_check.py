#!/usr/bin/env python3
"""Safe single-motor CubeMars AK45-36 bench bringup CLI (gentle kp, sign check, zeroing)."""

import argparse
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from can_transport import MockCanBus, SocketCanBus
from cubemars_mit import (
    ENTER_MOTOR_MODE, EXIT_MOTOR_MODE, SET_ZERO_POSITION,
    MitLimits, pack_mit_command, unpack_mit_reply,
)

MAX_BENCH_JOG_DEG, MAX_BENCH_KP = 15.0, 15.0  # hard per-step angle and stiffness caps for safe bench bringup


def _send_and_read(bus, can_id: int, payload: bytes, lim: MitLimits, timeout_s: float = 0.025):
    """Send a CAN frame and poll up to timeout_s for the matching motor ID's MIT reply."""
    bus.send(can_id, payload)
    deadline = time.monotonic() + max(0.0, float(timeout_s))
    while True:
        item = bus.recv()
        if item is not None:
            try:
                cand = unpack_mit_reply(item[1], lim)
            except ValueError:
                continue
            if cand[0] == can_id:
                return cand
            continue
        if time.monotonic() >= deadline:
            return None
        time.sleep(0.001)


def run_bench_step(bus, can_id: int, target_rad: float, kp: float, kd: float, lim: MitLimits):
    return _send_and_read(bus, can_id, pack_mit_command(target_rad, 0.0, kp, kd, 0.0, lim), lim)


def zero_bench_motor(bus, can_id: int, kp: float, kd: float, lim: MitLimits):
    """Drop stiffness, zero encoder, then command 0.0 rad so the motor cannot swing to an old target."""
    _send_and_read(bus, can_id, pack_mit_command(0.0, 0.0, 0.0, 0.0, 0.0, lim), lim)
    _send_and_read(bus, can_id, SET_ZERO_POSITION, lim)
    return run_bench_step(bus, can_id, 0.0, kp, kd, lim)


def main() -> None:
    ap = argparse.ArgumentParser(description='Single-motor CubeMars AK45-36 bench verification tool')
    ap.add_argument('--can-id', type=int, default=1, help='Target CubeMars CAN ID (default: 1)')
    ap.add_argument('--iface', default='can1', help='SocketCAN interface (default: can1 / CAN B)')
    ap.add_argument('--kp', type=float, default=5.0, help='Gentle bench stiffness gain (capped at 15.0)')
    ap.add_argument('--kd', type=float, default=0.5, help='Gentle bench damping gain (default: 0.5)')
    ap.add_argument('--mock-can', action='store_true', help='Dry-run against MockCanBus')
    ap.add_argument('--oneshot-jog-deg', type=float, default=None, help='Non-interactive jog test (capped +-15 deg)')
    args = ap.parse_args()

    kp = max(0.0, min(MAX_BENCH_KP, float(args.kp)))
    if kp != args.kp:
        print(f'warning: clamped --kp from {args.kp} to {kp} for bench safety', file=sys.stderr)
    lim = MitLimits()
    bus = MockCanBus(initial_positions={args.can_id: 0.0}, lim=lim) if args.mock_can else SocketCanBus(args.iface)
    try:
        rep = _send_and_read(bus, args.can_id, ENTER_MOTOR_MODE, lim, timeout_s=0.0 if args.mock_can else 0.05)
        if rep is None:
            print(f'ERROR: no MIT reply from motor {args.can_id} on {args.iface}; aborting without commanding', file=sys.stderr)
            sys.exit(1)
        cur_rad = rep[1]
        print(f'motor {args.can_id} enabled on {"mock" if args.mock_can else args.iface}: pos={math.degrees(cur_rad):.2f} deg')
        if args.oneshot_jog_deg is not None:
            deg = max(-MAX_BENCH_JOG_DEG, min(MAX_BENCH_JOG_DEG, float(args.oneshot_jog_deg)))
            target = cur_rad + math.radians(deg)
            for _ in range(25):
                rep = run_bench_step(bus, args.can_id, target, kp, args.kd, lim)
                if not args.mock_can:
                    time.sleep(0.02)  # 50 Hz pacing so motor tracks smoothly on real CAN
            if rep is not None:
                print(f'after jog ({deg:+.1f} deg): pos={math.degrees(rep[1]):.2f} deg, torque={rep[3]:.2f} N*m, temp={rep[4]:.1f} C, err={rep[5]}')
            return
        print(f'commands: "jog <deg>" (capped +-{MAX_BENCH_JOG_DEG:.0f} deg), "zero", "status", "quit"')
        while True:
            line = input('bench> ').strip().lower()
            if line in ('q', 'quit', 'exit'):
                break
            if line == 'zero':
                rep = zero_bench_motor(bus, args.can_id, kp, args.kd, lim)
                cur_rad = 0.0
                print(f'zeroed encoder position (SET_ZERO_POSITION) -> reply={rep}')
            elif line.startswith('jog'):
                try:
                    raw_deg = float(line.split()[1])
                except (IndexError, ValueError):
                    print('usage: jog <degrees>')
                    continue
                cur_rad += math.radians(max(-MAX_BENCH_JOG_DEG, min(MAX_BENCH_JOG_DEG, raw_deg)))
                print(f'target={math.degrees(cur_rad):.2f} deg -> reply={run_bench_step(bus, args.can_id, cur_rad, kp, args.kd, lim)}')
            elif line == 'status':
                print(f'status={run_bench_step(bus, args.can_id, cur_rad, kp, args.kd, lim)}')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        try:
            bus.send(args.can_id, EXIT_MOTOR_MODE)
        except OSError:
            pass
        bus.close()
        print(f'motor {args.can_id} disabled cleanly.')


if __name__ == '__main__':
    main()
