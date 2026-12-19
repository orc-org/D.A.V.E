"""Send local (odom) or global (map) (x, y) coordinate goals to Nav2 NavigateToPose."""

import argparse
import math
import sys
import time
from typing import Optional, Sequence, Tuple

from rover_slam.gnss_map_align import wgs84_to_enu

GOAL_STATUS_NAMES = {
    1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING',
    4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED',
}


def yaw_deg_to_quat(yaw_deg: float) -> Tuple[float, float, float, float]:
    """Convert heading in degrees to quaternion (x, y, z, w) about +Z."""
    half = math.radians(float(yaw_deg)) * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def parse_coord_line(line: str) -> Optional[Tuple[float, float, float]]:
    """Parse 'x y [yaw_deg]' (spaces or commas); returns None on quit command."""
    text = line.strip()
    if not text or text.lower() in ('q', 'quit', 'exit'):
        return None
    parts = text.replace(',', ' ').split()
    if len(parts) not in (2, 3):
        raise ValueError("expected 'x y' or 'x y yaw_deg'")
    x, y = float(parts[0]), float(parts[1])
    yaw_deg = float(parts[2]) if len(parts) == 3 else 0.0
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw_deg)):
        raise ValueError('coordinates must be finite numbers')
    return (x, y, yaw_deg)


def validate_gps_coords(lat_deg: float, lon_deg: float) -> Tuple[float, float]:
    """Validate finite WGS-84 latitude [-90, 90] and longitude [-180, 180]."""
    lat, lon = float(lat_deg), float(lon_deg)
    if not (math.isfinite(lat) and math.isfinite(lon)):
        raise ValueError('GPS coordinates must be finite numbers')
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError('GPS coordinates out of WGS-84 range (lat [-90,90], lon [-180,180])')
    return (lat, lon)


def parse_goal_line(line: str) -> Optional[Tuple[str, float, float, float]]:
    """Parse 'x y [yaw]' or 'gps lat lon [yaw]' (spaces/commas); None on quit."""
    text = line.strip()
    if not text or text.lower() in ('q', 'quit', 'exit'):
        return None
    parts = text.replace(',', ' ').split()
    if parts[0].lower() == 'gps':
        if len(parts) not in (3, 4):
            raise ValueError("expected 'gps lat lon' or 'gps lat lon yaw_deg'")
        lat, lon = validate_gps_coords(float(parts[1]), float(parts[2]))
        yaw_deg = float(parts[3]) if len(parts) == 4 else 0.0
        if not math.isfinite(yaw_deg):
            raise ValueError('yaw must be finite')
        return ('gps', lat, lon, yaw_deg)
    x, y, yaw_deg = parse_coord_line(line)
    return ('xy', x, y, yaw_deg)


def parse_cli_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog='goto_coord',
        description='Send (x, y) or --gps (lat, lon) goals to Nav2 (omit coords for interactive mode).',
    )
    parser.add_argument('coords', nargs='*', help='optional target: x y [yaw_deg] (or lat lon [yaw_deg] with --gps)')
    parser.add_argument('--gps', action='store_true', help='interpret coordinates as WGS-84 lat lon via /map/datum')
    parser.add_argument('--yaw', type=float, default=0.0, help='goal heading in degrees (default: 0)')
    parser.add_argument('--frame', default='map', help='target TF frame for x y goals (default: map)')
    parser.add_argument('--datum-topic', default='/map/datum', help='NavSatFix topic locking map (0, 0) datum')
    parser.add_argument('--timeout', type=float, default=30.0, help='seconds to wait for Nav2 / datum')
    args = parser.parse_args(argv)
    if len(args.coords) not in (0, 2, 3):
        parser.error('provide either no coordinates (interactive) or 2-3 numbers')
    if args.gps and not args.coords:
        parser.error('--gps requires lat lon [yaw_deg] (or use "gps lat lon" in interactive mode)')
    return args


def main(argv=None):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import NavSatFix

    raw_argv = sys.argv if argv is None else list(argv)
    cli = parse_cli_args(remove_ros_args(raw_argv)[1:])

    rclpy.init(args=raw_argv)
    node = Node('goto_coord')
    action_cli = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    state_cli = node.create_client(GetState, '/bt_navigator/get_state')
    datum = [None]
    dqos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(NavSatFix, cli.datum_topic, lambda m: datum.__setitem__(0, (m.latitude, m.longitude)), dqos)

    def resolve_gps(lat_deg: float, lon_deg: float) -> Optional[Tuple[float, float]]:
        lat, lon = validate_gps_coords(lat_deg, lon_deg)
        deadline = time.monotonic() + min(10.0, cli.timeout)
        while datum[0] is None and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if datum[0] is None:
            print(f'error: {cli.datum_topic} not locked yet (is gnss_map_align receiving /gps/fix?)', file=sys.stderr)
            return None
        east, north = wgs84_to_enu(lat, lon, datum[0][0], datum[0][1])
        print(f'GPS ({lat:.6f}, {lon:.6f}) -> map ENU ({east:.2f} m E, {north:.2f} m N)', flush=True)
        return (east, north)

    def wait_for_nav2(timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        print('waiting for Nav2 (bt_navigator active)...', flush=True)
        if state_cli.wait_for_service(timeout_sec=timeout_sec):
            while time.monotonic() < deadline and rclpy.ok():
                fut = state_cli.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
                if fut.done() and fut.result() is not None and fut.result().current_state.id == 3:
                    break
                time.sleep(0.25)
        remaining = max(1.0, deadline - time.monotonic())
        return action_cli.wait_for_server(timeout_sec=remaining)

    def send_goal(x: float, y: float, yaw_deg: float, frame: Optional[str] = None) -> int:
        target_frame = cli.frame if frame is None else frame
        goal = NavigateToPose.Goal()
        # leave stamp zero so Nav2 uses the latest TF when transforming if needed
        goal.pose.header.frame_id = target_frame
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_deg_to_quat(yaw_deg)
        goal.pose.pose.orientation.x, goal.pose.pose.orientation.y = qx, qy
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw

        last_fb = [0.0]

        def on_feedback(fb_msg):
            now = time.monotonic()
            if now - last_fb[0] < 1.0:
                return
            last_fb[0] = now
            fb = fb_msg.feedback
            sec = fb.navigation_time.sec if fb.navigation_time else 0
            print(f'  dist={fb.distance_remaining:.2f} m | recoveries={fb.number_of_recoveries} | elapsed={sec}s', flush=True)

        print(f'sending goal ({x:.2f}, {y:.2f}) yaw={yaw_deg:.1f} deg in [{target_frame}]...', flush=True)
        send_fut = action_cli.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, send_fut, timeout_sec=10.0)
        gh = send_fut.result() if send_fut.done() else None
        if gh is None or not gh.accepted:
            print('goal rejected by Nav2', file=sys.stderr)
            return 1

        res_fut = gh.get_result_async()
        try:
            while rclpy.ok() and not res_fut.done():
                rclpy.spin_once(node, timeout_sec=0.1)
        except KeyboardInterrupt:
            # cancel active goal on Ctrl+C so the rover halts immediately
            print('\ncanceling active goal...', flush=True)
            cancel_fut = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_fut, timeout_sec=2.0)
            print('goal canceled')
            return 130

        status = res_fut.result().status if res_fut.done() and res_fut.result() is not None else -1
        print(f'result: {GOAL_STATUS_NAMES.get(status, f"STATUS_{status}")}', flush=True)
        return 0 if status == 4 else 1

    rc = 0
    try:
        if not wait_for_nav2(cli.timeout):
            print('error: Nav2 navigate_to_pose action server not available', file=sys.stderr)
            return 1
        if cli.coords:
            a, b = float(cli.coords[0]), float(cli.coords[1])
            yaw = float(cli.coords[2]) if len(cli.coords) == 3 else cli.yaw
            if cli.gps:
                enu = resolve_gps(a, b)
                rc = 1 if enu is None else send_goal(enu[0], enu[1], yaw, frame='map')
            else:
                rc = send_goal(a, b, yaw)
        else:
            print(f"interactive mode (frame={cli.frame}): enter 'x y [yaw]' or 'gps lat lon [yaw]' or 'q'", flush=True)
            while rclpy.ok():
                try:
                    raw = input('goal> ')
                except (EOFError, KeyboardInterrupt):
                    print()
                    break
                if not raw.strip():
                    continue
                try:
                    parsed = parse_goal_line(raw)
                except ValueError as exc:
                    print(f'invalid input: {exc}')
                    continue
                if parsed is None:
                    break
                kind, a, b, yaw = parsed
                if kind == 'gps':
                    enu = resolve_gps(a, b)
                    if enu is not None:
                        send_goal(enu[0], enu[1], yaw, frame='map')
                else:
                    send_goal(a, b, yaw)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
