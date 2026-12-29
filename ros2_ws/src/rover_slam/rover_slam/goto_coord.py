"""Send local (odom) or global (map) (x, y) coordinate goals to Nav2 NavigateToPose."""

import argparse
import math
import sys
import time
from typing import Optional, Sequence, Tuple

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


def parse_cli_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog='goto_coord',
        description='Send (x, y) coordinate goals to Nav2 (omit x y for interactive mode).',
    )
    parser.add_argument('coords', nargs='*', help='optional target: x y [yaw_deg]')
    parser.add_argument('--yaw', type=float, default=0.0, help='goal heading in degrees (default: 0)')
    parser.add_argument('--frame', default='odom', help='target TF frame (default: odom; use map with GNSS)')
    parser.add_argument('--timeout', type=float, default=30.0, help='seconds to wait for Nav2 activation')
    args = parser.parse_args(argv)
    if len(args.coords) not in (0, 2, 3):
        parser.error('provide either no coordinates (interactive) or x y [yaw_deg]')
    return args


def main(argv=None):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.utilities import remove_ros_args

    raw_argv = sys.argv if argv is None else list(argv)
    cli = parse_cli_args(remove_ros_args(raw_argv)[1:])

    rclpy.init(args=raw_argv)
    node = Node('goto_coord')
    action_cli = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    state_cli = node.create_client(GetState, '/bt_navigator/get_state')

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

    def send_goal(x: float, y: float, yaw_deg: float) -> int:
        goal = NavigateToPose.Goal()
        # leave stamp zero so Nav2 uses the latest TF when transforming if needed
        goal.pose.header.frame_id = cli.frame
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

        print(f'sending goal ({x:.2f}, {y:.2f}) yaw={yaw_deg:.1f} deg in [{cli.frame}]...', flush=True)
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
            x, y = float(cli.coords[0]), float(cli.coords[1])
            yaw = float(cli.coords[2]) if len(cli.coords) == 3 else cli.yaw
            rc = send_goal(x, y, yaw)
        else:
            print(f"interactive mode (frame={cli.frame}): enter 'x y [yaw_deg]' or 'q' to quit", flush=True)
            while rclpy.ok():
                try:
                    raw = input('goal> ')
                except (EOFError, KeyboardInterrupt):
                    print()
                    break
                if not raw.strip():
                    continue
                try:
                    parsed = parse_coord_line(raw)
                except ValueError as exc:
                    print(f'invalid input: {exc}')
                    continue
                if parsed is None:
                    break
                send_goal(*parsed)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
