"""Priority velocity arbitrator (teleop > docking > Nav2) with pause/resume on manual override."""

from dataclasses import dataclass
import json
import math
import os
import time
from typing import Any, Dict, Optional, Tuple


@dataclass
class VelocityChannel:
    """Latest velocity sample for one mux input source."""
    linear_x: float = 0.0
    angular_z: float = 0.0
    stamp_s: float = -math.inf
    active: bool = False  # tracks whether this source currently owns motion


class CmdVelMuxCore:
    """Pure-Python velocity arbitration and pause/resume state machine (zero ROS deps)."""

    def __init__(
        self,
        use_safety_stop: bool = False,
        teleop_timeout_sec: float = 0.50,
        dock_timeout_sec: float = 0.50,
        nav_timeout_sec: float = 0.50,
        safe_auto_timeout_sec: float = 0.50,
        moving_deadband: float = 0.001,
        pause_autonomy_on_teleop: bool = True,
        cancel_nav_on_dock: bool = True,
        base_link_z_offset: float = 0.15,
    ):
        self.use_safety_stop = bool(use_safety_stop)
        self.timeouts = {
            'teleop': max(0.1, float(teleop_timeout_sec)),
            'dock': max(0.1, float(dock_timeout_sec)),
            'nav2': max(0.1, float(nav_timeout_sec)),
            'safe_auto': max(0.1, float(safe_auto_timeout_sec)),
        }
        self.moving_deadband = max(1e-6, float(moving_deadband))
        self.pause_autonomy_on_teleop = bool(pause_autonomy_on_teleop)
        self.cancel_nav_on_dock = bool(cancel_nav_on_dock)
        self.base_link_z_offset = float(base_link_z_offset)

        self.channels: Dict[str, VelocityChannel] = {
            name: VelocityChannel() for name in ('teleop', 'dock', 'nav2', 'safe_auto')
        }
        self.nav_goal_active: bool = False
        self.dock_active: bool = False
        self.active_nav_goal: Any = None  # latest PoseStamped from /goal_pose
        self.active_dock_goal: Optional[Tuple[str, Any]] = None  # ('point'|'pose', msg or odom dict)
        self.paused_goal: Optional[Tuple[str, Any]] = None  # ('nav2'|'dock_point'|'dock_pose', payload)
        self.paused_source: Optional[str] = None  # 'nav2' or 'dock' even if goal payload wasn't captured
        self._teleop_was_active: bool = False
        self._final_was_nonzero: bool = False
        self._auto_was_nonzero: bool = False

    def _is_moving(self, linear_x: float, angular_z: float) -> bool:
        return abs(linear_x) > self.moving_deadband or abs(angular_z) > self.moving_deadband

    def _is_fresh(self, source_name: str, now_s: float) -> bool:
        channel = self.channels[source_name]
        return channel.active and (now_s - channel.stamp_s) <= self.timeouts[source_name]

    def on_nav_goal(self, goal_msg: Any) -> None:
        """Record a Nav2 /goal_pose so it can be paused on manual override and resumed later."""
        self.active_nav_goal = goal_msg
        self.paused_goal = None
        self.paused_source = None

    def on_nav_status(self, goal_running: bool, goal_succeeded: bool = False) -> None:
        """Update Nav2 execution status from action status topics."""
        self.nav_goal_active = bool(goal_running)
        if goal_succeeded and not self.nav_goal_active:
            self.active_nav_goal = None

    def on_dock_goal(self, goal_kind: str, goal_msg: Any) -> bool:
        """Record a mobile manipulation goal; return True if an active Nav2 goal must be cancelled."""
        self.active_dock_goal = (goal_kind, goal_msg)
        self.dock_active = True
        self.paused_goal = None
        self.paused_source = None
        return self.cancel_nav_on_dock and self.nav_goal_active

    def on_dock_status(
        self,
        state: str,
        target_odom: Any = None,
        approach_yaw_deg: Optional[float] = None,
        wrist_roll_deg: Optional[float] = None,
    ) -> None:
        """Track mobile_manipulator state and cache world-frame odom target for clean resume."""
        upper_state = str(state or 'IDLE').upper()
        self.dock_active = upper_state not in ('IDLE', 'DONE', 'ABORTED')
        if upper_state == 'DONE':
            self.active_dock_goal = None
            return
        if self.dock_active and isinstance(target_odom, list) and len(target_odom) == 3:
            if all(isinstance(v, (int, float)) and math.isfinite(v) for v in target_odom):
                # cache world-pinned odom coordinates so even base_link targets resume at the true spot
                odom_payload = {
                    'x': float(target_odom[0]),
                    'y': float(target_odom[1]),
                    'z': float(target_odom[2]) + self.base_link_z_offset,
                    'approach_yaw_deg': approach_yaw_deg,
                    'wrist_roll_deg': wrist_roll_deg,
                }
                kind = 'odom_pose' if approach_yaw_deg is not None else 'odom_point'
                self.active_dock_goal = (kind, odom_payload)

    def on_teleop_cmd(self, linear_x: float, angular_z: float, now_s: float) -> Tuple[bool, bool]:
        """Ingest /cmd_vel_teleop; returns (cancel_nav, cancel_dock) when manual override preempts autonomy."""
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            return False, False
        channel = self.channels['teleop']
        moving = self._is_moving(linear_x, angular_z)
        if not moving:
            # ignore idle zero heartbeats from open dashboard tabs when teleop wasn't driving
            if not self._teleop_was_active:
                return False, False
            channel.linear_x, channel.angular_z, channel.stamp_s, channel.active = 0.0, 0.0, float(now_s), False
            self._teleop_was_active = False
            return False, False

        channel.linear_x, channel.angular_z, channel.stamp_s, channel.active = float(linear_x), float(angular_z), float(now_s), True
        self._teleop_was_active = True

        cancel_nav = False
        cancel_dock = False
        if self.pause_autonomy_on_teleop:
            if self.dock_active:
                cancel_dock = True
                self.dock_active = False
                self.channels['dock'].active = False
                self.channels['safe_auto'].active = False
                self.paused_source = 'dock'
                if self.active_dock_goal is not None:
                    self.paused_goal = ('dock', self.active_dock_goal)
            if self.nav_goal_active or self._is_fresh('nav2', now_s):
                cancel_nav = True
                self.nav_goal_active = False
                self.channels['nav2'].active = False
                self.channels['safe_auto'].active = False
                if not cancel_dock:
                    self.paused_source = 'nav2'
                    if self.active_nav_goal is not None:
                        self.paused_goal = ('nav2', self.active_nav_goal)
        return cancel_nav, cancel_dock

    def on_auto_cmd(self, source_name: str, linear_x: float, angular_z: float, now_s: float) -> bool:
        """Ingest /cmd_vel_dock, /cmd_vel_nav, or /cmd_vel_safe; returns True if dock preempts active Nav2."""
        if source_name not in ('dock', 'nav2', 'safe_auto'):
            return False
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            return False
        channel = self.channels[source_name]
        moving = self._is_moving(linear_x, angular_z)
        channel.linear_x, channel.angular_z, channel.stamp_s = float(linear_x), float(angular_z), float(now_s)
        channel.active = moving
        if source_name == 'dock' and moving and self.cancel_nav_on_dock and (self.nav_goal_active or self._is_fresh('nav2', now_s)):
            self.nav_goal_active = False
            self.channels['nav2'].active = False
            return True
        return False

    def request_resume(self, now_s: float) -> Tuple[bool, Optional[Tuple[str, Any]], str]:
        """Pop the paused goal so the ROS node can republish it, unless teleop is currently held."""
        if self._is_fresh('teleop', now_s):
            return False, None, 'cannot resume while manual teleop is active'
        if self.paused_goal is None:
            return False, None, 'no resumable paused goal'
        goal_to_resume = self.paused_goal
        self.paused_goal = None
        self.paused_source = None
        return True, goal_to_resume, f'resuming {goal_to_resume[0]}'

    def clear_paused(self) -> None:
        self.paused_goal = None
        self.paused_source = None

    def active_auto_source(self, now_s: float) -> Tuple[str, float, float]:
        """Select highest-priority autonomous source: dock (50) > nav2 (10)."""
        if self._is_fresh('teleop', now_s):
            return 'idle', 0.0, 0.0
        if self._is_fresh('dock', now_s):
            ch = self.channels['dock']
            return 'dock', ch.linear_x, ch.angular_z
        if self._is_fresh('nav2', now_s):
            ch = self.channels['nav2']
            return 'nav2', ch.linear_x, ch.angular_z
        return 'idle', 0.0, 0.0

    def step(self, now_s: float) -> Tuple[Optional[Tuple[float, float]], Optional[Tuple[float, float]], str]:
        """Compute (final_cmd, auto_cmd, active_source); None means stay silent (already stopped)."""
        # expire timed-out teleop cleanly so release sends one explicit zero-Twist
        if self._teleop_was_active and not self._is_fresh('teleop', now_s):
            self.channels['teleop'].active = False
            self._teleop_was_active = False

        auto_src, auto_vx, auto_wz = self.active_auto_source(now_s)
        auto_moving = self._is_moving(auto_vx, auto_wz)
        auto_out: Optional[Tuple[float, float]] = None
        if self.use_safety_stop and (auto_moving or self._auto_was_nonzero):
            auto_out = (auto_vx, auto_wz) if auto_moving else (0.0, 0.0)
        self._auto_was_nonzero = auto_moving

        if self._is_fresh('teleop', now_s):
            ch = self.channels['teleop']
            active_src, final_vx, final_wz = 'teleop', ch.linear_x, ch.angular_z
        elif self.use_safety_stop:
            if self._is_fresh('safe_auto', now_s):
                ch = self.channels['safe_auto']
                # label with the underlying autonomous owner (or 'safe_auto' during breadcrumb retreat)
                active_src = auto_src if auto_src != 'idle' else 'safe_auto'
                final_vx, final_wz = ch.linear_x, ch.angular_z
            else:
                active_src, final_vx, final_wz = 'idle', 0.0, 0.0
        else:
            active_src, final_vx, final_wz = auto_src, auto_vx, auto_wz

        final_moving = self._is_moving(final_vx, final_wz)
        final_out: Optional[Tuple[float, float]] = None
        if final_moving or self._final_was_nonzero:
            final_out = (final_vx, final_wz) if final_moving else (0.0, 0.0)
        self._final_was_nonzero = final_moving
        return final_out, auto_out, active_src

    def status_dict(self, now_s: float) -> Dict[str, Any]:
        """JSON status payload for /cmd_vel/active_source."""
        if self._is_fresh('teleop', now_s):
            active = 'teleop'
        elif self.use_safety_stop and self._is_fresh('safe_auto', now_s):
            auto_src = self.active_auto_source(now_s)[0]
            active = auto_src if auto_src != 'idle' else 'safe_auto'
        elif not self.use_safety_stop:
            active = self.active_auto_source(now_s)[0]
        else:
            active = 'idle'
        return {
            'active': active,
            'paused': self.paused_source,
            'can_resume': self.paused_goal is not None and active != 'teleop',
            'use_safety_stop': self.use_safety_stop,
        }


def _quat_from_yaw_roll_deg(yaw_deg: float, roll_deg: float) -> Tuple[float, float, float, float]:
    half_yaw = math.radians(float(yaw_deg)) * 0.5
    half_roll = math.radians(float(roll_deg)) * 0.5
    cos_yaw, sin_yaw = math.cos(half_yaw), math.sin(half_yaw)
    cos_roll, sin_roll = math.cos(half_roll), math.sin(half_roll)
    return (cos_yaw * sin_roll, sin_yaw * sin_roll, sin_yaw * cos_roll, cos_yaw * cos_roll)


def main(args=None):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from action_msgs.srv import CancelGoal
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_action_status_default
    from std_msgs.msg import Bool, String
    import yaml

    class CmdVelMuxNode(Node):
        def __init__(self):
            super().__init__('cmd_vel_mux')
            cfg_path = os.path.join(get_package_share_directory('rover_slam'), 'config', 'cmd_vel_mux.yaml')
            with open(cfg_path, 'r', encoding='utf-8') as cfg_file:
                defaults = yaml.safe_load(cfg_file)['cmd_vel_mux']['ros__parameters']
            for param_name, default_val in defaults.items():
                self.declare_parameter(param_name, default_val)
            param = lambda key: self.get_parameter(key).value

            self.core = CmdVelMuxCore(
                use_safety_stop=bool(param('use_safety_stop')),
                teleop_timeout_sec=float(param('teleop_timeout_sec')),
                dock_timeout_sec=float(param('dock_timeout_sec')),
                nav_timeout_sec=float(param('nav_timeout_sec')),
                safe_auto_timeout_sec=float(param('safe_auto_timeout_sec')),
                moving_deadband=float(param('moving_deadband')),
                pause_autonomy_on_teleop=bool(param('pause_autonomy_on_teleop')),
                cancel_nav_on_dock=bool(param('cancel_nav_on_dock')),
                base_link_z_offset=float(param('base_link_z_offset')),
            )
            self._rate_hz = max(5.0, float(param('rate_hz')))
            self._tick_count = 0
            self._nav_status_map: Dict[str, bool] = {}
            self._ignore_nav_status_until_s = -math.inf  # debounce stale GoalStatusArray right after cancel

            self._cmd_out_pub = self.create_publisher(Twist, str(param('cmd_out_topic')), 10)
            self._auto_out_pub = self.create_publisher(Twist, str(param('auto_out_topic')), 10) if self.core.use_safety_stop else None
            self._status_pub = self.create_publisher(String, str(param('status_topic')), 10)
            self._dock_cancel_pub = self.create_publisher(Bool, str(param('mobile_cancel_topic')), 10)
            self._nav_goal_pub = self.create_publisher(PoseStamped, str(param('nav_goal_topic')), 10)
            self._dock_target_pub = self.create_publisher(PointStamped, str(param('mobile_target_topic')), 10)
            self._dock_pose_pub = self.create_publisher(PoseStamped, str(param('mobile_pose_topic')), 10)
            self._nav_cancel_clients = [
                self.create_client(CancelGoal, str(srv_name)) for srv_name in param('nav_cancel_services')
            ]

            self.create_subscription(Twist, str(param('teleop_topic')), self._on_teleop, 10)
            self.create_subscription(Twist, str(param('dock_topic')), lambda msg: self._on_auto('dock', msg), 10)
            self.create_subscription(Twist, str(param('nav_topic')), lambda msg: self._on_auto('nav2', msg), 10)
            if self.core.use_safety_stop:
                self.create_subscription(Twist, str(param('safe_in_topic')), lambda msg: self._on_auto('safe_auto', msg), 10)
            self.create_subscription(PoseStamped, str(param('nav_goal_topic')), self._on_nav_goal, 10)
            self.create_subscription(PointStamped, str(param('mobile_target_topic')), lambda msg: self._on_dock_goal('point', msg), 10)
            self.create_subscription(PoseStamped, str(param('mobile_pose_topic')), lambda msg: self._on_dock_goal('pose', msg), 10)
            self.create_subscription(String, str(param('mobile_status_topic')), self._on_dock_status, 10)
            self.create_subscription(Bool, str(param('resume_topic')), self._on_resume, 10)
            self.create_subscription(Bool, str(param('clear_paused_topic')), lambda msg: msg.data and self.core.clear_paused(), 10)
            for status_topic in param('nav_status_topics'):
                self.create_subscription(
                    GoalStatusArray, str(status_topic),
                    lambda msg, topic=str(status_topic): self._on_nav_status(topic, msg),
                    qos_profile_action_status_default,
                )
            self.create_timer(1.0 / self._rate_hz, self._on_timer)
            self.get_logger().info(
                f'cmd_vel_mux ready (use_safety_stop={self.core.use_safety_stop}, out={param("cmd_out_topic")})'
            )

        def _now_s(self) -> float:
            return time.monotonic()

        def _publish_twist(self, pub, linear_x: float, angular_z: float) -> None:
            twist_msg = Twist()
            twist_msg.linear.x = float(linear_x)
            twist_msg.angular.z = float(angular_z)
            pub.publish(twist_msg)

        def _cancel_nav2_goals(self) -> None:
            self._ignore_nav_status_until_s = self._now_s() + 0.40
            req = CancelGoal.Request()  # empty goal_info cancels all active goals on the server
            for client in self._nav_cancel_clients:
                if client.service_is_ready():
                    client.call_async(req)

        def _flush_outputs(self, now_s: float) -> None:
            final_cmd, auto_cmd, _ = self.core.step(now_s)
            if self._auto_out_pub is not None and auto_cmd is not None:
                self._publish_twist(self._auto_out_pub, auto_cmd[0], auto_cmd[1])
            if final_cmd is not None:
                self._publish_twist(self._cmd_out_pub, final_cmd[0], final_cmd[1])

        def _on_teleop(self, msg: Twist) -> None:
            now_s = self._now_s()
            cancel_nav, cancel_dock = self.core.on_teleop_cmd(msg.linear.x, msg.angular.z, now_s)
            self._flush_outputs(now_s)  # event-driven forwarding avoids timer latency on steering/stops
            if cancel_dock:
                self._dock_cancel_pub.publish(Bool(data=True))
                self.get_logger().info('manual teleop paused mobile_manipulator')
            if cancel_nav:
                self._cancel_nav2_goals()
                self.get_logger().info('manual teleop paused Nav2 goal')

        def _on_auto(self, source_name: str, msg: Twist) -> None:
            now_s = self._now_s()
            if self.core.on_auto_cmd(source_name, msg.linear.x, msg.angular.z, now_s):
                self._cancel_nav2_goals()
                self.get_logger().info('mobile_manipulator preempted active Nav2 goal')
            self._flush_outputs(now_s)  # forward immediately so safety_stop and drive_node stay zero-lag

        def _on_nav_goal(self, msg: PoseStamped) -> None:
            self.core.on_nav_goal(msg)

        def _on_nav_status(self, topic: str, msg: GoalStatusArray) -> None:
            if self._now_s() < self._ignore_nav_status_until_s:
                return
            running_states = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
            self._nav_status_map[topic] = any(item.status in running_states for item in msg.status_list)
            # only treat the newest goal in status_list as succeeded (older completed goals remain in the list)
            latest_succeeded = bool(msg.status_list) and (msg.status_list[-1].status == GoalStatus.STATUS_SUCCEEDED)
            self.core.on_nav_status(any(self._nav_status_map.values()), goal_succeeded=latest_succeeded)

        def _on_dock_goal(self, goal_kind: str, msg) -> None:
            if self.core.on_dock_goal(goal_kind, msg):
                self._cancel_nav2_goals()
                self.get_logger().info('new docking goal cancelled active Nav2 goal')

        def _on_dock_status(self, msg: String) -> None:
            try:
                status = json.loads(msg.data)
                self.core.on_dock_status(
                    status.get('state', 'IDLE'),
                    target_odom=status.get('target_odom'),
                    approach_yaw_deg=status.get('approach_yaw_deg'),
                    wrist_roll_deg=status.get('wrist_roll_deg'),
                )
            except Exception:
                pass

        def _on_resume(self, msg: Bool) -> None:
            if not msg.data:
                return
            ok, goal_entry, info = self.core.request_resume(self._now_s())
            if not ok or goal_entry is None:
                self.get_logger().warn(f'resume ignored: {info}')
                return
            goal_type, payload = goal_entry
            if goal_type == 'nav2':
                resumed = PoseStamped()
                resumed.header.frame_id = payload.header.frame_id
                # zero stamp so Nav2 uses latest TF instead of extrapolating into the past
                resumed.pose = payload.pose
                self._nav_goal_pub.publish(resumed)
                self.get_logger().info(f'resumed Nav2 goal in frame {resumed.header.frame_id!r}')
            elif goal_type == 'dock':
                dock_kind, dock_data = payload
                if dock_kind == 'point':
                    self._dock_target_pub.publish(dock_data)
                elif dock_kind == 'pose':
                    self._dock_pose_pub.publish(dock_data)
                elif dock_kind == 'odom_point':
                    pt_msg = PointStamped()
                    pt_msg.header.frame_id = 'odom'
                    pt_msg.point = Point(x=dock_data['x'], y=dock_data['y'], z=dock_data['z'])
                    self._dock_target_pub.publish(pt_msg)
                elif dock_kind == 'odom_pose':
                    pose_msg = PoseStamped()
                    pose_msg.header.frame_id = 'odom'
                    pose_msg.pose.position = Point(x=dock_data['x'], y=dock_data['y'], z=dock_data['z'])
                    qx, qy, qz, qw = _quat_from_yaw_roll_deg(
                        dock_data['approach_yaw_deg'] or 0.0,
                        dock_data['wrist_roll_deg'] or 0.0,
                    )
                    pose_msg.pose.orientation.x, pose_msg.pose.orientation.y = qx, qy
                    pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = qz, qw
                    self._dock_pose_pub.publish(pose_msg)
                self.get_logger().info(f'resumed docking goal ({dock_kind})')

        def _on_timer(self) -> None:
            now_s = self._now_s()
            self._flush_outputs(now_s)
            self._tick_count += 1
            if self._tick_count % max(1, int(round(self._rate_hz / 5.0))) == 0:
                self._status_pub.publish(String(data=json.dumps(self.core.status_dict(now_s))))

        def destroy_node(self):
            self._publish_twist(self._cmd_out_pub, 0.0, 0.0)
            if self._auto_out_pub is not None:
                self._publish_twist(self._auto_out_pub, 0.0, 0.0)
            super().destroy_node()

    rclpy.init(args=args)
    node = CmdVelMuxNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
