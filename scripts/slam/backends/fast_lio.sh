#!/usr/bin/env bash
# live-sim SLAM backend for FAST-LIO2 (sourced by start_sim_system.sh).
# backend contract: slam_check, slam_requires, slam_start <repo_dir>, slam_stop.
# canonical Layer 1 outputs: /slam/odometry, /slam/cloud_registered, /slam/path.

slam_requires() { echo "lidar imu"; }

slam_check() {
    local ws="${SLAM_WS:-$HOME/slam_ws}"
    if [ ! -f "$ws/install/setup.bash" ] || [ ! -d "$ws/install/fast_lio" ]; then
        SLAM_CHECK_MSG="not built in $ws — run scripts/slam/fast_lio/setup.sh first"
        return 1
    fi
    return 0
}

slam_start() {
    local repo_dir="$1"
    local ws="${SLAM_WS:-$HOME/slam_ws}"
    # shellcheck disable=SC1090
    source "$ws/install/setup.bash"

    python3 "$repo_dir/scripts/slam/lidar_point_time.py" --ros-args -p use_sim_time:=true > /tmp/slam_point_time.log 2>&1 &
    SLAM_PIDS+=("$!")
    SLAM_CHECKS+=("lidar_point_time:$!:/tmp/slam_point_time.log")

    # wait until the rover settles on the ground (sim time >= 2 s) and scans are flowing
    echo "waiting for rover to settle before starting FAST-LIO2..."
    python3 - <<'PY'
import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
rclpy.init()
n, s = Node('fast_lio_wait'), {'t': 0.0, 'c': 0}
n.create_subscription(Clock, '/clock', lambda m: s.__setitem__('t', m.clock.sec + m.clock.nanosec * 1e-9), 10)
n.create_subscription(PointCloud2, '/lidar/points_timed', lambda m: s.__setitem__('c', s['c'] + (m.width * m.height > 0)), qos_profile_sensor_data)
end = time.monotonic() + 30.0
while time.monotonic() < end and not (s['t'] >= 2.0 and s['c'] >= 2):
    rclpy.spin_once(n, timeout_sec=0.2)
n.destroy_node(); rclpy.shutdown()
PY

    # remap FAST-LIO2 outputs onto canonical Layer 1 SLAM topics
    ros2 run fast_lio fastlio_mapping --ros-args \
        --params-file "$repo_dir/scripts/slam/fast_lio/sim_l2.yaml" \
        -p use_sim_time:=true \
        -r /Odometry:=/slam/odometry \
        -r /cloud_registered:=/slam/cloud_registered \
        -r /path:=/slam/path > /tmp/slam_fast_lio.log 2>&1 &
    SLAM_PIDS+=("$!")
    SLAM_CHECKS+=("fastlio_mapping:$!:/tmp/slam_fast_lio.log")

    # anchor FAST-LIO2's camera_init frame to Gazebo's odom frame for RViz alignment
    ros2 run tf2_ros static_transform_publisher \
        --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
        --frame-id odom --child-frame-id camera_init \
        --ros-args -p use_sim_time:=true > /tmp/slam_tf_bridge.log 2>&1 &
    SLAM_PIDS+=("$!")
    SLAM_CHECKS+=("slam_tf_bridge:$!:/tmp/slam_tf_bridge.log")
}

slam_stop() {
    pkill -f "fastlio_mapping" 2>/dev/null || true
    pkill -f "lidar_point_time.py" 2>/dev/null || true
    pkill -f "static_transform_publisher.*camera_init" 2>/dev/null || true
}
