#!/bin/bash
# script to launch modern gazebo simulation and web dashboard

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
WORLDS_DIR="$SCRIPT_DIR/ros2_ws/src/rover_description/worlds"
BACKENDS_DIR="$SCRIPT_DIR/scripts/slam/backends"

SLAM="none"
ENABLE_NAV2="false"
LAUNCH_ARGS=()

ask_yn() {
    local ans
    read -r -p "$1 [$([ "$2" = "true" ] && echo "Y/n" || echo "y/N")]: " ans
    case "${ans,,}" in
        "") echo "$2" ;;
        y|yes) echo "true" ;;
        *) echo "false" ;;
    esac
}

# interactive startup prompt when run bare in a terminal; otherwise forward CLI args
if [ "$#" -eq 0 ] && [ -t 0 ]; then
    worlds=()
    for f in "$WORLDS_DIR"/*.sdf; do [ -f "$f" ] && worlds+=("$(basename "$f" .sdf)"); done
    echo "select world:"
    for i in "${!worlds[@]}"; do echo "  $((i + 1))) ${worlds[$i]}"; done
    echo "  c) custom .sdf path"
    read -r -p "world [1]: " w_sel
    if [[ "${w_sel,,}" == "c" ]]; then
        read -r -p "path to .sdf file: " world_val
        world_val="${world_val/#\~/$HOME}"
        [ -f "$world_val" ] || { echo "error: world file not found: $world_val" >&2; exit 1; }
    elif [[ "$w_sel" =~ ^[0-9]+$ ]] && [ "$w_sel" -ge 1 ] && [ "$w_sel" -le "${#worlds[@]}" ]; then
        world_val="${worlds[$((w_sel - 1))]}"
    else
        world_val="${worlds[0]}"
    fi

    backends=()
    for f in "$BACKENDS_DIR"/*.sh; do [ -f "$f" ] && backends+=("$(basename "$f" .sh)"); done
    echo "select SLAM backend:"
    echo "  1) none"
    for i in "${!backends[@]}"; do
        st=$(SLAM_CHECK_MSG=""; source "$BACKENDS_DIR/${backends[$i]}.sh"; slam_check && echo "ready" || echo "$SLAM_CHECK_MSG")
        echo "  $((i + 2))) ${backends[$i]} [$st]"
    done
    read -r -p "SLAM [1]: " s_sel
    s_sel="${s_sel:-1}"
    if [ "$s_sel" -ge 2 ] 2>/dev/null && [ "$s_sel" -le "$(( ${#backends[@]} + 1 ))" ]; then
        SLAM="${backends[$((s_sel - 2))]}"
    fi

    req=""
    if [ "$SLAM" != "none" ]; then
        req="$(source "$BACKENDS_DIR/$SLAM.sh"; slam_requires)"
        ENABLE_NAV2="$(ask_yn "enable Nav2 autonomous navigation?" "false")"
    fi
    [[ " $req " == *" lidar "* ]] && en_lidar="true" || en_lidar="$(ask_yn "enable 3D LiDAR?" "true")"
    [[ " $req " == *" imu "* ]]   && en_imu="true"   || en_imu="$(ask_yn "enable LiDAR IMU?" "true")"
    [[ " $req " == *" camera "* ]] && en_cam="true"  || en_cam="$(ask_yn "enable RGB-D camera?" "false")"
    en_arm="$(ask_yn "enable robotic arm?" "false")"

    LAUNCH_ARGS=("world:=$world_val" "enable_lidar:=$en_lidar" "enable_imu:=$en_imu" "enable_camera:=$en_cam" "enable_arm:=$en_arm")
else
    while [ "$#" -gt 0 ]; do
        case "$1" in
            --slam)
                [ "$#" -ge 2 ] || { echo "error: --slam requires a value" >&2; exit 2; }
                SLAM="$2"; shift 2 ;;
            --nav2) ENABLE_NAV2="true"; shift ;;
            *) LAUNCH_ARGS+=("$1"); shift ;;
        esac
    done
fi

if [ "$SLAM" != "none" ]; then
    BACKEND_FILE="$BACKENDS_DIR/$SLAM.sh"
    [ -f "$BACKEND_FILE" ] || { echo "error: unknown SLAM backend '$SLAM'" >&2; exit 1; }
    # shellcheck disable=SC1090
    source "$BACKEND_FILE"
    if ! slam_check; then
        echo "error: SLAM backend '$SLAM' unavailable: $SLAM_CHECK_MSG" >&2
        exit 1
    fi
    # yield Gazebo's odom -> base_footprint TF when a SLAM backend is active (unless overridden on CLI)
    if [[ " ${LAUNCH_ARGS[*]} " != *" publish_odom_tf:="* ]]; then
        LAUNCH_ARGS=("publish_odom_tf:=false" "${LAUNCH_ARGS[@]}")
    fi
    # route cmd_vel_mux autonomous lane through safety_stop when SLAM is active
    if [[ " ${LAUNCH_ARGS[*]} " != *" use_safety_stop:="* ]]; then
        LAUNCH_ARGS=("use_safety_stop:=true" "${LAUNCH_ARGS[@]}")
    fi
fi

# FastDDS Hybrid Profile (disables broken SHM, enables local multicast for unlimited nodes + unicast antenna peers)
export FASTRTPS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_profiles.xml"

echo "cleaning up old simulation and dashboard processes..."
pkill -f "python3.*dashboard_helper" 2>/dev/null
pkill -f "ros2.*sim.launch.py" 2>/dev/null
pkill -f "ign gazebo" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
pkill -f "ruby.*gz" 2>/dev/null
pkill -f "parameter_bridge" 2>/dev/null
pkill -f "robot_state_publisher" 2>/dev/null
pkill -f "rviz2" 2>/dev/null
pkill -f "rosbridge_websocket" 2>/dev/null
pkill -f "python.*http.server" 2>/dev/null
pkill -f "sim_drive_bridge" 2>/dev/null
pkill -f "sim_sensor_bridge" 2>/dev/null
pkill -f "drive_node" 2>/dev/null
pkill -f "motion_coordinator" 2>/dev/null
pkill -f "arm_coordinator" 2>/dev/null
pkill -f "arm_hw_bridge" 2>/dev/null
pkill -f "mobile_manipulator" 2>/dev/null
pkill -f "vesc_can_driver_node" 2>/dev/null
pkill -f "ekf_node" 2>/dev/null
pkill -f "NAVnode" 2>/dev/null
pkill -f "rosapi" 2>/dev/null
pkill -f "slam_odom_bridge" 2>/dev/null
pkill -f "traversability_node" 2>/dev/null
pkill -f "safety_stop" 2>/dev/null
pkill -f "cmd_vel_mux" 2>/dev/null
pkill -f "gnss_map_align" 2>/dev/null
pkill -f "nav2\.launch\.py|controller_server|planner_server|behavior_server|bt_navigator|lifecycle_manager_navigation" 2>/dev/null
for bf in "$BACKENDS_DIR"/*.sh; do [ -f "$bf" ] && (source "$bf"; slam_stop); done
sleep 1

# Under WSL2 the GPU OpenGL driver crashes Gazebo's ogre2 renderer (needed by the simulated
# LiDAR and cameras), so fall back to Mesa software rendering. Slower, but it works.
if grep -qi microsoft /proc/version 2>/dev/null; then
    export LIBGL_ALWAYS_SOFTWARE=1
    echo "WSL detected: using software OpenGL (LIBGL_ALWAYS_SOFTWARE=1); simulated sensor rates will be low"
fi

echo "starting d.a.v.e. modern gazebo and dashboard system..."

# source ros 2 humble
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
else
    echo "warning: /opt/ros/humble/setup.bash not found"
fi

# source workspace
if [ -f "$SCRIPT_DIR/ros2_ws/install/setup.bash" ]; then
    source "$SCRIPT_DIR/ros2_ws/install/setup.bash"
else
    echo "error: workspace not built, run 'colcon build' inside $SCRIPT_DIR/ros2_ws first"
    exit 1
fi

# start rosbridge websocket on port 9090
echo "starting rosbridge websocket on port 9090..."
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 > /tmp/rosbridge_sim.log 2>&1 &
ROSBRIDGE_PID=$!
sleep 1

# start dashboard helper node (process manager backend)
echo "starting dashboard helper node..."
ros2 run arm_controller dashboard_helper > /tmp/dashboard_helper.log 2>&1 &
HELPER_PID=$!

# start dashboard web server on port 8000
echo "starting dashboard web server on port 8000..."
python3 -m http.server 8000 --directory "$SCRIPT_DIR/dashboard" > /tmp/webserver_sim.log 2>&1 &
WEB_PID=$!

# launch modern gazebo, rviz, and drive subsystem
echo "launching modern gazebo (ros_gz), rviz, and drive subsystem..."
ros2 launch rover_description sim.launch.py "${LAUNCH_ARGS[@]}" > /tmp/gazebo_sim.log 2>&1 &
SIM_PID=$!

SLAM_PIDS=()
SLAM_CHECKS=()
if [ "$SLAM" != "none" ]; then
    sleep 2
    if kill -0 "$SIM_PID" 2>/dev/null; then
        slam_start "$SCRIPT_DIR"
        # bridge /slam/odometry -> 6-DoF odom -> base_footprint TF + /slam/health
        sensor_frame="lidar_imu_link"
        declare -F slam_sensor_frame >/dev/null && sensor_frame="$(slam_sensor_frame)"
        bridge_cfg="$(ros2 pkg prefix rover_slam)/share/rover_slam/config/slam_odom_bridge.yaml"
        ros2 run rover_slam slam_odom_bridge --ros-args \
            --params-file "$bridge_cfg" \
            -p use_sim_time:=true \
            -p sensor_frame:="$sensor_frame" > /tmp/slam_odom_bridge.log 2>&1 &
        SLAM_PIDS+=("$!")
        SLAM_CHECKS+=("slam_odom_bridge:$!:/tmp/slam_odom_bridge.log")
        # start Layer 2 2.5D terrain traversability mapper (/terrain/traversability)
        trav_cfg="$(ros2 pkg prefix rover_slam)/share/rover_slam/config/traversability.yaml"
        ros2 run rover_slam traversability_node --ros-args \
            --params-file "$trav_cfg" \
            -p use_sim_time:=true > /tmp/slam_traversability.log 2>&1 &
        SLAM_PIDS+=("$!")
        SLAM_CHECKS+=("traversability_node:$!:/tmp/slam_traversability.log")
        # start persistent 150 m x 150 m map-frame global traversability mapper (/terrain/traversability_global)
        gtrav_cfg="$(ros2 pkg prefix rover_slam)/share/rover_slam/config/global_traversability.yaml"
        ros2 run rover_slam traversability_node --ros-args \
            -r __node:=global_traversability_node \
            --params-file "$gtrav_cfg" \
            -p use_sim_time:=true > /tmp/slam_global_traversability.log 2>&1 &
        SLAM_PIDS+=("$!")
        SLAM_CHECKS+=("global_traversability_node:$!:/tmp/slam_global_traversability.log")
        # start independent bumper-corridor and tilt safety watchdog (/cmd_vel_auto -> /cmd_vel_safe via cmd_vel_mux)
        safety_cfg="$(ros2 pkg prefix rover_slam)/share/rover_slam/config/safety_stop.yaml"
        ros2 run rover_slam safety_stop --ros-args \
            --params-file "$safety_cfg" \
            -p use_sim_time:=true \
            -p cmd_in_topic:=/cmd_vel_auto \
            -p cmd_out_topic:=/cmd_vel_safe > /tmp/slam_safety_stop.log 2>&1 &
        SLAM_PIDS+=("$!")
        SLAM_CHECKS+=("safety_stop:$!:/tmp/slam_safety_stop.log")
        # start global GNSS map -> odom TF aligner (identity until valid /gps/fix arrives)
        gnss_cfg="$(ros2 pkg prefix rover_slam)/share/rover_slam/config/gnss_map_align.yaml"
        ros2 run rover_slam gnss_map_align --ros-args \
            --params-file "$gnss_cfg" \
            -p use_sim_time:=true > /tmp/slam_gnss_align.log 2>&1 &
        SLAM_PIDS+=("$!")
        SLAM_CHECKS+=("gnss_map_align:$!:/tmp/slam_gnss_align.log")
        if [ "$ENABLE_NAV2" = "true" ]; then
            if ros2 pkg prefix nav2_bt_navigator >/dev/null 2>&1; then
                ros2 launch rover_slam nav2.launch.py use_sim_time:=true > /tmp/slam_nav2.log 2>&1 &
                SLAM_PIDS+=("$!")
                SLAM_CHECKS+=("nav2:$!:/tmp/slam_nav2.log")
            else
                echo "warning: Nav2 packages not installed (sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup); skipping --nav2"
            fi
        fi
    fi
fi

# report children that died during start-up instead of claiming success
sleep 3
for pair in "rosbridge:$ROSBRIDGE_PID:/tmp/rosbridge_sim.log" "dashboard helper:$HELPER_PID:/tmp/dashboard_helper.log" "web server:$WEB_PID:/tmp/webserver_sim.log" "gazebo launch:$SIM_PID:/tmp/gazebo_sim.log" "${SLAM_CHECKS[@]}"; do
    IFS=: read -r pname ppid plog <<< "$pair"
    if ! kill -0 "$ppid" 2>/dev/null; then
        echo "warning: $pname exited during start-up; last log lines ($plog):"
        tail -n 5 "$plog" 2>/dev/null
    fi
done

echo "all systems started"
echo "dashboard: http://localhost:8000"
echo "press ctrl+c to stop"

# clean shutdown trap
cleanup() {
    echo "shutting down..."
    kill $WEB_PID 2>/dev/null
    kill $HELPER_PID 2>/dev/null
    kill $ROSBRIDGE_PID 2>/dev/null
    kill $SIM_PID 2>/dev/null
    for spid in "${SLAM_PIDS[@]}"; do kill -INT "$spid" 2>/dev/null; done
    [ "$SLAM" != "none" ] && declare -F slam_stop >/dev/null && slam_stop
    pkill -f "slam_odom_bridge" 2>/dev/null
    pkill -f "traversability_node" 2>/dev/null
pkill -f "safety_stop" 2>/dev/null
pkill -f "cmd_vel_mux" 2>/dev/null
pkill -f "gnss_map_align" 2>/dev/null
pkill -f "nav2\.launch\.py|controller_server|planner_server|behavior_server|bt_navigator|lifecycle_manager_navigation" 2>/dev/null
    pkill -f "ign gazebo" 2>/dev/null
    pkill -f "gz sim" 2>/dev/null
    pkill -f "ruby.*gz" 2>/dev/null
    pkill -f "parameter_bridge" 2>/dev/null
    pkill -f "robot_state_publisher" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null
    pkill -f "sim_drive_bridge" 2>/dev/null
    pkill -f "sim_sensor_bridge" 2>/dev/null
    pkill -f "drive_node" 2>/dev/null
    pkill -f "motion_coordinator" 2>/dev/null
    pkill -f "arm_coordinator" 2>/dev/null
    pkill -f "arm_hw_bridge" 2>/dev/null
    pkill -f "mobile_manipulator" 2>/dev/null
    pkill -f "vesc_can_driver_node" 2>/dev/null
    pkill -f "ekf_node" 2>/dev/null
    pkill -f "NAVnode" 2>/dev/null
    pkill -f "rosbridge_websocket" 2>/dev/null
    pkill -f "rosapi" 2>/dev/null
    pkill -f "python3.*dashboard_helper" 2>/dev/null
    exit 0
}

trap cleanup SIGINT SIGTERM
wait
