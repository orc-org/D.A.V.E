#!/usr/bin/env bash
# idempotent Jetson Orin Nano deployment script for the D.A.V.E. arm stack:
# configures Ethernet (192.168.1.10/24 -> BeagleBone 192.168.1.50), builds ROS 2 arm packages,
# and installs/enables the dave-arm-jetson systemd service on boot.
# usage: sudo ./deploy/setup_jetson.sh [--dry-run] [--start] [--eth-iface eth0] [--user patrick]
set -euo pipefail

DRY_RUN=0; START_NOW=0; ETH_IFACE="eth0"; JETSON_IP="192.168.1.10/24"
RUN_USER="${SUDO_USER:-$USER}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$REPO_ROOT/ros2_ws"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --dry-run) DRY_RUN=1; shift ;;
        --start) START_NOW=1; shift ;;
        --eth-iface) ETH_IFACE="$2"; shift 2 ;;
        --user) RUN_USER="$2"; shift 2 ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done

run() { [[ "$DRY_RUN" -eq 1 ]] && { printf '[dry-run]'; printf ' %q' "$@"; printf '\n'; } || "$@"; }
write_file() { [[ "$DRY_RUN" -eq 1 ]] && { echo "[dry-run] write $1"; cat >/dev/null; } || cat > "$1"; }
if [[ "$DRY_RUN" -eq 0 && "$EUID" -ne 0 ]]; then echo "ERROR: run with sudo (or --dry-run)" >&2; exit 1; fi

echo "=== D.A.V.E. Jetson Orin Nano Arm Auto-Deployment (dry_run=$DRY_RUN, start_now=$START_NOW, user=$RUN_USER) ==="
if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] ip addr replace $JETSON_IP dev $ETH_IFACE && ip link set $ETH_IFACE up"
else
    ip addr replace "$JETSON_IP" dev "$ETH_IFACE" 2>/dev/null || true
    ip link set "$ETH_IFACE" up || true
fi
run su - "$RUN_USER" -c "cd '$WS_DIR' && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select arm_interfaces rover_description arm_controller"

# launcher wrapper invoked by systemd (runs as RUN_USER; static IP handled by root ExecStartPre)
write_file "/usr/local/bin/dave-arm-jetson.sh" <<EOF
#!/usr/bin/env bash
set -eo pipefail
[[ -f "$REPO_ROOT/fastdds_profiles.xml" ]] && export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_ROOT/fastdds_profiles.xml"
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
ros2 run arm_controller arm_coordinator &
COORD_PID=\$!
ros2 run arm_controller arm_hw_bridge --ros-args -p backend:=udp &
BRIDGE_PID=\$!
trap 'kill \$COORD_PID \$BRIDGE_PID 2>/dev/null || true' EXIT INT TERM
wait -n \$COORD_PID \$BRIDGE_PID
EOF
run chmod +x /usr/local/bin/dave-arm-jetson.sh

write_file "/etc/systemd/system/dave-arm-jetson.service" <<EOF
[Unit]
Description=D.A.V.E. Jetson Arm Coordinator and BeagleBone UDP Bridge
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$RUN_USER
ExecStartPre=+/bin/sh -c 'ip addr replace $JETSON_IP dev $ETH_IFACE 2>/dev/null || true; ip link set $ETH_IFACE up || true'
ExecStart=/usr/local/bin/dave-arm-jetson.sh
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

run systemctl daemon-reload
run systemctl enable dave-arm-jetson.service
if [[ "$START_NOW" -eq 1 ]]; then
    run systemctl restart dave-arm-jetson.service
else
    echo "Service installed & enabled for boot (run 'sudo systemctl start dave-arm-jetson' or pass --start)."
fi
echo "Verify: systemctl status dave-arm-jetson && ping -c 2 192.168.1.50"
