#!/usr/bin/env bash
# idempotent BeagleBone AI-64 (ORC-CTRL-COMP cape) deployment script:
# configures Ethernet (192.168.1.50/24), SocketCAN can0 (Drive 500k) + can1 (Arm 1M),
# installs /opt/dave/arm_hw_daemon + arm_config.yaml, and enables systemd services on boot.
# usage: sudo ./deploy/setup_beaglebone.sh [--dry-run] [--start] [--arm-iface can1] [--eth-iface eth0]
set -euo pipefail

DRY_RUN=0; START_NOW=0  # opt-in start so deploying during wiring never energizes motors unexpectedly
ARM_IFACE="can1"; DRIVE_IFACE="can0"; ETH_IFACE="eth0"; BB_IP="192.168.1.50/24"
INSTALL_DIR="/opt/dave/arm_hw_daemon"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --dry-run) DRY_RUN=1; shift ;;
        --start) START_NOW=1; shift ;;
        --arm-iface) ARM_IFACE="$2"; shift 2 ;;
        --eth-iface) ETH_IFACE="$2"; shift 2 ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done

run() { [[ "$DRY_RUN" -eq 1 ]] && { printf '[dry-run]'; printf ' %q' "$@"; printf '\n'; } || "$@"; }
write_file() { [[ "$DRY_RUN" -eq 1 ]] && { echo "[dry-run] write $1"; cat >/dev/null; } || cat > "$1"; }
if [[ "$DRY_RUN" -eq 0 && "$EUID" -ne 0 ]]; then echo "ERROR: run with sudo (or --dry-run)" >&2; exit 1; fi

echo "=== D.A.V.E. BeagleBone AI-64 Auto-Deployment (dry_run=$DRY_RUN, start_now=$START_NOW) ==="
run mkdir -p "$INSTALL_DIR"
run cp "$REPO_ROOT"/beaglebone/arm_hw_daemon/*.py "$INSTALL_DIR/"
run cp "$REPO_ROOT/ros2_ws/src/rover_description/config/arm_config.yaml" "$INSTALL_DIR/arm_config.yaml"
run chmod +x "$INSTALL_DIR/arm_daemon.py" "$INSTALL_DIR/bench_check.py"

# boot helper: static Ethernet + dual SocketCAN (can0 500k Drive, can1 1M Arm/Subsystems)
write_file "$INSTALL_DIR/bringup_interfaces.sh" <<EOF
#!/usr/bin/env bash
set -euo pipefail
ip addr replace $BB_IP dev $ETH_IFACE 2>/dev/null || true
ip link set $ETH_IFACE up || true
ip link set $DRIVE_IFACE down 2>/dev/null || true
ip link set $DRIVE_IFACE up type can bitrate 500000 restart-ms 100 || true
ip link set $ARM_IFACE down 2>/dev/null || true
ip link set $ARM_IFACE up type can bitrate 1000000 restart-ms 100 || true
EOF
run chmod +x "$INSTALL_DIR/bringup_interfaces.sh"

write_file "/etc/systemd/system/dave-can-setup.service" <<EOF
[Unit]
Description=D.A.V.E. BeagleBone Ethernet and Dual SocketCAN Setup
After=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=$INSTALL_DIR/bringup_interfaces.sh

[Install]
WantedBy=multi-user.target
EOF

write_file "/etc/systemd/system/dave-arm-daemon.service" <<EOF
[Unit]
Description=D.A.V.E. BeagleBone 200 Hz Arm Hardware Daemon
After=dave-can-setup.service
Requires=dave-can-setup.service

[Service]
Type=simple
WorkingDirectory=$INSTALL_DIR
ExecStart=/usr/bin/python3 $INSTALL_DIR/arm_daemon.py --config $INSTALL_DIR/arm_config.yaml --can-iface $ARM_IFACE
Restart=always
RestartSec=1

[Install]
WantedBy=multi-user.target
EOF

run systemctl daemon-reload
run systemctl enable dave-can-setup.service dave-arm-daemon.service
run systemctl restart dave-can-setup.service
if [[ "$START_NOW" -eq 1 ]]; then
    run systemctl restart dave-arm-daemon.service
else
    echo "Service installed & enabled for boot (run 'sudo systemctl start dave-arm-daemon' or pass --start)."
fi
echo "Verify: systemctl status dave-arm-daemon && ip -details link show $ARM_IFACE"
echo "Note: ensure BeagleBone AI-64 device tree enables MCAN5/6, I2C2 (PCA9685), UART1 (GNSS), and P8.16/P8.23/P8.27."
