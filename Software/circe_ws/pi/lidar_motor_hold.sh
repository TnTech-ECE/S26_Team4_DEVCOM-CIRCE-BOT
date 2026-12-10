#!/usr/bin/env bash
# Keep the RPLidar A1 motor stopped unless a driver (sllidar_node) is using it.
#
#   sudo ./lidar_motor_hold.sh             # install + start now
#   sudo ./lidar_motor_hold.sh --dry-run   # print what would change
#   sudo ./lidar_motor_hold.sh --undo      # remove (motor spins whenever powered again)
#
# Installs from circe_bringup/udev: the udev rule (starts the service when /dev/rplidar
# appears), the service, and the holder script. See rplidar-motor-hold for why holding
# the port open is the only way to keep this lidar's motor stopped.

set -euo pipefail

MODE=apply
case "${1:-}" in
    --undo) MODE=undo ;;
    --dry-run) MODE=dry ;;
    '') ;;
    *) echo "usage: sudo $0 [--dry-run|--undo]" >&2; exit 2 ;;
esac
[[ $EUID -eq 0 ]] || { echo "run with sudo" >&2; exit 1; }

SRC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../src/circe_bringup/udev" && pwd)
RULE=/etc/udev/rules.d/60-rplidar.rules
UNIT=/etc/systemd/system/rplidar-motor-hold.service
BIN=/usr/local/bin/rplidar-motor-hold

run() {
    if [[ $MODE == dry ]]; then echo "  would run: $*"; else "$@"; fi
}

case $MODE in
apply|dry)
    run install -m 0755 "$SRC/rplidar-motor-hold" "$BIN"
    run install -m 0644 "$SRC/rplidar-motor-hold.service" "$UNIT"
    run install -m 0644 "$SRC/60-rplidar.rules" "$RULE"
    run systemctl daemon-reload
    run udevadm control --reload-rules
    # "add" so SYSTEMD_WANTS starts the service for the lidar already plugged in.
    run udevadm trigger --action=add --subsystem-match=tty
    # A running holder keeps its old code until restarted (the trigger doesn't do it).
    run systemctl try-restart rplidar-motor-hold.service
    [[ $MODE == dry ]] && { echo "dry run: nothing changed"; exit 0; }
    sleep 2
    if systemctl is-active --quiet rplidar-motor-hold.service; then
        echo "rplidar-motor-hold is running: the lidar motor should be stopped"
    else
        echo "rplidar-motor-hold is not running (is the lidar plugged in?):"
        systemctl --no-pager status rplidar-motor-hold.service | tail -5 || true
    fi
    ;;
undo)
    systemctl stop rplidar-motor-hold.service 2>/dev/null || true
    rm -f "$UNIT" "$BIN"
    # Back to the plain rule: symlink + permissions only.
    sed -e 's/, TAG+="systemd", ENV{SYSTEMD_WANTS}+="rplidar-motor-hold.service"//' \
        "$SRC/60-rplidar.rules" > "$RULE"
    systemctl daemon-reload
    udevadm control --reload-rules
    echo "removed; the lidar motor will spin whenever it is powered"
    ;;
esac
