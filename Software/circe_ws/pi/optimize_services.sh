#!/usr/bin/env bash
# Turn off background services the rover doesn't need. The desktop stays.
#
#   sudo ./optimize_services.sh             # apply
#   sudo ./optimize_services.sh --dry-run   # print what would change
#   sudo ./optimize_services.sh --undo      # put everything back
#
# Kept on purpose: desktop (gdm/gnome), NetworkManager, wpa_supplicant, ssh, tailscale,
# avahi (.local names), snapd (Firefox/Thunderbird), timesyncd (clock sync for ROS),
# sysstat (cheap, `sar` history is useful when profiling), cpu-performance.service.
#
# None of these use much CPU while idle. What disabling them buys:
#   - no surprise load mid-run: apt, man-db, snap refresh, tracker reindexing the
#     workspace after every colcon build, apport writing crash reports when a node dies
#   - ModemManager stops probing new serial devices (Teensy, lidar) with AT commands
#   - ~100 MB of RAM back
# Packages are not upgraded automatically after this. Run `sudo apt upgrade` yourself
# between test days, not before a run.

set -euo pipefail

MODE=apply
case "${1:-}" in
    --undo) MODE=undo ;;
    --dry-run) MODE=dry ;;
    '') ;;
    *) echo "usage: sudo $0 [--dry-run|--undo]" >&2; exit 2 ;;
esac

if [[ $EUID -ne 0 ]]; then
    echo "run with sudo" >&2
    exit 1
fi
USER_NAME=${SUDO_USER:?run with sudo from your normal account, not a root shell}
USER_ID=$(id -u "$USER_NAME")
USER_HOME=$(getent passwd "$USER_NAME" | cut -d: -f6)

# Masked: started by sockets, udev, D-Bus or other units, so `disable` alone won't hold.
MASK=(
    cups.service cups.socket cups.path cups-browsed.service   # printing
    colord.service                    # printer/monitor colour profiles
    ModemManager.service              # cellular modems; probes serial ports
    bluetooth.service                 # no paired devices
    iio-sensor-proxy.service          # laptop accelerometer / light sensor
    switcheroo-control.service        # dual-GPU laptops
    apport.service apport-autoreport.path apport-autoreport.timer apport-forward.socket
    kerneloops.service                # crash reporting to Canonical
)

# Disabled: plain enable/disable is enough.
DISABLE=(
    lttng-sessiond.service            # ros2_tracing daemon; not used
    unattended-upgrades.service
    apt-daily.timer apt-daily-upgrade.timer
    update-notifier-download.timer update-notifier-motd.timer
    motd-news.timer fwupd-refresh.timer man-db.timer
    ua-timer.timer ubuntu-advantage.service   # Ubuntu Pro
)

# Desktop session (systemd --user) for $USER_NAME.
USER_MASK=(
    tracker-miner-fs-3.service        # GNOME file indexer; crawls build/ and install/
    obex.service                      # Bluetooth file transfer
)

# Desktop autostart entries hidden with a per-user override in ~/.config/autostart.
AUTOSTART_HIDE=(
    update-notifier.desktop           # update pop-ups and apt checks
    tracker-miner-fs-3.desktop
)

run() {
    if [[ $MODE == dry ]]; then
        echo "  would run: $*"
    else
        "$@" || echo "  (failed, continuing: $*)" >&2
    fi
}

# list-unit-files, not cat: cat fails on a masked unit, which would break --undo.
exists() { systemctl list-unit-files --no-legend "$1" 2>/dev/null | grep -q .; }

user_systemctl() {
    runuser -u "$USER_NAME" -- env XDG_RUNTIME_DIR="/run/user/$USER_ID" \
        DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/$USER_ID/bus" \
        systemctl --user "$@"
}

user_exists() { user_systemctl list-unit-files --no-legend "$1" 2>/dev/null | grep -q .; }

echo "== system services =="
for u in "${MASK[@]}"; do
    exists "$u" || { echo "  skip $u (not installed)"; continue; }
    echo "$u"
    if [[ $MODE == undo ]]; then run systemctl unmask "$u"
    else run systemctl mask --now "$u"; fi
done
for u in "${DISABLE[@]}"; do
    exists "$u" || { echo "  skip $u (not installed)"; continue; }
    echo "$u"
    if [[ $MODE == undo ]]; then run systemctl enable --now "$u"
    else run systemctl disable --now "$u"; fi
done
if [[ $MODE == undo ]]; then
    # Unmasking doesn't re-enable; turn the units that were enabled before back on.
    for u in cups.service cups.socket cups.path cups-browsed.service ModemManager.service \
             bluetooth.service switcheroo-control.service kerneloops.service \
             apport.service apport-autoreport.path apport-autoreport.timer \
             apport-forward.socket; do
        if exists "$u"; then run systemctl enable --now "$u"; fi
    done
fi

echo "== snap auto-refresh =="
if command -v snap &>/dev/null; then
    if [[ $MODE == undo ]]; then run snap refresh --unhold
    else run snap refresh --hold; fi
fi

echo "== desktop session ($USER_NAME) =="
for u in "${USER_MASK[@]}"; do
    user_exists "$u" || { echo "  skip $u (not installed)"; continue; }
    echo "$u"
    if [[ $MODE == undo ]]; then
        run user_systemctl unmask "$u"
        run user_systemctl enable "$u"
    else
        run user_systemctl mask --now "$u"
    fi
done

autostart_dir="$USER_HOME/.config/autostart"
for f in "${AUTOSTART_HIDE[@]}"; do
    [[ -f /etc/xdg/autostart/$f ]] || { echo "  skip $f (not installed)"; continue; }
    echo "$f"
    if [[ $MODE == undo ]]; then
        run rm -f "$autostart_dir/$f"
    else
        run runuser -u "$USER_NAME" -- mkdir -p "$autostart_dir"
        if [[ $MODE == dry ]]; then
            echo "  would write: $autostart_dir/$f (Hidden=true)"
        else
            runuser -u "$USER_NAME" -- sh -c \
                "{ cat /etc/xdg/autostart/$f; echo 'Hidden=true'; } > '$autostart_dir/$f'"
        fi
    fi
done

echo
case $MODE in
    dry)  echo "dry run: nothing changed" ;;
    undo) echo "restored; log out and back in (or reboot) for the desktop items" ;;
    *)    echo "done; reboot once so the desktop session starts without the hidden items" ;;
esac
