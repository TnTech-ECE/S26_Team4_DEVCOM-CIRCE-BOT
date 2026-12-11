#!/bin/bash
# Install circe_usb_reset so the robot user can run it without a password, and the
# circe-usb-watch service that runs it by itself when the motor controller comes back
# stuck after an e-stop.
#
#   sudo ~/circe_ws/src/circe_bringup/scripts/install_usb_reset.sh [user]
#   sudo ~/circe_ws/src/circe_bringup/scripts/install_usb_reset.sh --no-watch [user]
#
# Copies (not symlinks) the script to /usr/local/sbin, owned by root and not writable by
# anyone else: a sudoers rule on a file the user can edit would hand out root. Re-run after
# changing circe_usb_reset. The sudoers rule allows only that one script.

set -eu
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }
WATCH=1
if [ "${1:-}" = --no-watch ]; then WATCH=0; shift; fi
USER_NAME=${1:-${SUDO_USER:-devcom}}
HERE=$(dirname "$(readlink -f "$0")")
SRC=$HERE/circe_usb_reset
DST=/usr/local/sbin/circe_usb_reset
RULE=/etc/sudoers.d/circe-usb-reset

install -o root -g root -m 0755 "$SRC" "$DST"
TMP=$(mktemp)
echo "$USER_NAME ALL=(root) NOPASSWD: $DST" > "$TMP"
visudo -cf "$TMP" > /dev/null
install -o root -g root -m 0440 "$TMP" "$RULE"
rm -f "$TMP"
echo "installed $DST and $RULE (user $USER_NAME)"
echo "test:  sudo -n $DST status"

if [ "$WATCH" = 1 ]; then
    install -o root -g root -m 0755 "$HERE/circe_usb_watch" /usr/local/sbin/circe_usb_watch
    install -o root -g root -m 0644 "$HERE/../udev/circe-usb-watch.service" \
        /etc/systemd/system/circe-usb-watch.service
    systemctl daemon-reload
    systemctl enable circe-usb-watch.service > /dev/null 2>&1
    systemctl restart circe-usb-watch.service
    sleep 2
    if systemctl is-active --quiet circe-usb-watch.service; then
        echo "circe-usb-watch running:  journalctl -u circe-usb-watch -f"
        journalctl -u circe-usb-watch -n 3 --no-pager -o cat | sed 's/^/  /'
    else
        echo "circe-usb-watch did NOT start:"
        systemctl --no-pager status circe-usb-watch.service | tail -5
    fi
else
    systemctl disable --now circe-usb-watch.service 2>/dev/null || true
    echo "circe-usb-watch not installed (--no-watch); reset by hand with circe_usb_reset"
fi
echo "lidar side (restarts a stale lidar driver after a reset): sudo ~/circe_ws/pi/lidar_motor_hold.sh"
