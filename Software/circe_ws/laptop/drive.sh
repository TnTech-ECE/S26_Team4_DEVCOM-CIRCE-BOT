#!/usr/bin/env bash
# Drive CIRCE with the arrow keys from this laptop over the Ethernet cable.
#   ~/circe_ws/laptop/drive.sh
# Runs pi/drive.sh on the Pi over ssh (starts the base there if needed); nothing ROS runs
# here, so it works before setup.sh too. Windows / no alias:
#   ssh -t devcom@192.168.50.2 circe_ws/pi/drive.sh

HOST="${CIRCE_HOST:-circe}"     # ssh alias from laptop/ssh_config (192.168.50.2)
# No alias installed (install_ssh_config.sh not run): use the address directly.
if [ "$HOST" = circe ] && ssh -G circe 2>/dev/null | grep -qx 'hostname circe'; then
    HOST=devcom@192.168.50.2
fi

if ! ping -c 1 -W 2 192.168.50.2 > /dev/null 2>&1 && [ "${CIRCE_HOST:-circe}" = circe ]; then
    echo "192.168.50.2 (the Pi) does not answer on the cable. Plugged in, Pi on?" >&2
    echo "  ip -br addr   should show 192.168.50.1 on the laptop's Ethernet port." >&2
    exit 1
fi

exec ssh -t "$HOST" circe_ws/pi/drive.sh "$@"
