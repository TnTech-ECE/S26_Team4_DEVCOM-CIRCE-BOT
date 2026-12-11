#!/usr/bin/env bash
# Let any laptop plug into the Pi's Ethernet port and get 192.168.50.1 by itself.
#
#   sudo ~/circe_ws/pi/install_dhcp.sh             # install or update, enable, start
#   ~/circe_ws/pi/install_dhcp.sh --dry-run        # print what would change (no sudo)
#   sudo ~/circe_ws/pi/install_dhcp.sh --undo      # stop, disable, remove
#
# Four parts:
#   1. NetworkManager profile circe-direct: the Pi is 192.168.50.2/24 on eth0. Created
#      if missing; left alone if it exists (only checked).
#   2. 90-circe-eth0.conf -> /etc/NetworkManager/conf.d/: keep that address on eth0 even
#      with no cable in, so the DHCP server and ROS (Cyclone DDS) have eth0 from boot and
#      the order of plugging in and launching doesn't matter.
#   3. circe-dhcp.service: dnsmasq on eth0 only, handing out exactly one address,
#      192.168.50.1, 2 min lease, no gateway and no DNS (the laptop keeps its internet on
#      Wi-Fi). Config circe-dhcp.conf -> /etc/circe/, unit -> /etc/systemd/system/.
#   4. circe-dhcp-reset.service (script -> /usr/local/sbin/): restarts circe-dhcp, which
#      clears the lease, each time the cable is unplugged, so a different laptop (Linux,
#      Windows or macOS) plugged in next gets 192.168.50.1 at once, not after 2 min.
# Re-run after editing any of these files here.
#
# The comm_url for CirceSoft is then always ws://192.168.50.1:8000/ws, whatever laptop is
# plugged in. Laptop side: CIRCESOFT_LAPTOP_SETUP.txt step 3a.
#
# NEVER plug the Pi's Ethernet into a building or school network while the service runs:
# it would hand out addresses to other machines. Turn it off first:
#   sudo systemctl disable --now circe-dhcp

set -euo pipefail

HERE=$(dirname "$(readlink -f "$0")")
CONF_SRC=$HERE/circe-dhcp.conf
UNIT_SRC=$HERE/circe-dhcp.service
CONF_DST=/etc/circe/circe-dhcp.conf
UNIT_DST=/etc/systemd/system/circe-dhcp.service
RESET_SRC=$HERE/circe-dhcp-reset
RESET_UNIT_SRC=$HERE/circe-dhcp-reset.service
RESET_DST=/usr/local/sbin/circe-dhcp-reset
RESET_UNIT_DST=/etc/systemd/system/circe-dhcp-reset.service
NM_SRC=$HERE/90-circe-eth0.conf
NM_DST=/etc/NetworkManager/conf.d/90-circe-eth0.conf
LEASES=/var/lib/misc/circe-dhcp.leases
PROFILE=circe-direct
PI_ADDR=192.168.50.2/24

MODE=install
case "${1:-}" in
    "") ;;
    --dry-run) MODE=dry ;;
    --undo) MODE=undo ;;
    *) echo "usage: $0 [--dry-run|--undo]" >&2; exit 2 ;;
esac

if [ "$MODE" != dry ] && [ "$(id -u)" != 0 ]; then
    echo "run with sudo (or --dry-run to only look)" >&2
    exit 1
fi

run() {
    if [ "$MODE" = dry ]; then echo "would run: $*"; else "$@"; fi
}

if [ "$MODE" = undo ]; then
    systemctl disable --now circe-dhcp-reset 2>/dev/null || true
    systemctl disable --now circe-dhcp 2>/dev/null || true
    rm -f "$UNIT_DST" "$CONF_DST" "$LEASES" "$RESET_DST" "$RESET_UNIT_DST" "$NM_DST"
    rmdir /etc/circe 2>/dev/null || true
    systemctl daemon-reload
    nmcli general reload conf 2>/dev/null || true
    echo "eth0 drops its address again when the cable is out (from the next reboot)."
    echo "circe-dhcp removed. The Pi keeps 192.168.50.2 (profile $PROFILE); laptops on the"
    echo "cable now need a fixed 192.168.50.1 again. To drop the profile too:"
    echo "  sudo nmcli con delete $PROFILE"
    exit 0
fi

for f in "$CONF_SRC" "$UNIT_SRC" "$RESET_SRC" "$RESET_UNIT_SRC" "$NM_SRC"; do
    [ -f "$f" ] || { echo "missing $f" >&2; exit 1; }
done
if [ ! -x /usr/sbin/dnsmasq ]; then
    echo "dnsmasq not found: sudo apt install dnsmasq-base" >&2
    exit 1
fi
if ! dnsmasq --test --conf-file="$CONF_SRC" > /dev/null 2>&1; then
    dnsmasq --test --conf-file="$CONF_SRC" >&2 || true
    echo "$CONF_SRC has errors; nothing changed" >&2
    exit 1
fi

# 1. The Pi's own address on the cable.
if nmcli -t -f NAME con show | grep -qx "$PROFILE"; then
    have=$(nmcli -g ipv4.addresses con show "$PROFILE")
    method=$(nmcli -g ipv4.method con show "$PROFILE")
    if [ "$have" = "$PI_ADDR" ] && [ "$method" = manual ]; then
        echo "ok: profile $PROFILE gives eth0 $PI_ADDR"
    else
        echo "WARNING: profile $PROFILE has ipv4.method=$method addresses=$have," >&2
        echo "  expected manual $PI_ADDR. Not changed; circe-dhcp needs the Pi on 192.168.50.0/24." >&2
    fi
else
    echo "creating profile $PROFILE ($PI_ADDR on eth0)"
    run nmcli con add type ethernet ifname eth0 con-name "$PROFILE" \
        ipv4.method manual ipv4.addresses "$PI_ADDR" ipv6.method link-local \
        connection.autoconnect yes connection.autoconnect-priority 10
fi

# 2. Keep that address with no cable in. Only eth0 is touched: wlan0 (and a Tailscale
#    session over it) is left alone. If NetworkManager won't bring the profile up without
#    a cable until it restarts, the reboot at the end of the output does it.
run install -o root -g root -m 0644 "$NM_SRC" "$NM_DST"
run nmcli general reload conf
if [ "$MODE" != dry ] && ! ip -4 -br addr show eth0 | grep -q "${PI_ADDR%/*}"; then
    nmcli --wait 10 con up "$PROFILE" ifname eth0 > /dev/null 2>&1 || true
fi

# 3. The DHCP service, and 4. its lease reset on unplug.
run install -d -o root -g root -m 0755 /etc/circe
run install -o root -g root -m 0644 "$CONF_SRC" "$CONF_DST"
run install -o root -g root -m 0644 "$UNIT_SRC" "$UNIT_DST"
run install -o root -g root -m 0755 "$RESET_SRC" "$RESET_DST"
run install -o root -g root -m 0644 "$RESET_UNIT_SRC" "$RESET_UNIT_DST"
run systemctl daemon-reload
run systemctl enable circe-dhcp circe-dhcp-reset
run systemctl restart circe-dhcp
run systemctl restart circe-dhcp-reset

if [ "$MODE" = dry ]; then
    exit 0
fi
sleep 1
if systemctl is-active --quiet circe-dhcp && systemctl is-active --quiet circe-dhcp-reset; then
    echo "circe-dhcp running: a laptop on the cable gets 192.168.50.1"
    echo "circe-dhcp-reset running: unplugging the cable frees the address for the next laptop"
    if ip -4 -br addr show eth0 | grep -q "${PI_ADDR%/*}"; then
        echo "ok: eth0 has ${PI_ADDR%/*} (with or without a cable)"
    else
        echo "NOTE: eth0 has no ${PI_ADDR%/*} yet (no cable). Reboot once to apply"
        echo "      90-circe-eth0.conf; after that eth0 keeps it with no cable in."
    fi
    echo "check:  journalctl -u circe-dhcp -n 20     (DHCPACK(eth0) 192.168.50.1 after plugging in)"
    echo "Never plug the Pi's Ethernet into a building network while it runs."
else
    echo "circe-dhcp or circe-dhcp-reset failed to start:" >&2
    journalctl -u circe-dhcp -u circe-dhcp-reset -n 20 --no-pager >&2
    exit 1
fi
