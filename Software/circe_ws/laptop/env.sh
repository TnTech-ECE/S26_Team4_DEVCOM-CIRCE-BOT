# ROS environment for viewing CIRCE from this laptop. Sourced by view_robot.sh and
# view_camera.sh, or by hand:   CIRCE_CABLE=1 source ~/circe_ws/laptop/env.sh
# The domain and middleware must match the Pi's ~/.bashrc.
#
#   CIRCE_CABLE=1       direct Ethernet cable (field). Uses laptop/cyclonedds_cable.xml.
#   CIRCE_TAILSCALE=1   over Tailscale. The Pi must be launched with pi/cyclonedds_tailscale.xml.
#   CIRCE_WIFI=1        same Wi-Fi as the Pi, no Tailscale. The Pi must be launched with
#                       pi/cyclonedds_wifi.xml. CIRCE_PI_IP=... if the Pi's wlan0 address changed.
#   neither             whatever CYCLONEDDS_URI is already set.

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "ROS 2 Jazzy is not installed (/opt/ros/jazzy). See LAPTOP_SETUP.txt step 1." >&2
    return 1 2>/dev/null || exit 1
fi
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "$WS is not built yet: run $WS/laptop/setup.sh once (LAPTOP_SETUP.txt step 3)." >&2
    return 1 2>/dev/null || exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS

CIRCE_LINK=other
CIRCE_PI_WIFI_DEFAULT=10.104.132.133    # the Pi's wlan0 on EagleNet (DHCP; can change)
_modes=0
for _m in CIRCE_CABLE CIRCE_TAILSCALE CIRCE_WIFI; do
    [ "${!_m:-0}" = 1 ] && _modes=$((_modes + 1))
done
if [ "$_modes" -gt 1 ]; then
    echo "Set only one of CIRCE_CABLE=1, CIRCE_TAILSCALE=1, CIRCE_WIFI=1." >&2
    return 1 2>/dev/null || exit 1
elif [ "${CIRCE_CABLE:-0}" = 1 ]; then
    # Cyclone refuses to start if 192.168.50.1 is not on this laptop yet.
    if ! ip -4 -o addr show | grep -q ' inet 192\.168\.50\.1/'; then
        echo "This laptop does not have 192.168.50.1 yet." >&2
        echo "  Plug the cable into the Pi, wait 10 s, check:  ip -br addr" >&2
        echo "  Still missing: CIRCESOFT_LAPTOP_SETUP.txt, troubleshooting 'No 192.168.50.1'." >&2
        return 1 2>/dev/null || exit 1
    fi
    if ! ping -c 1 -W 2 192.168.50.2 > /dev/null 2>&1; then
        echo "WARNING: 192.168.50.2 (the Pi) does not answer ping. Is the Pi on?" >&2
    fi
    export CYCLONEDDS_URI="file://$WS/laptop/cyclonedds_cable.xml"
    CIRCE_LINK=cable
elif [ "${CIRCE_TAILSCALE:-0}" = 1 ]; then
    export CYCLONEDDS_URI="file://$WS/laptop/cyclonedds_tailscale.xml"
    CIRCE_LINK=tailscale
elif [ "${CIRCE_WIFI:-0}" = 1 ]; then
    export CIRCE_PI_IP="${CIRCE_PI_IP:-$CIRCE_PI_WIFI_DEFAULT}"
    # This laptop's address on the way to the Pi; cyclonedds_wifi.xml binds ROS to it.
    _route="$(ip -4 route get "$CIRCE_PI_IP" 2>/dev/null | head -n 1 || true)"
    _dev="$(sed -n 's/.* dev \([^ ]*\).*/\1/p' <<< "$_route")"
    CIRCE_WIFI_ADDR="$(sed -n 's/.* src \([0-9.]*\).*/\1/p' <<< "$_route")"
    if [ -z "$CIRCE_WIFI_ADDR" ]; then
        echo "No route from this laptop to the Pi at $CIRCE_PI_IP. Is Wi-Fi connected?" >&2
        return 1 2>/dev/null || exit 1
    fi
    case "$_dev" in
    tailscale*)
        echo "$CIRCE_PI_IP is reached over Tailscale ($_dev), not Wi-Fi. Use CIRCE_TAILSCALE=1." >&2
        return 1 2>/dev/null || exit 1 ;;
    esac
    export CIRCE_WIFI_ADDR
    if grep -q ' via ' <<< "$_route"; then
        echo "WARNING: $CIRCE_PI_IP is not on this laptop's Wi-Fi subnet ($_dev $CIRCE_WIFI_ADDR)." >&2
        echo "  Different networks usually block ROS; if RViz stays empty, use CIRCE_TAILSCALE=1." >&2
    fi
    if ! ping -c 1 -W 2 "$CIRCE_PI_IP" > /dev/null 2>&1; then
        echo "WARNING: $CIRCE_PI_IP (the Pi) does not answer ping." >&2
        echo "  Its Wi-Fi address may have changed. On the Pi:  ip -br addr show wlan0" >&2
        echo "  then:  CIRCE_WIFI=1 CIRCE_PI_IP=<that address> $WS/laptop/view_robot.sh" >&2
    fi
    echo "ROS over Wi-Fi: this laptop $CIRCE_WIFI_ADDR ($_dev) -> Pi $CIRCE_PI_IP" >&2
    export CYCLONEDDS_URI="file://$WS/laptop/cyclonedds_wifi.xml"
    CIRCE_LINK=wifi
    unset _route _dev
fi
unset _modes _m

# Warn (don't stop) if a Pi topic is missing:  check_topic /scan circe_bringup.launch.py
check_topic() {
    if ! ros2 topic list --no-daemon --spin-time 5 | grep -qx "$1"; then
        echo "WARNING: no $1 from the Pi. Is $2 running there?" >&2
        case "$CIRCE_LINK" in
        cable)
            echo "  On the Pi:  ip -br addr show eth0   (must show 192.168.50.2)" >&2
            echo "  On this laptop: a firewall may block UDP from 192.168.50.2" >&2
            echo "  (Ubuntu:  sudo ufw allow from 192.168.50.2)." >&2 ;;
        tailscale)
            echo "  Was the Pi launched with pi/cyclonedds_tailscale.xml?" >&2 ;;
        wifi)
            echo "  Was the Pi launched with pi/cyclonedds_wifi.xml? (rover.xml is cable only)" >&2
            echo "  Is $CIRCE_PI_IP still the Pi?  On the Pi:  ip -br addr show wlan0" >&2
            echo "  Laptop firewall (Ubuntu):  sudo ufw allow from $CIRCE_PI_IP" >&2
            echo "  The Wi-Fi may block device-to-device traffic: try CIRCE_TAILSCALE=1." >&2 ;;
        *)
            echo "  Not started with CIRCE_CABLE=1 / CIRCE_WIFI=1 / CIRCE_TAILSCALE=1:" >&2
            echo "  ROS may be on the wrong network." >&2 ;;
        esac
        echo "  Opening RViz anyway; it connects when the topics appear." >&2
    fi
}
