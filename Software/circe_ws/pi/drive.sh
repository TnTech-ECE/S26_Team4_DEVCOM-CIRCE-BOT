#!/usr/bin/env bash
# Drive CIRCE with the arrow keys. Run it on the Pi, normally from a laptop on the
# Ethernet cable (works from any OS with ssh; the laptop needs no ROS):
#
#   ssh -t circe circe_ws/pi/drive.sh            # alias circe = devcom@192.168.50.2
#   ssh -t devcom@192.168.50.2 circe_ws/pi/drive.sh
#   ~/circe_ws/laptop/drive.sh                   # same thing, from a Linux laptop
#
# The -t matters: without a terminal the arrow keys never reach the Pi.
#
# If the motor driver is not running yet, this starts the base (rover.launch.py: robot
# model + motor driver, ~5 s), waits for /odometry/wheels, then starts key_teleop.py.
# On quit (q / Ctrl-C) or a dropped cable it stops the rover, and stops the base again
# only if it started it here. If circe_bringup is already running, it just drives.
#
# Extra arguments go to key_teleop.py, e.g.   drive.sh --ros-args -p speed:=0.2

set -o pipefail

if [ ! -t 0 ]; then
    echo "No terminal: run it as  ssh -t circe circe_ws/pi/drive.sh  (note the -t)." >&2
    exit 1
fi

# ssh with a command skips most of ~/.bashrc, so set the ROS environment here
# (same values as ~/.bashrc and /etc/environment).
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$HOME/circe_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds/rover.xml
export ROS_DOMAIN_ID=42

DRIVER='lib/roverrobotics_driver/roverrobotics_driver'
LOG="$HOME/.ros/drive_base.log"
BASE_PGID=

stop_base() {
    if [ -n "$BASE_PGID" ]; then
        echo "Stopping the base this script started..."
        kill -INT -- "-$BASE_PGID" 2>/dev/null
        for _ in $(seq 50); do
            kill -0 -- "-$BASE_PGID" 2>/dev/null || break
            sleep 0.2
        done
        kill -KILL -- "-$BASE_PGID" 2>/dev/null
        BASE_PGID=
    fi
}
trap stop_base EXIT
trap 'exit 130' INT TERM HUP

if pgrep -f "$DRIVER" > /dev/null; then
    echo "Motor driver already running: driving with it."
else
    if [ ! -e /dev/rover-control ]; then
        echo "No /dev/rover-control: the motor controller is not on USB." >&2
        echo "  Rover powered on? E-stop released? (after a release wait ~10 s)" >&2
        exit 1
    fi
    echo "Starting the base (robot model + motor driver). Log: $LOG"
    mkdir -p "$(dirname "$LOG")"
    setsid ros2 launch circe_bringup rover.launch.py > "$LOG" 2>&1 < /dev/null &
    BASE_PGID=$!
    if ! ros2 run circe_bringup wait_for.py --label drive --timeout 40 \
            --topic true /odometry/wheels \
            --hint "The motor driver did not come up. Last lines of $LOG:" ; then
        tail -n 15 "$LOG" >&2
        exit 1
    fi
fi

ros2 run circe_control key_teleop.py "$@"
