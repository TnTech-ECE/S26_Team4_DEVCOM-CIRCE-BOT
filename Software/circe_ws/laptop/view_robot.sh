#!/usr/bin/env bash
# Open the full-stack view in RViz on this laptop: map, scans, terrain grid, costmaps,
# plans, IMU attitude, and the Nav2 panel and goal tools. Start the robot on the Pi first:
#   ros2 launch circe_bringup circe_bringup.launch.py
# Depth points are in the Camera group but off; tick them only on a strong link.

set -eo pipefail

# shellcheck disable=SC1091
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

check_topic /scan circe_bringup.launch.py

# Straight from src/: circe_nav itself is not built on the laptop (setup.sh).
exec rviz2 -d "$WS/src/circe_nav/rviz/nav2_view.rviz"
