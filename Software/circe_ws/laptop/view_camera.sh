#!/usr/bin/env bash
# Open the D456 viewer (depth points, IMU attitude, terrain grid) in RViz on this laptop.
# Start the camera on the Pi first:
#   ros2 launch circe_bringup camera_view.launch.py use_rviz:=false

set -eo pipefail

# shellcheck disable=SC1091
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

check_topic /camera/camera/depth/image_rect_raw camera_view.launch.py

# Straight from src/: circe_bringup itself is not built on the laptop (setup.sh).
exec rviz2 -d "$WS/src/circe_bringup/rviz/camera_view.rviz"
