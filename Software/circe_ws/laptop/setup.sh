#!/usr/bin/env bash
# One-time laptop setup for viewing CIRCE in RViz. Needs Ubuntu 24.04 + ROS 2 Jazzy and
# internet (for apt). Full steps: LAPTOP_SETUP.txt.
#
#   ~/circe_ws/laptop/setup.sh
#
# Builds only what RViz needs to draw the robot; nothing here talks to the rover.
# Safe to re-run (e.g. after copying a newer circe_ws from the Pi).

set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "ROS 2 Jazzy is not installed (/opt/ros/jazzy). Install ros-jazzy-desktop first" >&2
    echo "(LAPTOP_SETUP.txt step 1), then run this again." >&2
    exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

# Cyclone DDS (must match the Pi), the IMU and Nav2 RViz plugins, the D456 meshes,
# rqt robot monitor (the Pi's /diagnostics_agg), colcon.
# apt-get update first: a stale package list asks for old versions that are gone (404).
sudo apt-get update
sudo apt-get install -y \
    ros-dev-tools \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-rviz-imu-plugin \
    ros-jazzy-nav2-rviz-plugins \
    ros-jazzy-realsense2-description \
    ros-jazzy-rqt-robot-monitor \
    python3-websockets python3-protobuf

# Bigger socket receive buffer: Ubuntu's 208 KB is smaller than one global costmap.
echo 'net.core.rmem_max=8388608' | sudo tee /etc/sysctl.d/60-circe-dds.conf > /dev/null
sudo sysctl -q -p /etc/sysctl.d/60-circe-dds.conf

# If ufw is on, let the Pi in on the cable and on Wi-Fi (DDS over UDP; CIRCE_WIFI=1) and
# CirceSoft in on port 8000. The Pi's Wi-Fi address can change: then re-run with
# CIRCE_PI_IP=<new address>, or  sudo ufw allow from <new address>.
if command -v ufw > /dev/null && sudo ufw status | grep -q '^Status: active'; then
    sudo ufw allow from 192.168.50.0/24 comment 'CIRCE rover cable'
    sudo ufw allow from "${CIRCE_PI_IP:-10.104.132.133}" comment 'CIRCE rover Wi-Fi'
    sudo ufw allow 8000/tcp comment 'CirceSoft'
fi

# Only the two packages the robot model loads meshes from. view_*.sh read their .rviz
# files straight from src/, so nothing else needs building.
cd "$WS"
colcon build --packages-select circe_description roverrobotics_description \
    --cmake-args -DBUILD_TESTING=OFF

echo
echo "Done. Next (LAPTOP_SETUP.txt step 4): start the robot on the Pi, plug in the cable, then"
echo "  CIRCE_CABLE=1 $WS/laptop/view_robot.sh"
echo "or over the same Wi-Fi (Pi launched with pi/cyclonedds_wifi.xml):"
echo "  CIRCE_WIFI=1 $WS/laptop/view_robot.sh"
