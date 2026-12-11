#!/usr/bin/env python3
"""Teensy USB bridge. Also included by circe_bringup.launch.py (use_teensy:=true)."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('circe_teensy')) / 'config' / 'teensy_bridge.yaml'

    return LaunchDescription([
        Node(
            package='circe_teensy',
            executable='teensy_bridge.py',
            name='teensy_bridge',
            output='screen',
            parameters=[str(config)],
        ),
    ])
