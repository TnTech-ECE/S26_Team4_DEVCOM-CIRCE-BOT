#!/usr/bin/env python3
"""RPLidar A1 plugged straight into this laptop, shown in RViz. No Pi or rover needed.

    ros2 launch ~/lidar_outside/lidar_outside.launch.py
    ... serial_port:=/dev/ttyUSB1   # if the lidar isn't /dev/ttyUSB0
    ... use_rviz:=false             # driver only

Needs only sllidar_ros2 built and lidar_outside.rviz next to this file. Publishes the
full sweep on /scan in lidar_link. Driver settings match circe_bringup/config/lidar_a1.yaml,
except for the port: the laptop has no /dev/rplidar udev rule.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = Path(__file__).resolve().with_suffix('').with_suffix('.rviz')
    assert rviz_config.is_file(), f'missing RViz config: {rviz_config}'

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Serial port of the lidar'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz'),

        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='rplidar_a1',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('serial_port'),
                'serial_baudrate': 115200,  # A1 rate (driver default 1000000 is wrong)
                'frame_id': 'lidar_link',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
                'scan_frequency': 10.0,
            }],
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', str(rviz_config)],
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])
