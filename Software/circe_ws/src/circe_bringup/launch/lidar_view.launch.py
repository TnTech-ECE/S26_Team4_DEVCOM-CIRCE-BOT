#!/usr/bin/env python3
"""Look at the RPLidar A1 in RViz with nothing else running.

    ros2 launch circe_bringup lidar_view.launch.py
    ... use_rviz:=false             # no RViz, driver and filter only

Starts sensors.launch.py with the camera and IMU off, so the driver settings and the
rear mask are the ones the robot uses. No URDF or TF: RViz's fixed frame is the scan's
own lidar_link, so the view is centred on the lidar and its X axis is bearing 0.

RViz shows /scan_raw, the full sweep. /scan (front 120 deg kept, scan_sector_filter.yaml) is there to toggle on.

DDS runs on loopback only, so this works with no network and can't mix with a Pi on the
same domain. ros2 CLI tools in another terminal see nothing unless they export the same
CYCLONEDDS_URI and ROS_AUTOMATIC_DISCOVERY_RANGE.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ~/cyclonedds.xml pins DDS to the Wi-Fi interface. With no network every node dies at
# startup ("does not match an available interface"), and nothing here needs one.
LOOPBACK_DDS = ('<CycloneDDS><Domain Id="any"><General><Interfaces>'
                '<NetworkInterface name="lo" multicast="true"/>'
                '</Interfaces></General></Domain></CycloneDDS>')


def generate_launch_description():
    share = Path(get_package_share_directory('circe_bringup'))
    rviz_config = share / 'rviz' / 'lidar_view.rviz'
    assert rviz_config.is_file(), f'missing RViz config: {rviz_config}'

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz on this machine'),

        SetEnvironmentVariable('CYCLONEDDS_URI', LOOPBACK_DDS),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'sensors.launch.py')),
            launch_arguments={
                'use_lidar': 'true',
                'use_camera': 'false',
                'use_imu': 'false',
            }.items(),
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
