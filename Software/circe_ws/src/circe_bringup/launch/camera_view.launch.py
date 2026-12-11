#!/usr/bin/env python3
"""Look at the D456 in RViz with the rover off: depth points, IMU attitude, terrain grid,
and the Nav2 local costmap built from it.

    ros2 launch circe_bringup camera_view.launch.py
    ... use_terrain:=false          # camera + IMU only
    ... use_costmap:=false          # terrain grid only, no Nav2 costmap
    ... use_rviz:=false             # headless; open rviz/camera_view.rviz on a laptop

Starts the URDF, the camera (lidar off), imu_fusion -> /imu/data, and
terrain_node -> /terrain/grid. No rover driver or EKF, so a static odom -> base_link
stands in, as in bench_mode. terrain_node takes roll/pitch from /imu/attitude, so
tilting the robot by hand still shows up in the grid. terrain_impl:=python runs the
original terrain_node.py instead of the C++ build.

use_costmap runs Nav2's standalone costmap node with nav2_params.yaml's local_costmap
settings, so /local_costmap/costmap is what the controller would plan against. With no
lidar here the obstacle layer stays empty: the costmap is the terrain layer + inflation.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def _include(package, launch_file, condition=None, arguments=None):
    """Include a launch file in a scoped GroupAction (see circe_bringup.launch.py)."""
    return GroupAction(
        condition=condition,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(Path(get_package_share_directory(package),
                             'launch', launch_file))),
                launch_arguments=(arguments or {}).items(),
            ),
        ],
    )


def generate_launch_description():
    rviz_config = Path(get_package_share_directory('circe_bringup'),
                       'rviz', 'camera_view.rviz')
    assert rviz_config.is_file(), f'missing RViz config: {rviz_config}'
    nav2_params = Path(get_package_share_directory('circe_nav'), 'config', 'nav2_params.yaml')
    assert nav2_params.is_file(), f'missing Nav2 params: {nav2_params}'
    use_costmap = IfCondition(AndSubstitution(
        LaunchConfiguration('use_terrain'), LaunchConfiguration('use_costmap')))

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_terrain', default_value='true',
            description='Run terrain_node and show /terrain/grid'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz on this machine'),
        DeclareLaunchArgument(
            'use_costmap', default_value='true',
            description='Run the Nav2 local costmap on /terrain/grid (needs use_terrain)'),
        DeclareLaunchArgument(
            'terrain_impl', default_value='cpp', choices=['cpp', 'python'],
            description='terrain_node build: cpp, or the original terrain_node.py'),

        # robot_state_publisher + joint_state_publisher + RViz.
        _include('circe_description', 'display.launch.py', arguments={
            'rvizconfig': str(rviz_config),
            'use_rviz': LaunchConfiguration('use_rviz'),
        }),

        # Never on the real robot: it fights the EKF.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_view_odom_to_base_link',
            arguments=['--frame-id', 'odom', '--child-frame-id', 'base_link'],
        ),

        _include('circe_bringup', 'sensors.launch.py', arguments={
            'use_lidar': 'false',
            'use_camera': 'true',
            'use_imu': 'true',
            'imu_source': 'd456',
        }),

        _include('circe_perception', 'terrain.launch.py',
                 condition=IfCondition(LaunchConfiguration('use_terrain')),
                 arguments={'use_scan_filter': 'false',
                            'terrain_impl': LaunchConfiguration('terrain_impl'),
                            # imu_fusion's 10 Hz copy (see circe_bringup.launch.py).
                            'imu_topic': '/imu/attitude'}),

        # Same node path as inside controller_server, so nav2_params.yaml's
        # local_costmap: local_costmap: block applies and topics are /local_costmap/*.
        Node(
            package='nav2_costmap_2d',
            executable='nav2_costmap_2d',
            name='local_costmap',
            namespace='local_costmap',
            output='screen',
            parameters=[str(nav2_params)],
            condition=use_costmap,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_costmap',
            output='screen',
            parameters=[{'autostart': True,
                         'node_names': ['local_costmap/local_costmap'],
                         # The standalone costmap node never answers the bond, so
                         # the manager aborts after 4 s; 0 skips bonding (as for SLAM).
                         'bond_timeout': 0.0}],
            condition=use_costmap,
        ),
    ])
