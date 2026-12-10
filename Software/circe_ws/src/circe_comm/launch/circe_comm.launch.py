#!/usr/bin/env python3
"""
CirceSoft link on its own.

    ros2 launch circe_comm circe_comm.launch.py                          # laptop on the cable
    ros2 launch circe_comm circe_comm.launch.py url:=ws://<laptop>:8000/ws  # any other laptop

circe_bringup includes this with use_comm:=true (comm_url:=... to override). The program
takes command-line options rather than ROS parameters; the common ones are launch arguments
here, and `ros2 run circe_comm circebot_comm.py --help` lists them all.

Waypoints go to circe_nav's cable_mission (cable_mission/navigate), which splits them into
legs and runs the cable spool: its leg length, handoff and cable reserve are the mission_*
arguments of navigation.launch.py / circe_bringup.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name):
        return LaunchConfiguration(name)

    return LaunchDescription([
        DeclareLaunchArgument(
            'url', default_value='ws://192.168.50.1:8000/ws',
            description='WebSocket address of CirceSoft. The default is the laptop on the '
                        'direct cable; Pi-only test with ground_echo: ws://127.0.0.1:8000/ws'),
        DeclareLaunchArgument('hz', default_value='20.0', description='telemetry rate'),
        DeclareLaunchArgument(
            'on_link_loss', default_value='continue', choices=['continue', 'cancel'],
            description='what a running mission does when CirceSoft goes quiet'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true when running against Gazebo'),
        Node(
            package='circe_comm',
            executable='circebot_comm.py',
            name='circebot_bridge',
            output='screen',
            arguments=['--url', arg('url'), '--hz', arg('hz'),
                       '--on-link-loss', arg('on_link_loss')],
            parameters=[{'use_sim_time': ParameterValue(arg('use_sim_time'), value_type=bool)}],
        ),
    ])
