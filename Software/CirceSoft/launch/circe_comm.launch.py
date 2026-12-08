#!/usr/bin/env python3
"""
CirceSoft link on its own.

    ros2 launch circe_comm circe_comm.launch.py url:=ws://<laptop>:8000/ws

circe_bringup includes this with use_comm:=true comm_url:=... The program takes command-line
options rather than ROS parameters; the common ones are launch arguments here, and
`ros2 run circe_comm circebot_comm.py --help` lists them all.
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
            'url', default_value='ws://127.0.0.1:8000/ws',
            description='WebSocket address of CirceSoft, e.g. ws://<laptop-ip>:8000/ws'),
        DeclareLaunchArgument('hz', default_value='20.0', description='telemetry rate'),
        DeclareLaunchArgument(
            'leg_max', default_value='10.0',
            description='metres; a further waypoint is driven as several Nav2 goals'),
        DeclareLaunchArgument(
            'handoff', default_value='3.0',
            description='metres before the end of a leg at which the next is sent'),
        DeclareLaunchArgument(
            'cable_reserve', default_value='1.0',
            description='metres of cable never dispensed; a mission that reaches it is stopped'),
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
                       '--leg-max', arg('leg_max'), '--handoff', arg('handoff'),
                       '--on-link-loss', arg('on_link_loss'),
                       '--cable-reserve', arg('cable_reserve')],
            parameters=[{'use_sim_time': ParameterValue(arg('use_sim_time'), value_type=bool)}],
        ),
    ])
