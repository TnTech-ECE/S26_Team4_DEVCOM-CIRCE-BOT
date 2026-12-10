#!/usr/bin/env python3
"""Cable spool simulator + tether display. Runs next to a base that publishes odometry.

    ros2 launch circe_bringup nav2_bench.launch.py          # fake base, Nav2, cable_mission
    ros2 launch circe_gazebo spool_sim.launch.py            # second terminal

    ros2 launch circe_gazebo circe_sim_nav.launch.py use_spool_sim:=true   # Gazebo

spool_sim runs circe_teensy's spool.cpp on a simulated Teensy; cable_viz draws the cable
on /spool/markers. cable_mission.py arms the spool, or by hand:
    ros2 topic pub --once /spool/cmd std_msgs/msg/Bool '{data: true}'
Fault test: /spool_sim/jam (std_msgs/Bool).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = str(Path(get_package_share_directory('circe_gazebo'), 'config', 'spool_sim.yaml'))
    use_gazebo = LaunchConfiguration('use_gazebo')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}

    spool_sim = Node(
        package='circe_gazebo', executable='spool_sim', name='spool_sim',
        output='screen',
        parameters=[config, sim_time, {'drum_command_topic': PythonExpression(
            ["'/spool/drum_position_cmd' if '", use_gazebo, "' == 'true' else ''"])}])

    cable_viz = Node(
        package='circe_gazebo', executable='cable_viz.py', name='cable_viz',
        output='screen', condition=IfCondition(LaunchConfiguration('use_viz')),
        parameters=[config, sim_time])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_gazebo', default_value='false',
            description='Also turn the drum joint in Gazebo (JointPositionController).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value=LaunchConfiguration('use_gazebo'),
            description='Follow /clock. Defaults to use_gazebo.'),
        DeclareLaunchArgument(
            'use_viz', default_value='true',
            description='Draw the cable on /spool/markers.'),
        spool_sim,
        cable_viz,
    ])
