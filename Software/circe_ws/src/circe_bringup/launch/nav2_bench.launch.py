#!/usr/bin/env python3
"""Nav2 alone on the Pi, for CPU profiling. No sensors, EKF, SLAM or rover base.

    ros2 launch circe_bringup nav2_bench.launch.py                  # 40 m out (+ mission_return_home:=true: and back)
    ros2 launch circe_bringup nav2_bench.launch.py auto_mission:=false use_rviz:=true
    ros2 launch circe_bringup nav2_bench.launch.py world_map:=ring_10m auto_mission:=false

    # in a second terminal, once the robot is driving:
    ros2 run circe_diagnostics cpu_profile.py --seconds 60

Nav2 runs with the real nav2_params.yaml. Everything it subscribes to comes from two
stand-ins, which show up as their own rows in cpu_profile.py:
    fake_base   /cmd_vel -> /odometry/filtered + odom -> base_link   (motor driver + EKF)
    fake_world  /scan, /scan_filtered, /terrain/grid, /map, map -> odom
                (lidar, terrain_node, slam_toolbox), from a seeded obstacle field

auto_mission sends one /mission_goal to cable_mission.py (started by navigation.launch.py)
once Nav2 is active: legs out to (mission_x, mission_y), and back home only with
mission_return_home:=true (default false since 2026-12-03), the same route every
run so profiles are comparable. cable_mission is up either way, so circe_comm + ground_echo
can drive the bench too; mission_leg_max:=... etc. pass through to it.
RViz costs a lot of CPU on the Pi; close it (or use the laptop) while profiling.
"""

from pathlib import Path

from ament_index_python.packages import (get_package_share_directory,
                                         get_package_share_path)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, RegisterEventHandler,
                            TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = get_package_share_path('circe_description') / 'urdf' / 'circe_rover.urdf.xacro'
    hardware_config = Path(
        get_package_share_directory('circe_bringup'), 'config', 'rover_zero_4wd.yaml')
    nav_launch = Path(
        get_package_share_directory('circe_nav'), 'launch', 'navigation.launch.py')

    mission_x = LaunchConfiguration('mission_x')
    mission_y = LaunchConfiguration('mission_y')
    auto_mission = LaunchConfiguration('auto_mission')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(
            Command(['xacro ', str(model)]), value_type=str)}],
        output='screen',
    )

    # Only so RViz can draw the wheels; Nav2 doesn't need them.
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[hardware_config],
    )

    fake_base = Node(
        package='circe_bringup', executable='fake_base.py', name='fake_base',
        output='screen')

    fake_world = Node(
        package='circe_bringup', executable='fake_world.py', name='fake_world',
        output='screen',
        parameters=[{
            'seed': LaunchConfiguration('world_seed'),
            'world_map': LaunchConfiguration('world_map'),
            'clear_x': ParameterValue(mission_x, value_type=float),
            'clear_y': ParameterValue(mission_y, value_type=float),
        }])

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav_launch)),
        launch_arguments={'use_rviz': LaunchConfiguration('use_rviz')}.items())

    # bt_navigator is last in navigation.launch.py's activation order.
    gate_nav2 = Node(
        package='circe_bringup', executable='wait_for.py', name='gate_nav2_bench',
        arguments=['--label', 'nav2_bench', '--timeout', '180.0', '--required', 'true',
                   '--active', 'true', 'bt_navigator',
                   '--resume', 'true', 'lifecycle_manager_navigation',
                   '--tf', 'true', 'map', 'base_link'],
        output='screen',
        condition=IfCondition(auto_mission),
    )

    # cable_mission itself comes from navigation.launch.py (use_mission, default true; its
    # mission_* arguments pass through from this command line). A second copy here made two
    # nodes answer every /mission_goal and two /spool/cmd publishers.
    send_goal = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '1', '/mission_goal',
             'geometry_msgs/msg/PoseStamped',
             ['{header: {frame_id: odom}, pose: {position: {x: ', mission_x,
              ', y: ', mission_y, '}}}']],
        output='screen')

    def _start_mission(event, context):
        if event.returncode == 0:
            # A few seconds for cable_mission's TF buffer to fill.
            return [TimerAction(period=5.0, actions=[send_goal])]
        return [LogInfo(msg='[nav2_bench] Nav2 never went active; mission NOT started.')]

    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_mission', default_value='true',
            description='Drive out to (mission_x, mission_y) and back once Nav2 is up'),
        DeclareLaunchArgument('mission_x', default_value='40.0'),
        DeclareLaunchArgument('mission_y', default_value='0.0'),
        DeclareLaunchArgument(
            'world_seed', default_value='7',
            description='Obstacle layout; keep it fixed when comparing profiles'),
        DeclareLaunchArgument(
            'world_map', default_value='',
            description='Map YAML (name in circe_bringup/maps, or a path) instead of the '
                        'random field, e.g. ring_10m (10 x 10 m). Use auto_mission:=false '
                        'or a mission_x/mission_y inside it.'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Open RViz with the Nav2 layout. Skews the profile.'),

        robot_state_publisher,
        joint_state_publisher,
        fake_base,
        fake_world,
        nav2,
        gate_nav2,
        RegisterEventHandler(
            OnProcessExit(target_action=gate_nav2, on_exit=_start_mission),
            condition=IfCondition(auto_mission)),
    ])
