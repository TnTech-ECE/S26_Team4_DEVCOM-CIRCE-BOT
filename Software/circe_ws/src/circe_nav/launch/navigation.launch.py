#!/usr/bin/env python3
"""Nav2 only; TF comes from localization.launch.py (odom) and slam.launch.py (map).

    ros2 launch circe_nav navigation.launch.py [use_rviz:=true]

No AMCL: map -> odom comes from slam_toolbox.

The servers are launched here rather than through nav2_bringup's navigation_launch.py,
which hardcodes docking_server and route_server. CIRCE uses neither, and each cost
~7% of a core idle; docking_server also refused to configure without a dock, which
aborted all of Nav2.

No waypoint_follower either (removed 2026-11-13). Every goal source uses
navigate_to_pose on bt_navigator: cable_mission (CirceSoft via circe_comm's
cable_mission/navigate action, and RViz's "2D Goal Pose" on /mission_goal) and RViz's
"Nav2 Goal" directly. It cost ~3% of a core, and twice in three full bringups
the lifecycle manager's get_state call to it timed out at start-up (it was the last
server launched), which aborted all of Nav2. Without it, the Nav2 RViz panel's
waypoint-following mode does nothing.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile

# Activation order (nav2_bringup's, minus docking_server, route_server and
# waypoint_follower). The last entry going active means every server is up; the Nav2
# gates in circe_bringup.launch.py and nav2_bench.launch.py wait on it.
LIFECYCLE_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'velocity_smoother',
    'collision_monitor',
    'bt_navigator',
]

# (package, executable, extra remappings). Each server's node name is its executable.
# controller/behavior/velocity_smoother chain cmd_vel_nav -> cmd_vel_smoothed ->
# collision_monitor -> cmd_vel, as in nav2_bringup.
SERVERS = [
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', []),
]


def _nav2_nodes():
    params = LaunchConfiguration('params_file')
    respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    nodes = [
        Node(
            package=package,
            executable=executable,
            name=executable,
            output='screen',
            respawn=respawn,
            respawn_delay=2.0,
            parameters=[ParameterFile(params, allow_substs=True)],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=extra,
        )
        for package, executable, extra in SERVERS
    ]
    nodes.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[{'autostart': LaunchConfiguration('autostart'),
                     'node_names': LIFECYCLE_NODES}],
    ))
    return nodes


def generate_launch_description():
    pkg = Path(get_package_share_directory('circe_nav'))

    default_params = pkg / 'config' / 'nav2_params.yaml'
    assert default_params.is_file(), f'missing {default_params}'

    return LaunchDescription([
        # Keeps log lines from crashing nodes from being swallowed.
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        DeclareLaunchArgument(
            'params_file', default_value=str(default_params),
            description='Nav2 parameters for every launched Nav2 node'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock instead of wall time. True only under Gazebo.'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Transition the Nav2 lifecycle nodes to active automatically'),
        DeclareLaunchArgument(
            'use_respawn', default_value='False',
            description='Respawn crashed Nav2 nodes'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument(
            'bond_timeout', default_value='15.0',
            description='Seconds the lifecycle manager waits on a server heartbeat before '
                        'aborting (startup) or resetting all of Nav2 (running).'),
        DeclareLaunchArgument(
            'bond_heartbeat_period', default_value='1.0',
            description='Seconds between each server\'s heartbeats to the lifecycle '
                        'manager. Must stay well under bond_timeout.'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Open RViz with the Nav2 layout'),

        DeclareLaunchArgument(
            'use_mission', default_value='true',
            description='Start cable_mission.py: CirceSoft goals (from circe_comm, on '
                        'the cable_mission/navigate action) and RViz /mission_goal goals '
                        'become chains of legs Nav2 can actually plan. It is also the only '
                        'node that starts/stops the cable spool (/spool/cmd), for every Nav2 '
                        'goal. Required with circe_comm; false = no CirceSoft driving and '
                        'no spool automation.'),
        DeclareLaunchArgument(
            'mission_leg_max', default_value='10.0',
            description='Metres per leg. leg + mission_handoff must stay under the '
                        'global costmap half-width (15 m) or Nav2 rejects the goal.'),
        DeclareLaunchArgument(
            'mission_return_home', default_value='false',
            description='true = /mission_goal (RViz) missions drive back to where they started '
                        'once the goal is reached. Default false (2026-12-03): the rover '
                        'stops at the goal. CirceSoft missions never return.'),
        DeclareLaunchArgument(
            'mission_stop_on_failure', default_value='true',
            description='cable_mission ends the mission when a leg fails (it keeps '
                        'listening for the next goal). false skips to the next leg.'),
        DeclareLaunchArgument(
            'mission_handoff', default_value='3.0',
            description='Issue the next leg while the current one is still this far '
                        'away, so the rover flows through instead of stopping at every '
                        'leg. Never across a CirceSoft waypoint: each needs a full '
                        'arrival. 0.0 requires full arrival at each leg.'),
        DeclareLaunchArgument(
            'mission_cable_reserve', default_value='1.0',
            description='Metres of cable never paid out; a mission that reaches it is '
                        'aborted.'),

        # Scoped so these SetParameters reach only the Nav2 nodes, not RViz/cable_mission.
        GroupAction(scoped=True, actions=[
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            # lifecycle_manager_navigation gets no params file, so this is the only way to
            # set it. The 4 s default is too short on the Pi under full load: bt_navigator
            # activated but its bond heartbeat came late, and the manager aborted all of
            # Nav2. Other Nav2 nodes ignore the parameter.
            SetParameter(name='bond_timeout', value=LaunchConfiguration('bond_timeout')),
            # Every server heartbeats on one shared /bond topic and receives all the
            # others', which kept each idle server at ~6% of a core. /bond went from ~200
            # to ~97 msgs/s; the rest is the lifecycle manager's side, fixed at 10 Hz.
            SetParameter(name='bond_heartbeat_period',
                         value=LaunchConfiguration('bond_heartbeat_period')),
            *_nav2_nodes(),
        ]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_nav2',
            output='screen',
            arguments=['-d', str(pkg / 'rviz' / 'nav2_view.rviz')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),

        # Splits CirceSoft (cable_mission/navigate) and /mission_goal goals into legs and
        # runs the spool. RViz: "Nav2 Goal" -> /goal_pose, "2D Goal Pose" -> /mission_goal
        # (stops at the goal; mission_return_home:=true drives back afterwards).
        Node(
            package='circe_nav',
            executable='cable_mission.py',
            name='cable_mission',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'leg_max': LaunchConfiguration('mission_leg_max'),
                'handoff_distance': LaunchConfiguration('mission_handoff'),
                'return_home': LaunchConfiguration('mission_return_home'),
                'stop_on_failure': LaunchConfiguration('mission_stop_on_failure'),
                'cable_reserve': LaunchConfiguration('mission_cable_reserve'),
            }],
            condition=IfCondition(LaunchConfiguration('use_mission')),
        ),
    ])
