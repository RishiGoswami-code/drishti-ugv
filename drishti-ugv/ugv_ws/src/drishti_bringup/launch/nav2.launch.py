# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
#
# The Nav2 servers this project uses, and no others.
#
# This replaces nav2_bringup's navigation_launch.py, which starts three things
# that do not fit here (checked against the Nav2 jazzy branch, Dec 2026):
#
#   collision_monitor   a second stop authority next to the safety supervisor.
#                       It publishes /cmd_vel by default, and aborted the whole
#                       bring-up when given empty polygon lists.
#   docking_server      publishes cmd_vel with no remapping, i.e. straight to
#                       /cmd_vel, past the supervisor (SPEC.md 9.4.1).
#   velocity_smoother   published cmd_vel_smoothed, which nothing here reads.
#
# route_server and waypoint_follower are left out because nothing uses them.
#
# THE SAFETY SEAM IS THE REMAPPING BELOW. controller_server and behavior_server
# publish the relative name `cmd_vel`; there is no parameter for it. Any node
# added here that publishes velocity needs CMD_VEL_REMAP too.
# tools/check_wiring.py enforces both rules.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from nav2_common.launch import RewrittenYaml

CMD_VEL_REMAP = [('cmd_vel', '/cmd_vel_nav')]

# (package, executable and node name, remappings), in activation order:
# bt_navigator comes last because it waits for the other servers' actions.
SERVERS = [
    ('nav2_controller', 'controller_server', CMD_VEL_REMAP),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', CMD_VEL_REMAP),
    ('nav2_bt_navigator', 'bt_navigator', []),
]


def generate_launch_description():
    nav2_params = os.path.join(
        get_package_share_directory('drishti_bringup'), 'config', 'nav2.yaml')
    # After the params file, so hardware.launch.py can select the wall clock.
    clock = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)}

    # The layer reports itself out of date until a terrain map arrives, which
    # holds Nav2. Without the terrain nodes it has to be off, not just silent.
    params = RewrittenYaml(
        source_file=nav2_params,
        param_rewrites={
            '%s.%s.ros__parameters.traversability_layer.enabled' % (c, c):
                LaunchConfiguration('terrain')
            for c in ('local_costmap', 'global_costmap')
        },
        convert_types=True)

    servers = [
        Node(
            package=package,
            executable=name,
            name=name,
            output='screen',
            parameters=[params, clock],
            remappings=remappings,
        )
        for package, name, remappings in SERVERS
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'terrain', default_value='true',
            description='false when the terrain nodes are not running.'),
        *servers,
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[clock, {
                'autostart': True,
                # Real seconds. The default 4 shuts Nav2 down when software
                # rendering starves it; the supervisor stops on silence anyway.
                'bond_timeout': 20.0,
                'node_names': [name for _, name, _ in SERVERS],
            }],
        ),
    ])
