# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
#
# Phase 1 bringup: simulator + Nav2 + the safety supervisor.
#
# sim:=isaac (default) starts the Isaac Sim backend, sim:=gazebo the Gazebo
# Harmonic one. Both publish the same SPEC.md 4.1 topics and take the same
# world/headless arguments (STATUS.md D21). Isaac Sim needs a GPU that meets
# NVIDIA's minimum and cannot run on a hosted CI runner, so CI uses sim:=gazebo.
#
# The command chain is deliberately explicit here, because it is the thing
# most likely to be broken by a well-meaning edit:
#
#     Nav2 controller ---> /cmd_vel_nav ---> safety_supervisor ---> /cmd_vel
#                                                                     |
#                                                  simulator bridge (Isaac Sim ROS 2
#                                                  bridge, or ros_gz_bridge for Gazebo)
#                                                                     v
#                                                          the simulated base
#
# Nav2 has no route to /cmd_vel. The supervisor is the only publisher on it
# (SPEC.md 4.3, 9.4.1). tools/check_wiring.py enforces this statically;
# `ros2 topic info /cmd_vel --verbose` must confirm it at run time.
#
# SLAM and perception start by default: without them the supervisor correctly
# holds the vehicle in STOP. The terrain nodes are off by default because they
# need CUDA and an elevation_mapping_cupy install; pass terrain:=true for them.
#
# !! UNVERIFIED !! Never executed -- no machine on the project has ROS 2.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node, SetRemap

from drishti_eval.faults import PRODUCERS, scenario


def faults(context):
    """The faults to inject in this run, or None."""
    name = LaunchConfiguration('fault').perform(context)
    return scenario(name) if name else None


def shadow(context, group):
    """Move the faulted topics this group publishes to /raw/..., where the
    injector picks them up. Everything downstream keeps its topic names."""
    schedule = faults(context)
    return [SetRemap(PRODUCERS[t][1], '/raw' + t)
            for t in (schedule.topics() if schedule else ())
            if PRODUCERS[t][0] == group]


def injector(context):
    if faults(context) is None:
        return []
    if LaunchConfiguration('sim').perform(context) != 'gazebo':
        raise RuntimeError('fault injection needs sim:=gazebo; the Isaac Sim '
                           'backend publishes its topics outside this launch')
    return [Node(
        package='drishti_eval', executable='fault_injector',
        name='fault_injector', output='screen',
        parameters=[{
            'use_sim_time': True,
            'scenario': LaunchConfiguration('fault').perform(context),
            'onset': float(LaunchConfiguration('fault_onset').perform(context)),
        }])]


def shadowed(group, action, condition):
    return GroupAction(condition=condition, actions=[
        OpaqueFunction(function=shadow, args=[group]), action])


def generate_launch_description():
    pkg_bringup = get_package_share_directory('drishti_bringup')
    pkg_sim = get_package_share_directory('drishti_sim')
    pkg_sim_isaac = get_package_share_directory('drishti_sim_isaac')

    params_file = os.path.join(pkg_bringup, 'config', 'drishti.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='isaac',
            description="Simulator backend: 'isaac' (Isaac Sim, default) or 'gazebo'."),
        DeclareLaunchArgument('world', default_value='easy.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'supervisor', default_value='true',
            description='Start the safety supervisor. false only for Phase 1 '
                        'bring-up, when no perception exists to keep it happy.'),
        DeclareLaunchArgument(
            'nav2', default_value='true',
            description='Start Nav2. false to teleoperate.'),

        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('terrain', default_value='false'),
        DeclareLaunchArgument('detector', default_value='true'),
        DeclareLaunchArgument(
            'shadow', default_value='false',
            description='Score every freeze check without acting on any.'),
        DeclareLaunchArgument(
            'refine_odometry', default_value='true',
            description='false: SLAM does not correct wheel odometry from the '
                        'images between two updates. For the experiment.'),
        DeclareLaunchArgument(
            'camera_noise', default_value='0.005',
            description='Colour camera noise, as a fraction of full scale. '
                        'Gazebo only.'),
        DeclareLaunchArgument(
            'fault', default_value='',
            description='Failure scenario from drishti_eval/faults.py; empty '
                        'for a clean run.'),
        DeclareLaunchArgument(
            'fault_onset', default_value='-1.0',
            description='Seconds after the vehicle starts moving at which the '
                        'first fault begins. Negative keeps the schedule.'),
        # Gazebo backend only.
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.15'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        OpaqueFunction(function=injector),

        *[
            shadowed(
                name,
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_bringup, 'launch', name + '.launch.py')),
                    launch_arguments={'use_sim_time': 'true'}.items()),
                IfCondition(LaunchConfiguration(name)),
            )
            for name in ('slam', 'perception', 'terrain')
        ],

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_sim_isaac, 'launch', 'isaac_sim.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'headless': LaunchConfiguration('headless'),
            }.items(),
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('sim'), "' == 'isaac'"])),
        ),

        shadowed(
            'sim',
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_sim, 'launch', 'sim.launch.py')),
                launch_arguments={
                    'world': LaunchConfiguration('world'),
                    'headless': LaunchConfiguration('headless'),
                    'x': LaunchConfiguration('x'),
                    'y': LaunchConfiguration('y'),
                    'z': LaunchConfiguration('z'),
                    'yaw': LaunchConfiguration('yaw'),
                }.items(),
            ),
            IfCondition(PythonExpression(
                ["'", LaunchConfiguration('sim'), "' == 'gazebo'"])),
        ),

        GroupAction(
            condition=IfCondition(LaunchConfiguration('nav2')),
            actions=[
                OpaqueFunction(function=shadow, args=['nav2']),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_bringup, 'launch', 'nav2.launch.py')),
                    # No map server: there is no prior map. RTAB-Map provides
                    # map -> odom from Phase 2 onward. Until something does,
                    # planner_server cannot activate.
                    launch_arguments={
                        'use_sim_time': 'true',
                        'terrain': LaunchConfiguration('terrain'),
                    }.items(),
                ),
            ],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration('supervisor')),
            package='drishti_safety',
            executable='safety_supervisor',
            name='safety_supervisor',
            output='screen',
            emulate_tty=True,
            parameters=[params_file, {'use_sim_time': True}],
        ),
    ])
