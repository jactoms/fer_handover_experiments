"""
The simulated hand: its pose on /hand_sim/pose (a tracker measurement) in base, a marker for RViz.

scenario:=<name> runs a literature-based hand scenario (scenarios/*.yaml) with seed:=<n>.
use_sim_time:=true puts the hand on the simulation's /clock (the robot in MuJoCo): one clock for
the hand and the robot. The handover launch files set it from the robot's hardware.
"""
import math
from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml


def launch_setup(context, *args, **kwargs) -> List[Node]:

    log_level = LaunchConfiguration('log_level').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    motion = LaunchConfiguration('motion').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    hand_speed = LaunchConfiguration('hand_speed').perform(context)
    scenario = LaunchConfiguration('scenario').perform(context)
    seed = LaunchConfiguration('seed').perform(context)
    autostart = LaunchConfiguration('autostart').perform(context).lower()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower()
    if use_sim_time not in ('true', 'false'):
        raise ValueError("use_sim_time must be 'true' or 'false'")
    sim_time = {'use_sim_time': use_sim_time == 'true'}

    overrides = dict(sim_time)
    if motion:
        overrides['motion'] = motion
    if scenario:  # a scenario name or file implies motion 'scenario'
        overrides['motion'] = 'scenario'
        overrides['scenario_file'] = scenario
    if seed:
        overrides['seed'] = int(seed)
    if autostart:
        if autostart not in ('true', 'false'):
            raise ValueError("autostart must be 'true', 'false' or ''")
        overrides['autostart'] = autostart == 'true'
    if hand_speed:
        # random: speed in m/s directly. sine: peak speed 2*pi*f*|amplitude| -> solve for f,
        # with the amplitude from params_file.
        speed = float(hand_speed)
        if speed <= 0.0:
            raise ValueError('hand_speed must be > 0')
        with open(params_file, 'r') as f:
            params = yaml.safe_load(f)['fer_hand_sim']['ros__parameters']
        amplitude = math.sqrt(sum(a * a for a in params.get('sine_amplitude', [0.1, 0.25, 0.04])))
        overrides['random_speed'] = speed
        overrides['sine_frequency'] = speed / (2.0 * math.pi * amplitude)

    nodes = [
        Node(
            package='fer_hand_sim',
            executable='hand_sim_node',
            name='fer_hand_sim',
            output='both',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[params_file, overrides],
        )
    ]
    if rviz:
        nodes.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='log',
                arguments=['-d', rviz_config, '--ros-args', '--log-level', log_level],
                parameters=[sim_time],
            ))
    return nodes


def generate_declared_arguments() -> List[DeclareLaunchArgument]:
    return [
        DeclareLaunchArgument(
            'log_level', default_value='info', description='ROS log level.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('fer_hand_sim'), 'config', 'hand_sim.yaml']),
            description='Parameter file of the simulated hand.'),
        DeclareLaunchArgument(
            'motion', default_value='',
            description='Overrides the motion in params_file: static, sine, random, scenario.'),
        DeclareLaunchArgument(
            'scenario', default_value='',
            description="Scenario name (e.g. N1_reach_present) or file; sets motion 'scenario'. "
                        "'' keeps params_file."),
        DeclareLaunchArgument(
            'seed', default_value='',
            description="Scenario seed (same seed, same hand motion); '' keeps params_file."),
        DeclareLaunchArgument(
            'autostart', default_value='',
            description="Scenario: 'true' starts at once, 'false' waits for /hand_sim/start; "
                        "'' keeps params_file."),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true: the hand runs on /clock (the robot simulation); false: wall time.'),
        DeclareLaunchArgument(
            'hand_speed', default_value='',
            description="Hand speed in m/s; '' keeps params_file. random: random_speed; "
                        'sine: peak speed (sets sine_frequency from sine_amplitude).'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='true: start the hand RViz (fixed frame base). With the robot, its RViz '
                        'shows the hand already.'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('fer_hand_sim'), 'rviz', 'hand_sim.rviz']),
            description='RViz configuration file.'),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        generate_declared_arguments() + [OpaqueFunction(function=launch_setup)])
