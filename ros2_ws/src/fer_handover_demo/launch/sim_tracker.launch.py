"""
The simulated hand as a hand tracker on tracker_topic (/hand/pose), for handover_tracker.py.

fer_hand_sim's hand_sim.launch.py (its arguments forwarded), and fer_hand_faults, which adds the
tracker's noise and the covariance the hand estimator needs. The hand starts by itself with each
Follow goal, so ONCE FOLLOW RUNS THE ARM FOLLOWS IT. The robot is not started here: start
handover_tracker.py first (it refuses to start while a simulated hand is running).

    ros2 launch fer_handover_demo sim_tracker.launch.py scenario:=N4_present_turn seed:=1

start:=follow  the hand starts start_delay s after each Follow goal starts
start:=now     it starts at once, one time
start:=manual  it waits for: ros2 topic pub --once /hand_sim/start std_msgs/msg/Empty
"""
import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

SET_HERE = ('scenario', 'seed', 'autostart')  # hand_sim.launch.py's arguments with own defaults
FAULTS = {  # hand_faults parameter: (default, description)
    'position_noise': ('0.001', 'Tracker noise per axis, m (> 0: it gives the covariance).'),
    'orientation_noise': ('0.0087', 'Tracker noise per axis, rad (> 0).'),
    'dropout_rate': ('0.0', 'Dropouts per s (0: none).'),
    'dropout_duration': ('0.3', 'Length of a dropout, s.'),
    'outlier_rate': ('0.0', 'Outliers per s (0: none).'),
    'outlier_size': ('0.10', 'Size of an outlier, m.'),
    'outlier_angle': ('0.5', 'Size of an outlier, rad.'),
}


def _hand_launch() -> str:
    return os.path.join(get_package_share_directory('fer_hand_sim'), 'launch',
                        'hand_sim.launch.py')


def _scenarios() -> List[str]:
    folder = os.path.join(get_package_share_directory('fer_hand_sim'), 'scenarios')
    return sorted(f[:-5] for f in os.listdir(folder)
                  if f.endswith('.yaml') and f != 'regions.yaml')


def launch_setup(context, hand_args):
    get = context.launch_configurations.get
    clock = {'use_sim_time': get('use_sim_time').lower() == 'true'}
    faults = {name: float(get(name)) for name in FAULTS}
    for name in ('position_noise', 'orientation_noise'):
        if not faults[name] > 0.0:
            raise RuntimeError(f'{name} must be > 0: the hand estimator needs the covariance')
    hand = {name: get(name) for name in hand_args}
    scenario = get('motion') in ('', 'scenario')  # static, sine and random move by themselves
    hand.update(scenario=get('scenario') if scenario else '', seed=get('seed'),
                autostart=str(get('start') == 'now').lower())
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(_hand_launch()),
            launch_arguments={k: v for k, v in hand.items() if v != ''}.items()),
        Node(package='fer_hand_faults', executable='hand_faults', name='hand_faults',
             output='both',
             parameters=[{'input_topic': '/hand_sim/pose', 'output_topic': get('tracker_topic'),
                          'seed': int(get('fault_seed')), **faults}, clock]),
    ]
    if scenario and get('start') == 'follow':
        actions.append(Node(
            package='fer_handover_demo', executable='start_hand_on_follow.py',
            name='start_hand_on_follow', output='both',
            parameters=[{'start_delay': float(get('start_delay'))}, clock]))
    return actions


def generate_launch_description() -> LaunchDescription:
    source = PythonLaunchDescriptionSource(_hand_launch())
    hand_args = [a for a in source.try_get_launch_description_without_context()
                 .get_launch_arguments() if a.name not in SET_HERE]
    declared = [
        DeclareLaunchArgument('scenario', default_value='N4_present_turn', choices=_scenarios(),
                              description='Hand scenario (fer_hand_sim/scenarios).'),
        DeclareLaunchArgument('seed', default_value='1', description='Scenario seed.'),
        DeclareLaunchArgument('start', default_value='follow', choices=['follow', 'now', 'manual'],
                              description='When the scenario starts: with each Follow goal, at '
                                          'once, or on /hand_sim/start.'),
        DeclareLaunchArgument('start_delay', default_value='1.0',
                              description='start:=follow: s from the Follow goal to the hand.'),
        DeclareLaunchArgument('tracker_topic', default_value='/hand/pose',
                              description="Where the tracked hand is published (as "
                                          "handover_tracker.py's --tracker-topic)."),
        DeclareLaunchArgument('fault_seed', default_value='0', description='Seed of the noise.'),
    ]
    declared += [DeclareLaunchArgument(name, default_value=default, description=text)
                 for name, (default, text) in FAULTS.items()]
    declared += [DeclareLaunchArgument(a.name, default_value=a.default_value,
                                       description=a.description) for a in hand_args]
    return LaunchDescription(declared + [
        OpaqueFunction(function=launch_setup, args=[[a.name for a in hand_args]])])
