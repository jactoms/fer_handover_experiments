"""
Robot stage C: the handover on the robot with the simulated hand, nobody within reach.

fer_handover's handover_robot.launch.py at stage F (robot, hand estimator, handover target,
success detector; every argument forwarded, hardware:=real by default) with the simulated hand
(fer_hand_sim, waiting for /hand_sim/start) as its tracker: tracker_topic is /hand_sim/pose.
Nothing moves at start; the robot launch prints the operator's commands (home, Follow
/handover_target/odometry, release, record), this launch the one that starts the hand.

    ros2 launch fer_handover_demo stage_c.launch.py robot_ip:=<FCI address> scenario:=R5_slow_reach

hardware:=mujoco rehearses it in the simulation (the hand then runs on /clock).
"""
import os
from typing import List

from ament_index_python.packages import get_package_share_directory
import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

FIXED = {'stage': 'F', 'tracker_topic': '/hand_sim/pose'}


def _share(pkg: str, *path: str) -> str:
    return os.path.join(get_package_share_directory(pkg), *path)


def _robot_launch() -> str:
    return _share('fer_handover', 'launch', 'handover_robot.launch.py')


def _scenarios() -> List[str]:
    folder = _share('fer_hand_sim', 'scenarios')
    return sorted(f[:-5] for f in os.listdir(folder)
                  if f.endswith('.yaml') and f != 'regions.yaml')


def launch_setup(context, robot_args):
    get = context.launch_configurations.get
    robot = {a.name: get(a.name) for a in robot_args}
    robot.update(FIXED)
    sim_time = get('hardware') == 'mujoco'
    hand = {'scenario': get('scenario'), 'seed': get('seed'), 'autostart': 'false',
            'use_sim_time': str(sim_time).lower()}
    launch.logging.get_logger('stage_c').info(
        f"stage C: robot stage F on the simulated hand (scenario {get('scenario')}, seed "
        f"{get('seed')}); start the hand after Follow runs (again for the next run): "
        'ros2 topic pub --once /hand_sim/start std_msgs/msg/Empty')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(_robot_launch()),
                                 launch_arguments={k: v for k, v in robot.items()
                                                   if v != ''}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(_share('fer_hand_sim', 'launch', 'hand_sim.launch.py')),
            launch_arguments=hand.items()),
    ]


def generate_launch_description() -> LaunchDescription:
    source = PythonLaunchDescriptionSource(_robot_launch())
    robot_args = [a for a in source.try_get_launch_description_without_context()
                  .get_launch_arguments() if a.name not in FIXED]
    declared = [DeclareLaunchArgument(a.name, default_value=a.default_value,
                                      description=a.description) for a in robot_args]
    declared += [
        DeclareLaunchArgument('scenario', default_value='R5_slow_reach', choices=_scenarios(),
                              description='Hand scenario (fer_hand_sim/scenarios).'),
        DeclareLaunchArgument('seed', default_value='1', description='Scenario seed.'),
    ]
    return LaunchDescription(declared + [
        OpaqueFunction(function=launch_setup, args=[robot_args])])
