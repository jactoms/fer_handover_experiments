"""
Adaptive handover in the simulation, in one launch.

Starts the MuJoCo robot with RViz (fer_ros2_bringup fer_manipulation.launch.py, every argument
forwarded), the scenario hand (fer_hand_sim hand_sim.launch.py), the tracker-fault injector, the
hand estimator, the handover target, the success detector (handover_settled) and a driver that
moves the arm home, starts Follow on the handover target, starts the scenario and ends Follow on
the release signal.

    ros2 launch fer_handover_demo handover_demo.launch.py bringup:=light \
        scenario:=C9_side_then_curve variant:=v2

Demo defaults (the best setup in the campaign): retreat_reference person (no false stops when
the hand crosses in front of the robot) and follow_ahead_band 0.03 (Follow copies the hand's
velocity only while the gripper is behind the hand: no sideways overshoot). Both differ from the
package defaults (base, 0 = off), which stay as they were; retreat_reference:=base
follow_ahead_band:=0 gives the package behaviour back.

bringup: full (fer_manipulation.launch.py, every server) or light (sim_light.launch.py: no
grasp planner, gripper server or perception, joint_state_broadcaster at joint_state_rate; lower
CPU load).
scenario: any shipped scenario (fer_hand_sim/scenarios). variant: v1 (committed behaviour) or v2
(fer_handover's config/anticipation_v2.yaml: time-to-reach look-ahead, gates, smoothing).
workspace: current or wide (box + reach limit; set in Follow's parameters, which the target reads
from the motion server).
release_source: auto (success sends the release signal) or manual (ros2 topic pub --once
/handover/release std_msgs/msg/Header "{frame_id: manual}"). follow_ahead_band: fer_moveit
follow_feedforward_ahead_band in m (0 = off). workspace and follow_ahead_band are applied to a
temporary copy of fer_moveit's motion server parameters; an explicit motion_server_params_file is
used as it is. faults_params_file: parameters of the fault injector on top of its defaults (noise
only), e.g. dropout_rate and outlier_rate; logged as NON-DEFAULT. The hand estimator is
robot_localization's EKF with fer_handover's parameters (handover_params_file);
estimator_params_file overrides them (e.g. config/hand_ekf_acc.yaml, logged as NON-DEFAULT).

One clock: every node here (hand, estimator, target, success detector, driver) runs with
use_sim_time = (hardware == mujoco), as fer_manipulation.launch.py sets it for the robot.
"""
import os
import tempfile
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch.logging
from launch_ros.actions import Node
import yaml

ROBOT_DEFAULTS = {'hardware': 'mujoco', 'use_rviz': 'true'}
HAND_FIXED = {'scenario', 'seed', 'autostart', 'use_sim_time'}


def _share(pkg: str, *path: str) -> str:
    return os.path.join(get_package_share_directory(pkg), *path)


def _included_arguments(path: str):
    source = PythonLaunchDescriptionSource(path)
    return source.try_get_launch_description_without_context().get_launch_arguments()


def _scenarios() -> List[str]:
    folder = _share('fer_hand_sim', 'scenarios')
    return sorted(f[:-5] for f in os.listdir(folder)
                  if f.endswith('.yaml') and f != 'regions.yaml')


def _motion_params(wide: bool, ahead_band: float) -> str:
    """fer_moveit's motion server parameters with the demo's changes (temporary file)."""
    with open(_share('fer_moveit', 'config', 'fer_moveit_motion_server.yaml')) as f:
        data = yaml.safe_load(f)
    params = data[next(iter(data))]['ros__parameters']
    if wide:
        params.update(follow_workspace_min=[0.30, -0.35, 0.22],
                      follow_workspace_max=[0.70, 0.35, 0.65],
                      follow_workspace_reach_center=[0.0, 0.0, 0.123],
                      follow_workspace_reach_radius=0.77)
    params['follow_feedforward_ahead_band'] = ahead_band
    out = tempfile.NamedTemporaryFile('w', suffix='_motion_demo.yaml', delete=False)
    yaml.safe_dump(data, out)
    out.close()
    return out.name


def launch_setup(context, robot_args, hand_args):
    value = {a.name: context.launch_configurations[a.name] for a in robot_args + hand_args}
    get = context.launch_configurations.get
    variant, workspace = get('variant'), get('workspace')
    # As fer_manipulation.launch.py for the robot; sim_light always runs MuJoCo.
    sim_time = value['hardware'] == 'mujoco' or get('bringup') == 'light'
    clock = {'use_sim_time': sim_time}
    nodes = []

    robot = {name: value[name] for name in (a.name for a in robot_args)}
    band = float(get('follow_ahead_band'))
    if robot.get('motion_server_params_file'):
        given = robot['motion_server_params_file']
        motion = f'motion server parameters {given} (workspace, follow_ahead_band not applied)'
    else:
        robot['motion_server_params_file'] = _motion_params(workspace == 'wide', band)
        motion = f'follow_ahead_band {band:.3f} m' + (' (off)' if band <= 0.0 else '')
    extra = get('estimator_params_file')
    estimator = 'robot_localization' + (f' (+ {extra})' if extra else '')
    nodes.append(LogInfo(msg=f"handover demo: scenario {get('scenario')}, estimator {estimator}, "
                             f"anticipation {variant}, retreat_reference "
                             f"{get('retreat_reference')}, "
                             f'workspace {workspace}, {motion}, release '
                             f"{get('release_source')}, bringup {get('bringup')}, clock "
                             f"{'simulation (/clock)' if sim_time else 'wall'}"))
    robot = {k: v for k, v in robot.items() if v != ''}
    if get('bringup') == 'light':
        light = _share('fer_handover_demo', 'launch', 'sim_light.launch.py')
        names = {a.name for a in _included_arguments(light)}
        robot = {k: v for k, v in robot.items() if k in names}
        robot['joint_state_rate'] = get('joint_state_rate')
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(light),
                                              launch_arguments=robot.items()))
    else:
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(_share('fer_ros2_bringup', 'launch',
                                                 'fer_manipulation.launch.py')),
            launch_arguments=robot.items()))

    hand = {name: value[name] for name in (a.name for a in hand_args)}
    hand.update(scenario=get('scenario'), seed=get('seed'), autostart='false',
                use_sim_time=str(sim_time).lower())
    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('fer_hand_sim', 'launch', 'hand_sim.launch.py')),
        launch_arguments={k: v for k, v in hand.items() if v != ''}.items()))

    params = [get('handover_params_file')]
    if variant == 'v2':
        params.append(_share('fer_handover', 'config', 'anticipation_v2.yaml'))
    offset = [0.0, 0.0, float(get('offset_z'))]
    turns = get('orientation_mode') == 'full'  # Follow HOLD does not turn the offset
    faults = get('faults').lower() == 'true'
    log = ['--ros-args', '--log-level', get('log_level') or 'info']
    if faults:
        fault_params = [_share('fer_hand_faults', 'config', 'hand_faults.yaml')]
        if get('faults_params_file'):
            fault_params.append(get('faults_params_file'))
            launch.logging.get_logger('handover_demo').warning(
                'NON-DEFAULT (faults): fault injector parameters from '
                f"{get('faults_params_file')}")
        nodes.append(Node(package='fer_hand_faults', executable='hand_faults', name='hand_faults',
                          output='both', arguments=log,
                          parameters=fault_params + [{'input_topic': '/hand_sim/pose',
                                                      'output_topic': '/hand_noisy/pose'}, clock]))
    measurements = '/hand_noisy/pose' if faults else '/hand_sim/pose'
    # The hand estimator: robot_localization's EKF as fer_handover configures and launches it
    # (section hand_estimator of the parameters; output on /hand_estimator/odometry).
    ekf_params = list(params)
    if get('estimator_params_file'):
        ekf_params.append(get('estimator_params_file'))
        launch.logging.get_logger('handover_demo').warning(
            f"NON-DEFAULT (estimator): robot_localization parameters from "
            f"{get('estimator_params_file')}")
    nodes.append(Node(package='robot_localization', executable='ekf_node', name='hand_estimator',
                      output='both', arguments=log,
                      parameters=ekf_params + [{'pose0': measurements}, clock],
                      remappings=[('odometry/filtered', '/hand_estimator/odometry')]))
    nodes += [
        Node(package='fer_handover', executable='handover_target', name='handover_target',
             output='both', arguments=log,
             parameters=params + [{'offset': offset, 'offset_turns': turns,
                                   'retreat_reference': get('retreat_reference'),
                                   'measurement_topic': measurements
                                   if get('hand_lost_check') == 'true' else ''}, clock]),
        Node(package='fer_handover', executable='handover_settled', name='handover_settled',
             output='both', arguments=log,
             parameters=params + [{'offset': offset, 'offset_turns': turns,
                                   'release_source': get('release_source')},
                                  clock]),
        Node(package='fer_handover_demo', executable='handover_demo.py', name='handover_demo',
             output='both',
             parameters=[{'offset_z': offset[2], 'orientation_mode': get('orientation_mode'),
                          'speed_scaling': float(get('speed_scaling')),
                          'repeat': int(get('repeat')),
                          'end_on_release': get('end_on_release').lower() == 'true'},
                         clock]),
    ]
    return nodes


def generate_launch_description() -> LaunchDescription:
    robot_args = _included_arguments(_share('fer_ros2_bringup', 'launch',
                                            'fer_manipulation.launch.py'))
    hand_args = [a for a in _included_arguments(_share('fer_hand_sim', 'launch',
                                                       'hand_sim.launch.py'))
                 if a.name not in HAND_FIXED and a.name not in {r.name for r in robot_args}]
    declared = []
    for a in robot_args + hand_args:
        default = ROBOT_DEFAULTS.get(a.name, a.default_value)
        declared.append(DeclareLaunchArgument(a.name, default_value=default,
                                              description=a.description))
    declared += [
        DeclareLaunchArgument('bringup', default_value='full', choices=['full', 'light'],
                              description='Robot bringup: full (fer_manipulation) or light '
                                          '(sim_light: lower CPU load).'),
        DeclareLaunchArgument('joint_state_rate', default_value='200',
                              description='bringup:=light only: joint_state_broadcaster rate in '
                                          "Hz; '' keeps 1000 Hz."),
        DeclareLaunchArgument('scenario', default_value='N1_reach_present', choices=_scenarios(),
                              description='Hand scenario (fer_hand_sim/scenarios).'),
        DeclareLaunchArgument('seed', default_value='1', description='Scenario seed.'),
        DeclareLaunchArgument('variant', default_value='v1', choices=['v1', 'v2'],
                              description='Anticipation: v1 or v2 (look-ahead from the time '
                                          'to reach, gates, smoothing).'),
        DeclareLaunchArgument('retreat_reference', default_value='person',
                              choices=['base', 'person'],
                              description='What "the hand moves away" means for the stop rules '
                                          '(demo default person; package default base).'),
        DeclareLaunchArgument('follow_ahead_band', default_value='0.03',
                              description='Follow feed-forward only behind the goal, faded over '
                                          'this lead in m (demo default 0.03; 0 = off, the '
                                          'package default).'),
        DeclareLaunchArgument('workspace', default_value='current', choices=['current', 'wide'],
                              description='Follow workspace: current box or wide (box + reach).'),
        DeclareLaunchArgument('release_source', default_value='auto', choices=['auto', 'manual'],
                              description='Release signal from the success detector or by hand.'),
        DeclareLaunchArgument('end_on_release', default_value='true', choices=['true', 'false'],
                              description='End the Follow goal when the release signal arrives.'),
        DeclareLaunchArgument('orientation_mode', default_value='hold', choices=['hold', 'full'],
                              description='Follow orientation mode.'),
        DeclareLaunchArgument('offset_z', default_value='0.10',
                              description='Gripper above the hand, m (Follow goal offset).'),
        DeclareLaunchArgument('speed_scaling', default_value='1.0',
                              description='Follow speed_scaling (fraction of the joint velocity '
                                          'limits).'),
        DeclareLaunchArgument('repeat', default_value='1', description='Handovers in a row.'),
        DeclareLaunchArgument('faults', default_value='true', choices=['true', 'false'],
                              description='Tracker noise (hand -> hand_noisy) before the filter.'),
        DeclareLaunchArgument('faults_params_file', default_value='',
                              description='Fault injector parameters on top of its defaults '
                                          '(e.g. dropout_rate, outlier_rate); empty: noise '
                                          'only.'),
        DeclareLaunchArgument('hand_lost_check', default_value='true', choices=['true', 'false'],
                              description='handover_target stops publishing when the newest raw '
                                          'measurement is too old (robot_localization keeps '
                                          'predicting after the tracker stops; false only to '
                                          'show that).'),
        DeclareLaunchArgument('estimator_params_file', default_value='',
                              description="Overrides of the hand estimator's parameters "
                                          '(robot_localization, section hand_estimator), e.g. '
                                          'config/hand_ekf_acc.yaml; empty: fer_handover only.'),
        DeclareLaunchArgument('handover_params_file',
                              default_value=_share('fer_handover', 'config',
                                                   'hand_estimator.yaml'),
                              description='Parameters of the fer_handover nodes.'),
    ]
    return LaunchDescription(declared + [
        OpaqueFunction(function=launch_setup, args=[robot_args, hand_args])])
