#!/usr/bin/env python3
"""
Robot stage C from one terminal: the real robot, the simulated hand, and a menu of scenarios.

    ros2 run fer_handover_demo handover_real.py --robot-ip <FCI address>

Starts fer_handover's handover_robot.launch.py (stage F on /hand_sim/pose, as stage_c.launch.py)
and the simulated hand as two processes. The robot keeps running while the scenario changes: only
the hand is restarted. Nothing moves until a run is asked for in the menu:

    r          one handover: home, Follow, start the hand, end Follow
    s <name>   switch the scenario (the start of the name is enough: s N1)
    seed <n>   another seed
    speed <x>  Follow's speed scaling, (0, 1]
    mode <m>   Follow's orientation mode: hold or full (full only up to speed 0.3)
    offset <m>  the gripper's height above the hand, metres
    release <x>  on: send the release signal once the arm has settled at the hand; off: never
    debug <x>  on: print distance, speeds and data ages during Follow, and a summary; off: not
    h / l / q  home only / list the scenarios / quit

The anticipation variant (--variant v1 or v2) and --meet-hand (on by default: the arm goes to meet
a hand that comes towards it) are set at the start only: the nodes read them once.

Ctrl+C during a motion cancels that motion (the arm brakes) and returns to the menu. That works
because the robot runs in its own process group: a Ctrl+C here does not reach it. It is not a
safety function: nobody within reach, emergency stop in hand.

Differences from handover_demo.py (simulation): nothing moves by itself, home at home-speed (10 %)
instead of 30 %, no Follow after a failed home, a motion is cancelled when the script ends.

--hardware mock checks everything but Follow (UNSUPPORTED there) without the robot.
"""
import argparse
import collections
import contextlib
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fer_interfaces.action import Follow, MoveToJoints
from fer_interfaces.msg import Outcome
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Empty, Float64MultiArray, Header, String
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
HAND = '/hand_sim/pose'
TARGET = '/handover_target/odometry'
OUTCOMES = {getattr(Outcome, n): n for n in (
    'OK', 'INVALID_GOAL', 'UNSUPPORTED', 'NOT_FOUND', 'UNREACHABLE', 'NO_PATH',
    'EXECUTION_FAILED', 'CANCELLED', 'TIMEOUT', 'ROBOT_ERROR')}
STATUS = {getattr(Follow.Feedback, 'STATUS_' + n): n for n in (
    'TRACKING', 'OUTSIDE_WORKSPACE', 'BRAKING', 'TARGET_STALE', 'HALTED', 'TCP_STALE')}
MODES = {'hold': Follow.Goal.ORIENTATION_HOLD, 'full': Follow.Goal.ORIENTATION_FULL}
FULL_MAX_SPEED = 0.3  # FULL overshoots fast turns above it (handover_robot.launch.py)
# m, gripper above the hand. Scenarios present at z 0.28-0.34 m in the default region, Follow's
# workspace ends at z 0.50 m.
OFFSET_MIN, OFFSET_MAX = 0.05, 0.15
MEET_BAND = 0.03  # m, --meet-hand: Follow's ahead band (handover_robot.launch.py)
TCP_POSE = '/motion/tcp_pose'  # Follow's TCP pose with --tcp-source joints
LOOK_AHEAD_MAX = 0.6  # s, v2 never looks further ahead (horizon_max in anticipation_v2.yaml)
# Lines of the robot's output worth showing here; everything is in the log file.
SHOW = re.compile(r'reflex|libfranka|error state|process has died|\[ERROR\] \[launch\]', re.I)
TAIL = 1.0  # s, Follow goes on this long after the scenario's end
# Follow's statuses shown at once; TRACKING and BRAKING once they have lasted STATUS_HOLD: near the
# goal they change many times a second, which means nothing.
URGENT = {Follow.Feedback.STATUS_OUTSIDE_WORKSPACE, Follow.Feedback.STATUS_TARGET_STALE,
          Follow.Feedback.STATUS_HALTED, Follow.Feedback.STATUS_TCP_STALE}
STATUS_HOLD = 0.3  # s
SPEED_SPAN = 0.1  # s, debug: speeds are averages over this long
DEBUG_PERIOD = 0.25  # s, debug: one line this often during Follow
RECOVERY = """The robot is in an error state. Clear the cause, then in another terminal:
  ros2 service call /fer_error_recovery_service_server/error_recovery \
franka_msgs/srv/ErrorRecovery {}
  ros2 control set_hardware_component_state fer_FrankaMultiHardwareInterface active
  ros2 control switch_controllers --activate effort_trajectory_controller"""


def say(text):
    print(text, flush=True)


@contextlib.contextmanager
def no_interrupt():
    """Ctrl+C is ignored: a cancel or a shutdown under way is finished."""
    before = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        yield
    finally:
        signal.signal(signal.SIGINT, before)


def until(condition, timeout):
    """Wait for condition() while the node spins in its own thread; return whether it came."""
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            return False
        time.sleep(0.02)
    return True


class Process:
    """A child in its own process group (no Ctrl+C from this terminal), its output to log."""

    def __init__(self, command, log):
        self.overruns = 0
        self._stopping = False
        self._log = log
        self._process = subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, errors='replace', start_new_session=True)
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        for line in self._process.stdout:
            self._log.write(line)
            self._log.flush()
            if 'Overrun detected' in line:
                self.overruns += 1
            elif not self._stopping and SHOW.search(line):
                say('  robot: ' + line.rstrip())

    def running(self):
        return self._process.poll() is None

    def stop(self):
        """
        Stop it cleanly; harder only if it does not end.

        SIGINT goes to the child alone: ros2 launch passes it on to its nodes, and a second one
        from here would kill them in the middle of their shutdown.
        """
        self._stopping = True
        for send, sig, timeout in ((os.kill, signal.SIGINT, 25.0),
                                   (os.killpg, signal.SIGTERM, 10.0),
                                   (os.killpg, signal.SIGKILL, 5.0)):
            if not self.running():
                break
            send(self._process.pid, sig)
            until(lambda: not self.running(), timeout)
        self._reader.join(2.0)


def turned(v, q):
    """Return the vector v turned by the orientation q."""
    x, y, z, w = q.x, q.y, q.z, q.w
    a = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])]
    return (v[0] + w * a[0] + y * a[2] - z * a[1], v[1] + w * a[1] + z * a[0] - x * a[2],
            v[2] + w * a[2] + x * a[1] - y * a[0])


class StatusLines:
    """Print Follow's status when it changes, without the short changes near the goal."""

    def __init__(self):
        self._shown = None
        self._status = None  # the newest, and since when
        self._since = 0.0

    def update(self, t, status):
        """Take in the status at t (s, since the start); call it in every cycle."""
        if status != self._status:
            self._status, self._since = status, t
        if status != self._shown and (status in URGENT or t - self._since >= STATUS_HOLD):
            self._shown = status
            say(f'  {self._since:5.1f} s  {STATUS.get(status, status)}')


class Speed:
    """Speed of a point from its stamped positions, over the last SPEED_SPAN."""

    def __init__(self):
        self.value = None  # m/s, None until positions span SPEED_SPAN
        self._points = collections.deque()

    def add(self, stamp, position):
        points = self._points
        if points and stamp <= points[-1][0]:
            return  # seen before, or late
        points.append((stamp, position))
        while len(points) > 2 and stamp - points[1][0] >= SPEED_SPAN:
            points.popleft()
        span = stamp - points[0][0]
        if span >= SPEED_SPAN:
            self.value = math.dist(position, points[0][1]) / span


class Debug:
    """What Follow does in numbers: a line every DEBUG_PERIOD, a summary at the end."""

    def __init__(self, client, offset, turns):
        self._client = client
        self._offset = (offset, turns)  # as handover_target's
        self._arm = Speed()
        self._arm_age = None
        self._next = 0.0
        self._peaks = {'hand': (0.0, 0.0), 'arm': (0.0, 0.0)}  # (m/s, s after the hand's start)
        self._ages = {'hand': 0.0, 'arm': 0.0}                 # s, the oldest
        self._farthest = None                                  # m, goal inside the workspace
        # The last time the target stopped (the hand pulls away): when, the arm's position then,
        # its goal then, how far the arm has been from that position since, where it is now.
        self._stopped = False
        self._stop = self._stop_arm = self._stop_goal = self._last_arm = None
        self._strayed = 0.0
        client.hand_speed = Speed()

    def update(self):
        """Take in the newest data; call it in every cycle of the Follow loop."""
        c = self._client
        now = time.monotonic()
        t = now - c.hand_started
        arm = c.arm()
        if arm is not None:
            stamp, position, self._arm_age = arm
            self._arm.add(stamp, position)
            self._ages['arm'] = max(self._ages['arm'], self._arm_age)
            self._after_stop(t, position)
        hand_age = now - c.hand[0]
        self._ages['hand'] = max(self._ages['hand'], hand_age)
        for name, speed in (('hand', c.hand_speed.value), ('arm', self._arm.value)):
            if speed is not None and speed > self._peaks[name][0]:
                self._peaks[name] = (speed, t)
        feedback = c.feedback
        if feedback.status in (Follow.Feedback.STATUS_TRACKING, Follow.Feedback.STATUS_BRAKING):
            self._farthest = max(self._farthest or 0.0, feedback.distance)
        if now >= self._next:
            self._next = now + DEBUG_PERIOD
            say(f'  {t:5.1f} s    to goal {feedback.distance * 1000:4.0f} mm | speed hand '
                f'{self._number(c.hand_speed.value)}, arm {self._number(self._arm.value)} m/s | '
                f'data age hand {self._ms(hand_age)}, arm {self._ms(self._arm_age)} ms'
                + ('' if self._stop is None else ' | since the stop '
                   f'{math.dist(self._last_arm, self._stop_arm) * 1000:.0f} mm'))

    def _after_stop(self, t, arm):
        c = self._client
        stopped = c.target_stopped
        if stopped and not self._stopped:
            self._stop, self._stop_arm, self._stop_goal, self._strayed = t, arm, None, 0.0
        self._stopped = stopped
        if self._stop is None:
            return
        # The frozen target and the news of the stop are two messages: let both arrive.
        if stopped and self._stop_goal is None and t - self._stop > 0.05:
            self._stop_goal = c.goal(*self._offset)
        self._last_arm = arm
        self._strayed = max(self._strayed, math.dist(arm, self._stop_arm))

    def summary(self):
        for name, (speed, t) in self._peaks.items():
            say(f'  {name}: top speed {speed:.2f} m/s at {t:.1f} s, oldest data '
                f'{self._ms(self._ages[name])} ms')
        if self._arm_age is None:
            say('  arm: no position from TF, its numbers above are missing')
        if self._farthest is not None:
            say(f'  farthest from the goal while following: {self._farthest * 1000:.0f} mm')
        if self._stop is not None:
            say(f'  target stopped at {self._stop:.1f} s (hand pulling away). From where the arm '
                'was then (x away from the robot, y left, z up):')
            say(f'    goal it stopped at   {self._vector(self._stop_goal)}')
            say(f'    arm at the end       {self._vector(self._last_arm)}, at most '
                f'{self._strayed * 1000:.0f} mm on the way')

    def _vector(self, point):
        if point is None:
            return '--'
        x, y, z = (1000 * (a - b) for a, b in zip(point, self._stop_arm))
        return f'{math.hypot(x, y, z):.0f} mm (x {x:+.0f}, y {y:+.0f}, z {z:+.0f})'

    @staticmethod
    def _number(value):
        return ' -- ' if value is None else f'{value:.2f}'

    @staticmethod
    def _ms(value):
        return ' --' if value is None else f'{value * 1000:3.0f}'


class Client(Node):
    """The topics and actions a handover needs."""

    def __init__(self):
        super().__init__('handover_real')
        self.hand = None         # (time, position) of the newest hand measurement
        self.estimate = None     # the same of the hand estimator
        self.target_time = None  # when the newest handover target arrived
        self.target = None       # its pose
        self.target_stopped = False  # the target stands still for a retreating hand (debug)
        self.scenario = None     # (name, seed) the hand reports
        self.hand_started = self.hand_ended = self.release = None  # times
        self.settled = None      # stamp (s) of the first sample with the arm settled at the hand
        self.feedback = None
        self.hand_speed = None   # Speed of the hand, only in a run with debug on
        self._tf = None          # TF buffer, from the first debug on
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, HAND, self._on_hand, 10)
        self.create_subscription(Odometry, '/hand_estimator/odometry', self._on_estimate, 10)
        self.create_subscription(Odometry, TARGET, self._on_target, 10)
        self.create_subscription(String, '/hand_sim/scenario', self._on_scenario, latched)
        self.create_subscription(String, '/hand_sim/event', self._on_event, 50)
        self.create_subscription(Header, '/handover/release', self._on_release, 10)
        self.create_subscription(Float64MultiArray, '/handover_settled/state', self._on_settled,
                                 50)
        self.release_pub = self.create_publisher(Header, '/handover/release', 10)
        self.start_hand = self.create_publisher(Empty, '/hand_sim/start', 10)
        self.follow = ActionClient(self, Follow, '/motion/follow')
        self.home = ActionClient(self, MoveToJoints, '/motion/move_to_joints')
        self.parameters = {node: self.create_client(
            SetParametersAtomically, f'/{node}/set_parameters_atomically')
            for node in ('handover_target', 'handover_settled')}

    def _on_hand(self, msg):
        p = msg.pose.pose.position
        self.hand = (time.monotonic(), (p.x, p.y, p.z))
        speed = self.hand_speed
        if speed is not None:
            speed.add(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, self.hand[1])

    def _on_estimate(self, msg):
        p = msg.pose.pose.position
        self.estimate = (time.monotonic(), (p.x, p.y, p.z))

    def _on_target(self, msg):
        self.target_time = time.monotonic()
        self.target = msg.pose.pose

    def _on_target_state(self, msg):
        self.target_stopped = int(msg.data[1]) == 1  # [t, mode (1 stopped), ...]

    def _on_scenario(self, msg):
        resolved = json.loads(msg.data)
        self.scenario = (resolved['name'], resolved['seed'])

    def _on_event(self, msg):
        event = json.loads(msg.data)
        if event['kind'] == 'end':
            self.hand_ended = time.monotonic()
        elif self.hand_started is None:
            self.hand_started = time.monotonic()

    def _on_release(self, _msg):
        if self.release is None:
            self.release = time.monotonic()

    def _on_settled(self, msg):
        stamp, settled = msg.data[:2]  # [t, settled (0/1), distance, motion, streak]
        if settled > 0.5 and self.settled is None:
            self.settled = stamp

    def set_offset(self, offset, turns):
        """Tell target and success detector the offset (x, y, z); return '' or what went wrong."""
        request = SetParametersAtomically.Request(parameters=[
            Parameter('offset', value=[float(v) for v in offset]).to_parameter_msg(),
            Parameter('offset_turns', value=turns).to_parameter_msg()])
        for node, client in self.parameters.items():
            if not client.wait_for_service(5.0):
                return f'{node} does not answer'
            answer = client.call_async(request)
            if not until(answer.done, 5.0):
                return f'{node} does not answer'
            result = answer.result().result
            if not result.successful:
                return f'{node}: {result.reason}'
        return ''

    def send_release(self):
        """Send the release signal as handover_settled does with release_source auto."""
        self.release_pub.publish(Header(stamp=Time(seconds=self.settled).to_msg(),
                                        frame_id='auto'))

    def watch_arm(self, tcp_topic=None):
        """
        Listen to the tool point pose and the target's state from now on, for arm() and Debug.

        tcp_topic: Follow's TCP pose (--tcp-source joints), what Follow steers by; None: TF.
        """
        if self._tf is not None or getattr(self, '_tcp_watched', False):
            return
        if tcp_topic:
            self._tcp_watched = True
            self.create_subscription(PoseStamped, tcp_topic, self._on_tcp_pose,
                                     qos_profile_sensor_data)
        else:
            self._tf = Buffer()
            self._tf_listener = TransformListener(self._tf, self)
        self.create_subscription(Float64MultiArray, '/handover_target/state',
                                 self._on_target_state, 50)

    def _on_tcp_pose(self, msg):
        p = msg.pose.position
        self._tcp = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, (p.x, p.y, p.z))

    def goal(self, offset, turns):
        """Return the point Follow aims at: the target plus offset (x, y, z), turned or not."""
        p = self.target.position
        if turns:
            offset = turned(offset, self.target.orientation)
        return tuple(a + b for a, b in zip((p.x, p.y, p.z), offset))

    def arm(self):
        """Return (stamp, position, age) of the newest tool point pose, None without one."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._tf is None:  # Follow's TCP pose topic
            tcp = getattr(self, '_tcp', None)
            return None if tcp is None else (tcp[0], tcp[1], now - tcp[0])
        try:
            tf = self._tf.lookup_transform('base', 'fer_hand_tcp', Time())
        except TransformException:
            return None
        stamp = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        p = tf.transform.translation
        return stamp, (p.x, p.y, p.z), now - stamp

    def on_feedback(self, msg):
        self.feedback = msg.feedback

    def tracked(self):
        """Hand, estimate and target are current, and the estimate is at the hand."""
        if None in (self.hand, self.estimate, self.target_time):
            return False
        oldest = min(self.hand[0], self.estimate[0], self.target_time)
        return (time.monotonic() - oldest < 0.2
                and math.dist(self.hand[1], self.estimate[1]) < 0.01)


class Session:
    """The menu and what it starts."""

    def __init__(self, args, client, log):
        self.args = args
        self.client = client
        self.log = log
        self.scenarios = self._load_scenarios()
        self.scenario = self.match(args.scenario)
        self.seed = args.seed
        self.robot = None
        self.hand = None
        self.hand_fresh = False  # the hand waits at its rest point for its first start
        # (offset, mode) the robot's handover nodes run with; they get them from the launch
        self.applied = (args.offset, args.orientation_mode)
        if args.debug:
            client.watch_arm(tcp_topic(args))

    # --- scenarios -------------------------------------------------------------------------

    @staticmethod
    def _load_scenarios():
        folder = os.path.join(get_package_share_directory('fer_hand_sim'), 'scenarios')
        found = {}
        for file in sorted(os.listdir(folder)):
            if file.endswith('.yaml') and file != 'regions.yaml':
                with open(os.path.join(folder, file)) as f:
                    spec = yaml.safe_load(f)
                found[file[:-5]] = f"[{spec['class']}] {spec['purpose']}"
        return found

    def match(self, text):
        """Return the scenario that text names or begins; raise ValueError otherwise."""
        if text in self.scenarios:
            return text
        hits = [n for n in self.scenarios if text and n.lower().startswith(text.lower())]
        if len(hits) != 1:
            what = 'fits ' + ', '.join(hits) if hits else 'unknown'
            raise ValueError(f"scenario '{text}': {what} (l lists them)")
        return hits[0]

    def list_scenarios(self):
        for name, text in self.scenarios.items():
            say(f"{'*' if name == self.scenario else ' '} {name:<20} {text}")
        say('N human-like, P perturbed, S stress (the hand jumps). H*: hand outside the '
            'workspace box, the arm holds at its edge.')

    # --- processes -------------------------------------------------------------------------

    def already_running(self):
        """Return what of a robot stack or a hand is already up."""
        time.sleep(2.0)  # discovery
        found = [f'{n} running' for n in self.client.get_node_names()
                 if n in ('fer_moveit_motion_server', 'move_group', 'fer_hand_sim')]
        return found

    def _v2_params(self):
        """Write fer_handover's parameters with the v2 ones on top next to the log; return path."""
        folder = os.path.join(get_package_share_directory('fer_handover'), 'config')
        with open(os.path.join(folder, 'hand_estimator.yaml')) as f:
            params = yaml.safe_load(f)
        with open(os.path.join(folder, 'anticipation_v2.yaml')) as f:
            overlay = yaml.safe_load(f)
        for node, section in overlay.items():
            params[node]['ros__parameters'].update(section['ros__parameters'])
        if self.args.look_ahead is not None:
            params['handover_target']['ros__parameters']['cv_horizon_max'] = self.args.look_ahead
        path = os.path.splitext(self.log.name)[0] + '_v2.yaml'
        with open(path, 'w') as f:
            yaml.safe_dump(params, f, sort_keys=False)
        return path

    def start(self):
        """Start robot and hand; return whether they came up."""
        a = self.args
        command = ['ros2', 'launch', 'fer_handover', 'handover_robot.launch.py', 'stage:=F',
                   f'tracker_topic:={HAND}', f'hardware:={a.hardware}',
                   f'use_rviz:={str(a.rviz).lower()}', f'speed_scaling:={a.follow_speed}',
                   f'home_speed_scaling:={a.home_speed}',
                   f'orientation_mode:={a.orientation_mode}', f'offset_z:={a.offset}',
                   # handover_settled reads this only at its start; manual leaves the signal to
                   # this script, so the menu can switch it (_follow_hand)
                   'release_source:=manual', self._ahead_band(), self._tcp_source()]
        if a.variant == 'v2':
            # the launch always reports anticipation v1; handover_target logs what it runs
            command += [f'handover_params_file:={self._v2_params()}']
        if a.hardware == 'mock':
            command += ['arm_control_type:=position', 'hand_control_type:=position']
        else:
            command += [f'robot_ip:={a.robot_ip}']
        say(f'starting the robot ({a.hardware}), up to 90 s ...')
        self.robot = Process(command, self.log)
        c = self.client
        if not self.restart_hand():
            return False
        until(lambda: not self.robot.running() or (
            c.home.server_is_ready() and c.follow.server_is_ready() and c.tracked()), 90.0)
        if not self.robot.running():
            say('the robot launch ended, see the log')
            return False
        if not (c.home.server_is_ready() and c.follow.server_is_ready() and c.tracked()):
            say('the robot is not ready after 90 s, see the log')
            return False
        return True

    def restart_hand(self):
        """Start the hand with the chosen scenario, at rest; return whether it reports it."""
        c = self.client
        if self.hand is not None:
            self.hand.stop()
        self.hand_fresh = False
        c.scenario = c.hand = None
        self.hand = Process(
            [os.path.join(get_package_prefix('fer_hand_sim'), 'lib', 'fer_hand_sim',
                          'hand_sim_node'),
             '--ros-args', '-r', '__node:=fer_hand_sim', '--params-file',
             os.path.join(get_package_share_directory('fer_hand_sim'), 'config', 'hand_sim.yaml'),
             '-p', 'motion:=scenario', '-p', f'scenario_file:={self.scenario}',
             '-p', f'seed:={self.seed}', '-p', 'autostart:=false'], self.log)
        until(lambda: not self.hand.running() or (
            c.scenario == (self.scenario, self.seed) and c.hand is not None), 20.0)
        if c.scenario != (self.scenario, self.seed) or c.hand is None:
            say(f'the simulated hand did not start with {self.scenario}, see the log')
            return False
        self.hand_fresh = True
        return True

    def stop(self):
        for process in (self.hand, self.robot):
            if process is not None:
                process.stop()

    # --- motions ---------------------------------------------------------------------------

    def _outcome(self, result):
        outcome = result.result().result.outcome
        name = OUTCOMES.get(outcome.code, str(outcome.code))
        if outcome.code == Outcome.ROBOT_ERROR:
            say(RECOVERY)
        return name, outcome.message

    def _motion(self, action, goal, what, during):
        """
        Send goal, run during(result), then end the goal if it still runs.

        Return the outcome's name, or None if the goal was not accepted. Every way out (Ctrl+C
        and errors included) first cancels the goal and waits until the arm is at rest.
        """
        self.client.feedback = None
        sent = action.send_goal_async(goal, feedback_callback=self.client.on_feedback)
        interrupted = False
        try:
            if until(sent.done, 10.0) and sent.result().accepted:
                during(sent.result().get_result_async())
        except KeyboardInterrupt:
            interrupted = True
            say('\nCtrl+C: cancelling the motion ...')
        finally:
            with no_interrupt():
                name = self._end(sent, what)
        if interrupted:
            raise KeyboardInterrupt
        return name

    def _end(self, sent, what):
        if not until(sent.done, 5.0):
            say(f'{what}: NO ANSWER from the motion server. If the arm moves: EMERGENCY STOP')
            return None
        handle = sent.result()
        if not handle.accepted:
            say(f'{what}: goal not accepted')
            return None
        result = handle.get_result_async()
        if not until(result.done, 0.3):
            handle.cancel_goal_async()
            if not until(result.done, 15.0):
                say(f'{what}: the cancel is NOT CONFIRMED. If the arm moves: EMERGENCY STOP')
                return None
        name, message = self._outcome(result)
        say(f'{what}: {name}' + (f' ({message})' if message else ''))
        return name

    def go_home(self):
        say(f'home at {self.args.home_speed:.0%} speed ...')
        goal = MoveToJoints.Goal(speed_scaling=self.args.home_speed)
        goal.joints.positions = HOME
        return self._motion(self.client.home, goal, 'home',
                            lambda result: until(result.done, 120.0)) == 'OK'

    def handover(self):
        """Home, then Follow with the hand from its rest point."""
        c = self.client
        wanted = (self.args.offset, self.args.orientation_mode)
        if self.applied != wanted:
            # Before anything moves: they must place the goal point where Follow does.
            self.applied = None
            problem = c.set_offset((0.0, 0.0, wanted[0]), wanted[1] == 'full')
            if problem:
                say(f'no handover, offset and mode not taken: {problem}\n'
                    '(a fer_handover built before this option needs a rebuild)')
                return
            self.applied = wanted
        overruns = self.robot.overruns
        if not self.go_home():
            say('no handover without home')
            return
        if not self.hand_fresh and not self.restart_hand():
            return
        # Follow starts only on a hand at rest that the estimator has caught up with.
        steady = time.monotonic()
        end = steady + 20.0
        while time.monotonic() - steady < 0.5:
            if not c.tracked():
                steady = time.monotonic()
            if time.monotonic() > end:
                say('no handover: no current target from the hand estimator')
                return
            time.sleep(0.02)
        goal = Follow.Goal(target_topic=TARGET, speed_scaling=self.args.follow_speed,
                           orientation_mode=MODES[self.args.orientation_mode])
        goal.offset.z = self.args.offset
        say(f'Follow at {self.args.follow_speed:.0%} speed, orientation '
            f'{self.args.orientation_mode}, offset {self.args.offset * 100:g} cm, anticipation '
            f'{self._variant()}, release '
            f'{self._release()}, {self.scenario} seed '
            f'{self.seed}')
        self._motion(c.follow, goal, 'Follow', self._follow_hand)
        say(f'control loop overruns in this run: {self.robot.overruns - overruns}')

    def _ahead_band(self):
        """Return the robot launch's argument for --meet-hand."""
        return f'follow_ahead_band:={MEET_BAND if self.args.meet_hand else 0.0}'

    def _tcp_source(self):
        """Return the robot launch's argument for --tcp-source."""
        return f'follow_tcp_source:={self.args.tcp_source}'

    def _variant(self):
        ahead = self.args.look_ahead
        return (self.args.variant + ('' if ahead is None else f' look-ahead {ahead:g} s')
                + f", meet-hand {'on' if self.args.meet_hand else 'off'}"
                + (', tcp from TF' if self.args.tcp_source == 'tf' else ''))

    def _release(self):
        return 'on' if self.args.auto_release else 'off'

    def _follow_hand(self, result):
        c = self.client
        if not until(lambda: result.done() or c.feedback is not None, 30.0) or result.done():
            return
        c.hand_started = c.hand_ended = c.release = c.settled = None
        self.hand_fresh = False
        c.start_hand.publish(Empty())
        if not until(lambda: result.done() or c.hand_started is not None, 3.0):
            say('the hand did not start')
            return
        say('the hand moves')
        sent, released, closest = False, False, math.inf
        status = StatusLines()
        debug = None
        if self.args.debug:
            debug = Debug(c, (0.0, 0.0, self.args.offset), self.args.orientation_mode == 'full')
        end = time.monotonic() + 60.0
        while not result.done() and time.monotonic() < end:
            status.update(time.monotonic() - c.hand_started, c.feedback.status)
            closest = min(closest, c.feedback.distance)
            if debug is not None:
                debug.update()
            if self.args.auto_release and c.settled is not None and not sent:
                sent = True  # one per run
                c.send_release()
            if c.release is not None and not released:
                released = True
                say(f'  {c.release - c.hand_started:5.1f} s  release signal (Follow goes on)')
            if c.hand_ended is not None and time.monotonic() - c.hand_ended > TAIL:
                break
            time.sleep(0.02)
        if self.args.auto_release and not released:
            say('  no release signal')
        say(f'  closest to the goal: {closest * 1000:.0f} mm')
        if debug is not None:
            c.hand_speed = None
            debug.summary()

    # --- menu ------------------------------------------------------------------------------

    def command(self, line):
        """Carry out one menu line; return False to quit."""
        word, _, rest = line.strip().partition(' ')
        rest = rest.strip()
        if word == 'q':
            return False
        if word == 'r':
            self.handover()
        elif word == 'h':
            self.go_home()
        elif word == 'l':
            self.list_scenarios()
        elif word == 's':
            self.scenario = self.match(rest)
            self.restart_hand()
        elif word == 'seed':
            if not rest.isdecimal():
                raise ValueError('seed <n>: a whole number, e.g. seed 3')
            self.seed = int(rest)
            self.restart_hand()
        elif self.setting(word, rest):
            pass
        elif word:
            say('r run, s <name> scenario, seed <n>, speed <x>, mode hold|full, offset <m>, '
                'release on|off, debug on|off, h home, l list, q quit')
        return True

    def setting(self, word, rest):
        """Carry out a menu line that changes the next run's settings; return whether it is one."""
        if word == 'speed':
            speed = fraction(rest)
            check_follow(self.args.orientation_mode, speed)
            self.args.follow_speed = speed
        elif word == 'mode':
            check_follow(rest, self.args.follow_speed)
            self.args.orientation_mode = rest
        elif word == 'offset':
            self.args.offset = height(rest)
        elif word == 'variant':
            say(f'anticipation {self.args.variant}. To change it: q, then start again with '
                '--variant v1 or --variant v2')
        elif word == 'meet-hand':
            say(f"meet-hand {'on' if self.args.meet_hand else 'off'}. To change it: q, then start "
                'again with --meet-hand or --no-meet-hand')
        elif word == 'release':
            if rest not in ('on', 'off'):
                raise ValueError('release on or release off')
            self.args.auto_release = rest == 'on'
        elif word == 'debug':
            if rest not in ('on', 'off'):
                raise ValueError('debug on or debug off')
            self.args.debug = rest == 'on'
            if self.args.debug:
                self.client.watch_arm(tcp_topic(self.args))
        else:
            return False
        return True

    def menu(self):
        say('\nready. r run (THE ARM MOVES), h home (THE ARM MOVES), s <name> scenario, seed <n>, '
            'speed <x>, mode hold|full, offset <m>, release on|off, debug on|off, l list, q quit\n'
            'Ctrl+C during a motion cancels it.')
        while True:
            if not self.robot.running():
                say('the robot launch ended, see the log')
                return
            debug = ', debug' if self.args.debug else ''
            try:
                line = input(f'\n[{self.scenario} seed {self.seed}, {self._variant()}, speed '
                             f'{self.args.follow_speed}, {self.args.orientation_mode}, offset '
                             f'{self.args.offset}, release '
                             f'{self._release()}{debug}] > ')
            except (KeyboardInterrupt, EOFError):
                say('')
                return
            try:
                if not self.command(line):
                    return
            except (ValueError, argparse.ArgumentTypeError) as error:
                say(str(error))
            except KeyboardInterrupt:
                say('back in the menu')


def fraction(text):
    """Return text as a speed scaling; raise ArgumentTypeError unless it is in (0, 1]."""
    try:
        value = float(text)
    except ValueError:
        value = 0.0
    if not 0.0 < value <= 1.0:
        raise argparse.ArgumentTypeError('speed must be a number in (0, 1], e.g. 0.2')
    return value


def height(text):
    """Return text as the gripper's height above the hand (m); raise ArgumentTypeError if not."""
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not OFFSET_MIN <= value <= OFFSET_MAX:
        raise argparse.ArgumentTypeError(
            f'offset must be {OFFSET_MIN} to {OFFSET_MAX} (metres), e.g. 0.08')
    return value


def look_ahead(text):
    """Return text as v2's look-ahead (s); raise ArgumentTypeError if it is not one."""
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not 0.0 < value <= LOOK_AHEAD_MAX:
        raise argparse.ArgumentTypeError(
            f'look-ahead must be above 0 and at most {LOOK_AHEAD_MAX} (seconds), e.g. 0.25')
    return value


def check_follow(mode, speed):
    """Raise ValueError unless Follow may run in this orientation mode at this speed."""
    if mode not in MODES:
        raise ValueError('mode hold or mode full')
    if mode == 'full' and speed > FULL_MAX_SPEED:
        raise ValueError(f'orientation full only up to speed {FULL_MAX_SPEED}, not {speed}: it '
                         'overshoots fast turns')


def tcp_topic(args):
    """Return Follow's TCP pose topic for --tcp-source joints, None for tf."""
    return TCP_POSE if args.tcp_source == 'joints' else None


def add_follow_options(p):
    """Add the options handover_tracker.py has too."""
    p.add_argument('--home-speed', type=fraction, default=0.1, help='(0, 1], default 0.1')
    p.add_argument('--follow-speed', '--speed-scaling', type=fraction, default=0.2,
                   help="Follow's speed scaling, (0, 1], default 0.2")
    p.add_argument('--orientation-mode', choices=list(MODES), default='hold',
                   help='hold: the gripper keeps its orientation; full: it turns with the hand '
                        f'(only up to speed {FULL_MAX_SPEED})')
    p.add_argument('--offset', type=height, default=0.10,
                   help=f'gripper above the hand, m, {OFFSET_MIN} to {OFFSET_MAX}, default 0.10')
    p.add_argument('--variant', choices=['v1', 'v2'], default='v1',
                   help='anticipation of the handover target: v1, or v2 (look-ahead from the time '
                        'to reach, gates, smoothing)')
    p.add_argument('--look-ahead', type=look_ahead,
                   help='only with --variant v2: how far ahead of the hand to aim at most, s '
                        "(default: fer_handover's anticipation_v2.yaml, 0.25). Longer runs "
                        'further past a hand that slows down')
    p.add_argument('--meet-hand', action=argparse.BooleanOptionalAction, default=True,
                   help='the arm goes to meet a hand that comes towards it (default); '
                        "--no-meet-hand: it copies the hand's velocity then too, and backs away "
                        'first')
    p.add_argument('--tcp-source', choices=['tf', 'joints'], default='joints',
                   help="where Follow, handover_target and handover_settled take the gripper's "
                        'position from: joints (default: forward kinematics of /fer/joint_states, '
                        "1 kHz, Follow's /motion/tcp_pose) or tf (robot_state_publisher, at most "
                        '20 Hz, as before)')
    p.add_argument('--debug', action=argparse.BooleanOptionalAction, default=False,
                   help='during Follow print distance, hand and arm speed and data ages, then a '
                        'summary')


def check_options(p, args):
    """End with p's usage unless the options fit together."""
    if args.hardware == 'real' and not args.robot_ip:
        p.error('--robot-ip is required for the real robot')
    if args.look_ahead is not None and args.variant != 'v2':
        p.error('--look-ahead needs --variant v2')
    try:
        check_follow(args.orientation_mode, args.follow_speed)
    except ValueError as error:
        p.error(str(error))


def parse():
    p = argparse.ArgumentParser(
        description='The handover on the real robot with the simulated hand, from one terminal.')
    p.add_argument('--robot-ip', default='', help='FCI address; required for --hardware real')
    p.add_argument('--scenario', default='R5_slow_reach', help='first scenario')
    p.add_argument('--seed', type=int, default=1)
    add_follow_options(p)
    p.add_argument('--auto-release', action=argparse.BooleanOptionalAction, default=False,
                   help='send the release signal once the arm has settled at the hand; only a '
                        'message: the gripper stays as it is and Follow goes on')
    p.add_argument('--rviz', action=argparse.BooleanOptionalAction, default=True,
                   help='RViz with the robot and the hand; --no-rviz saves much CPU load')
    p.add_argument('--hardware', choices=['real', 'mock'], default='real')
    args = p.parse_args()
    check_options(p, args)
    return args


def hang_up(_signal, _frame):
    """Terminal closed or terminated: leave as with Ctrl+C, then quit."""
    raise SystemExit(1)


def spin(executor):
    with contextlib.suppress(ExternalShutdownException):
        executor.spin()


def run(args, client):
    """Start everything, show the menu, stop everything; return the exit code."""
    folder = os.environ.get('ROS_LOG_DIR') or os.path.expanduser('~/.ros/log')
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, time.strftime('handover_real_%Y-%m-%d-%H-%M-%S.log'))
    with open(path, 'w') as log:
        try:
            session = Session(args, client, log)
        except ValueError as error:
            say(str(error))
            return 1
        running = session.already_running()
        if running:
            say(f"not started, stop this first: {', '.join(running)}")
            return 1
        say(f'log: {path}')
        try:
            if not session.start():
                return 1
            session.menu()
            return 0
        except KeyboardInterrupt:
            return 1
        finally:
            with no_interrupt():
                signal.signal(signal.SIGHUP, signal.SIG_IGN)
                signal.signal(signal.SIGTERM, signal.SIG_IGN)
                say('stopping the robot programs ...')
                session.stop()


def main():
    args = parse()
    # Ctrl+C belongs to this script (it cancels the motion); rclpy must stay up for the cancel.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGHUP, hang_up)
    signal.signal(signal.SIGTERM, hang_up)
    client = Client()
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    spinning = threading.Thread(target=spin, args=(executor,), daemon=True)
    spinning.start()
    code = 1
    try:
        code = run(args, client)
    except KeyboardInterrupt:
        pass
    finally:
        # The spin thread ends before rclpy does, or the interpreter aborts at exit.
        with no_interrupt():
            executor.shutdown()
            spinning.join(5.0)
            client.destroy_node()
            rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
