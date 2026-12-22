#!/usr/bin/env python3
"""
The handover on the real robot with the real hand tracker, from one terminal. No simulated hand.

    ros2 run fer_handover_demo handover_tracker.py --robot-ip <FCI address>

The tracker bridge must already publish the hand on --tracker-topic (default /hand/pose) as
geometry_msgs/PoseWithCovarianceStamped, in base or a frame TF knows, with its covariance filled.
The script starts fer_handover's handover_robot.launch.py (stage F): the robot, the hand
estimator, handover_target and handover_settled, all on that topic. Nothing moves until asked:

    r          one handover: home, then one Follow goal on /handover_target/odometry
    h          home only
    t          the tracker: rate, frame, position, covariance (nothing moves)
    speed <x>  Follow's speed scaling, (0, 1]
    mode <m>   Follow's orientation mode: hold or full (full only up to speed 0.3)
    offset <m>  the gripper's height above the hand, metres
    release <x>  on: send the release signal once the arm has settled at the hand; off: do not
    debug <x>  on: print distance, speeds and data ages during Follow, and a summary; off: not
    q          quit

The options are handover_real.py's, without the scenario's. The anticipation variant (--variant v1
or v2, --look-ahead) and --meet-hand (on by default) are set at the start only.

A run ends at the release signal (sent by this script with release on, or by you on
/handover/release), when the tracker is lost, after MAX_FOLLOW seconds, or with Ctrl+C: Follow is
cancelled and the arm brakes. The release signal does not open the gripper.

The gripper starts straight above the hand, also when the hand starts tilted (see upright_offset).
hold: it keeps its orientation and stays straight above the hand. full: it turns with the hand
and swings around it, so a hand turned far brings it beside the hand.

Ctrl+C is not a safety function: a second person holds the emergency stop.

--hardware mujoco rehearses it in the simulation (the tracker topic must then be on /clock).
"""
import argparse
import collections
import math
import os
import signal
import sys
import threading
import time

from fer_interfaces.action import Follow, MoveToJoints
from geometry_msgs.msg import PoseWithCovarianceStamped
# The robot process, the cancel handling and the debug output are handover_real.py's.
from handover_real import (add_follow_options, check_options, Client, Debug, hang_up, MODES,
                           no_interrupt, Process, say, Session, spin, StatusLines, TARGET,
                           tcp_topic, until)
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray, Header
from std_srvs.srv import Trigger

FRESH = 0.2          # s, hand, estimate and target must be newer than this before Follow starts
STEADY = 0.5         # s, and stay so for this long, with the hand held still:
STILL_DISTANCE = 0.015  # m, it moves at most this far in that time
STILL_ANGLE = math.radians(3.0)  # and turns at most this much (5 mm at a 10 cm offset)
ESTIMATE_GAP = 0.02  # m, the estimate must be this close to the measured hand before Follow starts
WAIT_HAND = 30.0     # s, for the hand after home
MAX_FOLLOW = 60.0    # s, one Follow goal at most


def upright_offset(orientation, up):
    """
    Return the Follow offset that puts the gripper `up` metres straight above the hand in base.

    Follow takes the offset in the target's orientation (HOLD: the one at the goal's start), so
    (0, 0, up) would lie beside or below a hand that starts tilted. This is (0, 0, up) turned back
    by that orientation. handover_target and handover_settled get the same point: with HOLD as
    (0, 0, up) that does not turn, with FULL as this offset, turning with the hand.
    """
    q = (orientation.x, orientation.y, orientation.z, orientation.w)
    norm = math.sqrt(sum(v * v for v in q))
    x, y, z, w = (v / norm for v in q)
    # the third row of the rotation matrix = its transpose times the z axis
    return (up * 2.0 * (x * z - w * y), up * 2.0 * (y * z + w * x),
            up * (1.0 - 2.0 * (x * x + y * y)))


def angle_between(a, b):
    """Return the angle (rad) between two orientations."""
    p, q = ((v.x, v.y, v.z, v.w) for v in (a, b))
    dot = abs(sum(i * j for i, j in zip(p, q))) / (math.hypot(*p) * math.hypot(*q))
    return 2.0 * math.acos(min(1.0, dot))


class TrackerClient(Node):
    """The topics and actions of a handover with the tracker."""

    def __init__(self, topic, sim_time):
        super().__init__('handover_tracker', parameter_overrides=[
            Parameter('use_sim_time', value=sim_time)])
        self.topic = topic
        self.hand = None         # (time, position) of the newest measurement
        self.message = None      # the newest measurement
        self.estimate = None     # (time, position, orientation) of the hand estimator
        self.target_time = None  # when the newest handover target arrived
        self.target = None       # its pose
        self.target_stopped = False  # the target stands still for a retreating hand (debug)
        self.release = None      # when the release signal came
        self.settled = None      # stamp (s) of the first sample with the arm settled at the hand
        self.hand_started = 0.0  # when Follow started (the name Debug uses)
        self.feedback = None
        self.hand_speed = None   # Speed of the hand, only with debug on
        self._arrivals = collections.deque()
        self._tf = None
        self.create_subscription(PoseWithCovarianceStamped, topic, self._on_hand, 50)
        self.create_subscription(Odometry, '/hand_estimator/odometry', self._on_estimate, 10)
        self.create_subscription(Odometry, TARGET, self._on_target, 10)
        self.create_subscription(Header, '/handover/release', self._on_release, 10)
        self.create_subscription(Float64MultiArray, '/handover_settled/state', self._on_settled,
                                 50)
        self.release_pub = self.create_publisher(Header, '/handover/release', 10)
        self.reset = self.create_client(Trigger, '/handover_settled/reset')
        self.parameters = {node: self.create_client(
            SetParametersAtomically, f'/{node}/set_parameters_atomically')
            for node in ('handover_target', 'handover_settled')}
        self.follow = ActionClient(self, Follow, '/motion/follow')
        self.home = ActionClient(self, MoveToJoints, '/motion/move_to_joints')

    # What Debug needs, and the target as goal() reads it
    watch_arm = Client.watch_arm
    _on_tcp_pose = Client._on_tcp_pose
    arm = Client.arm
    goal = Client.goal
    _on_target = Client._on_target
    _on_target_state = Client._on_target_state
    on_feedback = Client.on_feedback
    set_offset = Client.set_offset
    send_release = Client.send_release
    _on_settled = Client._on_settled
    _on_release = Client._on_release

    def _on_hand(self, msg):
        now = time.monotonic()
        p = msg.pose.pose.position
        self.hand = (now, (p.x, p.y, p.z))
        self.message = msg
        self._arrivals.append(now)
        while now - self._arrivals[0] > 1.0:
            self._arrivals.popleft()
        speed = self.hand_speed
        if speed is not None:
            speed.add(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, self.hand[1])

    def _on_estimate(self, msg):
        p = msg.pose.pose.position
        self.estimate = (time.monotonic(), (p.x, p.y, p.z), msg.pose.pose.orientation)

    def problem(self):
        """Return why Follow may not start now, '' if it may."""
        now = time.monotonic()
        if self.hand is None or now - self.hand[0] > FRESH:
            return f'no hand on {self.topic}'
        covariance = self.message.pose.covariance
        if not all(covariance[i * 7] > 0.0 for i in range(6)):
            return (f'{self.topic} has no covariance (its diagonal must be > 0): the hand '
                    'estimator needs it from the tracker bridge')
        if self.estimate is None or now - self.estimate[0] > FRESH:
            return 'no estimate from hand_estimator (is the tracker frame known to TF?)'
        if self.target is None or now - self.target_time > FRESH:
            return 'no target from handover_target'
        if (self.message.header.frame_id == 'base'
                and math.dist(self.hand[1], self.estimate[1]) > ESTIMATE_GAP):
            return 'the estimate is not at the hand yet (hold the hand still)'
        return ''

    def moved(self, since):
        """Return how the hand moved since that estimate, '' if it was held still."""
        if since is None:
            return 'no estimate from hand_estimator'
        _, position, orientation = self.estimate
        distance = math.dist(position, since[1])
        angle = angle_between(orientation, since[2])
        if distance <= STILL_DISTANCE and angle <= STILL_ANGLE:
            return ''
        return (f'the hand is not held still (moved {distance * 1000:.0f} mm, turned '
                f'{math.degrees(angle):.0f} deg)')

    def describe(self):
        """Print what arrives from the tracker."""
        if self.hand is None or time.monotonic() - self.hand[0] > 1.0:
            say(f'tracker: nothing on {self.topic} (PoseWithCovarianceStamped, reliable). '
                f'Publishers: {self.count_publishers(self.topic)}')
            return
        m = self.message
        sigma = [math.sqrt(max(m.pose.covariance[i * 7], 0.0)) for i in (0, 3)]
        age = (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds * 1e-6
        x, y, z = self.hand[1]
        say(f'tracker: {len(self._arrivals)} Hz, frame {m.header.frame_id!r}, hand at '
            f'({x:.3f}, {y:.3f}, {z:.3f}) m, stamp {age:.0f} ms old, sigma '
            f'{sigma[0] * 1000:.1f} mm / {math.degrees(sigma[1]):.1f} deg')
        if self.estimate is not None:
            x, y, z = self.estimate[1]
            say(f'estimate in base: ({x:.3f}, {y:.3f}, {z:.3f}) m')
        say(self.problem() or 'ready for Follow')


class TrackerSession(Session):
    """The menu and what it starts: the robot and the handover nodes, no hand."""

    def __init__(self, args, client, log):
        self.args = args
        self.client = client
        self.log = log
        self.robot = None
        self.goal_offset = None  # (offset, turns) handover_target runs with
        if args.debug:
            client.watch_arm(tcp_topic(args))

    def already_running(self):
        """Return what of a robot stack is already up; the hand may be (handover() counts it)."""
        return [name for name in super().already_running() if not name.startswith('fer_hand_sim')]

    def start(self):
        """Start robot and handover nodes; return whether they came up."""
        a, c = self.args, self.client
        command = ['ros2', 'launch', 'fer_handover', 'handover_robot.launch.py', 'stage:=F',
                   f'tracker_topic:={a.tracker_topic}', f'hardware:={a.hardware}',
                   f'use_rviz:={str(a.rviz).lower()}', f'speed_scaling:={a.follow_speed}',
                   f'home_speed_scaling:={a.home_speed}',
                   f'orientation_mode:={a.orientation_mode}', f'offset_z:={a.offset}',
                   # read only at the start; manual leaves the signal to this script
                   'release_source:=manual', self._ahead_band(), self._tcp_source(),
                   'person_direction:=' + ' '.join(str(v) for v in a.person_direction)]
        if a.variant == 'v2':
            # the launch always reports anticipation v1; handover_target logs what it runs
            command += [f'handover_params_file:={self._v2_params()}']
        if a.hardware == 'real':
            command += [f'robot_ip:={a.robot_ip}']
        say(f'starting the robot ({a.hardware}), up to 90 s ...')
        self.robot = Process(command, self.log)

        def ready():
            # home is planned around the world model's objects: refused until its service is up
            return (c.home.server_is_ready() and c.follow.server_is_ready()
                    and c.reset.service_is_ready()
                    and any(name == '/world_model/query_objects'
                            for name, _ in c.get_service_names_and_types()))
        until(lambda: not self.robot.running() or ready(), 90.0)
        if not self.robot.running():
            say('the robot launch ended, see the log')
            return False
        if not ready():
            say('the robot is not ready after 90 s, see the log')
            return False
        until(lambda: not c.problem(), 3.0)
        c.describe()
        return True

    def stop(self):
        if self.robot is not None:
            self.robot.stop()

    def handover(self):
        """Home, then one Follow goal on the handover target."""
        c, a = self.client, self.args
        sources = sorted(i.node_name for i in c.get_publishers_info_by_topic(a.tracker_topic))
        if len(sources) != 1:
            say(f'no handover: {len(sources)} publishers on {a.tracker_topic} '
                f"({', '.join(sources) or 'none'}), exactly one (the tracker) expected")
            return
        overruns = self.robot.overruns
        if not self.go_home():
            say('no handover without home')
            return
        say('show the hand to the tracker and hold it still ...')
        # Follow keeps the offset's direction from the hand's orientation at its start.
        steady, still = time.monotonic(), c.estimate
        end = steady + WAIT_HAND
        while time.monotonic() - steady < STEADY:
            problem = c.problem() or c.moved(still)
            if problem:
                steady, still = time.monotonic(), c.estimate
                if steady > end:
                    say(f'no handover: {problem}')
                    return
            time.sleep(0.02)
        # Target and success detector must place the goal point where Follow does.
        full = a.orientation_mode == 'full'
        offset = upright_offset(c.target.orientation, a.offset)
        self.goal_offset = (offset if full else (0.0, 0.0, a.offset), full)
        problem = c.set_offset(*self.goal_offset)
        if problem:
            say(f'no handover, offset and mode not taken: {problem}')
            return
        answer = c.reset.call_async(Trigger.Request())
        if not until(answer.done, 5.0) or not answer.result().success:
            say('no handover: handover_settled did not reset')
            return
        problem = c.problem() or c.moved(still)
        if problem:
            say(f'no handover: {problem}')
            return
        c.release = c.settled = None
        goal = Follow.Goal(target_topic=TARGET, speed_scaling=a.follow_speed,
                           orientation_mode=MODES[a.orientation_mode])
        if not full:
            offset = upright_offset(c.target.orientation, a.offset)  # the newest
        goal.offset.x, goal.offset.y, goal.offset.z = offset
        say(f'Follow at {a.follow_speed:.0%} speed, orientation {a.orientation_mode}, '
            f'{a.offset * 100:g} cm above the hand, anticipation {self._variant()}, release '
            f'{self._release()}')
        self._motion(c.follow, goal, 'Follow', self._follow_hand)
        say(f'control loop overruns in this run: {self.robot.overruns - overruns}')

    def _follow_hand(self, result):
        c = self.client
        if not until(lambda: result.done() or c.feedback is not None, 30.0) or result.done():
            return
        c.hand_started = time.monotonic()
        say('the arm follows the hand (Ctrl+C ends it)')
        sent, closest = False, math.inf
        status = StatusLines()
        debug = Debug(c, *self.goal_offset) if self.args.debug else None
        while not result.done():
            t = time.monotonic() - c.hand_started
            status.update(t, c.feedback.status)
            closest = min(closest, c.feedback.distance)
            if debug is not None:
                debug.update()
            if self.args.auto_release and c.settled is not None and not sent:
                sent = True  # one per run
                c.send_release()
            if c.release is not None:
                say(f'  {t:5.1f} s  release signal: Follow ends')
                break
            if t > MAX_FOLLOW:
                say(f'  no release after {MAX_FOLLOW:.0f} s: Follow ends')
                break
            time.sleep(0.02)
        say(f'  closest to the goal: {closest * 1000:.0f} mm')
        if debug is not None:
            c.hand_speed = None
            debug.summary()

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
        elif word == 't':
            self.client.describe()
        elif self.setting(word, rest):
            pass
        elif word:
            say('r run, h home, t tracker, speed <x>, mode hold|full, offset <m>, '
                'release on|off, debug on|off, q quit')
        return True

    def menu(self):
        say('\nready. r run (THE ARM MOVES), h home (THE ARM MOVES), t tracker, speed <x>, '
            'mode hold|full, offset <m>, release on|off, debug on|off, q quit\n'
            'Ctrl+C during a motion cancels it.')
        while True:
            if not self.robot.running():
                say('the robot launch ended, see the log')
                return
            debug = ', debug' if self.args.debug else ''
            try:
                line = input(f'\n[{self.args.tracker_topic}, {self._variant()}, speed '
                             f'{self.args.follow_speed}, {self.args.orientation_mode}, offset '
                             f'{self.args.offset}, release {self._release()}{debug}] > ')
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


def parse():
    p = argparse.ArgumentParser(
        description='The handover on the real robot with the hand tracker, from one terminal.')
    p.add_argument('--robot-ip', default='', help='FCI address; required for --hardware real')
    p.add_argument('--tracker-topic', default='/hand/pose',
                   help='the tracked hand, geometry_msgs/PoseWithCovarianceStamped')
    p.add_argument('--person-direction', type=float, nargs=3, default=[1.0, 0.0, 0.0],
                   metavar=('X', 'Y', 'Z'), help='robot -> person in base, default 1 0 0')
    add_follow_options(p)
    p.add_argument('--auto-release', action=argparse.BooleanOptionalAction, default=True,
                   help='send the release signal once the arm has settled at the hand, which ends '
                        'the run; off: a run ends when you send it on /handover/release')
    p.add_argument('--rviz', action=argparse.BooleanOptionalAction, default=True,
                   help='RViz with the robot; --no-rviz saves much CPU load')
    p.add_argument('--hardware', choices=['real', 'mujoco'], default='real')
    args = p.parse_args()
    check_options(p, args)
    if math.hypot(*args.person_direction[:2]) < 1e-6:
        p.error('--person-direction needs a horizontal part')
    return args


def run(args, client):
    """Start everything, show the menu, stop everything; return the exit code."""
    folder = os.environ.get('ROS_LOG_DIR') or os.path.expanduser('~/.ros/log')
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, time.strftime('handover_tracker_%Y-%m-%d-%H-%M-%S.log'))
    with open(path, 'w') as log:
        session = TrackerSession(args, client, log)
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
    client = TrackerClient(args.tracker_topic, args.hardware == 'mujoco')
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
