#!/usr/bin/env python3
"""
Friction of every arm joint, measured the same way on the real FER and in MuJoCo.

One joint at a time moves around a pose, the other joints hold. Per joint: centre -> +stroke ->
-stroke -> centre at each speed (constant speed, smooth start and stop), then small reversals of
--small rad, with a hold after every move. All poses, each --passes times (fit on the first pass,
check on the second).

Moves go straight to effort_trajectory_controller (FollowJointTrajectory), WITHOUT collision
planning; only the way to each pose is planned (MoveToJoints). Before anything moves, the script
checks every excursion against the joint limits and the height of all joints and the TCP. It does
not know objects: free space around the arm, nobody in reach. On the real robot it asks first.

Fit per joint, from the controller's own state (1 kHz):
    torque = offset + slope*(q - centre) + inertia*qdd + damping*qd + friction*sign(qd)
offset and slope take up gravity errors, so they do not end up in the friction. "creep" is how much
of the holding torque is lost during the holds (0 % = the joint sticks).

    python3 joint_friction_test.py --check                 # plan and safety check, no ROS
    python3 joint_friction_test.py --selftest              # fit on made-up data with known values
    python3 joint_friction_test.py --label test            # robot stack must run (stage A)
    python3 joint_friction_test.py --analyse <run folder>
"""
import argparse
import datetime
import json
import os
import signal
import subprocess
import sys
import time

import numpy as np

JOINTS = [f'fer_joint{i}' for i in range(1, 8)]
Q_MIN = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
Q_MAX = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])
LIMIT_MARGIN = 0.15  # rad
POSES = {  # rad
    'home': [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
    'reach': [0.0, -0.20, 0.0, -2.05, 0.0, 1.85, 0.785],
    'bent': [0.4, -0.45, -0.4, -2.20, 0.5, 1.80, 0.40],
}
SPEEDS = (0.05, 0.1, 0.2, 0.4)  # rad/s
RAMP = 0.3  # s, smooth start and stop of a move
DT = 0.02  # s between trajectory points
STATE = '/effort_trajectory_controller/controller_state'
ACTION = '/effort_trajectory_controller/follow_joint_trajectory'
SERVER = '/fer_moveit_motion_server'
# FER kinematics (Craig DH: a, d, alpha); the TCP is 0.107 + 0.1034 m along the last axis
DH = [(0, 0.333, 0), (0, 0, -np.pi / 2), (0, 0.316, np.pi / 2), (0.0825, 0, np.pi / 2),
      (-0.0825, 0.384, -np.pi / 2), (0, 0, np.pi / 2), (0.088, 0, np.pi / 2)]
KP = np.array([600, 600, 600, 600, 250, 150, 50.0])  # self-test: the controller's gains
KD = np.array([30, 30, 30, 30, 10, 10, 5.0])


# -- plan ------------------------------------------------------------------------------------

def move(start, end, speed):
    """Position, velocity, acceleration every DT from start to end, start excluded."""
    distance, sign = abs(end - start), np.sign(end - start)
    ramp = RAMP
    if distance < speed * ramp:  # too short to reach the speed: keep it, shorten the ramp
        ramp = 0.9 * distance / speed
    total = distance / speed + ramp
    n = max(int(np.ceil(total / DT)), 4)
    t = np.linspace(0.0, total, n + 1)[1:]

    def up(x):  # cosine ramp: position, velocity, acceleration
        x = np.clip(x, 0.0, ramp)
        w = np.pi / ramp
        return speed * (x - np.sin(w * x) / w) / 2, speed * (1 - np.cos(w * x)) / 2, \
            speed * w * np.sin(w * x) / 2

    p1, v1, a1 = up(t)
    p2, v2, a2 = up(total - t)
    mid = np.clip(t - ramp, 0.0, total - 2 * ramp) * speed
    first, last = t <= ramp, t >= total - ramp
    p = np.where(first, p1, np.where(last, distance - p2, speed * ramp / 2 + mid))
    v = np.where(first, v1, np.where(last, v2, speed))
    a = np.where(first, a1, np.where(last, -a2, 0.0))
    return t, start + sign * p, sign * v, sign * a


def joint_plan(centre, args):
    """Times, positions, velocities, accelerations of one joint's test, and its holds."""
    waypoints = [(target, speed, args.hold) for speed in args.speeds
                 for target in (centre + args.stroke, centre - args.stroke, centre)]
    waypoints += [(centre + s * args.small, args.speeds[0], args.hold)
                  for s in (1, -1, 1, 0)]
    clock, at = args.hold, centre
    rows, holds = [(args.hold, centre, 0.0, 0.0)], []
    for target, speed, hold in waypoints:
        t, p, v, a = move(at, target, speed)
        rows += list(zip(clock + t, p, v, a))
        clock += t[-1]
        holds.append((clock, clock + hold))
        clock += hold
        rows.append((clock, target, 0.0, 0.0))
        at = target
    return np.array(rows), holds


def first_move(rows, centre):
    """Distance from the centre and time along the plan's first move."""
    distance = np.abs(rows[:, 1] - centre)
    last = int(np.argmax(distance))
    return distance[:last + 1], rows[:last + 1, 0]


def points_xyz(q):
    """Every joint origin and the TCP in base, m."""
    frame, out = np.eye(4), []
    for (a, d, alpha), theta in zip(DH, q):
        ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
        frame = frame @ np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa],
                                  [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1]])
        out.append(frame[:3, 3].copy())
    out.append((frame @ np.array([0, 0, 0.107 + 0.1034, 1]))[:3])
    return np.array(out)


def check(args):
    """Print the plan; return the problems found."""
    problems, total = [], 0.0
    for name in args.poses:
        centre = np.array(POSES[name])
        heights, reach = [], []
        for j in args.joints:
            total += joint_plan(centre[j - 1], args)[0][-1, 0]
            for offset in np.linspace(-args.stroke, args.stroke, 9):
                q = centre.copy()
                q[j - 1] += offset
                if not (Q_MIN + LIMIT_MARGIN <= q).all() or not (q <= Q_MAX - LIMIT_MARGIN).all():
                    problems.append(f'{name}: joint {j} within {LIMIT_MARGIN} rad of a limit')
                xyz = points_xyz(q)
                heights.append(xyz[2:, 2].min())  # from the elbow outwards
                reach.append(np.linalg.norm(xyz[-1, :2]))
        tcp = points_xyz(centre)[-1]
        print(f'{name:6s} TCP {np.round(tcp, 3)} m, lowest point {min(heights):.3f} m, '
              f'TCP {min(reach):.2f}-{max(reach):.2f} m from the base axis')
        if min(heights) < args.min_height:
            problems.append(f'{name}: lowest point {min(heights):.3f} m < {args.min_height} m')
    print(f'{len(args.poses)} pose(s) x {len(args.joints)} joint(s) x {args.passes} pass(es): '
          f'{total * args.passes / 60:.1f} min of motion, speeds {args.speeds} rad/s')
    return sorted(set(problems))


# -- fit -------------------------------------------------------------------------------------

def smooth(x, half, order, derivative, dt):
    z = np.arange(-half, half + 1) * dt
    c = np.linalg.pinv(np.vander(z, order + 1, increasing=True))[derivative]
    return np.convolve(np.pad(x, half, 'edge'), c[::-1] * max(derivative, 1), 'valid')


def fit(t, q, u, centre, holds=()):
    """Friction model of one joint from its time, position and torque."""
    grid = np.arange(t[0], t[-1], 0.002)
    q, u = np.interp(grid, t, q), np.interp(grid, t, u)
    v, a = smooth(q, 15, 2, 1, 0.002), smooth(q, 15, 2, 2, 0.002)
    us = smooth(u, 15, 2, 0, 0.002)
    use = np.abs(v) > 0.02
    if use.sum() < 200:
        return None
    x = np.column_stack([v, np.sign(v), a, np.ones_like(v), q - centre])[use]
    p = np.linalg.lstsq(x, us[use], rcond=None)[0]
    residual = us[use] - x @ p
    # Below about 0.05 rad/s of damping the sign can turn negative (Stribeck): fit without it then.
    if p[0] < 0:
        p = np.r_[0.0, np.linalg.lstsq(x[:, 1:], us[use], rcond=None)[0]]
        residual = us[use] - x @ p
    kept = []
    for begin, end in holds:
        first, last = (np.interp(s, grid, us) - p[3] - p[4] * (np.interp(s, grid, q) - centre)
                       for s in (begin + 0.5, end - 0.1))
        if abs(first) > 0.3 * abs(p[1]) > 0.02:
            kept.append(last / first)
    return {'damping': p[0], 'friction': p[1], 'inertia': p[2], 'offset': p[3], 'slope': p[4],
            'rms': float(np.sqrt(np.mean(residual ** 2))), 'v_max': float(np.abs(v).max()),
            'creep_percent': float(100 * (1 - np.median(kept))) if kept else None}


def analyse(folder):
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    with open(os.path.join(folder, 'run.json')) as f:
        record = json.load(f)
    kind = get_message('control_msgs/msg/JointTrajectoryControllerState')
    results = []
    for entry in record['tests']:
        if not entry.get('done'):
            continue
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=os.path.join(folder, entry['bag'])),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
        j, rows = entry['joint'] - 1, []
        while reader.has_next():
            m = deserialize_message(reader.read_next()[1], kind)
            rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                         m.reference.positions[j], m.feedback.positions[j], m.output.effort[j]))
        t, ref, q, u = np.array(rows).T
        centre = POSES[entry['pose']][j]
        # Line the plan up with the recorded reference where both first pass half the stroke (its
        # very first change can be the small step from the arm's position to the plan's start).
        rows_planned = joint_plan(centre, argparse.Namespace(**record['args']))[0]
        half = record['args']['stroke'] / 2
        begin = (t[np.argmax(np.abs(ref - centre) > half)]
                 - np.interp(half, *first_move(rows_planned, centre)))
        holds = [(begin + a, begin + b) for a, b in entry['holds']]
        holds = [h for h in holds if h[1] < t[-1]]
        results.append({**{k: entry[k] for k in ('pose', 'pass', 'joint')},
                        **(fit(t, q, u, centre, holds) or {'failed': True})})
    record['results'] = results
    with open(os.path.join(folder, 'run.json'), 'w') as f:
        json.dump(record, f, indent=1)
    report(results)


def report(results):
    keys = ('damping', 'friction', 'inertia', 'offset', 'slope', 'rms', 'v_max', 'creep_percent')
    print('pose   pass joint ' + ' '.join(f'{k[:8]:>8}' for k in keys))
    good = [r for r in results if not r.get('failed')]
    for r in good:
        print(f"{r['pose']:6s} {r['pass']:4d} {r['joint']:5d} " + ' '.join(
            f'{"-":>8}' if r[k] is None else f'{r[k]:8.3f}' for k in keys))
    for r in results:
        if r.get('failed'):
            print(f"{r['pose']} pass {r['pass']} joint {r['joint']}: not enough motion")
    for number in sorted({r['pass'] for r in good}):
        out = {}
        for key in ('damping', 'friction'):
            per = [[r[key] for r in good if r['joint'] == j and r['pass'] == number]
                   for j in range(1, 8)]
            out[key] = ','.join(f'{np.median(p):.2f}' if p else 'nan' for p in per)
        print(f"pass {number}, median over the poses: FER_SIM_DAMPING={out['damping']} "
              f"FER_SIM_FRICTION={out['friction']}")


def selftest(args):
    """Fit made-up joints (rigid, sticking friction) with known values."""
    rng, worst = np.random.default_rng(1), 0.0
    print('joint | damping true/fit | friction true/fit | offset true/fit | creep %')
    for j in range(7):
        inertia, damping = (2.0, 1.0, 1.9, 0.6, 0.2, 0.2, 0.17)[j], rng.uniform(0, 4)
        friction, offset = rng.uniform(0.2, 1.2), rng.uniform(-1, 1)
        rows, holds = joint_plan(0.0, args)
        t = np.arange(0.0, rows[-1, 0], 0.001)
        r = np.interp(t, np.r_[0, rows[:, 0]], np.r_[0, rows[:, 1]])
        rv = np.interp(t, np.r_[0, rows[:, 0]], np.r_[0, rows[:, 2]])
        q, v, qs, us = 0.0, 0.0, np.empty_like(t), np.empty_like(t)
        for i in range(len(t)):
            u = KP[j] * (r[i] - q) + KD[j] * (rv[i] - v)
            free = v + 0.001 * (u - offset - damping * v) / inertia
            v = np.sign(free) * max(abs(free) - 0.001 * friction / inertia, 0.0)
            q += 0.001 * v
            qs[i], us[i] = q, u
        f = fit(t, qs + rng.normal(0, 1e-5, len(t)), us, 0.0, holds)
        creep = '-' if f['creep_percent'] is None else f"{f['creep_percent']:.1f}"
        print(f"{j + 1:5d} | {damping:.2f} / {f['damping']:.2f} | {friction:.2f} / "
              f"{f['friction']:.2f} | {offset:+.2f} / {f['offset']:+.2f} | {creep}")
        worst = max(worst, abs(f['friction'] - friction), abs(f['damping'] - damping) / 5)
    print('self-test', 'PASSED' if worst < 0.06 else 'FAILED', f'(worst {worst:.3f})')
    return 0 if worst < 0.06 else 1


# -- run -------------------------------------------------------------------------------------

class Aborted(Exception):
    pass


def run(args):
    from control_msgs.action import FollowJointTrajectory
    from fer_interfaces.action import MoveToJoints
    from rcl_interfaces.srv import GetParameters
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.signals import SignalHandlerOptions
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('joint_friction_test')
    active = {'goal': None}

    def wait(future, timeout, what):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise Aborted(f'no answer to {what} within {timeout:.0f} s')
        return future.result()

    def send(client, goal, timeout, what):
        handle = wait(client.send_goal_async(goal), 10.0, what)
        if not handle.accepted:
            raise Aborted(f'{what} rejected')
        active['goal'] = handle
        result = wait(handle.get_result_async(), timeout, what).result
        active['goal'] = None
        return result

    def record_bag(path):
        process = subprocess.Popen(['ros2', 'bag', 'record', '-o', path, STATE],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        end = time.monotonic() + 15.0  # started once it subscribes, not after a fixed time
        base = node.count_subscribers(STATE)
        while node.count_subscribers(STATE) <= base:
            if process.poll() is not None or time.monotonic() > end:
                stop_bag(process)
                raise Aborted('the recorder did not start')
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.5)
        return process

    def stop_bag(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)

    folder = None
    try:
        reader = node.create_client(GetParameters, f'{SERVER}/get_parameters')
        planned = ActionClient(node, MoveToJoints, '/motion/move_to_joints')
        direct = ActionClient(node, FollowJointTrajectory, ACTION)
        if not (reader.wait_for_service(10.0) and planned.wait_for_server(10.0)
                and direct.wait_for_server(10.0)):
            raise Aborted('motion server or effort_trajectory_controller not available')
        values = wait(reader.call_async(GetParameters.Request(names=['hardware'])), 5.0,
                      'hardware').values
        hardware = values[0].string_value if values else ''
        if hardware not in ('real', 'mujoco'):
            raise Aborted(f'hardware {hardware!r}: real or mujoco only')
        if hardware == 'real':
            print('The REAL robot will move, joint by joint, WITHOUT collision planning.')
            if input('Free space, nobody in reach, user stop in hand? Type yes: ') != 'yes':
                raise Aborted('not started')
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        out = args.out or os.path.expanduser(
            f'~/data/fer_handover_experiments/results/{hardware}/joint_friction')
        folder = os.path.join(out, f'{stamp}_{hardware}' + (f'_{args.label}' if args.label
                                                            else ''))
        os.makedirs(folder)
        record = {'hardware': hardware, 'started': stamp, 'args': vars(args), 'tests': [],
                  'sim_dynamics': {k: os.environ.get(k) for k in ('FER_SIM_DAMPING',
                                                                  'FER_SIM_FRICTION')}}

        def write():
            with open(os.path.join(folder, 'run.json'), 'w') as f:
                json.dump(record, f, indent=1)

        for number in range(1, args.passes + 1):
            for name in args.poses:
                print(f'pass {number}/{args.passes}: to pose {name}')
                goal = MoveToJoints.Goal(speed_scaling=0.1)
                goal.joints.positions = POSES[name]
                outcome = send(planned, goal, 120.0, 'MoveToJoints').outcome
                if outcome.code != 0:
                    raise Aborted(f'MoveToJoints: {outcome.code} {outcome.message}')
                for j in args.joints:
                    rows, holds = joint_plan(POSES[name][j - 1], args)
                    entry = {'pose': name, 'pass': number, 'joint': j, 'holds': holds,
                             'bag': f'{name}_p{number}_j{j}', 'done': False}
                    record['tests'].append(entry)
                    goal = FollowJointTrajectory.Goal()
                    goal.trajectory.joint_names = JOINTS
                    for t, p, v, a in rows:
                        q, dq, ddq = list(POSES[name]), [0.0] * 7, [0.0] * 7
                        q[j - 1], dq[j - 1], ddq[j - 1] = float(p), float(v), float(a)
                        goal.trajectory.points.append(JointTrajectoryPoint(
                            positions=q, velocities=dq, accelerations=ddq,
                            time_from_start=Duration(seconds=float(t)).to_msg()))
                    print(f'  joint {j}: {rows[-1, 0]:.0f} s')
                    bag = record_bag(os.path.join(folder, entry['bag']))
                    try:
                        result = send(direct, goal, 3 * rows[-1, 0] + 20.0, f'joint {j}')
                    finally:
                        stop_bag(bag)
                    if result.error_code != 0:
                        raise Aborted(f'joint {j}: {result.error_code} {result.error_string}')
                    entry['done'] = True
                    write()
        write()
        code = 0
    except (Aborted, KeyboardInterrupt) as e:
        print(f'aborted: {e or "Ctrl+C"}', file=sys.stderr)
        code = 1
    finally:
        if active['goal'] is not None:  # the controller brakes and holds
            rclpy.spin_until_future_complete(node, active['goal'].cancel_goal_async(),
                                             timeout_sec=5.0)
        node.destroy_node()
        rclpy.try_shutdown()
    if folder:
        print(f'run: {folder}')
        if code == 0:
            analyse(folder)
    return code


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    p.add_argument('--check', action='store_true', help='plan and safety check only')
    p.add_argument('--selftest', action='store_true', help='fit made-up data only')
    p.add_argument('--analyse', metavar='FOLDER', help='analyse a finished run only')
    p.add_argument('--poses', nargs='+', choices=sorted(POSES), default=['home', 'reach', 'bent'])
    p.add_argument('--joints', type=int, nargs='+', choices=range(1, 8), default=list(range(1, 8)))
    p.add_argument('--speeds', type=float, nargs='+', default=list(SPEEDS), help='rad/s')
    p.add_argument('--stroke', type=float, default=0.2, help='rad to each side')
    p.add_argument('--small', type=float, default=0.01, help='rad, small reversals')
    p.add_argument('--hold', type=float, default=1.5, help='s after every move')
    p.add_argument('--passes', type=int, default=2)
    p.add_argument('--min-height', type=float, default=0.15, help='m, lowest allowed point')
    p.add_argument('--out', default='')
    p.add_argument('--label', default='')
    args = p.parse_args()
    if not all(0.02 < s <= 0.5 for s in args.speeds) or not 0.0 < args.stroke <= 0.3 \
            or not 0.0 < args.small <= 0.05 or args.hold < 1.0 or args.passes < 1:
        p.error('speeds in (0.02, 0.5] rad/s, stroke (0, 0.3], small (0, 0.05], hold >= 1 s')
    if args.analyse:
        return analyse(args.analyse)
    if args.selftest:
        return selftest(args)
    problems = check(args)
    if problems:
        print('NOT SAFE:\n  ' + '\n  '.join(problems), file=sys.stderr)
        return 1
    return 0 if args.check else run(args)


if __name__ == '__main__':
    sys.exit(main())
