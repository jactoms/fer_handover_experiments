#!/usr/bin/env python3
"""
Do the controller's messages freeze while other programs start and stop? The arm stands still.

Listens to the controller state (1 kHz) and meanwhile starts and stops small ROS programs that
subscribe to it, as recorder, probe and simulated hand do. Reports every gap above 50 ms between
the stamps of two messages. Sends nothing to the robot. Needs the robot programs (stage A), all
terminals with the same FASTRTPS_DEFAULT_PROFILES_FILE.

    python3 campaign/stall_test.py --seconds 60
"""
import argparse
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile

TOPIC = '/effort_trajectory_controller/controller_state'


def listen(topic, count=None):
    from control_msgs.msg import JointTrajectoryControllerState
    rclpy.init()
    node = Node(f'stall_test_{os.getpid()}')
    stamps = []
    node.create_subscription(
        JointTrajectoryControllerState, topic,
        lambda m: stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
        QoSProfile(depth=2000) if count is None else qos_profile_sensor_data)
    return node, stamps


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    p.add_argument('--seconds', type=float, default=60.0)
    p.add_argument('--topic', default=TOPIC)
    p.add_argument('--child', action='store_true', help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.child:
        node, _ = listen(args.topic, 1)
        rclpy.spin(node)
        return 0
    node, stamps = listen(args.topic)
    end, starts = time.monotonic() + args.seconds, [0]

    def disturb(kind, alive):
        time.sleep(3.0)
        while time.monotonic() < end - alive - 1.0:
            child = subprocess.Popen(
                [sys.executable, os.path.abspath(__file__), '--child', '--topic', args.topic],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            starts[0] += 1
            time.sleep(alive)
            child.send_signal(kind)
            child.wait()

    threads = [threading.Thread(target=disturb, args=a)
               for a in ((signal.SIGINT, 2.6), (signal.SIGKILL, 2.3), (signal.SIGINT, 2.9))]
    for t in threads:
        t.start()
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    for t in threads:
        t.join()
    profile = os.path.basename(os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', 'none'))
    if len(stamps) < 100:
        print(f'only {len(stamps)} messages on {args.topic}: are the robot programs running?')
        return 1
    gaps = [(b - a) * 1e3 for a, b in zip(stamps, stamps[1:])]
    long = [round(g) for g in gaps if g > 50.0]
    print(f'DDS profile {profile}: {len(stamps)} messages in {stamps[-1] - stamps[0]:.0f} s, '
          f'{starts[0]} program starts')
    print(f'gaps above 50 ms: {len(long)} {long[:20]}; above 200 ms: {sum(g > 200 for g in long)}; '
          f'longest {max(gaps):.0f} ms')
    return 0


if __name__ == '__main__':
    sys.exit(main())
