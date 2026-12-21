#!/usr/bin/env python3
"""
Start the simulated hand (/hand_sim/start) each time a Follow goal starts, after start_delay s.

Used by sim_tracker.launch.py. A goal that ends within the delay does not start the hand.
"""
import signal

from action_msgs.msg import GoalStatus, GoalStatusArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty


class StartHandOnFollow(Node):
    """Watch Follow's goals and start the hand once for each."""

    def __init__(self):
        super().__init__('start_hand_on_follow')
        self._delay = self.declare_parameter('start_delay', 1.0).value
        if not self._delay >= 0.0:
            raise ValueError('start_delay must be >= 0')
        self._goal = None   # id of the goal the hand was or will be started for
        self._timer = None  # runs during the delay
        self._start = self.create_publisher(Empty, '/hand_sim/start', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, '/motion/follow/_action/status',
                                 self._on_status, latched)
        self.get_logger().info(
            f'the hand starts {self._delay:g} s after each Follow goal starts')

    def _on_status(self, msg):
        running = [bytes(s.goal_info.goal_id.uuid) for s in msg.status_list
                   if s.status == GoalStatus.STATUS_EXECUTING]
        if self._timer is not None and self._goal not in running:
            self._stop_timer()
            self.get_logger().info('Follow ended before the hand started')
        if running and running[-1] != self._goal:
            self._stop_timer()
            self._goal = running[-1]
            self._timer = self.create_timer(self._delay, self._on_timer)

    def _on_timer(self):
        self._stop_timer()
        self._start.publish(Empty())
        self.get_logger().info('Follow runs: hand started')

    def _stop_timer(self):
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None


def main():
    rclpy.init()
    try:
        rclpy.spin(StartHandOnFollow())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C on a launch sends SIGINT twice (terminal and launch): shut down only once.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
