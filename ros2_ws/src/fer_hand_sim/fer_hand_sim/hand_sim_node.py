"""
The simulated receiver's hand, connected to ROS 2: a scripted pose, no physics.

The hand is a pose moved by `motion`: static / sine / random (motions.py, smoke tests), or
scenario: a literature-based scenario file resolved with `seed` (fer_hand_sim/scenario,
scenarios/*.yaml). A scenario starts at t = 0 when /hand_sim/start arrives (or at once with
autostart); until then the hand rests at the scenario's rest point. Each start restarts it.

The pose is the motion sampled at the node's ROS clock on every tick: with use_sim_time:=true
(the robot in MuJoCo) that is the robot simulation's /clock, so the hand and the robot share one
clock; without it, wall time. With use_sim_time the hand waits until the first /clock message.

Publishes, at publish_rate_hz, in frame_id (default base, as a calibrated tracker reports):
  - /hand_sim/pose             geometry_msgs/PoseWithCovarianceStamped: the hand as a tracker
                               measurement (covariance 0: exact); what the estimator and the
                               fault injector (fer_hand_faults) read
  - /hand_sim/marker           visualization_msgs/Marker (10 Hz): the hand block (hand_size,
                               hand_color) at its pose, for RViz
  Scenario mode only, for analysis (the robot side never reads them):
  - /hand_sim/twist            geometry_msgs/TwistStamped: true hand velocity and angular
                               velocity (frame_id; analytic)
  - /hand_sim/event            std_msgs/String: JSON per scenario event (phase changes,
                               perturbations, start, end) with scenario time and ROS stamp
  - /hand_sim/scenario         std_msgs/String (transient local): the resolved scenario, JSON
Subscribes:
  - /hand_sim/target           geometry_msgs/PointStamped: moves the hand there; overrides
                               `motion` from then on
  - /hand_sim/start            std_msgs/Empty (scenario mode): t = 0 of the scenario
"""
from __future__ import annotations

from fer_hand_sim.motions import HandMotion
from fer_hand_sim.node_main import run_node
from fer_hand_sim.scenario.loader import resolve
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker

MARKER_HZ = 10.0  # the marker only needs a slow refresh


class HandSim:
    """Samples the hand's motion at the ROS clock and publishes it."""

    def __init__(self, node: Node) -> None:
        self._node = node
        p = node.declare_parameter
        p('frame_id', 'base')
        p('publish_rate_hz', 100.0)
        p('hand_size', [0.10, 0.08, 0.03])
        p('hand_color', [0.95, 0.75, 0.6, 1.0])
        p('motion', 'sine')
        p('start_position', [0.45, 0.0, 0.35])
        p('sine_amplitude', [0.1, 0.25, 0.04])
        p('sine_frequency', 0.08)
        p('sine_rotation_amplitude', [0.0, 0.0, 0.0])
        p('random_range', [0.1, 0.25, 0.04])
        p('random_speed', 0.1)
        p('random_seed', 0)
        p('random_center', node.get_parameter('start_position').value)
        p('random_keepout_radius', 0.0)
        p('scenario_file', '')
        p('seed', 0)
        p('autostart', True)

        g = lambda name: node.get_parameter(name).value  # noqa: E731
        self._frame = g('frame_id')
        self._size = [float(v) for v in g('hand_size')]
        self._color = [float(v) for v in g('hand_color')]
        if len(self._size) != 3 or len(self._color) != 4:
            raise ValueError('hand_size needs 3 values, hand_color 4 (r, g, b, a)')
        self._scenario = None  # motion source in scenario mode
        self._motion = None
        if g('motion') == 'scenario':
            if not g('scenario_file'):
                raise ValueError("motion 'scenario' needs scenario_file")
            self._resolved = resolve(g('scenario_file'), g('seed'))
            self._scenario = self._resolved.source()
        else:
            self._motion = HandMotion(
                motion=g('motion'),
                start=g('start_position'),
                sine_amplitude=g('sine_amplitude'),
                sine_frequency=g('sine_frequency'),
                random_range=g('random_range'),
                random_speed=g('random_speed'),
                random_seed=g('random_seed'),
                random_center=g('random_center'),
                random_keepout_radius=g('random_keepout_radius'),
                sine_rotation_amplitude=g('sine_rotation_amplitude'),
            )
        rate_hz = g('publish_rate_hz')
        if rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be > 0')
        self._period = 1.0 / rate_hz
        self._clock0 = None   # ROS time (s) of the first tick: the motions' t = 0
        self._t0 = None       # motion time of the scenario's t = 0 (None: not started)
        self._last_event_t = 0.0
        self._target = None
        self._position = list(g('start_position'))
        self._orientation = [0.0, 0.0, 0.0, 1.0]  # (x, y, z, w)

        self._pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/hand_sim/pose', 50)
        self._marker_pub = node.create_publisher(Marker, '/hand_sim/marker', 10)
        node.create_subscription(PointStamped, '/hand_sim/target', self._on_target, 10)
        if self._scenario is not None:
            self._twist_pub = node.create_publisher(TwistStamped, '/hand_sim/twist', 10)
            self._event_pub = node.create_publisher(String, '/hand_sim/event', 50)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_publisher(String, '/hand_sim/scenario', latched).publish(
                String(data=self._resolved.to_json()))
            node.create_subscription(Empty, '/hand_sim/start', self._on_start, 10)

        self._marker_every = max(1, round(rate_hz / MARKER_HZ))
        self._ticks = 0
        self._autostart = self._scenario is not None and g('autostart')
        node.create_timer(self._period, self._tick)
        if self._scenario is not None:
            r = self._resolved
            motion = (f"scenario '{r.name}' (class {r.cls}, seed {r.seed}, attempt {r.attempt}, "
                      f'{self._scenario.end_time:.1f} s)')
            if not g('autostart'):
                motion += ', waiting for /hand_sim/start'
        else:
            motion = f"motion '{self._motion.motion}'"
        node.get_logger().info(
            f"hand_sim: {motion}, {rate_hz:.0f} Hz on /hand_sim/pose in '{self._frame}'")

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _time(self) -> float:
        """Motion time: s since the first tick on the node's clock."""
        return self._now() - self._clock0

    def _on_target(self, msg: PointStamped) -> None:
        self._target = [msg.point.x, msg.point.y, msg.point.z]

    def _on_start(self, _msg: Empty) -> None:
        if self._clock0 is not None:
            self._start(self._time())

    def _start(self, t: float) -> None:
        """Start (or restart) the scenario: its t = 0 is now."""
        restart = self._t0 is not None
        self._t0 = t
        self._last_event_t = -1e-9  # events at t = 0 are published too
        self._node.get_logger().info(
            f"hand_sim: scenario '{self._resolved.name}' {'re' if restart else ''}started")

    def _scenario_time(self, t: float) -> float:
        """Scenario time at motion time t; -1 before the start (the hand rests)."""
        return -1.0 if self._t0 is None else t - self._t0

    def _tick(self) -> None:
        if self._clock0 is None:
            self._clock0 = self._now()
            if self._autostart:
                self._start(0.0)
        t = self._time()
        if self._target is not None:
            self._position = self._target
        elif self._scenario is not None:
            state = self._scenario.sample(self._scenario_time(t))
            self._position = [float(v) for v in state.position]
            self._orientation = [float(v) for v in state.orientation]
        else:
            self._position = [float(v) for v in self._motion.position(t, self._period)]
            self._orientation = [float(v) for v in self._motion.orientation(t)]
        self._publish(t)

    def _publish(self, t: float) -> None:
        stamp = self._node.get_clock().now().to_msg()
        self._ticks += 1
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self._frame
        position, orientation = pose.pose.pose.position, pose.pose.pose.orientation
        position.x, position.y, position.z = self._position
        orientation.x, orientation.y, orientation.z, orientation.w = self._orientation
        self._pose_pub.publish(pose)
        if self._scenario is not None:
            self._publish_scenario(pose.header, t)
        if self._ticks % self._marker_every == 0:
            marker = Marker()
            marker.header = pose.header
            marker.ns = 'hand_sim'
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose = pose.pose.pose
            marker.scale.x, marker.scale.y, marker.scale.z = self._size
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = self._color
            self._marker_pub.publish(marker)

    def _publish_scenario(self, header, t_motion: float) -> None:
        """Publish the true velocity and the events that became due since the last tick."""
        t = self._scenario_time(t_motion)
        twist = TwistStamped()
        twist.header = header
        if self._target is None and t >= 0.0:
            state = self._scenario.sample(t)
            v = [float(x) for x in state.velocity]
            w = [float(x) for x in state.angular_velocity]
            twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z = v
            twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z = w
        self._twist_pub.publish(twist)
        if t < 0.0:
            return
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        for event in self._scenario.events_between(self._last_event_t, t):
            # scenario_time: the scenario's clock at `stamp` (the event itself is at `t`)
            self._event_pub.publish(String(data=event.to_json(
                scenario=self._resolved.name, seed=self._resolved.seed, stamp=stamp,
                scenario_time=t, sim_time=t_motion)))
        self._last_event_t = t


def main(args: list[str] | None = None) -> None:
    run_node('fer_hand_sim', HandSim, args)


if __name__ == '__main__':
    main()
