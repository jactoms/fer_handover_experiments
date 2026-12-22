"""Record one handover run into an .npz file.

Recorded, each with its stamp in the ROS clock (simulation time in MuJoCo):
  hand     the true hand position (fer_hand_sim's measurement topic): t, x, y, z
  tcp      the gripper (TF base -> fer_hand_tcp, sampled at 50 Hz): t, x, y, z, qx, qy, qz, qw
  state    handover_target's state: t, mode, reason (the first three fields of its ~/state)
  joint7   joint 7's position from the joints topic (--joints-topic): t, angle
  release  the release signals (/handover/release): t
  events   the scenario's events (fer_hand_sim's event topic): stamp, name, scenario time
  meas     the measurement the estimator gets (after the fault injector): t, x, y, z
  est      the estimate (/hand_estimator/odometry): t, x, y, z, vx, vy, vz (velocity in base)
  target   the target Follow follows (/handover_target/odometry): t, x, y, z, vx, vy, vz
  follow_fb  Follow's feedback: t, distance (its TCP to its goal, from its own TF lookup), status
  joint_cmd  the joint trajectories to the controller (--command-topic): t, stamp, points,
           time_from_start of the last point, the last point's 7 joint positions
  tcp_stamp  the stamp of each TF sample of tcp: t, stamp (how old the probe's TF is)

Full records (added later; the arrays above keep their columns, so older recordings and the
analysis scripts stay compatible). "recv" is the receive time in the ROS clock, "wall" in wall time;
q = qx, qy, qz, qw; velocities in base unless noted:
  hand_pose    the true hand: stamp, recv, x, y, z, q
  hand_twist   the true hand velocity (fer_hand_sim's twist topic, analytic): stamp, vx, vy, vz,
               wx, wy, wz
  meas_pose    the measurement: stamp, recv, x, y, z, q, the 6 diagonal entries of its covariance
  est_full     the estimate: stamp, recv, wall, x, y, z, q, vx, vy, vz, wx, wy, wz, then the pose
               covariance (36, row-major, in the header frame) and the twist covariance (36,
               row-major, in child_frame_id as published)
  target_full  the target: stamp, recv, x, y, z, q, vx, vy, vz, wx, wy, wz
  state_full   every field of handover_target's ~/state, plus recv at the end
  motion       the estimator's still probability (IMM only): t, p_still
  innovation   the estimator's consistency output (own filter only): every field
  joints       the joints topic (--joints-topic, default /joint_states; on the real robot
               /fer/joint_states: 1 kHz, stamped when the robot was read) of fer_joint1..7:
               stamp, 7 positions, 7 velocities, 7 efforts
  settled      handover_settled's state: t, settled, distance, motion, streak, recv
  meta         probe version and topics (a JSON string)

meas, est and target let the estimator be judged on its own (error to the true hand, velocity
noise at rest, lag, behaviour in dropouts and outliers), whichever estimator publishes the
Odometry; the full records add orientation, angular velocity, covariances (consistency) and the
joint motion (smoothness).

The probe stops 3 s after the scenario's 'end' event, or after --max-seconds (wall time).

    python3 probe.py runs/N1_1.npz
"""
import argparse
import json
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Header, String
from trajectory_msgs.msg import JointTrajectory
import tf2_ros


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out', help='output .npz file')
    ap.add_argument('--hand-topic', default='/hand_sim/pose')
    ap.add_argument('--hand-twist-topic', default='/hand_sim/twist')
    ap.add_argument('--motion-topic', default='/hand_estimator/motion')
    ap.add_argument('--innovation-topic', default='/hand_estimator/innovation')
    ap.add_argument('--event-topic', default='/hand_sim/event')
    ap.add_argument('--measurement-topic', default='/hand_noisy/pose')
    ap.add_argument('--estimate-topic', default='/hand_estimator/odometry')
    ap.add_argument('--target-topic', default='/handover_target/odometry')
    ap.add_argument('--max-seconds', type=float, default=220.0)
    ap.add_argument('--joints-topic', default='/joint_states',
                    help='the measured arm joints; on the real robot /fer/joint_states '
                         '(joint_state_broadcaster, 1 kHz, stamped when the robot was read) '
                         'instead of /joint_states (joint_state_publisher, 30 Hz)')
    ap.add_argument('--command-topic', default='/effort_trajectory_controller/joint_trajectory',
                    help='the joint trajectories the Cartesian stream sends to the controller')
    ap.add_argument('--wall-time', action='store_true',
                    help='use wall time (hardware:=mock or a robot); default: the /clock')
    args = ap.parse_args()

    rclpy.init()
    node = Node('campaign_probe',
                parameter_overrides=[Parameter('use_sim_time', value=not args.wall_time)])
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    hand, tcp, state, events, release, joint7 = [], [], [], [], [], []
    follow_fb, joint_cmd, tcp_stamp = [], [], []
    meas, est, target = [], [], []
    hand_pose, hand_twist, meas_pose, est_full, target_full = [], [], [], [], []
    state_full, motion, innovation, joints, settled = [], [], [], [], []
    joint_names = [f'fer_joint{i}' for i in range(1, 8)]

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def stamp(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def rotate(q, vec):
        """vec rotated by the unit quaternion q (from child_frame_id into the header frame)."""
        u = np.array([q.x, q.y, q.z])
        return vec + 2.0 * np.cross(u, np.cross(u, vec) + q.w * vec)

    def on_hand(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        hand.append((stamp(m.header), p.x, p.y, p.z))
        hand_pose.append((stamp(m.header), now(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def on_hand_twist(m):
        v, w = m.twist.linear, m.twist.angular
        hand_twist.append((stamp(m.header), v.x, v.y, v.z, w.x, w.y, w.z))

    def on_measurement(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        meas.append((stamp(m.header), p.x, p.y, p.z))
        c = m.pose.covariance
        meas_pose.append((stamp(m.header), now(), p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                          *(c[i * 7] for i in range(6))))

    def odometry_into(rows, full, covariances):
        def store(m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            lin, ang = m.twist.twist.linear, m.twist.twist.angular
            # the twist is in child_frame_id: rotate it into the pose's frame (base)
            vel = rotate(q, np.array([lin.x, lin.y, lin.z]))
            rot = rotate(q, np.array([ang.x, ang.y, ang.z]))
            rows.append((stamp(m.header), p.x, p.y, p.z, *vel))
            row = (stamp(m.header), now()) + ((time.time(),) if covariances else ()) + (
                p.x, p.y, p.z, q.x, q.y, q.z, q.w, *vel, *rot)
            if covariances:
                row += tuple(m.pose.covariance) + tuple(m.twist.covariance)
            full.append(row)
        return store

    def on_state(m):
        state.append(tuple(m.data[:3]))
        state_full.append(tuple(m.data) + (now(),))

    def on_joint_states(m):
        on_joints(m)
        if len(joints) >= 400000 or not all(n in m.name for n in joint_names):
            return
        idx = [m.name.index(n) for n in joint_names]

        def pick(values):
            return [values[i] for i in idx] if len(values) == len(m.name) else [np.nan] * 7
        joints.append((stamp(m.header), *pick(m.position), *pick(m.velocity), *pick(m.effort)))

    def on_joints(m):
        if 'fer_joint7' in m.name and len(joint7) < 200000:
            joint7.append((stamp(m.header), m.position[m.name.index('fer_joint7')]))

    def sample_tcp():
        try:
            tr = buf.lookup_transform('base', 'fer_hand_tcp', rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        t, q = tr.transform.translation, tr.transform.rotation
        tcp.append((now(), t.x, t.y, t.z, q.x, q.y, q.z, q.w))
        tcp_stamp.append((now(), stamp(tr.header)))

    def on_follow_feedback(m):
        # Follow's own view: its distance TCP -> goal, from the TCP pose it looked up itself
        follow_fb.append((now(), m.feedback.distance, m.feedback.status))

    def on_joint_command(m):
        if m.points and len(joint_cmd) < 400000:
            last = m.points[-1]
            joint_cmd.append((now(), stamp(m.header), len(m.points),
                              last.time_from_start.sec + last.time_from_start.nanosec * 1e-9,
                              *list(last.positions)[:7]))

    node.create_subscription(PoseWithCovarianceStamped, args.hand_topic, on_hand, 100)
    node.create_subscription(TwistStamped, args.hand_twist_topic, on_hand_twist, 100)
    node.create_subscription(Float64MultiArray, '/handover_target/state', on_state, 100)
    node.create_subscription(Float64MultiArray, '/handover_settled/state',
                             lambda m: settled.append(tuple(m.data) + (now(),)), 100)
    node.create_subscription(Float64MultiArray, args.motion_topic,
                             lambda m: motion.append(tuple(m.data[:2])), 100)
    node.create_subscription(Float64MultiArray, args.innovation_topic,
                             lambda m: innovation.append(tuple(m.data)), 100)
    node.create_subscription(Header, '/handover/release', lambda m: release.append(now()), 10)
    node.create_subscription(String, args.event_topic,
                             lambda m: events.append(json.loads(m.data)), 50)
    node.create_subscription(JointState, args.joints_topic, on_joint_states, 1000)
    node.create_subscription(PoseWithCovarianceStamped, args.measurement_topic, on_measurement, 100)
    node.create_subscription(Odometry, args.estimate_topic,
                             odometry_into(est, est_full, True), 100)
    node.create_subscription(Odometry, args.target_topic,
                             odometry_into(target, target_full, False), 100)
    node.create_timer(0.02, sample_tcp)
    try:
        from fer_interfaces.action import Follow
        node.create_subscription(Follow.Impl.FeedbackMessage, '/motion/follow/_action/feedback',
                                 on_follow_feedback, 50)
    except ImportError:
        node.get_logger().warn('fer_interfaces not found: Follow feedback not recorded')
    node.create_subscription(JointTrajectory, args.command_topic, on_joint_command, 200)

    t0, end_at = time.time(), None
    while time.time() - t0 < args.max_seconds:
        rclpy.spin_once(node, timeout_sec=0.01)
        if end_at is None and any(e.get('kind') == 'end' for e in events):
            end_at = time.time()
        if end_at is not None and time.time() - end_at > 3.0:
            break
    ev = [(e.get('stamp', 0.0), e.get('name') or e.get('type') or e.get('kind'), e.get('t', 0.0))
          for e in events]
    meta = json.dumps({'probe': 2, 'hand_topic': args.hand_topic,
                       'measurement_topic': args.measurement_topic,
                       'estimate_topic': args.estimate_topic, 'target_topic': args.target_topic,
                       'command_topic': args.command_topic, 'joints_topic': args.joints_topic,
                       'wall_time': args.wall_time})

    def arr(rows):
        # rows of one length; a topic whose field count changed mid-run keeps the common prefix
        if not rows:
            return np.zeros((0, 0))
        n = min(len(r) for r in rows)
        return np.array([r[:n] for r in rows], dtype=float)
    np.savez(args.out, hand=np.array(hand), tcp=np.array(tcp), state=np.array(state),
             joint7=np.array(joint7), release=np.array(release), meas=np.array(meas),
             est=np.array(est), target=np.array(target), follow_fb=np.array(follow_fb),
             joint_cmd=np.array(joint_cmd), tcp_stamp=np.array(tcp_stamp),
             events=np.array(ev, dtype=object), hand_pose=arr(hand_pose),
             hand_twist=arr(hand_twist), meas_pose=arr(meas_pose), est_full=arr(est_full),
             target_full=arr(target_full), state_full=arr(state_full), motion=arr(motion),
             innovation=arr(innovation), joints=arr(joints), settled=arr(settled),
             meta=np.array(meta),
             allow_pickle=True)
    print(f'{args.out}: hand {len(hand)}, tcp {len(tcp)}, state {len(state)}, '
          f'events {len(ev)}, release {len(release)}, meas {len(meas)}, est {len(est)}, '
          f'target {len(target)}, follow_fb {len(follow_fb)}, joint_cmd {len(joint_cmd)}, '
          f'hand_twist {len(hand_twist)}, joints {len(joints)}, motion {len(motion)}, '
          f'innovation {len(innovation)}, settled {len(settled)}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
