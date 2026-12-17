# fer_hand_sim: the simulated hand

The simulated receiver's hand for the handover experiments: a scripted 6-D pose, sampled at the
ROS clock and published as a tracker measurement (`geometry_msgs/PoseWithCovarianceStamped` in
`base`), the same message a real tracker bridge publishes, so `fer_handover`'s estimator reads
both the same way. No physics and no MuJoCo: nothing acts on a scripted hand.
Its main mode is `scenario`: a literature-based simulated receiver (sum of minimum-jerk units,
seeded scenario files, see "Hand scenarios" below); `static`, `sine` and `random` stay as smoke
tests.
It does not use the robot, `ros2_control` or the bringup. It is a normal ROS 2 node, so every
node on the DDS domain sees its topics.

## The hand

A block of `hand_size` (default 10 × 8 × 3 cm, `hand_color` skin colour), long side along x, so
its turning is visible in RViz. Its centre is the published position; at the rest orientation the
hand frame is aligned with `base` (x towards the receiver, the forearm axis; z up). The rest
orientation stands for the forearm in its neutral (mid) rotation, so turns about x are
pronation/supination from neutral; the block's flat side up is a visual convention, not a palm
facing up.

## Clock

One clock with the robot: on every tick the hand's motion is sampled at the node's ROS clock (no
stepping, no catch-up) and its messages are stamped with it. With `use_sim_time:=true` (launch
argument; the handover launch files set it when the robot runs in MuJoCo) that is the robot
simulation's `/clock`, so the hand slows down and speeds up with the simulation and every stamp
is comparable with the robot's. Without it, wall time (the hand alone, or with the real robot).
With `use_sim_time` the hand waits until the first `/clock` message.

## Interfaces

| Interface | Type | Content |
|---|---|---|
| `/hand_sim/pose` | `geometry_msgs/PoseWithCovarianceStamped` (pub, `publish_rate_hz`, 100 Hz) | The hand pose as a tracker measurement in `frame_id` (`base`), covariance 0 (exact): what `fer_handover`'s estimator (`input_topic`) and `fer_hand_faults` read |
| `/hand_sim/marker` | `visualization_msgs/Marker` (pub, 10 Hz) | The hand block at its pose in `frame_id`; shown in the robot RViz (`fer_moveit/rviz/moveit_conf.rviz`) and the hand RViz |
| `/hand_sim/target` | `geometry_msgs/PointStamped` (sub) | Moves the hand there; overrides `motion` from then on |
| `/hand_sim/start` | `std_msgs/Empty` (sub, scenario mode) | t = 0 of the scenario (with `autostart: false`); every start restarts it. A test driver sends it together with the robot goal |
| `/hand_sim/twist` | `geometry_msgs/TwistStamped` (pub, scenario mode) | True hand velocity and angular velocity (`frame_id`, analytic), for analysis only (ground truth for the estimator); the robot side never reads it |
| `/hand_sim/event` | `std_msgs/String` (pub, scenario mode) | JSON per scenario event (start, reach, target_change, present, jump, withdraw, end) with `t`, `scenario_time`, `stamp`, `sim_time` (the motion time) |
| `/hand_sim/scenario` | `std_msgs/String` (pub, transient local, scenario mode) | The resolved scenario as JSON (every drawn value and unit): recorded in every bag, rebuildable offline |

No TF: a measurement is a message (with its covariance and stamp), not a transform.

## Hand motions (`motion`)

| Motion | Movement (defaults) | Parameters |
|---|---|---|
| `static` | Holds `start_position` (0.45, 0, 0.35) | |
| `sine` | Oscillates around it: ±0.10 / ±0.25 / ±0.04 m in x / y / z at 0.08 Hz (12.5 s period, peak speed 0.14 m/s); with `sine_rotation_amplitude` (rotation vector, rad; default none) it also turns back and forth, in phase | `sine_amplitude`, `sine_frequency`, `sine_rotation_amplitude` |
| `scenario` | A scenario file (`scenario_file`, a name in `share/fer_hand_sim/scenarios` or a path), drawn once with `seed`; starts at `/hand_sim/start` or at once with `autostart` | `scenario_file`, `seed`, `autostart` |
| `random` | Moves at 0.1 m/s to random waypoints in the box `random_center` ± `random_range`, a new one on arrival. `hand_sim.yaml`: around the robot, x −0.45…0.55, y −0.55…0.55, z 0.31…0.39 m, but never through it: the hand centre stays more than `random_keepout_radius` (0.3 m) from the base axis, the straight paths between waypoints included | `random_center` (default `start_position`), `random_range`, `random_keepout_radius` (0: off), `random_speed`, `random_seed` (same seed, same path) |

`hand_speed:=<m/s>` on the launch file sets the speed without editing the yaml: `random_speed`
for `random`, the peak speed for `sine` (it sets `sine_frequency` from `sine_amplitude`).

The defaults are a handover height: with the gripper 10 cm above the hand (`/motion/follow` with
`offset: {z: 0.1}`), the gripper stays inside the Follow workspace of `fer_moveit`
(z ≤ 0.50 m in `base`); `test/test_motions.py` checks it. The `random` box of `hand_sim.yaml` is
larger than that workspace (x 0.25…0.60, y ±0.30 m): while the hand is outside it, the gripper
holds.

Between this hand and Follow come a realistic tracker (`fer_hand_faults`: noise, dropouts,
outliers → `/hand_noisy/pose`), `fer_handover`'s hand estimator (robot_localization, `hand_estimator` →
`/hand_estimator/odometry`) and its handover target (`handover_target`: distance blend, stop on
retreat → `/handover_target/odometry`, what Follow follows).

All parameters are in `config/hand_sim.yaml`.

## Hand scenarios (`motion: scenario`)

The catalogue [`scenarios/README.md`](scenarios/README.md) describes every scenario with its path plot,
what it tests and the literature behind its values (or why there is none).

The hand position is the
rest point plus a sum of minimum-jerk units (superposed; sub-movements may overlap),
evaluated analytically at the scenario time:
smooth by construction, the same at any step rate, and the same for the same seed.

| File | Class | What the hand does |
|---|---|---|
| `scenarios/N1_reach_present.yaml` | N (human-like) | wait 0.2–0.4 s, minimum-jerk reach (0.8–1.4 s, peak slightly before the middle, speed-dependent end-point scatter with a corrective sub-movement), present 8 s, withdraw |
| `scenarios/N2_present_drift.yaml` | N | as N1, presenting 10 s with a slow drift (1–3 cm/s) within 5 cm |
| `scenarios/N3_speed_levels.yaml` | N | as N1 at three reach durations 1.4 / 0.9 / 0.5 s; report per level |
| `scenarios/P1_target_change.yaml` | P (perturbed) | the target moves 5–20 cm 10–300 ms after the reach starts (double-step), added on top of the running reach |
| `scenarios/N4_present_turn.yaml` | N | as N2 (position), and the hand turns: during the reach (forearm ±34°, wrist ±11°, vertical ±17°), slow orientation drift while presenting, a deliberate forearm turn of 29° or 46° in 0.6–1.0 s, back to the rest orientation on withdraw at ≤ 2.5 rad/s (amounts *swept*, turning during the reach *literature*). The sum is bounded by the region check (forearm ±50°). For Follow HOLD vs FULL |
| `scenarios/S1_jump.yaml` | S (stress, not physical) | presents, then a 10 cm step jump, presents again |
| `scenarios/S2_turn_jump.yaml` | S | presents, then a 30° step of the orientation about the vertical, then one about the forearm axis; the orientation counterpart of S1 |
| `scenarios/C1_cross_lr.yaml` … `C9_side_then_curve.yaml` | campaign | the hand crosses in front of the robot after presenting: left → right, right → left, through and out of the box (C3), turning back halfway (C4), curved (C5), far (C6), near (C7), fast (C8); C9 goes to one side and curves round in front. For the retreat rules (a crossing must not stop the robot) |
| `scenarios/H1_high.yaml` … `H4_high_cross.yaml` | campaign | hands outside the current box but inside the wide one: high, far to the side, far and low, a crossing at height |
| `scenarios/W1_abort.yaml`, `W2_pull_back.yaml`, `E1_stop_early.yaml` | campaign | aborted reach (comes, then goes back), pull back 13 cm while presenting and return, a reach that stops 10 cm short |
| `scenarios/R1_early_peak.yaml` … `R8_fast_reach.yaml`, `L1_shift.yaml` | campaign | reach shapes: early peak, long, corrected, slow, hesitation, sideways entry from outside the box (R7), fast; L1 slides 20 cm sideways while presenting |
| `scenarios/regions.yaml` | | Regions `default` and `wide` (the wide Follow box with its reach limit `follow_reach`): transfer and rest boxes, Follow workspace with the gripper 10 cm above, keep-out radius, z_min, speed limit 2 m/s, turning-speed limit 3.5 rad/s, turn bound `max_turn` (forearm ±50°, wrist ±40°, vertical ±30° from rest); every draw is checked against it (redrawn otherwise) |

Every value in a scenario file is a fixed number or a spec (`{uniform: [lo, hi]}`, `{choice:
[...]}`, `{normal: [m, sd], min:, max:}`, `{region: transfer}`, `{norm: ..., plane: xy}`); each
carries a comment with its label (literature / data / swept) and source. Phases: `wait`, `reach`,
`change`, `present`, `turn`, `jump` (class S only), `withdraw`; or `replay` of a recorded
trajectory in the `fer_hand_replay v1` CSV format (`scenario/replay.py`; with the optional
quaternion columns the orientation is replayed too), with time scaling.

**Orientation** (`scenario/rotation.py`, `timeline.py`): a unit can also turn the hand, by a
rotation vector (axis × angle, rad, world frame) with the unit's own minimum-jerk shape: `reach`
`turn`, the `turn` phase, `present` `turn_drift_speed`, `jump` `turn`; `withdraw` turns back to
the rest orientation, at a peak of at most 2.5 rad/s (a large turn back then takes longer than
the withdraw's reach). The turns are composed in the order of their start, each about its fixed
world axis, so every turn is exactly its angle. The minimum-jerk shape is an approximation for
rotations (its evidence is for position; wrist rotations are less smooth). Scenarios without a turn draw the same values
with the same seed as before.

```bash
ros2 launch fer_hand_sim hand_sim.launch.py scenario:=N1_reach_present seed:=3
ros2 launch fer_hand_sim hand_sim.launch.py scenario:=P1_target_change seed:=3 autostart:=false
ros2 topic pub --once /hand_sim/start std_msgs/msg/Empty "{}"
ros2 topic echo /hand_sim/event
ros2 run fer_hand_sim hand_scenario_lint --seeds 20          # kinematics of every scenario
ros2 run fer_hand_sim hand_scenario_plot P1_target_change --seed 3 --out p1.png
```

## Code (`fer_hand_sim/`)

| File | Content | Used by |
|---|---|---|
| `hand_sim_node.py` | The node: parameters, hand, publishing | |
| `motions.py` | `HandMotion`: static, sine, random; no ROS | this node |
| `scenario/units.py` | `Unit`: minimum-jerk (with time warp for the peak position), bump, jump; analytic position to jerk; optional turn with the same shape | timeline |
| `scenario/rotation.py` | Rotation vectors, quaternions (x, y, z, w), slerp: thin calls into `scipy.spatial.transform` (`Rotation`, `Slerp`) | timeline, replay, motions |
| `scenario/timeline.py` | `Timeline`: rest + units + events; `sample(t)`: position to jerk, orientation, angular velocity | loader, node |
| `scenario/blocks.py` | Building blocks: reach (+ skew, scatter, correction, turn), target change, drift (of position or orientation), turn, jump | loader |
| `scenario/sampling.py`, `region.py` | Seeded specs; handover region and its check | loader |
| `scenario/loader.py` | Scenario file → resolved scenario (all values drawn, region-checked) → motion source | node, tools |
| `scenario/replay.py` | Recorded trajectories (`fer_hand_replay v1`) as a motion source | loader |
| `scenario/events.py`, `cli.py` | Events (JSON); `hand_scenario_lint`, `hand_scenario_plot` | node, users |
| `paths.py` | `share_path`: paths in the installed share directory | this node |
| `node_main.py` | `run_node`: rclpy main with clean Ctrl+C handling | this node |

## Build and run

Built in the experiments workspace (see the repository README). Then:

```bash
# with the robot running; the robot RViz shows the hand
ros2 launch fer_hand_sim hand_sim.launch.py                    # sine
ros2 launch fer_hand_sim hand_sim.launch.py motion:=random     # static | sine | random
ros2 launch fer_hand_sim hand_sim.launch.py motion:=random hand_speed:=0.3   # m/s
ros2 launch fer_hand_sim hand_sim.launch.py scenario:=N4_present_turn seed:=1
# hand alone, own RViz (fixed frame base)
ros2 launch fer_hand_sim hand_sim.launch.py rviz:=true

# second shell
ros2 topic echo /hand_sim/pose --field pose.pose.position
ros2 topic hz /hand_sim/pose
ros2 topic pub --once /hand_sim/target geometry_msgs/msg/PointStamped \
  "{header: {frame_id: base}, point: {x: 0.4, y: 0.2, z: 0.35}}"
```

Launch arguments: `motion`, `scenario` (sets `motion: scenario`), `seed`, `autostart`,
`hand_speed`, `rviz` (default `false`), `use_sim_time` (default `false`; see "Clock"),
`params_file`, `rviz_config`, `log_level`.

## Tests

`colcon test --packages-select fer_hand_sim` runs flake8, pep257, `test/test_motions.py` and the
`test/test_scenario_*.py` suites (units, timeline, blocks, loader and replay, rotations; all
without ROS).
