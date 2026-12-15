# fer_handover_demo: the handover experiments in the simulation

Launch files and the driver for the handover experiments, on top of the fer_ros2 workspace:

| File | What |
|---|---|
| `launch/handover_demo.launch.py` | the whole handover in one launch (robot, hand, faults, estimator, target, success detector, driver) |
| `launch/handover_demo_sim_dynamics.launch.py` | the same with the campaigns' MuJoCo dynamics (NON-DEFAULT) |
| `launch/sim_light.launch.py` | the platform bringup without grasp planner, gripper server and perception (NON-DEFAULT) |
| `launch/stage_c.launch.py` | robot stage C: `fer_handover`'s `handover_robot.launch.py` at stage F with the simulated hand as the tracker |
| `scripts/handover_demo.py` | the demo driver (home, Follow, start the hand, end on the release) |
| `config/profiles/*.yaml` | motion server parameter files of the demos and campaigns (`motion_server_params_file:=…`) |
| `config/hand_ekf.yaml`, `config/hand_ekf_acc.yaml` | robot_localization EKF as the hand estimator (`estimator:=rl`): constant-velocity setting like `hand_estimator`, and an untuned setting with acceleration states |

Every node runs on one clock: `use_sim_time` = (`hardware` == `mujoco`), as the bringup sets it
for the robot.

## Robot stage C (`stage_c.launch.py`)

```bash
ros2 launch fer_handover_demo stage_c.launch.py robot_ip:=<FCI address> scenario:=R5_slow_reach
ros2 launch fer_handover_demo stage_c.launch.py hardware:=mujoco    # rehearsal in the simulation
```

Every argument of `handover_robot.launch.py` is declared and forwarded (`stage` and
`tracker_topic` are fixed to `F` and `/hand_sim/pose`), plus `scenario` and `seed` of the hand.
The robot launch prints the operator's goals; this launch the one that starts the hand
(`ros2 topic pub --once /hand_sim/start std_msgs/msg/Empty`, after Follow runs).

## The demo (`handover_demo.launch.py`)

One command starts the MuJoCo robot with RViz, the scenario hand (`fer_hand_sim`), the fault
injector (`fer_hand_faults`), `fer_handover`'s estimator, target and success detector, and a driver
(`scripts/handover_demo.py`). The driver homes the arm, starts Follow on `/handover_target/odometry`, starts
the scenario and ends Follow on the release signal (`repeat` handovers in a row; it does not reset
the success detector, which re-arms by itself). It rides out start-up races: goals are sent until
the motion server accepts them, a failed home move is repeated for up to 60 s, and a Follow goal
that ends before the hand starts (gripper TF not known yet) is sent again for up to 10 s.

```bash
ros2 launch fer_handover_demo handover_demo.launch.py bringup:=light scenario:=C9_side_then_curve \
    variant:=v2 log_level:=info
```

| Argument | Values (default first) | Meaning |
|---|---|---|
| `scenario` | `N1_reach_present`, any file in `fer_hand_sim/scenarios` | the hand's motion |
| `variant` | `v1`, `v2` | anticipation version (v2 = IMM + reach-end prediction) |
| `retreat_reference` | `person`, `base`, `reach_start` | stop rule (package default `base`) |
| `follow_ahead_band` | `0.03`, `0` = off | Follow feed-forward only behind the goal (package default 0) |
| `workspace` | `current`, `wide` | Follow box (wide = larger box + reach limit; the target reads it from Follow) |
| `release_source` | `auto`, `manual` | release from the success detector or by hand |
| `orientation_mode` | `hold`, `full` | Follow orientation mode |
| `bringup` | `full`, `light` | robot bringup (`light` = `sim_light.launch.py`) |
| `estimator` | `own`, `rl` | hand estimator: `fer_handover`'s `hand_estimator`, or robot_localization's `ekf_node` (needs the package; NON-DEFAULT) published on `/hand_estimator/odometry` |
| `estimator_params_file` | `''` = `config/hand_ekf.yaml` | robot_localization parameters for `estimator:=rl` |
| `hand_lost_check` | `true`, `false` | `handover_target` publishes no target while the newest raw measurement is too old (needed with `rl`, which keeps predicting after the tracker stops; `false` only to show that) |
| `faults_params_file` | `''` | fault injector parameters on top of its defaults (outliers, dropouts) |
| `repeat`, `seed`, `offset_z`, `speed_scaling`, `faults`, `log_level` | | as named; `log_level:=info` shows the nodes' messages |

The demo defaults `person` and `0.03` are the setup of the simulation campaign; the package
defaults stay `base` and 0. `retreat_reference:=base follow_ahead_band:=0` gives the package
behaviour back. `workspace` and `follow_ahead_band` go into a temporary copy of `fer_moveit`'s
motion server parameters; an explicit `motion_server_params_file` is used unchanged. The launch
logs the active configuration (`handover demo: …`).

**`handover_demo_sim_dynamics.launch.py`**: the same demo with the robot dynamics of the
simulation campaign, every argument forwarded. It sets `FER_SIM_DAMPING=0` and
`FER_SIM_FRICTION=0.27,0.44,0.32,0.64,0.42,0.15,0.28` (MuJoCo joint damping off, friction loss
identified for the FER; see `fer_ros2_bringup`) before the robot description is built, and logs
this as a `NON-DEFAULT` warning. `sim_damping` and `sim_friction` change the values (one or 7).
`handover_demo.launch.py` alone keeps upstream's `dynamics.yaml`.

**`sim_light.launch.py`** (`bringup:=light`): the platform bringup without grasp planner, gripper
server and mock perception, and `joint_state_broadcaster` at `joint_state_rate` (200 Hz; the
controllers stay at 1000 Hz). Each difference is logged as a `NON-DEFAULT` warning; the platform's
launch files are unchanged. The idle simulation uses 3.8 instead of 8.4 cores; 52 runs repeated in
both setups agreed within the run-to-run noise. The real robot publishes joint states at 30 Hz
anyway.

