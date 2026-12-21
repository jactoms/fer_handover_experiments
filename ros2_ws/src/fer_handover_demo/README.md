# fer_handover_demo: the handover experiments in the simulation

Launch files and the driver for the handover experiments, on top of the fer_ros2 workspace:

| File | What |
|---|---|
| `launch/handover_demo.launch.py` | the whole handover in one launch (robot, hand, faults, estimator, target, success detector, driver) |
| `launch/handover_demo_sim_dynamics.launch.py` | the same with the campaigns' MuJoCo dynamics (NON-DEFAULT) |
| `launch/sim_light.launch.py` | the platform bringup without grasp planner, gripper server and perception (NON-DEFAULT) |
| `launch/stage_c.launch.py` | robot stage C: `fer_handover`'s `handover_robot.launch.py` at stage F with the simulated hand as the tracker |
| `launch/sim_tracker.launch.py` | the simulated hand as a hand tracker on `/hand/pose`, for `handover_tracker.py`; starts with each Follow goal |
| `scripts/handover_demo.py` | the demo driver (home, Follow, start the hand, end on the release) |
| `scripts/handover_real.py` | robot stage C from one terminal: starts the robot and the simulated hand, a menu runs handovers and switches scenarios |
| `scripts/handover_tracker.py` | the same with the real hand tracker instead of the simulated hand |
| `config/profiles/*.yaml` | motion server parameter files of the demos and campaigns (`motion_server_params_file:=…`) |
| `config/hand_ekf_acc.yaml` | an untuned setting of the hand estimator (robot_localization) with its acceleration states driven, for the tuning study (`estimator_params_file:=`); diverges at sharp stops as it is |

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

## Robot stage C from one terminal (`handover_real.py`)

```bash
ros2 run fer_handover_demo handover_real.py --robot-ip <FCI address>
ros2 run fer_handover_demo handover_real.py --hardware mock   # without the robot; no Follow there
```

Starts the robot (`handover_robot.launch.py`, stage `F` on `/hand_sim/pose`) and the simulated hand,
then shows a menu. Nothing moves before `r` or `h`.

| Menu | What |
|---|---|
| `r` | one handover: home, Follow, start the hand, end Follow 1 s after the scenario's end |
| `s <name>` | switch the scenario, the start of the name is enough (`s N1`); restarts only the hand, the robot keeps running |
| `seed <n>` | another seed of the scenario |
| `speed <x>` | Follow's speed scaling, (0, 1] |
| `mode hold`, `mode full` | Follow's orientation mode; `full` is refused above speed 0.3 (it overshoots fast turns) |
| `offset <m>` | the gripper's height above the hand, 0.05 to 0.15 m |
| `release on`, `release off` | send the release signal (once per run) when the arm has settled at the hand, or never |
| `debug on`, `debug off` | during Follow print, four times a second, the distance to the goal, hand and arm speed and the age of their data; then their top speeds, oldest data and the largest distance while following |
| `h`, `l`, `q` | home only, list the scenarios, quit (stops robot and hand) |

Ctrl+C during a motion cancels it: the arm brakes and the menu comes back. This is no safety
function: nobody within reach, emergency stop in hand. A failed home ends the run before Follow.

Options: `--scenario` (`R5_slow_reach`), `--seed` (1), `--home-speed` (0.1), `--follow-speed` or
`--speed-scaling` (0.2), `--orientation-mode` (`hold`, `full`), `--offset` (0.10; the gripper's
height above the hand, 0.05 to 0.15 m), `--variant` (`v1`, `v2`: the anticipation, only at the start; `v2` puts `fer_handover`'s `anticipation_v2.yaml` on top of its
parameters, written to `handover_real_<time>_v2.yaml` next to the log; the robot launch still
reports `anticipation v1`, `handover_target` logs the values it runs with), `--look-ahead` (only with
`v2`: `cv_horizon_max`, how far ahead of the hand to aim at most, up to 0.6 s; default 0.25 from
`anticipation_v2.yaml`; longer runs further past a hand that slows down), `--no-meet-hand` (by default
the arm goes to meet a hand that comes towards it, the robot launch's `follow_ahead_band` 0.03 m;
without, it copies the hand's velocity then too and backs away first; only at the start), `--no-rviz` (RViz shows
robot and hand, but takes 1-2 CPU cores), `--auto-release` (start with `release on`), `--debug` (start with
`debug on`). The release signal is only a message: the gripper stays as it is and Follow goes on.
After a change of `mode` or `offset` the next `r` first sets `offset` and `offset_turns` of
`handover_target` and `handover_settled`, which must place the goal point where Follow does; if they
do not take them, nothing moves.
`handover_settled` reads its `release_source` only at its start, so it runs with `manual` and the
script sends the signal from `/handover_settled/state`. The output of all programs goes to
`handover_real_<time>.log` in the ROS log folder (the script's own lines, `debug` included, only to
the terminal); robot errors are shown in the terminal too. The script does not start while another
robot stack or simulated hand is running.

Debug speeds are averages over 0.1 s of the positions on `/hand_sim/pose` and of `fer_hand_tcp` in
`base` from TF, so a short peak reads slightly low. When the target stops because the hand pulls away,
debug also shows how far the arm moves from there, and in the summary the direction and the goal it
stopped at (Follow's goal while the hand is outside the workspace).

## The real hand tracker from one terminal (`handover_tracker.py`)

```bash
ros2 run fer_handover_demo handover_tracker.py --robot-ip <FCI address>
```

The tracker bridge must already publish the hand on `--tracker-topic` (`/hand/pose`,
`geometry_msgs/PoseWithCovarianceStamped` with its covariance filled). Menu and options are those
of `handover_real.py` without the scenario's (`s`, `seed`, `l`, `--scenario`, `--seed`), and:

- `t` shows what arrives from the tracker; nothing moves.
- `--person-direction` (`1 0 0`): robot to person in `base`.
- `--auto-release` is on by default, and the release signal ends the run. With `release off` a run
  ends when you send the signal on `/handover/release`, after 60 s, when the hand is lost, or with
  Ctrl+C.
- Follow starts only once the hand has been held still for 0.5 s, with the gripper going straight
  above it, also when it is tilted. In `mode full` the gripper then swings around the hand as it turns.

Without a tracker, in a second terminal (before or after the script):

```bash
ros2 launch fer_handover_demo sim_tracker.launch.py scenario:=N4_present_turn seed:=1
```

The simulated hand is then published on `/hand/pose` with a tracker's noise and covariance, and
starts by itself `start_delay` (1 s) after each Follow goal starts (`start:=now` at once,
`start:=manual` on `/hand_sim/start`). `-s` lists all arguments (noise, dropouts, outliers and those
of `hand_sim.launch.py`).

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
| `variant` | `v1`, `v2` | anticipation version (v2 = time-to-reach look-ahead, gates, smoothing: `fer_handover`'s `anticipation_v2.yaml`) |
| `retreat_reference` | `person`, `base` | stop rule (package default `base`) |
| `follow_ahead_band` | `0.03`, `0` = off | Follow feed-forward only behind the goal (package default 0) |
| `workspace` | `current`, `wide` | Follow box (wide = larger box + reach limit; the target reads it from Follow) |
| `release_source` | `auto`, `manual` | release from the success detector or by hand |
| `orientation_mode` | `hold`, `full` | Follow orientation mode |
| `bringup` | `full`, `light` | robot bringup (`light` = `sim_light.launch.py`) |
| `estimator_params_file` | `''` | overrides of the hand estimator's parameters (robot_localization), e.g. `config/hand_ekf_acc.yaml`; NON-DEFAULT |
| `hand_lost_check` | `true`, `false` | `handover_target` publishes no target while the newest raw measurement is too old (robot_localization keeps predicting after the tracker stops; `false` only to show that) |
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

