# campaign: run, record and compare handover scenarios

Scripts to run many handover scenarios in simulation, record each run, watch for problems while it
runs, and compare campaigns: one code version against another, or one parameter value against
another. They use the demo of `fer_handover_demo` and the hand of `fer_hand_sim`, and need no
build of their own.

| File | What |
|---|---|
| `run.sh` | runs a list of scenarios × seeds, each **to its end** (`end_on_release:=false`), and records every run with `probe.py` |
| `probe.py` | records one run: true hand, the measurement after the fault injector, the estimate and the target (Odometry), gripper position and orientation, joint 7, `handover_target`'s state, release signals, scenario events, Follow's feedback, the joint commands, the age of each gripper TF sample; full records (probe 2): true hand pose and twist, measurement with covariance, the full estimate (orientation, angular velocity, both covariances, receive times), the full target, every field of `handover_target`'s and `handover_settled`'s state, the IMM's still probability, the filter's innovation output, all 7 joints at 200 Hz (see its docstring) |
| `lost_hand.sh` | lost-hand test: as `run.sh`, but freezes the fault injector at a given time after the scenario start (measurements stop for good) |
| `hand_gap.sh` | gap test: as `run.sh`, but freezes the hand simulation for a moment, so that its data returns when the hand has already left the workspace (list `lists/gap.txt`) |
| `gap_table.py` | the arm's travel after the target has left the workspace, per run of `hand_gap.sh` |
| `c2/` | the C2 runs in MuJoCo: stop and estimator restart after a gap, with the prototype patch and the tables (README there) |
| `monitor.py` | one line per finished run in `<out>/monitor.log`, with ⚠ for no or early release, late arrival, Follow ending abnormally, problems in the log, or the gripper turning more than 10° in HOLD |
| `analyze.py` | metrics per run and a table per scenario, campaigns side by side (`RESULTS_TABLE.md`, `results.csv`) |
| `estimator_table.py` | the hand estimate on its own: error to the true hand, velocity noise at rest, lag, longest gap after the scenario start; with probe 2 also orientation error, angular speed at rest, NEES (consistency) and estimates published without a new measurement; compares estimators publishing the same Odometry |
| `motion_table.py` | what reaches the arm (probe 2): jerk of the joint commands, torque rate, gripper speed while the hand is still, the `/joint_states` rate |
| `sweep_table.py` | for parameter sweeps: at the hand's last stop, arrival, overshoot, settling, release, false stops, peak speed and acceleration |
| `export.py` | every run as tables: `runs.csv` (one row per run, all measures) and `series.csv` (each run at 20 Hz: hand, gripper, estimate, target, distance, speeds, events), e.g. for a results page |
| `motion_params.py` | writes fer_moveit's motion server parameters with some values changed, for a sweep |
| `scenario_plots.py` | path plots (top and side view, speed, turn) and key numbers of every hand scenario for the catalogue `fer_hand_sim/scenarios/README.md`; no ROS needed (`PYTHONPATH=ros2_ws/src/fer_hand_sim`) |
| `lists/all.txt` | 18 scenarios covering every class (reach, presentation, stops, jumps, crossings, withdraw, wide workspace) |
| `lists/gain.txt`, `lists/crossings.txt`, `lists/lost.txt` | smaller lists: a gain sweep; the fast sideways movements; the lost-hand cases (mid-reach, presenting, drifting) |

## Run

In the fer_ros2 dev container, with both workspaces sourced and no other robot stack running. Each
run starts and stops its own stack, with the MuJoCo viewer and RViz on screen.

```bash
cd ~/data/fer_handover_experiments
python3 campaign/monitor.py results &                     # optional: warnings while it runs
bash campaign/run.sh after campaign/lists/all.txt results  # 36 runs, about 1 h 20 min
python3 campaign/analyze.py results/runs                  # table per scenario
```

- `SEEDS="1 2 3"` changes the seeds (default `1 2`). `MAX_LOAD` is the load below which a run
  starts (default 5).
- `LAUNCH=handover_demo_sim_dynamics.launch.py` uses the measured friction instead of the
  default damping. Use it when the gripper's heading matters: with the default damping, joint 7
  reaches only 0.75 rad/s in the simulation, so the gripper turns 16–25° about its vertical axis in
  fast sideways moves, and 2–4° with the measured friction.
- Arguments after the output folder go to every run's launch, e.g. `variant:=v2`.
- A run that already exists is skipped, so a stopped campaign continues where it stopped.
- `results/` is git-ignored.

## Compare two code versions

Run the same list on each version under a different name into the same output folder (e.g.
`before` and `after`), then:

```bash
python3 campaign/analyze.py results/runs before,after
```

Each cell is `before / after`, the mean of the seeds; the last row gives counts and medians.
Compare only campaigns recorded with the same scenario files and the same simulation settings.

## Compare estimators

Every run uses `fer_handover`'s hand estimator (robot_localization's EKF, published on
`/hand_estimator/odometry`), so the probe and the tables need nothing estimator-specific. Another
setting of it runs with `estimator_params_file:=` (its overrides), e.g. the acceleration setting:

```bash
bash campaign/run.sh acc campaign/lists/all.txt results \
  estimator_params_file:=$(ros2 pkg prefix fer_handover_demo)/share/fer_handover_demo/config/hand_ekf_acc.yaml
python3 campaign/estimator_table.py results/runs after acc
python3 campaign/motion_table.py results/runs after acc
```

A run where /tf reached Follow or the probe late (a stale gripper pose) distorts the gripper-based
measures; flag such runs before comparing (Follow's feedback distance far from the true one, or the
probe's `tcp_stamp` old).

## Sweep a parameter

```bash
python3 campaign/motion_params.py gain_3.yaml follow_gain=3.0 follow_feedforward_ahead_band=0.03
bash campaign/run.sh gain3 campaign/lists/gain.txt results motion_server_params_file:=$PWD/gain_3.yaml
python3 campaign/sweep_table.py results/runs after=2.0 gain3=3.0
```

`motion_params.py` starts from the installed `fer_moveit_motion_server.yaml`. A
`motion_server_params_file` is used as it is, so set the demo's ahead band (0.03 m) and, for the
wide workspace, the box in it too.

## Metrics

| Metric | Meaning |
|---|---|
| released, early release | a release signal came; early: before the hand moved on to another position, or in the first 0.5 s of that move (a hesitation or a pull-back, not the hand's last presentation) |
| release s | release after the scenario start |
| arrival s | from the first "present" event until the gripper is within 5 cm of its goal (hand + 0.10 m in z) |
| back s | from the hand's last "present" (it came back) until the gripper is within 5 cm again |
| false stops | the target stopped while the true hand was not moving away from the robot |
| swing mm | largest gripper–goal distance after the gripper reached the hand at its last stop, until the release |
| withdraw mm | how far the gripper moves in the 2 s after the hand starts to withdraw (only while Follow still runs) |
| overshoot mm (sweep) | largest gripper–goal distance in the 1.5 s after arrival at the last stop |
| settle s (sweep) | from the hand's last stop until the gripper stays within 10 mm for 0.3 s |

Times are in the ROS clock (simulation time in MuJoCo). `probe.py --wall-time` records in wall
time instead (mock hardware or a robot).
