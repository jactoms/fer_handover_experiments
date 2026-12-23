# C2 in MuJoCo: workspace-exit stop and estimator restart after a gap

The hand leaves the workspace without a stop before it (to-do C2): a gap of 0.4 s in the hand's
data (`../hand_gap.sh`, list `../lists/gap.txt`), after which its data returns when the hand is
already outside. Results and discussion: `docs/2026-12-23_Results.md`, "C2 in MuJoCo".

Setting D, robot motion parameters (`motion_real.yaml`), UDP transport, one simulation at a time.
The scripts ran in the experiments container (`~/exp`, output in
`~/data/fer_handover_experiments/results/mujoco/c2`) and use two container helpers that are not in
the repository: `/tmp/env.sh` (ROS environment) and `/tmp/stopsim.sh` (stops a running simulation).

| File | What |
|---|---|
| `c2.sh` | `bash c2.sh gap / gap01 / inside / normal`; `VARIANTS` picks the handover parameter files |
| `rst_all.sh` | the restart battery: gap at speed 0.2 and 0.1, restart without the stop, N1 inside, normal runs |
| `handover_off.yaml`, `handover_on.yaml` | `exit_stop_distance` 0 / 0.05 |
| `handover_rst_off.yaml`, `handover_rst_on.yaml` | the same plus `estimator_reset_service: /reset` (needs the patch) |
| `handover_target_restart.patch` | prototype, not in fer_ros2: `handover_target` resets the estimator on the first fresh measurement after a gap (`git apply` in fer_ros2; applies to `04ee0e3`) |
| `est_table.py` | the hand estimate after the gap: run from the output folder |
| `gap_tf.py` | as `../gap_table.py`, with the gripper from TF (runs whose joint record is incomplete) |
| `tables/` | the tables of the runs: `gap_table.txt` (`gap_tf.py`), `est_table.txt`, `normal_drift.txt` and `normal_drift_restart.txt` (`../real_drift.py`) |

Variant prefixes in the run names: `off`, `on` (stop 0 / 0.05), `rst_off`, `rst_on` (with the
restart), `v01` speed scaling 0.1 instead of 0.2. The recordings (about 220 MB) stay out of git.
