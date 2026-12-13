# fer_hand_faults: a faulty tracker for tests

Turns clean hand measurements into a faulty tracker's, so the estimator can be tested with what a
camera tracker does wrong. Test tool only; the robot never runs it.

| Interface | Type | Content |
|---|---|---|
| `input_topic` (`/hand_sim/pose` in `config/hand_faults.yaml`) | `geometry_msgs/PoseWithCovarianceStamped` (sub) | clean measurements (the simulated hand) |
| `output_topic` (`/hand_noisy/pose`) | `geometry_msgs/PoseWithCovarianceStamped` (pub) | every new sample with the same stamp and frame, after the fault model; covariance = the noise's (`position_noise`², `orientation_noise`²) |
| `~/fault` | `std_msgs/Float64MultiArray` (pub) | [t, published, outlier] per sample, as ground truth for the analysis |

Fault model (`fault_model.hpp`, Eigen only, seeded with `seed`): white noise on position
(`position_noise`, m) and orientation (`orientation_noise`, rad); dropouts (`dropout_rate` per s,
no samples for `dropout_duration`); single outliers (`outlier_rate` per s, `outlier_size` m and
`outlier_angle` rad in a random direction). No latency. Same seed, same faults.

Tests: `test/test_fault_model.cpp` (pass-through, rates, seeds, settings), clang-format.
