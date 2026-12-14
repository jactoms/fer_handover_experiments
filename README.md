# fer_handover_experiments

Simulation and test tools for the adaptive robot-to-human handover on the Franka FER, kept apart
from the platform [fer_ros2](https://github.com/GKnerd/fer_ros2): the platform holds what the
robot needs (`fer_handover`: estimator, handover target, success detector, robot launch;
`fer_moveit`: `/motion/follow`), this repository what the experiments need.

| Package | What |
|---|---|
| `fer_hand_sim` | the simulated receiver's hand: literature-based scenarios (minimum-jerk units, seeded), published as a tracker measurement (`geometry_msgs/PoseWithCovarianceStamped` in `base`) at the ROS clock; no physics |
| `fer_hand_faults` | a faulty tracker for tests: noise, dropouts, outliers on the hand's measurements |
| `fer_handover_demo` | the one-command handover demo, a light simulation bringup, the demo driver, robot stage C with the simulated hand, the demo motion-server profiles |

`campaign/` (no package, no build): scripts that run many scenarios to their end, record every
run, watch for problems and compare campaigns (code versions, parameter values, estimators); see
`campaign/README.md`.

```
fer_hand_sim ──/hand_sim/pose──► fer_hand_faults ──/hand_noisy/pose──► fer_handover hand_estimator
   ──/hand_estimator/odometry──► handover_target ──/handover_target/odometry──► fer_moveit /motion/follow
```

## Build

A second workspace on top of the fer_ros2 workspace, in the fer_ros2 dev container (image
`fer_ros2/ros:jazzy_x86_64`). The container mounts fer_ros2's `data/` folder (git-ignored there)
as `~/data`, so a clone there is visible inside:

```bash
# host, once (git pull there after changes)
git clone <this repository> ~/A_MT_new/fer_ros2/data/fer_handover_experiments
# dev container
source ~/ros2_ws/install/setup.bash          # the fer_ros2 workspace
cd ~/data/fer_handover_experiments/ros2_ws
bash ../build.sh                             # checks the load, then a capped colcon build
source install/setup.bash
ros2 launch fer_handover_demo handover_demo.launch.py log_level:=info
```

`build.sh` builds with `MAKEFLAGS=-j3` and one colcon worker after checking the load: uncapped
C++ builds have run this laptop out of memory.

## Licence

Apache-2.0 (`LICENSE`).
