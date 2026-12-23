# Changes to the platform files of fer_ros2, and how to revert them

**Platform files** are the files of `fer_ros2` that come from upstream: `fer_ros2_bringup`, `fer_interfaces`,
the motion server in `fer_moveit`, `fer_world_model`, the driver, `docker/` and the top `README.md`. Your
own code (`fer_handover`, the Follow files that are new in `fer_moveit`) is listed only where a platform file
needs it.

- **Compared with:** upstream `jazzy_devel` `87aefe1`, the last upstream state merged into `adaptive_handover`
  (merge `70df8d3`, 13 December 2026). Upstream's own changes that came in with the merges are not listed.
- **State of this list:** 23 December 2026, `adaptive_handover` at `7131a6c`.
- **Rule:** every new change to a platform file gets a row here, in the same commit if possible.

Check that the list is complete (no output in the second command = nothing missing):

```bash
cd fer_ros2
git diff --stat 87aefe1 -- . ':!ros2_ws/src/fer_handover'          # committed + uncommitted
git status --short -- . ':!ros2_ws/src/fer_handover'               # uncommitted only
```

## 1. Latest: stiff joint friction in MuJoCo (`7131a6c`)

| File | Change | Why | Simulation | Real robot | Revert |
|---|---|---|---|---|---|
| `fer_ros2_bringup/urdf/mujoco/fer_mujoco_inputs.xacro` | One line on every arm joint: `solimpfriction="0.999 0.9999 0.001 0.5 2" solreffriction="0.004 1"`, with a comment. | MuJoCo's joint friction is a soft constraint (default `solimp 0.9 0.95 …`, `solref 0.02 1`): a held joint creeps under a torque smaller than its friction. On the FER it sticks. With the line and setting D, the simulated gripper path is 0.34 mm (RMS) from the robot's, against 0.74 mm with the same values and no line and 1.26 mm with the MuJoCo default. | **Every** MuJoCo run, with or without `FER_SIM_*`: held joints stick instead of creeping. Runs before and after are not exactly comparable (for example the 14 December baseline). `handover_demo_sim_dynamics.launch.py` (setting A friction) now runs A with stiff friction, a combination not measured. | None: the file is read only with `hardware:=mujoco`. | `git revert 7131a6c` (both files), or delete the line and the comment. No build: the workspace is a symlink install, the next launch reads the file. |
| `fer_ros2_bringup/README.md` | Four lines: what the friction line does, and the setting D values. | The README describes the MuJoCo joint values. | None | None | with `git revert 7131a6c` |

Setting D (closest to the robot, `conservative` profile, speed 0.2, gripper pose from the joints, robot
sweeps of 22 and 23 December):

```bash
FER_SIM_DAMPING=0,3.4,1.7,2.4,0.7,0,0
FER_SIM_FRICTION=0.78,0.51,0.64,0.97,0.67,0.3,0.55
```

Setting A, without the line: `FER_SIM_DAMPING=0 FER_SIM_FRICTION=0.27,0.44,0.32,0.64,0.42,0.15,0.28`.
Results: `fer_ros2/data/fer_handover_experiments/results/mujoco/SIM_TO_REAL_SUMMARY.md`.

**The throwaway container `follow_delay_sim`** has its own copy of the source
(`/home/fer_ros2/ros2_ws/src`, copied from `/host_src`). It already has the line. After a revert on the
host, copy the file into it again, or start a new container.

## 2. Committed: upstream files that were changed

| File | Change | Why | Commits | Simulation | Real robot | Revert alone? |
|---|---|---|---|---|---|---|
| `README.md` (top) | Image tag `<folder>/ros:jazzy_<arch>` explained. | Follows the docker change below. | `e017f91` | - | - | Yes |
| `docker/build_image.sh`, `docker/run_container.sh` | The checkout's folder name (lower case) names the image and the container; the script finds its root from its own path, not from the current folder. | Two checkouts in different folders no longer share an image or a container. | `9fcf802`, `5239906`, `e017f91` | Image name after the folder: `fer_ros2/…` for a checkout named `fer_ros2`. | Same on the Orin: the folder name decides the image tag. | Yes (then build and run only from a folder named `fer_ros2`) |
| `fer_interfaces/CMakeLists.txt` | `action/Follow.action` added to the generated interfaces. | The Follow action. | `d49b252` | New action `/motion/follow`; the other interfaces unchanged. | Same | No: `fer_moveit` and `fer_handover` need it |
| `fer_interfaces/README.md` | Follow action described. | Docs | `d49b252` and later | - | - | Yes |
| `fer_moveit/CMakeLists.txt`, `package.xml` | Build of the Follow sources (`core/`, `adapters/`), the streamer check, 4 new test targets; new dependencies `moveit_servo`, `moveit_ros_planning`, `ruckig`, `nav_msgs`, `trajectory_msgs`. | Follow streams through MoveIt Servo with Ruckig shaping. | `0c869de`, `ae65fc0`, `d8e6a83`, `ba0d28c`, `31e7f35`, `844c89c` | Motion server binary includes Follow. | Same | No: removes Follow |
| `fer_moveit/include/fer_moveit/motion_server.hpp`, `src/motion_server.cpp` | `/motion/follow` added (`execute_follow`, watchdogs, TCP source `tf \| joints`, `/motion/tcp_pose`). Existing code: the end of `execute` moved into `finish()` (shared with Follow), the goal thread picks `execute_follow` for Follow goals, the constructor takes two optional factories (default empty). | Follow lives in the motion server: one owner of the arm, no controller switching. | `ae65fc0` … `844c89c` (16 commits) | `move_to_pose`, `move_to_joints`, `check_reachable` behave as upstream. | Same | No: removes Follow |
| `fer_moveit/src/main.cpp` | Creates the Servo streamer (not with `hardware:=mock`: Follow answers `UNSUPPORTED`) and the FK factory for `follow_tcp_source: joints`. | Follow | `ae65fc0`, `219e8ed`, `844c89c` | - | - | No |
| `fer_moveit/config/fer_moveit_motion_server.yaml` | Follow parameters only (158 lines added, none removed). Package defaults: `conservative` profile, `follow_tcp_source: tf`. | Follow | 19 commits, last `844c89c` | Only Follow reads them. | Same | No |
| `fer_moveit/launch/fer_moveit_motion_server.launch.py` | Loads the robot model and Servo parameters (`moveit_parameters.py`); new argument `command_out_topic` (`''` = keep the YAML). | Servo needs the robot model in the node. | `ae65fc0`, `21a04dd` | - | - | No |
| `fer_moveit/rviz/moveit_conf.rviz` | Display `Hand` (Marker on `/hand_sim/marker`); smaller window, display list collapsed. | See the simulated hand; window fits the laptop screen. | `c4b778e` … `8a2990c` | RViz shows the hand marker. | RViz only | Yes |
| `fer_moveit/README.md` | Follow documented (219 lines). | Docs | several | - | - | Yes |
| `fer_moveit/test/contract_fixture.hpp`, `test/fakes.hpp` | Fixture passes the factories and extra parameters; Follow timeouts short for tests; fakes for Servo and the TCP. | Follow contract tests | `ae65fc0` … `844c89c` | Tests only | - | No: Follow tests need it |
| `fer_ros2_bringup/launch/fer_manipulation.launch.py`, `fer_manipulation_bt.launch.py` | New argument `motion_server_command_out_topic`, forwarded to the motion server (`''` = unchanged). | Every included argument is declared and forwarded (platform rule). | `21a04dd` | Default unchanged | Default unchanged | Yes, together with the `command_out_topic` argument |
| `fer_ros2_bringup/urdf/mujoco/fer_mujoco_inputs.xacro` | `FER_SIM_DAMPING` / `FER_SIM_FRICTION` override the joint damping and friction loss of `dynamics.yaml`. Unset = upstream values. | Sim-to-real tuning without editing upstream `dynamics.yaml`. | `a418bc3` | Only when the variables are set | None | Yes (then the sim-dynamics launch and the setting A/D runs no longer work) |
| `fer_ros2_bringup/README.md` | The override documented. | Docs | `a418bc3`, `071637a` | - | - | Yes |

## 3. Committed: new files in platform packages

| File | What | Commits | Effect |
|---|---|---|---|
| `fer_interfaces/action/Follow.action` | The Follow action | `d49b252` and later | Needed by `fer_moveit`, `fer_handover` |
| `fer_moveit/include/…/core/follow_law.hpp`, `joint_limit_guard.hpp`, `joint_shaper.hpp` and `src/core/*.cpp` | Follow law, joint-limit guard, Ruckig shaping (no ROS) | `ae65fc0`, `ba0d28c`, `d8e6a83` and later | Follow only |
| `fer_moveit/include/…/adapters/cartesian_streamer.hpp`, `servo_streamer.hpp`, `tcp_kinematics.hpp` and `src/adapters/*.cpp` | Interface to Servo, its implementation, FK of the TCP | `0c869de`, `ae65fc0`, `844c89c` | Follow only |
| `fer_moveit/launch/fer_streamer_check.launch.py`, `moveit_parameters.py`, `src/streamer_check.cpp` | Streamer check; robot model + Servo parameters | `0c869de`, `3419c65` | Check tool; `moveit_parameters.py` is used by the motion server launch |
| `fer_moveit/test/test_contract_follow.cpp`, `test_follow_law.cpp`, `test_joint_limit_guard.cpp`, `test_joint_shaper.cpp` | Tests | several | Tests only |
| `fer_ros2_bringup/scripts/run_follow_delay.py`, `analyze_follow_delay.py`, `compare_follow_delay.py` | Measure Follow's reaction delay on the robot and in MuJoCo | `c76e9e5`, `7c69fb4` | Tools, not started by any launch |

## 4. How to revert

- **One file to upstream:** `git checkout 87aefe1 -- <path>`. Only where "Revert alone?" says yes; the
  others break the build or Follow.
- **One commit:** `git revert <hash>` (never rewrite history: the thesis cites hashes).
- **All platform changes at once** (back to upstream, Follow gone):
  ```bash
  git diff 87aefe1 HEAD -- . ':!ros2_ws/src/fer_handover' | git apply -R
  ```
  `fer_handover` no longer builds after that (no Follow action).
- **After a revert:**
  - **xacro, launch, YAML, RViz, README:** no build (symlink install).
  - **C++, CMake, `package.xml`, `.action`:** build `fer_interfaces` / `fer_moveit` again. Check the load
    first, limit `-j`, and don't build while a campaign runs.
- Check afterwards with the two commands at the top.
