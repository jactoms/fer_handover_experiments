# Handover on the real robot, 18 and 21 December 2026

Same content as `2026-12-21_HandoverReport.pdf`, plus all run data for later plots ([Data](#data)).

**In two days the handover went from a first complete run on the real arm to one that reaches the hand about 0.8 seconds sooner and moves less than half as far after the hand has left.** One dangerous case was also found: in one run the arm moved 25 cm after an aborted reach. A fix is written and passes its tests, but it has not yet run on the robot.

| Key figure | Meaning |
|---|---|
| **2.4 s** | first within 5 mm of the goal; 3.2 s before |
| **13 mm** | drift after the hand leaves; 34 mm before |
| **3–4 mm** | typical distance from the goal when settled |
| **249 mm** | worst drift, one run; fix not on the robot yet |

| Day | What was achieved |
|---|---|
| 18 December | First complete handover on the real arm with the simulated hand. A script to run it from one menu. A bug in the goal position found and fixed. The two orientation modes compared. |
| 21 December | A second script for a tracked hand. Three improvements to how the arm approaches and stops, measured in 21 of the day’s runs. The cause of the 25 cm movement found. |
| Before a person | Not ready yet. The fix for the 25 cm case must be tested on the robot, the network setting is missing, and the arm’s real reaction time is not known. |

All robot runs used the simulated hand at 20 % speed, mostly with the same random seed. They show that a result repeats, not that it holds for every hand movement.

### Work to do now

|  | Step | Why |
|---|---|---|
| 1 | Push the meet-hand change in both repositories | It is saved only on the robot computer |
| 2 | Save the fix for the 25 cm case in git, then build it on the robot computer | Until then the arm can still move towards a leaving person |
| 3 | Repeat W1 on the robot: three runs without and three with meet-hand | Shows whether the fix works on the real arm; expected drift about 5 cm or less |
| 4 | Ask an administrator for the network setting | Late commands stopped the robot once on 21 December |


## How the system works

From the hand’s position to the arm’s motion

The hand’s position goes through four steps before the arm moves. For these tests the hand is a program that plays back typical movements. A real tracker would later feed in its data at the same place.

### Words used in this report

| Term | Meaning |
|---|---|
| Goal | The point 10 cm above the hand where the gripper should be. |
| Settled | The gripper is within 10 mm of the goal and the hand is calm. The release signal may then be sent. It is only a message: the gripper does not open. |
| Drift | How far the arm still moves, at most, after the target has stopped because the hand pulled away. The logs call this “at most … on the way”. |
| hold / full | Orientation modes. In `hold` the gripper keeps its orientation. In `full` the gripper and the 10 cm offset turn with the hand. |
| v1 / v2 | Two ways to look ahead. v1 always looks 0.14 s ahead. v2 looks further ahead when it trusts the prediction, now up to 0.25 s. |
| meet-hand | New on 21 December: the arm copies the hand’s speed only when it is behind the goal, not when the hand is coming towards it. |
| Late cycle | The control program needed longer than its 1 ms. Too many in a row and the robot stops by itself (“reflex”). |

### The hand movements that were tested

| Name | What the hand does | What it tests |
|---|---|---|
| R5 | Reaches slowly and presents | The simplest complete handover |
| N4 | Reaches, presents, turns, presents again, withdraws | Following a turn; the main test of both days |
| C5 | Crosses in front of the robot on a curve | Fast sideways movement, up to about 0.88 m/s |
| W1 | Starts to reach, then goes back without presenting | The person changes their mind |
| W2 | Reaches, pulls back 13 cm, then comes again | Hesitation |


## 18 December

The first complete handover on the real arm

### What was built

- **One script for everything.** `handover_real.py` starts the robot programs, the simulated hand and the display. A menu then sets the movement, speed, mode, offset and release.
- **First complete handover:** R5, settled 3.8 mm from the goal.
- **Container scripts** now use the name of the project folder, so several copies can exist on one computer.

### Bug found: the goal was in the wrong place

In `hold` mode, two programs turned the 10 cm offset together with the hand, although the arm did not. With a turned hand they expected the gripper somewhere else, so the arm never counted as settled. The fix makes all programs use the same rule.

| N4, one run each | hold, before | hold, after | full |
|---|---|---|---|
| First settled | never | 3.2 s at 3.1 mm | 3.3 s at 3.4 mm |
| Goal distance when the hand leaves | 62 mm | 3 mm | 2 mm |
| Arm’s top speed after the hand has left | 0.16 m/s | 0.09 m/s | 0.07 m/s |

### Comparison: hold or full?

Both modes settle equally fast (3.2 to 3.3 s) and equally close (about 3 mm). `full` falls about 4 cm behind while the hand turns, because its goal swings with the hand. In return, it drifted less after the hand had left.

**Largest distance from the goal while the hand turns** (N4, three runs per mode)

| Setting | Each run, mm | Mean |
|---|---|---|
| hold | 6, 5, 5 | 5.3 |
| full | 42, 44, 41 | 42.3 |

**Drift after the hand has left** (same runs)

| Setting | Each run, mm | Mean |
|---|---|---|
| hold | 35, 27, 36 | 32.7 |
| full | 25, 7, 20 | 17.3 |


### Other results of the day

- **Smaller offset (8 cm)** works: settled 3.2 mm from the goal.
- **v2** gave almost the same result as v1, as expected: it was limited to looking 0.15 s ahead.
- **In two runs the arm’s position arrived 0.36 to 0.38 s late.** The limit is 0.1 s. The programs notice this, and the arm brakes.
- **The gripper was not homed** and the attempt was cancelled after 24 s. There is no record that this has been solved.
- **No run was stopped by the robot** that day.

> **Two questions stayed open and were answered on 21 December:** why the arm drifts after the hand has left, and why the distance grows for a moment just after the reach.

### Thesis work reported the same day

From the 18 December meeting notes; these are simulation results, not robot runs.

- **Review of pull request 2:** all 19 points answered and the reply posted.
- **Swing past the hand explained and fixed.** With a forced 3 s data freeze, the arm went 354 to 472 mm past the goal without the new check, and 0 mm with it.
- **Gain sweep, stage 1:** 324 runs, none failed. The handover gets faster up to a gain of 2.5. The default stays at 2.0 until stage 2 is done.


## 21 December

A faster approach, a calmer stop, and one serious finding

### The day in order

| Time | What happened |
|---|---|
| 16:18 | `handover_tracker.py` added: the handover with a tracked hand. Its errors were fixed during the afternoon. |
| 17:10 | The robot stopped itself once (reflex) because commands arrived too late. |
| 17:30–17:45 | N4 before any change to the control: 37 and 32 mm drift. v2 may now look 0.25 s ahead. |
| 17:46–18:30 | Tracker script tested with the simulated hand as the tracker. Most settled values were 2 to 8 mm. |
| 18:48 | First improvement measured: 13 to 14 mm drift. |
| 19:09–19:21 | v2 and the new meet-hand rule measured on N4. |
| 19:29–19:34 | W1 and W2, with and without meet-hand. One W1 run moved 249 mm. |
| After 19:39 | Meet-hand saved as the default. Fix for the 249 mm case written and tested in a separate container. |

### Improvement 1: no pulling along when the hand leaves

The arm used to copy the hand’s speed even while the hand was pulling away, until the withdrawal was recognised about 0.1 s later. By then it had already been told to follow. Now the hand’s speed is no longer passed on while the hand pulls away.

**Drift after the hand has left** (N4, `hold`, 10 cm)

| Setting | Each run, mm | Mean |
|---|---|---|
| v1, before | 38, 35, 27, 36, 37, 32 | 34.2 |
| v1, after | 13, 14, 13 | 13.3 |
| v2, after | 13, 11, 15 | 13.0 |
| v1 + meet-hand, after | 12, 16, 14 | 14.0 |

Before the change: 4 runs on 18 December and 2 on 21 December.

### Improvement 2: meet-hand

When the hand comes towards the robot, copying its speed pushes the arm *backwards*, away from the hand. That is why the distance used to grow just after the reach. With meet-hand the arm copies the speed only when it is behind the goal. The effect fades out until the gripper is 3 cm ahead.

*Curves of the figure: runs R16–R18 (meet-hand off) and R22–R24 (on) in the data section.*

N4, v1, three runs each. Without meet-hand the arm is still about 19 cm away after 1.6 s; with it, about 6 cm. It is first within 5 mm after about 2.4 s instead of 3.2 s. The arm’s highest printed speed also fell, from 0.22 to 0.18 m/s.

### Improvement 3: v2 looks further ahead

v2 may now look up to 0.25 s ahead instead of 0.15 s. The gain is small: at 2.7 s it was 20 to 24 mm from the goal, against 25 to 31 mm with v1. Meet-hand has a much larger effect, so v1 with meet-hand is the setting in use.

### A hand that hesitates (W2)

*Curves of the figure: runs R34–R36 (meet-hand off) and R28–R30 (on) in the data section.*

W2, three runs each. The hand pulls back after about 2 s and returns after about 3 s. With meet-hand the arm stays closer on the first approach and while the hand pulls back. It is a little farther away at 3.5 s, when the hand returns. Both are within 5 mm again after about 4.5 s.

### An aborted reach (W1), and the 25 cm movement

**Drift after the hand has left** (W1, three runs each)

| Setting | Each run, mm | Mean |
|---|---|---|
| meet-hand off | 54, 249, 49 | 117.3 |
| meet-hand on | 45, 47, 47 | 46.3 |

W1 drifts more than N4 because the arm is still moving when the hand leaves. Braking from 0.16 m/s takes about 45 mm. The mean of the upper row is pulled up by the single 249 mm run.

> **What went wrong in the 249 mm run.** When the hand leaves, the target should freeze where the arm stops. The arm was at the upper edge of its allowed area (calculated height about 50 cm), and the frozen point was just outside. The arm ignores points outside the area and continued to the last valid one, which belonged to the leaving hand. It moved 25 cm **towards where the person would be**. This can also happen with meet-hand switched on.

> **The fix.** The frozen point is now always kept 5 mm inside the allowed area. In a separate test container all 42 unit tests of this part pass, and the two new tests fail without the fix. The complete check has one remaining failure, a file format check that needs internet. **The fix is not saved in git, not built on the robot computer and not tested on the arm.**

One similar case is still open: a hand that leaves the allowed area within 0.1 s, before the withdrawal is recognised, can also leave a last valid point near the person.

### Robot connection

The robot expects a command every millisecond. On 21 December the number of late cycles varied widely from start to start:

**Late cycles per start of the robot programs** (21 December, by start time)

| Start | Late cycles |
|---|---|
| 17:10 | 119 |
| 17:14 | 25 |
| 17:26 | 20 |
| 17:30 | 68 |
| 17:41 | 52 |
| 17:42 | 11 |
| 17:43 | 25 |
| 17:45 | 25 |
| 17:46 | 82 |
| 18:10 | 174 |
| 18:26 | 79 |
| 18:30 | 0 |
| 18:48 | 303 |
| 19:09 | 2 |
| 19:21 | 0 |
| 19:25 | 11 |
| 19:26 | 5 |
| 19:29 | 81 |
| 19:34 | 0 |

Counted from the log files. The starts lasted different lengths of time, so the counts are not rates (see the table of starts in the data section). The longest cycle of the day took 5.04 ms, at 17:10, when the robot stopped itself.

- **The robot stopped itself once**, at 17:10. No handover run was cut short.
- **Five starts were refused** (17:14, 17:41, 17:42, 19:25 and 19:26) because the robot was still in its error state and had to be reset first.
- **Likely cause:** the network traffic shares processor core 0 with most other work. The setting that moves it to its own core needs an administrator and is lost at every restart.


## What the articles say

The results next to the uploaded handover literature

The facts about the articles come from the thesis comparison table and its full-text corrections of 25 November. The articles used other robots, tasks and measures, so the numbers **cannot be compared directly**. They show which direction is supported and what still has to be measured.

| Article | What it found | What it means for these runs |
|---|---|---|
| Käppler et al. 2023 | Same arm type. The robot followed the hand until 30 cm away. Handovers were not significantly slower, but people **trusted it less and felt less safe**. | This system follows up to 10 cm above the hand, and meet-hand arrives sooner. Whether that feels safe has not been measured and must be, with people. |
| Melchiorre et al. 2021 | Predicting the hand shortened the waiting time from 1.17 to 0.93 s, with a replayed or virtual hand. | Points the same way: approaching a moving hand early saves time. Here 0.8 s, mainly from meet-hand and less from looking further ahead. |
| Meng et al. 2022 | The robot stops and plans again when the hand moves. Success fell with every hand movement. | W2 is this case. With continuous following, all six runs were within 5 mm again after the hand returned. |
| Kupcsik et al. 2018 | Handovers to a person approaching at 0.1 to 1 m/s. | The simulated hand reaches at up to about 0.9 m/s, so the tests cover most of this range. The arm itself reached about 0.2 m/s, and 0.3 m/s in C5. |
| Iori et al. 2023; Perovic et al. 2023 | The handover position is given; only the timing adapts to the hand. | This system adapts the *place* as well. That is the main difference. |
| Biagi et al. 2026 | Adapting the orientation lowered workload and raised trust compared with a fixed one. | Supports testing `full` further, although it lags about 4 cm during a turn. |
| Ferrari et al. 2024 | A safety layer based on ISO/TS 15066 scales the speed in every cycle. | The stopping limit used here is not a certified safety function. A risk assessment is still needed. |
| Penzotti & Controzzi 2025; Costanzo et al. 2021 | The release is decided from measured forces or touch. | Here the release is only a message. Opening the gripper safely is still to be built. |
| Hoffman 2019; Ortenzi et al. 2021 | Measures for good handovers: waiting times, success rate, total time, trust. | So far only distance, time and drift are measured. These measures are needed for the study with people. |

> **A gap in the literature.** The project’s literature notes found no study of a receiver who aborts the reach (W1). The 25 cm case came up in exactly this test, so it is worth keeping in the thesis.

### All 27 uploaded articles

| Topic | Articles |
|---|---|
| Reviews and measures | Strabala et al. 2013 · Hoffman 2019 · Ortenzi et al. 2021 · Kshirsagar & Hoffman 2022 · Balasubramanian et al. 2015 (smoothness) |
| Following the hand | Costanzo et al. 2021 · Melchiorre et al. 2021 · Käppler et al. 2023 |
| Learned motion shapes | Prada et al. 2013 · Prada et al. 2014 · Maeda et al. 2017 · Iori et al. 2023 · Perovic et al. 2023 · Kim et al. 2025 |
| Learning by trial | Kupcsik et al. 2018 · Kshirsagar et al. 2021 · Lagomarsino et al. 2023 |
| Planning | He et al. 2022 · Meng et al. 2022 · Oelerich et al. 2024 (robot receives) · Biagi et al. 2026 |
| Release and force | Khanna et al. 2023 · Ferrari et al. 2024 · Penzotti & Controzzi 2025 |
| Software | Berscheid & Kröger 2021 (Ruckig) · Iovino et al. 2022 (behavior trees) · SkiROS2 2023 |


## Where things stand

What is saved, what is missing, what comes next

### State of the code

| Change | State | Commit |
|---|---|---|
| Goal position in hold (18 Dec) | Pushed | fer_ros2 091a6da |
| handover_real.py (18 Dec) | Pushed | experiments 27af2b4, ccbc539 |
| Container scripts, display layout (18 Dec) | Pushed | fer_ros2 9fcf802, 5239906, e017f91, 8a2990c |
| v2 looks 0.25 s ahead | Pushed | fer_ros2 2bbd779, experiments 6a12b75 |
| No speed while the hand pulls away | Pushed | fer_ros2 292be55 |
| Tracker script and clearer messages | Pushed | experiments 4a959ca, dfd2beb, 7086230, 8245e9b, 481b945, d856484 |
| Meet-hand as the default | Saved, **not pushed** | fer_ros2 01add9b, experiments 29ff460 |
| Frozen point stays inside the area | **Not saved**; tests pass | – |

### Next steps, in this order

|  | Step | Done when |
|---|---|---|
| 1 | Push meet-hand; save and push the fix for the 25 cm case | Both repositories are clean |
| 2 | Build the fix on the robot computer and repeat W1, three runs with and three without meet-hand | No drift above about 5 cm |
| 3 | Have an administrator move the robot’s network traffic to its own core, at every start | Few or no late cycles; recording is possible |
| 4 | Measure the arm’s real reaction time. The program assumes 0.12 s; the runs suggest 0.2 s or more (rough reading) | Value confirmed or corrected |
| 5 | Repeat `full` with the improvements, and try other seeds and higher speeds | Results do not depend on one seed |
| 6 | Build the connection to the real hand tracker | Position is steady and correct at known points |
| 7 | Record a person with the arm standing still, then replay those movements with nobody near | Replays run without surprises |
| 8 | Follow a real person’s hand | Only after steps 1 to 7 and a risk assessment |

> **Until step 2 is done:** do not switch meet-hand off, and keep everyone out of the arm’s reach. The 25 cm case can also occur with meet-hand on.

### How far the results can be trusted

- **Three runs per setting, one seed, one speed.** The differences for N4 are clear and repeat. Small differences, such as v1 against v2, may not hold elsewhere.
- **The distance curves are printed about four times a second,** so times are accurate to about 0.3 s.
- **The simulated hand does not react to the robot.** A real person does.
- **The 249 mm case is one run.** Its cause was found from the log and the code; the arm’s height was calculated, not measured.


## Data

Three tables and one CSV block. All runs: real robot, simulated hand, seed 1, speed 0.2, profile `conservative`.

### Runs

Taken from the summary that `--debug` prints after each run. Empty = not printed by the script version of that time.

- `code`: **A** = 18 December, before the goal position fix (`091a6da`). **B** = with it. **C** = also with "no speed while the hand pulls away" (`292be55`).
- `drift_mm`: the arm's farthest point after the target stopped, from where it was at the stop. `end_mm`, `end_direction_mm`: where it ended (x away from the robot, y left, z up).
- `stop_goal_mm`: distance to the frozen goal at the stop. `stop_s`: time of the stop. In W2 the hand also stops the target once at about 2 s, when it pulls back; the values belong to the last stop.
- `meet_hand`: `off` also for runs before the option existed.
- `log`: day and time in the name of the log file in `log/`.
- R02 used `full` before the fix; `full` was not affected by that bug.


| run | day | code | scenario | mode | variant | meet_hand | offset_cm | release | drift_mm | end_mm | end_direction_mm | stop_goal_mm | stop_s | closest_mm | farthest_mm | hand_top_mps | arm_top_mps | arm_age_max_ms | late_cycles | log |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| R01 | 18 Dec | A | N4_present_turn | hold | v1 | off | 10 | off |  |  |  |  |  | 1 | 325 | 0.90 | 0.22 | 80 | 1 |  |
| R02 | 18 Dec | A | N4_present_turn | full | v1 | off | 10 | on |  |  |  |  |  | 0 | 325 | 0.90 | 0.20 | 77 | 1 |  |
| R03 | 18 Dec | B | N4_present_turn | hold | v1 | off | 10 | on |  |  |  |  |  | 0 | 326 | 0.90 | 0.22 | 75 | 3 | 18-18-18-23 |
| R04 | 18 Dec | B | N4_present_turn | hold | v1 | off | 10 | on | 38 | 1 | x +1 y +0 z -0 | 0 | 9.5 | 0 | 323 | 0.90 | 0.22 | 78 | 2 | 18-18-58-15 |
| R05 | 18 Dec | B | C5_curved_cross | hold | v1 | off | 10 | on | 24 | 1 | x +0 y +0 z -0 | 0 | 5.0 | 0 | 353 | 1.21 | 0.33 | 79 | 0 | 18-18-58-15 |
| R06 | 18 Dec | B | C5_curved_cross | hold | v1 | off | 8 | on | 26 | 1 | x +1 y +0 z -0 | 0 | 5.0 | 0 | 362 | 1.21 | 0.32 | 75 | 0 | 18-18-58-15 |
| R07 | 18 Dec | B | N4_present_turn | hold | v1 | off | 10 | on | 35 | 1 | x +0 y +0 z -0 | 0 | 9.5 | 0 | 320 | 0.90 | 0.21 | 81 | 2 | 18-18-58-15 |
| R08 | 18 Dec | B | N4_present_turn | hold | v1 | off | 10 | on | 27 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 322 | 0.90 | 0.23 | 80 | 1 | 18-18-58-15 |
| R09 | 18 Dec | B | N4_present_turn | hold | v1 | off | 10 | on | 36 | 1 | x +1 y +0 z -0 | 0 | 9.5 | 0 | 322 | 0.90 | 0.22 | 73 | 1 | 18-18-58-15 |
| R10 | 18 Dec | B | N4_present_turn | full | v1 | off | 10 | on | 25 | 0 | x -0 y +0 z -0 | 1 | 9.5 | 1 | 323 | 0.90 | 0.20 | 78 | 4 | 18-18-58-15 |
| R11 | 18 Dec | B | N4_present_turn | full | v1 | off | 10 | on | 7 | 0 | x -0 y -0 z -0 | 0 | 9.5 | 0 | 322 | 0.90 | 0.19 | 73 | 0 | 18-18-58-15 |
| R12 | 18 Dec | B | N4_present_turn | full | v1 | off | 10 | on | 20 | 0 | x +0 y -0 z -0 | 0 | 9.5 | 0 | 313 | 0.90 | 0.19 | 256 | 2 | 18-18-58-15 |
| R13 | 21 Dec | B | N4_present_turn | hold | v1 | off | 10 | off | 37 | 1 | x +1 y +0 z -0 | 0 | 9.5 | 0 | 323 | 0.90 | 0.21 | 72 | 5 | 21-17-30-52 |
| R14 | 21 Dec | B | N4_present_turn | full | v2 | off | 10 | off | 13 | 1 | x -1 y +0 z -0 | 1 | 9.5 | 1 | 315 | 0.90 | 0.20 | 71 | 4 | 21-17-43-54 |
| R15 | 21 Dec | B | N4_present_turn | hold | v1 | off | 10 | off | 32 | 0 | x +0 y +0 z -0 | 0 | 9.5 | 0 | 326 | 0.90 | 0.22 | 74 | 8 | 21-17-45-14 |
| R16 | 21 Dec | C | N4_present_turn | hold | v1 | off | 10 | off | 13 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 319 | 0.89 | 0.22 | 69 | 7 | 21-18-48-20 |
| R17 | 21 Dec | C | N4_present_turn | hold | v1 | off | 10 | off | 14 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 321 | 0.90 | 0.22 | 69 | 9 | 21-18-48-20 |
| R18 | 21 Dec | C | N4_present_turn | hold | v1 | off | 10 | off | 13 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 321 | 0.90 | 0.22 | 67 | 0 | 21-18-48-20 |
| R19 | 21 Dec | C | N4_present_turn | hold | v2 | off | 10 | off | 13 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 314 | 0.90 | 0.23 | 71 | 0 | 21-19-09-44 |
| R20 | 21 Dec | C | N4_present_turn | hold | v2 | off | 10 | off | 11 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 326 | 0.90 | 0.23 | 69 | 0 | 21-19-09-44 |
| R21 | 21 Dec | C | N4_present_turn | hold | v2 | off | 10 | off | 15 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 317 | 0.90 | 0.23 | 69 | 0 | 21-19-09-44 |
| R22 | 21 Dec | C | N4_present_turn | hold | v1 | on | 10 | off | 12 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 321 | 0.90 | 0.18 | 70 | 0 | 21-19-21-46 |
| R23 | 21 Dec | C | N4_present_turn | hold | v1 | on | 10 | off | 16 | 1 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 321 | 0.90 | 0.17 | 69 | 0 | 21-19-21-46 |
| R24 | 21 Dec | C | N4_present_turn | hold | v1 | on | 10 | off | 14 | 0 | x +0 y +0 z +0 | 0 | 9.5 | 0 | 323 | 0.90 | 0.18 | 69 | 0 | 21-19-21-46 |
| R25 | 21 Dec | C | W1_abort | hold | v1 | on | 10 | off | 45 | 16 | x +15 y +0 z -6 | 15 | 1.6 | 5 | 320 | 0.86 | 0.18 | 68 | 3 | 21-19-29-22 |
| R26 | 21 Dec | C | W1_abort | hold | v1 | on | 10 | off | 47 | 16 | x +15 y +0 z -6 | 16 | 1.6 | 4 | 314 | 0.86 | 0.18 | 70 | 5 | 21-19-29-22 |
| R27 | 21 Dec | C | W1_abort | hold | v1 | on | 10 | off | 47 | 16 | x +15 y +0 z -6 | 15 | 1.6 | 5 | 314 | 0.86 | 0.18 | 69 | 5 | 21-19-29-22 |
| R28 | 21 Dec | C | W2_pull_back | hold | v1 | on | 10 | off | 16 | 1 | x +1 y +0 z +0 | 0 | 6.7 | 0 | 324 | 0.97 | 0.18 | 72 | 9 | 21-19-29-22 |
| R29 | 21 Dec | C | W2_pull_back | hold | v1 | on | 10 | off | 15 | 1 | x +1 y +0 z +0 | 0 | 6.7 | 0 | 319 | 0.97 | 0.18 | 73 | 8 | 21-19-29-22 |
| R30 | 21 Dec | C | W2_pull_back | hold | v1 | on | 10 | off | 13 | 1 | x +1 y +0 z +0 | 0 | 6.7 | 0 | 322 | 0.97 | 0.19 | 75 | 9 | 21-19-29-22 |
| R31 | 21 Dec | C | W1_abort | hold | v1 | off | 10 | off | 54 | 11 | x +10 y +0 z -4 | 9 | 1.6 | 2 | 315 | 0.86 | 0.18 | 68 | 0 | 21-19-34-40 |
| R32 | 21 Dec | C | W1_abort | hold | v1 | off | 10 | off | 249 | 249 | x +220 y +17 z -115 | 9 | 1.6 | 9 | 321 | 0.86 | 0.18 | 69 | 0 | 21-19-34-40 |
| R33 | 21 Dec | C | W1_abort | hold | v1 | off | 10 | off | 49 | 13 | x +12 y +0 z -6 | 12 | 1.6 | 1 | 320 | 0.86 | 0.18 | 68 | 0 | 21-19-34-40 |
| R34 | 21 Dec | C | W2_pull_back | hold | v1 | off | 10 | off | 15 | 1 | x +1 y +0 z +0 | 0 | 6.7 | 0 | 326 | 0.97 | 0.18 | 69 | 0 | 21-19-34-40 |
| R35 | 21 Dec | C | W2_pull_back | hold | v1 | off | 10 | off | 15 | 1 | x +1 y +0 z +0 | 0 | 6.7 | 0 | 325 | 0.97 | 0.18 | 70 | 0 | 21-19-34-40 |
| R36 | 21 Dec | C | W2_pull_back | hold | v1 | off | 10 | off | 18 | 1 | x +1 y +0 z +0 | 0 | 6.7 | 0 | 325 | 0.97 | 0.18 | 72 | 0 | 21-19-34-40 |

### Starts of the robot programs

`late_cycles` counts "Overrun detected" in the log; `longest_ms` is the longest control cycle (limit 1 ms). `seconds` is the time between the first and the last log entry, so late cycles per minute can be calculated. `settled_mm` lists every distance at which the arm counted as settled. In N4 there are often two per run.


| log | seconds | late_cycles | longest_ms | settled_mm |
|---|---|---|---|---|
| handover_real_2026-12-18-16-24-34 | 74 | 0 |  |  |
| handover_real_2026-12-18-16-35-28 | 1 | 0 |  |  |
| handover_real_2026-12-18-16-36-23 | 2 | 0 |  |  |
| handover_real_2026-12-18-16-37-19 | 135 | 22 | 2.85 | 3.7 |
| handover_real_2026-12-18-16-46-07 | 152 | 8 | 1.60 | 3.8 |
| handover_real_2026-12-18-16-49-06 | 405 | 37 | 1.65 | 3.6 3.7 |
| handover_real_2026-12-18-16-56-05 | 387 | 59 | 2.06 | 3.3 3.0 3.8 3.3 4.1 3.1 |
| handover_real_2026-12-18-17-03-17 | 56 | 0 |  |  |
| handover_real_2026-12-18-17-04-23 | 1420 | 110 | 1.98 | 3.1 3.1 3.7 3.1 3.8 3.3 |
| handover_real_2026-12-18-17-32-09 | 98 | 11 | 1.41 |  |
| handover_real_2026-12-18-17-33-56 | 798 | 51 | 1.74 | 3.4 4.2 |
| handover_real_2026-12-18-17-57-10 | 26 | 1 | 1.14 |  |
| handover_real_2026-12-18-17-57-43 | 104 | 7 | 1.69 | 3.2 |
| handover_real_2026-12-18-17-59-34 | 164 | 18 | 1.49 | 3.2 |
| handover_real_2026-12-18-18-06-14 | 434 | 44 | 1.91 | 3.3 |
| handover_real_2026-12-18-18-18-23 | 2378 | 228 | 1.74 | 3.1 |
| handover_real_2026-12-18-18-58-15 | 1697 | 124 | 1.68 | 3.0 2.6 3.1 3.0 3.2 3.3 2.9 4.3 3.1 4.4 2.8 4.1 |
| handover_real_2026-12-21-17-10-32 | 131 | 119 | 5.04 |  |
| handover_real_2026-12-21-17-14-16 | 26 | 25 | 4.50 |  |
| handover_tracker_2026-12-21-17-26-50 | 35 | 20 | 1.88 |  |
| handover_real_2026-12-21-17-30-52 | 197 | 68 | 2.25 | 3.1 2.9 3.7 |
| handover_real_2026-12-21-17-41-41 | 55 | 52 | 4.36 |  |
| handover_real_2026-12-21-17-42-49 | 12 | 11 | 3.70 |  |
| handover_real_2026-12-21-17-43-54 | 67 | 25 | 1.90 | 3.4 4.1 |
| handover_real_2026-12-21-17-45-14 | 62 | 25 | 1.81 | 3.0 |
| handover_tracker_2026-12-21-17-46-29 | 1300 | 82 | 2.47 | 4.2 3.1 4.5 |
| handover_tracker_2026-12-21-18-10-01 | 865 | 174 | 2.32 | 6.6 4.6 7.5 2.3 3.3 5.8 |
| handover_tracker_2026-12-21-18-26-26 | 206 | 79 | 2.23 |  |
| handover_tracker_2026-12-21-18-30-47 | 540 | 0 |  | 5.9 |
| handover_real_2026-12-21-18-48-20 | 937 | 303 | 2.15 | 3.0 3.1 3.2 |
| handover_real_2026-12-21-19-09-44 | 662 | 2 | 1.99 | 3.0 3.0 2.8 |
| handover_real_2026-12-21-19-21-46 | 215 | 0 |  | 3.7 3.2 4.1 3.6 3.4 3.5 |
| handover_real_2026-12-21-19-25-44 | 13 | 11 | 3.55 |  |
| handover_real_2026-12-21-19-26-04 | 7 | 5 | 3.15 |  |
| handover_real_2026-12-21-19-29-22 | 170 | 81 | 1.81 | 2.8 3.3 2.9 |
| handover_real_2026-12-21-19-34-40 | 300 | 0 |  | 2.6 2.7 2.1 |

### Values from the literature

From the thesis comparison table and its corrections, not read again for this report. Not directly comparable with the runs.

| Source | Setting | Value |
|---|---|---|
| Käppler et al. 2023 | adaptive following to 30 cm, then frozen; 40 participants | handover time longer in all four runs, not significantly; trust and perceived safety lower |
| Melchiorre et al. 2021 | hand prediction, replayed or virtual hand | waiting time 1.17 s → 0.93 s |
| Kupcsik et al. 2018 | hand approaching the robot | hand speed 0.1–1 m/s |
| Döhring et al. 2020 | measured receiver reaches (scenario literature, not one of the 27) | peak speed 0.32–0.95 m/s |
| Nemlekar et al. 2018 | receiver reaction time (known only from a citing paper) | 0.43 ± 0.19 s |
| Prada et al. 2014 | goal = human hand, 7 participants, over 1000 trials | 94 % of robot-to-human handovers succeeded |
| Ferrari et al. 2024 | compliant arm with learned release, 20 participants | 2 failures of 60, against 16 of 60 |
| Strabala et al. 2013 | reactive controller against planner (robot receives) | about 2 times faster; 83 % of 70 attempts succeeded (from their earlier work) |
| Costanzo et al. 2021 | final load transfer (robot receives) | about 0.4 s |
| Maeda et al. 2017 | position error at the predicted point | at most about 3 cm |

### Curves of every run

One line per status line, about four per second. `run` matches the table above. An empty speed means that none was available yet.

To load both tables and plot, for example, N4 without and with meet-hand:

```python
import io, re
import pandas as pd
import matplotlib.pyplot as plt

text = open("docs/2026-12-21_HandoverReport.md", encoding="utf-8").read()
curves = pd.read_csv(io.StringIO(re.search(r"```csv\n(.*?)```", text, re.S)[1]))

table = re.search(r"^\| run \|.*?(?=\n\n)", text, re.S | re.M)[0].splitlines()
cells = [[c.strip() for c in line.strip("|").split("|")] for line in table]
runs = pd.DataFrame(cells[2:], columns=cells[0]).set_index("run")

chosen = runs[(runs.scenario == "N4_present_turn") & (runs.code == "C") & (runs.variant == "v1")]
for run, info in chosen.iterrows():
    c = curves[curves.run == run]
    plt.plot(c.t_s, c.distance_mm, color="C1" if info.meet_hand == "on" else "C0", label=f"{run} meet-hand {info.meet_hand}")
plt.xlim(1, 4); plt.ylim(0, 250); plt.xlabel("s"); plt.ylabel("mm to the goal"); plt.legend(); plt.show()
```

```csv
run,t_s,distance_mm,hand_speed_mps,arm_speed_mps,hand_data_age_ms,arm_data_age_ms
R01,0.0,576,,,8,28
R01,0.3,576,0.00,0.00,6,19
R01,0.5,547,0.10,0.00,1,12
R01,0.8,325,0.73,0.00,5,16
R01,1.0,178,0.72,0.02,9,3
R01,1.3,153,0.19,0.22,9,4
R01,1.6,191,0.02,0.07,6,8
R01,1.8,161,0.03,0.18,0,61
R01,2.1,109,0.03,0.18,10,54
R01,2.4,73,0.01,0.17,12,49
R01,2.6,26,0.03,0.12,9,52
R01,2.9,14,0.04,0.06,9,53
R01,3.2,3,0.03,0.05,4,42
R01,3.4,4,0.03,0.03,2,39
R01,3.7,8,0.04,0.04,2,27
R01,3.9,5,0.03,0.05,5,19
R01,4.2,4,0.01,0.03,6,26
R01,4.5,6,0.00,0.01,2,26
R01,4.7,5,0.00,0.01,9,25
R01,5.0,3,0.00,0.01,8,28
R01,5.3,2,0.00,0.00,9,12
R01,5.5,1,0.00,0.00,9,63
R01,5.8,2,0.02,0.00,4,52
R01,6.0,5,0.03,0.02,6,57
R01,6.3,5,0.03,0.04,8,61
R01,6.6,4,0.03,0.03,4,62
R01,6.8,5,0.03,0.03,6,47
R01,7.1,5,0.02,0.04,5,49
R01,7.4,7,0.03,0.03,14,41
R01,7.6,6,0.02,0.04,13,34
R01,7.9,5,0.02,0.02,4,18
R01,8.1,5,0.03,0.02,8,3
R01,8.4,5,0.03,0.04,3,61
R01,8.6,3,0.02,0.03,6,47
R01,8.9,1,0.01,0.02,2,50
R01,9.2,2,0.00,0.01,1,48
R01,9.4,2,0.13,0.00,4,35
R01,9.7,62,0.82,0.05,0,35
R01,10.0,300,0.69,0.09,1,38
R01,10.2,438,0.03,0.16,6,41
R01,10.5,464,0.00,0.08,7,33
R01,10.7,474,0.00,0.02,11,18
R01,11.0,477,0.00,0.01,5,6
R02,0.0,576,,,4,39
R02,0.3,576,0.00,0.00,4,31
R02,0.5,554,0.08,0.00,6,17
R02,0.8,396,0.71,0.00,0,16
R02,1.0,173,0.72,0.02,7,18
R02,1.3,171,0.22,0.19,10,12
R02,1.6,193,0.02,0.05,4,65
R02,1.8,166,0.03,0.20,2,67
R02,2.1,107,0.03,0.16,12,71
R02,2.4,75,0.01,0.14,8,60
R02,2.6,31,0.03,0.12,4,64
R02,2.9,12,0.04,0.07,0,46
R02,3.1,4,0.03,0.05,8,50
R02,3.4,4,0.03,0.03,3,38
R02,3.7,9,0.04,0.04,14,22
R02,3.9,4,0.03,0.05,5,27
R02,4.2,3,0.01,0.03,6,20
R02,4.5,6,0.00,0.00,6,25
R02,4.7,8,0.00,0.01,5,9
R02,5.0,39,0.00,0.07,9,61
R02,5.2,39,0.00,0.09,7,64
R02,5.5,23,0.00,0.07,1,50
R02,5.8,11,0.01,0.04,1,43
R02,6.0,3,0.03,0.02,1,56
R02,6.3,3,0.03,0.03,7,45
R02,6.5,5,0.03,0.03,12,38
R02,6.8,6,0.03,0.04,2,48
R02,7.1,5,0.02,0.04,7,35
R02,7.3,6,0.03,0.04,3,24
R02,7.6,7,0.02,0.04,9,15
R02,7.8,4,0.01,0.04,18,74
R02,8.1,6,0.02,0.03,10,58
R02,8.4,6,0.03,0.04,0,62
R02,8.6,2,0.02,0.03,1,47
R02,8.9,1,0.01,0.02,6,32
R02,9.1,3,0.00,0.01,3,25
R02,9.4,3,0.08,0.00,3,28
R02,9.6,2,0.73,0.04,7,16
R02,9.9,289,0.78,0.07,5,19
R02,10.2,405,0.13,0.07,7,3
R02,10.4,413,0.00,0.02,7,6
R02,10.7,416,0.00,0.02,8,57
R02,11.0,419,0.00,0.01,1,59
R02,11.2,420,0.00,0.01,2,47
R03,0.0,576,,,9,24
R03,0.3,576,0.00,0.00,6,14
R03,0.5,552,0.10,0.00,2,66
R03,0.8,389,0.72,0.00,5,67
R03,1.0,175,0.72,0.00,6,63
R03,1.3,156,0.23,0.22,8,49
R03,1.6,191,0.02,0.09,2,38
R03,1.8,173,0.03,0.16,8,38
R03,2.1,108,0.04,0.18,9,28
R03,2.3,72,0.01,0.17,1,15
R03,2.6,25,0.03,0.12,11,18
R03,2.9,13,0.04,0.06,2,21
R03,3.1,5,0.03,0.06,4,72
R03,3.4,4,0.03,0.03,10,62
R03,3.6,7,0.04,0.04,0,46
R03,3.9,6,0.03,0.05,0,50
R03,4.2,4,0.01,0.04,1,53
R03,4.4,6,0.00,0.01,8,54
R03,4.7,5,0.00,0.01,7,56
R03,5.0,3,0.00,0.01,9,62
R03,5.2,2,0.00,0.00,8,53
R03,5.5,1,0.00,0.00,6,53
R03,5.8,3,0.01,0.00,6,32
R03,6.0,5,0.02,0.02,9,24
R03,6.3,6,0.03,0.03,10,29
R03,6.5,5,0.03,0.03,2,14
R03,6.8,6,0.03,0.03,0,16
R03,7.1,6,0.02,0.04,7,17
R03,7.3,6,0.03,0.03,8,9
R03,7.6,5,0.02,0.04,6,12
R03,7.9,4,0.02,0.02,13,22
R03,8.1,5,0.03,0.02,5,21
R03,8.4,5,0.03,0.04,1,8
R03,8.6,3,0.02,0.03,12,58
R03,8.9,2,0.01,0.02,8,47
R03,9.2,2,0.00,0.01,2,48
R03,9.4,2,0.17,0.00,2,48
R03,9.7,3,0.82,0.06,2,35
R03,9.9,324,0.73,0.06,6,19
R03,10.2,433,0.05,0.09,1,24
R03,10.5,442,0.00,0.02,13,23
R03,10.7,445,0.00,0.01,1,7
R03,11.0,448,0.00,0.01,4,57
R03,11.2,448,0.00,0.00,7,44
R04,0.0,577,,,2,24
R04,0.3,576,0.00,0.00,7,12
R04,0.5,555,0.12,0.00,2,12
R04,0.8,403,0.74,0.00,1,12
R04,1.0,178,0.72,0.00,2,63
R04,1.3,154,0.21,0.20,8,52
R04,1.6,190,0.02,0.10,12,52
R04,1.8,173,0.03,0.16,2,55
R04,2.1,109,0.03,0.17,1,56
R04,2.4,73,0.01,0.17,8,56
R04,2.6,26,0.03,0.11,5,56
R04,2.9,14,0.04,0.06,9,44
R04,3.1,3,0.03,0.05,0,29
R04,3.4,4,0.03,0.03,1,32
R04,3.7,8,0.04,0.04,0,34
R04,4.0,6,0.03,0.05,10,38
R04,4.2,4,0.01,0.03,11,22
R04,4.5,6,0.00,0.01,6,24
R04,4.7,5,0.00,0.01,4,15
R04,5.0,3,0.00,0.01,10,69
R04,5.3,1,0.00,0.00,10,4
R04,5.5,1,0.00,0.00,8,6
R04,5.8,3,0.02,0.00,9,57
R04,6.0,5,0.03,0.02,4,48
R04,6.3,4,0.03,0.04,1,46
R04,6.6,3,0.03,0.03,0,50
R04,6.8,6,0.03,0.03,3,50
R04,7.1,6,0.02,0.04,8,43
R04,7.3,6,0.03,0.03,0,29
R04,7.6,7,0.02,0.04,1,15
R04,7.9,4,0.02,0.03,6,13
R04,8.1,6,0.03,0.02,8,17
R04,8.4,5,0.03,0.04,10,22
R04,8.7,3,0.02,0.03,1,7
R04,8.9,2,0.01,0.02,4,60
R04,9.2,2,0.00,0.01,4,47
R04,9.4,2,0.15,0.00,6,49
R04,9.7,3,0.83,0.06,2,51
R04,10.0,323,0.68,0.09,0,39
R04,10.2,429,0.03,0.09,10,36
R04,10.5,439,0.00,0.04,1,26
R04,10.7,444,0.00,0.01,4,13
R04,11.0,447,0.00,0.01,6,64
R05,0.0,546,,,9,66
R05,0.3,546,0.00,0.00,3,53
R05,0.5,495,0.29,0.00,7,52
R05,0.8,353,0.78,0.00,8,36
R05,1.0,300,0.60,0.04,3,24
R05,1.3,273,0.05,0.27,4,10
R05,1.5,247,0.00,0.18,0,65
R05,1.8,187,0.04,0.17,9,67
R05,2.1,120,0.58,0.16,3,2
R05,2.3,164,0.86,0.33,6,5
R05,2.6,259,0.38,0.20,2,74
R05,2.9,241,0.00,0.27,2,62
R05,3.1,170,0.00,0.27,10,59
R05,3.4,115,0.00,0.28,4,65
R05,3.7,37,0.00,0.19,1,56
R05,3.9,17,0.00,0.07,4,58
R05,4.2,6,0.00,0.02,4,60
R05,4.5,2,0.00,0.01,0,54
R05,4.7,1,0.00,0.00,2,46
R05,5.0,21,0.41,0.00,13,52
R05,5.2,303,1.21,0.07,9,41
R05,5.5,504,0.41,0.01,1,26
R05,5.8,507,0.00,0.05,6,25
R05,6.0,517,0.00,0.02,1,13
R05,6.3,519,0.00,0.01,2,65
R05,6.5,521,0.00,0.01,11,55
R06,0.0,555,,,5,40
R06,0.3,555,0.00,0.00,8,27
R06,0.5,494,0.30,0.00,8,30
R06,0.8,362,0.79,0.00,20,32
R06,1.1,296,0.53,0.10,8,36
R06,1.3,275,0.01,0.26,0,22
R06,1.6,247,0.00,0.18,11,16
R06,1.8,186,0.09,0.16,6,4
R06,2.1,117,0.61,0.16,7,55
R06,2.4,162,0.85,0.31,7,58
R06,2.6,261,0.37,0.19,4,44
R06,2.9,250,0.00,0.25,1,32
R06,3.1,181,0.00,0.28,11,22
R06,3.4,125,0.00,0.27,14,75
R06,3.6,43,0.00,0.22,10,64
R06,3.9,19,0.00,0.08,11,69
R06,4.2,5,0.00,0.03,7,60
R06,4.4,2,0.00,0.01,15,44
R06,4.7,1,0.00,0.00,1,31
R06,4.9,1,0.19,0.00,6,28
R06,5.2,1,1.16,0.06,2,18
R06,5.4,427,0.70,0.04,5,2
R06,5.7,507,0.00,0.06,2,5
R06,6.0,514,0.00,0.02,3,8
R06,6.2,519,0.00,0.01,6,62
R06,6.5,520,0.00,0.01,8,47
R07,0.0,577,,,3,24
R07,0.3,577,0.00,0.00,9,14
R07,0.5,548,0.13,0.00,10,18
R07,0.8,384,0.72,0.00,10,11
R07,1.0,166,0.71,0.00,1,65
R07,1.3,151,0.19,0.20,1,56
R07,1.6,188,0.02,0.10,1,49
R07,1.8,171,0.03,0.18,5,38
R07,2.1,131,0.04,0.18,1,27
R07,2.3,71,0.01,0.17,11,28
R07,2.6,39,0.03,0.11,12,33
R07,2.9,14,0.04,0.06,1,36
R07,3.1,7,0.03,0.06,12,20
R07,3.4,4,0.03,0.03,3,14
R07,3.7,8,0.04,0.04,1,15
R07,3.9,6,0.03,0.05,2,19
R07,4.2,4,0.01,0.03,8,19
R07,4.5,6,0.00,0.01,4,16
R07,4.7,5,0.00,0.01,6,14
R07,5.0,3,0.00,0.01,2,10
R07,5.3,2,0.00,0.00,9,5
R07,5.5,1,0.00,0.00,2,4
R07,5.8,3,0.02,0.00,1,70
R07,6.0,6,0.03,0.02,4,55
R07,6.3,4,0.03,0.03,13,49
R07,6.6,4,0.03,0.03,9,37
R07,6.8,6,0.03,0.03,6,40
R07,7.1,4,0.02,0.05,7,43
R07,7.4,6,0.03,0.04,8,46
R07,7.6,7,0.02,0.04,0,33
R07,7.9,5,0.02,0.02,10,29
R07,8.1,6,0.03,0.02,7,25
R07,8.4,5,0.03,0.04,2,25
R07,8.7,3,0.02,0.03,8,14
R07,8.9,2,0.01,0.02,3,67
R07,9.2,2,0.00,0.01,17,9
R07,9.4,2,0.22,0.00,1,64
R07,9.7,8,0.86,0.10,8,7
R07,10.0,324,0.65,0.07,12,62
R07,10.2,433,0.01,0.09,3,57
R07,10.5,441,0.00,0.03,4,58
R07,10.8,446,0.00,0.01,5,44
R07,11.0,448,0.00,0.00,9,30
R08,0.0,577,,,4,5
R08,0.3,576,0.00,0.00,2,7
R08,0.6,563,0.15,0.00,3,9
R08,0.8,322,0.77,0.00,2,9
R08,1.1,171,0.64,0.03,0,16
R08,1.3,155,0.15,0.21,11,66
R08,1.6,191,0.02,0.09,4,51
R08,1.8,174,0.03,0.16,4,36
R08,2.1,120,0.03,0.17,2,28
R08,2.4,72,0.01,0.16,2,28
R08,2.6,32,0.03,0.11,6,29
R08,2.9,18,0.04,0.07,10,16
R08,3.1,5,0.03,0.05,7,6
R08,3.4,4,0.03,0.03,13,61
R08,3.7,8,0.04,0.03,7,59
R08,3.9,7,0.03,0.05,9,52
R08,4.2,4,0.01,0.04,8,55
R08,4.4,5,0.00,0.01,9,40
R08,4.7,5,0.00,0.01,9,43
R08,5.0,3,0.00,0.01,5,48
R08,5.2,2,0.00,0.00,2,33
R08,5.5,1,0.00,0.00,12,36
R08,5.8,3,0.02,0.00,2,40
R08,6.0,5,0.03,0.02,9,34
R08,6.3,5,0.03,0.03,4,18
R08,6.6,4,0.03,0.03,10,17
R08,6.8,6,0.03,0.03,3,4
R08,7.1,5,0.02,0.05,10,6
R08,7.3,6,0.03,0.03,4,59
R08,7.6,7,0.02,0.03,3,62
R08,7.9,4,0.02,0.03,1,52
R08,8.1,6,0.03,0.02,0,56
R08,8.4,5,0.03,0.04,15,49
R08,8.6,3,0.02,0.03,2,34
R08,8.9,1,0.01,0.02,3,31
R08,9.2,2,0.00,0.01,10,29
R08,9.4,2,0.15,0.00,5,27
R08,9.7,1,0.85,0.06,16,31
R08,10.0,332,0.64,0.03,3,34
R08,10.2,436,0.03,0.06,7,19
R08,10.5,443,0.00,0.02,1,19
R08,10.7,446,0.00,0.01,11,9
R08,11.0,448,0.00,0.00,8,7
R09,0.0,577,,,4,25
R09,0.3,576,0.00,0.00,2,26
R09,0.5,547,0.12,0.00,5,12
R09,0.8,378,0.74,0.00,4,14
R09,1.0,172,0.72,0.00,3,63
R09,1.3,162,0.20,0.20,13,67
R09,1.6,190,0.02,0.09,7,64
R09,1.8,174,0.03,0.17,6,67
R09,2.1,109,0.03,0.18,13,67
R09,2.4,74,0.01,0.17,4,51
R09,2.6,32,0.03,0.12,14,55
R09,2.9,14,0.04,0.06,16,49
R09,3.2,5,0.03,0.05,3,47
R09,3.4,4,0.03,0.03,5,35
R09,3.7,8,0.04,0.04,4,18
R09,3.9,6,0.03,0.05,6,23
R09,4.2,4,0.01,0.03,1,26
R09,4.5,5,0.00,0.01,9,13
R09,4.7,5,0.00,0.01,4,13
R09,5.0,3,0.00,0.01,7,64
R09,5.2,2,0.00,0.00,9,2
R09,5.5,1,0.00,0.00,12,56
R09,5.8,3,0.01,0.00,4,41
R09,6.0,5,0.02,0.02,8,28
R09,6.3,5,0.03,0.03,8,13
R09,6.5,4,0.03,0.03,3,4
R09,6.8,6,0.03,0.03,1,4
R09,7.1,6,0.02,0.05,11,5
R09,7.3,6,0.03,0.03,2,9
R09,7.6,7,0.02,0.03,5,57
R09,7.8,4,0.01,0.03,1,61
R09,8.1,5,0.02,0.02,8,53
R09,8.4,4,0.03,0.04,8,45
R09,8.6,2,0.02,0.03,17,39
R09,8.9,2,0.01,0.02,0,24
R09,9.1,2,0.00,0.01,7,24
R09,9.4,2,0.09,0.00,14,27
R09,9.7,3,0.81,0.06,2,30
R09,9.9,306,0.75,0.09,3,13
R09,10.2,428,0.07,0.09,13,14
R09,10.5,440,0.00,0.03,6,10
R09,10.7,444,0.00,0.02,1,65
R09,11.0,447,0.00,0.01,3,65
R10,0.0,577,,,9,40
R10,0.3,576,0.00,0.00,10,20
R10,0.5,548,0.11,0.00,9,27
R10,0.8,323,0.73,0.00,5,29
R10,1.1,181,0.71,0.03,1,21
R10,1.3,171,0.20,0.20,10,8
R10,1.6,191,0.02,0.04,2,62
R10,1.8,150,0.03,0.19,7,60
R10,2.1,115,0.04,0.15,9,39
R10,2.3,73,0.01,0.15,3,31
R10,2.6,30,0.02,0.12,6,16
R10,2.8,15,0.03,0.07,9,4
R10,3.1,4,0.03,0.05,8,6
R10,3.4,3,0.03,0.03,2,4
R10,3.6,8,0.03,0.03,3,54
R10,3.9,7,0.03,0.05,5,43
R10,4.1,3,0.02,0.04,3,31
R10,4.4,5,0.00,0.01,1,33
R10,4.6,8,0.00,0.01,11,16
R10,4.9,31,0.00,0.08,7,5
R10,5.2,42,0.00,0.08,5,7
R10,5.4,23,0.00,0.07,5,10
R10,5.7,11,0.01,0.04,17,63
R10,6.0,4,0.02,0.03,13,52
R10,6.2,3,0.03,0.03,2,55
R10,6.5,5,0.03,0.03,0,59
R10,6.7,6,0.03,0.04,6,45
R10,7.0,6,0.03,0.04,10,41
R10,7.3,6,0.03,0.04,10,45
R10,7.5,7,0.03,0.04,1,32
R10,7.8,4,0.01,0.04,1,25
R10,8.1,6,0.02,0.03,7,24
R10,8.3,5,0.03,0.04,2,11
R10,8.6,2,0.02,0.03,8,11
R10,8.8,1,0.01,0.02,4,66
R10,9.1,3,0.00,0.01,1,66
R10,9.4,3,0.03,0.00,4,53
R10,9.6,1,0.66,0.02,3,46
R10,9.9,276,0.83,0.10,4,49
R10,10.1,402,0.17,0.06,2,42
R10,10.4,413,0.00,0.02,7,31
R10,10.6,417,0.00,0.02,1,18
R10,10.9,420,0.00,0.01,2,21
R10,11.2,421,0.00,0.00,2,5
R11,0.0,577,,,4,59
R11,0.3,577,0.00,0.00,14,50
R11,0.5,557,0.09,0.00,5,36
R11,0.8,404,0.67,0.00,11,24
R11,1.0,177,0.72,0.01,1,27
R11,1.3,166,0.18,0.18,1,31
R11,1.6,186,0.02,0.04,1,14
R11,1.8,153,0.03,0.19,9,6
R11,2.1,119,0.04,0.16,12,58
R11,2.3,67,0.01,0.15,1,61
R11,2.6,32,0.03,0.13,3,47
R11,2.8,17,0.04,0.07,6,32
R11,3.1,4,0.03,0.05,9,19
R11,3.3,3,0.03,0.04,6,4
R11,3.6,7,0.03,0.03,13,57
R11,3.9,6,0.03,0.05,3,57
R11,4.1,3,0.02,0.04,1,61
R11,4.4,6,0.00,0.01,3,56
R11,4.7,8,0.00,0.01,12,48
R11,4.9,28,0.00,0.06,7,48
R11,5.2,44,0.00,0.09,0,34
R11,5.4,30,0.00,0.07,3,19
R11,5.7,12,0.01,0.04,3,23
R11,6.0,3,0.02,0.02,1,26
R11,6.2,3,0.03,0.03,10,25
R11,6.5,6,0.03,0.03,2,12
R11,6.8,5,0.03,0.04,2,15
R11,7.0,6,0.02,0.04,1,18
R11,7.3,6,0.03,0.03,6,4
R11,7.5,6,0.03,0.04,8,58
R11,7.8,3,0.01,0.04,6,63
R11,8.1,6,0.02,0.03,11,49
R11,8.3,5,0.03,0.04,15,35
R11,8.6,1,0.02,0.03,2,34
R11,8.8,1,0.01,0.02,2,38
R11,9.1,3,0.00,0.01,1,24
R11,9.4,1,0.04,0.00,8,22
R11,9.6,1,0.69,0.02,0,6
R11,9.9,293,0.82,0.01,9,10
R11,10.2,421,0.13,0.02,2,12
R11,10.4,421,0.00,0.01,2,65
R11,10.7,421,0.00,0.01,9,55
R11,10.9,421,0.00,0.00,9,59
R11,11.2,422,0.00,0.00,5,43
R12,0.0,577,,,7,57
R12,0.3,577,0.00,0.00,1,48
R12,0.5,577,0.09,0.00,5,65
R12,0.8,403,0.72,0.00,5,67
R12,1.0,173,0.72,0.00,5,61
R12,1.3,161,0.23,0.17,6,47
R12,1.6,188,0.02,0.03,8,50
R12,1.8,153,0.03,0.19,6,34
R12,2.1,108,0.04,0.15,14,24
R12,2.3,67,0.01,0.15,13,25
R12,2.6,26,0.03,0.11,6,14
R12,2.9,13,0.04,0.06,6,15
R12,3.1,5,0.03,0.05,7,66
R12,3.4,3,0.03,0.03,9,62
R12,3.6,8,0.04,0.03,9,55
R12,3.9,6,0.03,0.05,15,52
R12,4.2,4,0.02,0.04,2,40
R12,4.4,5,0.00,0.01,8,24
R12,4.7,8,0.00,0.01,10,8
R12,4.9,30,0.00,0.08,18,10
R12,5.2,41,0.00,0.08,4,10
R12,5.4,22,0.00,0.07,5,63
R12,5.7,13,0.01,0.04,6,46
R12,6.0,4,0.02,0.02,8,52
R12,6.2,2,0.03,0.03,9,38
R12,6.5,4,0.03,0.03,1,41
R12,6.8,6,0.03,0.04,2,44
R12,7.0,4,0.03,0.04,15,31
R12,7.3,6,0.03,0.03,4,13
R12,7.5,7,0.03,0.04,3,7
R12,7.8,3,0.01,0.03,2,8
R12,8.1,5,0.02,0.03,5,5
R12,8.3,5,0.03,0.04,4,7
R12,8.6,2,0.02,0.03,7,60
R12,8.8,2,0.01,0.02,7,62
R12,9.1,3,0.00,0.01,1,52
R12,9.4,1,0.05,0.00,2,55
R12,9.6,4,0.69,0.02,6,37
R12,9.9,289,0.81,0.06,2,43
R12,10.2,412,0.12,0.06,3,39
R12,10.4,417,0.00,0.01,13,49
R12,10.7,420,0.00,0.01,1,51
R12,11.0,421,0.00,0.01,5,38
R12,11.2,422,0.00,0.00,2,28
R13,0.0,577,,,6,10
R13,0.3,577,0.00,0.00,3,10
R13,0.5,550,0.11,0.00,6,62
R13,0.8,323,0.74,0.00,2,62
R13,1.1,172,0.69,0.01,0,64
R13,1.3,166,0.17,0.21,7,61
R13,1.6,189,0.02,0.07,8,48
R13,1.8,170,0.03,0.18,8,32
R13,2.1,116,0.03,0.17,8,35
R13,2.4,70,0.01,0.16,6,37
R13,2.6,30,0.03,0.11,1,36
R13,2.9,17,0.04,0.06,2,38
R13,3.2,5,0.03,0.05,9,40
R13,3.4,6,0.03,0.03,9,43
R13,3.7,8,0.04,0.04,8,44
R13,4.0,5,0.03,0.05,6,47
R13,4.3,4,0.01,0.03,2,46
R13,4.5,5,0.00,0.01,6,33
R13,4.8,5,0.00,0.01,5,35
R13,5.0,2,0.00,0.01,5,19
R13,5.3,1,0.00,0.00,4,21
R13,5.6,1,0.01,0.00,1,22
R13,5.8,4,0.02,0.01,8,22
R13,6.1,5,0.03,0.02,8,25
R13,6.4,5,0.03,0.04,7,28
R13,6.6,4,0.03,0.03,5,29
R13,6.9,6,0.03,0.03,1,29
R13,7.2,5,0.02,0.04,1,31
R13,7.4,7,0.03,0.03,7,31
R13,7.7,5,0.02,0.04,4,29
R13,8.0,5,0.02,0.02,2,32
R13,8.2,5,0.03,0.03,9,33
R13,8.5,2,0.03,0.04,7,35
R13,8.8,2,0.02,0.02,5,36
R13,9.0,1,0.01,0.02,2,36
R13,9.3,2,0.00,0.00,1,38
R13,9.6,0,0.56,0.01,8,39
R13,9.8,236,0.88,0.14,8,42
R13,10.1,428,0.24,0.05,5,42
R13,10.4,435,0.00,0.06,4,44
R13,10.6,445,0.00,0.02,10,44
R13,10.9,447,0.00,0.01,8,46
R13,11.2,448,0.00,0.00,7,47
R14,0.0,577,,,5,39
R14,0.3,577,0.00,0.00,5,42
R14,0.6,570,0.17,0.00,4,46
R14,0.8,315,0.76,0.00,1,44
R14,1.1,110,0.67,0.05,8,45
R14,1.4,176,0.13,0.20,8,48
R14,1.6,197,0.02,0.04,7,51
R14,1.9,164,0.03,0.18,7,55
R14,2.2,109,0.03,0.16,3,55
R14,2.4,79,0.01,0.14,4,39
R14,2.7,36,0.03,0.12,4,42
R14,3.0,11,0.04,0.08,6,46
R14,3.2,3,0.03,0.04,6,30
R14,3.5,6,0.03,0.02,8,15
R14,3.7,8,0.04,0.04,7,18
R14,4.0,4,0.03,0.05,7,21
R14,4.3,5,0.01,0.02,1,19
R14,4.5,6,0.00,0.00,9,19
R14,4.8,17,0.00,0.03,4,21
R14,5.1,46,0.00,0.10,5,24
R14,5.3,27,0.00,0.08,4,25
R14,5.6,16,0.01,0.04,1,25
R14,5.9,6,0.02,0.03,8,27
R14,6.1,4,0.03,0.03,7,27
R14,6.4,4,0.03,0.02,8,12
R14,6.6,6,0.03,0.03,8,62
R14,6.9,7,0.03,0.05,6,64
R14,7.2,5,0.02,0.03,5,65
R14,7.4,7,0.03,0.04,4,68
R14,7.7,4,0.02,0.04,2,7
R14,8.0,6,0.02,0.03,3,10
R14,8.3,5,0.03,0.04,1,9
R14,8.5,2,0.03,0.04,9,10
R14,8.8,1,0.02,0.02,9,60
R14,9.0,3,0.01,0.02,7,61
R14,9.3,3,0.00,0.00,6,64
R14,9.6,1,0.56,0.01,5,67
R14,9.8,205,0.88,0.05,4,69
R14,10.1,413,0.24,0.04,5,7
R14,10.4,419,0.00,0.01,3,8
R14,10.7,420,0.00,0.01,0,7
R14,10.9,421,0.00,0.01,9,10
R14,11.2,422,0.00,0.00,6,12
R15,0.0,577,,,9,4
R15,0.3,577,0.00,0.00,8,6
R15,0.5,552,0.15,0.00,3,5
R15,0.8,326,0.73,0.00,8,59
R15,1.1,175,0.70,0.01,6,61
R15,1.3,168,0.15,0.22,4,64
R15,1.6,191,0.02,0.08,0,61
R15,1.9,155,0.03,0.18,1,46
R15,2.1,116,0.03,0.17,7,46
R15,2.4,80,0.01,0.16,8,26
R15,2.6,29,0.03,0.11,7,33
R15,2.9,16,0.04,0.06,8,16
R15,3.2,4,0.03,0.05,5,16
R15,3.4,4,0.03,0.03,1,16
R15,3.7,8,0.04,0.04,9,17
R15,4.0,7,0.03,0.05,9,20
R15,4.2,4,0.01,0.03,6,21
R15,4.5,5,0.00,0.00,6,4
R15,4.7,4,0.00,0.01,2,5
R15,5.0,3,0.00,0.01,1,6
R15,5.3,1,0.00,0.00,8,6
R15,5.5,1,0.01,0.00,4,6
R15,5.8,3,0.02,0.01,6,9
R15,6.1,5,0.03,0.02,5,12
R15,6.4,5,0.03,0.04,6,18
R15,6.6,4,0.03,0.03,8,3
R15,6.9,7,0.03,0.04,6,4
R15,7.1,5,0.02,0.04,12,4
R15,7.4,6,0.03,0.03,9,4
R15,7.7,5,0.02,0.04,9,7
R15,7.9,5,0.02,0.02,5,8
R15,8.2,5,0.03,0.03,4,10
R15,8.5,5,0.03,0.04,1,11
R15,8.7,2,0.02,0.02,4,63
R15,9.0,2,0.01,0.02,0,62
R15,9.3,2,0.00,0.01,9,64
R15,9.5,0,0.43,0.00,0,50
R15,9.8,233,0.89,0.12,7,51
R15,10.1,403,0.40,0.03,7,52
R15,10.3,438,0.00,0.06,5,53
R15,10.6,444,0.00,0.02,6,38
R15,10.8,447,0.00,0.01,3,38
R15,11.1,448,0.00,0.00,1,40
R16,0.0,577,,,1,6
R16,0.3,576,0.00,0.00,8,5
R16,0.5,553,0.14,0.00,8,8
R16,0.8,319,0.75,0.00,6,10
R16,1.1,173,0.66,0.03,6,13
R16,1.4,164,0.13,0.22,1,14
R16,1.6,189,0.02,0.06,2,17
R16,1.9,158,0.03,0.20,8,16
R16,2.2,95,0.03,0.17,7,18
R16,2.4,60,0.01,0.16,3,19
R16,2.7,31,0.03,0.09,2,3
R16,2.9,11,0.04,0.06,6,5
R16,3.2,4,0.03,0.05,8,59
R16,3.5,5,0.03,0.03,2,58
R16,3.7,8,0.04,0.04,2,61
R16,4.0,5,0.03,0.05,4,64
R16,4.3,4,0.01,0.03,1,66
R16,4.5,5,0.00,0.00,1,69
R16,4.8,4,0.00,0.01,6,54
R16,5.1,3,0.00,0.01,5,59
R16,5.3,1,0.00,0.00,5,44
R16,5.6,1,0.01,0.00,4,44
R16,5.9,3,0.02,0.01,1,46
R16,6.1,6,0.03,0.02,6,44
R16,6.4,3,0.03,0.04,2,44
R16,6.7,4,0.03,0.03,2,46
R16,6.9,6,0.03,0.04,8,46
R16,7.2,5,0.02,0.04,4,45
R16,7.5,6,0.03,0.03,2,47
R16,7.7,5,0.02,0.04,3,32
R16,8.0,5,0.02,0.02,3,15
R16,8.2,5,0.03,0.03,1,18
R16,8.5,2,0.03,0.04,0,20
R16,8.8,2,0.02,0.02,1,23
R16,9.0,1,0.01,0.02,7,23
R16,9.3,2,0.00,0.00,9,27
R16,9.6,0,0.54,0.01,6,28
R16,9.8,242,0.88,0.05,5,31
R16,10.1,447,0.26,0.04,4,32
R16,10.4,445,0.00,0.01,1,33
R16,10.6,448,0.00,0.01,8,32
R16,10.9,448,0.00,0.00,7,35
R16,11.2,449,0.00,0.00,6,38
R17,0.0,576,,,4,38
R17,0.3,576,0.00,0.00,4,22
R17,0.5,553,0.10,0.00,8,20
R17,0.8,321,0.73,0.00,9,23
R17,1.1,171,0.69,0.02,6,24
R17,1.3,172,0.16,0.22,2,23
R17,1.6,190,0.02,0.07,8,23
R17,1.9,150,0.03,0.19,6,24
R17,2.1,112,0.03,0.17,2,24
R17,2.4,53,0.01,0.16,8,23
R17,2.7,28,0.03,0.09,6,25
R17,2.9,9,0.04,0.06,4,26
R17,3.2,4,0.03,0.05,9,24
R17,3.5,5,0.03,0.03,6,24
R17,3.7,8,0.04,0.04,6,28
R17,4.0,4,0.03,0.05,5,12
R17,4.3,4,0.01,0.03,4,13
R17,4.5,5,0.00,0.00,3,15
R17,4.8,4,0.00,0.01,8,13
R17,5.1,2,0.00,0.01,5,14
R17,5.3,1,0.00,0.00,4,16
R17,5.6,1,0.01,0.00,9,14
R17,5.8,3,0.02,0.00,8,64
R17,6.1,6,0.03,0.02,6,65
R17,6.4,4,0.03,0.04,4,66
R17,6.6,4,0.03,0.03,2,69
R17,6.9,7,0.03,0.03,8,69
R17,7.2,5,0.02,0.04,9,4
R17,7.4,7,0.03,0.03,6,4
R17,7.7,5,0.02,0.04,6,55
R17,8.0,5,0.02,0.02,5,57
R17,8.2,6,0.03,0.03,3,59
R17,8.5,2,0.03,0.04,1,60
R17,8.8,2,0.02,0.02,1,64
R17,9.0,2,0.01,0.02,3,48
R17,9.3,3,0.00,0.00,2,50
R17,9.5,0,0.48,0.00,3,35
R17,9.8,254,0.90,0.06,8,35
R17,10.1,429,0.35,0.04,7,35
R17,10.3,445,0.00,0.01,5,37
R17,10.6,447,0.00,0.01,2,38
R17,10.9,448,0.00,0.00,4,22
R17,11.1,449,0.00,0.00,5,27
R18,0.0,576,,,4,65
R18,0.3,576,0.00,0.00,3,67
R18,0.6,558,0.17,0.00,2,3
R18,0.8,321,0.76,0.00,1,5
R18,1.1,171,0.66,0.04,9,6
R18,1.4,166,0.13,0.22,6,7
R18,1.6,190,0.02,0.08,9,59
R18,1.9,156,0.03,0.18,7,62
R18,2.1,105,0.03,0.17,5,63
R18,2.4,70,0.01,0.17,4,66
R18,2.7,25,0.03,0.11,3,67
R18,3.0,11,0.04,0.07,2,3
R18,3.2,5,0.03,0.04,1,5
R18,3.5,6,0.03,0.03,9,6
R18,3.8,7,0.04,0.04,10,10
R18,4.0,5,0.02,0.05,9,13
R18,4.3,4,0.01,0.02,6,14
R18,4.6,5,0.00,0.00,3,15
R18,4.8,4,0.00,0.01,3,18
R18,5.1,2,0.00,0.01,3,20
R18,5.4,1,0.00,0.00,3,24
R18,5.6,1,0.01,0.00,2,27
R18,5.9,5,0.02,0.01,1,29
R18,6.2,5,0.03,0.03,9,29
R18,6.4,3,0.03,0.04,4,29
R18,6.7,5,0.03,0.03,2,30
R18,7.0,5,0.03,0.04,3,33
R18,7.2,5,0.03,0.04,8,33
R18,7.5,7,0.03,0.03,4,32
R18,7.8,4,0.01,0.03,4,35
R18,8.1,5,0.02,0.02,2,36
R18,8.3,4,0.03,0.03,8,37
R18,8.6,2,0.02,0.03,7,38
R18,8.9,2,0.01,0.02,4,39
R18,9.1,1,0.00,0.02,1,39
R18,9.4,2,0.05,0.00,5,25
R18,9.6,3,0.73,0.03,3,28
R18,9.9,346,0.77,0.01,3,31
R18,10.2,449,0.09,0.03,2,33
R18,10.4,446,0.00,0.01,9,33
R18,10.7,448,0.00,0.00,5,33
R18,11.0,449,0.00,0.00,3,34
R19,0.0,576,,,4,41
R19,0.3,576,0.00,0.00,1,43
R19,0.5,569,0.14,0.00,8,43
R19,0.8,314,0.75,0.00,4,43
R19,1.1,105,0.69,0.04,9,41
R19,1.3,166,0.14,0.23,7,43
R19,1.6,188,0.02,0.06,3,43
R19,1.9,156,0.03,0.20,8,40
R19,2.1,93,0.03,0.17,5,40
R19,2.4,60,0.01,0.16,3,41
R19,2.7,20,0.03,0.08,8,40
R19,2.9,11,0.04,0.06,7,44
R19,3.2,3,0.03,0.05,8,27
R19,3.5,5,0.03,0.03,6,29
R19,3.7,8,0.04,0.04,7,12
R19,4.0,5,0.03,0.05,4,14
R19,4.3,4,0.01,0.03,4,17
R19,4.5,5,0.00,0.00,3,18
R19,4.8,5,0.00,0.01,9,17
R19,5.1,2,0.00,0.01,5,18
R19,5.3,1,0.00,0.00,0,16
R19,5.6,1,0.01,0.00,6,15
R19,5.9,3,0.02,0.01,4,16
R19,6.1,5,0.03,0.03,0,16
R19,6.4,4,0.03,0.04,9,17
R19,6.6,4,0.03,0.03,8,67
R19,6.9,7,0.03,0.04,8,4
R19,7.2,5,0.02,0.04,8,7
R19,7.4,6,0.03,0.03,5,8
R19,7.7,5,0.02,0.04,1,8
R19,8.0,5,0.02,0.02,9,7
R19,8.2,5,0.03,0.03,5,9
R19,8.5,4,0.03,0.04,6,11
R19,8.8,2,0.02,0.02,3,13
R19,9.1,2,0.00,0.02,1,14
R19,9.3,3,0.00,0.00,9,14
R19,9.6,0,0.57,0.01,8,17
R19,9.9,245,0.86,0.03,3,18
R19,10.1,440,0.23,0.03,1,17
R19,10.4,445,0.00,0.01,7,18
R19,10.7,448,0.00,0.01,7,20
R19,10.9,448,0.00,0.00,6,23
R19,11.2,449,0.00,0.00,5,25
R20,0.0,576,,,1,57
R20,0.3,576,0.00,0.00,7,56
R20,0.5,566,0.14,0.00,2,55
R20,0.8,326,0.74,0.00,9,55
R20,1.1,106,0.67,0.03,8,57
R20,1.3,164,0.13,0.23,4,57
R20,1.6,188,0.02,0.05,1,57
R20,1.9,159,0.03,0.20,1,60
R20,2.1,95,0.03,0.17,8,60
R20,2.4,60,0.01,0.16,6,62
R20,2.7,21,0.03,0.08,1,61
R20,2.9,12,0.04,0.06,9,62
R20,3.2,3,0.03,0.05,5,62
R20,3.5,5,0.03,0.03,5,45
R20,3.7,8,0.04,0.04,2,45
R20,4.0,6,0.03,0.05,8,45
R20,4.3,4,0.01,0.03,6,46
R20,4.5,5,0.00,0.00,5,48
R20,4.8,4,0.00,0.01,1,48
R20,5.1,2,0.00,0.01,0,50
R20,5.3,1,0.00,0.00,7,52
R20,5.6,1,0.01,0.00,7,53
R20,5.9,4,0.02,0.01,6,56
R20,6.1,5,0.03,0.03,1,55
R20,6.4,3,0.03,0.04,8,55
R20,6.7,5,0.03,0.03,5,56
R20,6.9,6,0.03,0.04,1,55
R20,7.2,5,0.03,0.04,9,55
R20,7.5,7,0.03,0.03,7,57
R20,7.7,5,0.02,0.04,3,56
R20,8.0,5,0.02,0.02,9,56
R20,8.3,5,0.03,0.03,7,57
R20,8.5,2,0.03,0.04,5,59
R20,8.8,2,0.02,0.02,2,59
R20,9.1,2,0.00,0.02,8,59
R20,9.3,2,0.02,0.00,9,61
R20,9.6,1,0.67,0.01,6,63
R20,9.9,334,0.82,0.03,6,66
R20,10.2,444,0.13,0.03,5,68
R20,10.4,446,0.00,0.01,1,67
R20,10.7,448,0.00,0.00,9,2
R20,11.0,448,0.00,0.00,6,3
R20,11.2,449,0.00,0.00,2,2
R21,0.0,576,,,5,27
R21,0.3,576,0.00,0.00,3,29
R21,0.5,567,0.17,0.00,1,30
R21,0.8,317,0.75,0.00,4,28
R21,1.1,107,0.67,0.05,4,30
R21,1.4,167,0.13,0.23,1,30
R21,1.6,190,0.02,0.06,8,31
R21,1.9,155,0.03,0.20,5,31
R21,2.2,103,0.03,0.17,3,33
R21,2.4,46,0.01,0.16,2,35
R21,2.7,24,0.03,0.08,11,36
R21,3.0,8,0.04,0.06,9,39
R21,3.2,3,0.03,0.05,6,39
R21,3.5,5,0.03,0.03,5,41
R21,3.8,8,0.04,0.04,4,43
R21,4.0,5,0.02,0.05,2,45
R21,4.3,5,0.01,0.03,1,47
R21,4.6,6,0.00,0.00,1,31
R21,4.8,4,0.00,0.01,7,30
R21,5.1,2,0.00,0.01,6,32
R21,5.4,1,0.00,0.00,5,35
R21,5.6,1,0.01,0.00,4,37
R21,5.9,3,0.02,0.01,2,39
R21,6.2,5,0.03,0.03,1,40
R21,6.4,3,0.03,0.04,6,39
R21,6.7,5,0.03,0.03,4,41
R21,7.0,6,0.03,0.04,4,43
R21,7.2,5,0.03,0.04,1,43
R21,7.5,7,0.03,0.03,5,41
R21,7.8,4,0.01,0.04,4,43
R21,8.0,5,0.02,0.02,2,44
R21,8.3,4,0.03,0.03,8,45
R21,8.6,2,0.03,0.04,6,45
R21,8.8,2,0.01,0.02,5,47
R21,9.1,1,0.00,0.02,4,32
R21,9.4,2,0.03,0.00,3,33
R21,9.6,2,0.68,0.02,2,34
R21,9.9,246,0.83,0.04,7,34
R21,10.2,440,0.15,0.04,6,35
R21,10.4,444,0.00,0.01,5,18
R21,10.7,447,0.00,0.01,7,4
R21,10.9,448,0.00,0.00,4,4
R21,11.2,449,0.00,0.00,3,7
R22,0.0,576,,,4,25
R22,0.3,576,0.00,0.00,1,24
R22,0.5,544,0.14,0.00,4,23
R22,0.8,321,0.75,0.00,3,24
R22,1.1,171,0.67,0.02,2,26
R22,1.3,91,0.13,0.18,0,28
R22,1.6,59,0.02,0.16,5,27
R22,1.9,18,0.03,0.09,5,30
R22,2.2,10,0.03,0.05,5,32
R22,2.4,4,0.01,0.04,1,33
R22,2.7,9,0.03,0.01,1,35
R22,3.0,7,0.04,0.05,1,39
R22,3.2,3,0.03,0.05,10,41
R22,3.5,6,0.03,0.03,6,41
R22,3.8,8,0.04,0.05,7,44
R22,4.0,4,0.02,0.05,4,45
R22,4.3,4,0.01,0.03,2,47
R22,4.6,5,0.00,0.00,9,47
R22,4.8,4,0.00,0.01,9,50
R22,5.1,2,0.00,0.01,7,53
R22,5.4,1,0.00,0.00,8,56
R22,5.6,1,0.01,0.00,8,59
R22,5.9,4,0.02,0.01,4,59
R22,6.2,5,0.03,0.03,2,61
R22,6.4,4,0.03,0.04,10,61
R22,6.7,5,0.03,0.03,8,62
R22,7.0,6,0.03,0.04,8,46
R22,7.2,5,0.03,0.04,3,45
R22,7.5,7,0.03,0.03,4,48
R22,7.8,4,0.01,0.04,10,48
R22,8.0,6,0.02,0.02,4,46
R22,8.3,4,0.03,0.03,3,48
R22,8.6,3,0.03,0.04,3,51
R22,8.8,2,0.01,0.02,1,52
R22,9.1,1,0.00,0.02,9,54
R22,9.4,2,0.05,0.00,4,53
R22,9.6,2,0.72,0.02,4,55
R22,9.9,337,0.80,0.03,10,54
R22,10.2,448,0.11,0.03,8,56
R22,10.4,446,0.00,0.01,4,56
R22,10.7,448,0.00,0.01,2,56
R22,11.0,449,0.00,0.00,7,56
R23,0.0,576,,,3,7
R23,0.3,576,0.00,0.00,3,57
R23,0.5,553,0.12,0.00,2,59
R23,0.8,397,0.73,0.00,2,61
R23,1.1,170,0.69,0.00,8,61
R23,1.3,100,0.16,0.16,8,65
R23,1.6,67,0.02,0.16,6,65
R23,1.9,22,0.03,0.11,4,66
R23,2.1,12,0.03,0.05,10,67
R23,2.4,3,0.01,0.04,9,69
R23,2.7,8,0.03,0.01,5,3
R23,2.9,9,0.04,0.05,4,4
R23,3.2,3,0.03,0.05,2,6
R23,3.5,6,0.03,0.03,7,4
R23,3.7,8,0.04,0.05,5,5
R23,4.0,5,0.03,0.05,4,8
R23,4.3,4,0.01,0.02,2,10
R23,4.5,5,0.00,0.00,9,9
R23,4.8,4,0.00,0.01,3,6
R23,5.1,2,0.00,0.01,2,10
R23,5.3,1,0.00,0.00,9,10
R23,5.6,1,0.01,0.00,4,8
R23,5.9,4,0.02,0.01,2,10
R23,6.2,5,0.03,0.03,1,12
R23,6.4,3,0.03,0.04,4,65
R23,6.7,4,0.03,0.03,3,67
R23,6.9,7,0.03,0.04,9,66
R23,7.2,5,0.02,0.04,8,68
R23,7.5,7,0.03,0.03,4,2
R23,7.7,4,0.01,0.03,2,4
R23,8.0,6,0.02,0.02,1,4
R23,8.3,4,0.03,0.03,6,4
R23,8.5,2,0.03,0.04,5,5
R23,8.8,2,0.02,0.02,2,7
R23,9.1,2,0.00,0.02,3,11
R23,9.4,2,0.03,0.00,1,11
R23,9.6,0,0.65,0.02,8,12
R23,9.9,246,0.83,0.03,5,12
R23,10.2,447,0.14,0.04,3,14
R23,10.4,446,0.00,0.01,2,16
R23,10.7,447,0.00,0.01,10,17
R23,11.0,448,0.00,0.00,6,15
R24,0.0,576,,,8,42
R24,0.3,576,0.00,0.00,5,43
R24,0.6,559,0.16,0.00,2,45
R24,0.8,323,0.75,0.00,9,45
R24,1.1,168,0.67,0.01,7,46
R24,1.4,92,0.13,0.18,5,46
R24,1.6,60,0.02,0.16,1,47
R24,1.9,19,0.03,0.10,9,48
R24,2.2,10,0.03,0.05,8,50
R24,2.4,3,0.01,0.04,3,49
R24,2.7,9,0.03,0.00,9,49
R24,3.0,7,0.04,0.05,7,49
R24,3.2,4,0.03,0.05,3,48
R24,3.5,5,0.03,0.03,2,51
R24,3.8,7,0.04,0.05,1,54
R24,4.0,5,0.02,0.05,0,55
R24,4.3,4,0.01,0.03,7,56
R24,4.6,5,0.00,0.00,3,55
R24,4.8,4,0.00,0.01,10,56
R24,5.1,2,0.00,0.01,9,58
R24,5.4,1,0.00,0.00,8,61
R24,5.6,1,0.01,0.00,6,61
R24,5.9,4,0.02,0.01,4,64
R24,6.2,6,0.03,0.03,1,65
R24,6.4,3,0.03,0.04,9,65
R24,6.7,6,0.03,0.03,10,2
R24,7.0,6,0.03,0.04,9,5
R24,7.2,5,0.03,0.04,9,55
R24,7.5,7,0.03,0.03,8,58
R24,7.8,4,0.01,0.04,8,61
R24,8.0,5,0.02,0.02,6,63
R24,8.3,5,0.03,0.03,6,66
R24,8.6,3,0.03,0.04,3,65
R24,8.8,2,0.02,0.02,10,65
R24,9.1,1,0.00,0.02,7,67
R24,9.4,2,0.04,0.00,8,3
R24,9.6,2,0.72,0.04,6,5
R24,9.9,333,0.78,0.00,2,5
R24,10.2,447,0.10,0.03,9,5
R24,10.4,446,0.00,0.01,7,6
R24,10.7,447,0.00,0.00,2,5
R24,11.0,448,0.00,0.00,1,7
R25,0.0,546,,,1,61
R25,0.3,546,0.00,0.00,9,62
R25,0.5,471,0.32,0.00,7,65
R25,0.8,243,0.69,0.00,3,65
R25,1.1,192,0.26,0.06,3,66
R25,1.4,159,0.00,0.17,1,67
R25,1.6,15,0.52,0.15,10,3
R25,1.9,335,0.79,0.10,9,6
R25,2.2,446,0.06,0.07,8,9
R25,2.4,456,0.00,0.04,5,8
R25,2.7,465,0.00,0.02,2,8
R25,3.0,468,0.00,0.01,9,9
R26,0.0,546,,,4,7
R26,0.3,545,0.00,0.00,3,9
R26,0.5,498,0.32,0.00,9,8
R26,0.8,244,0.69,0.00,9,11
R26,1.1,195,0.25,0.09,9,15
R26,1.4,163,0.00,0.16,8,18
R26,1.6,16,0.56,0.15,4,18
R26,1.9,330,0.80,0.11,5,4
R26,2.1,450,0.08,0.07,7,6
R26,2.4,459,0.00,0.04,3,7
R26,2.7,470,0.00,0.02,3,9
R26,2.9,472,0.00,0.01,9,8
R27,0.0,546,,,7,5
R27,0.3,546,,0.00,260,4
R27,0.6,489,0.32,0.00,3,7
R27,0.8,314,0.69,0.00,2,12
R27,1.1,195,0.24,0.10,3,15
R27,1.4,162,0.00,0.16,2,16
R27,1.6,15,0.54,0.15,8,17
R27,1.9,321,0.77,0.11,7,17
R27,2.1,447,0.08,0.07,8,3
R27,2.4,461,0.00,0.04,7,5
R27,2.7,468,0.00,0.02,5,7
R27,3.0,471,0.00,0.01,7,11
R28,0.0,546,,,10,3
R28,0.3,545,0.00,0.00,9,7
R28,0.5,484,0.25,0.00,11,57
R28,0.8,324,0.70,0.00,8,57
R28,1.1,159,0.48,0.04,5,58
R28,1.3,123,0.01,0.18,3,59
R28,1.6,69,0.00,0.16,1,60
R28,1.9,38,0.17,0.14,8,62
R28,2.1,4,0.33,0.09,7,64
R28,2.4,17,0.00,0.02,7,66
R28,2.7,35,0.00,0.02,5,3
R28,2.9,87,0.15,0.06,7,53
R28,3.2,2,0.29,0.14,6,55
R28,3.5,63,0.05,0.04,5,58
R28,3.7,52,0.00,0.12,4,61
R28,4.0,15,0.00,0.09,3,62
R28,4.3,7,0.00,0.02,2,65
R28,4.5,2,0.00,0.01,0,66
R28,4.8,1,0.00,0.00,10,3
R28,5.1,0,0.00,0.00,11,7
R28,5.3,0,0.00,0.00,1,10
R28,5.6,0,0.00,0.00,1,14
R28,5.9,0,0.00,0.00,6,15
R28,6.2,0,0.00,0.00,4,14
R28,6.4,0,0.00,0.00,1,15
R28,6.7,7,0.31,0.00,7,16
R28,7.0,194,0.97,0.06,10,19
R28,7.2,413,0.25,0.04,1,24
R28,7.5,413,0.00,0.02,9,25
R28,7.8,415,0.00,0.01,7,26
R28,8.0,416,0.00,0.00,5,28
R28,8.3,417,0.00,0.00,4,30
R29,0.0,546,,,3,28
R29,0.3,546,0.00,0.00,3,31
R29,0.6,487,0.31,0.00,2,33
R29,0.8,242,0.71,0.00,10,34
R29,1.1,161,0.45,0.07,8,36
R29,1.4,105,0.01,0.18,8,39
R29,1.6,73,0.00,0.16,3,38
R29,1.9,41,0.21,0.12,3,41
R29,2.2,9,0.30,0.09,3,44
R29,2.4,15,0.00,0.01,2,46
R29,2.7,35,0.00,0.02,1,49
R29,3.0,83,0.20,0.11,2,53
R29,3.2,1,0.27,0.14,1,56
R29,3.5,67,0.02,0.01,8,55
R29,3.8,38,0.00,0.14,7,58
R29,4.0,13,0.00,0.08,3,59
R29,4.3,4,0.00,0.02,4,61
R29,4.6,2,0.00,0.01,1,63
R29,4.9,1,0.00,0.00,1,65
R29,5.1,0,0.00,0.00,1,49
R29,5.4,0,0.00,0.00,9,50
R29,5.6,0,0.00,0.00,8,52
R29,5.9,0,0.00,0.00,3,51
R29,6.2,0,0.00,0.00,0,51
R29,6.4,0,0.00,0.00,8,53
R29,6.7,8,0.38,0.00,7,55
R29,7.0,190,0.96,0.06,3,54
R29,7.2,414,0.26,0.03,11,55
R29,7.5,413,0.00,0.02,1,39
R29,7.8,416,0.00,0.01,1,42
R29,8.0,417,0.00,0.00,9,43
R29,8.3,417,0.00,0.00,5,45
R30,0.0,546,,,7,39
R30,0.3,546,0.00,0.00,5,40
R30,0.5,495,0.26,0.00,5,26
R30,0.8,322,0.70,0.00,1,11
R30,1.1,164,0.49,0.06,2,16
R30,1.3,129,0.01,0.18,1,19
R30,1.6,75,0.00,0.16,6,18
R30,1.9,39,0.15,0.13,7,22
R30,2.1,4,0.35,0.09,6,25
R30,2.4,14,0.00,0.01,5,29
R30,2.7,30,0.00,0.02,6,12
R30,2.9,82,0.13,0.09,6,14
R30,3.2,8,0.30,0.14,3,15
R30,3.5,65,0.05,0.03,2,17
R30,3.7,51,0.00,0.13,2,20
R30,4.0,26,0.00,0.09,5,18
R30,4.3,6,0.00,0.03,6,21
R30,4.5,2,0.00,0.01,6,24
R30,4.8,1,0.00,0.00,4,26
R30,5.1,0,0.00,0.00,2,28
R30,5.3,0,0.00,0.00,2,31
R30,5.6,0,0.00,0.00,7,28
R30,5.9,0,0.00,0.00,7,32
R30,6.1,0,0.00,0.00,4,34
R30,6.4,0,0.00,0.00,5,36
R30,6.7,8,0.28,0.00,4,39
R30,7.0,197,0.97,0.05,2,42
R30,7.2,415,0.29,0.03,3,42
R30,7.5,414,0.00,0.02,7,44
R30,7.8,416,0.00,0.01,7,45
R30,8.0,417,0.00,0.00,7,29
R30,8.3,417,0.00,0.00,7,32
R31,0.0,546,,,7,41
R31,0.3,545,0.00,0.00,7,44
R31,0.6,475,0.34,0.00,5,46
R31,0.8,240,0.69,0.00,2,46
R31,1.1,204,0.25,0.08,2,49
R31,1.4,242,0.00,0.06,8,48
R31,1.6,2,0.55,0.15,8,53
R31,1.9,517,0.80,0.12,1,40
R31,2.1,550,0.07,0.07,0,41
R31,2.4,567,0.00,0.07,8,42
R31,2.7,578,0.00,0.02,4,42
R31,3.0,582,0.00,0.01,3,43
R32,0.0,547,,,9,36
R32,0.3,547,0.00,0.00,6,37
R32,0.5,478,0.33,0.00,6,40
R32,0.8,249,0.69,0.00,6,43
R32,1.1,207,0.24,0.09,6,46
R32,1.4,247,0.00,0.07,3,47
R32,1.6,9,0.55,0.14,7,46
R32,1.9,562,0.78,0.16,7,47
R32,2.2,521,0.05,0.16,6,49
R32,2.4,461,0.00,0.15,5,51
R32,2.7,431,0.00,0.15,5,55
R32,3.0,382,0.00,0.15,2,56
R33,0.0,546,,,2,58
R33,0.3,546,0.00,0.00,8,58
R33,0.5,471,0.31,0.00,7,60
R33,0.8,249,0.69,0.00,2,59
R33,1.1,203,0.31,0.07,7,47
R33,1.3,247,0.00,0.09,2,45
R33,1.6,12,0.46,0.13,9,46
R33,1.9,528,0.82,0.14,8,48
R33,2.1,570,0.13,0.05,8,31
R33,2.4,564,0.00,0.06,8,15
R33,2.6,574,0.00,0.02,4,14
R33,2.9,578,0.00,0.01,3,16
R34,0.0,547,,,3,5
R34,0.3,547,0.00,0.00,8,3
R34,0.5,493,0.28,0.00,6,5
R34,0.8,326,0.71,0.00,4,5
R34,1.1,166,0.44,0.09,3,9
R34,1.3,201,0.01,0.08,9,7
R34,1.6,196,0.00,0.11,7,10
R34,1.9,163,0.20,0.16,6,12
R34,2.1,14,0.34,0.15,9,64
R34,2.4,33,0.00,0.03,8,67
R34,2.7,66,0.00,0.06,8,3
R34,2.9,164,0.16,0.07,6,4
R34,3.2,134,0.29,0.16,3,5
R34,3.5,36,0.05,0.14,4,56
R34,3.7,35,0.00,0.03,2,57
R34,4.0,26,0.00,0.07,9,60
R34,4.3,13,0.00,0.05,7,59
R34,4.5,3,0.00,0.02,4,60
R34,4.8,1,0.00,0.00,7,45
R34,5.1,0,0.00,0.00,5,46
R34,5.3,0,0.00,0.00,5,50
R34,5.6,0,0.00,0.00,4,52
R34,5.9,0,0.00,0.00,1,55
R34,6.1,0,0.00,0.00,8,54
R34,6.4,0,0.00,0.00,7,55
R34,6.7,8,0.24,0.00,5,58
R34,6.9,192,0.97,0.04,4,60
R34,7.2,378,0.43,0.01,6,44
R34,7.4,414,0.00,0.03,4,27
R34,7.7,416,0.00,0.01,6,31
R34,8.0,417,0.00,0.00,3,32
R34,8.2,417,0.00,0.00,6,37
R35,0.0,546,,,2,65
R35,0.3,545,0.00,0.00,7,64
R35,0.5,508,0.26,0.00,6,66
R35,0.8,325,0.70,0.00,4,67
R35,1.1,169,0.46,0.09,3,3
R35,1.3,192,0.01,0.08,2,6
R35,1.6,193,0.00,0.11,1,8
R35,1.9,160,0.18,0.17,6,7
R35,2.1,22,0.33,0.14,5,8
R35,2.4,32,0.00,0.02,2,9
R35,2.7,3,0.00,0.07,3,60
R35,2.9,114,0.13,0.01,3,43
R35,3.2,150,0.30,0.16,8,42
R35,3.4,41,0.07,0.16,4,41
R35,3.7,35,0.00,0.03,1,42
R35,4.0,30,0.00,0.07,10,43
R35,4.2,10,0.00,0.05,9,47
R35,4.5,5,0.00,0.02,6,46
R35,4.8,1,0.00,0.01,2,46
R35,5.1,0,0.00,0.00,2,50
R35,5.3,0,0.00,0.00,2,52
R35,5.6,0,0.00,0.00,9,52
R35,5.9,0,0.00,0.00,7,54
R35,6.1,0,0.00,0.00,6,57
R35,6.4,0,0.00,0.00,4,58
R35,6.7,8,0.24,0.00,2,60
R35,6.9,192,0.96,0.04,3,63
R35,7.2,376,0.39,0.01,12,65
R35,7.5,414,0.00,0.02,5,64
R35,7.7,415,0.00,0.01,6,66
R35,8.0,417,0.00,0.00,6,3
R35,8.3,417,0.00,0.00,6,6
R36,0.0,546,,,1,62
R36,0.3,546,0.00,0.00,7,61
R36,0.5,479,0.29,0.00,4,62
R36,0.8,325,0.71,0.00,9,60
R36,1.1,172,0.45,0.05,8,62
R36,1.3,198,0.00,0.11,3,60
R36,1.6,195,0.00,0.08,3,44
R36,1.9,155,0.16,0.17,0,45
R36,2.1,5,0.36,0.14,1,29
R36,2.4,28,0.00,0.01,11,32
R36,2.6,58,0.00,0.06,9,33
R36,2.9,156,0.11,0.05,8,16
R36,3.2,126,0.30,0.16,9,20
R36,3.4,40,0.08,0.13,6,20
R36,3.7,30,0.00,0.03,1,20
R36,4.0,26,0.00,0.06,9,20
R36,4.2,11,0.00,0.05,1,4
R36,4.5,4,0.00,0.02,1,9
R36,4.8,1,0.00,0.00,8,9
R36,5.0,0,0.00,0.00,7,12
R36,5.3,0,0.00,0.00,8,15
R36,5.6,0,0.00,0.00,3,14
R36,5.8,0,0.00,0.00,1,16
R36,6.1,0,0.00,0.00,10,17
R36,6.4,0,0.00,0.00,8,19
R36,6.6,11,0.16,0.00,4,21
R36,6.9,191,0.94,0.04,3,20
R36,7.2,368,0.44,0.00,0,21
R36,7.4,413,0.00,0.03,7,23
R36,7.7,415,0.00,0.01,2,10
R36,8.0,416,0.00,0.00,8,10
R36,8.2,417,0.00,0.00,7,11
```
