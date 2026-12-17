# Hand scenarios

Every scenario file in this folder: what the hand does, what it tests, and the literature behind its values, or the reason there is none. The model itself (minimum-jerk units, regions, phases) is described in the package README; the literature is listed at the end.

The plots (`plots/`) show seeds 1 and 2: the path from above and from the side, with the robot base and the Follow box at hand level: the gripper box lowered by the 10 cm offset, with the offset pointing straight up. That holds while the hand has not turned (HOLD: at the moment Follow starts; FULL: at every moment); see N4 and S2. For the wide region the plots also show its reach limit (the gripper goal within 0.77 m of the shoulder point), which cuts off corners of the wide box. Only N1–N4, P1, S1 and S2 draw their reach targets from the transfer region (filled in their plots); every other scenario reaches to fixed points written in its file (marked ×), several of them outside the transfer region, which is then only outlined for orientation. The rest region is where every withdraw ends; only N1–N4, P1, S1 and S2 also start there, the others start at a fixed point. Below: the hand speed with the phase changes, and the turn from the rest orientation when the hand turns. The numbers are over seeds 0–19. Regenerate both from the repository root:

```bash
PYTHONPATH=ros2_ws/src/fer_hand_sim python3 campaign/scenario_plots.py
```

Values are labelled in the scenario files as *literature*, *data* or *swept* (a range tested because no data exists). Classes: **N** human-like, **P** perturbed (documented human behaviour that makes tracking hard), **S** stress (not physical); never pooled.

## Overview

| Scenario | Class | What the hand does | Duration s | Peak speed m/s (reach, withdraw) | Campaign lists |
|---|---|---|---|---|---|
| [N1_reach_present](#n1_reach_present) | N | The receiver waits 0.2–0.4 s, reaches from the rest region near the body to a random transfer point … | 9.8–10.6 | 0.56–1.10; 0.63–1.29 | `all`, `faults`, `gain`, `tf_freeze`, `tf_freeze_settle` |
| [N2_present_drift](#n2_present_drift) | N | As N1, but while presenting (10 s) the hand drifts slowly, 1–3 cm/s, within 5 cm | 11.7–12.6 | 0.56–1.10; 0.77–1.45 | `all`, `faults`, `lost` |
| [N3_speed_levels](#n3_speed_levels) | N | As N1 at one of three reach durations per seed: 1.4, 0.9 or 0.5 s (peak about 0.5, 0.8, 1.4 m/s for a 0.39 … | 7.5–8.6 | 0.54–1.75; 0.72–1.14 | `all` |
| [N4_present_turn](#n4_present_turn) | N | Position as N2; the hand also turns: during the reach (forearm ±34°, wrist flexion ±11°, about the … | 9.4–10.5 | 0.57–1.10; 0.68–1.56 | `all` (orientation_mode:=full) |
| [P1_target_change](#p1_target_change) | P | During the reach (10–300 ms after its start) the target moves 5–20 cm in a random horizontal direction; a … | 9.9–10.5 | 0.58–1.14; 0.70–1.41 | `all` |
| [S1_jump](#s1_jump) | S | Reach and present, then the hand jumps 10 cm in a random horizontal direction in one step, presents again, … | 9.0 | 0.74–1.06; 0.81–1.29 | `all` |
| [S2_turn_jump](#s2_turn_jump) | S | Reach and present, then the hand orientation steps 30° about the vertical, presents, steps 30° about the … | 11.0 | 0.74–1.06; 0.83–1.15 | `all`, `all` (orientation_mode:=full) |
| [R1_early_peak](#r1_early_peak) | N | A slow reach (1.4 s) to (0.45, 0.05, 0.31) whose speed peaks early, at 38 % of the reach | 5.5 | 0.56; 0.88–1.02 | – |
| [R2_long_reach](#r2_long_reach) | N | A long reach of 0.54 m from a farther rest point (0.92, −0.10, 0.15) in 1.2 s | 5.3 | 0.85; 0.94–1.07 | – |
| [R3_corrected_reach](#r3_corrected_reach) | N | A reach that lands off target (end-point scatter 0.05 s × peak speed, about 4 cm) and is corrected by a … | 5.1 | 0.62–0.83; 0.85–1.01 | – |
| [R5_slow_reach](#r5_slow_reach) | N | A slow, careful reach of 2.0 s (peak about 0.35 m/s) | 6.1 | 0.35; 0.82–0.96 | `all`, `lost`, `tf_freeze` |
| [R6_hesitation](#r6_hesitation) | N | The hand stops halfway (0.58, 0, 0.25) for 0.4 s, then continues to (0.45, 0, 0.31) | 5.7 | 0.76; 0.86–1.00 | – |
| [R7_lateral_reach](#r7_lateral_reach) | N | A sideways reach: the hand starts at the side (0.45, −0.40, 0.25), outside the Follow box, and enters it … | 5.1 | 0.95; 0.90–1.06 | `all`, `faults`, `gain` |
| [R8_fast_reach](#r8_fast_reach) | N | A fast reach, 0.39 m in 0.5 s (peak about 1.44 m/s) | 4.6 | 1.44; 0.86–1.00 | `all`, `tf_freeze` |
| [E1_stop_early](#e1_stop_early) | N | The reach ends 10 cm short of the usual transfer point: at 0.55 m instead of about 0.45 m from the base; … | 5.0 | 0.62; 0.66–0.79 | `all` |
| [L1_shift](#l1_shift) | N | The hand presents for 3 s, then slides 20 cm sideways in 0.7 s, stops, presents 3 s again | 8.8 | 0.75; 0.90–1.06 | `all`, `faults`, `gain`, `tf_freeze`, `tf_freeze_settle` |
| [W1_abort](#w1_abort) | N | The hand starts to come (0.9 s towards (0.50, 0, 0.30)), pauses 0.15 s and goes back without presenting: … | 2.1 | 0.70; 0.75–0.88 | `all` |
| [W2_pull_back](#w2_pull_back) | N | The hand comes in, hesitates 0.4 s, pulls back 13 cm (still inside the workspace), holds 0.4 s, comes back … | 7.3 | 0.72; 0.86–1.00 | `all` |
| [C1_cross_lr](#c1_cross_lr) | N | The hand comes to (0.45, −0.25), hesitates 0.4 s, crosses to (0.45, +0.25) in 1.0 s (from the person's … | 5.5 | 0.94; 0.99–1.23 | `all`, `crossings`, `tf_freeze` |
| [C2_cross_rl](#c2_cross_rl) | N | As C1 in the other direction (y +0.25 to −0.25), with a 1.0 s presentation before the crossing | 6.1 | 0.94; 0.97–1.25 | – |
| [C3_pass_through](#c3_pass_through) | N | The hand comes in at y −0.25, then crosses and keeps going out of the box to y 0.48 without stopping, then … | 3.8 | 1.14; 1.28–1.62 | – |
| [C4_reversal](#c4_reversal) | N | The hand starts to cross, turns back halfway without a pause and presents on the side it came from | 5.8 | 1.16; 0.92–1.17 | – |
| [C5_curved_cross](#c5_curved_cross) | N | As C1, but a second movement 12 cm towards the robot is superposed during the crossing, so the path bends … | 5.6 | 0.88; 1.18–1.40 | `all`, `crossings` |
| [C6_cross_far](#c6_cross_far) | N | A crossing far from the robot, at x 0.58 | 6.1 | 0.94; 0.75–1.03 | – |
| [C7_cross_near](#c7_cross_near) | N | A crossing near the robot, at x 0.34, ±0.22 m | 6.1 | 1.00; 1.19–1.40 | – |
| [C8_cross_fast](#c8_cross_fast) | N | As C1 with a 0.6 s crossing (peak about 1.56 m/s) | 5.7 | 1.56; 0.99–1.23 | – |
| [C9_side_then_curve](#c9_side_then_curve) | N | The hand goes to one side (y −0.25); after only 0.2 s, while the robot is still on its way there, it … | 5.3 | 0.92; 1.13–1.34 | `all`, `crossings`, `faults`, `gain` |
| [H1_high](#h1_high) | N | A high hand (gripper goal z 0.56 m, above the default box top 0.50) | 5.2 | 0.84; 1.10–1.24 | – |
| [H2_wide](#h2_wide) | N | A hand far to the side (y 0.33, beyond the default ±0.30) | 5.2 | 0.82; 1.01–1.30 | `all` (workspace:=wide), `crossings` (workspace:=wide) |
| [H3_far_low](#h3_far_low) | N | A far and low hand (gripper goal x 0.64, beyond the default 0.60; hand z 0.16) | 5.2 | 0.44; 0.49–0.80 | – |
| [H4_high_cross](#h4_high_cross) | N | A crossing at height (gripper goal z 0.54, y ±0.28) inside the wide workspace | 6.3 | 0.95; 1.22–1.44 | – |

## N: human-like handovers (class N)

### N1_reach_present

![N1_reach_present](plots/N1_reach_present.png)

**What the hand does.** The receiver waits 0.2–0.4 s, reaches from the rest region near the body to a random transfer point (0.8–1.4 s, with end-point scatter and a small corrective sub-movement), holds the hand still for 8 s, then withdraws.

**What it tests.** The baseline handover: arrival time, release time, the success detector on a still hand.

**Numbers** (seeds 0–19): duration 9.8–10.6 s; path 0.67–0.95 m; peak speed 0.56–1.10 m/s before the withdraw, 0.63–1.29 m/s in it. Phases of seed 1 (s): reach 0.39, present 1.44, withdraw 9.44, end 10.22.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all`, `faults`, `gain`, `tf_freeze`, `tf_freeze_settle`.

**Literature, or why there is none:**

- Onset 0.2–0.4 s after the start: swept. Consistent with a receiver reaction of about 0.4 s (Nemlekar et al. 2018: 0.43 ± 0.19 s; Simmering et al. 2019) and with receivers who start early, during the giver's transport (Kopnarski et al. 2023).
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Reach duration 0.8–1.4 s: swept (no receiver distribution exists, Kopnarski et al. 2023). The resulting peak speed is inside measured receiver reaches, 0.32–0.95 m/s at four instructed speeds (Döhring et al. 2020), and the 0.1–1 m/s that handover studies tested (Kupcsik et al. 2018).
- Speed peak at 40–50 % of the reach: slower movements peak before the middle (Nagasaki 1989; no recent number found, so this stays the source).
- End-point scatter proportional to the peak speed: signal-dependent noise (Harris & Wolpert 1998; recent: Takeda et al. 2019); the factor 0.01 s is swept.
- Corrective sub-movement starting 0.25 s before the main one ends (Lee et al. 1997, table 1); handover reaches decompose into such sub-movements (Lockwood et al. 2022).
- Transfer region 0.38–0.52 m forward, ±0.15 m sideways, 0.28–0.34 m high: an engineering choice inside the Follow box. Real receivers extend the hand about 0.55 m forward (Kato et al. 2019); the model's rest-to-transfer distance (0.35–0.45 m) is shorter. The older sources for the region (Basili et al. 2009; Parastegari et al. 2017) could not be verified.
- Presenting until the release: the transfer phase of the handover phase structure (Strabala et al. 2013; Kopnarski et al. 2023). The hold time is a test choice (long enough for the release detector), not a human value.
- Withdraw 0.6–1.0 s: swept, no handover data; it brackets the return phase of a human handshake, 0.75 ± 0.12 s (Cabibihan et al. 2022): an analogy only.

### N2_present_drift

![N2_present_drift](plots/N2_present_drift.png)

**What the hand does.** As N1, but while presenting (10 s) the hand drifts slowly, 1–3 cm/s, within 5 cm.

**What it tests.** The core case of the proposal: a displaced and drifting hand; tracking error during the transfer; a drift must not be taken for a withdraw.

**Numbers** (seeds 0–19): duration 11.7–12.6 s; path 0.87–1.22 m; peak speed 0.56–1.10 m/s before the withdraw, 0.77–1.45 m/s in it. Phases of seed 1 (s): reach 0.39, present 1.44, withdraw 11.44, end 12.14.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all`, `faults`, `lost`.

**Literature, or why there is none:**

- Onset 0.2–0.4 s after the start: swept. Consistent with a receiver reaction of about 0.4 s (Nemlekar et al. 2018: 0.43 ± 0.19 s; Simmering et al. 2019) and with receivers who start early, during the giver's transport (Kopnarski et al. 2023).
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Reach duration 0.8–1.4 s: swept (no receiver distribution exists, Kopnarski et al. 2023). The resulting peak speed is inside measured receiver reaches, 0.32–0.95 m/s at four instructed speeds (Döhring et al. 2020), and the 0.1–1 m/s that handover studies tested (Kupcsik et al. 2018).
- Speed peak at 40–50 % of the reach: slower movements peak before the middle (Nagasaki 1989; no recent number found, so this stays the source).
- End-point scatter proportional to the peak speed: signal-dependent noise (Harris & Wolpert 1998; recent: Takeda et al. 2019); the factor 0.01 s is swept.
- Corrective sub-movement starting 0.25 s before the main one ends (Lee et al. 1997, table 1); handover reaches decompose into such sub-movements (Lockwood et al. 2022).
- Drift 1–3 cm/s: a design requirement (a displaced and drifting hand), swept. No study of hand drift while presenting was found (Basili et al. 2009, "hand still moving at transfer", could not be verified).
- Withdraw 0.6–1.0 s: swept, no handover data; it brackets the return phase of a human handshake, 0.75 ± 0.12 s (Cabibihan et al. 2022): an analogy only.

### N3_speed_levels

![N3_speed_levels](plots/N3_speed_levels.png)

**What the hand does.** As N1 at one of three reach durations per seed: 1.4, 0.9 or 0.5 s (peak about 0.5, 0.8, 1.4 m/s for a 0.39 m reach).

**What it tests.** Where the variants separate; results per speed level, never pooled.

**Numbers** (seeds 0–19): duration 7.5–8.6 s; path 0.67–0.95 m; peak speed 0.54–1.75 m/s before the withdraw, 0.72–1.14 m/s in it. Phases of seed 1 (s): reach 0.39, present 1.79, withdraw 7.79, end 8.59.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all`.

**Literature, or why there is none:**

- Onset 0.2–0.4 s after the start: swept. Consistent with a receiver reaction of about 0.4 s (Nemlekar et al. 2018: 0.43 ± 0.19 s; Simmering et al. 2019) and with receivers who start early, during the giver's transport (Kopnarski et al. 2023).
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Slow and medium levels: inside measured receiver reaches (Döhring et al. 2020; Kupcsik et al. 2018: 0.1–1 m/s). The fast level (0.5 s) is above handover data on purpose: a speed-limit level, not typical behaviour.
- Speed peak at 40–50 % of the reach: slower movements peak before the middle (Nagasaki 1989; no recent number found, so this stays the source).
- End-point scatter proportional to the peak speed: signal-dependent noise (Harris & Wolpert 1998; recent: Takeda et al. 2019); the factor 0.01 s is swept.
- Corrective sub-movement starting 0.25 s before the main one ends (Lee et al. 1997, table 1); handover reaches decompose into such sub-movements (Lockwood et al. 2022).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### N4_present_turn

![N4_present_turn](plots/N4_present_turn.png)

**What the hand does.** Position as N2; the hand also turns: during the reach (forearm ±34°, wrist flexion ±11°, about the vertical ±17°), slowly while presenting, then a deliberate forearm turn of 29° or 46° in 0.6–1.0 s; on the withdraw it turns back to rest at ≤ 2.5 rad/s. Every draw stays within forearm ±50°, wrist ±40°, vertical ±30° (redrawn otherwise).

**What it tests.** Orientation following: Follow HOLD against FULL; the turn overshoot after a deliberate turn.

**Numbers** (seeds 0–19): duration 9.4–10.5 s; path 0.86–1.16 m; peak speed 0.57–1.10 m/s before the withdraw, 0.68–1.56 m/s in it; turn up to 20–56°, turning speed up to 0.94–2.50 rad/s. Phases of seed 1 (s): reach 0.39, present 1.44, turn 4.43, present 5.27, withdraw 9.27, end 10.21.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all` (orientation_mode:=full).

**Literature, or why there is none:**

- Onset 0.2–0.4 s after the start: swept. Consistent with a receiver reaction of about 0.4 s (Nemlekar et al. 2018: 0.43 ± 0.19 s; Simmering et al. 2019) and with receivers who start early, during the giver's transport (Kopnarski et al. 2023).
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Reach duration 0.8–1.4 s: swept (no receiver distribution exists, Kopnarski et al. 2023). The resulting peak speed is inside measured receiver reaches, 0.32–0.95 m/s at four instructed speeds (Döhring et al. 2020), and the 0.1–1 m/s that handover studies tested (Kupcsik et al. 2018).
- Speed peak at 40–50 % of the reach: slower movements peak before the middle (Nagasaki 1989; no recent number found, so this stays the source).
- End-point scatter proportional to the peak speed: signal-dependent noise (Harris & Wolpert 1998; recent: Takeda et al. 2019); the factor 0.01 s is swept.
- Corrective sub-movement starting 0.25 s before the main one ends (Lee et al. 1997, table 1); handover reaches decompose into such sub-movements (Lockwood et al. 2022).
- Turning during the reach, coupled to it: Desmurget et al. 1996; reach-to-grasp shows bell-shaped angular velocity (Zruya & Nisky 2022; Rouse & Schieber 2015).
- Turns about one fixed axis (rotation-vector units): people rotate the hand along the shortest arc (Zruya & Nisky 2022).
- Bounds: forearm ±50° and wrist ±40° are inside everyday ranges (Gates et al. 2015; Herneth et al. 2024); the vertical ±30° is an engineering choice (no functional-range source).
- Turning speed ≤ 3.5 rad/s and turn-back ≤ 2.5 rad/s: everyday forearm peaks are about 3.2 rad/s (Herneth et al. 2024).
- Amounts of the turns (29°/46°, the drift): swept. The minimum-jerk shape for rotations is an approximation: wrist rotations are less smooth than reaches (Salmond et al. 2017).
- Withdraw 0.6–1.0 s: swept, no handover data; it brackets the return phase of a human handshake, 0.75 ± 0.12 s (Cabibihan et al. 2022): an analogy only.

**Note.** The total turn (all three axes together) reaches 20–56° over 20 seeds. The campaign list `all.txt` runs N4 under FULL, where the 10 cm offset turns with the hand: the gripper goal then lies up to about 8 cm (10 cm × sin 56°) to the side of the Follow box drawn at hand level.

## P: perturbed reach (class P)

### P1_target_change

![P1_target_change](plots/P1_target_change.png)

**What the hand does.** During the reach (10–300 ms after its start) the target moves 5–20 cm in a random horizontal direction; a second reach unit is added on top of the running one (double step), then the hand presents 8 s and withdraws.

**What it tests.** The worst case for the meeting point: switch time and tracking error after a target change.

**Numbers** (seeds 0–19): duration 9.9–10.5 s; path 0.65–1.09 m; peak speed 0.58–1.14 m/s before the withdraw, 0.70–1.41 m/s in it. Phases of seed 1 (s): reach 0.23, target_change 0.48, present 1.29, withdraw 9.29, end 10.21.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all`.

**Literature, or why there is none:**

- Onset 0.2–0.4 s after the start: swept. Consistent with a receiver reaction of about 0.4 s (Nemlekar et al. 2018: 0.43 ± 0.19 s; Simmering et al. 2019) and with receivers who start early, during the giver's transport (Kopnarski et al. 2023).
- Speed peak at 40–50 % of the reach: slower movements peak before the middle (Nagasaki 1989; no recent number found, so this stays the source).
- Target change by superposition of a second unit: Flash & Henis 1991; Henis & Flash 1995 (double-step intervals 10–300 ms). Recent: online corrections to a moved target start about 100 ms after the jump and are not a separate class of movement (Chomienne et al. 2021; Mekhaiel et al. 2026).
- Size of the change 5–20 cm and its duration 0.5–0.9 s: swept.
- Withdraw 0.6–1.0 s: swept, no handover data; it brackets the return phase of a human handshake, 0.75 ± 0.12 s (Cabibihan et al. 2022): an analogy only.

**Note.** No end-point scatter, to isolate the change. The overlapping units can make it the fastest N/P reach; report it as a worst case.

## S: stress inputs, not physical (class S)

### S1_jump

![S1_jump](plots/S1_jump.png)

**What the hand does.** Reach and present, then the hand jumps 10 cm in a random horizontal direction in one step, presents again, withdraws.

**What it tests.** Reaction to a target step, the limits of Follow (the jump test).

**Numbers** (seeds 0–19): duration 9.0 s; path 0.83–1.16 m; peak speed 0.74–1.06 m/s before the withdraw, 0.81–1.29 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.20, jump 4.20, present 4.20, withdraw 8.20, end 9.00.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all`.

**Literature, or why there is none:**

- Not physical, so no literature by design: stress tests that look for failure limits, justified by scenario-based falsification testing (Riedmaier et al. 2020; Corso et al. 2021), not by human data. Results are reported separately from classes N and P.

**Note.** The step is not physical; it has no speed of its own in the plot.

### S2_turn_jump

![S2_turn_jump](plots/S2_turn_jump.png)

**What the hand does.** Reach and present, then the hand orientation steps 30° about the vertical, presents, steps 30° about the forearm axis, presents, withdraws.

**What it tests.** The orientation counterpart of S1: Follow FULL's reaction to a 30° step, the turn limits.

**Numbers** (seeds 0–19): duration 11.0 s; path 0.73–0.99 m; peak speed 0.74–1.06 m/s before the withdraw, 0.83–1.15 m/s in it; turn up to 42°, turning speed up to 1.71 rad/s. Phases of seed 1 (s): reach 0.30, present 1.20, jump 4.20, present 4.20, jump 7.20, present 7.20, withdraw 10.20, end 11.00.

**Region:** `default`: reach target drawn from the transfer region; start in the rest region; withdraw to the rest region. **Campaign lists:** `all`, `all` (orientation_mode:=full).

**Literature, or why there is none:**

- Not physical, so no literature by design: stress tests that look for failure limits, justified by scenario-based falsification testing (Riedmaier et al. 2020; Corso et al. 2021), not by human data. Results are reported separately from classes N and P.

**Note.** Under FULL the offset turns with the hand: the step about the vertical leaves it pointing up, the step about the forearm moves the gripper goal 5 cm sideways and 1.3 cm down from the box drawn. The campaign list `all.txt` runs S2 twice: under HOLD (the default), where an orientation step moves neither the gripper goal nor the TCP orientation, so the run checks that the robot ignores the step; and with `orientation_mode:=full`, the reaction S2 is meant for.

## R: reach shapes

### R1_early_peak

![R1_early_peak](plots/R1_early_peak.png)

**What the hand does.** A slow reach (1.4 s) to (0.45, 0.05, 0.31) whose speed peaks early, at 38 % of the reach.

**What it tests.** Robustness of anything that assumes a symmetric speed profile (the reach-end prediction of the optional look-ahead options).

**Numbers** (seeds 0–19): duration 5.5 s; path 0.76–0.82 m; peak speed 0.56 m/s before the withdraw, 0.88–1.02 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.70, withdraw 4.70, end 5.50.

**Region:** `default`: reach targets fixed: (0.45, 0.05, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Speed peak at 40–50 % of the reach: slower movements peak before the middle (Nagasaki 1989; no recent number found, so this stays the source).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

**Note.** The 38 % is chosen below N1's range to exaggerate the skew.

### R2_long_reach

![R2_long_reach](plots/R2_long_reach.png)

**What the hand does.** A long reach of 0.54 m from a farther rest point (0.92, −0.10, 0.15) in 1.2 s.

**What it tests.** A prediction that starts far away; the robot waits outside the box longer.

**Numbers** (seeds 0–19): duration 5.3 s; path 0.94–0.99 m; peak speed 0.85 m/s before the withdraw, 0.94–1.07 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.50, withdraw 4.50, end 5.30.

**Region:** `default`: reach targets fixed: (0.42, 0.02, 0.31); start fixed at (0.92, -0.10, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Reach length 0.54 m: receivers extend the hand 54.5 cm forward (Kato et al. 2019).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### R3_corrected_reach

![R3_corrected_reach](plots/R3_corrected_reach.png)

**What the hand does.** A reach that lands off target (end-point scatter 0.05 s × peak speed, about 4 cm) and is corrected by a second sub-movement.

**What it tests.** The goal must follow the correction without overshooting.

**Numbers** (seeds 0–19): duration 5.1 s; path 0.76–0.94 m; peak speed 0.62–0.83 m/s before the withdraw, 0.85–1.01 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, withdraw 4.30, end 5.10.

**Region:** `default`: reach targets fixed: (0.45, 0.00, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- End-point scatter proportional to the peak speed: signal-dependent noise (Harris & Wolpert 1998; recent: Takeda et al. 2019); the factor 0.01 s is swept.
- Corrective sub-movement starting 0.25 s before the main one ends (Lee et al. 1997, table 1); handover reaches decompose into such sub-movements (Lockwood et al. 2022).

**Note.** The scatter factor is five times N1's, so that the correction is large enough to see.

### R5_slow_reach

![R5_slow_reach](plots/R5_slow_reach.png)

**What the hand does.** A slow, careful reach of 2.0 s (peak about 0.35 m/s).

**What it tests.** The look-ahead must not run ahead of a slow hand; arrival with a slow hand.

**Numbers** (seeds 0–19): duration 6.1 s; path 0.71–0.77 m; peak speed 0.35 m/s before the withdraw, 0.82–0.96 m/s in it. Phases of seed 1 (s): reach 0.30, present 2.30, withdraw 5.30, end 6.10.

**Region:** `default`: reach targets fixed: (0.47, 0.03, 0.30); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`, `lost`, `tf_freeze`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Peak about 0.35 m/s: at the slow end of measured receiver reaches (Döhring et al. 2020: 0.32 m/s at the slowest instruction; Kupcsik et al. 2018: from 0.1 m/s).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### R6_hesitation

![R6_hesitation](plots/R6_hesitation.png)

**What the hand does.** The hand stops halfway (0.58, 0, 0.25) for 0.4 s, then continues to (0.45, 0, 0.31).

**What it tests.** Stop and go: the target must stop at the pause and pick up the second reach.

**Numbers** (seeds 0–19): duration 5.7 s; path 0.75–0.81 m; peak speed 0.76 m/s before the withdraw, 0.86–1.00 m/s in it. Phases of seed 1 (s): reach 0.30, present 0.90, reach 1.30, present 1.90, withdraw 4.90, end 5.70.

**Region:** `default`: reach targets fixed: (0.58, 0.00, 0.25), (0.45, 0.00, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Hesitation 0.4 s: hesitations are short stop-and-go or retract profiles within a movement (Moon et al. 2011, 2013; recorded in a shared-resource reach, not a handover). Corrections overlap without a standstill (Lee et al. 1997). The 0.4 s is swept: long enough to see, shorter than a presentation.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### R7_lateral_reach

![R7_lateral_reach](plots/R7_lateral_reach.png)

**What the hand does.** A sideways reach: the hand starts at the side (0.45, −0.40, 0.25), outside the Follow box, and enters it along y.

**What it tests.** Direction independence of the target rules and the workspace hold; this scenario found the sideways overshoot (fixed by the ahead band).

**Numbers** (seeds 0–19): duration 5.1 s; path 0.89–0.96 m; peak speed 0.95 m/s before the withdraw, 0.90–1.06 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, withdraw 4.30, end 5.10.

**Region:** `default`: reach targets fixed: (0.45, 0.10, 0.31); start fixed at (0.45, -0.40, 0.25); withdraw to the rest region. **Campaign lists:** `all`, `faults`, `gain`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- No study gives the share of sideways receiver approaches. Reason: a person standing to the side of the robot reaches along y; approach directions in handovers vary (Chan et al. 2021: objects placed left, right and behind the giver).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### R8_fast_reach

![R8_fast_reach](plots/R8_fast_reach.png)

**What the hand does.** A fast reach, 0.39 m in 0.5 s (peak about 1.44 m/s).

**What it tests.** A stress level for the approach, as N3's fast level.

**Numbers** (seeds 0–19): duration 4.6 s; path 0.75–0.81 m; peak speed 1.44 m/s before the withdraw, 0.86–1.00 m/s in it. Phases of seed 1 (s): reach 0.30, present 0.80, withdraw 3.80, end 4.60.

**Region:** `default`: reach targets fixed: (0.45, 0.00, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`, `tf_freeze`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Above handover data on purpose (Kupcsik et al. 2018: up to 1 m/s; Döhring et al. 2020: up to 0.95 m/s): a speed-limit level.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

## E: a reach that ends early

### E1_stop_early

![E1_stop_early](plots/E1_stop_early.png)

**What the hand does.** The reach ends 10 cm short of the usual transfer point: at 0.55 m instead of about 0.45 m from the base; the hand presents 3 s there.

**What it tests.** Does any look-ahead make the arm run past where the hand stopped?

**Numbers** (seeds 0–19): duration 5.0 s; path 0.58–0.63 m; peak speed 0.62 m/s before the withdraw, 0.66–0.79 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.20, withdraw 4.20, end 5.00.

**Region:** `default`: reach targets fixed: (0.55, 0.00, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- Handover locations vary between pairs and with distance (Kato et al. 2019). The 10 cm is swept; the scenario is a test of anticipation, not a measured behaviour.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

## L: repositioning while presenting

### L1_shift

![L1_shift](plots/L1_shift.png)

**What the hand does.** The hand presents for 3 s, then slides 20 cm sideways in 0.7 s, stops, presents 3 s again.

**What it tests.** Overshoot after a smooth move while presenting (the position counterpart of N4's deliberate turn); the release must wait for the hand to settle.

**Numbers** (seeds 0–19): duration 8.8 s; path 0.98–1.05 m; peak speed 0.75 m/s before the withdraw, 0.90–1.06 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 4.30, present 5.00, withdraw 8.00, end 8.80.

**Region:** `default`: reach targets fixed: (0.45, -0.10, 0.31), (0.45, 0.10, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`, `faults`, `gain`, `tf_freeze`, `tf_freeze_settle`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- No study of a receiver repositioning the hand while presenting. Reason: the check of the overshoot limit (at most 20 mm past the goal after a stop). Each move is a minimum-jerk unit.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

**Note.** A release during the first 3 s presentation is expected and counted as "early" by the analysis.

## W: withdraws and pull-backs

### W1_abort

![W1_abort](plots/W1_abort.png)

**What the hand does.** The hand starts to come (0.9 s towards (0.50, 0, 0.30)), pauses 0.15 s and goes back without presenting: an aborted handover.

**What it tests.** The arm must brake and must not chase a hand that leaves; no release.

**Numbers** (seeds 0–19): duration 2.1 s; path 0.65–0.71 m; peak speed 0.70 m/s before the withdraw, 0.75–0.88 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.20, withdraw 1.35, end 2.15.

**Region:** `default`: reach targets fixed: (0.50, 0.00, 0.30); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- No study of aborted receiver reaches was found. Reason: a safety requirement: the handover phases include its end and withdrawal (Kopnarski et al. 2023), and a robot must stop when the person changes their mind.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

**Note.** "Not released" is the correct outcome.

### W2_pull_back

![W2_pull_back](plots/W2_pull_back.png)

**What the hand does.** The hand comes in, hesitates 0.4 s, pulls back 13 cm (still inside the workspace), holds 0.4 s, comes back and presents 3 s.

**What it tests.** Stop, wait, resume: the target holds during the pull-back and resumes; no release at the hesitations.

**Numbers** (seeds 0–19): duration 7.3 s; path 1.01–1.07 m; peak speed 0.72 m/s before the withdraw, 0.86–1.00 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 1.70, present 2.30, reach 2.70, present 3.50, withdraw 6.50, end 7.30.

**Region:** `default`: reach targets fixed: (0.45, 0.00, 0.31), (0.58, 0.00, 0.31), (0.45, 0.00, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- "Hesitate and retract, then reach again": the retract-type hesitation of Moon et al. 2011, 2013 (shared-resource reach, not a handover); hesitant upper-limb motion has a recent dataset (Dance2Hesitate 2026). The 13 cm and the 0.4 s holds are swept.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

## C: crossings in front of the robot

### C1_cross_lr

![C1_cross_lr](plots/C1_cross_lr.png)

**What the hand does.** The hand comes to (0.45, −0.25), hesitates 0.4 s, crosses to (0.45, +0.25) in 1.0 s (from the person's left to their right; y is the robot's left), presents 2 s, withdraws.

**What it tests.** The retreat rules: the crossing must not stop the robot; the withdraw must.

**Numbers** (seeds 0–19): duration 5.5 s; path 1.38–1.49 m; peak speed 0.94 m/s before the withdraw, 0.99–1.23 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 1.70, present 2.70, withdraw 4.70, end 5.50.

**Region:** `default`: reach targets fixed: (0.45, -0.25, 0.31), (0.45, 0.25, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`, `crossings`, `tf_freeze`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Hesitation 0.4 s: hesitations are short stop-and-go or retract profiles within a movement (Moon et al. 2011, 2013; recorded in a shared-resource reach, not a handover). Corrections overlap without a standstill (Lee et al. 1997). The 0.4 s is swept: long enough to see, shorter than a presentation.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C2_cross_rl

![C2_cross_rl](plots/C2_cross_rl.png)

**What the hand does.** As C1 in the other direction (y +0.25 to −0.25), with a 1.0 s presentation before the crossing.

**What it tests.** As C1, the other direction.

**Numbers** (seeds 0–19): duration 6.1 s; path 1.37–1.49 m; peak speed 0.94 m/s before the withdraw, 0.97–1.25 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 2.30, present 3.30, withdraw 5.30, end 6.10.

**Region:** `default`: reach targets fixed: (0.45, 0.25, 0.31), (0.45, -0.25, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C3_pass_through

![C3_pass_through](plots/C3_pass_through.png)

**What the hand does.** The hand comes in at y −0.25, then crosses and keeps going out of the box to y 0.48 without stopping, then withdraws.

**What it tests.** "Leaving the workspace" must stop the arm.

**Numbers** (seeds 0–19): duration 3.8 s; path 1.74–1.88 m; peak speed 1.14 m/s before the withdraw, 1.28–1.62 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 1.80, withdraw 3.00, end 3.80.

**Region:** `default`: reach targets fixed: (0.45, -0.25, 0.31), (0.45, 0.48, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C4_reversal

![C4_reversal](plots/C4_reversal.png)

**What the hand does.** The hand starts to cross, turns back halfway without a pause and presents on the side it came from.

**What it tests.** A predicted end must be dropped quickly; no stop on the turn.

**Numbers** (seeds 0–19): duration 5.8 s; path 1.54–1.65 m; peak speed 1.16 m/s before the withdraw, 0.92–1.17 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 1.80, reach 2.40, present 3.00, withdraw 5.00, end 5.80.

**Region:** `default`: reach targets fixed: (0.45, -0.25, 0.31), (0.45, 0.12, 0.31), (0.45, -0.20, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C5_curved_cross

![C5_curved_cross](plots/C5_curved_cross.png)

**What the hand does.** As C1, but a second movement 12 cm towards the robot is superposed during the crossing, so the path bends and ends nearer the robot.

**What it tests.** Retreat rules and the target on a curved path.

**Numbers** (seeds 0–19): duration 5.6 s; path 1.44–1.54 m; peak speed 0.88 m/s before the withdraw, 1.18–1.40 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 1.70, target_change 1.95, present 2.80, withdraw 4.80, end 5.60.

**Region:** `default`: reach targets fixed: (0.47, -0.24, 0.31), (0.35, 0.24, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`, `crossings`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- The curved path (a second unit superposed during the crossing) follows the evidence that handover reaches are curved, best fit by a conic (Chan et al. 2021; curved paths also in Atkeson & Hollerbach 1985).
- Hesitation 0.4 s: hesitations are short stop-and-go or retract profiles within a movement (Moon et al. 2011, 2013; recorded in a shared-resource reach, not a handover). Corrections overlap without a standstill (Lee et al. 1997). The 0.4 s is swept: long enough to see, shorter than a presentation.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C6_cross_far

![C6_cross_far](plots/C6_cross_far.png)

**What the hand does.** A crossing far from the robot, at x 0.58.

**What it tests.** As C1, near the far face of the box.

**Numbers** (seeds 0–19): duration 6.1 s; path 1.19–1.31 m; peak speed 0.94 m/s before the withdraw, 0.75–1.03 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 2.30, present 3.30, withdraw 5.30, end 6.10.

**Region:** `default`: reach targets fixed: (0.58, -0.25, 0.31), (0.58, 0.25, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C7_cross_near

![C7_cross_near](plots/C7_cross_near.png)

**What the hand does.** A crossing near the robot, at x 0.34, ±0.22 m.

**What it tests.** As C1, near the robot; the keep-out radius.

**Numbers** (seeds 0–19): duration 6.1 s; path 1.48–1.57 m; peak speed 1.00 m/s before the withdraw, 1.19–1.40 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 2.30, present 3.30, withdraw 5.30, end 6.10.

**Region:** `default`: reach targets fixed: (0.34, -0.22, 0.31), (0.34, 0.22, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C8_cross_fast

![C8_cross_fast](plots/C8_cross_fast.png)

**What the hand does.** As C1 with a 0.6 s crossing (peak about 1.56 m/s).

**What it tests.** Retreat rules at speed; Follow at its limits.

**Numbers** (seeds 0–19): duration 5.7 s; path 1.38–1.49 m; peak speed 1.56 m/s before the withdraw, 0.99–1.23 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.30, reach 2.30, present 2.90, withdraw 4.90, end 5.70.

**Region:** `default`: reach targets fixed: (0.45, -0.25, 0.31), (0.45, 0.25, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- The speed is above handover data (Kupcsik et al. 2018: ≤ 1 m/s): a speed-limit level.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### C9_side_then_curve

![C9_side_then_curve](plots/C9_side_then_curve.png)

**What the hand does.** The hand goes to one side (y −0.25); after only 0.2 s, while the robot is still on its way there, it curves over to the other side (a 10 cm movement towards the robot superposed), presents, withdraws.

**What it tests.** Stop rules, target and the fluency of the arm's turn-around.

**Numbers** (seeds 0–19): duration 5.3 s; path 1.41–1.50 m; peak speed 0.92 m/s before the withdraw, 1.13–1.34 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.20, reach 1.40, target_change 1.60, present 2.50, withdraw 4.50, end 5.30.

**Region:** `default`: reach targets fixed: (0.47, -0.25, 0.31), (0.37, 0.22, 0.31); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all`, `crossings`, `faults`, `gain`.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- The curved path (a second unit superposed during the crossing) follows the evidence that handover reaches are curved, best fit by a conic (Chan et al. 2021; curved paths also in Atkeson & Hollerbach 1985).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

## H: hands outside the default box (wide workspace)

### H1_high

![H1_high](plots/H1_high.png)

**What the hand does.** A high hand (gripper goal z 0.56 m, above the default box top 0.50).

**What it tests.** The optional wide workspace; with the default box Follow holds at the box face.

**Numbers** (seeds 0–19): duration 5.2 s; path 0.96–1.02 m; peak speed 0.84 m/s before the withdraw, 1.10–1.24 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.40, withdraw 4.40, end 5.20.

**Region:** `wide`: reach targets fixed: (0.42, 0.00, 0.46); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- No literature for these exact points. Reason: they test the optional wide workspace (the goal is the reachable space, not the box). Human handover locations do vary with the partners' heights and distance (Kato et al. 2019: location predictable to about 4.5 cm RMS), which makes points off the box centre realistic.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### H2_wide

![H2_wide](plots/H2_wide.png)

**What the hand does.** A hand far to the side (y 0.33, beyond the default ±0.30).

**What it tests.** The wide workspace; in the standard campaign it runs with workspace:=wide.

**Numbers** (seeds 0–19): duration 5.2 s; path 0.91–1.04 m; peak speed 0.82 m/s before the withdraw, 1.01–1.30 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.40, withdraw 4.40, end 5.20.

**Region:** `wide`: reach targets fixed: (0.48, 0.33, 0.30); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** `all` (workspace:=wide), `crossings` (workspace:=wide).

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- No literature for these exact points. Reason: they test the optional wide workspace (the goal is the reachable space, not the box). Human handover locations do vary with the partners' heights and distance (Kato et al. 2019: location predictable to about 4.5 cm RMS), which makes points off the box centre realistic.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### H3_far_low

![H3_far_low](plots/H3_far_low.png)

**What the hand does.** A far and low hand (gripper goal x 0.64, beyond the default 0.60; hand z 0.16).

**What it tests.** The wide workspace near its reach limit.

**Numbers** (seeds 0–19): duration 5.2 s; path 0.46–0.60 m; peak speed 0.44 m/s before the withdraw, 0.49–0.80 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.40, withdraw 4.40, end 5.20.

**Region:** `wide`: reach targets fixed: (0.64, -0.20, 0.16); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- Reach shape: one minimum-jerk unit, a straight path with a bell-shaped speed profile (Flash & Hogan 1985; the property persists across conditions: Patwardhan et al. 2026). Known limit: unconstrained handover reaches are fit better by curved (conic) paths (Chan et al. 2021).
- No literature for these exact points. Reason: they test the optional wide workspace (the goal is the reachable space, not the box). Human handover locations do vary with the partners' heights and distance (Kato et al. 2019: location predictable to about 4.5 cm RMS), which makes points off the box centre realistic.
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

### H4_high_cross

![H4_high_cross](plots/H4_high_cross.png)

**What the hand does.** A crossing at height (gripper goal z 0.54, y ±0.28) inside the wide workspace.

**What it tests.** Wide workspace and the retreat rules together.

**Numbers** (seeds 0–19): duration 6.3 s; path 1.63–1.73 m; peak speed 0.95 m/s before the withdraw, 1.22–1.44 m/s in it. Phases of seed 1 (s): reach 0.30, present 1.40, reach 2.40, present 3.50, withdraw 5.50, end 6.30.

**Region:** `wide`: reach targets fixed: (0.42, -0.28, 0.44), (0.42, 0.28, 0.44); start fixed at (0.80, 0.00, 0.15); withdraw to the rest region. **Campaign lists:** none at present.

**Literature, or why there is none:**

- Onset 0.3 s: a fixed value inside N1's swept range.
- No literature for these exact points. Reason: they test the optional wide workspace (the goal is the reachable space, not the box). Human handover locations do vary with the partners' heights and distance (Kato et al. 2019: location predictable to about 4.5 cm RMS), which makes points off the box centre realistic.
- No study measures a receiver's hand crossing in front of the giver, so there is no literature for the path itself. Reason for the scenario: a safety and fluency test of the retreat rules (a hand moving across must not be taken for a hand that leaves; the withdraw afterwards must stop the arm). The reach and withdraw parts use the shared blocks (minimum-jerk units).
- Withdraw 0.8 s: as N1 (swept; handshake return as an analogy).

## Replaying recorded hands

A scenario can replay a recorded hand instead of phases: `replay: {file, speed, offset}` with a CSV in the `fer_hand_replay v1` format (`t,x,y,z` and optionally `qx,qy,qz,qw`, robot base frame; see `fer_hand_sim/scenario/replay.py`). Public human-to-human handover datasets that record the receiver's hand and could be converted to it:

- Khanna, Björkman & Smith 2023, *A multimodal data set of human handovers with design implications for human-robot handovers*, RO-MAN 2023 (arXiv:2304.02154): github.com/paragkhanna1/dataset (MIT licence; about 9 GB). 13 pairs, 8672 handovers of a baton (0.8 kg, 1.8 kg, and a blindfolded giver). Each handover is already cut out: 30 CSV files of 801 rows at 120 Hz (6.7 s), among them the taker's upper body as 13 frames with position and orientation, the baton pose and grip/interaction forces.
- Kshirsagar, Fortuna, Xie & Hoffman 2023, *Dataset of bimanual human-to-human object handovers*, Data in Brief 48:109277: zenodo.org/records/7767535 (CC BY 4.0; one zip, 8.9 GB). 12 pairs, 360 handovers (240 bimanual, 120 one-handed) of 10 everyday objects; 13 upper-body bones with position and orientation plus 27 markers (wrist bars and finger markers) at 120 Hz, RGB-D at 30 Hz; reach / transfer / retreat labelled per frame for giver and receiver.
- Kshirsagar, Fortuna, Xie & Hoffman 2025, *Multi-sensor dataset of multiple sequential human-to-human object handovers* (MH2HO), IEEE Data Descriptions 2:233–238: zenodo.org/records/7895500 (CC BY 4.0; 12 zips, 58.7 GB). 12 pairs, 1440 handovers in shelving and un-shelving sequences; 13 bones, 27 markers at 120 Hz, two RGB-D streams.
- Chan et al. 2020 (IJSR), *Handover orientation and motion capture dataset*, used by Chan et al. 2021 for the reaching-model comparison: Monash Bridges, record 8287799 (public per the paper). 20 participants, 1200 unconstrained handovers, Vicon.

They record a receiver reaching for a moving human giver, not a robot; the path must be mapped into the robot base frame before replay.

## Literature

- Atkeson & Hollerbach 1985. Kinematic features of unrestrained vertical arm movements. J. Neuroscience 5(9).
- Cabibihan et al. 2022. Guidelines for robot-to-human handshake. Frontiers in Robotics and AI.
- Chan, Tran, Sheikholeslami & Croft 2021. An experimental validation and comparison of reaching motion models for unconstrained handovers. Humanoids 2020; arXiv:2108.12780.
- Chomienne, Blouin & Bringoux 2021. Online corrective responses following target jump in altered gravitoinertial force field. J. Neurophysiology 125(1):154–165. doi:10.1152/jn.00268.2020
- Corso et al. 2021. A survey of algorithms for black-box safety validation of cyber-physical systems. JAIR.
- Dance2Hesitate 2026. Dataset of hesitant upper-limb motion. arXiv:2603.10166.
- Desmurget et al. 1996. Exp. Brain Research 110:265–278. doi:10.1007/BF00228557
- Döhring, Müller & Joch 2020. Grip-force modulation in human-to-human object handovers. Scientific Reports. PMC7759571
- Flash & Hogan 1985. The coordination of arm movements: an experimentally confirmed mathematical model. J. Neuroscience 5(7).
- Flash & Henis 1991. Arm trajectory modifications during reaching towards visual targets. J. Cognitive Neuroscience 3(3):220–230.
- Gates et al. 2015. Range of motion requirements for upper-limb activities of daily living. Am. J. Occupational Therapy 70(1). PMC4690598
- Harris & Wolpert 1998. Signal-dependent noise determines motor planning. Nature 394:780–784. doi:10.1038/29528
- Henis & Flash 1995. Mechanisms underlying the generation of averaged modified trajectories. Biological Cybernetics.
- Herneth, Ganguly & Haddadin 2024. Functional kinematic and kinetic requirements of the upper limb during activities of daily living. arXiv:2408.14361.
- Kato, Yamanobe, Venture, Yoshida & Ganesh 2019. The where of handovers by humans: effect of partner characteristics, distance and visual feedback. PLOS ONE 14(6):e0217129.
- Kopnarski, Rudisch & Voelcker-Rehage 2023. A systematic review of handover actions in human dyads. Frontiers in Psychology 14:1147296. doi:10.3389/fpsyg.2023.1147296
- Kupcsik, Hsu & Lee 2018. Learning dynamic robot-to-human object handover from human feedback. ISRR 2015; arXiv 2018.
- Lee, Port & Georgopoulos 1997. Manual interception of moving targets II. Exp. Brain Research 116:421–433. doi:10.1007/PL00005770
- Lockwood et al. 2022. Leveraging submovements for prediction and trajectory planning for human-robot handover. PETRA. doi:10.1145/3529190.3529220
- Mekhaiel, Goodale & Corneil 2026. Online corrections to visual targets are not a distinct class of movement. iScience.
- Moon, Parker, Croft & Van der Loos 2011. Did you see it hesitate? IROS. doi:10.1109/IROS.2011.6048228
- Moon et al. 2013. Design and impact of hesitation gestures during human-robot resource conflicts. J. Human-Robot Interaction 2(3). doi:10.5898/JHRI.2.3.Moon
- Nagasaki 1989. Asymmetric velocity and acceleration profiles of human arm movements. Exp. Brain Research 74:319–326. doi:10.1007/BF00248865
- Nemlekar et al. 2018. Object transfer point estimation (reaction time 0.425 ± 0.187 s). IROS workshop.
- Patwardhan, Schofield, Joiner & Sikdar 2026. Invariant properties of upper limb movement trajectory control. J. Neural Engineering. doi:10.1088/1741-2552/ae8bd8
- Riedmaier et al. 2020. Survey on scenario-based safety assessment of automated vehicles. IEEE Access.
- Rouse & Schieber 2015. J. Neurophysiology (reach-to-grasp in monkeys).
- Salmond et al. 2017. Wrist rotations are less smooth than reaches. PMC5350272
- Simmering, Meyer zu Borgsen & Wachsmuth 2019. ICSR (handover reaction times about 0.4 s).
- Strabala et al. 2013. Toward seamless human-robot handovers. J. Human-Robot Interaction 2(1):112–132.
- Takeda et al. 2019. Scientific Reports (signal-dependent noise and Fitts' law in a multi-joint arm).
- Zruya & Nisky 2022. Orientation control strategies in rotational hand movements. PLOS Computational Biology. PMC9754612
- Basili et al. 2009. Investigating human-human approach and hand-over. doi:10.1007/978-3-642-10403-9_16
- Parastegari et al. 2017. Ergonomic model of the handover location.
