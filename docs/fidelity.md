# Fidelity: joint drives, sensors and timing

Both cells can run their arms on one of two device models:

- `ideal`: the original model. A PI velocity loop on the true joint speed sends torque straight to a rigid MuJoCo joint. The swap controllers read true joint states. Runs at this fidelity reproduce the runs from before the switch existed, bit for bit.
- `high` (the default): every joint is a motor with a current loop and a voltage limit, behind a flexible harmonic drive with friction. The drive closes position and velocity loops on its own motor encoder. Commands reach the drives after a seeded delay. The swap controllers read encoder and wrist force/torque sensor models.

This is a higher-fidelity model with stated assumptions. It has not been validated against hardware. Only the UR10e joint speed limits come from the datasheet; every other number below is an assumption, and the table says why it was picked. The whole-system checks of the physics under both models are in [fidelity-checks.md](fidelity-checks.md).

## The switch

| Where | How |
|---|---|
| `models/robot.toml` | `[fidelity] mode = "high"` or `"ideal"`: the default of both cells |
| A scenario file | `fidelity = "ideal"` at the top level overrides robot.toml for that scenario |
| Insertion sim, `tools/run.py` | `--fidelity ideal` or `--fidelity high` overrides both |
| Swap | `swap --fidelity ideal` or `--fidelity high`; `--physics-dt <s>` sets the physics step. The same switch picks the swap cell model: welds and a linear charge at ideal fidelity, friction grasps, the latch's tooth and contact charging at high (`models/swap_cell_high.xml`, see [battery-swap.md](battery-swap.md)). There is one `Fidelity` type, `sim::devices::Fidelity` |

The run log records the mode: `RunInfo.fidelity` in the insertion MCAP (absent, so zero, at ideal fidelity), and `fidelity` in the swap's `summary.json`. At high fidelity the swap also logs `peak_wrist_force_n_per_arm`.

The physics step is 0.25 ms at high fidelity: `[fidelity] physics_dt_s` caps the scenario's (or the swap model's) 0.5 ms step. A scenario with a finer step keeps it. Ideal fidelity keeps the scenario's step. The 0.5 ms step overstated the seated pull by 82 % (see [fidelity-checks.md](fidelity-checks.md)); at 0.25 ms it has settled. `swap --physics-dt` sets the step exactly, at either fidelity.

### Ideal is unchanged

Ideal runs were compared with runs of the commit before the switch (main at 5ed74e9, built separately) by determinism hash:

| Runs | Identical hashes |
|---|---|
| Insertion nominal seed 1 | `4e6fe02a1488` on both |
| Swap seed 1 | `2921cdb7cbc6` on both |
| All 10 insertion scenarios, 200 seeds each (final build) | 2000 of 2000 |
| Swap seeds 1 to 20 (final build) | 20 of 20 |

## What is modelled at high fidelity

### Joint actuator (`crates/sim/src/devices/actuator.rs`, shared by both cells)

All angles and torques are referred to the joint output unless named "motor".

- Two masses:
  - The motor side is integrated in Rust: rotor inertia times the ratio squared, the gear spring, the friction and the motor torque. It runs in sub-steps of at most 62.5 µs, four per 0.25 ms physics step. The speed update is semi-implicit, with the friction linearised by its slope.
  - The link side is the MuJoCo joint. It receives the gear torque `K (theta - q) + D theta_dot` as `qfrc_applied`. Within a step the link angle is extrapolated linearly from the step's start.
  - The gear damper's link-speed part, `-D q_dot`, is the MuJoCo joint's own damping, so MuJoCo integrates it implicitly.
  - The MuJoCo `armature` (0.1 kg m^2) is set to zero, so the rotor inertia is not counted twice.
- Motor:
  - torque constant `k_t` and winding resistance `R` on a 48 V bus;
  - the current loop is a first-order lag of 0.1 ms;
  - the current is limited to the peak current, which gives the joint's rated torque;
  - back-EMF limits the current to `(V - k_t N omega) / R`. Together these make a torque-speed line.
- Friction at the output: `(F_c + (1 - eta) |load| + (F_s - F_c) exp(-(w / w_s)^2)) tanh(w / eps) + F_v w`. This is Coulomb plus a Stribeck peak plus viscous. A load-dependent part comes from the gear efficiency `eta`. The tanh makes the curve smooth through zero instead of using a stick-slip state machine; over its 0.005 rad/s it stands in for pre-sliding, and it takes some of the edge off the Stribeck peak (10.8 instead of 11.7 N m at the shoulder).
- Drive loops at 8 kHz, all on the drive's own motor encoder:
  - The motor encoder has 17 bits and 0.5 counts of noise, quantised. Speed comes from count differences through a 2 kHz first-order filter.
  - The HAL command stays a joint velocity. The drive integrates it into a position reference and runs a P loop on the motor angle. A velocity PI loop follows. Friction feedforward is 80 % of the nominal friction at the commanded speed. The current reference is clamped to the current and voltage window at the estimated speed.
  - Anti-windup: the integral grows only while the output is not pushed further into saturation. While the torque saturates, the position reference follows the motor. The position error is clamped to 5 mrad.
- Reported torque (`Drive.torque_nm`) is the drive's estimate `N k_t i`. It is not the true joint torque: the friction the motor overcomes shows up as estimation error (see the checks).
- A disabled drive switches the current off and its holding brake locks the motor; the link then hangs on the gear spring. The brake engages at once by default (`brake_delay_s = 0`, optimistic; see item 7). The ideal model's brake, a large viscous lock on the link, is used at high fidelity only for a seized joint.

### Sensors and timing

| | Insertion cell | Swap cell |
|---|---|---|
| Output encoders (2^20 counts per rev, quantised) | as before; noise from the scenario | new: 1 count noise; the controllers read them instead of the true angles |
| Motor encoders in the drives (17 bit, 0.5 counts noise) | new | new |
| Speed | drive: encoder differences, filtered | same |
| Joint torque | drive's estimate from the current | same |
| Wrist force/torque | as before | new on both arms: the force MuJoCo transmits into the tool body (`mj_rnePostConstraint`), in the tool frame, 0.5 N noise, one period of latency; logged, not used by the controllers |
| Command delay | new | new |

Command delay and jitter: each control period a new velocity command takes effect a seeded, uniformly drawn whole number of physics steps into the period. The draw is 0.5 to 1.0 ms: 2, 3 or 4 steps at 0.25 ms. Until then the drives run the previous command. This stands for the bus transfer and the drive's cycle. It is drawn from its own random stream, `Timing`; the swap arms draw from `ArmA` and `ArmB`. At ideal fidelity nothing is drawn, so no other stream changes. Each stream is seeded by the run seed, so a run repeats bit for bit.

## Parameters

Values are per joint, base, shoulder, elbow, wrist 1 to 3 (B, S, E, W). They live in `models/robot.toml` under `[fidelity]` and `[actuators]`, each with its own note.

| Parameter | Value | Source or assumption |
|---|---|---|
| Maximum joint speed | B, S 2.09 rad/s; E, W 3.14 rad/s | UR10e datasheet (120 and 180 deg/s), `[arm]` |
| Rated (peak) torque | B, S 330; E 150; W 56 N m | existing model value, `[drives]` |
| Gear ratio | 101 | assumption: the ratio commonly reported for these joints; not in the datasheet |
| Rotor inertia, motor side | B, S 9.0e-5; E 4.5e-5; W 1.6e-5 kg m^2 | assumption: rotor plus wave generator. At the output 0.92, 0.46, 0.16 kg m^2, replacing the model's 0.1 kg m^2 armature |
| Torque constant | B, S 0.16; E, W 0.11 N m/A | assumption: no-load speed 1.4 times the maximum joint speed at 48 V |
| Winding resistance | B, S 1.5; E 2.2; W 6.0 ohm | assumption: the rated torque holds up to about half the maximum joint speed |
| Peak current | B, S 20.4; E 13.5; W 5.0 A | rated torque / (ratio x torque constant) |
| Bus voltage | 48 V | assumption |
| Current loop | first-order, 0.1 ms | assumption: a closed current loop near 1.6 kHz |
| Torsional stiffness | B, S 7.8e4; E 3.4e4; W 1.1e4 N m/rad | assumption: the mid-load (K2) catalogue region of harmonic drives in these torque classes (see "found by higher fidelity" 1) |
| Gear damping | B, S 100; E 50; W 4 N m s/rad | assumption: 2 to 7 % of critical for each link on its gear spring, wrist 3 17 % (raised from half these values, item 7) |
| Coulomb friction | B, S 9.0; E 5.0; W 1.8 N m | assumption: about 3 % of the rated torque |
| Breakaway (Stribeck peak) | 1.3 times Coulomb | assumption |
| Stribeck speed | 0.02 rad/s | assumption |
| Viscous friction | B, S 8; E 4; W 1 N m s/rad | assumption |
| Friction smoothing | 0.005 rad/s | modelling choice (tanh), a stand-in for pre-sliding (raised from 0.002, item 7) |
| Gear efficiency | 0.9 | assumption: 10 % of the transmitted torque adds to the Coulomb level |
| Drive loop rate | 8 kHz | assumption |
| Position gain | B 15, S 10, E 15, W 15 1/s | tuning: halved with the integral gain (item 7) |
| Velocity PI | kp B 1500, S 2250, E 750, W 150 N m s/rad; ki 8 to 12 times kp | tuning: pole placement on the two-mass model over the arm's inertia range (item 1), then half the integral gain and a quarter more proportional gain (item 7) |
| Following error limit | 5 mrad | tuning (anti-windup) |
| Friction feedforward | 80 % of nominal, sign over 0.01 rad/s of command | assumption: the drive's friction model is 20 % short |
| Motor encoder | 2^17 counts, 0.5 counts noise | assumption |
| Speed filter | 2 kHz first order | tuning |
| Holding brake delay | 0 s | optimistic simplification: real brakes take milliseconds to engage (item 7) |
| Command delay | 0.5 to 1.0 ms, whole physics steps | assumption |
| Physics step | 0.25 ms | convergence (above) |
| Swap sensors | encoders 1 count, F/T 0.5 N and one period | the insertion nominal scenario's values |

## Actuator-level checks

`crates/sim/tests/actuator_checks.rs` runs one joint's actuator on a rigid link. The link inertia is the arm's at the start pose with the other joints held, measured in the MuJoCo cell. The physics step is the high-fidelity one. Every check is a cargo test and also runs under Bazel (`//crates/sim:actuator_checks`). `python tools/actuator_plots.py` runs them in release mode, writes the plots below and prints the table. Limits are drawn in red.

| Check | Assertion |
|---|---|
| Friction curve | At constant speeds from 0.002 to 1 rad/s, the drive's current-based torque reads the model friction within 3 % (+0.05 N m) |
| Static stiffness | With the drive holding its motor, an external torque up to 80 % of rated deflects the link by torque / K within 1 % |
| Step response and bandwidth | For a 0.1 rad/s speed step: rise under 50 ms, overshoot under 70 %, 2 % settling under 0.3 s. Speed bandwidth over 15 Hz |
| Torque-speed limit | Accelerating flat out, the drive's torque follows the current-then-voltage line. At the rated maximum speed it is within 3 % of the line, between 30 and 70 % of peak |
| Gravity hold | The arm's weight comes on at once. The motor settles within 0.1 mrad, the link deflects by load / K, and the motor current is load / (ratio x k_t) within the friction band |

| Joint | Link inertia, kg m^2 | Rise, ms | Overshoot, % | 2 % settling, ms | Speed bandwidth, Hz | Torque at max speed, N m (peak) | Hold current, A (expected) | Gravity load, N m |
|---|---|---|---|---|---|---|---|---|
| base | 6.37 | 12.0 | 46 | 114 | 25 | 153 (330) | 0.0 (0.0) | 0 |
| shoulder | 14.30 | 17.5 | 51 | 202 | 20 | 152 (330) | 5.75 (5.62) | 91 |
| elbow | 3.36 | 13.0 | 48 | 124 | 25 | 66 (150) | 6.39 (6.25) | 69 |
| wrist 1 | 0.28 | 6.2 | 50 | 90 | 50 | 24 (56) | 0.83 (0.80) | 9 |
| wrist 2 | 0.72 | 10.8 | 45 | 104 | 32 | 24 (56) | 0.0 (0.0) | 0 |
| wrist 3 | 0.01 | 1.5 | 34 | 19 | 200 | 24 (56) | 0.0 (0.0) | 0 |

Measured static deflection matches torque / K within 1 % on every joint: at the shoulder's 91 N m gravity load the link sits 1.16 mrad behind its motor, about 1.2 mm at the tool. When the full load comes on at once, from a drive holding nothing, the link sags at most 3.0 mrad at the shoulder and 5.2 mrad at the elbow, deflection included. The motor then returns to within 0.1 mrad of its angle.

The closed-loop speed response peaks at 4.7 to 6.5 dB: 5.7 dB at 10 Hz for the shoulder, 6.5 dB at 32 Hz for wrist 1. The speed step overshoots because the drive is in position mode. It integrates the speed command into a position reference, and after the first ramp the speed overshoots to win back the lag. The thresholds guard against regressions; they are not requirements of any product.

![Friction](images/actuator_friction.png)

![Static stiffness](images/actuator_stiffness.png)

![Speed steps and frequency response](images/actuator_steps.png)

![Torque-speed line](images/actuator_torque_speed.png)

![Gravity hold and the torque estimate](images/actuator_gravity.png)

The right-hand gravity plot shows the shoulder moving up and down slowly under its 91 N m load. The current-based estimate reads 20 N m above the true gear torque while lifting and 20 N m below while lowering: the friction band.

## High against ideal

Same seeds, same scenarios, final build (`out/sweepi2` and `out/sweep5`, 200 seeds of each insertion scenario; swap seeds 1 to 20).

| Nominal, seed 1 | Ideal | High | Limit |
|---|---|---|---|
| Peak push, N | 36.7 | 36.1 | 136.0 |
| Insertion time, s | 4.664 | 4.640 | 7.5 |
| Final position error, mm | 0.097 | 0.114 | 0.5 |
| Tracking RMS, mm | 0.163 | 0.175 | 1.0 |
| Tracking max, mm | 0.449 | 0.434 | 2.0 |
| Seated pull, N | 6.63 | 4.72 | 15.0 |
| Final side load, N | 6.97 | 1.14 | 40.0 |
| Misalignment, deg | 0.003 | 0.009 | 1.0 |
| Hash | `4e6fe02a1488` | `7171a0272849` | |

| Scenario | Ideal passed | High passed |
|---|---|---|
| fault_encoder_dropout | 200/200 | 200/200 |
| fault_ft_bias | 200/200 | 200/200 |
| fault_latency_spike | 200/200 | 200/200 |
| fault_message_loss | 200/200 | 200/200 |
| fault_stuck_joint | 200/200 | 200/200 |
| fault_torque_limit | 200/200 | 200/200 |
| jam_debris | 200/200 | 200/200 |
| nominal | 200/200 | 200/200 |
| rail_jam | 200/200 | 200/200 |
| seated_pull | 200/200 | 200/200 |
| all | 2000/2000 | 2000/2000 |

| Over 200 seeds, median / p95 / max | nominal ideal | nominal high | rail_jam ideal | rail_jam high |
|---|---|---|---|---|
| Peak push, N | 41.0 / 49.9 / 54.9 | 38.4 / 43.0 / 45.3 | 53.4 / 55.2 / 56.2 | 40.1 / 42.9 / 46.3 |
| Insertion time, s | 4.674 / 4.736 / 4.764 | 4.634 / 4.682 / 4.704 | 4.648 / 4.666 / 4.680 | 4.622 / 4.644 / 4.670 |
| Final position error, mm | 0.110 / 0.285 / 0.427 | 0.122 / 0.310 / 0.482 | 0.119 / 0.180 / 0.247 | 0.133 / 0.244 / 0.488 |
| Tracking RMS, mm | 0.171 / 0.193 / 0.209 | 0.191 / 0.220 / 0.236 | 0.176 / 0.197 / 0.212 | 0.194 / 0.216 / 0.233 |
| Tracking max, mm | 0.539 / 0.779 / 0.867 | 0.668 / 0.868 / 0.967 | 0.683 / 0.814 / 0.972 | 0.759 / 0.914 / 1.071 |
| Seated pull, N | 4.06 / 7.89 / 9.87 | 4.78 / 7.67 / 10.84 | 4.34 / 8.03 / 14.32 | 4.57 / 7.59 / 9.02 |
| Final side load, N | 5.75 / 12.15 / 19.56 | 3.35 / 7.83 / 10.09 | 11.95 / 17.78 / 20.73 | 2.95 / 8.58 / 10.61 |
| Misalignment, deg | 0.007 / 0.018 / 0.023 | 0.009 / 0.024 / 0.033 | 0.008 / 0.018 / 0.023 | 0.010 / 0.022 / 0.027 |

The swap's high column also runs the high swap cell (friction grasps, the latch's tooth, contact charging), so its differences are not the drives' alone.

| Swap, seeds 1 to 20 | Ideal | High | Limit |
|---|---|---|---|
| Runs | 20 | 20 | |
| Completed all 8 steps | 20/20 | 20/20 | |
| Tracking max, mm | 0.534 to 0.541 | 1.196 to 1.216 | 10 |
| Peak button force, N | 24.5 to 24.5 | 17.0 to 19.4 | 30 |
| Peak drone contact, N | 54.7 | 51.0 to 57.9 | 120 |
| Release gap, mm | 0.46 | 0.41 | 5 |
| Depleted battery off its slot, mm | 0.29 | 1.04 | 3 |
| Following error max, mrad | 2.49 to 2.52 | 1.93 to 1.95 | 10 |
| Peak wrist force (high only), N | | 49.9 to 50.4 | |
| Physics step, ms | 0.5 | 0.25 | |
| Seed 1 hash | `2921cdb7cbc6` | `4c0d57c2c84e` | |

Speed, one run at a time on the development PC (Windows, release build):

| Run | Ideal | High |
|---|---|---|
| Insertion nominal, seeds 1 to 3 | 10.1 to 10.6 times real time | 8.3 to 8.5 times |
| Swap seed 1 | 19 times (5.6 s for 107 s of sim time) | 3.9 times (27 s for 105 s) |
| Swap seed 1, high at a 0.5 ms step | | 7.1 times (15 s) |

The insertion is limited by the lockstep exchange, so its high model costs about 20 %. The swap runs in one process, so it pays the full cost: half the step doubles the physics, and the friction grasps and the drives add the rest. At 0.5 ms the swap's seed 1 also completes (drone contact 58.2 N, button 17.5 N), but the 0.25 ms step is the one the 20-seed check uses.

## Found by higher fidelity

Each item below was found by running the scenarios at high fidelity. Before and after numbers are from the runs named. Items 5 and 6 change the robot software, the rest the drive model or its tuning. Every change was checked to leave the ideal runs bit for bit as they were (see above).

### 1. Rigid-model drive gains leave the arm's first modes almost undamped
- Symptom: with velocity-loop gains in the style of the ideal drive (kp 1500, 1500, 600, 120 N m s/rad, ki 40 times kp) on the flexible joints, nominal seed 1 rang at 6 to 7 Hz. Tracking reached 2.77 mm against the 2.0 mm limit. With low gains (kp 400, 400, 200, 40) friction made the tool hunt by 1 to 2 mm, and Align never ended.
- Cause: a velocity loop closed on the motor sees the link through the gear spring. With a link inertia 4 to 15 times the reflected rotor inertia, high gains pin the motor and leave the link to swing on the spring. A pole analysis of the two-mass loop gave a damping ratio of 0.06 for the shoulder's 7.3 Hz mode.
- Fix: gains placed on the two-mass model so that the worst damping ratio over the arm's inertia range is 0.26 to 0.38: kp 1200, 1800, 600, 120; ki 20 to 30 times kp; position gain 20 to 30 /s. The stiffness was also raised to the mid-load (K2) catalogue region from a softer first guess (5e4, 5e4, 2.5e4, 5e3 N m/rad). Item 7 changed these gains again.
- After: over 200 nominal seeds, tracking 0.79 mm median and 1.38 mm worst.
- Honest caveat: the stiffness was raised after this failure was seen. With the softer first guess and the best gains found, 8 nominal seeds passed, but tracking reached 1.89 to 2.00 mm, with no margin. The insertion's tracking margin depends on the gear stiffness assumption.

### 2. Catch-up lurch when a torque limit lifts
- Symptom: fault_torque_limit failed 53 of 200 seeds (0.5 ms step). 54 ms after the 1 s limit lifted, joints still moved at 0.02 rad/s, so the safe stop was not at rest when the run ended.
- Cause: while the drive saturated, its position reference held still, but the arm sagged up to the 5 mrad error clamp. When the limit lifted, the stored error asked for 0.1 rad/s at once.
- Fix: while the torque saturates, the position reference follows the motor. Releasing a limit then brings no catch-up.
- After: 20 of 20. Five later failures in this scenario had another cause, item 7; after it, 200 of 200.

### 3. Friction feedforward from the wrong signal
- Symptom (0.5 ms step): taking the feedforward from the drive's speed reference, which includes the position loop's correction, gave a 16.3 N seated pull on rail_jam seed 3 (limit 15 N). The Coulomb part changing sign over 0.002 rad/s gave a 0.60 mm final position error on nominal seed 16 (limit 0.5 mm).
- Cause: near zero speed the feedforward flipped with every small correction, and each flip kicked the arm by twice the Coulomb level.
- Fix: the feedforward follows the commanded speed only, and changes sign over 0.01 rad/s. Its load part comes from the held torque.
- After: 30 runs of nominal, rail_jam and seated_pull: seated pull 9.2 N worst. 90 runs: final position error 0.34 mm worst. Over 200 seeds the tail was not gone; see item 7.

### 4. Physics step too coarse for the seated pull
- Symptom: at 0.5 ms, seated pull reached 13.8 to 16.3 N over 10 seeds of nominal and the regressions (limit 15 N), against 6.6 N in the ideal model. [fidelity-checks.md](fidelity-checks.md) found the same quantity 82 % high at 0.5 ms with the ideal model.
- Fix: a 0.25 ms physics step at high fidelity.
- After: 200 seeds each of nominal, rail_jam and seated_pull: seated pull 4.8 N median and 10.8 N worst (ideal: 4.1 N and 14.3 N). Cost: the insertion runs 8.3 times real time against 10.3 at ideal fidelity, because the lockstep exchange dominates. The swap runs at 3.9 times real time against 7.1 at 0.5 ms (ideal 19); see the speed table above.

### 5. The tool's inertia read as contact during the approach (robot software)
- Symptom: seed 64 of every scenario stopped with `ft_bias` at 0.92 s, in free space at the end of the approach.
- Cause: the free-space contact limit is 20 N. Decelerating the 6.33 kg tool reads 12.1 N median and 14.7 N worst on the rigid arm (200 seeds). The flexible arm decelerates the tool harder and reads 17.2 N median, 20.3 N p99 and 21.2 N worst.
- Fix: free-space limit 25 N (`ft_free_limit_n`). A 30 N bias step is still caught: fault_ft_bias passes 200 of 200, and the ideal runs do not change.
- After: no `ft_bias` stop in any scenario but fault_ft_bias over 2000 runs.

### 6. A stuck joint named as a torque limit (robot software)
- Symptom: fault_stuck_joint failed 3 of 200 seeds (54, 69, 76): the robot named `torque_limit`.
- Cause: on the flexible joint the motor winds the gear up against the seized link. The drive saturates within about 0.1 s, while the robot's following-error check needs 3 mrad of lag. At slow commanded speeds the drive won the race. The rule "its following error names it first" no longer held.
- Fix: a drive saturated at its rated torque is taken as blocked, not limited. The torque-limit check then waits `blocked_hold_s` = 0.25 s, so the stuck-joint check names it. Saturation below the rating still counts after 0.05 s, as before; a lowered limit (fault_torque_limit: 60 N m on a 330 N m joint) is below the rating.
- After: fault_stuck_joint 200 of 200, all named `stuck_joint`. fault_torque_limit: all 200 named `torque_limit`.

### 7. The arm's modes ring: a slow Align, faults timed for the rigid arm, the braked arm, the seated hold
- Symptom: with items 1 to 6 in place, the 200-seed sweep passed 1986 of 2000 runs:
  - nominal 68 and 123, and seated_pull 123 (the same run with one more check): final position error 0.53 to 0.55 mm (limit 0.5);
  - fault_torque_limit 3, 54, 79, 126, 173; fault_latency_spike 61, 184; fault_message_loss 184; fault_encoder_dropout 184: the fault came at 3.0 s, meant to hit "in the free rails", but Insert had begun late or not at all. Align (0.5 mm and 0.5 deg held for 0.2 s) took 0.49 s median, 1.00 s p90 and 2.19 s worst on nominal, against 0.36, 0.53 and 0.77 s at ideal fidelity. Insert began up to 3.42 s, against 2.06 s;
  - fault_encoder_dropout 170 and 188: the braked arm ended with 5.1 and 7.0 N of axial force, over the 5 N that counts as at rest.
- Cause, in three parts:
  - The drive loops amplify the commanded speed near the arm's modes. The measured closed-loop speed response peaked at 6.2 to 7.1 dB on five joints (shoulder at 7.9 Hz, wrist 1 at 25 Hz), and a two-mass model of each joint gives the same peaks. The tracker's noise reaches the speed commands through the robot's tool loop, so the tool shakes: in Align, wrist 1's speed varied 12.7 mrad/s RMS (above 2 Hz) against 3.4 mrad/s commanded (ideal: 4.7 against 3.5). The seated tool's following error had 0.077 mm RMS in the 3 to 8 Hz band against 0.030 mm at ideal fidelity.
  - Friction is not what excites it: with friction removed, Align took 0.93 s median, not less. Align p90 over the first 40 nominal seeds, 0.82 s before: a 20-bit motor encoder 0.82 s, no command delay 0.76 s, twice the gear stiffness 0.64 s. Over 60 seeds, 0.90 s before: friction smoothing 0.005 rad/s 0.74 s, three times the gear damping 0.82 s, the integral gain halved 0.83 s.
  - The braked arm was locked twice: the high model's brake held the motor and the ideal model's joint lock (a large viscous lock on the link) stayed on as well. At ideal fidelity that viscous lock lets the arm sink about 1.4 mm/s under its weight, so the plug follows the dock down. At high fidelity the arm held perfectly still while the dock moved up to 3 mm under it, and the rails pressed on the plug.
- Fix, all in the drive model:
  - the brake holds the motor only, and the link hangs on the gear spring;
  - friction smoothing 0.005 rad/s (was 0.002), gear damping doubled (still 2 to 7 % of critical);
  - the velocity loop's integral gain and the position gain halved, and its proportional gain raised by a quarter: the resonant peak is now 4.7 to 5.7 dB (wrist 1 6.5 dB), the step overshoot 45 to 51 % on the five large joints (was 56 to 63 %), and the speed bandwidth is the same or higher.
- After: 2000 of 2000 runs pass (out/sweep5).
  - Nominal over 200 seeds: Align 0.40 s median, 0.66 s p90, 1.15 s worst; Insert begins by 2.42 s at the latest. Final position error 0.31 mm p95 and 0.48 mm worst (was 0.33 and 0.58). The seated tool's 3 to 8 Hz following error is 0.050 mm RMS (was 0.077; ideal 0.030).
  - fault_encoder_dropout: the braked arm ends with 3.5 N of axial force at most (was 7.0).
  - The fault scenarios all hit Insert, as their timing assumes.
- Honest caveats:
  - The friction smoothing, the gear damping and the gains were all changed after these failures were seen. The smoothing and the damping are assumptions with no source; the values are within the stated ranges, but the margins depend on them. Over 200 nominal seeds, three or four times the gear damping without the gain change left 3 failures, and 0.7 times the proportional gain with a quarter of the integral gain gave a final position error of up to 0.53 mm.
  - The proportional gain was raised after a full sweep with only the halved gains passed 1999 of 2000: rail_jam seed 133 ended with a 0.507 mm final position error. Three variants were then run on nominal and rail_jam (400 runs each); only the quarter more proportional gain passed all of them, and it then passed the full sweep.
  - The final position error has little margin at high fidelity: 0.488 mm worst over 600 runs of nominal, rail_jam and seated_pull, against the 0.5 mm limit (ideal: 0.43 mm worst). The limit was not changed.
  - The brake engages at once. With an assumed 20 ms engagement delay (tested before the gain change) the unpowered arm drops about 1 mm before the brake holds, and fault_encoder_dropout passes only 111 of 200 runs: the plug lands on the rails and presses on them. This concerns the robot's stop (drives off at once on an encoder fault); the delay is a parameter, `brake_delay_s`, left at 0 by default.

