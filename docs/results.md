# Results and evidence

The full results of the plug-insertion cell, moved here from the README. The needle-insertion cell's are in [thread-insertion.md](thread-insertion.md). Every number comes from the command shown next to it.

## Results

All numbers below come from the commands shown, run on the development PC (Windows 11, 16 threads) at commit `e1d26b4`, at high fidelity (the default), unless noted.

**Sweep: 10 scenarios × 200 seeds, 2,000 runs, all pass.**

```
python tools/run.py scenarios/*.toml scenarios/regressions/*.toml --seeds 200 --jobs 4 --out out/final
python tools/sweep.py out/final --markdown out/final/sweep.md
python tools/detection.py out/final
```

The coverage matrix lists scenarios × faults × outcomes. Each scenario expects one outcome. Nominal and the regressions must seat (`success`) and meet every criterion. The faults and the jam must end in a `safe_abort`: SafeStop, the expected fault named, the arm at rest, and the push under 136 N. Every run is checked; there is no percentile allowance.

| Scenario | Fault | Runs | success | safe_abort | failure |
|---|---|---|---|---|---|
| nominal | none | 200 | 200 | 0 | 0 |
| fault_encoder_dropout | encoder_dropout | 200 | 0 | 200 | 0 |
| fault_stuck_joint | stuck_joint | 200 | 0 | 200 | 0 |
| fault_ft_bias | ft_bias | 200 | 0 | 200 | 0 |
| fault_latency_spike | latency_spike | 200 | 0 | 200 | 0 |
| fault_torque_limit | torque_limit | 200 | 0 | 200 | 0 |
| fault_message_loss | message_loss | 200 | 0 | 200 | 0 |
| jam_debris | none (foreign object in the socket) | 200 | 0 | 200 (`insert_timeout`) | 0 |
| regressions/rail_jam | none | 200 | 200 | 0 | 0 |
| regressions/seated_pull | none | 200 | 200 | 0 | 0 |

![Sweep report: every scenario passes](images/report.png)

*The verdict table of the sweep report (`python tools/report.py out/final --sweep`, then `out/final/report.html`).*

![Every metric of every run against its limit](images/sweep-distributions.png)

*Every run of the sweep as a dot, with its limit in red (`out/final/distributions.png` from the same command). Fault runs end far from the seat by design: they stop safely before seating.*

Nominal insertion, 200 seeds. The seeds randomise rail friction, socket offset (±2 mm), socket yaw (±1°) and motion phase.

| Metric | Median | p95 | Max | Limit |
|---|---|---|---|---|
| Peak push (N) | 38.4 | 43.0 | 45.3 | 136 |
| Insertion time (s) | 4.63 | 4.68 | 4.70 | 7.5 |
| Final position error (mm) | 0.12 | 0.31 | 0.48 | 0.5 |
| Misalignment (deg) | 0.009 | 0.024 | 0.033 | 1.0 |
| Tracking error against the moving socket, RMS (mm) | 0.19 | 0.22 | 0.24 | 1.0 |
| Tracking error, max (mm) | 0.67 | 0.87 | 0.97 | 2.0 |
| Pull on the seated plug (N) | 4.8 | 7.7 | 10.8 | 15 |
| Final side load (N) | 3.4 | 7.8 | 10.1 | 40 |

![Stuck joint: detected, backed out, held still](../results/fault_stuck_joint/1/replay.gif)

*A stuck elbow joint at 3.0 s: the robot names the fault, enters SafeStop, backs out until the force is gone and holds still (`results/fault_stuck_joint/1/replay.gif`, made by `python tools/make_results.py`).*

Fault detection, from fault start to the first SafeStop command. 0 ms means caught in the same 2 ms cycle.

| Fault | Median | p95 | Max | Safe state |
|---|---|---|---|---|
| encoder_dropout | 0 ms | 0 ms | 0 ms | drives off, brakes on: a joint can no longer be measured |
| latency_spike | 0 ms | 0 ms | 0 ms | stop; inside the socket, ride it and give way to contact |
| message_loss | 6 ms | 6 ms | 6 ms | stop; inside the socket, ride it and give way to contact |
| ft_bias | 12 ms | 12 ms | 12 ms | stop (injected before contact) |
| stuck_joint | 22 ms | 82 ms | 184 ms | stop, back out until unloaded, hold still (arm impaired) |
| torque_limit | 50 ms | 50 ms | 50 ms | stop, back out until unloaded, hold still (arm impaired) |
| jam (debris) | timeout at 6.0 s | | | pull the plug out riding the socket, stop clear of the mouth |

The stuck joint is caught later than at ideal fidelity, where the same 200 seeds give 22 / 38 / 60 ms (`python tools/run.py scenarios/fault_stuck_joint.toml --seeds 200 --jobs 4 --fidelity ideal`, then `tools/detection.py`).

**Speed.**

| Measure | Value | Command |
|---|---|---|
| Real-time factor, one nominal run | 8.0 (median of 200, 4 runs in parallel) | the sweep above (`real_time_factor` in each `summary.json`) |
| Insertions per minute, 4 parallel runs | 160 (200 in 75 s) | `python tools/run.py scenarios/nominal.toml --seeds 200 --jobs 4` |
| Insertions per minute, one at a time | 55 (20 in 22 s) | `python tools/run.py scenarios/nominal.toml --seeds 20 --jobs 1` |
| Whole sweep, 2,000 runs | 525 s | the sweep above |

**Linux.** The same 2,000-run sweep passes, 2,000 of 2,000 at high fidelity, in the nightly workflow (run 49735035876 at `e1d26b4`; `python tools/sweep.py` on its artifact).

## Fidelity

The arm joints run on one of two device models. Pick one with `[fidelity] mode` in `models/robot.toml`, `fidelity = ...` in a scenario, or `--fidelity` on `tools/run.py`.
- `ideal`: the original model. A PI velocity loop on the true joint speed sends torque straight to a rigid MuJoCo joint. Physics step 0.5 ms. It repeats the runs from before the switch bit for bit.
- `high`, the default: each joint is a motor with a current loop and a voltage limit, behind a flexible gear with friction. The drive runs position and velocity loops at 8 kHz on its own 17-bit motor encoder, and each new command reaches it a seeded 0.5 to 1.0 ms late. Physics step 0.25 ms.

Only the UR10e joint speed limits come from the datasheet. Every other value is an assumption; [docs/fidelity.md](fidelity.md) gives each with its reason, and actuator-level checks of friction, stiffness, step response, the torque-speed line and gravity hold.

Nominal seed 1 at both (`python tools/run.py scenarios/nominal.toml --twice --fidelity ideal`, then without `--fidelity`):

| Nominal, seed 1 | Ideal | High | Limit |
|---|---|---|---|
| Peak push (N) | 36.7 | 36.1 | 136 |
| Insertion time (s) | 4.664 | 4.640 | 7.5 |
| Final position error (mm) | 0.097 | 0.114 | 0.5 |
| Misalignment (deg) | 0.003 | 0.009 | 1.0 |
| Tracking error RMS (mm) | 0.163 | 0.175 | 1.0 |
| Tracking error, max (mm) | 0.449 | 0.434 | 2.0 |
| Pull on the seated plug (N) | 6.63 | 4.72 | 15 |
| Final side load (N) | 6.97 | 1.14 | 40 |
| Hash, both runs | `4e6fe02a1488` | `7171a0272849` | |

Found by the high model, each with its runs and numbers in [docs/fidelity.md](fidelity.md#found-by-higher-fidelity):
1. Drive gains tuned for a rigid arm left its first modes almost undamped: nominal seed 1 rang at 6 to 7 Hz and tracking reached 2.77 mm against the 2.0 mm limit. The gains are now placed on a two-mass model.
2. When a torque limit lifted, the stored position error made the arm lurch, and 53 of 200 `fault_torque_limit` runs were not at rest at the end. The drive's position reference now follows the motor while the torque saturates.
3. Friction feedforward taken from the speed reference flipped sign with every small correction: 16.3 N seated pull against the 15 N limit. It now follows the commanded speed only.
4. The 0.5 ms physics step overstated the seated pull (13.8 to 16.3 N over 10 seeds). High fidelity steps at 0.25 ms.
5. Robot software: decelerating the tool on the flexible arm read as up to 21.2 N of contact, over the 20 N free-space limit, so seed 64 stopped on `ft_bias` in free space. The limit is now 25 N; a 30 N bias is still caught.
6. Robot software: a stuck joint was named `torque_limit` in 3 of 200 runs, because the drive saturated before the following error grew. Saturation at the rated torque now waits 0.25 s before it counts.
7. The arm's modes rang through the drive loops: Align took up to 2.19 s, fault scenarios timed for the rigid arm missed Insert, and the braked arm was locked twice. The brake now holds the motor only, gear damping and friction smoothing went up, and the gains were retuned. Then 2000 of 2000 runs passed.

## Determinism

Every scenario runs twice in CI, on Linux and on Windows. On each platform the two runs must give the same hash, so runs are **bit for bit on the same build and platform**. `tools/dethash.py` hashes the decoded messages in sim-time order (channel, `log_time`, deterministic protobuf bytes), not the MCAP file, so writer metadata cannot cause a false mismatch. A mismatch fails the build, and `python tools/dethash.py --compare A B` prints the first differing message.

**Across platforms the hashes differ, as expected:** the compiler and the libm math functions differ in the last bits. So the CI job `cross-platform` compares the Linux and Windows runs with `python tools/xplat.py <linux-out> <windows-out>`, once at each fidelity:
- outcome, final controller state, fault and fidelity must be equal;
- each metric must agree within a tolerance written in `tools/xplat.py`;
- a metric without a tolerance fails the comparison.

At ideal fidelity the tolerances are tight: push and seated pull 0.1 N, insertion time 0.002 s (one control period), final position error and tracking 0.01 mm, misalignment 0.001°, side load 0.4 N. At high fidelity the drives quantise their motor angles every 125 µs, so a last-bit difference can flip a count and the two runs part. There the tolerances are push 3 N, seated pull 1.5 N, side load 4 N, insertion time 0.02 s, final position error 0.03 mm or 0.1 % of the value (a safe stop backs out about 200 mm), misalignment 0.01°, tracking still 0.01 mm.

Largest differences over the ten smoke scenarios in CI run 49731653237 (at `e1d26b4`; `python tools/xplat.py` on its Linux and Windows artifacts):

| Metric | High | Ideal |
|---|---|---|
| Peak push (N) | 1.72 | 1.4e-9 |
| Insertion time (s) | 0.004 | 0 |
| Final position error (mm) | 0.042 (of 203 mm, a back-out) | 1e-5 |
| Final side load (N) | 3.18 | 1.2e-4 |
| Seated pull (N) | 0.59 | 3e-11 |
| Misalignment (deg) | 0.0032 | 1.2e-6 |
| Tracking RMS / max (mm) | 0.0003 / 0.0032 | 4e-11 / 2e-11 |

Local check: `python tools/run.py scenarios/*.toml scenarios/regressions/*.toml --twice --jobs 4` matches 10 of 10, and 10 of 10 again with `--fidelity ideal`.

## Reproducing a field failure

A failed insertion logged on the robot becomes a scenario, the sim reproduces it, the controller is fixed, and the scenario stays in CI as a regression test. [docs/repro-loop.md](repro-loop.md) walks the loop with its commands for a rail jam, bug 6.

The "field log" holds only what a robot records, `/bus/command` and `/bus/sensors`; the sim's ground truth is dropped. `tools/repro.py` fits the socket pose and motion, start pose and sensor noise from it. Friction is not in the log, so it is an assumption, stated there.

| Run | Ends | Peak push | Peak side load |
|---|---|---|---|
| Field log (controller before the fix) | `insert_timeout` at 7.61 s | 66 N | 96 N |
| Reproduction from the log, 8 seeds | 8 of 8 `insert_timeout` | 65-81 N | 98-158 N |
| Same scenario, fixed controller | 8 of 8 seated | 43-46 N | 35-40 N |

These runs predate the fidelity switch, so they are at what is now ideal fidelity. The regression scenario itself, `scenarios/regressions/rail_jam.toml`, now runs at high fidelity in CI and in the sweep above.

![Rail jam: field log, reproduction, fix](images/rail_jam.png)

## Bugs found

[docs/bugs.md](bugs.md) lists twelve, each with symptom, cause and fix. All were found by running the robot against the sim: seed sweeps, the nightly run, or plots. Bug 11 was in the simulator itself. Seven more came from running the high-fidelity model; see [Fidelity](#fidelity).
- **The problem.** The wrist force sensor could not feel the connector: MuJoCo's force sensor does not see forces applied in joint space. So the robot pushed blind, overshot the seat and pulled the plug back out with up to 21.9 N.
- **The fix.** The connector force is now applied as a body force.
- **The evidence.** A unit test that failed before the fix and passes after it, a new criterion (seated pull ≤ 15 N), and the worst seed kept as `scenarios/regressions/seated_pull.toml`.

![Seated pull before and after the sensor fix](images/seated-pull-before-after.png)

## Known limits

- **Stopped arms in a moving socket.**
  - What happens: after a fault with the plug inside the socket, a healthy arm rides the socket. An impaired arm (stuck joint, torque limit) holds still, and a braked arm (encoder dropout) cannot move. The breathing socket then pushes on the stopped arm through the zero-clearance rails.
  - How large, `final_side_load_n` p95 (max) over 200 seeds in the sweep above: 181 N (217 N) for a stuck joint, 157 N (170 N) for a torque limit, 77 N (87 N) with the brakes on. At ideal fidelity the same seeds give 159 N (171 N), 129 N (139 N) and 501 N (542 N) (`python tools/run.py scenarios/fault_stuck_joint.toml scenarios/fault_torque_limit.toml scenarios/fault_encoder_dropout.toml --seeds 200 --jobs 4 --fidelity ideal`, then `tools/sweep.py`). At high fidelity the brake holds the motor and the link hangs on its gear spring; at ideal fidelity a large viscous lock holds the link ([docs/fidelity.md](fidelity.md), item 7).
  - Status: the checks do not limit side load in fault scenarios. The next step is a compliant safe state that gives way on the joints that still work.
- **Final position error margin.** At high fidelity the worst nominal seed ends 0.48 mm from the seat against the 0.5 mm limit (0.49 mm on `rail_jam`). The limit was not changed; [docs/fidelity.md](fidelity.md) says which assumed drive values this margin depends on.
- **Seated pull.** After the sensor fix, the Done hold still returns the plug to the seat point and pulls it with up to 10.8 N over the nominal seeds, now felt by the robot. Two other holds were tried and were worse; see bug 11.
- **The model has not been checked against hardware.** The kinematics match: `crates/sim/tests/kinematics.rs` compares the robot's Rust kinematics with MuJoCo at 100 random joint vectors, to 1e-9. Friction, gear stiffness and damping, motor constants, contact stiffness and noise levels are assumed.
- **Ports.** `tools/run.py` picks free ports from 8300, `tools/thread_run.py` from 8350. Two sweeps at once on one machine need different `--first-port` values.
