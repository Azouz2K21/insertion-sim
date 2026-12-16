# insertion-sim

A simulation test bench for robot control software. The robot software (Rust, tokio) runs unchanged against simulated hardware (MuJoCo physics plus device models), over the same kind of cyclic bus interface a hardware driver gives it. Every run is deterministic, recorded and checked automatically, and CI runs the whole thing on every push.

It has three cells:
- **Plug insertion**, the main one: a UR10e arm pushes a plug into a socket that moves with breathing and heartbeat motion, under a 136 N force limit, with six injected faults and a jam.
- **Battery swap**: two UR10e arms swap the battery of a small drone, holding parts by friction alone and working a spring latch ([below](#extension-two-arm-battery-swap)).
- **Needle insertion**: a five-axis stage puts threads on a 40 µm needle into a tissue patch that moves with the heartbeat and breathing ([below](#extension-needle-insertion-into-moving-tissue)).

The arm joints run on one of two models: `high`, the default (motor, flexible gear, friction, 8 kHz drive loops), or `ideal`, the original rigid model ([Fidelity](#fidelity)).

![One insertion: MuJoCo replay beside its telemetry](results/nominal/1/replay.gif)

*One nominal insertion (`results/nominal/1/replay.gif`, made by `python tools/make_results.py`). Shown beside the 3D view: axial force against the 136 N limit, depth to the 229 mm seat, tracking error against the moving socket, and the controller state.*

## Run it

```
# Plug insertion
python tools/demo.py             # build, run nominal and a stuck-joint fault twice each, open the report, print a summary
python tools/demo.py --offline   # no build, no runs: show the precomputed results in results/
python tools/viewer.py results/nominal/1   # replay a run in the interactive MuJoCo viewer

# Battery swap
python tools/swap.py             # the two-arm battery swap, twice, with its checks and a GIF replay
python tools/live.py             # the battery swap live in a browser dashboard you can change while it runs

# Needle insertion (after cargo build --release)
python tools/thread_run.py scenarios/thread/nominal.toml --twice    # one run twice: checks and hashes
python tools/thread_run.py scenarios/thread/*.toml --twice --jobs 4  # nominal and the eight faults
```

Setup, once:
- Rust stable. On Windows, use the MSVC toolchain.
- The MuJoCo 4.1.0 C release, unpacked, with `MUJOCO_DIR` pointing at it and its `bin/` on `PATH`.
- Python 3.12, then `pip install -r tools/requirements.txt -r tools/requirements-viz.txt`. The second file is needed only for the replay and the viewer.

`--offline` needs only the Python packages. Under the hood: `cargo build --release`, then `python tools/run.py <scenario.toml> --twice` starts the sim, then the robot, on a free local port, checks each run against its scenario and compares the two hashes. `tools/run.py` and `swap` take `--fidelity ideal` to run the arm joints on the original rigid model instead of the default high-fidelity one (see [Fidelity](#fidelity)).

## Architecture

```
 scenario.toml ──► sim (Rust process)                         robot (Rust process, tokio)
                   MuJoCo physics, 0.25 ms step                 controller: state machine,
                   device models: encoders, drives,             kinematics, motion control,
                   force/torque sensor, socket tracker          fault detection
                   fault injection                              │
                   sim clock (owns time)                        │ hal traits only
                   gRPC server  ◄──── HardwareBus.Cycle ────►  gRPC bus client
                   │                (one Command ⇄ one SensorFrame per 2 ms)
                   ▼
                   run.mcap (commands, sensor frames, truth, events)
                   │
                   ▼
 tools/ (Python): checks against the scenario criteria, plots, HTML report, seed sweeps, determinism hash, log → scenario
```

![The cell: UR10e arm, gripper and payload entering the socket's rails](docs/images/cell.png)

*The cell 4 s into a nominal run, the payload 119 mm into the socket's zero-clearance rails. Made with `python tools/stills.py results/nominal/1 --time 4.0 --out docs/images`.*

- **Robot.** `crates/robot` and `crates/controller` reach hardware only through the `hal` traits (`crates/hal`): encoders, motor drives, force/torque sensor, socket tracker, diagnostics, a clock and the bus cycle. The controller is a pure `step(time, inputs) -> (command, status)`, with states Approach → Align → Insert → Done, or SafeStop.
- **Motion.** Each cycle the controller turns the wanted plug-tip motion into six joint speeds with the arm's Jacobian (damped least squares, `crates/controller/src/kinematics.rs`). Each simulated drive then follows its joint's speed: at high fidelity with position and velocity loops on its own motor encoder at 8 kHz, at ideal fidelity with a velocity loop on the true speed.
- **Lockstep.** The sim owns time. Each 2 ms cycle the robot sends one command; the sim applies it, steps physics 8 × 0.25 ms (4 × 0.5 ms at ideal fidelity) and answers with one sensor frame stamped with sim time. The robot never reads the OS clock, so runs are repeatable and faster than real time.
- **MuJoCo from Rust.** bindgen bindings, with all `unsafe` in `crates/sim/src/mujoco/`. Safe `Model` and `Data` types free themselves on `Drop`.
- **Telemetry.** Every message is logged to MCAP (protobuf) with `log_time` = sim time.

![The six joints and the axis each turns about](docs/images/arm-joints.png)

*The six joints at the same moment, each with the axis it turns about (same command as above).*

More: [docs/architecture.md](docs/architecture.md), with diagrams of the processes, one 2 ms cycle, the controller's states and the fidelity switch, and the scenario format in [docs/scenario-format.md](docs/scenario-format.md).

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

![Sweep report: every scenario passes](docs/images/report.png)

*The verdict table of the sweep report (`python tools/report.py out/final --sweep`, then `out/final/report.html`).*

![Every metric of every run against its limit](docs/images/sweep-distributions.png)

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

![Stuck joint: detected, backed out, held still](results/fault_stuck_joint/1/replay.gif)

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

The arm joints run on one of two device models. Pick one with `[fidelity] mode` in `models/robot.toml`, `fidelity = ...` in a scenario, or `--fidelity` on `tools/run.py` and `swap`.
- `ideal`: the original model. A PI velocity loop on the true joint speed sends torque straight to a rigid MuJoCo joint. Physics step 0.5 ms. It repeats the runs from before the switch bit for bit.
- `high`, the default: each joint is a motor with a current loop and a voltage limit, behind a flexible gear with friction. The drive runs position and velocity loops at 8 kHz on its own 17-bit motor encoder, and each new command reaches it a seeded 0.5 to 1.0 ms late. Physics step 0.25 ms.

Only the UR10e joint speed limits come from the datasheet. Every other value is an assumption; [docs/fidelity.md](docs/fidelity.md) gives each with its reason, and actuator-level checks of friction, stiffness, step response, the torque-speed line and gravity hold.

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

Found by the high model, each with its runs and numbers in [docs/fidelity.md](docs/fidelity.md#found-by-higher-fidelity):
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

A failed insertion logged on the robot becomes a scenario, the sim reproduces it, the controller is fixed, and the scenario stays in CI as a regression test. [docs/repro-loop.md](docs/repro-loop.md) walks the loop with its commands for a rail jam, bug 6.

The "field log" holds only what a robot records, `/bus/command` and `/bus/sensors`; the sim's ground truth is dropped. `tools/repro.py` fits the socket pose and motion, start pose and sensor noise from it. Friction is not in the log, so it is an assumption, stated there.

| Run | Ends | Peak push | Peak side load |
|---|---|---|---|
| Field log (controller before the fix) | `insert_timeout` at 7.61 s | 66 N | 96 N |
| Reproduction from the log, 8 seeds | 8 of 8 `insert_timeout` | 65-81 N | 98-158 N |
| Same scenario, fixed controller | 8 of 8 seated | 43-46 N | 35-40 N |

These runs predate the fidelity switch, so they are at what is now ideal fidelity. The regression scenario itself, `scenarios/regressions/rail_jam.toml`, now runs at high fidelity in CI and in the sweep above.

![Rail jam: field log, reproduction, fix](docs/images/rail_jam.png)

## Bugs found

[docs/bugs.md](docs/bugs.md) lists twelve, each with symptom, cause and fix. All were found by running the robot against the sim: seed sweeps, the nightly run, or plots. Bug 11 was in the simulator itself. Seven more came from running the high-fidelity model; see [Fidelity](#fidelity).
- **The problem.** The wrist force sensor could not feel the connector: MuJoCo's force sensor does not see forces applied in joint space. So the robot pushed blind, overshot the seat and pulled the plug back out with up to 21.9 N.
- **The fix.** The connector force is now applied as a body force.
- **The evidence.** A unit test that failed before the fix and passes after it, a new criterion (seated pull ≤ 15 N), and the worst seed kept as `scenarios/regressions/seated_pull.toml`.

![Seated pull before and after the sensor fix](docs/images/seated-pull-before-after.png)

## What is simulated, and what is not

| Simulated (in the code) | How |
|---|---|
| Arm rigid-body dynamics | MuJoCo 4.1.0. UR10e model from MuJoCo Menagerie, with its link offsets set to the DH table in `models/robot.toml`. 0.25 ms step (0.5 ms at ideal fidelity) |
| Joint drives, high fidelity (default) | Two masses per joint: the motor side, integrated in Rust, and the MuJoCo link, joined by the gear's spring and damper. A motor with torque constant and winding resistance on a 48 V bus, a 0.1 ms current loop, peak current and back-EMF: a torque-speed line. Friction at the output: Coulomb, a Stribeck peak, viscous and a load-dependent part. Position and velocity loops at 8 kHz on a 17-bit motor encoder, with friction feedforward and anti-windup. Drives off: the brake holds the motor and the link hangs on the gear spring |
| Joint drives, ideal fidelity | Per joint: PI velocity loop on the true speed and torque saturation at the rated torque, on a rigid joint. Drives off means high joint damping, a brake model |
| Encoders | On each joint output: 2^20 counts per revolution (quantisation), 1 count of noise, dropout (invalid or frozen counts). At high fidelity each drive also reads its own motor encoder |
| Wrist force/torque sensor | MuJoCo force/torque sensor at the flange, plus bias, noise and latency |
| Socket tracker | 100 Hz pose of the socket mouth, with noise and latency |
| Contact | MuJoCo soft contacts: the payload in zero-clearance rails with lead-ins, and a debris object for the jam |
| Connector | Analytic sliding force (34 N at the seat, smoothed below 2 mm/s), applied as a body force |
| Moving target | Socket on a sprung, damped carrier. Its anchor moves by a sum of sines: breathing 2 mm at 0.25 Hz, heartbeat 0.5 mm at 1.2 Hz |
| Bus | Lost commands (the drive keeps the last one), lost frames, sensor latency spikes. At high fidelity each new command reaches the drives a seeded 0.5 to 1.0 ms into its period |

**Not simulated:**
- Real-time behaviour: there is no OS scheduling and no wall clock, and lockstep hides jitter. Latency is injected as modelled delays, and at high fidelity as a seeded command delay of whole physics steps.
- A real fieldbus. gRPC carries the contents a cyclic process image would, but none of a fieldbus's timing, protocol or error handling.
- Motor heating, gear backlash, torque ripple and cable forces.
- The brake's engagement time (it holds at once by default; `brake_delay_s` sets a delay) and sensor drift.
- Measured parameters. Friction, gear stiffness and damping, motor constants and contact stiffness are assumptions, some randomised within ranges, none fitted to hardware.
- Firmware. The drive loops are modelled at 8 kHz, but no drive or sensor firmware runs. The robot program is the software under test.

## Known limits

- **Stopped arms in a moving socket.**
  - What happens: after a fault with the plug inside the socket, a healthy arm rides the socket. An impaired arm (stuck joint, torque limit) holds still, and a braked arm (encoder dropout) cannot move. The breathing socket then pushes on the stopped arm through the zero-clearance rails.
  - How large, `final_side_load_n` p95 (max) over 200 seeds in the sweep above: 181 N (217 N) for a stuck joint, 157 N (170 N) for a torque limit, 77 N (87 N) with the brakes on. At ideal fidelity the same seeds give 159 N (171 N), 129 N (139 N) and 501 N (542 N) (`python tools/run.py scenarios/fault_stuck_joint.toml scenarios/fault_torque_limit.toml scenarios/fault_encoder_dropout.toml --seeds 200 --jobs 4 --fidelity ideal`, then `tools/sweep.py`). At high fidelity the brake holds the motor and the link hangs on its gear spring; at ideal fidelity a large viscous lock holds the link ([docs/fidelity.md](docs/fidelity.md), item 7).
  - Status: the checks do not limit side load in fault scenarios. The next step is a compliant safe state that gives way on the joints that still work.
- **Final position error margin.** At high fidelity the worst nominal seed ends 0.48 mm from the seat against the 0.5 mm limit (0.49 mm on `rail_jam`). The limit was not changed; [docs/fidelity.md](docs/fidelity.md) says which assumed drive values this margin depends on.
- **Seated pull.** After the sensor fix, the Done hold still returns the plug to the seat point and pulls it with up to 10.8 N over the nominal seeds, now felt by the robot. Two other holds were tried and were worse; see bug 11.
- **The model has not been checked against hardware.** The kinematics match: `crates/sim/tests/kinematics.rs` compares the robot's Rust kinematics with MuJoCo at 100 random joint vectors, to 1e-9. Friction, gear stiffness and damping, motor constants, contact stiffness and noise levels are assumed.
- **Ports.** `tools/run.py` picks free ports from 8300, `tools/thread_run.py` from 8350. Two sweeps at once on one machine need different `--first-port` values.

## Extension: two-arm battery swap

![Battery swap: arm A holds the drone, arm B swaps the battery, the drone takes off](results/swap/replay.gif)

*The whole swap, seed 1 (`results/swap/replay.gif`, made by `python tools/swap.py`; a full-HD close-camera video is [`results/swap/two-arm-swap.mp4`](results/swap/two-arm-swap.mp4)). Both were saved from the ideal cell (hash `2921cdb7cbc6`), before the high-fidelity cell existed. The inset follows the latch button: pressed to release the depleted battery, then the tick as the charged one latches.*

![Swap cell layout: two arms, swap station, charging rack and takeoff pad](docs/images/swap_layout.png)

A second cell has two UR10e arms swap the battery of a generic 2 kg quadcopter:

1. Arm A picks the drone and holds it at the swap station.
2. Arm B presses the latch button, slides the depleted battery out along the bay rails and puts it in a charging rack.
3. Arm B takes the charged battery and slides it in until the button ticks into its notch.
4. Arm A sets the drone on the pad, and it takes off on four rotor thrusts.

It reuses this project's drive models and Jacobian kinematics in one deterministic process (`crates/swap`). `swap --live` streams the same run as JSON lines for a dashboard. The steps, checks, simplifications and numbers are in [docs/battery-swap.md](docs/battery-swap.md).

The fidelity switch picks the cell as well as the drives:
- `high`, the default (`models/swap_cell_high.xml`): only the friction of the rubber pads holds the drone or a battery, the latch is a sprung button whose tooth snaps into a notch behind a lip, and a battery charges on a CC-CV curve only while it presses the charger contacts. The controllers read encoder models, and each wrist has a force/torque sensor model. Physics step 0.25 ms.
- `ideal` (`models/swap_cell.xml`): welds for the grasps and the latch, a charge that rises 1 %/s in a slot, true joint states. Physics step 0.5 ms.

```
cargo build --release -p swap
target/release/swap --seed 1 --out out/swap/run1
target/release/swap --seed 1 --out out/swap/run2
python tools/swap_check.py out/swap/run1/summary.json out/swap/run2/summary.json
target/release/swap --seed 1 --fidelity ideal --out out/swap/ideal1
```

Seed 1 at high fidelity:

- all eight steps in 104.0 s of sim time (35 s of wall time, 3.0 times real time);
- no contact between the two arms, no drop;
- peak button force 17.0 N (limit 30 N), peak drone contact 51.7 N (limit 120 N);
- tracking error 1.20 mm at most (limit 10 mm), joint following error 1.95 mrad (limit 10 mrad);
- the depleted battery rests 1.04 mm from its slot (limit 3 mm) and charges at 5 A;
- the drone climbs 1.0 m;
- both runs give the hash `4c0d57c2c84e`.

At ideal fidelity seed 1 gives `2921cdb7cbc6`, as before the switch, in 5.7 s of wall time.

Seeds 1 to 200 at high fidelity (`python tools/swap_sweep.py --seeds 1-200 --jobs 4`, 36 min on the development PC). Each seed moves the drone's arrival by up to 3 mm and 1 degree and draws its own sensor noise and command delays. All 200 runs finish all eight steps (the drone is up by 103.9 to 104.0 s), leave the charged battery latched in the drone, and pass every check:

| Check | Limit | Min | Max |
|---|---|---|---|
| Peak button force (N) | 30 | 16.96 | 19.40 |
| Peak drone contact (N) | 120 | 50.88 | 57.95 |
| Tracking error, max (mm) | 10 | 1.19 | 1.22 |
| Joint following error, max (mrad) | 10 | 1.93 | 1.96 |
| Release gap over the pad (mm) | 5 | 0.41 | 0.41 |
| Depleted battery off its slot (mm) | 3 | 1.04 | 1.04 |
| Drone climb (m) | at least 0.5 | 1.0 | 1.0 |
| Contacts between the arms | 0 | 0 | 0 |
| Drone drops | 0 | 0 | 0 |

## Live dashboard

`python tools/live.py` runs the battery-swap cell live and opens a browser screen on it: the MuJoCo 3D view, both arms' joint torques, tip tracking errors, forces, latch button travel and battery charge as scrolling charts against their limits, the checks and the event log. Parameters, faults, pause, sim speed and restart change the run while it plays. `python tools/live.py --mock` runs it on a built-in mock of the protocol. `python tools/swap.py` runs the swap twice, checks the two runs are identical, prints the steps and checks and renders a GIF replay (`--offline` shows the saved one in `results/swap/`). More: [docs/live-dashboard.md](docs/live-dashboard.md).

![Live dashboard: 3D view, telemetry against limits, checks, events and controls](docs/images/live-dashboard.png)

## Extension: needle insertion into moving tissue

![Needle insertion, seed 1: the stage places six threads while the tissue moves](results/thread/replay.gif)

*Nominal seed 1 (`results/thread/replay.gif`, made by `python tools/thread_replay.py out/thread/thread_nominal/1/run.mcap results/thread/replay.gif`).*

A third cell puts flexible threads, one at a time, on a 40 µm needle into a 4 × 4 mm patch of soft tissue that moves with the heartbeat and breathing. Each thread must reach a planned depth of 400 to 800 µm at a planned site, clear of surface vessels, and the needle must never stay in moving tissue when something goes wrong. It has the same design as the plug insertion: `thread_sim` and `thread_robot` run in lockstep every 2 ms over their own gRPC bus (`ThreadBus`, `proto/thread/v1/thread.proto`), and the controller reaches the hardware only through the `hal::thread` traits.

- **Stage.** Five servoed axes: X and Y pick the site, Z holds the head, a light fine stage W moves along the needle, and P holds and lets go of the thread. Each runs the PI drive model; the arm fidelity switch does not apply to this cell.
- **Moving tissue.** The surface moves with a heartbeat (60 to 90 per minute, 40 to 150 µm peak to peak) and breathing (12 to 18 per minute, 80 to 300 µm). Every cycle draws its own period and amplitude.
- **Depth sensor.** An OCT-like sensor beside the needle reads the gap to the surface at 250 Hz, 12 ms late, with 1.5 µm noise. A camera gives the target and vessel map and the tissue's sideways shift.
- **Prediction ahead of the motion.** For the first 6 s the robot only watches. A fit of the heart and breathing harmonics then starts a Kalman filter, which the controller reads 3.5 ms ahead of now. That cancels the sensor's latency and the loop delay.
- **Quiet-phase gate.** At 300 µm over the target, insertion starts only when the predicted surface speed over the coming insertion is no worse than the median over the next 1.2 heartbeats.
- **Needle and tissue.** The tissue dimples under the tip, is punctured, then slides along the needle with cutting force and friction. Targets within 60 µm of a mapped vessel wall are dropped.

Results from [docs/thread-insertion.md](docs/thread-insertion.md), which gives every command; on Windows. Nominal seed 1 places six of six threads with depth errors from -1.7 to 3.4 µm and lateral errors from 1.3 to 2.1 µm, peak needle force 1.77 mN, hash `6b40979ebea7` on both runs. The cell's code did not change in the fidelity merge: `python tools/thread_run.py scenarios/thread/nominal.toml --twice` gives the same hash at `e1d26b4`.

The prediction ablation: the same 200 nominal seeds with three kinds of motion compensation. `delayed` uses the same model at its newest sample, so it does not look ahead; `none` uses the mean surface height, with no gate and no sideways tracking.

| 200 seeds | predict | delayed | none |
|---|---|---|---|
| Runs passing every criterion | 197 | 194 | 0 |
| Threads placed, of 1,200 | 1,188 | 1,184 | 1,044 |
| Depth error, p95 / max (µm) | 11.4 / 27.5 | 20.3 / 35.5 | 117.1 / 182.7 |
| Lateral error, p95 / max (µm) | 2.7 / 4.1 | 6.5 / 12.2 | 17.8 / 33.4 |
| Surface speed at puncture, p95 (µm/s) | 311 | 736 | 794 |
| Tracking error RMS, mean (µm) | 1.6 | 5.5 | 69.9 |

The three `predict` runs that fail are false `motion_anomaly` stops: no fault was injected, and the needle came out safely.

Faults, each over 20 seeds. Every run ends with the needle out and the right fault named.

| Fault | How it is seen | Detection, median / max (ms) | Pass all criteria |
|---|---|---|---|
| depth sensor drops out | no depth sample for 12 ms | 27 / 31 | 20 of 20 |
| depth samples 40 ms late | sample time going back, or the newest sample over 25 ms old | 1 / 1 | 20 of 20 |
| early heartbeat | motion off the model's prediction: `motion_anomaly` | 359 / 419 | 20 of 20 |
| motion surge | the same | 188 / 253 | 18 of 20 |
| needle stuck in tissue | a pull over 2.5 mN while retracting | 43 / 70 | 20 of 20 |
| thread not released | the camera does not see it placed within 0.25 s | 561 / 617 | 20 of 20 |
| encoder glitch on W | an encoder step off what was commanded | 1 / 2 | 20 of 20 |
| vessel found late | a new map puts the target within 60 µm of a vessel | 56 / 69 | 20 of 20 |

In the two surge runs that fail, a thread placed while the surge was building is out of tolerance: the surge is caught as it grows, not before.

Limitations, as the doc states them:
- Every parameter is an assumption with a range chosen against public literature. None is a measurement.
- The tissue is one-dimensional along the needle. There is no tissue mass, no needle bending and no thread mechanics beyond holding or letting go, and the patch moves as a rigid body apart from the dimple.
- The motion is two periodic trains with variability. A recorded trace can replace it.
- The anomaly check stops about 1.5 % of nominal runs with no fault present, and cannot tell an early beat from a surge.
- The camera's tracking and vessel map are given with noise, not simulated from images.
- `tools/correlate.py` fits the model to a robot log, but it has only been run against a simulated bench.

## CI

- **On every push** (`.github/workflows/ci.yml`), about 5 minutes in all (run 49731653237 at `e1d26b4`):
  - `lint`: `cargo fmt --check`, `cargo clippy -D warnings`.
  - `test` (Linux): `cargo test`, the Python tests, the battery swap twice at each fidelity with its checks, then the smoke suite: every scenario twice with the hash compared and the criteria checked, and once more at ideal fidelity. The tables go to the job summary and the HTML report is an artifact.
  - `windows`: the battery swap and both smoke suites on Windows.
  - `cross-platform`: the Linux vs Windows comparison above, at each fidelity.
  - `thread`: every needle-insertion scenario twice with the hashes compared, a 20-seed nominal sweep of which 90 % must pass, and the model fit against a bench run with hidden parameters.
- **Bazel** (`.github/workflows/bazel.yml`): `bazel build //...` and `bazel test //...` with rules_rust and rules_python, Linux only, versions pinned in `MODULE.bazel`. Cargo stays the source of truth for Rust dependencies, and works on Windows. Bazel uses Rust 1.99.1, the newest rules_rust supports; cargo CI uses stable.
- **Nightly** (`.github/workflows/nightly.yml`): every insertion scenario at 200 seeds with the coverage matrix and the distributions; the battery swap over 20 seeds; the physics checks of [docs/fidelity-checks.md](docs/fidelity-checks.md).

## Layout

| Path | What |
|---|---|
| `proto/insertion/v1/hal.proto` | Bus messages and logged records |
| `proto/thread/v1/thread.proto` | The needle-insertion cell's bus |
| `crates/hal` | HAL traits and data types; `hal::thread` for the needle-insertion cell |
| `crates/controller` | The pure controller: states, kinematics, motion, fault detection |
| `crates/robot` | Robot process: gRPC bus client and the control loop |
| `crates/sim` | Sim process: MuJoCo FFI, cell, devices at both fidelities, faults, lockstep server, MCAP |
| `crates/swap` | Two-arm battery swap: cell, sequence, checks, live mode ([docs/battery-swap.md](docs/battery-swap.md)) |
| `crates/thread_sim`, `crates/thread_robot` | Needle insertion: tissue and sensor models, and the controller with its motion prediction ([docs/thread-insertion.md](docs/thread-insertion.md)) |
| `models/` | Cell MJCFs (insertion, swap at both fidelities, needle stage), UR10e meshes, `robot.toml` (every threshold and drive parameter, with its reason), `thread_robot.toml` |
| `scenarios/` | Nominal, six faults, a jam; `regressions/` from bugs; `thread/` for the needle-insertion cell |
| `tools/` | Run, check, hash, sweep, detection times, cross-platform comparison, repro, report, replay, demo, fidelity checks, swap sweeps, needle-insertion runs, report and model fit |
| `results/` | Precomputed demo outputs |

## How this was built

Designed and directed by Mohamed Azouz; implemented with AI coding agents.
- **Contracts first.** I wrote the interfaces before any implementation and froze them: the wire protocol (`proto/`), the HAL traits (`crates/hal`), the scenario format and the architecture (`docs/`).
- **Parallel work against the contracts.** Agents built the sim, the robot software, the tools and CI, Bazel, the demo and the repro loop on separate branches. A change to a contract had to be named in the hand-back report.
- **Later cells.** The battery swap and its dashboard, the high-fidelity drives and the needle-insertion cell were built the same way: contracts first, each on its own branch, behind the same gates. The high model's findings are in [docs/fidelity.md](docs/fidelity.md).
- **Gates before every merge:**
  - tests first for the controller and the HAL;
  - `cargo fmt --check` and `cargo clippy -D warnings`;
  - all Rust and Python tests;
  - the end-to-end smoke suite with the determinism check.
- **Review on merge.** I merged after reading each report and rerunning the tests. Bigger questions went to seed sweeps and plots; that is how the bugs in `docs/bugs.md` were found, one of them in the simulator itself (bug 11).
- **Numbers.** Every number in this README comes from a command shown next to it, or from a linked doc that shows its command.

## Licence

MIT for this repository ([LICENSE](LICENSE)). Third-party components and their licences: [THIRD_PARTY.md](THIRD_PARTY.md).
