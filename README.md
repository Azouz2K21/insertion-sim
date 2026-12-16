# insertion-sim

A simulation test bench for a force-limited robotic insertion into a moving target. The robot software (Rust, tokio) runs unchanged against simulated hardware (MuJoCo physics plus device models), over the same kind of cyclic bus interface a hardware driver gives it. Every run is deterministic, recorded and checked automatically, and CI runs the whole thing on every push.

![One insertion: MuJoCo replay beside its telemetry](results/nominal/1/replay.gif)

*One nominal insertion (`results/nominal/1/replay.gif`, made by `python tools/make_results.py`). Shown beside the 3D view: axial force against the 136 N limit, depth to the 229 mm seat, tracking error against the moving socket, and the controller state.*

## Run it

```
python tools/demo.py             # build, run nominal and a stuck-joint fault twice each, open the report, print a summary
python tools/demo.py --offline   # no build, no runs: show the precomputed results in results/
python tools/viewer.py results/nominal/1   # replay a run in the interactive MuJoCo viewer
python tools/swap.py             # the two-arm battery swap, twice, with its checks and a GIF replay
python tools/live.py             # the battery swap live in a browser dashboard you can change while it runs
```

Setup, once:
- Rust stable. On Windows, use the MSVC toolchain.
- The MuJoCo 4.1.0 C release, unpacked, with `MUJOCO_DIR` pointing at it and its `bin/` on `PATH`.
- Python 3.12, then `pip install -r tools/requirements.txt -r tools/requirements-viz.txt`. The second file is needed only for the replay and the viewer.

`--offline` needs only the Python packages. Under the hood: `cargo build --release`, then `python tools/run.py <scenario.toml> --twice` starts the sim, then the robot, on a free local port, checks each run against its scenario and compares the two hashes.

## Architecture

```
 scenario.toml ──► sim (Rust process)                         robot (Rust process, tokio)
                   MuJoCo physics, 0.5 ms step                  controller: state machine,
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
- **Motion.** Each cycle the controller turns the wanted plug-tip motion into six joint speeds with the arm's Jacobian (damped least squares, `crates/controller/src/kinematics.rs`). Each simulated drive then runs its own velocity loop to reach its joint's speed.
- **Lockstep.** The sim owns time. Each 2 ms cycle the robot sends one command; the sim applies it, steps physics 4 × 0.5 ms and answers with one sensor frame stamped with sim time. The robot never reads the OS clock, so runs are repeatable and faster than real time.
- **MuJoCo from Rust.** bindgen bindings, with all `unsafe` in `crates/sim/src/mujoco/`. Safe `Model` and `Data` types free themselves on `Drop`.
- **Telemetry.** Every message is logged to MCAP (protobuf) with `log_time` = sim time.

![The six joints and the axis each turns about](docs/images/arm-joints.png)

*The six joints at the same moment, each with the axis it turns about (same command as above).*

More: [docs/architecture.md](docs/architecture.md), and the scenario format in [docs/scenario-format.md](docs/scenario-format.md).

## Results

All numbers below come from the commands shown, run on the development PC (Windows 11, 16 threads) at commit `991b17a` unless noted. The sim and robot code have not changed since.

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
| Peak push (N) | 41.0 | 49.9 | 54.9 | 136 |
| Insertion time (s) | 4.67 | 4.74 | 4.76 | 7.5 |
| Final position error (mm) | 0.11 | 0.29 | 0.43 | 0.5 |
| Misalignment (deg) | 0.007 | 0.018 | 0.023 | 1.0 |
| Tracking error against the moving socket, RMS (mm) | 0.17 | 0.19 | 0.21 | 1.0 |
| Tracking error, max (mm) | 0.54 | 0.78 | 0.87 | 2.0 |
| Pull on the seated plug (N) | 4.1 | 7.9 | 9.9 | 15 |

![Stuck joint: detected, backed out, held still](results/fault_stuck_joint/1/replay.gif)

*A stuck elbow joint at 3.0 s: the robot names the fault, enters SafeStop, backs out until the force is gone and holds still (`results/fault_stuck_joint/1/replay.gif`, made by `python tools/make_results.py`).*

Fault detection, from fault start to the first SafeStop command. 0 ms means caught in the same 2 ms cycle.

| Fault | Median | p95 | Max | Safe state |
|---|---|---|---|---|
| encoder_dropout | 0 ms | 0 ms | 0 ms | drives off, brakes on: a joint can no longer be measured |
| latency_spike | 0 ms | 0 ms | 0 ms | stop; inside the socket, ride it and give way to contact |
| message_loss | 6 ms | 6 ms | 6 ms | stop; inside the socket, ride it and give way to contact |
| ft_bias | 12 ms | 12 ms | 12 ms | stop (injected before contact) |
| stuck_joint | 22 ms | 38 ms | 60 ms | stop, back out until unloaded, hold still (arm impaired) |
| torque_limit | 50 ms | 50 ms | 50 ms | stop, back out until unloaded, hold still (arm impaired) |
| jam (debris) | timeout at 6.0 s | | | pull the plug out riding the socket, stop clear of the mouth |

**Speed.**

| Measure | Value | Command |
|---|---|---|
| Real-time factor, one nominal run | 9.8 (median of 200, 4 runs in parallel) | the sweep above (`real_time_factor` in each `summary.json`) |
| Insertions per minute, 4 parallel runs | 226 (200 in 53 s) | `python tools/run.py scenarios/nominal.toml --seeds 200 --jobs 4` |
| Insertions per minute, one at a time | 71 (20 in 17 s) | `python tools/run.py scenarios/nominal.toml --seeds 20 --jobs 1` |
| Whole sweep, 2,000 runs | 434 s | the sweep above |

**Linux.** The same 2,000-run sweep passes in the GitHub nightly (run 49681762853 at `991b17a`).

## Determinism

Every scenario runs twice in CI, on Linux and on Windows. On each platform the two runs must give the same hash, so runs are **bit for bit on the same build and platform**. `tools/dethash.py` hashes the decoded messages in sim-time order (channel, `log_time`, deterministic protobuf bytes), not the MCAP file, so writer metadata cannot cause a false mismatch. A mismatch fails the build, and `python tools/dethash.py --compare A B` prints the first differing message.

**Across platforms the hashes differ, as expected:** the compiler and the libm math functions differ in the last bits. So the CI job `cross-platform` compares the Linux and Windows runs with `python tools/xplat.py <linux-out> <windows-out>`:
- outcome, final controller state and fault must be equal;
- each metric must agree within an absolute tolerance written in `tools/xplat.py`: push and seated pull 0.1 N, insertion time 0.002 s (one control period), final position error and tracking 0.01 mm, misalignment 0.001°, side load 0.4 N;
- a metric without a tolerance fails the comparison.

Over the ten smoke scenarios the largest measured differences are 1.4e-9 N push, 0 s insertion time, 1e-5 mm final position error, 1.2e-6° misalignment, 4e-11 mm tracking and 1.2e-4 N side load (CI run 49683752047).

Local check: `python tools/run.py scenarios/*.toml scenarios/regressions/*.toml --twice --jobs 4` matches 10 of 10.

## Reproducing a field failure

A failed insertion logged on the robot becomes a scenario, the sim reproduces it, the controller is fixed, and the scenario stays in CI as a regression test. [docs/repro-loop.md](docs/repro-loop.md) walks the loop with its commands for a rail jam, bug 6.

The "field log" holds only what a robot records, `/bus/command` and `/bus/sensors`; the sim's ground truth is dropped. `tools/repro.py` fits the socket pose and motion, start pose and sensor noise from it. Friction is not in the log, so it is an assumption, stated there.

| Run | Ends | Peak push | Peak side load |
|---|---|---|---|
| Field log (controller before the fix) | `insert_timeout` at 7.61 s | 66 N | 96 N |
| Reproduction from the log, 8 seeds | 8 of 8 `insert_timeout` | 65-81 N | 98-158 N |
| Same scenario, fixed controller | 8 of 8 seated | 43-46 N | 35-40 N |

![Rail jam: field log, reproduction, fix](docs/images/rail_jam.png)

## Bugs found

[docs/bugs.md](docs/bugs.md) lists twelve, each with symptom, cause and fix. All were found by running the robot against the sim: seed sweeps, the nightly run, or plots. Bug 11 was in the simulator itself.
- **The problem.** The wrist force sensor could not feel the connector: MuJoCo's force sensor does not see forces applied in joint space. So the robot pushed blind, overshot the seat and pulled the plug back out with up to 21.9 N.
- **The fix.** The connector force is now applied as a body force.
- **The evidence.** A unit test that failed before the fix and passes after it, a new criterion (seated pull ≤ 15 N), and the worst seed kept as `scenarios/regressions/seated_pull.toml`.

![Seated pull before and after the sensor fix](docs/images/seated-pull-before-after.png)

## What is simulated, and what is not

| Simulated (in the code) | How |
|---|---|
| Arm rigid-body dynamics | MuJoCo 4.1.0. UR10e model from MuJoCo Menagerie, with its link offsets set to the DH table in `models/robot.toml`. 0.5 ms step |
| Joint drives | Per joint: PI velocity loop and torque saturation at the rated torque. Drives off means high joint damping, a brake model |
| Encoders | 2^20 counts per revolution (quantisation), 1 count of noise, dropout (invalid or frozen counts) |
| Wrist force/torque sensor | MuJoCo force/torque sensor at the flange, plus bias, noise and latency |
| Socket tracker | 100 Hz pose of the socket mouth, with noise and latency |
| Contact | MuJoCo soft contacts: the payload in zero-clearance rails with lead-ins, and a debris object for the jam |
| Connector | Analytic sliding force (34 N at the seat, smoothed below 2 mm/s), applied as a body force |
| Moving target | Socket on a sprung, damped carrier. Its anchor moves by a sum of sines: breathing 2 mm at 0.25 Hz, heartbeat 0.5 mm at 1.2 Hz |
| Bus | Lost commands (the drive keeps the last one), lost frames, sensor latency spikes |

**Not simulated:**
- Real-time behaviour: there is no OS scheduling and no wall clock, and lockstep hides jitter; latency is injected as modelled delays.
- A real fieldbus. gRPC carries the contents a cyclic process image would, but none of a fieldbus's timing, protocol or error handling.
- Motor electrical and thermal dynamics, gear backlash, joint flexibility, cable forces.
- Real brakes (modelled as damping) and sensor drift.
- Measured friction and contact stiffness. They are assumptions, randomised within ranges, not fitted to hardware.
- Firmware. The robot program is the software under test; no drive or sensor firmware runs.

## Known limits

- **Stopped arms in a moving socket.**
  - What happens: after a fault with the plug inside the socket, a healthy arm rides the socket. An impaired arm (stuck joint, torque limit) holds still, and a braked arm (encoder dropout) cannot move. The breathing socket then pushes on the stopped arm through the zero-clearance rails.
  - How large: 159 N p95 for a stuck joint, 129 N p95 for a torque limit, 501 N p95 (542 N max) with the brakes on (`final_side_load_n` in the sweep).
  - Status: the checks do not limit side load in fault scenarios. The next step is a compliant safe state that gives way on the joints that still work.
- **Seated pull.** After the sensor fix, the Done hold still returns the plug to the seat point and pulls it with up to 9.9 N, now felt by the robot. Two other holds were tried and were worse; see bug 11.
- **The model is not validated against hardware.** The kinematics match: `crates/sim/tests/kinematics.rs` compares the robot's Rust kinematics with MuJoCo at 100 random joint vectors, to 1e-9. Friction, contact stiffness and noise levels are assumed.
- **Ports.** `tools/run.py` picks free ports from 8300. Two sweeps at once on one machine need different `--first-port` values.

## Extension: two-arm battery swap

![Battery swap: arm A holds the drone, arm B swaps the battery, the drone takes off](results/swap/replay.gif)

*The whole swap, seed 1 (`results/swap/replay.gif`, made by `python tools/swap.py`; a full-HD close-camera video is [`results/swap/two-arm-swap.mp4`](results/swap/two-arm-swap.mp4)). The inset follows the latch button: pressed to release the depleted battery, then the tick as the charged one latches.*

![Swap cell layout: two arms, swap station, charging rack and takeoff pad](docs/images/swap_layout.png)

A second cell, `models/swap_cell.xml`, has two UR10e arms swap the battery of a generic 2 kg quadcopter:

1. Arm A picks the drone and holds it at the swap station.
2. Arm B presses the latch button, slides the depleted battery out along the bay rails and puts it in a charging rack.
3. Arm B takes the charged battery and slides it in until the button ticks into its notch.
4. Arm A sets the drone on the pad, and it takes off on four rotor thrusts.

It reuses this project's drive model and Jacobian kinematics in one deterministic process (`crates/swap`). `swap --live` streams the same run as JSON lines for a dashboard. The steps, checks, simplifications and numbers are in [docs/battery-swap.md](docs/battery-swap.md).

```
cargo build --release -p swap
target/release/swap --seed 1 --out out/swap/run1
target/release/swap --seed 1 --out out/swap/run2
python tools/swap_check.py out/swap/run1/summary.json out/swap/run2/summary.json
```

Seed 1 results:

- all eight steps in 105.7 s of sim time (5.7 s of wall time);
- no contact between the two arms;
- peak button force 24.5 N (limit 30 N);
- the drone climbs 1.0 m;
- both runs give the hash `2921cdb7cbc6`.

## Live dashboard

`python tools/live.py` runs the battery-swap cell live and opens a browser screen on it: the MuJoCo 3D view, both arms' joint torques, tip tracking errors, forces, latch button travel and battery charge as scrolling charts against their limits, the checks and the event log. Parameters, faults, pause, sim speed and restart change the run while it plays. `python tools/live.py --mock` runs it on a built-in mock of the protocol. `python tools/swap.py` runs the swap twice, checks the two runs are identical, prints the steps and checks and renders a GIF replay (`--offline` shows the saved one in `results/swap/`). More: [docs/live-dashboard.md](docs/live-dashboard.md).

![Live dashboard: 3D view, telemetry against limits, checks, events and controls](docs/images/live-dashboard.png)

## CI

- **On every push** (`.github/workflows/ci.yml`), about 2.5 minutes in all (run 49683752047):
  - `lint`: `cargo fmt --check`, `cargo clippy -D warnings`.
  - `test` (Linux): `cargo test`, the Python tests, the battery swap twice with its checks, then the smoke suite: every scenario twice with the hash compared and the criteria checked. The table goes to the job summary and the HTML report is an artifact.
  - `windows`: the same battery swap and smoke suite on Windows.
  - `cross-platform`: the Linux vs Windows comparison above.
- **Bazel** (`.github/workflows/bazel.yml`): `bazel build //...` and `bazel test //...` with rules_rust and rules_python, Linux only, versions pinned in `MODULE.bazel`. Cargo stays the source of truth for Rust dependencies, and works on Windows. Bazel uses Rust 1.99.1, the newest rules_rust supports; cargo CI uses stable.
- **Nightly** (`.github/workflows/nightly.yml`): every scenario at 200 seeds, the coverage matrix and the distributions.

## Layout

| Path | What |
|---|---|
| `proto/insertion/v1/hal.proto` | Bus messages and logged records |
| `crates/hal` | HAL traits and data types |
| `crates/controller` | The pure controller: states, kinematics, motion, fault detection |
| `crates/robot` | Robot process: gRPC bus client and the control loop |
| `crates/sim` | Sim process: MuJoCo FFI, cell, devices, faults, lockstep server, MCAP |
| `crates/swap` | Two-arm battery swap: cell, sequence, checks, live mode ([docs/battery-swap.md](docs/battery-swap.md)) |
| `models/` | Cell MJCF, UR10e meshes, `robot.toml` (every threshold, with its reason) |
| `scenarios/` | Nominal, six faults, a jam; `regressions/` from bugs |
| `tools/` | Run, check, hash, sweep, detection times, cross-platform comparison, repro, report, replay, demo |
| `results/` | Precomputed demo outputs |

## How this was built

Designed and directed by Mohamed Azouz; implemented with AI coding agents.
- **Contracts first.** I wrote the interfaces before any implementation and froze them: the wire protocol (`proto/`), the HAL traits (`crates/hal`), the scenario format and the architecture (`docs/`).
- **Parallel work against the contracts.** Agents built the sim, the robot software, the tools and CI, Bazel, the demo and the repro loop on separate branches. A change to a contract had to be named in the hand-back report.
- **Gates before every merge:**
  - tests first for the controller and the HAL;
  - `cargo fmt --check` and `cargo clippy -D warnings`;
  - all Rust and Python tests;
  - the end-to-end smoke suite with the determinism check.
- **Review on merge.** I merged after reading each report and rerunning the tests. Bigger questions went to seed sweeps and plots; that is how the bugs in `docs/bugs.md` were found, one of them in the simulator itself (bug 11).
- **Numbers.** Every number in this README comes from a command shown next to it.

## Licence

MIT for this repository ([LICENSE](LICENSE)). Third-party components and their licences: [THIRD_PARTY.md](THIRD_PARTY.md).
