# insertion-sim

**A real-time simulation platform for robot control software.** Plug in your controller, your robot model or your test, and run it against physics, sensor, timing and fault models before it touches hardware. The controller talks to the simulator through the same cyclic bus interface a hardware driver gives it, so it runs unchanged against either.

![The platform: plug in a controller, a robot or a test; get checked, repeatable runs](docs/images/platform.svg)

Two cells are built on it, both inserting into a moving target:
- **Plug insertion.** A 6-joint UR10e arm pushes a plug into a socket that moves with breathing and heartbeat motion, under a 136 N force limit, through six injected faults and a jam. 2,000 of 2,000 runs pass.
- **Needle insertion into moving tissue.** A five-axis stage places threads on a 40 µm needle into tissue that moves with the heartbeat and breathing, predicting the surface from a depth sensor that reads 12 ms late. 197 of 200 seeds pass with prediction, 0 of 200 without.

<p>
<img src="results/nominal/1/replay.gif" width="54%" alt="Plug insertion: MuJoCo replay beside its telemetry">
<img src="results/thread/replay.gif" width="44%" alt="Needle insertion: six threads placed while the tissue moves">
</p>

## Why a platform

Robot software is hardest to test where it matters most: contact, timing and faults. On hardware those tests are slow, risky and never quite the same twice. Here:
- **Any fault, on demand.** A stuck joint, a biased force sensor, a lost bus message or a late sensor reading, at a chosen time, from a scenario file.
- **Thousands of runs.** Seeds randomise friction, target pose and motion; a 2,000-run sweep takes under 9 minutes on a desktop PC.
- **Bit-for-bit reruns.** The simulator owns time, so the same seed gives the same run, and a hash proves it. A failure found once can be replayed forever.
- **Real deadlines when you want them.** The same run can be held to the wall clock, so a controller is tested against its 2 ms deadline before it meets a real bus.

## Plug in your own

| You bring | Where it plugs in | In this repo |
|---|---|---|
| A controller, in any language | The gRPC contract `HardwareBus.Cycle` ([`proto/insertion/v1/hal.proto`](proto/insertion/v1/hal.proto)): one `Command` in, one `SensorFrame` out, every 2 ms | [`crates/robot`](crates/robot) (Rust, tokio) and [`examples/python_controller`](examples/python_controller) (Python, about 100 lines, no generated code) |
| A controller in Rust, portable to hardware | The HAL traits ([`crates/hal`](crates/hal)): encoders, drives, force sensor, tracker, clock and bus cycle. A real fieldbus driver implements the same traits | The controller is a pure `step(time, inputs) -> (command, status)` in [`crates/controller`](crates/controller) |
| A robot | An MJCF model, plus device parameters in [`models/robot.toml`](models/robot.toml): drive gains, gear stiffness, friction, encoder counts, sensor noise and latency | [`models/cell.xml`](models/cell.xml), the UR10e from MuJoCo Menagerie |
| A test | A scenario TOML: start pose, target motion, randomisation, faults with their start times, pass criteria ([format](docs/scenario-format.md)) | [`scenarios/`](scenarios): nominal, six faults, a jam, regressions from bugs |
| A check | Python over the run log | [`tools/check.py`](tools/check.py), and the index in [`tools/README.md`](tools/README.md) |

```
python tools/run.py scenarios/nominal.toml --twice              # run, check against the criteria, compare the two hashes
python tools/run.py scenarios/*.toml --seeds 200 --jobs 4       # a sweep
python tools/run.py scenarios/nominal.toml --pace 1             # hold every 2 ms cycle to the wall clock
python examples/python_controller/run.py                        # a Python controller on the same bus
```

## Real time

The simulator has two clocks. In **lockstep**, the default, it steps each 2 ms cycle as soon as the controller answers: eight times faster than real time, for sweeps. With **`--pace 1`** it holds every cycle to the wall clock: the controller gets one real 2 ms period to answer each frame, as on a fieldbus, and the sim measures its response time and counts deadline misses. The run log, and so the hash, is the same either way: seeds 1 to 20 hash identically paced and unpaced.

| At pace 1, on a loaded Windows desktop (not an RTOS) | Response p50 / p99 | Deadline misses |
|---|---|---|
| Rust robot, 20 nominal runs, 74,437 cycles | 133 / 350 µs | 122 (0.16 %) |
| Python controller, 3 runs of 20 s, 30,000 cycles | 276 / 504 µs | 247 (0.82 %) |

![Controller response time at pace 1, against the 2 ms period](docs/images/realtime_response.png)

Both controllers answer within a quarter of the period 99 % of the time; the misses come from rare 2 to 25 ms stalls of a desktop OS, the kind of thing to find before hardware. A miss is counted, not applied, so paced runs stay reproducible; to test how the controller copes with a command that really is lost, inject the `message_loss` fault. The timing faults (lost commands and frames, sensor latency spikes, a seeded command delay) work in both modes. Details and the per-cycle CSV: [docs/realtime.md](docs/realtime.md).

## Architecture

```mermaid
flowchart LR
  subgraph you["What you plug in"]
    C["Controller<br/>Rust robot or any gRPC client"]
    R["Robot<br/>MJCF + robot.toml"]
    S["Test<br/>scenario TOML"]
  end
  subgraph sim["Simulator process, Rust"]
    B["gRPC server<br/>HardwareBus.Cycle"]
    K["Clock<br/>lockstep, or paced"]
    D["Device models<br/>drives, encoders, force sensor,<br/>tracker, delays"]
    F["Fault injection"]
    P["MuJoCo physics<br/>0.25 ms steps"]
  end
  L[("run.mcap<br/>every message, in sim time")]
  T["tools/, Python<br/>checks, hash, sweeps,<br/>reports, replays"]
  C -- "Command: seq, joint speeds" --> B
  B -- "SensorFrame: seq, readings, sim time" --> C
  K --> B
  B --> D --> P
  F --> D
  R --> P
  S --> F
  B --> L --> T
```

- **Lockstep.** The sim owns time. Each 2 ms cycle the controller sends one command; the sim applies it, steps physics 8 × 0.25 ms and answers with one sensor frame stamped with sim time. The robot never reads the OS clock, so runs repeat bit for bit.
- **Robot software.** [`crates/robot`](crates/robot) and [`crates/controller`](crates/controller) reach hardware only through the HAL. States Approach → Align → Insert → Done, or SafeStop from anywhere. Each cycle the arm's Jacobian turns the wanted tool motion into six joint speeds (damped least squares).
- **Devices.** At high fidelity, the default, each joint is a motor with a current loop behind a flexible gear with friction, its drive running position and velocity loops at 8 kHz on its own encoder. An `ideal` rigid model is kept for comparison ([docs/fidelity.md](docs/fidelity.md)).
- **MuJoCo from Rust.** bindgen bindings, with all `unsafe` in [`crates/sim/src/mujoco/`](crates/sim/src/mujoco). Safe `Model` and `Data` types free themselves on `Drop`.
- **Telemetry.** Every message is logged to MCAP (protobuf) with `log_time` = sim time, so any run can be replayed, plotted or hashed.

More: [docs/architecture.md](docs/architecture.md), with the processes, one 2 ms cycle, the controller's states and the fidelity switch.

## Results

All 2,000 runs of the sweep pass: 10 scenarios × 200 seeds at high fidelity, nominal and regressions seated, every fault and the jam ending in a named safe stop with the push under 136 N. Full tables, plots and commands: [docs/results.md](docs/results.md).

| Plug insertion, nominal, 200 seeds | Median | Max | Limit |
|---|---|---|---|
| Peak push (N) | 38.4 | 45.3 | 136 |
| Insertion time (s) | 4.63 | 4.70 | 7.5 |
| Final position error (mm) | 0.12 | 0.48 | 0.5 |
| Tracking error against the moving socket, RMS (mm) | 0.19 | 0.24 | 1.0 |

| Fault, 200 seeds each | Caught after, median (max) | Safe state |
|---|---|---|
| Encoder dropout | 0 ms (0 ms) | drives off, brakes on |
| Latency spike | 0 ms (0 ms) | stop; inside the socket, ride it |
| Message loss | 6 ms (6 ms) | stop; inside the socket, ride it |
| Force-sensor bias | 12 ms (12 ms) | stop |
| Stuck joint | 22 ms (184 ms) | back out until unloaded, hold still |
| Torque limit | 50 ms (50 ms) | back out until unloaded, hold still |

| Needle insertion, 200 seeds | Predict ahead | No compensation |
|---|---|---|
| Runs passing every criterion | 197 | 0 |
| Depth error, p95 (µm) | 11.4 | 117.1 |
| Lateral error, p95 (µm) | 2.7 | 17.8 |

Eight needle faults (sensor dropout, late samples, arrhythmia, motion surge, stuck needle, thread not released, encoder glitch, vessel found late) each end with the needle out and the fault named ([docs/thread-insertion.md](docs/thread-insertion.md)).

What the platform found: twelve bugs, one of them in the simulator itself ([docs/bugs.md](docs/bugs.md)), seven more found by the high-fidelity drive model ([docs/fidelity.md](docs/fidelity.md)), and a field failure reproduced from a robot log and kept as a regression test ([docs/repro-loop.md](docs/repro-loop.md)).

## What is simulated, and what is not

| Simulated | How |
|---|---|
| Arm dynamics | MuJoCo 4.1.0, the UR10e from MuJoCo Menagerie with its link offsets set to the DH table, 0.25 ms steps |
| Joint drives | Motor and current loop on a 48 V bus, flexible gear with friction, position and velocity loops at 8 kHz, torque limits, brakes |
| Sensors | Joint encoders (quantised, noisy, can drop out), wrist force/torque sensor (bias, noise, latency), socket tracker at 100 Hz |
| Contact | MuJoCo soft contact in zero-clearance rails, a connector force, debris for the jam |
| Moving target | Breathing 2 mm at 0.25 Hz and heartbeat 0.5 mm at 1.2 Hz on a sprung carrier; for the needle, tissue that dimples, punctures and slides |
| Bus and timing | Lost commands and frames, sensor latency spikes, a seeded 0.5 to 1.0 ms command delay; with `--pace`, the wall-clock deadline of every cycle |

Not simulated: a real fieldbus's protocol and timing (gRPC carries the same contents), an RTOS (paced runs are soft real time on a desktop OS), motor heating, backlash, cable forces and firmware. The device parameters are assumptions with stated reasons, not fitted to hardware; only the joint speed limits come from the datasheet. Known limits: [docs/results.md](docs/results.md#known-limits).

The pictures add render-only detail: the gripper and module housings, the socket's base plate, back wall and motion stage, the stands and the hall (`tools/dress.py`, `tools/look.py`). They are drawn over the same collision shapes; physics sees only `models/cell.xml`.

## Run it

```
python tools/demo.py             # build, run nominal and a stuck-joint fault twice each, open the report, print a summary
python tools/demo.py --offline   # no build: show the precomputed results in results/
python tools/viewer.py results/nominal/1                              # replay a run in the MuJoCo viewer
python tools/thread_run.py scenarios/thread/*.toml --twice --jobs 4   # the needle cell: nominal and eight faults
```

Setup, once: Rust stable (MSVC toolchain on Windows); the MuJoCo 4.1.0 C release with `MUJOCO_DIR` pointing at it and its `bin/` on `PATH`; Python 3.12, then `pip install -r tools/requirements.txt -r tools/requirements-viz.txt` (the second file only for replays and the viewer).

## CI

- **Every push** ([`ci.yml`](.github/workflows/ci.yml)): `cargo fmt` and `clippy -D warnings`; Rust and Python tests; every scenario twice with the hash compared and the criteria checked, on Linux and on Windows, at both fidelities; a Linux vs Windows comparison within stated tolerances; the needle cell's scenarios and a 20-seed sweep; a paced run and the Python controller.
- **Bazel** ([`bazel.yml`](.github/workflows/bazel.yml)): `bazel build //...` and `bazel test //...` with rules_rust and rules_python, Linux.
- **Nightly** ([`nightly.yml`](.github/workflows/nightly.yml)): the 2,000-run sweep with its coverage matrix and distributions, and the physics checks of [docs/fidelity-checks.md](docs/fidelity-checks.md).

## Layout

| Path | What |
|---|---|
| `proto/` | The bus contracts: `insertion/v1/hal.proto`, `thread/v1/thread.proto` |
| `crates/hal` | HAL traits and data types, the robot software's only door to hardware |
| `crates/controller` | The pure controller: states, kinematics, motion, fault detection |
| `crates/robot` | Robot process: gRPC bus client and the control loop |
| `crates/sim` | Simulator: MuJoCo FFI, devices at both fidelities, faults, the lockstep and paced server, MCAP |
| `crates/thread_sim`, `crates/thread_robot` | The needle-insertion cell: tissue and sensor models, and the controller with its motion prediction |
| `examples/` | Bring-your-own controller, in Python |
| `models/`, `scenarios/` | Robot models and parameters; tests as TOML |
| `tools/` | Python: run, check, hash, sweep, report, replay, repro, fidelity ([index](tools/README.md)) |
| `docs/` | [architecture](docs/architecture.md), [results](docs/results.md), [real time](docs/realtime.md), [fidelity](docs/fidelity.md), [needle cell](docs/thread-insertion.md), [scenario format](docs/scenario-format.md), [bugs](docs/bugs.md), [repro loop](docs/repro-loop.md) |

## How this was built

Designed and directed by Mohamed Azouz; implemented with AI coding agents.
- **Contracts first.** I wrote the interfaces before any implementation and froze them: the wire protocol (`proto/`), the HAL traits (`crates/hal`), the scenario format and the architecture (`docs/`).
- **Parallel work against the contracts.** The sim, the robot software, the tools and CI, Bazel, the high-fidelity drives, the needle cell and the real-time mode were each built on their own branch, behind the same gates.
- **Gates before every merge:** tests first for the controller and the HAL; `cargo fmt --check` and `cargo clippy -D warnings`; all Rust and Python tests; the end-to-end smoke suite with the determinism check.
- **Numbers.** Every number here comes from a command in this README or in a linked doc.

## Licence

MIT for this repository ([LICENSE](LICENSE)). Third-party components and their licences: [THIRD_PARTY.md](THIRD_PARTY.md).
