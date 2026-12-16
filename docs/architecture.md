# Architecture

insertion-sim tests robot software against simulated hardware the way a robot team tests against a real cell: the robot software is a separate Rust process that reaches the hardware only through the `hal` traits, and the simulator stands behind the same interface.

This page describes the insertion cell. The battery swap ([battery-swap.md](battery-swap.md)) runs in one process and reuses the drive models and kinematics. The needle-insertion cell ([thread-insertion.md](thread-insertion.md)) has the same two-process lockstep design with its own bus, `ThreadBus`.

## Processes and the lockstep link

```mermaid
flowchart LR
    run["tools/run.py"]
    scenario["scenario.toml<br/>models/robot.toml"]
    robot["robot process, crates/robot<br/>one tokio thread, no OS clock<br/>controller: pure step(time, inputs)<br/>state machine, kinematics, fault detection<br/>gRPC bus client behind the hal traits"]
    sim["sim process, crates/sim<br/>one tokio thread, owns sim time<br/>gRPC server: HardwareBus.Cycle<br/>fault injection<br/>device models: encoders, joint drives,<br/>force/torque sensor, socket tracker<br/>MuJoCo, 0.25 ms step (0.5 ms ideal)"]
    mcap[("run.mcap<br/>commands, frames,<br/>truth, events")]
    tools["tools/ (Python)<br/>checks, report, sweeps,<br/>determinism hash, repro"]
    run -. "1: starts on a free port" .-> sim
    run -. "2: starts once the port listens" .-> robot
    scenario --> sim
    robot -->|"Command seq k<br/>joint speeds, drives on or off,<br/>controller status"| sim
    sim -->|"SensorFrame seq k<br/>sim time, encoders, drives,<br/>wrench, socket pose"| robot
    sim --> mcap --> tools
```

One bidirectional gRPC stream carries the whole run: one `Command` in, one `SensorFrame` out, every 2 ms of sim time. The robot never sends a second command before the frame for the first has come back.

## Crates and folders

| Path | Role |
|---|---|
| `proto/insertion/v1/hal.proto` | Bus messages (`Command`, `SensorFrame`) and sim-only telemetry records (`Truth`, `Event`, `RunInfo`) |
| `crates/hal` | HAL traits and plain data types; no async runtime, no I/O |
| `crates/controller` | Pure controller: `step(time, inputs) -> (MotorCommand, ControllerStatus)`; state machine, UR10e kinematics, resolved-rate motion, force-limited insertion, fault detection. No I/O, no clock reads |
| `crates/robot` | Binary: tokio current-thread runtime, gRPC bus client implementing the `hal` traits, the control loop |
| `crates/sim` | Binary: MuJoCo through a thin FFI layer, device models, faults, scenario loader, gRPC server, MCAP writer |
| `crates/swap` | Binary: the two-arm battery swap in one process, reusing the drive models and kinematics ([battery-swap.md](battery-swap.md)) |
| `crates/thread_sim`, `crates/thread_robot` | Binaries: the needle-insertion cell's sim and robot ([thread-insertion.md](thread-insertion.md)) |
| `models/` | MJCF of the cell (arm, payload, socket on its moving carrier) and meshes, with licences; `robot.toml` with every threshold and the fidelity switch |
| `scenarios/` | Scenario files (TOML), see `docs/scenario-format.md` |
| `tools/` | Python: `run.py` (launch sim and robot, one scenario or a sweep), `check.py`, `report.py`, `sweep.py`, `dethash.py`, `repro.py` |

## Timing (lockstep)

- The sim owns time. The control period is 2 ms, from the scenario. The physics step is the scenario's 0.5 ms at ideal fidelity; at high fidelity `[fidelity] physics_dt_s` in `models/robot.toml` caps it at 0.25 ms. So a period is 4 physics steps at ideal fidelity and 8 at high.
- Cycle k: the robot sends `Command{seq=k}`; the sim applies it to the drive models, steps physics for one period, samples the devices, writes telemetry and answers `SensorFrame{seq=k, sim_time_ns}`. The robot reads time only from frames (`Clock::now`).
- At high fidelity the new command reaches the drives a seeded 0.5 to 1.0 ms into the period (2 to 4 physics steps); until then they run the previous one. At ideal fidelity it applies at once.
- Nothing waits on wall time by default, so a run is as fast as the two processes can exchange frames. The run summary (not the MCAP) records wall time and the real-time factor.
- With `--pace 1` the sim holds each frame to the wall clock instead and counts the commands that miss their 2 ms deadline; the run log stays the same ([realtime.md](realtime.md)).
- Both processes use a single-threaded tokio runtime; there is no shared mutable state across tasks.

One 2 ms cycle (`crates/robot/src/control_loop.rs`, `crates/sim/src/server.rs`, `Hardware::cycle` in `crates/sim/src/hardware.rs`):

```mermaid
sequenceDiagram
    participant C as Controller (robot)
    participant B as Bus client (robot)
    participant S as Bus server (sim)
    participant H as Hardware (sim)
    participant M as MuJoCo
    participant L as run.mcap
    C->>B: command for cycle k, computed from frame k-1
    B->>S: Command seq k
    S->>H: cycle(command)
    H->>H: fault effects for this period (message_loss may drop the command)
    H->>L: /events, /bus/command
    loop 8 physics steps of 0.25 ms (high) or 4 of 0.5 ms (ideal)
        H->>H: switch to the new command once its delay is over (high only)
        H->>H: each joint drive gives its link torque
        H->>M: joint torques, one physics step
    end
    H->>H: sample force/torque sensor, socket tracker, encoders
    H->>L: /bus/sensors, /truth
    H-->>S: SensorFrame seq k, sim time
    S-->>B: SensorFrame seq k
    B->>B: clock set to the frame's sim time
    B->>C: encoders, drives, wrench, socket pose
    C->>C: step(now, inputs): faults, state, aim, joint speeds
```

## MuJoCo from Rust

- `crates/sim/src/mujoco/ffi.rs`: bindings generated once by bindgen from the MuJoCo 4.1.0 headers (allowlist of the functions and structs used), committed, with bindgen's layout tests. Regenerate with `tools/gen_bindings.py`.
- `crates/sim/src/mujoco/mod.rs`: the only `unsafe` code. `Model` and `Data` own their pointers and free them in `Drop`; accessors return slices with lengths from the model.
- Linking: `MUJOCO_DIR` points at the MuJoCo release (`lib/mujoco.lib` on Windows, `lib/libmujoco.so` on Linux); `build.rs` emits the link lines.

## Devices (sim side)

| Device | Model | Faults |
|---|---|---|
| Encoder (per joint) | absolute, 2^20 counts per rev, quantised, Gaussian noise of 1 count | `encoder_dropout`: `valid=false` and frozen counts |
| Drive (per joint) | `ideal` fidelity: velocity loop (PI) to torque, torque saturation at the joint's rated torque, applied in MuJoCo as joint torque. `high` (default): motor, current loop and voltage limit behind a flexible gear with friction, position and velocity loops on a motor encoder, command delay ([fidelity.md](fidelity.md)) | `torque_limit`: lower saturation; `stuck_joint`: joint locked by a large viscous torque |
| Force/torque sensor (wrist) | MuJoCo force/torque sensor at the wrist site, bias and Gaussian noise, latency of N periods | `ft_bias`: step bias; `latency_spike`: samples delayed |
| Socket tracker | true socket pose plus noise, 100 Hz, latency of N periods | `latency_spike` |
| Bus | lockstep exchange | `message_loss`: a command is dropped before the drives (frame reports the old `applied_command_seq`) or a frame's inputs are dropped (`frame_lost=true`) |

The README states what these models are and are not; they model the behaviour the controller sees, not a specific product's protocol.

### The fidelity switch

Each joint's drive is a `JointDrive` (`crates/sim/src/devices/joint.rs`), built once per run at the chosen fidelity. The bus, the encoders on the joint outputs, the force/torque sensor and the tracker are the same at both.

```mermaid
flowchart TB
    cli["--fidelity on sim, tools/run.py or swap"] --> pick
    scen["fidelity = ... in the scenario"] --> pick
    toml["[fidelity] mode in models/robot.toml<br/>(high)"] --> pick
    pick{"first one set,<br/>in this order"}
    pick -->|ideal| i1
    pick -->|high| h1
    subgraph ideal["JointDrive::Ideal, devices/drive.rs"]
        direction TB
        i1["scenario's physics step, 0.5 ms"]
        i2["command applies at the start of the period"]
        i3["PI velocity loop on the true joint speed"]
        i4["torque clamped at the rated torque,<br/>straight onto a rigid MuJoCo joint"]
        i5["drives off: link locked<br/>by a large viscous torque"]
        i1 --> i2 --> i3 --> i4 -.- i5
    end
    subgraph high["JointDrive::High, devices/actuator.rs"]
        direction TB
        h1["physics step capped at 0.25 ms"]
        h2["command applies after a seeded<br/>0.5 to 1.0 ms delay"]
        h3["8 kHz drive loops on a 17-bit motor encoder:<br/>position P, velocity PI, friction feedforward"]
        h4["current loop, 0.1 ms lag, clamped by<br/>peak current and back-EMF on a 48 V bus"]
        h5["motor side integrated in Rust in 62.5 us sub-steps:<br/>rotor inertia, friction, gear spring and damper"]
        h6["gear torque onto the MuJoCo joint (qfrc_applied);<br/>MuJoCo armature set to zero"]
        h7["drives off: the brake holds the motor,<br/>the link hangs on the gear spring"]
        h1 --> h2 --> h3 --> h4 --> h5 --> h6 -.- h7
    end
```

`RunInfo.fidelity` in the MCAP and `fidelity` in each `summary.json` record which model ran. Both paths are deterministic: at ideal fidelity nothing extra is drawn from the seed, so ideal runs repeat the runs from before the switch bit for bit.

## Controller (robot side)

States: `Approach` (free motion to the pre-insertion pose in front of the socket), `Align` (track the moving socket axis using the tracker), `Insert` (advance along the socket axis while tracking; speed drops as the axial force rises; abort above the force limit), `Done` (hold the seat of the moving socket), `SafeStop` (stopped for a named fault; in contact, it pulls out, backs out or rides the socket, see below). There is no separate retract state: pulling out is part of `SafeStop`.

```mermaid
stateDiagram-v2
    [*] --> Approach
    Approach --> Align: tip within 1 mm of the pre-insertion point, 20 mm in front of the mouth
    Align --> Insert: on the socket axis within 0.5 mm and 0.5 deg for 0.2 s
    Insert --> Done: within 0.2 mm of the seat
    Approach --> SafeStop: device or bus fault
    Align --> SafeStop: device or bus fault
    Insert --> SafeStop: device or bus fault, push over 100 N, or 6 s without seating
    Done --> SafeStop: device or bus fault, or push over 100 N
    Done --> [*]: held 1 s, robot exits
    SafeStop --> [*]: back-out over, held 1 s, robot exits
    note right of SafeStop
        force_limit, insert_timeout: pull the plug out, riding the socket<br/>
        stuck_joint, torque_limit: back out along the axis until unloaded, then hold<br/>
        encoder_dropout: drives off, brakes on<br/>
        other faults: stop, and in the socket ride it, giving way to contact
    end note
```

The thresholds are in `[controller]` of `models/robot.toml`: `capture_m`, `standoff_m`, `align_tolerance_m`, `align_tolerance_deg`, `align_settle_s`, `seat_tolerance_m`, `abort_force_n`, `insert_timeout_s` and `end_hold_s`.

Motion: UR10e forward kinematics and geometric Jacobian in Rust; resolved-rate control (damped least squares) from a tool twist to joint velocities. A test in `crates/sim` checks the Rust kinematics against MuJoCo at random joint angles.

Fault detection, each ending in `SafeStop` with the fault named in `ControllerStatus.fault`:

| Fault | Detected by |
|---|---|
| encoder_dropout | `valid=false` or counts frozen while the joint is commanded to move |
| stuck_joint | joint position falls behind the integrated command beyond a threshold |
| ft_bias | force change with no expected contact (tool far from the socket), or force above a plausibility bound |
| latency_spike | sample age (`now - stamp`) above the bound |
| torque_limit | a drive reports `torque_limited` for longer than a hold time; saturation at the rated torque gets a longer hold, so a blocked joint is named by the stuck-joint check |
| message_loss | `frame_lost`, or `applied_command_seq` behind `seq`, more than the tolerated count in a window |

Safe state: velocity commands go to zero; if the payload is in contact, a healthy arm (`force_limit`, `insert_timeout`) pulls it out of the moving socket, an impaired arm (`stuck_joint`, `torque_limit`) backs out along the socket axis at low speed until the axial force is under a small bound and then holds still, and any other arm rides the socket in place giving way to contact; drives stay enabled unless a joint cannot be measured (then drives off, brakes on). An arm cannot be still inside a socket that moves without fighting it, so at rest there means moving only with the socket; an impaired arm is not trusted to move, so the socket carries it through its drives.

## Telemetry (MCAP, protobuf encoding)

One file per run, written by the sim. `log_time` = sim time in ns. Channels: `/run` (`RunInfo`, once: scenario, seed, physics step, fidelity), `/bus/command` (`Command` as received), `/bus/sensors` (`SensorFrame` as sent), `/truth` (`Truth`, each cycle), `/events` (`Event`).

## Metrics and pass criteria

Computed by `tools/check.py` from `/truth` and the controller status in `/bus/command`, compared with the scenario's `[criteria]`:

- outcome: `success` (seated and controller `Done`), `safe_abort` (controller `SafeStop` with the expected fault named, at rest (joints still, or the payload moving only with the socket it is in), axial force under the bound), else `failure`
- peak push (N): largest axial contact force
- insertion time (s): from entering `Insert` to seated
- final position error (mm): distance between the plug tip and the socket seat point at the end of the run
- final side load (N): contact force across the socket axis on the payload, mean over the last 0.1 s
- angular misalignment (deg): angle between the plug axis and the socket axis at the end
- tracking error (mm): RMS and maximum lateral distance between the plug axis and the moving socket axis during `Align` and `Insert`
- seated pull (N): largest force pulling the seated plug back out of the seat (negative axial force while seated)

Sweeps report each metric per run and its distribution (median, 95th percentile, maximum) over the seeds.

## Determinism

`tools/dethash.py` hashes the decoded message contents in sim-time order (channel name, `log_time`, serialized message bytes), not the MCAP file, so writer metadata cannot cause a false mismatch. Every scenario runs twice in CI; a hash mismatch fails the build. Claim: bit-for-bit on the same build and platform. Across Windows and Linux the runs are compared on the metrics within a stated tolerance.
