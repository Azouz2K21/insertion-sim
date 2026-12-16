# Architecture

insertion-sim tests robot software against simulated hardware the way a robot team tests against a real cell: the robot software is a separate Rust process that reaches the hardware only through the `hal` traits, and the simulator stands behind the same interface.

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

## Crates and folders

| Path | Role |
|---|---|
| `proto/insertion/v1/hal.proto` | Bus messages (`Command`, `SensorFrame`) and sim-only telemetry records (`Truth`, `Event`, `RunInfo`) |
| `crates/hal` | HAL traits and plain data types; no async runtime, no I/O |
| `crates/controller` | Pure controller: `step(time, inputs) -> (MotorCommand, ControllerStatus)`; state machine, UR10e kinematics, resolved-rate motion, force-limited insertion, fault detection. No I/O, no clock reads |
| `crates/robot` | Binary: tokio current-thread runtime, gRPC bus client implementing the `hal` traits, the control loop |
| `crates/sim` | Binary: MuJoCo through a thin FFI layer, device models, faults, scenario loader, gRPC server, MCAP writer |
| `models/` | MJCF of the cell (arm, payload, socket on its moving carrier) and meshes, with licences |
| `scenarios/` | Scenario files (TOML), see `docs/scenario-format.md` |
| `tools/` | Python: `run.py` (launch sim and robot, one scenario or a sweep), `check.py`, `report.py`, `sweep.py`, `dethash.py`, `repro.py` |

## Timing (lockstep)

- The sim owns time. Physics step 0.5 ms; control period 2 ms (4 physics steps); both from the scenario.
- Cycle k: the robot sends `Command{seq=k}`; the sim applies it to the drive models, steps 4 times, samples the devices, writes telemetry and answers `SensorFrame{seq=k, sim_time_ns}`. The robot reads time only from frames (`Clock::now`).
- Nothing waits on wall time, so a run is as fast as the two processes can exchange frames. The run summary (not the MCAP) records wall time and the real-time factor.
- Both processes use a single-threaded tokio runtime; there is no shared mutable state across tasks.

## MuJoCo from Rust

- `crates/sim/src/mujoco/ffi.rs`: bindings generated once by bindgen from the MuJoCo 4.1.0 headers (allowlist of the functions and structs used), committed, with bindgen's layout tests. Regenerate with `tools/gen_bindings.py`.
- `crates/sim/src/mujoco/mod.rs`: the only `unsafe` code. `Model` and `Data` own their pointers and free them in `Drop`; accessors return slices with lengths from the model.
- Linking: `MUJOCO_DIR` points at the MuJoCo release (`lib/mujoco.lib` on Windows, `lib/libmujoco.so` on Linux); `build.rs` emits the link lines.

## Devices (sim side)

| Device | Model | Faults |
|---|---|---|
| Encoder (per joint) | absolute, 2^20 counts per rev, quantised, Gaussian noise of 1 count | `encoder_dropout`: `valid=false` and frozen counts |
| Drive (per joint) | `ideal` fidelity: velocity loop (PI) to torque, torque saturation at the joint's rated torque, applied in MuJoCo as joint torque. `high` (default): motor, current loop and voltage limit behind a flexible gear with friction, position and velocity loops on a motor encoder, command delay ([fidelity.md](fidelity.md)) | `torque_limit`: lower saturation; `stuck_joint`: joint locked by a large opposing torque |
| Force/torque sensor (wrist) | MuJoCo force/torque sensor at the wrist site, bias and Gaussian noise, latency of N periods | `ft_bias`: step bias; `latency_spike`: samples delayed |
| Socket tracker | true socket pose plus noise, 100 Hz, latency of N periods | `latency_spike` |
| Bus | lockstep exchange | `message_loss`: a command is dropped before the drives (frame reports the old `applied_command_seq`) or a frame's inputs are dropped (`frame_lost=true`) |

The README states what these models are and are not; they model the behaviour the controller sees, not a specific product's protocol.

## Controller (robot side)

States: `Approach` (free motion to the pre-insertion pose in front of the socket), `Align` (track the moving socket axis using the tracker), `Insert` (advance along the socket axis while tracking; speed drops as the axial force rises; abort above the force limit), `Retract`, `Done`, `SafeStop`.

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

One file per run, written by the sim. `log_time` = sim time in ns. Channels: `/run` (`RunInfo`, once), `/bus/command` (`Command` as received), `/bus/sensors` (`SensorFrame` as sent), `/truth` (`Truth`, each cycle), `/events` (`Event`).

## Metrics and pass criteria

Computed by `tools/check.py` from `/truth` and the controller status in `/bus/command`, compared with the scenario's `[criteria]`:

- outcome: `success` (seated and controller `Done`), `safe_abort` (controller `SafeStop` with the expected fault named, at rest (joints still, or the payload moving only with the socket it is in), axial force under the bound), else `failure`
- peak push (N): largest axial contact force
- insertion time (s): from entering `Insert` to seated
- final position error (mm): distance between the plug tip and the socket seat point at the end of the run
- final side load (N): contact force across the socket axis on the payload, mean over the last 0.1 s
- angular misalignment (deg): angle between the plug axis and the socket axis at the end
- tracking error (mm): RMS and maximum lateral distance between the plug axis and the moving socket axis during `Align` and `Insert`

Sweeps report each metric per run and its distribution (median, 95th percentile, maximum) over the seeds.

## Determinism

`tools/dethash.py` hashes the decoded message contents in sim-time order (channel name, `log_time`, serialized message bytes), not the MCAP file, so writer metadata cannot cause a false mismatch. Every scenario runs twice in CI; a hash mismatch fails the build. Claim: bit-for-bit on the same build and platform. Across Windows and Linux the runs are compared on the metrics within a stated tolerance.
