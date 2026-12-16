# Extension: two-arm drone battery swap

Two UR10e arms share one MuJoCo cell (`models/swap_cell.xml`) and swap the battery of a small quadcopter:

- arm A handles the drone;
- arm B takes out the depleted battery, puts it on charge and slides in a charged one;
- the drone then takes off on its own rotor thrust.

It reuses the insertion project's joint drive models (`crates/sim/src/devices/`, at the fidelity chosen in [fidelity.md](fidelity.md)) and its Jacobian kinematics (`crates/controller/src/kinematics.rs`). Everything runs in one Rust process, `crates/swap`: deterministic, seeded, with a fixed time step and faster than real time.

The drone is our own generic design, with no real brand:

- about 2 kg (a 1.4 kg X frame and a 0.6 kg slide-in battery);
- four rotor discs;
- a spring-loaded latch button at the battery's rear tip.

![Layout: the cell at t = 0 and a top view of the stations and arm reach](images/swap_layout.png)

The arms stand 1.85 m apart. The swap station (0.95, 0, 0.95) is the only place both can reach:

- arm A's side has the arrival stand and the takeoff pad;
- arm B's side has the two-slot charging rack.

## Run it

```bash
cargo build --release -p swap
target/release/swap --seed 1 --out out/swap/run1 --log-jsonl out/swap/run1/run.jsonl
target/release/swap --seed 1 --out out/swap/run2
python tools/swap_check.py out/swap/run1/summary.json out/swap/run2/summary.json
```

Each run writes three files:

- `run.mcap`: JSON messages on `/swap/run`, `/swap/state` (every 20 ms) and `/swap/event`;
- `summary.json`: steps, metrics and the log hash;
- with `--log-jsonl`, the live protocol's JSON lines (below), with a state every 33 ms of sim time.

The binary exits 0 only if all eight steps finish. `tools/swap_check.py` applies every check in `models/swap_checks.toml` and compares the hashes of the two runs. CI does both, in the Linux `test` job and the `windows` job.

## The sequence

The steps are in `plan()` in `crates/swap/src/cell.rs`. Each step has a list of actions (moves, grasps, releases, waits) and its own success condition. A step that does not finish within its timeout stops the run safely: both arms hold where they are and an error event says why.

Times are from the seed 1 run above (sim seconds), at the default high fidelity. At ideal fidelity they differ by less than 0.1 s.

| # | Step | What happens | Done when | Timeout | Seed 1 |
|---|---|---|---|---|---|
| 1 | pick_drone | Arm A comes in along the drone's tail handle, closes its fingers and lifts | drone held and 4 cm up | 20 s | 0.0 to 10.5 s |
| 2 | carry_to_swap | Arm A carries the drone to the swap station and holds it there | drone within 3 mm of the station | 20 s | 10.5 to 17.1 s |
| 3 | remove_battery | Arm B presses the latch button 4 mm (latch frees past 3 mm), grips the battery, slides it 150 mm out along the rails | latch free, battery held and out of the bay | 30 s | 17.1 to 39.5 s |
| 4 | place_depleted | Arm B lowers the depleted battery into rack slot 1 and lets go | battery within 3 mm of the slot, at rest | 25 s | 39.5 to 49.2 s |
| 5 | take_charged | Arm B grips the charged battery in slot 2 and lifts it | battery 3 cm above its slot | 25 s | 49.2 to 55.3 s |
| 6 | insert_battery | Arm B lines the battery up with the bay and slides it in at 30 mm/s. The lip's chamfer pushes the button down; at full seat it snaps up into the notch and the latch engages ("tick") | latch engaged, battery seated within 1.5 mm | 30 s | 55.3 to 78.3 s |
| 7 | move_to_pad | Arm A sets the drone on the pad 0.5 mm above it, lets go and backs away | drone released and standing on the pad | 30 s | 78.3 to 100.7 s |
| 8 | takeoff | Four rotor thrusts lift the drone 1 m over 3 s, then it hovers for 2 s | 0.95 m or more above the pad | 20 s | 100.7 to 105.7 s |

![Latch close-up: pressed, riding under the lip, ticked into the notch](images/swap_latch.png)

*Cutaway at the bay mouth. The near bay wall, rotor arms and arm B are drawn see-through.*

- Left: arm B's nub has pushed battery 1's button down, and the latch is released.
- Middle: battery 2's button is riding under the lip on the way in.
- Right: at full seat, the button has snapped up into the notch.

## Checks

Limits and their one-line reasons are in `models/swap_checks.toml`. The values are from the two seed 1 runs above, at high fidelity, and from the same runs with `--fidelity ideal`. The command is `python tools/swap_check.py out/swap/run1/summary.json out/swap/run2/summary.json`.

| Check | Limit | Seed 1, high | Seed 1, ideal | Why this limit |
|---|---|---|---|---|
| steps_in_order | all 8, each within its timeout | 8 steps in 105.7 s | 8 steps in 105.7 s | otherwise the swap did not happen |
| charged_battery_latched | battery 2 in the bay, latched | battery_2, latched | battery_2, latched | the drone must leave with the charged battery |
| depleted_in_rack | within 3 mm of slot 1 | 0.30 mm | 0.29 mm | it must rest in the slot to charge |
| peak_button_force_n | 30 N | 25.0 N | 24.5 N | a thumb-sized latch button whose spring gives 10 N at full travel |
| peak_drone_contact_n | 120 N | 49.1 N | 54.7 N | largest single contact on the 2 kg drone: 40 N per finger plus handling, well under an assumed 300 N for the frame |
| arm_contacts | 0 | 0 | 0 | the arms share only the swap station and must never touch |
| drone_drops | 0 | 0 | 0 | any free fall before the pad is a drop |
| release_gap_mm | 5 mm | 0.38 mm | 0.46 mm | a placement on the pad, not a drop |
| lift_m | 0.5 m | 1.0 m | 1.0 m | the drone must climb on its own thrust (target 1 m) |
| max_tracking_error_mm | 10 mm | 1.19 mm | 0.54 mm | more than that means a collision or a stuck joint, not a planned motion |
| deterministic | equal hashes | `1b7cc5f2d83c` twice | `2921cdb7cbc6` twice | same seed, same log, bit for bit |

The run also stops itself the moment one of these limits is broken: tracking error, button force, drone contact force, an arm touching the other, or a drop. It logs an error event first ("check ... failed"), then "safe stop: ...".

Seeds 2 to 5 shift the drone's arrival pose by up to 3 mm and 1 degree. They also finish all eight steps; the command is `target/release/swap --seed N --out out/swap/seedN`. Seeds 1 to 20 finish all eight steps with every check passing at both fidelities; the numbers are in [fidelity.md](fidelity.md).

| Seed | Sim time | Peak button | Peak drone contact | Max tracking error | Hash |
|---|---|---|---|---|---|
| 2 | 106.65 s | 24.5 N | 54.66 N | 0.538 mm | 3a04f0469b5f |
| 3 | 106.64 s | 24.5 N | 54.66 N | 0.534 mm | b0eb1e150261 |
| 4 | 106.70 s | 24.47 N | 54.66 N | 0.538 mm | 380b6889a79f |
| 5 | 106.66 s | 24.5 N | 54.66 N | 0.538 mm | 4c0ca465f808 |

Speed: about 107 s of sim time in 5.7 s of wall time, about 19 times faster than real time on the development PC (Windows, release build). The physics step is 0.5 ms and the control period 2 ms.

## What is simulated, and what is simplified

| Part | Simulated | Simplified |
|---|---|---|
| Arms | Two UR10e chains from the insertion cell. Each arm has its own base pose. Joint torques come from the insertion project's drive models: at high fidelity (the default) a motor, current loop and voltage limit behind a flexible gear with friction, with the drive's loops on a motor encoder and a seeded command delay; at ideal fidelity the original PI drive. The controllers read 2^20-count joint encoders with 1 count of noise (true angles at ideal fidelity). Each wrist has a force/torque sensor model (0.5 N noise, one period of latency), logged but not used by the controllers. TCP motions are minimum-jerk straight lines. Joint velocities come from damped least squares on the reused Jacobian. | No motor or encoder faults from the insertion HAL; the controller runs in-process at 500 Hz, not over the network. |
| Grippers | Two slide fingers per arm. Each finger pushes with the grip force (40 N) and its damping limits the speed. The pads touch the object through real MuJoCo contacts. | Once both pads touch and the fingers have stopped for 40 ms, the object is held by a weld at its current pose. Opening the hand drops the weld. |
| Battery bay | The battery slides on two rails between the bay walls, up to a stop. All of these are real contacts. | The battery is one rigid box; it has no connector pins. |
| Latch button | A slide joint with a spring (1000 N/m, 4 mm preload) and 6 mm of travel. The tooth touches the drone's lip and its chamfer; arm B's nub presses the pad. The lip pushing the button down on the way in, and the snap back up, are physics. | The latch itself is a weld between drone and battery. It lets go when the button is pressed past 3 mm. It engages after the button has ridden under the lip, the battery is within 1.5 mm of its seat, and the button is back up within 0.5 mm. |
| Charge | Each battery has a state of charge (18 % and 100 % at the start). | It is a number: it rises at 1 %/s while the battery rests in a rack slot. That is a 1C charge shown 60 times faster. |
| Flight | Four rotor forces, plus a yaw torque from rotor drag. They are applied with `xfrc_applied`, so force sensors would see them. They come from a PD position controller with a tilt limit and a 4 by 4 allocation about the drone's centre of mass. Each rotor gives at most 15 N; the drone weighs about 20 N. | No rotor dynamics, airflow or ground effect; thrust follows its command at once. |
| Collisions | Arm A against arm B, both arms against the stations and the drone, the drone against everything: all real contacts. Contact forces are summed per geom pair. | Rotor discs are visual only. |
| Randomness | One seed per run: the drone's arrival offset (up to 3 mm in x and y, 1 degree in yaw). At high fidelity the same seed also drives each arm's encoder noise, force/torque noise and command delay. | No sensor noise at ideal fidelity. |

## Live mode

`swap --live [--speed 1.0]` runs the same physics and control, paced to the wall clock times the speed (0.1 to 10). It is meant for a dashboard.

Output on stdout, one JSON object per line:

- First, a `hello` line: the model, `nq`, the step names, the settings with their ranges, the faults and the check limits.
- Then a `state` line about every 33 ms of wall time. It holds:
  - the step and `qpos`;
  - per arm: joints, speeds, torques against their limits, TCP and its target, tracking error and gripper state;
  - forces: button, drone contact, both grips;
  - button travel, latch state and both charges;
  - every check with its value so far, the active faults and the settings.
- `event` lines for:
  - step start and finish, the button being pushed in, latch released and engaged;
  - a setting changed (with clamping), a fault switched, a bad command;
  - a check failing, a safe stop, the sequence done.

Commands on stdin, one JSON object per line:

- `{"set":{"name":value}}` (clamped to the range given in hello);
- `{"fault":"name","on":true}`;
- `{"pause":true}`;
- `{"speed":2}`;
- `{"restart":true}`.

Settings: `speed_scale`, `tip_gain_per_s`, `grip_force_n`, `press_depth_mm`, `insert_speed_mm_s`, `charge_rate_pct_s`, `hover_m`.

Each fault ends in a safe stop with its reason as an event:

| Fault | What it does | How the run stops |
|---|---|---|
| `stuck_joint_b` | Arm B's elbow seizes | "check max_tracking_error_mm failed" and a safe stop on arm B's tracking error |
| `latch_stuck` | The latch ignores its button | "battery 1 latch did not release" after 2 s of pressing |
| `grip_slip_a` | Arm A's pads lose their grip | the drone slips out of the hand: "check drone_drops failed", then a safe stop |

`--log-jsonl <path>` writes the same lines from a batch run, with a state every 33 ms of sim time. That log is deterministic: the two seed 1 runs above give identical files.

## Files

| File | What it is |
|---|---|
| `models/swap_cell.xml` | The cell, generated by `python tools/gen_swap_cell.py` (edit the generator, not the XML) |
| `models/swap_checks.toml` | Check limits, units and reasons |
| `crates/swap/src/cell.rs` | The sequence, actions, latches, charge, metrics, checks, settings and faults |
| `crates/swap/src/arm.rs` | Kinematics wrapper, arm controller and gripper |
| `crates/swap/src/world.rs` | The MuJoCo world: bodies, welds, contacts and forces |
| `crates/swap/src/latch.rs`, `sequencer.rs`, `flight.rs`, `frames.rs` | Latch logic, step machine, flight controller, poses and minimum-jerk moves |
| `crates/swap/src/run.rs`, `log.rs` | Batch run, MCAP log, hash and `summary.json` |
| `crates/swap/src/live.rs`, `stream.rs`, `json.rs` | Live mode, the protocol's lines, and a small JSON reader for commands |
| `tools/swap_check.py` | The checker; its tests are in `tools/tests/test_swap_check.py` |

The unsafe MuJoCo calls stay in `crates/sim/src/mujoco/`. That module gained safe accessors, each with a test:

- equality data and their on/off switches;
- body orientations and masses;
- contact distances.

## Known limits

- The hash is equal between runs on one build and platform. It is not compared across Linux and Windows; CI checks each platform's two runs against each other.
- Arm A at the takeoff pad is the tightest pose in the layout: manipulability 0.037, against 0.13 to 0.28 elsewhere. The test `every_station_pose_is_reachable_away_from_singularities` keeps it above 0.02.
- Arm B grips the depleted battery right at the press pose, so its nub holds that button down (3.7 mm) all the way to the rack. The button springs back up when arm B lets go (seed 1: within about 1 s of the release at 47 s).
