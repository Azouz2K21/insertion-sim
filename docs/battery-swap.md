# Extension: two-arm drone battery swap

Two UR10e arms share one MuJoCo cell and swap the battery of a small quadcopter:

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

## Two fidelities

| | `high` (default) | `ideal` |
|---|---|---|
| Model | `models/swap_cell_high.xml` | `models/swap_cell.xml` |
| Grasps | friction between rubber pads and the object, nothing else | a weld at the pose where the fingers stopped |
| Latch | the button's tooth in the bay's notch; latched or free is read from where the tooth is | a weld, switched by button travel thresholds |
| Charge | current only while the battery presses the charger contacts, on a CC-CV curve | a number that rises 1 %/s in a slot |
| Drone carry handle | a fin above the centre of mass | a bar at the tail |
| Takeoff pad | turned 45 degrees (arm A's wrist away from its singularity) | as before |

Choose with `--fidelity ideal|high` or `[fidelity] mode` in `models/robot.toml`: the same name, values and default as the drive and sensor fidelity switch. The ideal path is the original model, unchanged bit for bit: seed 1 still gives `2921cdb7cbc6` on the development PC. Both models come from `python tools/gen_swap_cell.py`.

## Run it

```bash
cargo build --release -p swap
target/release/swap --seed 1 --out out/swap/run1 --log-jsonl out/swap/run1/run.jsonl
target/release/swap --seed 1 --out out/swap/run2
python tools/swap_check.py out/swap/run1/summary.json out/swap/run2/summary.json
target/release/swap --seed 1 --fidelity ideal --out out/swap/ideal1
```

Each run writes three files:

- `run.mcap`: JSON messages on `/swap/run`, `/swap/state` (every 20 ms) and `/swap/event`;
- `summary.json`: steps, metrics and the log hash;
- with `--log-jsonl`, the live protocol's JSON lines (below), with a state every 33 ms of sim time.

The binary exits 0 only if all eight steps finish. `tools/swap_check.py` applies every check in `models/swap_checks.toml` and compares the hashes of the two runs. CI does both, in the Linux `test` job and the `windows` job, at high fidelity; the Linux job also runs the ideal cell twice.

## The sequence

The steps are in `plan()` in `crates/swap/src/cell.rs`. Each step has a list of actions (moves, grasps, releases, waits) and its own success condition. A step that does not finish within its timeout stops the run safely: both arms hold where they are and an error event says why.

Times are from the seed 1 runs above (sim seconds), high fidelity first. Arm moves get longer timeouts when `speed_scale` is below 1: each timeout is multiplied by 1 / `speed_scale` (grasps, waits and the flight do not slow down, but they are a small part of each step).

| # | Step | What happens | Done when | Timeout | Seed 1 high | Seed 1 ideal |
|---|---|---|---|---|---|---|
| 1 | pick_drone | Arm A comes down over the drone's carry fin (high) or along its tail handle (ideal), squeezes it and lifts | drone held and 4 cm up | 20 s | 0.0 to 10.1 s | 0.0 to 10.5 s |
| 2 | carry_to_swap | Arm A carries the drone to the swap station and holds it there | drone within 3 mm of the station | 20 s | 10.1 to 16.6 s | 10.5 to 17.1 s |
| 3 | remove_battery | Arm B presses the latch button 4 mm, so the tooth drops below the lip (high: at 2.5 mm of travel; ideal: past 3 mm), grips the battery and slides it 150 mm out along the rails | latch free, battery held and out of the bay | 30 s | 16.6 to 39.1 s | 17.1 to 39.5 s |
| 4 | place_depleted | Arm B lowers the depleted battery into rack slot 1, onto its charger contacts, and lets go | battery within 3 mm of the slot, at rest | 25 s | 39.1 to 48.7 s | 39.5 to 49.2 s |
| 5 | take_charged | Arm B grips the charged battery in slot 2 and lifts it | battery 3 cm above its slot | 25 s | 48.7 to 54.9 s | 49.2 to 55.3 s |
| 6 | insert_battery | Arm B lines the battery up with the bay and slides it in at 30 mm/s. The lip's chamfer pushes the button down; at full seat the spring snaps the tooth up into the notch and the latch engages ("tick") | latch engaged, battery seated within 1.5 mm | 30 s | 54.9 to 77.9 s | 55.3 to 78.4 s |
| 7 | move_to_pad | Arm A sets the drone on the pad 0.5 mm above it, lets go and backs away | drone released and standing on the pad | 30 s | 77.9 to 99.0 s | 78.4 to 100.7 s |
| 8 | takeoff | Four rotor thrusts lift the drone 1 m over 3 s, then it hovers for 2 s | 0.95 m or more above the pad | 20 s | 99.0 to 104.0 s | 100.7 to 105.7 s |

![Latch close-up: pressed, riding under the lip, ticked into the notch](images/swap_latch.png)

*Cutaway at the bay mouth. The near bay wall, rotor arms and arm B are drawn see-through.*

- Left: arm B's nub has pushed battery 1's button down, and the latch is released.
- Middle: battery 2's button is riding under the lip on the way in.
- Right: at full seat, the button has snapped up into the notch.

## Checks

Limits and their one-line reasons are in `models/swap_checks.toml`. The values are from the seed 1 runs above. The command is `python tools/swap_check.py out/swap/run1/summary.json out/swap/run2/summary.json`.

| Check | Limit | Seed 1 high | Seed 1 ideal | Why this limit |
|---|---|---|---|---|
| steps_in_order | all 8, each within its timeout | 8 steps in 104.0 s | 8 steps in 105.7 s | otherwise the swap did not happen |
| charged_battery_latched | battery 2 in the bay, latched | battery_2, latched | battery_2, latched | the drone must leave with the charged battery |
| depleted_in_rack | within 3 mm of slot 1 | 1.04 mm | 0.29 mm | it must rest in the slot to charge |
| peak_button_force_n | 30 N | 17.02 N | 24.5 N | a thumb-sized latch button whose spring gives 10 N at full travel |
| peak_drone_contact_n | 120 N | 51.66 N | 54.7 N | largest single contact on the 2 kg drone: 40 N per finger plus handling, well under an assumed 300 N for the frame |
| arm_contacts | 0 | 0 | 0 | the arms share only the swap station and must never touch |
| drone_drops | 0 | 0 | 0 | any free fall before the pad is a drop |
| release_gap_mm | 5 mm | 0.41 mm | 0.46 mm | a placement on the pad, not a drop |
| lift_m | 0.5 m | 1.0 m | 1.0 m | the drone must climb on its own thrust (target 1 m) |
| max_tracking_error_mm | 10 mm | 1.20 mm | 0.54 mm | more than that means a collision or a stuck joint, not a planned motion |
| max_following_error_mrad | 10 mrad | 1.95 mrad | 2.51 mrad | a joint more than 10 mrad behind its integrated velocity command is stuck or blocked |
| deterministic | equal hashes | `4c0d57c2c84e` twice | `2921cdb7cbc6` twice | same seed, same log, bit for bit |

The run also stops itself the moment one of these limits is broken: tracking error, joint following error, button force, drone contact force, an arm touching the other, or a drop. It logs an error event first ("check ... failed"), then "safe stop: ...".

Seeds 2 to 20 shift the drone's arrival pose by up to 3 mm and 1 degree. At high fidelity all 20 seeds finish all eight steps and pass every check (`python tools/swap_sweep.py --seeds 1-20`):

| Check | Limit | Median | Worst of 20 |
|---|---|---|---|
| peak_button_force_n | 30 N | 17.08 N | 19.40 N |
| peak_drone_contact_n | 120 N | 51.34 N | 57.93 N |
| max_tracking_error_mm | 10 mm | 1.21 mm | 1.22 mm |
| max_following_error_mrad | 10 mrad | 1.95 mrad | 1.95 mrad |
| release_gap_mm | 5 mm | 0.41 mm | 0.41 mm |
| depleted_in_rack | 3 mm | 1.04 mm | 1.04 mm |
| lift_m | at least 0.5 m | 1.0 m | 1.0 m |

The tracking error is larger at high fidelity because the arms' joints are flexible and their drives lag (see [fidelity.md](fidelity.md)); it stays far from the 10 mm limit.

Speed: the high cell runs about 105 s of sim time in 27 s of wall time, 3.9 times faster than real time on the development PC (Windows, release build), at a 0.25 ms physics step; at 0.5 ms (`--physics-dt 0.0005`) 7.1 times. The ideal cell runs at a 0.5 ms step, about 19 times. The control period is 2 ms.

## The physical model (high fidelity)

### Grasps by friction

Nothing ties a gripped object to the hand: each finger pushes with `grip_force_n` (40 N), and only the friction of the pads holds the drone or a battery. The contact settings, and why:

| Setting | Value | Why |
|---|---|---|
| pad friction, `priority` | 1.2, priority 1 | rubber on a painted or plastic surface; the priority makes the pad's friction rule its contacts |
| pad `solref`, `solimp` | 0.005 1, 0.95 0.99 0.001 | a 5 ms critically damped contact, stiff without chatter at the 0.5 ms step; a stiffer impedance (0.99 0.999) made the squeeze overshoot to 49 N against the finger damper and the grasp never settled |
| `cone` | elliptic | the real friction circle; a pyramid let a held box creep faster (0.77 against 0.32 mm/s in the bench below) |
| `impratio` | 10 | friction as stiff as the normal force, so a grip below its limit does not give |
| `noslip_iterations`, `noslip_tolerance` | 20, 1e-12 | MuJoCo's friction is a soft constraint, so a steady load creeps; this pass solves friction again without the softness. Bench (two pads at 40 N holding a 0.6 kg box 60 mm off-centre): 0.64 mm/s of creep without it, 0.02 at 10 iterations, 0.005 at 20. The default tolerance (1e-6) stops it early: over a 0.5 m move the box slid 0.08 mm, at 1e-12 0.001 mm |
| `condim` | 3 | the box pads touch at four corners each, which resists twist without torsional friction |

- The drone has a carry fin on its top, above its centre of mass. Arm A squeezes it from the sides, so the weight is carried in shear with little twist. The ideal cell's tail handle is 0.2 m from the centre of mass: holding it by friction alone would need more twist than the pads can give at 40 N.
- A grasp is done when both pads touch, the fingers have stopped for 40 ms and the pads press with at least 1.6 times the grip force in total. The event says so: "arm A holds the drone by friction, 79 N on its pads".
- A drop is a real fall: the drone more than 10 mm from where the hand holds it, or falling faster than 0.5 m/s.
- `grip_force_n` sets the squeeze, so it sets how much the pads can carry. Seed 1: at 20 N per finger the least carried margin on the drone falls from 3.37 to 1.34, at 15 N to 1.0 (the pads at their limit, 1.13 mm of slip); at 10 N the pads hold the drone at a margin of 1.2, so arm B's press pushes the whole drone 2.4 mm down through arm A's pads instead of the button into the battery, and the run stops on "battery 1 latch did not release".
- `grip_slip_a` lowers arm A's pad friction to 0.06: the pads then carry at most about 5 N, against the drone's 20 N, and the drone slides out.
- Slip is the largest movement of the object on the pads (the points that touched the pad corners at the grasp, in the pad plane). The friction margin is what the pads could carry over what they carry; it counts while the pads alone hold the object, not while it also rests or slides on something.

Seeds 1 to 20 (worst of the 20):

| Object | Largest slip | Least friction margin, carried |
|---|---|---|
| drone | 1.08 mm | 2.05 |
| battery 1 | 0.55 mm | 4.72 |
| battery 2 | 0.63 mm | 3.36 |

The slip is not friction giving way: it comes during arm moves and grows with their speed (seed 1 at half speed: 0.55 mm on the drone). A bench with a 2 kg box held 1 m from a turning axis shows the cause: the box drifts outwards by 1.1 mm over a turn at 0.5 rad/s and by 0.28 mm at 0.25 rad/s, the same with 20 or 200 noslip iterations, impratio 1 or 10, a 0.25 ms step or Euler. It is how MuJoCo's velocity-level friction integrates in a turning frame. RK4 removes it but cannot run the stiff finger dampers. Real pads have no such drift; here it stays under 1.1 mm against the 10 mm that counts as a drop.

### Latch

- The button is a slide joint with a spring (1000 N/m, 4 N preload, 6 mm travel) and 10 g of mass. The ideal cell adds 0.2 kg of armature; at high fidelity that mass hit arm B's nub with 31 N when a released battery landed in its slot.
- The tooth (a capsule and a flat face) sits in the notch behind the lip. Only contacts hold the battery: nothing else keeps it in the bay.
- Latched or free is read every 2 ms from geometry (`latch::tooth_in_notch`): latched when the tooth's top is above the lip's underside and the tooth is inside the notch. The tooth clears the lip at 2.5 mm of travel; seeds 1 to 20 read it free at 2.3 mm (the contacts are slightly soft), with 6.2 to 6.3 N on the button.
- On the way in, the lip's chamfer pushes the button down (peak 18.05 N on the button), and at full seat the spring snaps the tooth into the notch: "battery 2 latch engaged (tooth snapped into the notch, seated within 1.56 mm)".
- A latched battery whose tooth leaves the notch without a press stops the run: "battery k latch opened without a press". This watch runs every period, through the takeoff too; battery 2 stays latched through the 1 m climb in every seed.
- `latch_stuck` jams the button of a battery latched in the drone at 1.5 mm of travel (the joint's range), short of the 2.5 mm the tooth needs. Arm B stops pressing when the button pushes back with more than 20 N for 20 ms, so the force stays under the 30 N limit; after 2 s the run stops: "battery 1 latch did not release".

### Charging

- Each battery is a 4S, 5 A h pack: an open-circuit voltage from its state of charge (a typical lithium-ion curve, 3.3 to 4.2 V per cell) behind 0.12 ohm.
- The charger drives 1C (5 A) until the pack reaches 16.8 V (4.2 V per cell), then holds 16.8 V while the current tapers, and stops below C/20 (0.25 A).
- Current flows only while the battery's contacts press the slot's charger contact block with at least 1 N. That force comes from MuJoCo's contacts between the battery and `charger_contact_1` or `charger_contact_2`; a battery lifted off, or resting on the slot's ends only, does not charge.
- Time is compressed by `charge_rate_pct_s` / (100 x 1C / 3600 s): 36 times at the default 1 %/s.
- From 18 %, the real-time charge would take 41 min in CC (to 86 %), then 23 min in CV (to 99.4 % at C/20). At 36 times that is 68 s and 107 s of sim time.
- Seed 1: battery 1 touches the charger at 47.2 s with 2.9 N and draws 5.0 A; it is at 75.8 % when the drone takes off at 104 s, still in CC. With `--set charge_rate_pct_s=5` (180 times) the whole curve fits in the run: CC at 5 A to 61 s, CV from 86.3 %, the current down to 2.3 A at 63 s and 0.7 A at 66 s, and the charger stops at 68.6 s at 99.4 %.
- The state and the log show the current (`charge_a`) and the contact force (`charger_contact_n`); `summary.json` has the start time, state of charge, current, peak current and phase per battery.

### Changes from the behaviour study

| Finding | Change | Before | After |
|---|---|---|---|
| Arm A set the drone on the pad at a wrist singularity (wrist 2 near 0, manipulability 0.00016), while the reach test reported 0.037 on another joint branch | The high cell turns the pad 45 degrees. The reach test now drives each arm's rate control through its moves in order from home, so it checks the branch the run uses | ideal cell: 0.00001 on that path, the test fails | high cell: least manipulability on the path 0.092 (arm A) and 0.17 (arm B), the test passes |
| A stuck arm B joint during the removal reached the 120 N drone contact limit before the 10 mm tracking stop | Each joint's angle is compared with its integrated velocity command; more than 10 mrad stops the run as "arm B tracking error: elbow joint ... mrad behind its command" | see the fault table below | see the fault table below |
| move_to_pad timed out below a speed scale of about 0.75 | Step timeouts scale with 1 / `speed_scale` | ideal at 0.5: pick_drone 20.2 s (timeout 20), remove_battery 35.1 s (30), move_to_pad 43.8 s (30) | both cells finish all eight steps at 0.5 (timeouts 40, 60, 60 s) |
| The latch was checked only when a step waited on it | The latch state is watched every period, see above | an opened latch went unnoticed until the next wait | "battery k latch opened without a press" stops the run |

## What is simulated, and what is simplified

| Part | Simulated | Simplified |
|---|---|---|
| Arms | Two UR10e chains from the insertion cell. Each arm has its own base pose. Joint torques come from the insertion project's drive models ([fidelity.md](fidelity.md)). High: a motor, current loop and voltage limit behind a flexible gear with friction, the drive's loops on a motor encoder, and a seeded command delay; the controllers read 2^20-count joint encoders with 1 count of noise, and each wrist has a force/torque sensor model (0.5 N noise, one period of latency), logged but not used by the controllers. Ideal: the original PI drive on true joint states. TCP motions are minimum-jerk straight lines. Joint velocities come from damped least squares on the reused Jacobian. | No motor or encoder faults from the insertion HAL; the controller runs in-process at 500 Hz, not over the network. |
| Grippers | Two slide fingers per arm. Each finger pushes with the grip force (40 N) and its damping limits the speed. The pads touch the object through real MuJoCo contacts. High: only pad friction holds the object, and slips and drops are physics. | High: the pads are rigid boxes with a soft contact, not deforming rubber; held objects drift up to about 1 mm per carry (see above). Ideal: once both pads touch and the fingers have stopped for 40 ms, a weld holds the object; opening the hand drops the weld. |
| Battery bay | The battery slides on two rails between the bay walls, up to a stop. All of these are real contacts. | The battery is one rigid box; it has no connector pins. |
| Latch button | A slide joint with a spring (1000 N/m, 4 mm preload) and 6 mm of travel. The tooth touches the drone's lip and its chamfer; arm B's nub presses the pad. The lip pushing the button down on the way in, and the snap back up, are physics. High: the tooth alone holds the battery, and latched or free is read from its position. | High: the tooth has 1 mm of play in the notch, with no preload spring behind the battery. Ideal: a weld holds the battery; it lets go when the button is pressed past 3 mm and engages after the button has ridden under the lip, the battery is within 1.5 mm of its seat and the button is back up within 0.5 mm. |
| Charge | Each battery has a state of charge (18 % and 100 % at the start). High: current flows only through pressed contacts, on a CC-CV curve. | High: an open-circuit voltage curve and one resistance, no temperature, balancing or ageing; time compressed (36 times at 1 %/s). Ideal: a number that rises 1 %/s while the battery rests in a slot. |
| Flight | Four rotor forces, plus a yaw torque from rotor drag. They are applied with `xfrc_applied`, so force sensors would see them. They come from a PD position controller with a tilt limit and a 4 by 4 allocation about the drone's centre of mass. Each rotor gives at most 15 N; the drone weighs about 20 N. | No rotor dynamics, airflow or ground effect; thrust follows its command at once. |
| Collisions | Arm A against arm B, both arms against the stations and the drone, the drone against everything: all real contacts. Contact forces are summed per geom pair. | Rotor discs are visual only. |
| Randomness | One seed per run: the drone's arrival offset (up to 3 mm in x and y, 1 degree in yaw). At high fidelity the same seed also drives each arm's encoder noise, force/torque noise and command delay. | No sensor noise at ideal fidelity. |

## Live mode

`swap --live [--speed 1.0]` runs the same physics and control, paced to the wall clock times the speed (0.1 to 10). It is meant for a dashboard.

Output on stdout, one JSON object per line:

- First, a `hello` line: the model, the fidelity, `nq`, the step names, the settings with their ranges, the faults and the check limits. At high fidelity it also gives the button travel at which the tooth clears the lip (`thresholds`).
- Then a `state` line about every 33 ms of wall time. It holds:
  - the step and `qpos`;
  - per arm: joints, speeds, torques against their limits, TCP and its target, tracking error and gripper state;
  - forces: button, drone contact, both grips;
  - per arm, the held object's slip (`slip_mm`) and friction margin (`grip_margin`);
  - button travel, latch state and both charges; `latches` (per battery: latched and button travel), `charge_a` and `charger_contact_n`;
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
| `stuck_joint_b` | Arm B's elbow seizes | "check max_following_error_mrad failed" and a safe stop: "arm B tracking error: elbow joint ... mrad behind its command", usually before the 10 mm tracking stop |
| `latch_stuck` | High: the button of a battery latched in the drone jams at 1.5 mm of travel (or where it is, if pressed further), so the tooth cannot clear the lip. Ideal: the latch weld ignores the button | "battery 1 latch did not release" after 2 s of pressing; at high fidelity arm B stops pressing at 20 N |
| `grip_slip_a` | Arm A's pads lose their grip: high, their friction falls to 0.06; ideal, no weld | the drone slips out of the hand: "check drone_drops failed", then a safe stop |

The fault campaign at high fidelity (`python tools/swap_faults.py --seeds 1`, each fault switched on at a quarter and three quarters of each step) ends 48 of 48 runs safely, each with the expected reason or a normal finish when the fault came too late to matter.

A stuck elbow while arm B slides the battery out (switched on between 27 and 31 s, seed 1) used to stop on the drone contact force: the ideal cell's welded grip pushed the drone with 120 N before the TCP was 10 mm off. The following error now stops it first, with the drone contact at 50.6 to 52.5 N (test `a_stuck_elbow_stops_on_its_following_error_before_the_drone_force_limit`). At high fidelity the battery slips in the pads instead, so the contact force stayed under 73 N even before; the following error stops those runs 0.04 to 3.2 s earlier than the tracking error did.

`--log-jsonl <path>` writes the same lines from a batch run, with a state every 33 ms of sim time. That log is deterministic: the two seed 1 runs above give identical files.

## Files

| File | What it is |
|---|---|
| `models/swap_cell_high.xml`, `models/swap_cell.xml` | The high and ideal cells, generated by `python tools/gen_swap_cell.py` (edit the generator, not the XML) |
| `models/swap_checks.toml` | Check limits, units and reasons |
| `crates/swap/src/cell.rs` | The sequence, actions, latches, charge, metrics, checks, settings and faults |
| `crates/swap/src/arm.rs` | Kinematics wrapper, arm controller and gripper |
| `crates/swap/src/world.rs` | The MuJoCo world: bodies, welds, contacts and forces |
| `crates/swap/src/latch.rs`, `sequencer.rs`, `flight.rs`, `frames.rs` | Latch logic and the tooth-in-notch test, step machine, flight controller, poses and minimum-jerk moves |
| `crates/swap/src/grip.rs`, `charge.rs`, `fidelity.rs` | Slip and friction margin of a grasp, the CC-CV charger, the fidelity switch |
| `crates/swap/src/run.rs`, `log.rs` | Batch run, MCAP log, hash and `summary.json` |
| `crates/swap/src/live.rs`, `stream.rs`, `json.rs` | Live mode, the protocol's lines, and a small JSON reader for commands |
| `tools/swap_check.py` | The checker; its tests are in `tools/tests/test_swap_check.py` |

The unsafe MuJoCo calls stay in `crates/sim/src/mujoco/`. That module gained safe accessors, each with a test:

- equality data and their on/off switches;
- body orientations and masses;
- contact distances, contact-frame forces and friction;
- joint ranges (a jammed button).

## Known limits

- The hash is equal between runs on one build and platform. It is not compared across Linux and Windows; CI checks each platform's two runs against each other.
- The ideal cell keeps its takeoff pad pose, where arm A's wrist passes its singularity (manipulability near 0 on the path the run takes). The high cell turns the pad 45 degrees: least manipulability 0.092 for arm A and 0.17 for arm B along the whole run. The test `every_station_pose_is_reachable_away_from_singularities` follows each arm's path in the high cell and keeps it above 0.02.
- Arm B grips the depleted battery right at the press pose, so its nub holds that button down (about 4 mm) all the way to the rack. The button springs back up when arm B lets go.
- The latch and grasps were tuned at a 0.5 ms step with the original drives. High fidelity now runs them at 0.25 ms on the flexible drives, and all 20 seeds pass every check. The drone's least friction margin is 2.05 (3.37 before the flexible drives); the grip-force experiments under "Grasps by friction" are from the earlier model. Check the seed sweep again after changing the step.
