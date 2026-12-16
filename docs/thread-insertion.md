# Thread insertion into pulsating tissue

A third cell for the test bench: a precision robot places flexible micro-threads, one at a time, into a soft tissue
patch that moves with the heartbeat and with breathing. Each thread rides on a 40 um needle; the robot must put it
at a planned depth (hundreds of micrometres) at a planned site, keep clear of surface vessels, and never leave the
needle in moving tissue when something goes wrong.

This is a simulation with stated assumptions. Every parameter below is an assumption with a range chosen to be
plausible against the public literature on needle insertion into soft tissue and on physiological surface motion;
none is a measurement, and nothing here is validated or clinically meaningful. The point is the method: a model with
explicit, swappable assumptions, a controller behind the same hardware interface a real robot would use, faults that
end in a named safe state, and a correlation tool to bring the model in line with bench or robot logs.

## What runs

Two processes, as in the other cells, in lockstep over gRPC (`proto/thread/v1/thread.proto`, service `ThreadBus`):

* `thread_sim` (crate `crates/thread_sim`): the stage in MuJoCo (0.5 ms physics), the tissue motion, the
  needle-tissue model, the sensors and the fault injection. It logs everything to MCAP (`/thread/run`,
  `/thread/bus/command`, `/thread/bus/sensors`, `/thread/truth`, `/thread/events`, `/thread/insertions`).
* `thread_robot` (crate `crates/thread_robot`): the controller, behind the `hal::thread` traits
  (`crates/hal/src/thread.rs`: clock, stage encoders and drives, depth sensor, needle force, camera, diagnostics,
  bus). Every 2 ms it reads the hardware, steps the controller and commands axis velocities.

`python tools/thread_run.py scenarios/thread/nominal.toml --twice` starts both on a free port in 8350-8369, checks
the run against the scenario's `[criteria]` (`tools/thread_check.py`) and compares the determinism hashes of two
runs (`tools/dethash.py`, over every decoded message and its time).

## Cell model

`tools/gen_thread_cell.py` writes `models/thread_cell.xml`; `models/thread_robot.toml` holds the hardware numbers the
sim and the robot share.

| Axis | Role | Travel | Speed / accel limit (commanded) | Encoder | Drive (rated force) | Moving mass |
|---|---|---|---|---|---|---|
| X, Y | Site selection over the patch | +-19 mm | 10 mm/s, 0.1 m/s^2 | 50 nm | 60 N, 40 N | 2.5 kg, 1.2 kg |
| Z | Coarse height: holds the head over the patch | -2.8 to 19 mm | 5 mm/s, 0.05 m/s^2 | 50 nm | 30 N | 0.8 kg |
| W | Fine insertion stage along the needle: tracks the surface and inserts | +-2.8 mm | 30 mm/s, 3 m/s^2 | 10 nm | 3 N | 35 g |
| P | Thread holder: releases the thread at depth | 0 to 0.4 mm | 20 mm/s, 1 m/s^2 | 50 nm | 0.3 N | 3 g |

Why five axes: a needle inserted normal to a locally flat 4 mm patch needs no tilt axes, so three Cartesian stages
place the head; a light fine stage along the needle (macro-micro, Z coarse and W fine) is what can follow
micrometre-scale motion at heartbeat frequencies with a 2 ms loop; and letting go of the thread is part of every
insertion, so the holder is a servoed axis with its own encoder rather than an on-off actuator.

Drive model: each axis is a MuJoCo slide joint driven by `sim::devices::Drive` (a PI velocity loop to force,
saturated at the rated force, about 600-800 rad/s velocity bandwidth on each moving mass). Gravity on Z and W is
real (the drives hold it). Encoders quantise to their resolution and add 0.3 counts of noise.

The needle is a 40 um capsule 8 mm long; the tissue patch is a 4 x 4 mm body moved by the motion model (a mocap
body: the motion is imposed, the needle force does not move the patch as a whole). Contact between needle and tissue
is the Rust model below, not MuJoCo contact.

The patch carries a jittered 4 x 4 grid of candidate targets (800 um pitch, depth 400-800 um each) and four surface
vessels (quadratic curves edge to edge, 20-80 um across). The camera delivers this map once, in pixels, with a
calibration offset and pixel noise.

## Tissue motion

`crates/thread_sim/src/motion.rs`. Vertical surface displacement is the sum of a cardiac and a respiratory cycle
train; every cycle draws its own period and amplitude, so there is beat-to-beat and breath-to-breath variability.
Each cycle's shape is a sum of harmonics, shifted to start at zero and scaled to unit peak-to-peak. Lateral motion is
a per-seed gain times each component. Injected events: an early (ectopic) beat of given amplitude, lasting 0.6 of a
mean beat; a smooth surge (sin^2 bump) of given amplitude and duration. `[motion] trace = "file.csv"` replaces all of
this with a recorded trace (`t_s, z_um[, x_um, y_um]`, linearly interpolated, held at its ends).

| Parameter | Range per seed | Basis (assumption) |
|---|---|---|
| Heart rate | 60-90 bpm | resting adult range |
| Cardiac surface motion | 40-150 um peak to peak | tens to a few hundred micrometres of pulsatile surface motion are reported for exposed soft tissue in optical imaging; the site is assumed away from large vessels |
| Cardiac harmonics (relative amplitude, phase) | 1, 0.45, 0.2; 0, 40, 80 deg | a sharp systolic rise and slower fall; shape fixed, amplitude and timing vary |
| Beat-to-beat period / amplitude variability | 3 % / 8 % (1 sigma) | resting heart-rate variability of a few per cent |
| Respiratory rate | 12-18 per minute | resting adult range |
| Respiratory surface motion | 80-300 um peak to peak | assumed larger and slower than the cardiac part |
| Breath-to-breath variability | 3 % | |
| Lateral gain (per axis, per component) | -0.15 to 0.15 of the vertical motion | mostly vertical motion of a horizontal patch |

## Needle-tissue model

`crates/thread_sim/src/tissue.rs`, stepped at the physics rate.

* Dimpling: once the tip reaches the surface the tissue deflects with it. The deflection `u` resists with a
  Kelvin-Voigt force `k u (1 + beta u) + c du/dt`, `c = k tau`.
* Puncture: when the elastic part reaches the puncture force the surface is breached; the force drops.
* Penetration: the tissue then slides along the needle. Material depth `xi = s - u - h` (surface, deflection, tip).
  Force on the needle = cutting force (while the tip advances into fresh tissue) + (Coulomb friction, smoothed below
  20 um/s, plus viscous friction) times the depth in the tissue. The deflection solves the balance of the tissue's
  elastic force against that each step (bracketing and bisection), so after puncture the tissue springs back toward
  the needle and relaxes with `tau` when the needle stops.
* Release: when the holder opens past 150 um the thread stays at the depth of the tip (its anchor, in the tissue
  frame); it reloads when the holder closes with the needle out.
* Faults: a stuck needle (the tissue grips it until the pull exceeds a break force), a thread that does not let go.

| Parameter | Range per seed | Basis (assumption) |
|---|---|---|
| Dimple stiffness k | 6-15 N/m | effective stiffness giving 70-400 um of dimple at the puncture force; published micro-needle insertions into soft tissue report dimpling of the order of 100 um to 1 mm before puncture |
| Strain stiffening beta | 0.5-1.5 per mm | soft tissue stiffens with strain |
| Relaxation time tau | 5-20 ms | the fast part of soft-tissue viscoelasticity |
| Puncture force | 1-3 mN | order of 1 mN for needles tens of micrometres across |
| Cutting force | 0.2-0.6 mN | below the puncture force |
| Friction | 0.8-2.0 mN per mm of depth | friction grows with the inserted length |
| Viscous friction | 0.05-0.15 mN s / mm^2 | |
| Dimple extent | 100-250 um | lateral decay length of the dimple (what the depth sensor beside the needle sees) |

## Sensors

| Sensor | Model | Assumption |
|---|---|---|
| Depth sensor (OCT-like) | gap from the tip to the surface 150 um beside the needle, which sees `s - w u` with `w = exp(-150 um / extent)`; 250 Hz, 12 ms latency, 1.5 um noise, 1.5 mm range | A-scan rate and processing latency of a spectral-domain system with averaging |
| Needle force | 0.03 mN noise, one control period late | a load cell in the needle mount |
| Camera | tissue shift in pixels at 30 Hz, 35 ms latency, 0.3 px noise at 2 um/px; the target and vessel map with 0.5 px noise and a +-2 um calibration offset | a microscope camera with tracking |
| Encoders | 50 nm (10 nm on W), 0.3 counts noise | linear scales |

All noise and every per-seed draw come from per-consumer ChaCha8 streams of the scenario seed, so a run is a pure
function of the scenario, the seed and the binaries.

## Controller

`crates/thread_robot/src/controller.rs`, a pure `step(time, inputs) -> (command, status)`.

**Motion estimate and prediction** (`estimator.rs`). For the first 6 s the needle is held 1 mm clear and the depth
sensor's surface heights are collected. A least-squares fit finds the cardiac frequency (3 harmonics, on the record
with its 1 s moving average removed) and then the respiratory frequency (2 harmonics) by grid and golden-section
search. That fit starts an extended Kalman filter of 13 states: offset, the two angular rates, and a rotating phasor
pair per harmonic. Each depth sample updates it at the sample's own timestamp, and the controller evaluates it at
`now + 3.5 ms` (one command period plus the drive lag): the 12 ms sensor latency and the loop delay are cancelled
by prediction. The camera's tissue shift is regressed on the cardiac and respiratory components (recursive least
squares) to predict lateral motion the same way. The filter settles for 2 s before the first insertion.

In contact the sensor sees the dimple beside the needle, so the sample is corrected by `w u` (`u` from the force,
`w` fitted from the dimple phase of earlier insertions) and given a variance of (0.6 to 0.8 times that correction)^2.

**Anomaly check.** Every sample is compared with what a snapshot of the model 0.25 s old predicts. Three
consecutive deviations above max(30 um, 6 sigma of the usual deviation) plus the contact uncertainty name a
`motion_anomaly`: arrhythmic beats and surges are told from normal variability this way.

**Targets** (`plan.rs`). From the camera map, targets whose clearance to a mapped vessel wall is under 60 um are
dropped; the rest are visited nearest first. A new map (a vessel found late) is re-checked at once: a target that
is now too close is skipped (`<id>:vessel_too_close`), the needle comes out if it is in, and the robot goes on to
the next target.

**Gate.** At 300 um standoff over the target, insertion starts when the predicted surface speed over the window
contact-to-depth (60-300 ms ahead) is no worse than the median of the same measure over the coming 1.2 heartbeats:
the needle meets the tissue in a quiet part of the cycle.

**Insertion.** The tip approaches at 4 mm/s relative to the predicted surface. While dimpling, force against
predicted dimple gives the stiffness (least squares, stiffening from the prior) and the damping. Puncture is a force
drop below 60 % of the peak. After puncture a Kelvin-Voigt observer turns the force into the deflection `u`, and the
depth estimate is `xi = s_pred - u - tip`; the reference depth ramps at 4 mm/s to the target. Then the needle holds
30 ms, the holder opens, the needle retracts at 10 mm/s (watching for a pull that means it is stuck), the holder
closes, and the camera must report the thread placed within 0.25 s.

**Servo.** X and Y follow the target plus the predicted lateral motion; Z holds the head at a fixed height while W
tracks the surface, with the surface velocity as feed-forward and Z's motion fed forward into W. Each axis has a
position gain, a feedback speed capped so that it can stop within its error at its acceleration limit, and speed and
acceleration limits.

**Faults** (each ends with the needle out and the stage stopped, `SafeStop`, the fault named in the status):

| Fault | How it is seen | Response |
|---|---|---|
| `depth_dropout` | no valid depth sample for 12 ms | lift clear of the predicted surface |
| `latency_spike` | sample timestamps going back, or the newest sample older than 25 ms | lift |
| `motion_anomaly` | the anomaly check above (arrhythmia, motion surge) | lift |
| `needle_stuck` | a pull beyond 2.5 mN while retracting | extract at 1 mm/s, never pulling more than 5 mN |
| `thread_not_released` | the camera does not report the thread within 0.25 s | lift and stop |
| `encoder_glitch` | an encoder step more than 5 um (20 um on W) off what was commanded | drive W up open loop for 1.5 mm, then drives off |
| vessel too close | a new map puts the target within 60 um of a vessel wall | needle out, target skipped, carry on |
| no puncture | 700 um below the predicted surface without a force drop | lift |

## Metrics and criteria

Per thread (`tools/thread_check.py`): depth error (anchor depth minus planned depth; + is too deep), lateral error
(anchor to target), vessel clearance (entry and anchor to the nearest true vessel wall), surface speed and
needle-surface speed at puncture, peak force, dimple depth at puncture, lateral drag while inside. Per run: threads
placed, outcome (success, safe_abort, failure), tracking error RMS at standoff, threads per minute (first move to the
last needle-out, after the 8 s of learning the motion), and for faults the detection time (fault start to the
named fault) and the retract time (named fault to needle out).

Nominal criteria: six threads placed; every thread within 40 um of depth and 15 um laterally, at least 20 um from a
vessel wall, below 6 mN; tracking RMS below 10 um. Fault criteria: the right fault named, needle out and stage at
rest, detection and retract within the times in each scenario file.

## Results

`results/thread/` holds the report (`report.md`, `summary.json`), the plots and the replay; numbers below are from
Windows, and the Linux CI job gives the same metrics (its hashes differ, as floating point does across platforms).

### Nominal (seed 1)

Six of six threads placed, run hash `6b40979ebea7` twice. Depth errors 2.4, 1.5, -1.7, 0.1, -1.6, 3.4 um; lateral
errors 1.3-2.1 um; closest thread 104 um from a vessel wall; peak force 1.77 mN; dimple 108 um; tracking RMS 1.3
um; 63 threads per minute.

![telemetry](../results/thread/telemetry.png)

![replay](../results/thread/replay.gif)

### Sweep and ablation (200 seeds, nominal scenario, every range drawn per seed)

The same 200 seeds with three kinds of motion compensation: `predict` (the controller above), `delayed` (the same
model, evaluated at the newest sample: the sensor latency and loop delay are not compensated, so the gate sees no
change ahead either) and `none` (the mean surface height, no gate, no lateral tracking).

| Metric | predict | delayed | none |
|---|---|---|---|
| Runs passing all criteria | 197 / 200 | 194 / 200 | 0 / 200 |
| Threads placed (of requested) | 1188 / 1200 | 1184 / 1200 | 1044 / 1200 |
| Failed insertions (not placed or out of tolerance) | 12 | 16 | 724 |
| Depth error, mean signed (um) | 3.9 | 4.9 | 0.6 |
| Depth error, mean / p95 / max abs (um) | 4.5 / 11.4 / 27.5 | 6.6 / 20.3 / 35.5 | 49.4 / 117.1 / 182.7 |
| Lateral error, mean / p95 / max (um) | 1.6 / 2.7 / 4.1 | 2.7 / 6.5 / 12.2 | 7.4 / 17.8 / 33.4 |
| Surface speed at puncture, p95 (um/s) | 311 | 736 | 794 |
| Needle-surface speed error at puncture, p95 (um/s) | 283 | 462 | 795 |
| Tracking error RMS, mean (um) | 1.6 | 5.5 | 69.9 |
| Runs ending in a false motion_anomaly stop | 3 | 5 | 34 |

![distributions](../results/thread/distributions.png)

Prediction matters most laterally (p95 2.7 against 6.5 um) and in when the needle meets the tissue (p95 surface
speed at puncture 311 against 736 um/s); in depth the gap is smaller (p95 11.4 against 20.3 um) because in contact
the filter is corrected by the depth sensor and the depth comes from force and deflection, not from the prediction
alone. Without compensation, depth errors reach 183 um and no run meets the criteria.

The three failing `predict` runs end in `motion_anomaly` stops with no fault injected: false alarms of the anomaly
check, safe (needle out, stage stopped) but not successful. They come at the end of an insertion into soft tissue,
where the contact correction of the depth sample is largest. The signed depth error has a +4 um bias (slightly too
deep), from the deflection observer.

### Faults (seed 1)

| Scenario | Injected | Outcome | Named | Detection (ms) | Needle out after detection (ms) | Limit (detection / out, ms) |
|---|---|---|---|---|---|---|
| fault_depth_dropout | depth sensor silent 10 ms after the 2nd puncture | safe_abort | depth_dropout | 24 | 24 | 50 / 250 |
| fault_latency_spike | depth samples 40 ms late from the 2nd contact | safe_abort | latency_spike | 1 | 4 | 50 / 250 |
| fault_arrhythmia | early beat of 150 um at the 2nd contact | safe_abort | motion_anomaly | 280 | 0 (already out) | 500 / 250 |
| fault_motion_surge | 250 um surge over 0.8 s at the 3rd contact | safe_abort | motion_anomaly | 105 | 50 | 300 / 250 |
| fault_needle_stuck | tissue grips the needle after the 2nd release, frees at 4 mN | safe_abort | needle_stuck | 43 | 312 | 400 / 1000 |
| fault_thread_not_released | thread stays on the needle at the 2nd release | safe_abort | thread_not_released | 510 | 0 (already out) | 800 / 250 |
| fault_encoder_glitch | W encoder jumps 30 um during the 2nd insertion | safe_abort | encoder_glitch | 0 | 16 | 10 / 250 |
| fault_vessel_too_close | a 300 um vessel 30 um beside the 2nd target appears in the map | success, 6 placed | 8:vessel_too_close | 65 | 24 | 100 / 250 |

Each scenario is run twice in CI with the hashes compared. The arrhythmic beat develops over a few hundred
milliseconds; in this seed it grows after the needle is out, so the stop comes while tracking. The monitor names
the symptom (`motion_anomaly`) for both the early beat and the surge: telling them apart from the depth signal alone
is not attempted.

Each fault scenario over 20 seeds (every range drawn per seed, the fault at the same point of the run):

| Scenario | Passing all criteria | Right outcome and fault named | Detection min / median / max (ms) | Needle out after detection, max (ms) |
|---|---|---|---|---|
| fault_depth_dropout | 20 / 20 | 20 | 24 / 27 / 31 | 36 |
| fault_latency_spike | 20 / 20 | 20 | 0 / 1 / 1 | 4 |
| fault_arrhythmia | 20 / 20 | 20 | 280 / 359 / 419 | 16 |
| fault_motion_surge | 18 / 20 | 20 | 105 / 188 / 253 | 108 |
| fault_needle_stuck | 20 / 20 | 20 | 31 / 43 / 70 | 654 |
| fault_thread_not_released | 20 / 20 | 20 | 488 / 561 / 617 | 0 |
| fault_encoder_glitch | 20 / 20 | 20 | 0 / 1 / 2 | 28 |
| fault_vessel_too_close | 20 / 20 | 20 | 38 / 56 / 69 | 28 |

Every run ends with the needle out and the right fault named. In two surge runs a thread placed while the surge
was building is out of tolerance (depth or lateral) before the monitor trips: the surge is caught as it grows, not
before.

### Sim-to-real correlation

`scenarios/thread/bench/hidden.toml` stands in for a bench: fixed motion and tissue values the tool is not given.
`tools/correlate.py` reads only the robot's channels of its log (commands with the controller status, and sensor
frames: encoders, depth samples, needle force), as a real robot would record them, and:

1. extracts the surface height the depth sensor saw while the needle was clear (first 6 s: the robot holds the
   needle away while it learns the motion) and, per insertion, force against the controller's own dimple and depth
   estimates;
2. runs the sim with the model before fitting (the mid value of every range) and compares;
3. fits heart and respiratory rate, harmonic shape and amplitudes (least squares), dimple stiffness, stiffening,
   relaxation time (force against dimple), puncture force (peak minus the damping part), cutting force and friction
   (force against depth after puncture), writes the fitted scenario, runs it, and compares again.

| Metric (sim minus reference) | Before fitting | After fitting |
|---|---|---|
| Surface motion RMSE at best lag (um) | 44.3 | 29.7 |
| Cross-correlation peak | 0.855 | 0.944 |
| Cross-correlation lag (s) | -0.052 | 0.000 |
| Peak-to-peak error (um) | -31.0 | 9.4 |
| Beat period error (s) | 0.021 | 0.005 |
| Puncture (peak) force error (mN) | -0.64 | -0.03 |
| Contact-to-puncture time error (ms) | 0.3 | 1.7 |
| Dimple at puncture error (um) | 1.0 | 6.3 |
| Post-puncture force slope error (mN/mm) | -0.18 | 0.01 |

| Parameter | Prior | Fitted | Hidden |
|---|---|---|---|
| Heart rate (bpm) | 75 | 76.5 | 77 |
| Cardiac peak to peak (um) | 95 | 114.7 | 118 |
| Respiratory rate (per min) | 15 | 14.7 | 14 |
| Respiratory peak to peak (um) | 190 | 219.5 | 210 |
| Stiffness (N/m) | 10.5 | 12.0 | 12.5 |
| Stiffening (per mm) | 1.0 | 1.50 | 1.2 |
| Relaxation (ms) | 12.5 | 13.6 | 15 |
| Puncture force (mN) | 2.0 | 2.49 | 2.4 |
| Cutting force (mN) | 0.4 | 0.49 | 0.5 |
| Friction (mN/mm) | 1.4 | 1.63 | 1.6 |

The motion RMSE does not go to zero after fitting: the reference and the sim draw different beat-to-beat
variability, so the time series can match in rate, shape and amplitude but not beat by beat. Viscous friction and
dimple extent are not fitted (they are not separable from these signals) and stay at their prior.

`--trace-out trace.csv` also writes the reference's surface record as a motion trace;
`scenarios/thread/bench/trace.toml` replays it (`[motion] trace = "trace.csv"`), the route for driving the sim with
a recorded motion rather than the parametric model. CI runs it.

**With real robot logs.** Record the robot's side of the bus (`/thread/bus/command` with the controller status and
`/thread/bus/sensors`) in the same protobuf messages: a real `ThreadBus` server or a converter from the robot's own
log format. Run `python tools/correlate.py robot_run.mcap --scenario scenarios/thread/nominal.toml`. Use the fitted
scenario it writes (`out/correlate/fitted/scenario.toml`) as the new model, keep the before/after table as the
record of how far the model was off, and widen or narrow the ranges of the sweep scenario to what a set of such
logs shows. The tool assumes the robot's geometry and encoder scaling from `models/thread_robot.toml`; a real
system needs its own file.

## Determinism

Two runs of a scenario and seed give the same hash over every logged message; CI checks every thread scenario that
way. The existing results are unchanged: insertion nominal seed 1 still hashes `4e6fe02a1488` and the battery swap
seed 1 `2921cdb7cbc6`.

## Running it

```
cargo build --release -p thread_sim -p thread_robot
python tools/thread_run.py scenarios/thread/*.toml --twice --jobs 4                 # all scenarios, hash compare
python tools/thread_run.py scenarios/thread/nominal.toml --seeds 200 --jobs 6 --prune --out out/sweep
python tools/thread_run.py scenarios/thread/nominal.toml --seeds 200 --jobs 6 --prune --out out/sweep --compensation delayed
python tools/thread_run.py scenarios/thread/nominal.toml --seeds 200 --jobs 6 --prune --out out/sweep --compensation none
python tools/thread_report.py --run out/thread/thread_nominal/1 --sweep predict=out/sweep/thread_nominal \
    --sweep delayed=out/sweep/thread_nominal_delayed --sweep none=out/sweep/thread_nominal_none \
    --faults out/thread --fault-sweep out/fault_sweep --out results/thread
python tools/thread_run.py scenarios/thread/fault_*.toml --seeds 20 --jobs 6 --prune --out out/fault_sweep
python tools/thread_replay.py out/thread/thread_nominal/1/run.mcap results/thread/replay.gif
python tools/thread_run.py scenarios/thread/bench/hidden.toml --out out/bench
python tools/correlate.py out/bench/thread_bench_hidden/7/run.mcap --seed 7
```

A nominal run (about 12 s of simulated time; `duration_s` is only a cap) takes about 1 s of wall time, a real-time
factor near 10; the 200-seed sweep takes about a minute with 6 jobs.

## Limits

* Every number is an assumption. The tissue model is one-dimensional along the needle (a dimple, a cut, friction);
  there is no tissue mass, no needle bending, no thread mechanics beyond holding or letting go, and the patch moves
  as a rigid body apart from the dimple.
* Softer tissue with dimples near a millimetre is outside the stiffness range used; the controller gives up a
  target after 700 um of dimple without puncture.
* The motion model is two periodic trains with variability; real motion has more structure (and the trace option
  is there for it). Only vertical motion drives the depth; lateral motion is a fraction of it.
* The anomaly check stops about 1.5 % of nominal runs with no fault present (safe, but lost time), and cannot tell
  an arrhythmic beat from a surge.
* The depth sensor looks beside the needle; in contact its reading is corrected by a fitted coupling, which is
  the largest source of contact-time estimation error.
* The camera's tissue tracking and vessel segmentation are given (with noise), not simulated from images.
* Correlation has been exercised only against a simulated bench, where the model structure is right by
  construction; real data will show model-form error this cannot.
