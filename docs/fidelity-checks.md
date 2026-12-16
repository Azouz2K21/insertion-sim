# Fidelity checks

Four checks of the physics under both cells, the insertion cell (`models/cell.xml`) and the battery swap cell (`models/swap_cell.xml`). None of them uses the joint drives or the controllers, so they stay valid whatever drive model runs on top. This is simulation evidence about the simulator, not about a real robot.

| Check | What it shows | Result |
|---|---|---|
| (a) Bias torques | MuJoCo's gravity and velocity torques equal our own Newton-Euler sum over the model's bodies | Pass: 2e-13 N m worst, limit 1e-6 N m |
| (b) Energy | A freely swinging arm keeps its energy | Pass: 0.20 % (insertion) and 0.37 % (swap) drift in 10 s, limit 1 % |
| (c) Time step | Insertion metrics at 0.5, 0.25 and 0.125 ms steps | At the default 0.5 ms: timing, final position, tracking and peak push within 1 % of the 0.125 ms values, misalignment within 0.0003 deg. Seated pull reads 82 % high and final side load 13 % high; both settle from 0.25 ms. Swap not run (no step option) |
| (d) Rest | The charged battery in its rack slot and the drone on the pad settle and stay put | Pass: under 3 nm drift, support force equal to the weight within 1e-8 % |

Findings:
- `seated_pull_n` and `final_side_load_n` of the insertion are not converged at the default 0.5 ms step. They are 6.63 N and 6.97 N at 0.5 ms, against 3.65 N and 6.19 N at 0.125 ms. Treat their absolute values with care; compare them only between runs at the same step.
- The swap binary fixes its physics step at 0.5 ms (`DT` in `crates/swap/src/cell.rs`). A swap convergence run needs the physics loop in `period()` to take its step from the model, plus a `--physics-dt` option. That change is in a file this branch does not edit. `tools/fidelity.py --convergence` runs the swap part as soon as `swap --help` lists `--physics-dt`.

## Running them

```
python tools/fidelity.py --images docs/images                # (a), (b), (d): about 45 s
python tools/fidelity.py --convergence --images docs/images  # also (c): release build needed, about 3 minutes
python -m pytest tools/tests/test_fidelity.py                # shorter versions of the same checks, about 10 s
```

Results go to `results/fidelity/checks.json`, plots to `docs/images/fidelity_*.png`. Limits are drawn in red. The nightly workflow runs the first command. The checks need the `mujoco` Python package (`tools/requirements-viz.txt`), and the tests skip without it.

## (a) Bias torques

At 50 random poses and joint speeds, `qfrc_bias` from MuJoCo (gravity plus Coriolis and centrifugal torques) is compared, joint by joint, with a recursive Newton-Euler sum we wrote from the model's numbers alone: body positions and orientations, centres of mass, masses, principal inertias, joint axes and anchors. Every body whose chain to the world has only hinge and slide joints is included:
- insertion cell: the UR10e, the tool and payload, the carrier slide and the floating plug (9 joints).
- swap cell: both UR10e arms with their grippers (16 joints).

| Model | Joints x poses | Largest torque | Worst difference | Limit |
|---|---|---|---|---|
| cell.xml | 9 x 50 | 189 N m | 2.0e-13 N m | 1e-6 N m |
| swap_cell.xml | 16 x 50 | 134 N m | 2.0e-13 N m | 1e-6 N m |

The engine treats every link as the model describes it: frames, axes and mass properties all agree, down to rounding. This check cannot catch a wrong inertia value in the model file, because both sides read the same number. `tools/tests/test_swap_arms.py` checks the arms' kinematics against the UR10e DH table in `models/robot.toml`.

![Bias torques](images/fidelity_bias.png)

## (b) Energy

A copy of each cell is made with every loss and every constraint removed:
- joint damping, joint friction, armature and joint springs set to 0,
- contacts, joint limits and equality constraints off,
- slide joints (fingers, carrier, floating plug, buttons) frozen, since without their limits they drift apart.

The arms first settle at their hanging rest. Each joint then gets a random speed of up to 0.5 rad/s, and the arms swing freely for 10 s. For scale, swap seed 1 peaks at 0.75 rad/s. Energy is our own sum, kinetic plus gravity, over the same bodies as in (a). With no losses it should stay constant.

| Model | Integrator, step | Peak kinetic energy | Worst drift | Limit |
|---|---|---|---|---|
| cell.xml | implicitfast, 0.5 ms (as used) | 1.55 J | 0.197 % | 1 % |
| cell.xml | implicitfast, 0.25 ms | 1.55 J | 0.097 % | 1 % |
| cell.xml | RK4, 0.5 ms | 1.55 J | 2e-10 % | 0.001 % |
| swap_cell.xml | implicitfast, 0.5 ms (as used) | 1.03 J | 0.367 % | 1 % |
| swap_cell.xml | implicitfast, 0.25 ms | 1.03 J | 0.183 % | 1 % |
| swap_cell.xml | RK4, 0.5 ms | 1.03 J | 8e-11 % | 0.001 % |

The drift halves when the step halves, as a first-order integrator should. With RK4 it vanishes, so the energy sum and the model agree and the drift comes from the integrator alone. The swap arms lose a little energy over time (0.37 % in 10 s); the insertion arm wanders about zero. In a trial outside the script, arms dropped from random poses reached 300 to 460 J at joint speeds far above the UR10e limits. There the same integrator drifted 2 to 20 % at 0.5 ms. The cells never move like that, but a test that does needs a smaller step.

![Energy](images/fidelity_energy.png)

## (c) Time-step convergence

The insertion nominal scenario (seed 1) runs at physics steps of 0.5 ms (the default), 0.25 ms and 0.125 ms. Each run uses a copy of `scenarios/nominal.toml` with only `physics_dt_s` and the name changed. The control period stays 2 ms. A metric counts as converged when halving the step from 0.25 to 0.125 ms changes it by at most 5 %, or by a small absolute amount for values near zero (0.02 mm, 0.02 deg, 0.5 N, 0.01 s).

| Metric | 0.5 ms | 0.25 ms | 0.125 ms | 0.5 ms vs 0.125 ms | Converged |
|---|---|---|---|---|---|
| peak_push_n | 36.73 | 38.09 | 37.00 | -0.7 % | yes (moves 3 % with the step; a contact peak) |
| insertion_time_s | 4.664 | 4.664 | 4.666 | 0.0 % | yes |
| final_position_error_mm | 0.0970 | 0.0970 | 0.0975 | -0.5 % | yes |
| final_side_load_n | 6.97 | 6.20 | 6.19 | +12.6 % | yes, from 0.25 ms |
| misalignment_deg | 0.00305 | 0.00313 | 0.00330 | -7.7 % | yes (0.0003 deg apart, under the 0.02 deg floor) |
| tracking_rms_mm | 0.1631 | 0.1631 | 0.1630 | 0.0 % | yes |
| tracking_max_mm | 0.4492 | 0.4499 | 0.4500 | -0.2 % | yes |
| seated_pull_n | 6.63 | 3.83 | 3.65 | +81.6 % | yes, from 0.25 ms |

All three runs succeed. Timing, final position and tracking are insensitive to the step. The two force metrics read once the plug is seated (seated pull, final side load) are not converged at the default step. They come from stiff contacts at rest, which the coarser step resolves poorly. Peak push moves by 3 % between steps without a trend, as expected of a contact peak sampled once per step.

The swap could not be run at other steps: see the findings at the top.

![Convergence](images/fidelity_convergence.png)

## (d) Contacts at rest

Both swap arms are held at their home poses with open grippers: joint positions are reset every step, so the drives play no part. Two rest cases run together for 5 s:
- battery 2 (0.61 kg) in rack slot 2, where the cell starts it;
- the drone with battery 1 latched (2.01 kg), placed 0.5 mm above the pad's landing pose.

After 0.5 s of settling, each must stay within these limits:

| Limit | Battery 2 in slot 2 | Drone on the pad |
|---|---|---|
| Drift from the settled pose, limit 0.1 mm | 2.5e-6 mm | 7.8e-9 mm |
| Turn from the settled pose | 0 deg | 0 deg |
| Speed, limit 1 mm/s | 5.6e-7 mm/s | 2.0e-8 mm/s |
| Contact support force, limit 100 % +- 1 % of the weight | 100.000 % | 100.000 % |
| Support force jitter (std), limit 2 % | 3e-10 % | 1e-9 % |

Both settle within 0.1 s; the drone drops its 0.5 mm onto the pad. After that the contacts carry exactly the weight with no jitter. The battery creeps at 6e-7 mm/s, 2.5 nm over the 4.5 s window, far below anything that matters.

![Rest](images/fidelity_rest.png)

## What these checks do not cover

- The joint drives, the controllers and the grasp. The checks are meant to stay valid when the drive model changes.
- Whether the model's masses, inertias, friction coefficients and contact stiffness match real hardware. Every check reads the model's own numbers.
- Contact forces while parts slide or impact. Only contacts at rest are checked, plus the insertion metrics in (c).
