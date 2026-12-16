# Fidelity checks

Three checks of the physics under the insertion cell (`models/cell.xml`). The first two use neither the joint drives nor the controllers, so they stay valid whatever drive model runs on top. This is simulation evidence about the simulator, not about a real robot.

| Check | What it shows | Result |
|---|---|---|
| (a) Bias torques | MuJoCo's gravity and velocity torques equal our own Newton-Euler sum over the model's bodies | Pass: 2.0e-13 N m worst, limit 1e-6 N m |
| (b) Energy | A freely swinging arm keeps its energy | Pass: 0.197 % drift in 10 s, limit 1 % |
| (c) Time step | Insertion metrics at 0.5, 0.25 and 0.125 ms steps, ideal fidelity | At 0.5 ms: timing, final position, tracking and peak push within 1 % of the 0.125 ms values, misalignment within 0.0003 deg. Seated pull reads 82 % high and final side load 13 % high; both settle from 0.25 ms |

Findings:
- `seated_pull_n` and `final_side_load_n` of the insertion are not converged at a 0.5 ms step. They are 6.63 N and 6.97 N at 0.5 ms, against 3.65 N and 6.19 N at 0.125 ms. Treat their absolute values with care; compare them only between runs at the same step. High fidelity runs at 0.25 ms for this reason ([fidelity.md](fidelity.md)).

## Running them

```
python tools/fidelity.py --images docs/images                # (a), (b): about 35 s
python tools/fidelity.py --convergence --images docs/images  # also (c): release build needed, about 1 minute
python -m pytest tools/tests/test_fidelity.py                # shorter versions of the same checks, about 10 s
```

Results go to `results/fidelity/checks.json`, plots to `docs/images/fidelity_*.png`. Limits are drawn in red. The nightly workflow runs (a) and (b). The checks need the `mujoco` Python package (`tools/requirements-viz.txt`), and the tests skip without it.

## (a) Bias torques

At 50 random poses and joint speeds, `qfrc_bias` from MuJoCo (gravity plus Coriolis and centrifugal torques) is compared, joint by joint, with a recursive Newton-Euler sum we wrote from the model's numbers alone: body positions and orientations, centres of mass, masses, principal inertias, joint axes and anchors. Every body whose chain to the world has only hinge and slide joints is included: the UR10e, the tool and payload, the carrier slide and the floating plug (9 joints).

| Model | Joints x poses | Largest torque | Worst difference | Limit |
|---|---|---|---|---|
| cell.xml | 9 x 50 | 189 N m | 2.0e-13 N m | 1e-6 N m |

The engine treats every link as the model describes it: frames, axes and mass properties all agree, down to rounding. This check cannot catch a wrong inertia value in the model file, because both sides read the same number. `model_matches_the_dh_parameters_and_tool_of_robot_toml` in `crates/sim/src/kinematics.rs` checks the arm's kinematics against the UR10e DH table in `models/robot.toml`.

![Bias torques](images/fidelity_bias.png)

## (b) Energy

A copy of the cell is made with every loss and every constraint removed:
- joint damping, joint friction, armature and joint springs set to 0,
- contacts, joint limits and equality constraints off,
- slide joints (the carrier and the floating plug) frozen, since without their limits they drift apart.

The arm first settles at its hanging rest. Each joint then gets a random speed of up to 0.5 rad/s, and the arm swings freely for 10 s. Energy is our own sum, kinetic plus gravity, over the same bodies as in (a). With no losses it should stay constant.

| Model | Integrator, step | Peak kinetic energy | Worst drift | Limit |
|---|---|---|---|---|
| cell.xml | implicitfast, 0.5 ms (as used) | 1.55 J | 0.197 % | 1 % |
| cell.xml | implicitfast, 0.25 ms | 1.55 J | 0.0975 % | 1 % |
| cell.xml | RK4, 0.5 ms | 1.55 J | 2e-10 % | 0.001 % |

The drift halves when the step halves, as a first-order integrator should. With RK4 it vanishes, so the energy sum and the model agree and the drift comes from the integrator alone. The energy wanders about zero rather than drifting one way: between -0.13 % and +0.20 % at 0.5 ms.

![Energy](images/fidelity_energy.png)

## (c) Time-step convergence

The insertion nominal scenario (seed 1) runs at physics steps of 0.5 ms (the scenario's), 0.25 ms and 0.125 ms. Each run uses a copy of `scenarios/nominal.toml` with only `physics_dt_s` and the name changed. The runs use ideal fidelity: high fidelity caps the step at 0.25 ms, so its 0.5 ms run would repeat the 0.25 ms one. The control period stays 2 ms. A metric counts as converged when halving the step from 0.25 to 0.125 ms changes it by at most 5 %, or by a small absolute amount for values near zero (0.02 mm, 0.02 deg, 0.5 N, 0.01 s).

| Metric | 0.5 ms | 0.25 ms | 0.125 ms | 0.5 ms vs 0.125 ms | Converged |
|---|---|---|---|---|---|
| peak_push_n | 36.73 | 38.09 | 37.00 | -0.7 % | yes (moves 3 to 4 % with the step; a contact peak) |
| insertion_time_s | 4.664 | 4.664 | 4.666 | 0.0 % | yes |
| final_position_error_mm | 0.0970 | 0.0970 | 0.0975 | -0.5 % | yes |
| final_side_load_n | 6.97 | 6.20 | 6.19 | +12.6 % | yes, from 0.25 ms |
| misalignment_deg | 0.00305 | 0.00313 | 0.00330 | -7.7 % | yes (0.0003 deg apart, under the 0.02 deg floor) |
| tracking_rms_mm | 0.1631 | 0.1631 | 0.1630 | +0.1 % | yes |
| tracking_max_mm | 0.4492 | 0.4499 | 0.4500 | -0.2 % | yes |
| seated_pull_n | 6.63 | 3.83 | 3.65 | +81.6 % | yes, from 0.25 ms |

All three runs succeed. Timing, final position and tracking are insensitive to the step. The two force metrics read once the plug is seated (seated pull, final side load) are not converged at 0.5 ms. They come from stiff contacts at rest, which the coarser step resolves poorly. Peak push moves by 3 to 4 % between steps without a trend, as expected of a contact peak sampled once per step.

![Convergence](images/fidelity_convergence.png)

## What these checks do not cover

- The joint drives and the controllers: (a) and (b) are meant to stay valid when the drive model changes.
- Whether the model's masses, inertias, friction coefficients and contact stiffness match real hardware. Every check reads the model's own numbers.
- Contact forces, except through the insertion metrics in (c).
- The needle-insertion cell (`models/thread_cell.xml`).
