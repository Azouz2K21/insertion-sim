# Bugs found in integration

Each found by running the robot against the real sim (`python tools/run.py scenarios/nominal.toml --seeds N --jobs 4`).

## 1. Done at 20 mm, seat at 229 mm
- Symptom: the robot reported Done 209 mm short of the seat; the check failed.
- Cause: the seat depth was a controller constant (0.02 m) unrelated to the socket model.
- Fix: one `[socket] seat_depth_m` in `models/robot.toml`; a sim test checks it against the model's seat site.

## 2. Plug driven onto the end stop in Done (158 N)
- Symptom: Done held 30 N of push and the peak hit 158 N on the end stop, 0.5 mm past the seat.
- Cause: in contact the controller fed forward the socket's velocity along its axis, which is the sprung carrier giving way to our own push.
- Fix: in Insert and Done only the motion across the axis is fed forward; the speed falls with the distance left to the seat.

## 3. Connector friction ignored the socket's motion (sim)
- Symptom: the plug crept 0.4 mm past the seat after stopping.
- Cause: the connector's sliding force used the tip's absolute speed, so the socket springing back over a stopped plug felt no friction.
- Fix: the sliding speed is the tip's speed relative to the seat.

## 4. Soft drive velocity loops
- Symptom: 0.5 mm steady tracking error during the fast insertion; the arm needed seconds to let go of the push.
- Cause: drive gains (kp 400 N m s/rad, integral at 10/s) let the velocity lag any change of gravity or contact load.
- Fix: kp four times higher (about 25 Hz with the model's inertias) and the integral at 40 times kp.

## 5. Square ends of the bottom rails (model)
- Symptom: 3 of 8 seeds aborted on force_limit (up to 357 N) as the plug entered the mouth.
- Cause: the bottom rails end flush with the mouth at zero clearance with no lead-in, so a plug 0.05 mm low struck them head on.
- Fix: the bottom rails end in a 20 mm lead-in falling 1 mm, like the top rails.

## 6. Plug jammed on the zero-clearance rails
- Symptom: 40 N rail loads and the plug locked 0.3 mm off the seat.
- Cause: stiff position control against rails with zero clearance: every tracking error became a contact force and friction.
- Fix: in the socket the arm gives way to contact forces at 0.2 mm/s per newton (across the axis in Insert, all of it in Done).
- Regression: `scenarios/regressions/rail_jam.toml`, made from a robot log of the controller before this fix (`docs/repro-loop.md`).

## 7. Robot exited while still backing out
- Symptom: a safe stop in a soft jam ended with the plug still pressed.
- Cause: the end hold counted from entering SafeStop, not from the end of the back-out.
- Fix: the end hold starts once the back-out is over.

## 8. Safe stop held still inside the moving socket
- Symptom: after a jam the plug sat 205 mm deep while the socket kept moving; rail loads climbed to 168 N and the wrist crept.
- Cause: the safe state stopped the arm in the rails of a socket that keeps breathing.
- Fix: for insertion faults (force limit, timeout) the healthy arm pulls the plug out riding the socket, then stands clear.

## 9. Tool acceleration read as contact
- Symptom: 13 N of "contact" in free space during the approach, against a 15 N ft_bias limit.
- Cause: the 6.33 kg tool accelerating at the approach's 2 m/s2 loads the wrist sensor.
- Fix: free-space limit 20 N; a 30 N bias step is still caught in 12 ms.

## 10. Payload caught the square end of the bottom rail
- Symptom: one nominal seed in 200 read a single 136 N push exactly at 20 mm deep, where the lead-in meets the rail.
- Cause: lead-in and rail met flush; the payload, pressed a little into the zero-clearance rail, met the rail's end face as a contact.
- Fix: the lead-in ends 0.05 mm above the rail, so the payload steps down onto the rail instead of into its end.

## 11. Seated plug pulled out at 18.7 N; the wrist sensor could not feel the connector (sim)
- Symptom: in Done the true axial force went to -18.7 N (nominal seed 1), a pull on the seated plug; over 200 seeds the pull was 15.6 N median, 21.9 N max. The robot's wrist sensor read about 0 N throughout, even while the connector resisted the push with 34 N.
- Evidence: with the socket motion off the pull stays (-11.6 N), so the moving socket is not the cause; Retract never runs; the pull is the connector's sliding friction (-15.8 of -18.7 N) with the plug moving out at 1 mm/s. The robot, feeling nothing, pushed 0.35 mm past the seat, then pulled the plug back to the seat point.
- Cause: the sim applied the connector force with `mj_applyFT` into `qfrc_applied` (joint space). MuJoCo's force sensors are built from body forces (contacts, constraints, `xfrc_applied`), so they never saw it.
- Fix: the connector force goes into `xfrc_applied` as a Cartesian body force. Test `force_sensor_feels_a_force_applied_to_a_body_below_it` read 0 N before the fix. New criterion `max_seated_pull_n = 15` (under half the 34 N connector friction that holds the plug); regression scenario `scenarios/regressions/seated_pull.toml` (seed 73): 21.9 N before, 2.7 N after. With the force felt, the insertion slows in the connector as designed (4.34 s to 4.66 s) and the final error falls from 0.18 to 0.10 mm. Plot: `docs/images/seated-pull-before-after.png`, made with `python tools/force_check.py <before.mcap> <after.mcap> -o ...`.
- After the fix, over 200 nominal seeds: seated pull 4.1 N median, 7.9 N p95, 9.9 N max. What remains is the Done hold returning the plug to the seat point, and the robot now feels it. Two other holds were tried: force-only along the axis, and a slower give-way. Both were worse in the sim (up to 21.7 N), so the seat-point hold stays.

## 12. Impaired arm dragged by the moving socket after a safe stop (found by the nightly sweep)
- Symptom: 3 of 1600 nightly runs (stuck_joint seed 53, torque_limit seeds 53 and 85) stopped 48-53 mm deep, joints still at 17-27 mrad/s and rails at up to 137 N, so `safe_abort` failed its at-rest test.
- Cause: holding still inside a socket that breathes and beats is impossible without fighting it: the rails carry the plug and the socket drags the arm through its drives; it never settles, and riding it is worse for an impaired arm (a stuck joint's motion is not what the model commands: rails rose to 374 N).
- Fix: sound arms ride the socket in place giving way to contact (rails at the end 12 / 19 / 27 N median / p95 / max over 200 latency_spike seeds, where holding still reached 86 N), impaired arms hold still; at rest now also means moving under 1 mm against the socket over the last 0.5 s (tools/check.py, docs/architecture.md).
