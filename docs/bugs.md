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

## 11. Impaired arm dragged by the moving socket after a safe stop (found by the nightly sweep)
- Symptom: 3 of 1600 nightly runs (stuck_joint seed 53, torque_limit seeds 53 and 85) stopped 48-53 mm deep, joints still at 17-27 mrad/s and rails at up to 137 N, so `safe_abort` failed its at-rest test.
- Cause: holding still inside a socket that breathes and beats is impossible without fighting it: the rails carry the plug and the socket drags the arm through its drives; it never settles, and riding it is worse for an impaired arm (a stuck joint's motion is not what the model commands: rails rose to 374 N).
- Fix: sound arms ride the socket in place giving way to contact (rails 6-13 N, down from up to 86 N), impaired arms hold still; at rest now also means moving only with the socket (tools/check.py, docs/architecture.md).
