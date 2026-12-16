# From a robot log to a regression test

A failed insertion is logged on the robot. The log alone becomes a sim scenario, the sim reproduces the failure, the controller is fixed, and the scenario stays in CI as a regression test. This page walks the loop once, for bug 6 in `docs/bugs.md`.

## The bug

Bug 6, plug jammed on the zero-clearance rails. Position control is stiff, so every tracking error against rails with no clearance turns into side load and friction. The fix is in the controller: in the socket the arm gives way to contact forces at 0.2 mm/s per newton (`carried` and `hold_seated` in `crates/controller/src/controller.rs`, `give_way_m_s_per_n` in `models/robot.toml`).

Why this bug: it was fixed in the controller, not in the model, and everything that triggers it is in data a robot records. The tracker gives the socket pose and motion, and the wrist sensor gives the push and the side load.

The controller before the fix is today's main with the give-way removed (`tests/field_logs/rail_jam_prefix.patch`, 6 lines). The fix commit, eaf2722, also fixed bugs 1 to 5. Its parent (dd755fc) still has the seat at 20 mm (bug 1), so it stops long before the rails could jam.

## The loop

Commands run from the repo root in Git Bash. The pre-fix build lives in a second worktree. `--first-port 8350` keeps these runs clear of other worktrees running on the same machine (see Limits).

**1. Build the controller as it was in the field**

```
git worktree add ../prefix bfe7d1f
git -C ../prefix apply "$PWD/tests/field_logs/rail_jam_prefix.patch"
(cd ../prefix && cargo build --release)
cargo build --release
```

**2. Record the failure, keep only what the robot records**

```
python tools/run.py scenarios/nominal.toml --seeds 200 --jobs 4 --first-port 8350 --bin-dir ../prefix/target/release --out out/prefix
python tools/sweep.py out/prefix
python tools/robotlog.py out/prefix/nominal/2/run.mcap tests/field_logs/rail_jam.mcap --until 11
```

With the controller before the fix, 197 of 200 nominal runs fail:
- 71 jam and stop on `insert_timeout`.
- 126 of the 129 that seat leave the payload pressed into the rails (side load up to 170 N).

Today's controller passes 200 of 200 (`python tools/run.py scenarios/nominal.toml --seeds 200 --jobs 4 --first-port 8350 --out out/fixed`, side load 5.8 N median, 19.6 N max).

Seed 2 is the first run that jams: Insert at 1.61 s, still 1.2 mm short of the seat when the 6 s insertion limit stops it at 7.61 s, then a retract. The field log keeps only `/bus/command` and `/bus/sensors`, the two channels a robot records. The sim's `/run`, `/truth` and `/events` are dropped. These two channels still came to 2.18 MB for the 16 s run, so the log is cut at 11 s, 3.4 s into the retract: 1.54 MB, 11001 messages.

**3. Turn the log into a scenario**

```
python tools/repro.py tests/field_logs/rail_jam.mcap -o scenarios/regressions/rail_jam.toml --rail-friction 0.40
```

`repro.py` reads only the two bus channels; a test checks that adding `/truth` changes nothing. From them it fits:
- the socket pose: offsets 0.21, 1.15 and 1.42 mm from the nominal pose, yaw -0.56 deg
- the breathing and heartbeat motion
- the start pose and the device noise and latencies

It finds no fault windows, and its criteria are the requirements of `scenarios/nominal.toml`. The rail friction is not in the log: `--rail-friction 0.40` is an assumption (see Limits).

Changes to `repro.py` needed for this log:
- **Socket motion.** In contact the plug pushes the socket's sprung carrier along its axis, and the tracker sees that. The fit used to read it as extra socket motion along the axis. Now the motion is fitted across the axis only, and the position along the axis comes from before Insert.
- **Force steps.** The jam's stick-slip and the retract made force steps of over 10 N, which were read as `ft_bias` sensor faults. Force steps now count as sensor bias only before Insert, when nothing touches the plug.
- **Force noise** is measured before contact.
- **Duration** is the log's length plus 10 s, because the robot ends the run.
- **Criteria** are read from `scenarios/nominal.toml`.
- **Name:** `-o` names the scenario after the file.

**4. Reproduce, then fix**

```
python tools/run.py scenarios/regressions/rail_jam.toml --seeds 8 --jobs 4 --first-port 8350 --bin-dir ../prefix/target/release --out out/repro-prefix
python tools/run.py scenarios/regressions/rail_jam.toml --seeds 8 --jobs 4 --first-port 8350 --out out/repro-fixed
python tools/compare.py --run "field log, pre-fix" tests/field_logs/rail_jam.mcap --run "reproduction, pre-fix" out/repro-prefix/rail_jam/1/run.mcap --run "reproduction, fixed" out/repro-fixed/rail_jam/1/run.mcap --plot docs/images/rail_jam.png
```

`compare.py` reads only the bus channels. It reports the forces the way the robot measured them: the wrist sensor zeroed over the last 0.1 s of Align, split into push along the plug axis and side load across it. Depth is the controller's tool target on the tracked socket axis.

| Run | Insert (s) | Done (s) | End state | Peak push (N) | Peak side load (N) | Deepest (mm) |
|---|---|---|---|---|---|---|
| field log, pre-fix | 1.61 | - | SafeStop (insert_timeout) at 7.61 s | 66 | 96 | 227.8 |
| reproduction, pre-fix, seed 1 | 1.61 | - | SafeStop (insert_timeout) at 7.61 s | 73 | 107 | 223.5 |
| reproduction, pre-fix, seeds 1-8 | 1.58-1.88 | - | 8 of 8 SafeStop (insert_timeout) | 65-81 | 98-158 | 218.0-228.2 |
| reproduction, fixed, seeds 1-8 | 1.58-1.88 | 6.27-6.67 | 8 of 8 Done | 43-46 | 35-40 | 229.3-229.4 |

The seat is at 229 mm. The timeout always comes 6.0 s after Insert (the `insert_timeout_s` limit).

The sim's own check (`tools/check.py`, true contact forces) gives:
- **Field log:** peak push 70.1 N. Checked on the full run before the cut: `python tools/check.py out/prefix/nominal/2/run.mcap scenarios/nominal.toml`.
- **Reproduction before the fix, seed 1:** peak push 87.9 N.
- **Fixed, seed 1:** passes every criterion. Insertion 4.67 s, final error 0.10 mm, side load 0.9 N, seated pull 6.1 N, peak push 54.3 N.

![Side load, push and depth against time: field log, reproduction before the fix, reproduction after the fix](images/rail_jam.png)

**5. Keep it as a regression test**

`scenarios/regressions/rail_jam.toml` runs in the CI smoke suite (`scenarios/regressions/*.toml`), twice, with the two run hashes compared:

```
python tools/run.py scenarios/regressions/rail_jam.toml --twice --first-port 8350
```

Today's controller passes, and both runs hash to 58b419fdb7ff. It passes 100 of 100 noise seeds too (`--seeds 100 --jobs 4`), so the nightly sweep can run the scenario as well. The controller before the fix fails it on the outcome: `insert_timeout` instead of seated.

## Limits

- **Friction is not in the log.** The scenario assumes 0.40, the top of the range the nominal scenario draws from (0.15 to 0.40), so the test is at least as hard as the field. The jam depends on it. Before the fix, over 8 noise seeds each:

  | Rail friction | Jams | The others |
  |---|---|---|
  | 0.15 | 0 of 8 | seat, side load 82-137 N |
  | 0.20 (the model's, no `--rail-friction`) | 2 of 8 | seat, side load 73-134 N |
  | 0.40 | 8 of 8 | - |

  All of these fail the requirements. At 0.40 the peak push overshoots the log: 73 N against 66 N at the wrist, 87.9 N against 70.1 N in the sim's own check. The field friction was likely lower.

  Commands: `python tools/repro.py tests/field_logs/rail_jam.mcap -o out/rail_jam_model.toml` (and `-o out/rail_jam_mu015.toml --rail-friction 0.15`), then `tools/run.py` with `--seeds 8` and the pre-fix `--bin-dir`, and `tools/compare.py` on the runs.
- **Other things the log cannot tell**, taken from the model: the physics step, carrier stiffness and damping, rail and connector geometry, payload mass. Also the noise realisation: the scenario uses its own seed 1, not the field's noise.
- **Motion along the socket axis is not reproduced.** It cannot be told apart from our own push on the sprung carrier. Here breathing is vertical and the axis horizontal, so nothing is lost.
- **Motion fit.** The 11 s log holds under three breathing cycles. The fit gives 1.94 mm at 0.246 Hz (the cell: 2.0 mm at 0.25 Hz) and a 0.15 mm component at 0.31 Hz that the cell does not have.
- **Forces as the robot measured them** are zeroed at the end of Align. They are valid while the tool keeps the insertion orientation. In SafeStop the plotted depth is the retract target, not the plug.
- **The controller before the fix is rebuilt, not historical:** today's main minus the give-way. The historical commit has five other bugs.
- **New criterion, `max_final_side_load_n` (40 N).** The jam fails the existing outcome criterion on its own. But the seated runs of the bug (side load up to 170 N) passed every existing criterion, so this criterion was added for them. It is in `docs/scenario-format.md` and `docs/architecture.md`.
- **Shared ports.** Runs from several worktrees on one machine collided on ports 8300-8303. A robot then drove another worktree's sim ("this run has already been driven"). That is why these commands use `--first-port`.
