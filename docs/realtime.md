# Real-time pacing

By default the sim runs in lockstep as fast as the robot answers: it steps one 2 ms control period as soon as a command arrives. A run is then a function of the scenario and the seed only, but a controller is never tested against a deadline.

`--pace 1` holds each cycle to the wall clock. The controller then gets one real 2 ms period to answer each frame, as it would on a fieldbus. This is a step toward hardware in the loop: the same controller binary, the same bus contract, a real deadline. The run log does not change.

## What it does

- **Schedule.** Command 0 starts the clock at t0. Frame k is sent no earlier than t0 + (k + 1) × period / pace. The sim steps the physics as soon as command k arrives, then sleeps to about 1 ms before the send time and spins the rest: an OS sleep alone can overshoot by a timer tick.
- **No drift.** The schedule is absolute. If the sim falls behind (a late command, or a late wake-up of the sim itself), it sends the next frames as soon as they are ready until it is back on schedule.
- **Measured each cycle**, on the sim's clock:
  - `step_us`: command k in to frame k ready (physics, devices, logging)
  - `send_late_us`: frame k sent minus its scheduled time
  - `response_us`: frame k sent to command k + 1 in. This is the controller's response as a fieldbus master sees it: transport both ways plus the controller's own compute.
- **Deadline miss**: command k + 1 arrives after frame k + 1's scheduled send time.
- **Determinism.** The physics still waits for every command, and no wall-clock number enters the run log. A paced run logs the same messages as an unpaced run of the same seed, so it has the same hash:
  - `crates/sim/tests/lockstep.rs` compares a paced and an unpaced run message by message.
  - CI compares the hash of a paced nominal run with the unpaced one.
  - Measured here: seeds 1 to 20 of `scenarios/nominal.toml`, paced and unpaced, gave 20 identical hashes. Seed 1 is `7171a0272849` both ways, the same as main before this change.

## Using it

```
target/release/sim --scenario scenarios/nominal.toml --port 8350 --out out/run.mcap --pace 1 --timing out/timing.csv
python tools/run.py scenarios/nominal.toml --seeds 20 --jobs 1 --pace 1 --first-port 8350
python examples/python_controller/run.py --pace 1
```

- `--pace 0` (the default) is lockstep as fast as possible. `--pace 0.5` is half speed (4 ms of wall time per cycle), `--pace 2` double speed.
- At the end the sim prints one line, `{"realtime": {"pace": 1, "cycles": ..., "deadline_misses": ..., "response_us": {"p50": ..., "p99": ..., "max": ...}, "step_us": {...}, "send_late_us": {...}}}`, after its real-time factor line.
- `tools/run.py --pace` passes the flag on, copies that report into each run's `summary.json` under `realtime`, and adds a timing table to `--markdown`. It writes the per-cycle CSV next to the run log (`run.timing.csv`: cycle, step_us, send_late_us, response_us, missed).
- Run paced runs one at a time (`--jobs 1`): parallel runs compete for the CPU and disturb each other's timing.
- `python tools/realtime_plot.py --series <label> <timing CSVs> ...` draws the histogram below.

Only the insertion sim has the flag. The thread cell's sim (`thread_sim`) has its own bus server and still runs in lockstep only.

## What a miss means

On real hardware, a command that misses its cycle is not applied in that cycle: the drives run the previous command for another period. That is what the `message_loss` fault with `direction = "command"` models, at the time the scenario sets (`scenarios/fault_message_loss.toml`).

A paced run does not do this: the sim waits for the late command and applies it, so the run stays reproducible. The miss count says how often the controller would have been late with this machine's timing, not what the late command would have done to the arm. To test the controller's reaction to missed commands, use the fault.

A stall of n periods counts as about n misses, because the cycles after it run behind the schedule until the sim catches up. A miss can also start on the sim's side: a large `send_late_us` with a normal response before it means the sim itself woke late.

## Measured

Windows 11 Pro desktop, AMD Ryzen 7 5800X (8 cores, 16 threads), release build. **Not a real-time OS**: no priorities, no CPU pinning. Other programs kept the CPU 51 to 100 % busy during these runs (69 % mean, sampled every 5 s), so the tails below are those of a loaded desktop.

| Controller | Runs | Cycles | Deadline misses | Response p50 / p99 / max | Responses over 2 ms | Step p50 / p99 / max | Send late p50 / p99 / max |
|---|---|---|---|---|---|---|---|
| Rust robot (`crates/robot`), `scenarios/nominal.toml` seeds 1-20 | 20 | 74437 | 122 (0.16 %); 10 runs had none | 133 / 350 / 8715 us | 41 | 152 / 335 / 2584 us | 0.1 / 46 / 20912 us |
| Python controller (`examples/python_controller`), `scenarios/examples/free_motion.toml`, 20 s each | 3 | 30000 | 247 (0.82 %); every run had some | 276 / 504 / 25103 us | 54 | 110 / 187 / 637 us | 0.1 / 83 / 25770 us |

`python tools/run.py scenarios/nominal.toml --seeds 20 --jobs 1 --pace 1` and three runs of `python examples/python_controller/run.py --pace 1 --seconds 20`; percentiles are nearest-rank over all cycles of all runs.

- Both controllers almost always answer well inside the period: the 99th percentile response is 350 us (Rust) and 504 us (Python), a quarter of the period or less.
- The misses come from rare stalls of 2 to 25 ms, and each stall costs several cycles. Only 41 and 54 responses took longer than a period; the other misses are the cycles that followed them, or followed a late wake-up of the sim.
- The Python controller's own work, frame in to command out, took 228 to 501 us at worst per run. The rest of its response is gRPC transport on both sides and thread scheduling.
- The sleep-then-spin wait holds the send time closely: half the frames left within 0.1 us of their scheduled time, 99 % within 46 us (Rust runs) and 83 us (Python runs).

![Controller response time at pace 1: Rust robot and Python controller against the 2 ms period](images/realtime_response.png)

## What it does not do

- **No real-time guarantees.** There is no RTOS, no thread priority, no CPU pinning, and no bound on jitter. A desktop scheduler can delay the sim, the controller or the gRPC threads by milliseconds, as the tails above show.
- **Not a fieldbus.** Frames and commands go over gRPC (HTTP/2) on loopback, not EtherCAT or CAN; there are no distributed clocks.
- **Late commands are not dropped**, so a run's physics never depend on the wall clock (see above).
- **The sim's thread blocks while it waits.** The bus server runs on one thread and has nothing else to do until the frame goes out.
- **Only the insertion sim** is paced; the thread cell is not.
