# Live dashboard

A browser screen that shows the battery-swap cell while it runs: the 3D view, every metric against its limit, the checks and the events, with controls that change the run live.

![The live dashboard while arm B frees the depleted battery](images/live-dashboard.png)

*The dashboard on `swap --live`, 28.5 s into a run: arm B has pushed the latch button of battery 1 past the 3 mm release (3.94 mm) and holds the battery.*

## Run it

```
python tools/live.py                 # build swap if needed, start swap --live, open http://127.0.0.1:8370
python tools/live.py --mock          # the same on the built-in mock of the protocol, no build
python tools/live.py --speed 0.5     # start at half speed (the page changes it too)
```

Other flags: `--port` (default: the first free port in 8370-8379), `--no-build`, `--no-browser`, `--fps` (3D view, default 18). Ctrl+C stops the server and the cell.

The page needs no internet: plain HTML, CSS and JavaScript served by the script, charts drawn on canvas. The 3D view needs the replay packages (`pip install -r tools/requirements-viz.txt`: MuJoCo and Pillow). Without them everything else works and the view says why it is off.

## What each panel shows

- **Header.** Mock or live, the run state (running, paused, checks failing, safe stop, done, disconnected), the current step, sim time and sim speed.
- **Sequence.** One chip per step: done (green, with its duration), current (blue, red while a check fails or after a safe stop, with its elapsed time), pending.
- **3D view.** The cell rendered with MuJoCo at the latest state, about 18 frames per second. Presets: whole cell, swap station, latch button, charging rack, landing pad. Drag to orbit, wheel to zoom, double-click to go back to the preset. The chips show the latch (locked or open) and the button travel.
- **Charts**, scrolling with sim time (window 15 s, 30 s, 60 s or the whole run; hover for values; dotted lines mark step starts):
  - arm A and arm B joint torques, each joint as % of its torque limit, with the 100 % limit;
  - tip tracking error of both arms (mm) against its limit;
  - forces: latch button, drone contact and both grips (N), each with its limit;
  - latch button travel (mm) with the release and latch thresholds, shaded while the latch is open;
  - state of charge of both batteries (%).
- **Checks.** Every check of the run with its value now, its peak and its limit. Green within limits, amber above 80 % of the limit, red while it fails, orange once it has failed earlier in the run.
- **Events.** Newest first: steps, latch, grips, warnings (amber) and errors (red). Lines marked *you* are changes made from the page.

## Controls

- **Parameters.** One slider and number box per parameter the cell offers, with its unit, range and description. A change is sent while the slider moves and takes effect at once; the event log shows it and the cell's answer. The arrow button puts the default back.
- **Faults.** A switch per fault the cell can inject; on and off at any time.
- **Run.** Pause and resume, sim speed 0.25x to 4x, restart (the cell starts the sequence over with the same parameters; swap clears the faults, the mock keeps them).

## How it works

```
 swap --live (or tools/live_mock.py)        tools/live.py                         browser (tools/live/)
   stdout: hello, state ~30/s, events  ───► relay: keeps hello, last 90 s, events ──► /events  Server-Sent Events
   stdin:  set, fault, pause, speed,   ◄─── POST /command (checked, logged)       ◄── controls
           restart                          viewer: MuJoCo at the latest qpos    ──► /stream.mjpg  MJPEG
                                            POST /camera (preset, orbit, zoom)   ◄── view buttons and drag
```

The cell speaks one JSON object per line. Its first line, `hello`, names the model, the steps, the parameters (value, range, unit, description), the faults and the checks (limit, unit); the page builds its step bar, checks table and controls from it. Then comes a `state` about every 33 ms (qpos, both arms' joints, torques and tips, forces, button travel, latch, charge, checks, active faults and parameters) and an `event` when something happens. Commands go back on stdin, one per line: `{"set": {"name": value}}`, `{"fault": "name", "on": true}`, `{"pause": true}`, `{"speed": 2}`, `{"restart": true}`.

The cell keeps sending states after the run ends; the event `sequence done` or `safe stop: <why>` says how it ended, and the page shows done or safe stop until the next restart. The swap cell's hello has no latch thresholds, so `live.py` adds its 3 mm release and 0.5 mm latch (`crates/swap/src/latch.rs`) for the button travel chart.

A page that opens late gets the hello, the last 90 s of states (thinned to 900) and the recent events, so its charts start full. A restart of the cell (sim time going back) clears the charts. The server is Python's standard library only (`http.server`); the 3D view is the only part that uses MuJoCo and Pillow.

## The mock

`tools/live_mock.py` stands in for `swap --live` with the same protocol, so the dashboard can be built and tested without the real cell: two simple six-joint arms (`tools/live/mock_cell.xml`) run a ten-step swap with plausible torques, tracking errors, forces, latch travel and charge. Its parameters and faults act on the run: a press force under about 32 N stalls at the latch, a low grip lets the battery slip, a high gain rings, `stuck_joint_B` drives arm B's tip off its path until the cell holds.

## Batch run and replay

```
python tools/swap.py             # build, run seed 1 twice, compare, render the replay, print steps and checks
python tools/swap.py --offline   # the precomputed run in results/swap/, nothing built or run
python tools/swap.py --mock      # the same on the mock
python tools/swap_replay.py out/swap/1/run.jsonl   # only the replay of a log
```

`tools/swap.py` runs `swap --seed 1 --out out/swap/1 --log-jsonl out/swap/1/run.jsonl` and the same into `out/swap/1/repeat`, then:

- compares the two runs' summary hashes and the sha256 of their logs, which must match byte for byte;
- prints a table of the steps (start, end, duration, timeout) and the checks (peak, last, limit, ok or the time it first failed);
- exits 0 only if the sequence is done, deterministic and every check passed.

`--save` copies the result, the summary and the replay into `results/swap/` (about 3 MB) for `--offline`.

`tools/swap_replay.py` turns the JSON-lines log (the same hello, state and event lines as `--live`) into `replay.gif` (960 x 544, 10 fps, one 127-colour palette, under 2 MB) and `replay.mp4` next to it. The 3D view is on the left and a status panel on the right: the step list with durations, latch button travel against its thresholds, both batteries' charge and the checks. While the latch button is pressed, and for a moment after the latch releases or ticks back in, a zoomed inset shows the button, and the GIF slows from 5x to 1x sim speed.

![Replay of seed 1](../results/swap/replay.gif)

## Tests

`python -m pytest tools/tests/test_live.py tools/tests/test_swap.py tools/tests/test_swap_replay.py`: protocol checks on the hello and the states, command checking and forwarding (params, faults, pause, speed, restart), the late-joiner backlog, SSE and MJPEG framing, the HTTP endpoints, the mock's kinematics against its MuJoCo model and frame rendering with a stand-in renderer. The camera presets find their targets in `models/swap_cell.xml`. `swap.py` runs on the mock twice and checks the comparison, the tables and `--offline`, and the replay's press windows, frame timing, size and inset are checked with a stand-in renderer. They run on the mock without a browser and skip the MuJoCo parts when it is not installed.
