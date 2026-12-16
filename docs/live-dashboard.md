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

`tools/swap.py` also renders `two-arm-swap.mp4` with `tools/swap_video.py` (`--no-video` skips it). `--save` copies the result, the summary, the replay and the video into `results/swap/` (about 13 MB) for `--offline`.

`tools/swap_replay.py` turns the JSON-lines log (the same hello, state and event lines as `--live`) into `replay.gif` (960 x 544, 10 fps, one 127-colour palette, under 2 MB) and `replay.mp4` next to it. The 3D view is on the left and a status panel on the right: the step list with durations, latch button travel against its thresholds, both batteries' charge and the checks. While the latch button is pressed, and for a moment after the latch releases or ticks back in, a zoomed inset shows the button, and the GIF slows from 6x to 1x sim speed.

![Replay of seed 1](../results/swap/replay.gif)

`python tools/swap_video.py out/swap/1/run.jsonl` writes `results/swap/two-arm-swap.mp4`: 1920 x 1080 at 30 fps, about 40 s, under 10 MB. The camera follows each step, the clip slows to real time around the latch release and the tick, and an overlay names the step and shows both batteries and the latch button. `--stills 27,72` writes PNG stills at those sim times instead, `--size 1280x720` a smaller frame.

## Rendering

Every view (the dashboard's stream, the replay, the video, `tools/stills.py`) draws the cell through `tools/look.py`, a render-only layer: it loads the model XML with `MjSpec`, adds lights, textures, materials and visual geoms (`contype` and `conaffinity` 0, on existing bodies, no joints, no mass), and compiles a copy used only for drawing. The Rust binary loads the XML itself, so the physics and the run hashes do not change; the body list and the qpos layout are the same in both models, which `tools/tests/test_look.py` checks.

- Lights: one key spot light casts the shadows; a top, a fill and a cool rim light add light without shadows; almost no headlight. 8192 shadow map and 8x multisampling.
- Scene: polished concrete floor with saw-cut joints, soft contact shadows round the feet of the stands (there is no ambient occlusion), hazard tape round the stations, a welded mesh fence with a marked walkway outside it, a hall with cladding, windows and steel columns, distance fog and horizon haze.
- Materials: powder-coated plinths and rack (vents, status lights, an aluminium top), brushed aluminium stand tops, rubber pad and finger pads, light grey batteries with a numbered top label and side labels, a yellow latch button in a dark bezel next to an aluminium bay lip, a carbon-weave drone frame, motor bells and two-blade propellers. During takeoff the blades turn and a blur disc fades in (the model's blade poses are moved per frame; physics never sees them).
- Textures are made in the code with numpy and Pillow (no image files). The video and the stills get a gentle contrast curve and a vignette in numpy after rendering.
- Presets: `full` for the video, the stills and the replay, `live` (2048 shadow map, 4x multisampling) for the stream. On an RTX 3070 the stream holds its default cap of 18 fps (18.2 measured, as before the look); uncapped it streams about 87 fps at 1280 x 720, against 90 before.

Limits of MuJoCo's OpenGL renderer: shadow maps are hard-edged (splitting the key light into offset shadow casters softened the edges but left ghost copies of each shadow), there is no global illumination or ambient occlusion, and a reflective floor mirrored the fence and walls almost at full strength even at a reflectance of 0.005, so the floor is matte with a specular sheen.

## Tests

`python -m pytest tools/tests/test_live.py tools/tests/test_swap.py tools/tests/test_swap_replay.py`: protocol checks on the hello and the states, command checking and forwarding (params, faults, pause, speed, restart), the late-joiner backlog, SSE and MJPEG framing, the HTTP endpoints, the mock's kinematics against its MuJoCo model and frame rendering with a stand-in renderer. The camera presets find their targets in `models/swap_cell.xml`. `swap.py` runs on the mock twice and checks the comparison, the tables and `--offline`, and the replay's press windows, frame timing, size and inset are checked with a stand-in renderer. `tools/tests/test_look.py` checks that the look keeps the bodies, joints, masses and qpos of the XML, that what it adds never collides, that the propellers turn in the render model only, and renders a frame where OpenGL is available. They run on the mock without a browser and skip the MuJoCo parts when it is not installed.
