# Live dashboard

A browser screen that shows the battery-swap cell while it runs: the 3D view, every metric against its limit, the checks and the events, with controls that change the run live.

![The live dashboard during the slide-in of the charged battery](images/live-dashboard.png)

*The dashboard on the mock (`python tools/live.py --mock`), 20.2 s into a run: arm B slides the charged battery in and the latch button rides over the lip (0.57 mm).*

## Run it

```
python tools/live.py                 # build swap if needed, start swap --live, open http://127.0.0.1:8370
python tools/live.py --mock          # the same on the built-in mock of the protocol, no build
python tools/live.py --speed 0.5     # start at half speed (the page changes it too)
```

Other flags: `--port` (default: the first free port in 8370-8379), `--no-build`, `--no-browser`, `--fps` (3D view, default 18). Ctrl+C stops the server and the cell.

The page needs no internet: plain HTML, CSS and JavaScript served by the script, charts drawn on canvas. The 3D view needs the replay packages (`pip install -r tools/requirements-viz.txt`: MuJoCo and Pillow). Without them everything else works and the view says why it is off.

## What each panel shows

- **Header.** Mock or live, the run state (running, paused, checks failing, done, disconnected), the current step, sim time and sim speed.
- **Sequence.** One chip per step: done (green, with its duration), current (blue, red while a check fails, with its elapsed time), pending.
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
- **Run.** Pause and resume, sim speed 0.25x to 4x, restart (the cell starts the sequence over and keeps the parameters and faults).

## How it works

```
 swap --live (or tools/live_mock.py)        tools/live.py                         browser (tools/live/)
   stdout: hello, state ~30/s, events  ───► relay: keeps hello, last 90 s, events ──► /events  Server-Sent Events
   stdin:  set, fault, pause, speed,   ◄─── POST /command (checked, logged)       ◄── controls
           restart                          viewer: MuJoCo at the latest qpos    ──► /stream.mjpg  MJPEG
                                            POST /camera (preset, orbit, zoom)   ◄── view buttons and drag
```

The cell speaks one JSON object per line. Its first line, `hello`, names the model, the steps, the parameters (value, range, unit, description), the faults and the checks (limit, unit); the page builds its step bar, checks table and controls from it. Then comes a `state` about every 33 ms (qpos, both arms' joints, torques and tips, forces, button travel, latch, charge, checks, active faults and parameters) and an `event` when something happens. Commands go back on stdin, one per line: `{"set": {"name": value}}`, `{"fault": "name", "on": true}`, `{"pause": true}`, `{"speed": 2}`, `{"restart": true}`.

A page that opens late gets the hello, the last 90 s of states (thinned to 900) and the recent events, so its charts start full. A restart of the cell (sim time going back) clears the charts. The server is Python's standard library only (`http.server`); the 3D view is the only part that uses MuJoCo and Pillow.

## The mock

`tools/live_mock.py` stands in for `swap --live` with the same protocol, so the dashboard can be built and tested without the real cell: two simple six-joint arms (`tools/live/mock_cell.xml`) run a ten-step swap with plausible torques, tracking errors, forces, latch travel and charge. Its parameters and faults act on the run: a press force under about 32 N stalls at the latch, a low grip lets the battery slip, a high gain rings, `stuck_joint_B` drives arm B's tip off its path until the cell holds.

## Tests

`python -m pytest tools/tests/test_live.py`: protocol checks on the hello and the states, command checking and forwarding (params, faults, pause, speed, restart), the late-joiner backlog, SSE and MJPEG framing, the HTTP endpoints, the mock's kinematics against its MuJoCo model and frame rendering with a stand-in renderer. They run on the mock without a browser and skip the MuJoCo parts when it is not installed.
