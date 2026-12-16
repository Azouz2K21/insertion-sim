# tools

Python tools for the two cells. Run them from the repository root with the `.venv` Python (3.12); each one takes `--help`.

## Run and check

| Tool | What it does |
|---|---|
| `run.py` | Runs insertion scenarios: starts the sim, then the robot, on a free port; checks and hashes each run |
| `check.py` | Metrics and pass/fail of one run, from its MCAP and its scenario's criteria |
| `dethash.py` | Determinism hash of a run over its decoded messages |
| `runlog.py` | Reads a run's MCAP into decoded messages in sim-time order |
| `demo.py` | One command for the demo: build, run nominal and a fault twice each, open the report |
| `xplat.py` | Compares runs from two platforms: same outcome, metrics within tolerance |

## Sweeps and reports

| Tool | What it does |
|---|---|
| `sweep.py` | Coverage matrix, metric distributions and the verdict of a seed sweep |
| `report.py` | Static HTML report of one run or of a sweep |
| `make_results.py` | Regenerates `results/`: build, demo runs, replays, reports and summaries |
| `compare.py` | Contact force and depth as the robot saw them, from the bus channels only |
| `force_check.py` | Wrist sensor reading against the true contact force, runs side by side |
| `detection.py` | Fault detection time of each run |

## Replays and stills

| Tool | What it does |
|---|---|
| `replay.py` | GIF and MP4 of a run: the arm and the moving socket beside the telemetry |
| `viewer.py` | Live replay of a run in MuJoCo's interactive viewer |
| `stills.py` | High-resolution stills of a run: the cell and the labelled arm joints |
| `look.py` | Render-only look (lights, floor, hall) used by the replays, stills and viewer |
| `dress.py` | Render-only detail of the cell: gripper, module, socket, motion stage and stands; physics never sees it |

## Fidelity

| Tool | What it does |
|---|---|
| `fidelity.py` | Bias torque, energy and time-step checks of the insertion cell ([docs/fidelity-checks.md](../docs/fidelity-checks.md)) |
| `actuator_plots.py` | Plots and table of the actuator-level checks ([docs/fidelity.md](../docs/fidelity.md)) |

## Needle cell

| Tool | What it does |
|---|---|
| `thread_run.py` | Runs needle-insertion scenarios, checks and hashes each run |
| `thread_check.py` | Metrics and pass/fail of one needle-insertion run |
| `thread_report.py` | Sweep, ablation and fault tables and plots |
| `thread_replay.py` | Replay GIF: the moving tissue and the needle, with a micrometre inset |
| `correlate.py` | Sim-to-real correlation: fits motion and tissue parameters from a reference log |

## Repro loop

| Tool | What it does |
|---|---|
| `robotlog.py` | Copies a run log keeping only what a robot records |
| `repro.py` | Scenario that reproduces a failed run from its log alone ([docs/repro-loop.md](../docs/repro-loop.md)) |

## Generators

| Tool | What it does |
|---|---|
| `gen_proto.py` | Python message code for the bus protos into `gen/` |
| `gen_bindings.py` | `crates/sim/src/mujoco/ffi.rs` from the MuJoCo headers |
| `gen_thread_cell.py` | `models/thread_cell.xml` |

Tests are in `tests/` (`python -m pytest -q tools/tests`). Packages: `requirements.txt`, plus `requirements-viz.txt` for the MuJoCo renders and the fidelity checks.
