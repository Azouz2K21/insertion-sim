"""Live replay of a run in MuJoCo's interactive viewer at real time; close the window to stop."""

import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

import replay
import report
import runlog


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="run folder with run.mcap")
    parser.add_argument("--speed", type=float, default=1.0, help="sim seconds per wall second")
    parser.add_argument("--loop", action="store_true", help="start again at the end")
    args = parser.parse_args(argv)
    records = runlog.read(args.folder / "run.mcap")
    truths = runlog.by_channel(records, "/truth")
    times = [t.sim_time_ns / 1e9 for t in truths]
    spans = report.spans(report.series(records))
    model, data = replay.load_model("live", "debris" in runlog.by_channel(records, "/run")[0].scenario)
    replay.pose(model, data, truths[0])
    with mujoco.viewer.launch_passive(model, data) as viewer:
        replay.aim(viewer.cam, truths[0])
        start = time.perf_counter()
        while viewer.is_running():
            t = min((time.perf_counter() - start) * args.speed, times[-1])
            if args.loop and t >= times[-1]:
                start = time.perf_counter()
            truth = replay.at(truths, times, t)
            text = f"t = {t:.2f} s\n{replay.state_at(spans, t)}\nforce {truth.axial_force_n:.0f} N\n" \
                   f"depth {truth.insertion_depth_m * 1000:.0f} mm"
            with viewer.lock():
                replay.pose(model, data, truth)
                viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, text, ""))
            viewer.sync()
            time.sleep(1 / 60)
    return 0


if __name__ == "__main__":
    sys.exit(main())
