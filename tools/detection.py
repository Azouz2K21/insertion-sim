"""Fault detection time of each run, from the fault's start in /events to the first SafeStop command."""

import argparse
import sys
from pathlib import Path

import runlog
from sweep import distribution


def detection_s(records) -> float | None:
    """Seconds from the first fault_start event to the first command in SafeStop; None without either."""
    start = next((e.sim_time_ns for e in runlog.by_channel(records, "/events") if e.kind == "fault_start"), None)
    stop = next((r.log_time for r in records if r.channel == "/bus/command" and r.msg.status.state == "SafeStop"),
                None)
    return None if start is None or stop is None else (stop - start) / 1e9


def collect(out_dir) -> dict:
    """Detection times (s) per scenario, from <out_dir>/<scenario>/<seed>/run.mcap."""
    times = {}
    for path in sorted(Path(out_dir).glob("*/*/run.mcap")):
        d = detection_s(runlog.read(path))
        if d is not None:
            times.setdefault(path.parent.parent.name, []).append(d)
    return times


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="folder with <scenario>/<seed>/run.mcap")
    args = parser.parse_args(argv)
    for name, times in sorted(collect(args.out).items()):
        d = distribution([t * 1000 for t in times])
        print(f"{name}: {d['n']} runs, detection ms median {d['median']:.0f}, p95 {d['p95']:.0f}, max {d['max']:.0f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
