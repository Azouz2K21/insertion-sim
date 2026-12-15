"""Regenerates results/ from scratch: build, demo runs, replay GIFs and MP4s, report pages and summary JSON."""

import argparse
import sys
from pathlib import Path

import demo
import replay

MAX_MCAP_BYTES = 5_000_000  # larger run files are not committed


def prune(out: Path) -> list[Path]:
    """Deletes the repeat runs' MCAPs and any MCAP over the size limit; returns what was deleted."""
    deleted = [p for p in out.glob("*/*/*.mcap") if p.name != "run.mcap" or p.stat().st_size > MAX_MCAP_BYTES]
    for path in deleted:
        path.unlink()
    return deleted


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", nargs="+", type=Path, default=demo.SCENARIOS, help="scenario files to run")
    parser.add_argument("--out", type=Path, default=demo.RESULTS)
    args = parser.parse_args(argv)
    demo.build()
    summaries = demo.run_scenarios(args.scenarios, args.out)
    for s in summaries:
        gif = replay.render(args.out / s["scenario"] / str(s["seed"]))
        print(f"{gif} ({gif.stat().st_size / 1e6:.1f} MB)")
    demo.finish(args.out, summaries)
    for path in prune(args.out):
        print(f"not kept: {path}")
    print(demo.text_table(demo.rows(summaries)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
