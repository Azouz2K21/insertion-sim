"""Histogram of controller response time in paced runs (the sim's --timing CSV files), against the control period.

    python tools/realtime_plot.py --series "Rust robot" out/paced/nominal/*/run.timing.csv \\
        --series "Python controller" out/python_controller/timing.csv
"""

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
COLOURS = ["#1f6feb", "#bf8700", "#2e9d58", "#8250df"]


def responses(paths) -> np.ndarray:
    """Response times (us) of every cycle that has one, from timing CSV files."""
    values = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as f:
            values += [float(r["response_us"]) for r in csv.DictReader(f) if r["response_us"]]
    return np.array(values)


def misses(paths) -> int:
    count = 0
    for path in paths:
        with open(path, newline="", encoding="utf-8") as f:
            count += sum(r["missed"] == "1" for r in csv.DictReader(f))
    return count


def stats(us: np.ndarray, period_us: float) -> dict:
    """p50, p99, max and the share of responses longer than one period."""
    return {"cycles": len(us), "p50": float(np.percentile(us, 50, method="inverted_cdf")),
            "p99": float(np.percentile(us, 99, method="inverted_cdf")), "max": float(us.max()),
            "over_period_pct": 100.0 * float(np.mean(us > period_us))}


def plot(series: list[tuple[str, list[Path]]], period_us: float, out: Path) -> list[dict]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    data = [(label, responses(paths), misses(paths), len(paths)) for label, paths in series]
    top = max(us.max() for _, us, _, _ in data)
    bins = np.geomspace(min(us.min() for _, us, _, _ in data), top * 1.01, 80)
    fig, ax = plt.subplots(figsize=(10, 5.2))
    rows = []
    for (label, us, missed, runs), colour in zip(data, COLOURS):
        s = stats(us, period_us)
        rows.append({"label": label, "runs": runs, "deadline_misses": missed, **s})
        ax.hist(us, bins=bins, weights=np.full(len(us), 100.0 / len(us)), histtype="stepfilled", alpha=0.35,
                color=colour, edgecolor=colour, lw=1.2,
                label=f"{label}: {s['cycles']} cycles, p50 {s['p50']:.0f} us, p99 {s['p99']:.0f} us, "
                      f"{missed} deadline misses")
    ax.axvline(period_us, color="red", lw=1, ls="--", label=f"control period {period_us / 1000:g} ms")
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("response time: frame sent to the next command in, us (log)")
    ax.set_ylabel("share of cycles, % (log)")
    ax.set_title("Controller response time at pace 1 (Windows 11 desktop, not a real-time OS)", fontsize=10)
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=1, frameon=False)
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=100)
    plt.close(fig)
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--series", nargs="+", action="append", required=True, metavar=("LABEL", "CSV"),
                        help="a label and the timing CSV files of its runs")
    parser.add_argument("--period-us", type=float, default=2000.0, help="wall period: control period over the pace")
    parser.add_argument("--out", type=Path, default=ROOT / "docs" / "images" / "realtime_response.png")
    args = parser.parse_args(argv)
    if any(len(s) < 2 for s in args.series):
        parser.error("--series needs a label and at least one CSV file")
    rows = plot([(s[0], [Path(p) for p in s[1:]]) for s in args.series], args.period_us, args.out)
    for r in rows:
        print(f"{r['label']}: {r['runs']} runs, {r['cycles']} responses, p50 {r['p50']:.0f} us, p99 {r['p99']:.0f} us, "
              f"max {r['max']:.0f} us, {r['over_period_pct']:.2f} % over the period, {r['deadline_misses']} misses")
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
