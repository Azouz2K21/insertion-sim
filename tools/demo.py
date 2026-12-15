"""One command for the demo: build, run the nominal and a fault scenario twice each, open the report, print a summary.

    python tools/demo.py             build if needed, run, write out/demo/report.html and open it
    python tools/demo.py --offline   show the precomputed results in results/ without building or running anything
"""

import argparse
import contextlib
import io
import json
import shutil
import subprocess
import sys
import webbrowser
from pathlib import Path

import report
import run
import sweep

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
SCENARIOS = [ROOT / "scenarios" / "nominal.toml", ROOT / "scenarios" / "fault_stuck_joint.toml"]
COLUMNS = [  # header, width, row key, format
    ("scenario", 18, "scenario", "{}"),
    ("outcome", 10, "outcome", "{}"),
    ("push N", 7, "peak_push_n", "{:.1f}"),
    ("time s", 7, "insertion_time_s", "{:.2f}"),
    ("error mm", 9, "final_position_error_mm", "{:.2f}"),
    ("misalign deg", 12, "misalignment_deg", "{:.2f}"),
    ("track rms mm", 12, "tracking_rms_mm", "{:.2f}"),
    ("track max mm", 12, "tracking_max_mm", "{:.2f}"),
    ("hash match", 10, "hash_match", "{}"),
    ("RTF", 6, "real_time_factor", "{:.1f}"),
    ("result", 6, "result", "{}"),
]


def build() -> None:
    """cargo build --release (quick when up to date); without cargo, the binaries already built are used."""
    if shutil.which("cargo") is None:
        if not (ROOT / "target" / "release").exists():
            sys.exit("cargo not found and nothing built in target/release: use --offline")
        print("cargo not found: using the binaries in target/release")
        return
    if subprocess.run(["cargo", "build", "--release", "-j", "4"], cwd=ROOT).returncode != 0:
        sys.exit("build failed: python tools/demo.py --offline shows the precomputed results")


def run_scenarios(scenarios, out: Path) -> list[dict]:
    """Runs each scenario twice with the determinism check into an emptied out folder; returns the summaries."""
    missing = [str(s) for s in scenarios if not Path(s).exists()]
    if missing:
        sys.exit(f"scenario not found: {', '.join(missing)}")
    shutil.rmtree(out, ignore_errors=True)
    with contextlib.redirect_stdout(io.StringIO()):
        run.main([*map(str, scenarios), "--twice", "--jobs", "2", "--out", str(out)])
    return sweep.load(out)


def rows(summaries) -> list[dict]:
    """One row per run for the summary table and results/summary.json."""
    table = []
    for s in summaries:
        row = {"scenario": s["scenario"], "seed": s["seed"], "outcome": s.get("outcome", "error"),
               **s.get("metrics", {}), "real_time_factor": s.get("real_time_factor"),
               "hash_match": {True: "yes", False: "NO"}.get(s.get("deterministic"), "-"),
               "result": "pass" if s.get("passed") else "FAIL"}
        table.append(row)
    return table


def text_table(table) -> str:
    """Fixed-width text table of the rows."""
    lines = ["  ".join(header.ljust(width) for header, width, _, _ in COLUMNS)]
    for row in table:
        cells = []
        for _, width, key, form in COLUMNS:
            value = row.get(key)
            cells.append(("-" if value is None else form.format(value)).ljust(width))
        lines.append("  ".join(cells))
    return "\n".join(line.rstrip() for line in lines)


def finish(out: Path, summaries) -> Path:
    """Writes the report pages and out/summary.json; returns the report."""
    page = report.sweep_page(out, every_run=True)
    (out / "summary.json").write_text(json.dumps(rows(summaries), indent=2) + "\n")
    return page


def show(out: Path, table, browser: bool) -> None:
    """Prints the table and where things are; opens the report."""
    print(text_table(table))
    page = out / "report.html"
    print(f"\nreport: {page}")
    for gif in sorted(out.glob("*/*/replay.gif")):
        print(f"replay: {gif}")
    first = next(iter(sorted(out.glob("*/*/run.mcap"))), None)
    if first is not None:
        print(f"live 3D replay: python tools/viewer.py {first.parent}")
    if browser:
        webbrowser.open(page.as_uri())


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--offline", action="store_true", help="show results/ without building or running")
    parser.add_argument("--scenarios", nargs="+", type=Path, default=SCENARIOS, help="scenario files to run")
    parser.add_argument("--out", type=Path, default=ROOT / "out" / "demo")
    parser.add_argument("--no-browser", action="store_true", help="do not open the report")
    args = parser.parse_args(argv)
    if args.offline:
        table = json.loads((RESULTS / "summary.json").read_text())
        print("precomputed results (tools/make_results.py)\n")
        show(RESULTS, table, not args.no_browser)
        return 0
    build()
    summaries = run_scenarios(args.scenarios, args.out)
    finish(args.out, summaries)
    show(args.out, rows(summaries), not args.no_browser)
    return 0 if all(s.get("passed") for s in summaries) else 1


if __name__ == "__main__":
    sys.exit(main())
