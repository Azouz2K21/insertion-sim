"""Sweep results: coverage matrix (scenarios x faults x outcomes), metric distributions and the sweep verdict."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

OUTCOMES = ("success", "safe_abort", "failure", "error")
METRICS = ("peak_push_n", "insertion_time_s", "final_position_error_mm", "final_side_load_n", "misalignment_deg",
           "tracking_rms_mm", "tracking_max_mm", "seated_pull_n")


def load(out_dir) -> list[dict]:
    """Every summary.json under out_dir."""
    return [json.loads(p.read_text()) for p in sorted(Path(out_dir).glob("*/*/summary.json"))]


def run_ok(s) -> bool:
    """Every check, the push limit included (a hard limit, so every run), clean exits and a matching repeat."""
    clean = "error" not in s and s.get("sim_exit") == 0 and s.get("robot_exit") == 0
    return clean and all(s.get("checks", {}).values()) and s.get("deterministic", True)


def distribution(values) -> dict:
    values = [v for v in values if v is not None]
    if not values:
        return {"n": 0, "median": None, "p95": None, "max": None}
    return {"n": len(values), "median": float(np.median(values)), "p95": float(np.percentile(values, 95)),
            "max": float(max(values))}


def analyse(summaries) -> dict:
    """Coverage rows, distributions per scenario and metric, and a verdict per scenario."""
    coverage, distributions, scenarios = {}, {}, {}
    for s in summaries:
        key = (s["scenario"], "+".join(s.get("faults", [])) or "none")
        row = coverage.setdefault(key, {"scenario": key[0], "faults": key[1], **{o: 0 for o in OUTCOMES}})
        row[s.get("outcome", "error") if "error" not in s else "error"] += 1
    for name in sorted({s["scenario"] for s in summaries}):
        runs = [s for s in summaries if s["scenario"] == name]
        distributions[name] = {m: distribution(s.get("metrics", {}).get(m) for s in runs) for m in METRICS}
        failed = sorted(s["seed"] for s in runs if not run_ok(s))
        limit = runs[0].get("criteria", {}).get("max_push_n")
        scenarios[name] = {"runs": len(runs), "failed_seeds": failed,
                           "push_max_n": distributions[name]["peak_push_n"]["max"], "push_limit_n": limit,
                           "passed": not failed}
    return {"coverage": list(coverage.values()), "distributions": distributions, "scenarios": scenarios,
            "passed": all(s["passed"] for s in scenarios.values())}


def markdown(result) -> str:
    """The coverage matrix and the main distributions as Markdown tables."""
    def num(d, digits):
        return "-" if d["n"] == 0 else " / ".join(f"{d[k]:.{digits}f}" for k in ("median", "p95", "max"))

    lines = ["| Scenario | Faults | Runs | success | safe_abort | failure | error | Verdict |", "|---" * 8 + "|"]
    for r in result["coverage"]:
        runs = sum(r[o] for o in OUTCOMES)
        verdict = "pass" if result["scenarios"][r["scenario"]]["passed"] else "FAIL"
        lines.append(f"| {r['scenario']} | {r['faults']} | {runs} | " + " | ".join(str(r[o]) for o in OUTCOMES)
                     + f" | {verdict} |")
    header = ("| Scenario | Peak push (N) | Insertion (s) | Final error (mm) | Misalignment (deg) | "
              "Tracking RMS (mm) | Tracking max (mm) | Final side load (N) | Seated pull (N) |")
    lines += ["", header, "|---" * 9 + "|"]
    digits = {"peak_push_n": 1, "insertion_time_s": 2, "final_position_error_mm": 2, "misalignment_deg": 3,
              "tracking_rms_mm": 2, "tracking_max_mm": 2, "final_side_load_n": 0, "seated_pull_n": 1}
    for name, d in result["distributions"].items():
        lines.append(f"| {name} | " + " | ".join(num(d[m], digits[m]) for m in digits) + " |")
    lines.append("")
    lines.append("Distributions are median / p95 / max over the runs.")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="folder with <scenario>/<seed>/summary.json")
    parser.add_argument("--markdown", type=Path, help="also write the tables as Markdown to this file")
    args = parser.parse_args(argv)
    summaries = load(args.out)
    if not summaries:
        print(f"no runs under {args.out}")
        return 1
    result = analyse(summaries)
    (args.out / "sweep.json").write_text(json.dumps(result, indent=2) + "\n")
    if args.markdown:
        args.markdown.write_text(markdown(result), encoding="utf-8")
    for name, s in result["scenarios"].items():
        print(f"{name}: {s['runs']} runs, failed seeds {s['failed_seeds']}, push max {s['push_max_n']}, "
              f"{'pass' if s['passed'] else 'FAIL'}")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
