"""Compares two output trees from different platforms run by run: same outcome, final state and fault, metrics within tolerance."""

import argparse
import json
import sys
from pathlib import Path

# Absolute tolerance per metric; Windows and Linux measured at most about 1e-5 of each, the criteria limits are far above.
TOLERANCES = {
    "peak_push_n": 0.1,  # measured 1.3e-8 N apart; under 0.1 % of the 136 N push limit
    "insertion_time_s": 0.002,  # one control period: the seat may be detected one cycle apart; measured 0 s
    "final_position_error_mm": 0.01,  # measured 4.6e-5 mm apart; 2 % of the 0.5 mm limit
    "final_side_load_n": 0.4,  # 1 % of the 40 N limit; measured 1.2e-4 N apart
    "seated_pull_n": 0.1,  # under 1 % of the 15 N limit, like the push
    "misalignment_deg": 0.001,  # measured 1.2e-6 deg apart; 0.1 % of the 1 deg limit
    "tracking_rms_mm": 0.01,  # measured 1.3e-6 mm apart; 1 % of the 1 mm limit
    "tracking_max_mm": 0.01,  # measured 1.7e-6 mm apart; 0.5 % of the 2 mm limit
}
EQUAL = ("outcome", "final_state", "fault")  # must match exactly


def load(out: Path) -> dict:
    """Summaries of an output tree, keyed by (scenario, seed)."""
    runs = {}
    for path in sorted(out.glob("*/*/summary.json")):
        summary = json.loads(path.read_text(encoding="utf-8"))
        runs[(summary["scenario"], summary["seed"])] = summary
    return runs


def compare_run(a: dict, b: dict) -> dict:
    """Differences between two summaries of the same scenario and seed."""
    problems = [f"{key}: {a.get(key)} vs {b.get(key)}" for key in EQUAL if a.get(key) != b.get(key)]
    problems += [f"error: {s['error']}" for s in (a, b) if "error" in s]
    differences = {}
    for metric in sorted(set(a.get("metrics", {})) | set(b.get("metrics", {}))):
        x, y = a.get("metrics", {}).get(metric), b.get("metrics", {}).get(metric)
        if metric not in TOLERANCES:
            problems.append(f"{metric}: no tolerance")
        elif (x is None) != (y is None):
            problems.append(f"{metric}: {x} vs {y}")
        elif x is not None:
            differences[metric] = abs(x - y)
            if differences[metric] > TOLERANCES[metric]:
                problems.append(f"{metric}: {x:.6g} vs {y:.6g}, {differences[metric]:.3g} over {TOLERANCES[metric]}")
    return {"hash_equal": a.get("hash") == b.get("hash"), "differences": differences, "problems": problems}


def compare(a: dict, b: dict) -> dict:
    """Run-by-run results, the largest difference per metric and the verdict."""
    runs, largest = {}, {metric: (0.0, "") for metric in TOLERANCES}
    for key in sorted(set(a) | set(b)):
        if key not in a or key not in b:
            runs[key] = {"hash_equal": False, "differences": {}, "problems": ["missing on one side"]}
            continue
        runs[key] = compare_run(a[key], b[key])
        for metric, difference in runs[key]["differences"].items():
            if difference >= largest[metric][0]:
                largest[metric] = (difference, f"{key[0]}/{key[1]}")
    passed = bool(runs) and not any(r["problems"] for r in runs.values())
    return {"runs": runs, "largest": largest, "passed": passed}


def markdown(result: dict) -> str:
    """Run table, metric table and verdict."""
    lines = ["| Scenario | Seed | Hash (libm and compiler differ) | Result |", "|---|---|---|---|"]
    for (scenario, seed), run in result["runs"].items():
        hash_text = "equal" if run["hash_equal"] else "differs"
        lines.append(f"| {scenario} | {seed} | {hash_text} | {'; '.join(run['problems']) or 'pass'} |")
    lines += ["", "| Metric | Largest difference | Run | Tolerance |", "|---|---|---|---|"]
    for metric, (difference, run) in result["largest"].items():
        lines.append(f"| {metric} | {difference:.3g} | {run} | {TOLERANCES[metric]} |")
    lines += ["", f"Verdict: {'PASS' if result['passed'] else 'FAIL'}"]
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("a", type=Path, help="output tree of one platform")
    parser.add_argument("b", type=Path, help="output tree of the other platform")
    parser.add_argument("--markdown", type=Path, help="append the tables to this file")
    args = parser.parse_args(argv)
    result = compare(load(args.a), load(args.b))
    text = markdown(result)
    print(text)
    if args.markdown:
        with open(args.markdown, "a", encoding="utf-8") as f:
            f.write(text)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
