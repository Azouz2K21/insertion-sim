"""Battery swap sweep: many seeds in parallel, then pass rate, metrics against their limits, step times, failing seeds.

    python tools/swap_sweep.py --seeds 1-200 --jobs 12 --out out/swap_sweep/base
    python tools/swap_sweep.py --seeds 1-20 --arms --out out/swap_sweep/fast -- --set speed_scale=1.5
    python tools/swap_sweep.py --analyse out/swap_sweep/base

Arguments after `--` go to every `swap` run unchanged. Each run gets its own folder <out>/<seed> with summary.json and
run.log; its run.mcap is kept only when the run fails (or with --keep-logs). With --arms each run also writes its
JSON-lines log, which is reduced to arms.json (tools/swap_arms.py) and then deleted.

Works with any build of `swap` that writes summary.json: the checks are those of models/swap_checks.toml applied by
tools/swap_check.py, and every other number in the summary's metrics is reported as a distribution.
"""

import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

import swap_check

ROOT = Path(__file__).resolve().parents[1]
# Check name -> (metric in summary.json, "max" if the metric must stay at most the limit, "min" if at least).
LIMITED = {
    "peak_button_force_n": ("peak_button_force_n", "max"),
    "peak_drone_contact_n": ("peak_drone_contact_n", "max"),
    "max_tracking_error_mm": ("max_tracking_error_mm", "max"),
    "max_following_error_mrad": ("max_following_error_mrad", "max"),
    "arm_contacts": ("arm_contacts", "max"),
    "drone_drops": ("drone_drops", "max"),
    "release_gap_mm": ("release_gap_mm", "max"),
    "depleted_in_rack": ("depleted_slot_error_mm", "max"),
    "lift_m": ("lift_m", "min"),
}


def default_binary() -> Path:
    return ROOT / "target" / "release" / ("swap.exe" if os.name == "nt" else "swap")


def command(binary) -> list[str]:
    """The command that starts `swap`: the binary, or a Python stand-in run by this interpreter."""
    binary = str(binary)
    return [sys.executable, binary] if binary.endswith(".py") else [binary]


def parse_seeds(text: str) -> list[int]:
    """'1-5,9' -> [1, 2, 3, 4, 5, 9]."""
    seeds = []
    for part in text.split(","):
        lo, _, hi = part.strip().partition("-")
        seeds += range(int(lo), int(hi or lo) + 1)
    return seeds


def run_one(cmd, seed: int, folder: Path, extra=(), arms=False, keep_logs=False, timeout=900) -> dict:
    """One run into folder; its summary with the exit code (and "error" when the run wrote none)."""
    folder.mkdir(parents=True, exist_ok=True)
    args = list(cmd) + ["--seed", str(seed), "--out", str(folder)] + list(extra)
    if arms:
        args += ["--log-jsonl", str(folder / "run.jsonl")]
    started = time.monotonic()
    try:
        proc = subprocess.run(args, capture_output=True, text=True, timeout=timeout, cwd=ROOT)
        code, log = proc.returncode, proc.stdout + proc.stderr
    except subprocess.TimeoutExpired:
        code, log = None, f"timed out after {timeout} s"
    (folder / "run.log").write_text(log, encoding="utf-8")
    path = folder / "summary.json"
    summary = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {
        "seed": seed, "error": f"no summary.json (exit {code}): {log.strip()[-300:]}"}
    summary["exit"] = code
    summary.setdefault("wall_time_s", round(time.monotonic() - started, 2))
    if arms and (folder / "run.jsonl").exists():
        import swap_arms

        result = swap_arms.analyse_file(folder / "run.jsonl")
        (folder / "arms.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
        if not keep_logs:
            (folder / "run.jsonl").unlink()
    failed = "error" in summary or summary.get("outcome") != "done"
    if not (keep_logs or failed):
        (folder / "run.mcap").unlink(missing_ok=True)
    path.write_text(json.dumps(summary) + "\n", encoding="utf-8", newline="\n")
    return summary


def run_many(cmd, seeds, out: Path, jobs=4, extra=(), arms=False, keep_logs=False, progress=True) -> list[dict]:
    """Every seed into out/<seed>, `jobs` at a time; summaries in seed order."""
    done = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = {pool.submit(run_one, cmd, s, out / str(s), extra, arms, keep_logs): s for s in seeds}
        for f in concurrent.futures.as_completed(futures):
            done.append(f.result())
            if progress:
                print(f"\r{len(done)}/{len(seeds)} runs", end="", file=sys.stderr, flush=True)
    if progress:
        print(file=sys.stderr)
    return sorted(done, key=lambda s: s.get("seed", 0))


def load(out: Path) -> list[dict]:
    """Every <out>/<seed>/summary.json, in seed order."""
    runs = [json.loads(p.read_text(encoding="utf-8")) for p in Path(out).glob("*/summary.json")]
    return sorted(runs, key=lambda s: s.get("seed", 0))


def distribution(values) -> dict:
    v = [float(x) for x in values if isinstance(x, (int, float)) and not isinstance(x, bool)]
    if not v:
        return {"n": 0, "min": None, "p5": None, "median": None, "p95": None, "max": None}
    a = np.array(v)
    return {"n": len(v), "min": float(a.min()), "p5": float(np.percentile(a, 5)), "median": float(np.median(a)),
            "p95": float(np.percentile(a, 95)), "max": float(a.max())}


def verdict(summary, checks) -> tuple[bool, list[str]]:
    """Whether a run passes every check of swap_check.evaluate, and the failed checks with their values."""
    if "error" in summary:
        return False, [summary["error"]]
    rows = swap_check.evaluate(summary, checks)

    def show(v):
        return f"{v:.4g}" if isinstance(v, float) else str(v)

    bad = [f"{r['name']} = {show(r['value'])}" + (f" (limit {r['limit']:g} {r['unit']})" if r["limit"] is not None
                                                  else "") for r in rows if not r["ok"]]
    return not bad, bad


def numbers(metrics: dict, prefix="") -> dict:
    """Flat numeric metrics: lists become name[i], objects name.key."""
    flat = {}
    for k, v in metrics.items():
        name = prefix + k
        if isinstance(v, bool):
            continue
        if isinstance(v, (int, float)):
            flat[name] = v
        elif isinstance(v, list):
            flat.update({f"{name}[{i}]": x for i, x in enumerate(v) if isinstance(x, (int, float))
                         and not isinstance(x, bool)})
        elif isinstance(v, dict):
            flat.update(numbers(v, name + "."))
    return flat


def analyse(summaries, checks) -> dict:
    """Pass rate, checked metrics against their limits, other metrics, step durations and the failing seeds."""
    verdicts = [verdict(s, checks) for s in summaries]
    passed = sum(ok for ok, _ in verdicts)
    outcomes = {}
    for s in summaries:
        key = "error" if "error" in s else s.get("outcome", "?")
        outcomes[key] = outcomes.get(key, 0) + 1
    limited = {}
    for name, (metric, side) in LIMITED.items():
        if name not in checks:
            continue
        values = [s.get("metrics", {}).get(metric) for s in summaries]
        if name == "release_gap_mm":
            values = [abs(v) if isinstance(v, (int, float)) else v for v in values]
        d = distribution(values)
        limit = checks[name].get("limit")
        worst = d["max"] if side == "max" else d["min"]
        margin = None if worst is None or limit is None else (limit - worst if side == "max" else worst - limit)
        limited[name] = {"metric": metric, "side": side, "limit": limit, "unit": checks[name].get("unit", ""),
                         **d, "margin": margin,
                         "margin_pct": None if margin is None or not limit else 100.0 * margin / abs(limit)}
    checked = {m for m, _ in LIMITED.values()}
    flat = [numbers(s.get("metrics", {})) for s in summaries]
    others = sorted({k for f in flat for k in f} - checked)
    other = {k: distribution(f.get(k) for f in flat) for k in others}
    for key in ("sim_time_s", "wall_time_s", "real_time_factor"):
        other[key] = distribution(s.get(key) for s in summaries)
    steps = {}
    for s in summaries:
        for st in s.get("steps", []):
            row = steps.setdefault(st["name"], {"timeout_s": st.get("timeout_s"), "took": [], "unfinished": 0})
            if st.get("end_s") is None:
                row["unfinished"] += 1
            else:
                row["took"].append(st["end_s"] - st["start_s"])
    step_rows = {n: {"timeout_s": r["timeout_s"], "unfinished": r["unfinished"], **distribution(r["took"])}
                 for n, r in steps.items()}
    failing = [{"seed": s.get("seed"), "outcome": "error" if "error" in s else s.get("outcome"),
                "stop_reason": s.get("stop_reason") or s.get("error", ""), "failed": bad}
               for s, (ok, bad) in zip(summaries, verdicts) if not ok]
    hashes = {s.get("hash") for s in summaries if s.get("hash")}
    return {"runs": len(summaries), "passed": passed, "pass_rate": passed / len(summaries) if summaries else 0.0,
            "outcomes": outcomes, "limited": limited, "steps": step_rows, "other": other, "failing": failing,
            "distinct_hashes": len(hashes), "params": [s.get("params") for s in summaries[:1]]}


def fmt(v, digits=2) -> str:
    if v is None:
        return "-"
    return f"{v:.{digits}f}" if isinstance(v, float) else str(v)


def markdown(result, title="Battery swap sweep") -> str:
    r = result
    lines = [f"**{title}**: {r['passed']} of {r['runs']} runs pass every check "
             f"({100 * r['pass_rate']:.1f} %). Outcomes: "
             + ", ".join(f"{k} {v}" for k, v in sorted(r["outcomes"].items())) + ".", "",
             "| Check | Limit | Median | p95 | Worst | Margin |", "|---|---|---|---|---|---|"]
    for name, d in r["limited"].items():
        worst = d["max"] if d["side"] == "max" else d["min"]
        sign = "at most" if d["side"] == "max" else "at least"
        margin = "-" if d["margin"] is None else f"{fmt(d['margin'])} {d['unit']}" + (
            f" ({d['margin_pct']:.0f} %)" if d["margin_pct"] is not None else "")
        lines.append(f"| {name} | {sign} {fmt(d['limit'])} {d['unit']} | {fmt(d['median'])} | {fmt(d['p95'])} | "
                     f"{fmt(worst)} | {margin} |")
    lines += ["", "| Step | Timeout (s) | Median (s) | p95 (s) | Max (s) | Unfinished |", "|---|---|---|---|---|---|"]
    for name, d in r["steps"].items():
        lines.append(f"| {name} | {fmt(d['timeout_s'], 0)} | {fmt(d['median'])} | {fmt(d['p95'])} | "
                     f"{fmt(d['max'])} | {d['unfinished']} |")
    if r["failing"]:
        lines += ["", "| Failing seed | Outcome | Reason | Failed checks |", "|---|---|---|---|"]
        for f in r["failing"]:
            lines.append(f"| {f['seed']} | {f['outcome']} | {f['stop_reason'] or '-'} | {'; '.join(f['failed'])} |")
    else:
        lines += ["", "No failing seeds."]
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", default="1-20", help="seeds, e.g. 1-200 or 1,5,9 (default 1-20)")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2), help="runs at a time")
    ap.add_argument("--out", type=Path, default=ROOT / "out" / "swap_sweep" / "run", help="one folder per seed")
    ap.add_argument("--binary", default=default_binary(), help="swap binary (or a .py stand-in)")
    ap.add_argument("--checks", type=Path, default=swap_check.CHECKS)
    ap.add_argument("--arms", action="store_true", help="also reduce each run's log to arms.json")
    ap.add_argument("--keep-logs", action="store_true", help="keep every run.mcap (and run.jsonl)")
    ap.add_argument("--analyse", type=Path, metavar="OUT", help="only analyse the runs already in OUT")
    ap.add_argument("--json", type=Path, help="write the result here (default <out>/sweep.json)")
    ap.add_argument("--markdown", type=Path, help="also write the tables as Markdown")
    ap.add_argument("swap_args", nargs=argparse.REMAINDER, help="-- then arguments for every swap run")
    args = ap.parse_args(argv)
    extra = [a for a in args.swap_args if a != "--"]
    checks = tomllib.loads(args.checks.read_text(encoding="utf-8"))
    out = args.analyse or args.out
    if args.analyse:
        summaries = load(out)
    else:
        summaries = run_many(command(args.binary), parse_seeds(args.seeds), out, args.jobs, extra, args.arms,
                             args.keep_logs)
    if not summaries:
        print(f"no runs in {out}")
        return 1
    result = analyse(summaries, checks)
    result["swap_args"] = extra
    if args.arms or any((out / str(s.get("seed")) / "arms.json").exists() for s in summaries):
        import swap_arms

        result["arms"] = swap_arms.combine([json.loads(p.read_text(encoding="utf-8"))
                                            for p in sorted(out.glob("*/arms.json"))])
    path = args.json or out / "sweep.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    text = markdown(result)
    if args.markdown:
        args.markdown.write_text(text, encoding="utf-8", newline="\n")
    print(text)
    return 0 if result["passed"] == result["runs"] else 1


if __name__ == "__main__":
    sys.exit(main())
