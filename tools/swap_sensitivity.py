"""Sensitivity of the battery swap to its live settings: each one swept across its range, the others at default.

    python tools/swap_sensitivity.py --values 6 --seeds 1-3 --jobs 12 --out out/swap_sensitivity
    python tools/swap_sensitivity.py --params press_depth_mm --refine 5 --out out/swap_sensitivity
    python tools/swap_sensitivity.py --analyse out/swap_sensitivity --plot docs/images/swap_sensitivity.png

The settings, their ranges and defaults come from the binary's own `hello` line (`swap --live`), so any build works.
Each value runs a few seeds with `swap --set NAME=VALUE`; each run's log is reduced to per-arm peaks
(tools/swap_arms.py). Reported per value: pass count, cycle time, peak torque (% of the drive limit), peak tracking
error, peak button and drone contact forces, and the failed checks. With --refine N, every setting whose sweep has a
pass next to a fail is bisected N more times (first seed only) to find where it breaks.
"""

import argparse
import json
import os
import subprocess
import sys
import tomllib
from pathlib import Path

import numpy as np

import swap_check
import swap_sweep

ROOT = Path(__file__).resolve().parents[1]
# Columns of the table and plot: key, label, check limit name (None: no limit).
METRICS = (
    ("cycle_s", "Cycle time (s)", None),
    ("torque_pct", "Peak torque (% of limit)", None),
    ("tracking_mm", "Peak tracking error (mm)", "max_tracking_error_mm"),
    ("button_n", "Peak button force (N)", "peak_button_force_n"),
    ("drone_n", "Peak drone contact (N)", "peak_drone_contact_n"),
)


def specs(cmd, timeout=60) -> dict:
    """name -> {value, min, max, unit, desc} from the first line of `swap --live`."""
    proc = subprocess.Popen(list(cmd) + ["--live"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                            cwd=ROOT)
    try:
        line = proc.stdout.readline()
    finally:
        proc.kill()
        proc.wait(timeout=timeout)
    hello = json.loads(line)
    if hello.get("type") != "hello":
        raise RuntimeError(f"no hello line from {cmd}: {line[:200]}")
    return hello["params"]


def grid(spec, n: int) -> list[float]:
    """n values from min to max, plus the default."""
    values = {round(float(v), 6) for v in np.linspace(spec["min"], spec["max"], n)}
    values.add(round(float(spec["value"]), 6))
    return sorted(values)


def folder(out: Path, name: str, value: float) -> Path:
    return out / name / f"{value:g}"


def row(summary, arms, checks) -> dict:
    """One run reduced to the compared numbers and its verdict."""
    ok, failed = swap_sweep.verdict(summary, checks)
    m = summary.get("metrics", {})
    steps = summary.get("steps", [])
    ends = [s["end_s"] for s in steps if s.get("end_s") is not None]
    t = (arms or {}).get("tightest", {})
    torque = max((t[a]["torque_pct"]["value"] or 0.0 for a in ("A", "B") if a in t), default=None)
    names = [f.split(" = ")[0] for f in failed]
    return {"seed": summary.get("seed"), "ok": ok, "failed": names, "detail": failed,
            "stop_reason": summary.get("stop_reason", ""),
            "cycle_s": ends[-1] if ok and ends else None, "torque_pct": torque,
            "tracking_mm": m.get("max_tracking_error_mm"), "button_n": m.get("peak_button_force_n"),
            "drone_n": m.get("peak_drone_contact_n")}


def collect(out: Path, checks) -> dict:
    """name -> value -> list of rows, from out/<name>/<value>/<seed>/."""
    result = {}
    for summary_path in sorted(Path(out).glob("*/*/*/summary.json")):
        seed_dir = summary_path.parent
        name, value = seed_dir.parent.parent.name, float(seed_dir.parent.name)
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        arms_path = seed_dir / "arms.json"
        arms = json.loads(arms_path.read_text(encoding="utf-8")) if arms_path.exists() else None
        result.setdefault(name, {}).setdefault(value, []).append(row(summary, arms, checks))
    return result


def breaks(values: dict) -> list[dict]:
    """Neighbouring values where every run passes on one side and some run fails on the other."""
    vs = sorted(values)
    out = []
    for lo, hi in zip(vs, vs[1:]):
        a, b = all(r["ok"] for r in values[lo]), all(r["ok"] for r in values[hi])
        if a != b:
            bad = hi if a else lo
            reasons = sorted({f for r in values[bad] for f in r["failed"]})
            out.append({"pass": lo if a else hi, "fail": bad, "reasons": reasons})
    return out


def summarise(result, specs_=None) -> dict:
    """Per setting and value: runs, passes, mean of each metric and the worst; then the break points."""
    table = {}
    for name, values in sorted(result.items()):
        rows = {}
        for v, runs in sorted(values.items()):
            entry = {"runs": len(runs), "passed": sum(r["ok"] for r in runs),
                     "failed": sorted({f for r in runs for f in r["failed"]}),
                     "stop_reasons": sorted({r["stop_reason"] for r in runs if r["stop_reason"]})}
            for key, _, _ in METRICS:
                xs = [r[key] for r in runs if r[key] is not None]
                entry[key] = float(np.mean(xs)) if xs else None
                entry[key + "_max"] = float(max(xs)) if xs else None
            rows[f"{v:g}"] = entry
        spec = (specs_ or {}).get(name, {})
        table[name] = {"default": spec.get("value"), "min": spec.get("min"), "max": spec.get("max"),
                       "unit": spec.get("unit", ""), "values": rows, "breaks": breaks(values)}
    return table


def refine(cmd, out, name, lo_pass, hi_fail, steps, seed, checks) -> None:
    """Bisect between a passing and a failing value of one setting (first seed only)."""
    good, bad = lo_pass, hi_fail
    for _ in range(steps):
        mid = round((good + bad) / 2, 6)
        d = folder(out, name, mid) / str(seed)
        s = swap_sweep.run_one(cmd, seed, d, ["--set", f"{name}={mid}"], arms=True)
        ok, _ = swap_sweep.verdict(s, checks)
        good, bad = (mid, bad) if ok else (good, mid)


def markdown(table) -> str:
    lines = []
    for name, t in table.items():
        lines += [f"**{name}** (default {t['default']:g} {t['unit']}, range {t['min']:g} to {t['max']:g})", "",
                  "| Value | Pass | " + " | ".join(label for _, label, _ in METRICS) + " | Stop reason or failed checks |",
                  "|---" * (len(METRICS) + 3) + "|"]
        for v, e in t["values"].items():
            cells = ["-" if e[k] is None else f"{e[k]:.2f}" for k, _, _ in METRICS]
            why = "; ".join(e["stop_reasons"]) or "; ".join(e["failed"]) or "-"
            lines.append(f"| {v} | {e['passed']}/{e['runs']} | " + " | ".join(cells) + f" | {why} |")
        for b in t["breaks"]:
            lines.append(f"\nBreaks between {b['pass']:g} (passes) and {b['fail']:g} (fails): "
                         + "; ".join(b["reasons"]))
        lines.append("")
    return "\n".join(lines)


def plot(table, png, checks) -> Path:
    """One row per setting, one column per metric; limits in red, failing values as red crosses."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = list(table)
    fig, axes = plt.subplots(len(names), len(METRICS), figsize=(3.3 * len(METRICS), 2.3 * len(names)),
                             squeeze=False)
    for i, name in enumerate(names):
        t = table[name]
        vs = [float(v) for v in t["values"]]
        for k, (key, label, limit_name) in enumerate(METRICS):
            ax = axes[i, k]
            ys = [e[key + "_max"] for e in t["values"].values()]
            ok = [e["passed"] == e["runs"] for e in t["values"].values()]
            ax.plot([v for v, y in zip(vs, ys) if y is not None], [y for y in ys if y is not None], "-o", ms=3,
                    color="#1f6feb", lw=1)
            bad = [(v, y) for v, y, g in zip(vs, ys, ok) if not g]
            if bad:
                ax.plot([v for v, y in bad], [0 if y is None else y for v, y in bad], "x", color="red", ms=7,
                        mew=2, label="a run fails")
            limit = checks.get(limit_name, {}).get("limit") if limit_name else None
            if limit is not None:
                ax.axhline(limit, color="red", lw=1.2, label=f"limit {limit:g}")
            if t["default"] is not None:
                ax.axvline(t["default"], color="#888", lw=0.8, ls=":")
            if i == 0:
                ax.set_title(label, fontsize=9)
            if k == 0:
                ax.set_ylabel(f"{name}\n({t['unit']})", fontsize=8)
            ax.tick_params(labelsize=7)
            if bad or limit is not None:
                ax.legend(fontsize=6, loc="best")
    fig.suptitle("Swap sensitivity: worst of the seeds per value (dotted: default)", fontsize=11)
    fig.tight_layout()
    png = Path(png)
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=100)
    plt.close(fig)
    return png


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--binary", default=swap_sweep.default_binary(), help="swap binary (or a .py stand-in)")
    ap.add_argument("--out", type=Path, default=ROOT / "out" / "swap_sensitivity")
    ap.add_argument("--params", help="comma-separated settings (default: every one in hello)")
    ap.add_argument("--values", type=int, default=6, help="values per setting, min to max (plus the default)")
    ap.add_argument("--seeds", default="1-3")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--refine", type=int, default=0, help="bisection steps at each break")
    ap.add_argument("--analyse", type=Path, metavar="OUT", help="only analyse the runs in OUT")
    ap.add_argument("--json", type=Path, help="result file (default <out>/sensitivity.json)")
    ap.add_argument("--markdown", type=Path)
    ap.add_argument("--plot", type=Path)
    args = ap.parse_args(argv)
    checks = tomllib.loads(swap_check.CHECKS.read_text(encoding="utf-8"))
    out = args.analyse or args.out
    cmd = swap_sweep.command(args.binary)
    spec = None
    if not args.analyse:
        spec = specs(cmd)
        names = args.params.split(",") if args.params else list(spec)
        seeds = swap_sweep.parse_seeds(args.seeds)
        jobs = []
        for name in names:
            for v in grid(spec[name], args.values):
                jobs.append((name, v))
        import concurrent.futures

        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = [pool.submit(swap_sweep.run_one, cmd, s, folder(out, n, v) / str(s), ["--set", f"{n}={v}"], True)
                       for n, v in jobs for s in seeds]
            for i, f in enumerate(concurrent.futures.as_completed(futures), 1):
                f.result()
                print(f"\r{i}/{len(futures)} runs", end="", file=sys.stderr, flush=True)
        print(file=sys.stderr)
        if args.refine:
            for name, t in summarise(collect(out, checks)).items():
                for b in t["breaks"]:
                    refine(cmd, out, name, b["pass"], b["fail"], args.refine, seeds[0], checks)
        (out / "specs.json").write_text(json.dumps(spec, indent=1) + "\n", encoding="utf-8", newline="\n")
    elif (out / "specs.json").exists():
        spec = json.loads((out / "specs.json").read_text(encoding="utf-8"))
    table = summarise(collect(out, checks), spec)
    path = args.json or out / "sensitivity.json"
    path.write_text(json.dumps(table, indent=1) + "\n", encoding="utf-8", newline="\n")
    text = markdown(table)
    if args.markdown:
        args.markdown.write_text(text, encoding="utf-8", newline="\n")
    if args.plot:
        plot(table, args.plot, checks)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
