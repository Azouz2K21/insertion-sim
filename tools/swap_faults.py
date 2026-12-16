"""Fault campaign of the battery swap: each fault switched on at points spread over the sequence, over several seeds,
through the live line protocol (`swap --live`). Does every run end in a safe stop with the fault's reason (or finish
normally when the fault came too late to matter), and how long does detection take?

    python tools/swap_faults.py --seeds 1-3 --points 0.25,0.75 --jobs 8 --out out/swap_faults
    python tools/swap_faults.py --analyse out/swap_faults --plot docs/images/swap_faults.png

A reference batch run (first seed, default settings, with its JSON-lines log) gives the step times, so the faults are
switched on at fractions of each step, and the time after which each fault can no longer matter (its window, below).
Each campaign run is live: it runs at --speed times the wall clock, slows to 1x a second before the injection time,
switches the fault on and reads the events. Live runs are paced by the wall clock, so the injection lands within one
state line (33 ms of sim time at 1x) of its target; the event "fault ... on" gives the exact time used.

Detection time is from the "fault ... on" event to the first error event; stop time to the "safe stop" event.
"""

import argparse
import concurrent.futures
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import swap_arms
import swap_sweep

ROOT = Path(__file__).resolve().parents[1]
# Expected stop reason (a substring) and the window in which each fault must stop the run, from the reference log:
# "moves:B" until arm B last moves, "event:<text>" until that event, "holds:A" until arm A last has its hand closed.
FAULTS = {
    "stuck_joint_b": {"reason": "arm B tracking error", "window": "moves:B"},
    "latch_stuck": {"reason": "latch did not release", "window": "event:battery 1 latch released"},
    "grip_slip_a": {"reason": "drone was dropped", "window": "holds:A"},
}
MOVING_RAD_S = 0.01


def reference(cmd, seed: int, out: Path) -> dict:
    """One batch run with its log: step windows and the end of each fault's window, s."""
    folder = out / "reference"
    summary = swap_sweep.run_one(cmd, seed, folder, arms=False, keep_logs=True,
                                 extra=["--log-jsonl", str(folder / "run.jsonl")])
    hello, states, events = swap_arms.read(folder / "run.jsonl")
    steps = [(s["name"], s["start_s"], s["end_s"]) for s in summary.get("steps", []) if s.get("end_s") is not None]
    windows = {}
    for name, spec in FAULTS.items():
        kind, _, arg = spec["window"].partition(":")
        if kind == "moves":
            moving = [s["t"] for s in states if max(abs(v) for v in s["arms"][arg]["qd"]) > MOVING_RAD_S]
            windows[name] = max(moving, default=0.0)
        elif kind == "holds":
            closed = [s["t"] for s in states if s["arms"][arg].get("gripper_closed")]
            windows[name] = max(closed, default=0.0)
        elif kind == "event":
            windows[name] = next((e["t"] for e in events if e["text"].startswith(arg)), 0.0)
    result = {"seed": seed, "steps": steps, "windows": windows, "faults": sorted(hello.get("faults", {}))}
    (out / "reference.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    return result


def live_run(cmd, seed: int, fault: str, at: float, speed=10.0, tail_s=1.0, timeout=300) -> dict:
    """One live run with `fault` switched on at sim time `at`; its events after the start and the outcome."""
    proc = subprocess.Popen(list(cmd) + ["--live", "--seed", str(seed), "--speed", str(speed)], cwd=ROOT,
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                            bufsize=1)

    def send(obj):
        try:
            proc.stdin.write(json.dumps(obj) + "\n")
            proc.stdin.flush()
        except OSError:
            pass

    events, injected, slowed, end, t = [], None, False, None, 0.0
    started = time.monotonic()
    try:
        for line in proc.stdout:
            if time.monotonic() - started > timeout:
                break
            d = json.loads(line)
            if d.get("type") == "event":
                events.append({"t": d["t"], "text": d["text"], "level": d["level"]})
                if d["text"].startswith(f"fault {fault} on"):
                    injected = d["t"]
                    send({"speed": speed})
                if end is None and (d["text"] == "sequence done" or d["text"].startswith("safe stop")):
                    end = d["t"]
                continue
            if d.get("type") != "state":
                continue
            t = d["t"]
            if injected is None and end is None:
                if not slowed and t >= at - 1.0:
                    send({"speed": 1})
                    slowed = True
                if t >= at:
                    send({"fault": fault, "on": True})
                    injected = math.nan
            if end is not None and t >= end + tail_s:
                break
    finally:
        proc.kill()
        proc.wait()
    return outcome(seed, fault, at, events, injected, end)


def outcome(seed, fault, at, events, injected, end) -> dict:
    """The run's result from its events."""
    stop = next((e for e in events if e["text"].startswith("safe stop")), None)
    after = [e for e in events if injected is not None and not math.isnan(injected) and e["t"] >= injected]
    first_error = next((e for e in after if e["level"] == "error"), None)
    inj = None if injected is None or math.isnan(injected) else injected
    return {"seed": seed, "fault": fault, "target_s": at, "injected_s": inj,
            "result": "stop" if stop else "done" if end is not None else "none",
            "stop_reason": stop["text"].removeprefix("safe stop: ") if stop else "",
            "stop_s": stop["t"] if stop else None,
            "first_error": first_error["text"] if first_error else "",
            "detect_s": first_error["t"] - inj if first_error and inj is not None else None,
            "stop_after_s": stop["t"] - inj if stop and inj is not None else None,
            "events": events}


def plan(ref, faults, points) -> list[tuple[str, str, float, float]]:
    """(fault, step, fraction, time) of every injection."""
    return [(f, name, p, round(start + p * (end - start), 3)) for f in faults for name, start, end in ref["steps"]
            for p in points]


def judge(run, ref) -> dict:
    """Expected outcome of a run from its injection time and the fault's window, and whether it happened."""
    spec = FAULTS.get(run["fault"], {})
    window = ref["windows"].get(run["fault"])
    t = run["injected_s"]
    if t is None:
        return {"expected": "not injected", "safe": False, "correct": False}
    if window is not None and t > window:
        return {"expected": "done", "safe": run["result"] == "done", "correct": run["result"] == "done"}
    reason = spec.get("reason", "")
    return {"expected": f"stop: {reason}" if reason else "stop", "safe": run["result"] == "stop",
            "correct": run["result"] == "stop" and reason in run["stop_reason"]}


def analyse(runs, ref) -> dict:
    """Per fault and step: runs, correct ones, outcomes, detection and stop times; then the wrong runs."""
    table, wrong = {}, []
    for r in runs:
        r.update(judge(r, ref))
        row = table.setdefault(r["fault"], {}).setdefault(r["step"], {"runs": 0, "safe": 0, "correct": 0, "stop": 0,
                                                                       "done": 0, "other": 0, "detect_s": [],
                                                                       "stop_after_s": [], "expected": set()})
        row["runs"] += 1
        row["safe"] += r["safe"]
        row["correct"] += r["correct"]
        row["stop" if r["result"] == "stop" else "done" if r["result"] == "done" else "other"] += 1
        row["expected"].add(r["expected"])
        for k in ("detect_s", "stop_after_s"):
            if r[k] is not None:
                row[k].append(r[k])
        if not r["correct"]:
            wrong.append({k: r[k] for k in ("fault", "step", "fraction", "seed", "injected_s", "expected", "result",
                                            "stop_reason")})
    out = {}
    for fault, steps in table.items():
        out[fault] = {}
        for step, row in steps.items():
            d = {k: row[k] for k in ("runs", "safe", "correct", "stop", "done", "other")}
            d["expected"] = sorted(row["expected"])
            for k in ("detect_s", "stop_after_s"):
                xs = row[k]
                d[k] = {"median": float(np.median(xs)), "max": float(max(xs))} if xs else None
            out[fault][step] = d
    total = len(runs)
    return {"runs": total, "safe": sum(r["safe"] for r in runs), "correct": sum(r["correct"] for r in runs),
            "windows": ref["windows"],
            "table": out, "wrong": wrong}


def markdown(result) -> str:
    lines = [f"**Fault campaign**: {result['safe']} of {result['runs']} runs end safely (a safe stop where the "
             f"fault matters, a normal finish where it no longer can); {result['correct']} with the expected reason.",
             "", "| Fault | Switched on in | Runs | Safe | Expected reason | Safe stops | Finished | "
             "Detection (median / max, s) | Expected |", "|---|---|---|---|---|---|---|---|---|"]
    for fault, steps in result["table"].items():
        for step, d in steps.items():
            det = "-" if d["detect_s"] is None else f"{d['detect_s']['median']:.2f} / {d['detect_s']['max']:.2f}"
            lines.append(f"| {fault} | {step} | {d['runs']} | {d['safe']} | {d['correct']} | {d['stop']} | "
                         f"{d['done']} | {det} | {'; '.join(d['expected'])} |")
    if result["wrong"]:
        lines += ["", "| Unexpected | Step | Seed | Switched on (s) | Expected | Result | Reason |",
                  "|---|---|---|---|---|---|---|"]
        for w in result["wrong"]:
            lines.append(f"| {w['fault']} | {w['step']} {w['fraction']:g} | {w['seed']} | {w['injected_s']} | "
                         f"{w['expected']} | {w['result']} | {w['stop_reason'] or '-'} |")
    lines.append("")
    lines.append("Windows (the last time each fault can stop the run): "
                 + ", ".join(f"{k} {v:.1f} s" for k, v in result["windows"].items()) + ".")
    return "\n".join(lines) + "\n"


def plot(runs, ref, png) -> Path:
    """Detection time against injection time per fault; wrong outcomes as red crosses, the window end in red."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    faults = sorted({r["fault"] for r in runs})
    fig, axes = plt.subplots(len(faults), 1, figsize=(11, 2.6 * len(faults)), sharex=True, squeeze=False)
    for ax, fault in zip(axes[:, 0], faults):
        rs = [r for r in runs if r["fault"] == fault and r["injected_s"] is not None]
        stop = [r for r in rs if r["result"] == "stop" and r.get("correct")]
        done = [r for r in rs if r["result"] == "done" and r.get("correct")]
        other = [r for r in rs if r["result"] == "stop" and r.get("safe") and not r.get("correct")]
        bad = [r for r in rs if not r.get("safe")]
        ax.plot([r["injected_s"] for r in stop], [r["detect_s"] for r in stop], "o", ms=4, color="#1f6feb",
                label="safe stop, expected reason")
        if other:
            ax.plot([r["injected_s"] for r in other], [r["detect_s"] for r in other], "D", ms=5, color="#e3a21a",
                    label="safe stop, another check first")
        ax.plot([r["injected_s"] for r in done], [0] * len(done), "s", ms=4, color="#2e9d58",
                label="finished (fault after its window)")
        if bad:
            ax.plot([r["injected_s"] for r in bad], [r["detect_s"] or 0 for r in bad], "x", ms=8, mew=2,
                    color="red", label="unexpected outcome")
        w = ref["windows"].get(fault)
        if w is not None:
            ax.axvline(w, color="red", lw=1.2, label=f"window ends {w:.1f} s")
        for _, start, _ in ref["steps"]:
            ax.axvline(start, color="#888", lw=0.5, ls=":")
        ax.set_ylabel("detection, s")
        ax.set_title(fault, fontsize=10)
        ax.legend(fontsize=7, loc="upper right")
    axes[-1, 0].set_xlabel("fault switched on at sim time, s (dotted: step starts)")
    fig.tight_layout()
    png = Path(png)
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=100)
    plt.close(fig)
    return png


def load(out: Path) -> tuple[list[dict], dict]:
    ref = json.loads((out / "reference.json").read_text(encoding="utf-8"))
    runs = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(out.glob("runs/*.json"))]
    return runs, ref


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--binary", default=swap_sweep.default_binary(), help="swap binary (or a .py stand-in)")
    ap.add_argument("--out", type=Path, default=ROOT / "out" / "swap_faults")
    ap.add_argument("--faults", help="comma-separated faults (default: every one the binary lists)")
    ap.add_argument("--seeds", default="1-3")
    ap.add_argument("--points", default="0.25,0.75", help="fractions of each step at which to switch a fault on")
    ap.add_argument("--speed", type=float, default=10.0, help="live pace away from the injection, x wall clock")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--analyse", type=Path, metavar="OUT", help="only analyse the runs in OUT")
    ap.add_argument("--json", type=Path, help="result file (default <out>/faults.json)")
    ap.add_argument("--markdown", type=Path)
    ap.add_argument("--plot", type=Path)
    args = ap.parse_args(argv)
    out = args.analyse or args.out
    if args.analyse:
        runs, ref = load(out)
    else:
        cmd = swap_sweep.command(args.binary)
        seeds = swap_sweep.parse_seeds(args.seeds)
        ref = reference(cmd, seeds[0], out)
        faults = args.faults.split(",") if args.faults else ref["faults"]
        points = [float(p) for p in args.points.split(",")]
        jobs = plan(ref, faults, points)
        (out / "runs").mkdir(parents=True, exist_ok=True)
        runs = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = {pool.submit(live_run, cmd, s, f, t, args.speed): (f, step, p, s)
                       for f, step, p, t in jobs for s in seeds}
            for i, fut in enumerate(concurrent.futures.as_completed(futures), 1):
                f, step, p, s = futures[fut]
                r = fut.result()
                r.update({"step": step, "fraction": p})
                (out / "runs" / f"{f}-{step}-{p:g}-{s}.json").write_text(json.dumps(r, indent=1) + "\n",
                                                                         encoding="utf-8", newline="\n")
                runs.append(r)
                print(f"\r{i}/{len(futures)} runs", end="", file=sys.stderr, flush=True)
        print(file=sys.stderr)
    order = {name: i for i, (name, _, _) in enumerate(ref["steps"])}
    runs.sort(key=lambda r: (r["fault"], order.get(r["step"], 99), r["fraction"], r["seed"]))
    result = analyse(runs, ref)
    path = args.json or out / "faults.json"
    path.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    text = markdown(result)
    if args.markdown:
        args.markdown.write_text(text, encoding="utf-8", newline="\n")
    if args.plot:
        plot(runs, ref, args.plot)
    print(text)
    return 0 if result["safe"] == result["runs"] else 1


if __name__ == "__main__":
    sys.exit(main())
