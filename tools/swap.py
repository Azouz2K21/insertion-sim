"""One command for the battery swap: build, run it twice, compare the runs, render the replay, print steps and checks.

    python tools/swap.py             build if needed, run seed 1 twice into out/swap/1, render the replay and the
                                     close-camera video (tools/swap_video.py), print a summary
    python tools/swap.py --offline   show the precomputed run in results/swap/ without building or running anything
    python tools/swap.py --mock      the same on the dashboard's mock cell (tools/live_mock.py), no build

Each run writes run.jsonl (`swap --log-jsonl`) and summary.json; the repeat goes into <folder>/repeat. The two runs
must give the same summary hash and byte-identical logs, the sequence must end done and no check may fail.
"""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
import webbrowser
from pathlib import Path

import live

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results" / "swap"
MOCK = Path(__file__).resolve().with_name("live_mock.py")
SAVED = ("result.json", "summary.json", "replay.gif", "replay.mp4", "two-arm-swap.mp4")  # MBs: the log stays in out/


def build() -> None:
    """cargo build --release -p swap (quick when up to date); without cargo, the binary already built is used."""
    if shutil.which("cargo") is None:
        print("cargo not found: using target/release/swap as built")
        return
    if subprocess.run(["cargo", "build", "--release", "-p", "swap"], cwd=ROOT).returncode != 0:
        sys.exit("build failed: python tools/swap.py --offline shows the precomputed run")


def command(mock: bool) -> list[str]:
    if mock:
        return [sys.executable, str(MOCK)]
    exe = ROOT / "target" / "release" / ("swap.exe" if os.name == "nt" else "swap")
    if not exe.exists():
        sys.exit(f"{exe} not found: build it, or use --offline or --mock")
    return [str(exe)]


def run_once(cmd: list[str], seed: int, folder: Path) -> dict:
    """One swap into folder (run.jsonl, summary.json, run.log); its summary with the exit code."""
    folder.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    proc = subprocess.run(cmd + ["--seed", str(seed), "--out", str(folder), "--log-jsonl", str(folder / "run.jsonl")],
                          cwd=ROOT, capture_output=True, text=True, timeout=900)
    (folder / "run.log").write_text(proc.stdout + proc.stderr, encoding="utf-8")
    path = folder / "summary.json"
    summary = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    summary["exit"] = proc.returncode
    summary.setdefault("wall_time_s", time.monotonic() - started)
    return summary


def log_hash(folder: Path) -> str:
    """sha256 of the run's JSON-lines log ("" without one)."""
    log = folder / "run.jsonl"
    return hashlib.sha256(log.read_bytes()).hexdigest() if log.exists() else ""


def steps_of(summary: dict, hello: dict, states: list[dict]) -> list[dict]:
    """Each step's name, start, end and timeout: from the summary, else from the states."""
    if summary.get("steps"):
        return [{k: s.get(k) for k in ("name", "start_s", "end_s", "timeout_s")} for s in summary["steps"]]
    steps = [{"name": n, "start_s": None, "end_s": None, "timeout_s": None} for n in hello.get("steps", [])]
    for s in states:
        i = s.get("step_index", 0)
        if i < len(steps) and steps[i]["start_s"] is None:
            steps[i]["start_s"] = s["t"]
            if i > 0 and steps[i - 1]["end_s"] is None:
                steps[i - 1]["end_s"] = s["t"]
    if states and states[-1].get("step_index", 0) >= len(steps) and steps and steps[-1]["end_s"] is None:
        steps[-1]["end_s"] = next(s["t"] for s in states if s.get("step_index", 0) >= len(steps))
    return steps


def checks_of(hello: dict, states: list[dict]) -> list[dict]:
    """Each check of the hello: its peak and last value over the run, its limit and the first time it failed."""
    out = []
    for name, spec in hello.get("checks", {}).items():
        values = [s["checks"][name] for s in states if name in s.get("checks", {})]
        numbers = [c["value"] for c in values if isinstance(c.get("value"), (int, float))]
        failed = next((s["t"] for s in states if not s.get("checks", {}).get(name, {}).get("ok", True)), None)
        out.append({"name": name, "peak": max(numbers) if numbers else None,
                    "last": values[-1].get("value") if values else None, "limit": spec.get("limit"),
                    "unit": spec.get("unit", ""), "failed_at_s": failed})
    return out


def result(seed: int, folder: Path, first: dict, repeat: dict, mock: bool) -> dict:
    """What the two runs show: outcome, determinism, steps and checks."""
    hello, states, _ = live.read_log(folder / "run.jsonl")
    checks = checks_of(hello, states)
    res = {"seed": seed, "cell": "mock" if mock else "swap", "outcome": first.get("outcome", "unknown"),
           "stop_reason": first.get("stop_reason", ""), "sim_time_s": first.get("sim_time_s", states[-1]["t"]),
           "real_time_factor": first.get("real_time_factor"), "exit": first["exit"], "repeat_exit": repeat["exit"],
           "hash": first.get("hash", ""), "hash_repeat": repeat.get("hash", ""),
           "log_sha256": log_hash(folder), "log_sha256_repeat": log_hash(folder / "repeat"),
           "steps": steps_of(first, hello, states), "checks": checks}
    res["deterministic"] = (res["hash"] == res["hash_repeat"] and bool(res["log_sha256"])
                            and res["log_sha256"] == res["log_sha256_repeat"])
    res["passed"] = (res["outcome"] == "done" and res["deterministic"] and res["exit"] == 0
                     and res["repeat_exit"] == 0 and all(c["failed_at_s"] is None for c in checks))
    return res


def num(v, fmt="{:.2f}") -> str:
    if isinstance(v, bool) or v is None:
        return "-" if v is None else str(v).lower()
    return fmt.format(v) if isinstance(v, (int, float)) else str(v)


def table(res: dict) -> str:
    """The run as text: headline, determinism, one row per step and per check."""
    rtf = f" at {res['real_time_factor']}x real time" if res.get("real_time_factor") else ""
    lines = [f"Battery swap, seed {res['seed']} ({res['cell']}): {res['outcome']}"
             f"{' (' + res['stop_reason'] + ')' if res.get('stop_reason') else ''}, {num(res['sim_time_s'], '{:.1f}')} s"
             f" sim{rtf}",
             f"Determinism: summary hash {res['hash'][:12] or '-'} vs repeat {res['hash_repeat'][:12] or '-'}, "
             f"log sha256 {res['log_sha256'][:12]} vs repeat {res['log_sha256_repeat'][:12]}: "
             + ("same" if res["deterministic"] else "MISMATCH"), "",
             f"{'step':<20}{'start s':>9}{'end s':>9}{'took s':>9}{'timeout s':>11}"]
    for s in res["steps"]:
        took = s["end_s"] - s["start_s"] if s["end_s"] is not None and s["start_s"] is not None else None
        lines.append(f"{s['name']:<20}{num(s['start_s']):>9}{num(s['end_s']):>9}{num(took):>9}"
                     f"{num(s['timeout_s'], '{:.1f}'):>11}")
    lines += ["", f"{'check':<26}{'peak':>9}{'last':>9}{'limit':>13}  result"]
    for c in res["checks"]:
        limit = f"{num(c['limit'], '{:g}')} {c['unit']}".strip() if c["limit"] is not None else "-"
        verdict = "ok" if c["failed_at_s"] is None else f"FAILED at {c['failed_at_s']:.2f} s"
        lines.append(f"{c['name']:<26}{num(c['peak']):>9}{num(c['last']):>9}{limit:>13}  {verdict}")
    lines += ["", "PASS" if res["passed"] else "FAIL"]
    return "\n".join(lines)


def offline(no_open: bool) -> int:
    path = RESULTS / "result.json"
    if not path.exists():
        sys.exit(f"{path} not found: run python tools/swap.py --save once")
    res = json.loads(path.read_text(encoding="utf-8"))
    print(table(res))
    gif = RESULTS / "replay.gif"
    if gif.exists():
        print(f"\nReplay: {gif}")
        if not no_open:
            webbrowser.open(gif.as_uri())
    return 0 if res["passed"] else 1


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--offline", action="store_true", help="show results/swap/ without building or running")
    parser.add_argument("--mock", action="store_true", help="run the dashboard's mock cell instead of swap")
    parser.add_argument("--seed", type=int, default=1, help="run seed")
    parser.add_argument("--out", type=Path, default=ROOT / "out" / "swap", help="output folder")
    parser.add_argument("--no-build", action="store_true", help="use target/release/swap as built")
    parser.add_argument("--no-render", action="store_true", help="skip the replay and the video")
    parser.add_argument("--no-video", action="store_true", help="skip the close-camera video (two-arm-swap.mp4)")
    parser.add_argument("--no-open", action="store_true", help="do not open the replay")
    parser.add_argument("--save", action="store_true", help="copy the run into results/swap/ for --offline")
    args = parser.parse_args(argv)
    if args.offline:
        return offline(args.no_open)
    if not (args.mock or args.no_build):
        build()
    cmd = command(args.mock)
    folder = args.out / str(args.seed)
    shutil.rmtree(folder, ignore_errors=True)
    first = run_once(cmd, args.seed, folder)
    repeat = run_once(cmd, args.seed, folder / "repeat")
    if not (folder / "run.jsonl").exists():
        print((folder / "run.log").read_text(encoding="utf-8"))
        sys.exit(f"no run.jsonl in {folder}: the run failed (exit {first['exit']})")
    res = result(args.seed, folder, first, repeat, args.mock)
    (folder / "result.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8", newline="\n")
    gif = None
    if not args.no_render:
        import swap_replay  # needs MuJoCo and imageio (tools/requirements-viz.txt)

        gif = swap_replay.render(folder / "run.jsonl")
        if not args.no_video:
            import swap_video

            swap_video.render(folder / "run.jsonl", folder / "two-arm-swap.mp4")
    print(table(res))
    if gif is not None:
        print(f"\nReplay: {gif} ({gif.stat().st_size / 1e6:.1f} MB), {gif.with_suffix('.mp4')}")
        if (folder / "two-arm-swap.mp4").exists():
            print(f"Video: {folder / 'two-arm-swap.mp4'}")
        if not args.no_open:
            webbrowser.open(gif.as_uri())
    if args.save:
        RESULTS.mkdir(parents=True, exist_ok=True)
        for name in SAVED:
            if (folder / name).exists():
                shutil.copy2(folder / name, RESULTS / name)
        print(f"saved to {RESULTS}")
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
