"""Runs thread-insertion scenarios: starts thread_sim, then thread_robot, on a free port; checks and hashes each run.

    python tools/thread_run.py scenarios/thread/nominal.toml --twice
    python tools/thread_run.py scenarios/thread/*.toml --seeds 200 --jobs 4 --out out/thread
"""

import argparse
import json
import subprocess
import sys
import threading
import time
import tomllib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import dethash
import runlog
import thread_check
from run import binary, is_free, wait_for_port

ROOT = Path(__file__).resolve().parents[1]
PORTS = (8350, 8369)  # this cell's share of 8300-8399


class PortPool:
    """Hands out ports in [first, last] that nothing else is bound to."""

    def __init__(self, first, last):
        self.ports = list(range(first, last + 1))
        self.used = set()
        self.lock = threading.Lock()

    def acquire(self) -> int:
        with self.lock:
            for port in self.ports:
                if port not in self.used and is_free(port):
                    self.used.add(port)
                    return port
        raise RuntimeError(f"no free port in {self.ports[0]}-{self.ports[-1]}")

    def release(self, port: int) -> None:
        with self.lock:
            self.used.discard(port)


def compensation(spec: dict, args) -> str:
    """Motion compensation the robot runs with: the command line, else the scenario's [robot], else predict."""
    return args.compensation or spec.get("robot", {}).get("compensation", "predict")


def run_once(scenario: Path, seed: int, mcap: Path, args, port: int, mode: str) -> dict:
    """One sim and robot pair; returns wall time and exit codes."""
    mcap.parent.mkdir(parents=True, exist_ok=True)
    log = open(mcap.with_suffix(".log"), "w")
    start = time.monotonic()
    sim = subprocess.Popen(binary(args.bin_dir, "thread_sim") + ["--scenario", str(scenario), "--seed", str(seed),
                                                                 "--port", str(port), "--out", str(mcap)],
                           stdout=log, stderr=subprocess.STDOUT)
    robot = None
    try:
        wait_for_port(port, sim, timeout_s=30.0)
        robot = subprocess.Popen(binary(args.bin_dir, "thread_robot") + [
            "--addr", f"http://127.0.0.1:{port}", "--config", str(args.config), "--compensation", mode],
            stdout=log, stderr=subprocess.STDOUT)
        robot.wait(timeout=args.timeout)
        sim.wait(timeout=args.timeout)
    finally:
        for process in (robot, sim):
            if process is not None and process.poll() is None:
                process.kill()
                process.wait()
        log.close()
    return {"wall_time_s": time.monotonic() - start, "sim_exit": sim.returncode,
            "robot_exit": None if robot is None else robot.returncode}


def run_scenario(scenario: Path, seed: int, args, pool: PortPool) -> dict:
    """Runs one scenario and seed (twice with --twice), checks it and writes summary.json."""
    with open(scenario, "rb") as f:
        spec = tomllib.load(f)
    mode = compensation(spec, args)
    name = spec.get("name", scenario.stem) + ("" if args.compensation is None else f"_{mode}")
    folder = args.out / name / str(seed)
    port = pool.acquire()
    summary = {"scenario": name, "seed": seed, "port": port, "compensation": mode,
               "faults": [f["kind"] for f in spec.get("faults", [])], "criteria": spec.get("criteria", {})}
    try:
        summary.update(run_once(scenario, seed, folder / "run.mcap", args, port, mode))
        records = runlog.read(folder / "run.mcap")
        summary["sim_time_s"] = max(r.log_time for r in records) / 1e9
        summary["real_time_factor"] = summary["sim_time_s"] / summary["wall_time_s"]
        summary["hash"] = dethash.digest_records(records)
        summary.update(thread_check.evaluate(records, spec.get("criteria", {})))
        ok = summary["passed"] and summary["sim_exit"] == 0 and summary["robot_exit"] == 0
        if args.twice:
            repeat = run_once(scenario, seed, folder / "run2.mcap", args, port, mode)
            summary["hash_repeat"] = dethash.digest(folder / "run2.mcap")
            summary["deterministic"] = summary["hash"] == summary["hash_repeat"]
            ok = ok and summary["deterministic"] and repeat["sim_exit"] == 0 and repeat["robot_exit"] == 0
        summary["passed"] = ok
        if args.prune and ok:
            for path in folder.glob("*.mcap"):
                path.unlink()
    except (OSError, RuntimeError, subprocess.TimeoutExpired, IndexError, ValueError, KeyError) as error:
        summary["error"] = f"{type(error).__name__}: {error}"
        summary["passed"] = False
    finally:
        pool.release(port)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def markdown(summaries: list[dict]) -> str:
    """Results and determinism table for the CI job summary."""
    lines = ["| Scenario | Seed | Outcome | Fault | Placed | Max depth error (um) | Max lateral error (um) | Result | "
             "Hash | Repeat |", "|---" * 10 + "|"]
    for s in summaries:
        repeat = ""
        if "hash_repeat" in s:
            repeat = s["hash_repeat"][:12] + (" (match)" if s["deterministic"] else " (MISMATCH)")
        m = s.get("metrics", {})
        num = lambda v: "-" if v is None else f"{v:.1f}"  # noqa: E731
        lines.append(f"| {s['scenario']} | {s['seed']} | {s.get('outcome', s.get('error', ''))} | "
                     f"{s.get('fault', '')} | {m.get('threads_placed', '-')} | {num(m.get('max_depth_error_um'))} | "
                     f"{num(m.get('max_lateral_error_um'))} | {'pass' if s['passed'] else 'FAIL'} | "
                     f"{s.get('hash', '')[:12]} | {repeat} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenarios", nargs="+", type=Path, help="scenario TOML files")
    parser.add_argument("--seeds", type=int, default=1, help="runs per scenario: seeds base, base+1, ...")
    parser.add_argument("--jobs", type=int, default=1, help="runs at the same time")
    parser.add_argument("--twice", action="store_true", help="run each seed twice and compare the hashes")
    parser.add_argument("--compensation", choices=["predict", "delayed", "none"],
                        help="override the scenario's motion compensation (the run folder gets a suffix)")
    parser.add_argument("--bin-dir", type=Path, default=ROOT / "target" / "release")
    parser.add_argument("--config", type=Path, default=ROOT / "models" / "thread_robot.toml")
    parser.add_argument("--out", type=Path, default=ROOT / "out" / "thread")
    parser.add_argument("--timeout", type=float, default=300.0, help="wall seconds per process")
    parser.add_argument("--markdown", type=Path, help="append the results table to this file")
    parser.add_argument("--prune", action="store_true", help="delete the run logs of passing runs (for sweeps)")
    parser.add_argument("--min-pass-rate", type=float, default=1.0,
                        help="succeed when at least this fraction of runs pass (determinism is always required)")
    parser.add_argument("--first-port", type=int, default=PORTS[0])
    parser.add_argument("--last-port", type=int, default=PORTS[1])
    args = parser.parse_args(argv)
    jobs = []
    for scenario in args.scenarios:
        with open(scenario, "rb") as f:
            base = tomllib.load(f).get("seed", 0)
        jobs += [(scenario, base + i) for i in range(args.seeds)]
    pool = PortPool(args.first_port, args.last_port)
    with ThreadPoolExecutor(max_workers=args.jobs) as executor:
        summaries = list(executor.map(lambda job: run_scenario(*job, args, pool), jobs))
    table = markdown(summaries)
    print(table)
    if args.markdown:
        with open(args.markdown, "a", encoding="utf-8") as f:
            f.write(table)
    passed = sum(bool(s["passed"]) for s in summaries)
    deterministic = all(s.get("deterministic", True) for s in summaries)
    print(f"{passed} of {len(summaries)} runs passed")
    return 0 if deterministic and passed >= args.min_pass_rate * len(summaries) else 1


if __name__ == "__main__":
    sys.exit(main())
