"""Runs scenarios: starts the sim, then the robot, on a free port; checks each run and writes its summary."""

import argparse
import json
import os
import socket
import subprocess
import sys
import threading
import time
import tomllib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import check
import dethash
import runlog

ROOT = Path(__file__).resolve().parents[1]


class PortPool:
    """Hands out ports in 8300-8399 that nothing else is bound to."""

    def __init__(self, first=8300, last=8399):
        self.ports = list(range(max(first, 8300), min(last, 8399) + 1))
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


def is_free(port: int) -> bool:
    with socket.socket() as s:
        try:
            s.bind(("127.0.0.1", port))
            return True
        except OSError:
            return False


def binary(bin_dir: Path, name: str) -> list[str]:
    """Command line start of a binary in bin_dir."""
    return [str(bin_dir / (name + ".exe" if os.name == "nt" else name))]


def wait_for_port(port: int, process: subprocess.Popen, timeout_s: float) -> None:
    """Returns once the process accepts connections on the port."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"sim exited with code {process.returncode} before listening")
        try:
            socket.create_connection(("127.0.0.1", port), timeout=0.2).close()
            return
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"sim not listening on port {port} after {timeout_s} s")


def run_once(scenario: Path, seed: int, mcap: Path, args, port: int) -> dict:
    """One sim and robot pair; returns wall time and exit codes."""
    mcap.parent.mkdir(parents=True, exist_ok=True)
    log = open(mcap.with_suffix(".log"), "w")
    start = time.monotonic()
    fidelity = ["--fidelity", args.fidelity] if args.fidelity else []
    sim = subprocess.Popen(binary(args.bin_dir, "sim") + ["--scenario", str(scenario), "--seed", str(seed),
                                                          "--port", str(port), "--out", str(mcap)] + fidelity,
                           stdout=log, stderr=subprocess.STDOUT)
    robot = None
    try:
        wait_for_port(port, sim, timeout_s=30.0)
        robot = subprocess.Popen(binary(args.bin_dir, "robot") + ["--addr", f"http://127.0.0.1:{port}",
                                                                  "--config", str(args.config)],
                                 stdout=log, stderr=subprocess.STDOUT)
        robot.wait(timeout=args.timeout)
        sim.wait(timeout=args.timeout)
    finally:
        for process in (robot, sim):
            if process is not None and process.poll() is None:
                process.kill()
                process.wait()
        log.close()
    return {"wall_time_s": time.monotonic() - start, "sim_exit": sim.returncode, "robot_exit": robot.returncode}


def run_scenario(scenario: Path, seed: int, args, pool: PortPool) -> dict:
    """Runs one scenario and seed (twice with --twice), checks it and writes summary.json."""
    with open(scenario, "rb") as f:
        spec = tomllib.load(f)
    folder = args.out / spec.get("name", scenario.stem) / str(seed)
    port = pool.acquire()
    try:
        summary = {"scenario": spec.get("name", scenario.stem), "seed": seed, "port": port,
                   "faults": [f["kind"] for f in spec.get("faults", [])], "criteria": spec.get("criteria", {})}
        summary.update(run_once(scenario, seed, folder / "run.mcap", args, port))
        records = runlog.read(folder / "run.mcap")
        summary["sim_time_s"] = max(r.log_time for r in records) / 1e9
        summary["real_time_factor"] = summary["sim_time_s"] / summary["wall_time_s"]
        summary["hash"] = dethash.digest_records(records)
        summary["fidelity"] = "high" if runlog.by_channel(records, "/run")[0].fidelity else "ideal"
        summary.update(check.evaluate(records, spec.get("criteria", {})))
        ok = summary["passed"] and summary["sim_exit"] == 0 and summary["robot_exit"] == 0
        if args.twice:
            repeat = run_once(scenario, seed, folder / "run2.mcap", args, port)
            summary["hash_repeat"] = dethash.digest(folder / "run2.mcap")
            summary["deterministic"] = summary["hash"] == summary["hash_repeat"]
            ok = ok and summary["deterministic"] and repeat["sim_exit"] == 0 and repeat["robot_exit"] == 0
        summary["passed"] = ok
    except (OSError, RuntimeError, subprocess.TimeoutExpired, IndexError, ValueError) as error:
        summary["error"] = str(error)
        summary["passed"] = False
    finally:
        pool.release(port)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def markdown(summaries: list[dict]) -> str:
    """Results and determinism table for the CI job summary."""
    lines = ["| Scenario | Seed | Outcome | Result | Hash | Repeat | Real-time factor |",
             "|---|---|---|---|---|---|---|"]
    for s in summaries:
        repeat = ""
        if "hash_repeat" in s:
            repeat = s["hash_repeat"][:12] + (" (match)" if s["deterministic"] else " (MISMATCH)")
        lines.append(f"| {s['scenario']} | {s['seed']} | {s.get('outcome', s.get('error', ''))} | "
                     f"{'pass' if s['passed'] else 'FAIL'} | {s.get('hash', '')[:12]} | {repeat} | "
                     f"{s.get('real_time_factor', 0):.1f} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenarios", nargs="+", type=Path, help="scenario TOML files")
    parser.add_argument("--seeds", type=int, default=1, help="runs per scenario: seeds base, base+1, ...")
    parser.add_argument("--jobs", type=int, default=1, help="runs at the same time")
    parser.add_argument("--twice", action="store_true", help="run each seed twice and compare the hashes")
    parser.add_argument("--bin-dir", type=Path, default=ROOT / "target" / "release")
    parser.add_argument("--config", type=Path, default=ROOT / "models" / "robot.toml")
    parser.add_argument("--out", type=Path, default=ROOT / "out")
    parser.add_argument("--timeout", type=float, default=600.0, help="wall seconds per process")
    parser.add_argument("--markdown", type=Path, help="append the results table to this file")
    parser.add_argument("--first-port", type=int, default=8300,
                        help="lowest port to use, so runs from several worktrees can share 8300-8399")
    parser.add_argument("--last-port", type=int, default=8399, help="highest port to use")
    parser.add_argument("--fidelity", choices=["ideal", "high"],
                        help="device model fidelity for every run (default: the scenario's, else models/robot.toml)")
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
    return 0 if all(s["passed"] for s in summaries) else 1


if __name__ == "__main__":
    sys.exit(main())
