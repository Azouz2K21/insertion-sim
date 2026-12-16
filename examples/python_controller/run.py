"""Starts the sim on a free port in 8350-8379, runs the Python controller against it, prints both reports.

    python examples/python_controller/run.py                 # lockstep, as fast as the controller answers
    python examples/python_controller/run.py --pace 1        # each 2 ms cycle held to the wall clock
"""

import argparse
import json
import os
import socket
import subprocess
import sys
from pathlib import Path

import controller

ROOT = Path(__file__).resolve().parents[2]
PORTS = range(8350, 8380)


def free_port() -> int:
    for port in PORTS:
        with socket.socket() as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                pass
    raise RuntimeError(f"no free port in {PORTS.start}-{PORTS.stop - 1}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pace", type=float, default=0.0, help="multiple of real time; 0 runs as fast as possible")
    parser.add_argument("--seconds", type=float, default=5.0, help="sim time to run, s")
    parser.add_argument("--scenario", type=Path, default=ROOT / "scenarios" / "examples" / "free_motion.toml")
    parser.add_argument("--bin-dir", type=Path, default=ROOT / "target" / "release")
    parser.add_argument("--out", type=Path, default=ROOT / "out" / "python_controller")
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    port = free_port()
    sim_cmd = [str(args.bin_dir / ("sim.exe" if os.name == "nt" else "sim")), "--scenario", str(args.scenario),
               "--port", str(port), "--out", str(args.out / "run.mcap"), "--pace", str(args.pace)]
    if args.pace > 0:
        sim_cmd += ["--timing", str(args.out / "timing.csv")]
    sim = subprocess.Popen(sim_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        ready = sim.stdout.readline()  # "sim: listening on 127.0.0.1:<port>" once the port is bound
        if "listening" not in ready:
            raise RuntimeError(f"sim did not start: {ready}{sim.stdout.read()}")
        result = controller.run(f"127.0.0.1:{port}", args.seconds)
        output, _ = sim.communicate(timeout=60)
    finally:
        if sim.poll() is None:
            sim.kill()
            sim.wait()
    print(controller.report(result))
    for line in output.splitlines():
        if line.startswith('{"realtime":'):
            t = json.loads(line)["realtime"]
            r = t["response_us"]
            print(f"sim: pace {t['pace']}, {t['cycles']} cycles, {t['deadline_misses']} deadline misses, "
                  f"response p50 {r['p50']:.0f} us, p99 {r['p99']:.0f} us, max {r['max']:.0f} us")
        elif line.startswith('{"cycles":'):
            s = json.loads(line)
            print(f"sim: {s['sim_time_s']:.3f} s sim time in {s['wall_time_s']:.3f} s wall time "
                  f"(real-time factor {s['real_time_factor']:.2f})")
        else:
            print(line)
    print(f"run log {args.out / 'run.mcap'}")
    return sim.returncode


if __name__ == "__main__":
    sys.exit(main())
