"""Stand-ins for the sim and robot binaries: the sim waits for the robot on its port, then writes a synthetic run."""

import argparse
import json
import os
import socket
import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
import synth  # noqa: E402


def sim(args):
    with socket.create_server(("127.0.0.1", args.port)) as server:
        while True:
            conn, _ = server.accept()
            with conn:
                if conn.recv(5) == b"hello":
                    break
    drift = 1 if os.environ.get("FAKE_SIM_DRIFT") and Path(args.out).name != "run.mcap" else 0
    synth.write_run(args.out, duration_s=5.5, seed=args.seed + drift)
    if args.pace:
        spread = {"p50": 100.0, "p99": 900.0, "max": 2500.0}
        Path(args.timing).write_text("cycle,step_us,send_late_us,response_us,missed\n0,90.0,0.0,100.0,0\n")
        print(json.dumps({"realtime": {"pace": args.pace, "cycles": 2750, "deadline_misses": 1, "response_us": spread,
                                       "step_us": spread, "send_late_us": spread}}))


def robot(args):
    host, port = args.addr.removeprefix("http://").split(":")
    with socket.create_connection((host, int(port))) as conn:
        conn.sendall(b"hello")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", choices=["sim", "robot"])
    for flag in ("--scenario", "--out", "--addr", "--config", "--timing"):
        parser.add_argument(flag)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--pace", type=float, default=0.0)
    parser.add_argument("--port", type=int)
    args = parser.parse_args()
    sim(args) if args.binary == "sim" else robot(args)
