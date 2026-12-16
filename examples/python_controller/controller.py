"""A joint-space P controller in Python, plugged into the sim over the HardwareBus gRPC contract.

    python examples/python_controller/controller.py --addr 127.0.0.1:8350 --seconds 5

It opens HardwareBus.Cycle (proto/insertion/v1/hal.proto), moves the wrist joints a little from the start pose and
holds there. Any language with gRPC can drive the sim the same way: send Command k, read SensorFrame k, repeat.
"""

import argparse
import math
import queue
import sys
import time
from pathlib import Path

import grpc

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "gen"))
from insertion.v1 import hal_pb2 as pb  # noqa: E402

CYCLE = "/insertion.v1.HardwareBus/Cycle"
COUNTS_PER_REV = 1 << 20  # models/robot.toml [encoders]
MOVE_RAD = [0.0, 0.0, 0.0, 0.05, -0.05, 0.2]  # wrist joints only: a small move clear of the socket
GAIN_PER_S = 4.0
MAX_SPEED_RAD_S = 0.2


def joint_angles(frame) -> list[float]:
    """Joint angles (rad) from the frame's absolute encoders."""
    if len(frame.encoders) != 6 or not all(e.valid for e in frame.encoders):
        raise RuntimeError(f"frame {frame.seq}: encoders missing or invalid")
    return [e.counts * 2 * math.pi / COUNTS_PER_REV for e in frame.encoders]


def velocity(q: list[float], target: list[float]) -> list[float]:
    """Joint velocity command (rad/s): proportional to the error, capped."""
    return [max(-MAX_SPEED_RAD_S, min(MAX_SPEED_RAD_S, GAIN_PER_S * (t - x))) for x, t in zip(q, target)]


def command(seq: int, joint_velocity: list[float]) -> pb.Command:
    return pb.Command(seq=seq, joint_velocity=joint_velocity, drives_enabled=True,
                      status=pb.ControllerStatus(state="Move"))


def run(addr: str, seconds: float) -> dict:
    """Drive the sim at addr for this much sim time; returns what the run did."""
    channel = grpc.insecure_channel(addr)
    cycle = channel.stream_stream(CYCLE, request_serializer=pb.Command.SerializeToString,
                                  response_deserializer=pb.SensorFrame.FromString)
    outbox = queue.SimpleQueue()

    def commands():
        while (cmd := outbox.get()) is not None:
            yield cmd

    # The robot speaks first: command 0 holds the arm still, and frame 0 answers it with the start pose.
    seq, q, target, cycles, worst_ns, sim_ns, closing = 0, None, None, 0, 0, 0, False
    outbox.put(command(0, [0.0] * 6))
    try:
        for frame in cycle(commands()):
            received = time.perf_counter_ns()
            if closing:
                raise RuntimeError(f"frame {frame.seq} after the stream was closed")
            if frame.seq != seq:
                raise RuntimeError(f"frame {frame.seq} answers command {seq}")
            cycles, sim_ns = cycles + 1, frame.sim_time_ns
            if not frame.frame_lost:
                q = joint_angles(frame)
                target = target or [a + d for a, d in zip(q, MOVE_RAD)]
            if sim_ns >= seconds * 1e9:
                outbox.put(None)  # close our side; the sim then ends the run and closes its side
                closing = True
                continue
            seq += 1
            outbox.put(command(seq, velocity(q, target) if q else [0.0] * 6))
            worst_ns = max(worst_ns, time.perf_counter_ns() - received)
    finally:
        outbox.put(None)
        channel.close()
    error = max(abs(t - x) for x, t in zip(q, target)) if q else math.nan
    return {"sim_time_s": sim_ns / 1e9, "cycles": cycles, "worst_response_us": worst_ns / 1e3,
            "max_joint_error_mrad": error * 1e3}


def report(result: dict) -> str:
    return (f"controller: {result['sim_time_s']:.3f} s sim time, {result['cycles']} cycles, worst response "
            f"{result['worst_response_us']:.0f} us (frame in to command out), joint error "
            f"{result['max_joint_error_mrad']:.2f} mrad")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--addr", required=True, help="host:port of a running sim")
    parser.add_argument("--seconds", type=float, default=5.0, help="sim time to run, s")
    args = parser.parse_args(argv)
    print(report(run(args.addr, args.seconds)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
