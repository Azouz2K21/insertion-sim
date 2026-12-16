"""Generates the Python message code for proto/insertion/v1/hal.proto and proto/thread/v1/thread.proto into tools/gen/."""

import sys
from pathlib import Path

from grpc_tools import protoc

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "tools" / "gen"
PROTOS = ("insertion/v1/hal.proto", "thread/v1/thread.proto")


def generate(out_dir: Path = OUT_DIR) -> None:
    """Runs protoc (from grpcio-tools) on the bus and telemetry messages."""
    out_dir.mkdir(parents=True, exist_ok=True)
    for proto in PROTOS:
        args = ["protoc", f"-I{ROOT / 'proto'}", f"--python_out={out_dir}", proto]
        if protoc.main(args) != 0:
            sys.exit("protoc failed")


if __name__ == "__main__":
    generate()
