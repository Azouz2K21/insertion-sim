"""Copies a run log keeping only what a robot records: the bus commands and sensor frames."""

import argparse
import sys
from pathlib import Path

from mcap.writer import CompressionType
from mcap_protobuf.writer import Writer

import runlog


def keep_bus(src, dst) -> int:
    """Writes the bus messages of src to dst, zstd compressed; returns how many."""
    records = [r for r in runlog.read(src) if r.channel in runlog.ROBOT_CHANNELS]
    with open(dst, "wb") as out:
        writer = Writer(out, compression=CompressionType.ZSTD)
        for r in records:
            writer.write_message(r.channel, r.msg, log_time=r.log_time, publish_time=r.log_time)
        writer.finish()
    return len(records)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="run.mcap written by the sim")
    parser.add_argument("out", type=Path, help="robot log to write")
    args = parser.parse_args(argv)
    count = keep_bus(args.run, args.out)
    print(f"{count} messages, {args.out.stat().st_size / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
