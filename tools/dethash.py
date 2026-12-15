"""Determinism hash of a run: the decoded messages in sim-time order, not the MCAP file bytes."""

import argparse
import hashlib
import sys

import runlog


def canonical(records) -> list[tuple[str, int, bytes]]:
    """(channel, log_time, deterministic serialization) for every message, in sim-time order."""
    return [(r.channel, r.log_time, r.msg.SerializeToString(deterministic=True)) for r in records]


def digest(path) -> str:
    """Hash of the run file at path."""
    return digest_records(runlog.read(path))


def digest_records(records) -> str:
    """SHA-256 over channel name, log_time and deterministic message bytes of every message."""
    h = hashlib.sha256()
    for channel, log_time, data in canonical(records):
        h.update(channel.encode() + b"\0" + log_time.to_bytes(8, "little") + len(data).to_bytes(8, "little") + data)
    return h.hexdigest()


def describe(record) -> str:
    channel, log_time, data = record
    msg = runlog.TYPES[channel].FromString(data)
    return f"{channel} log_time {log_time}: {str(msg).replace(chr(10), ' ')[:600]}"


def compare(a, b) -> int:
    """Prints the first differing message of two runs; 0 when they match, 1 otherwise."""
    ra, rb = canonical(runlog.read(a)), canonical(runlog.read(b))
    for i, (x, y) in enumerate(zip(ra, rb)):
        if x != y:
            print(f"mismatch at message {i}\n  {a}: {describe(x)}\n  {b}: {describe(y)}")
            return 1
    if len(ra) != len(rb):
        longer, extra = (a, ra) if len(ra) > len(rb) else (b, rb)
        print(f"message {min(len(ra), len(rb))} only in {longer}: {describe(extra[min(len(ra), len(rb))])}")
        return 1
    print(f"identical: {len(ra)} messages, hash {digest(a)}")
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="*", help="MCAP files to hash")
    parser.add_argument("--compare", nargs=2, metavar=("A", "B"), help="compare two runs message by message")
    args = parser.parse_args(argv)
    if args.compare:
        return compare(*args.compare)
    for path in args.runs:
        print(f"{digest(path)}  {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
