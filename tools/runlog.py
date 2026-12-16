"""Reads a run's MCAP file into decoded protobuf messages in sim-time order."""

import math
import sys
import tomllib
from pathlib import Path
from typing import NamedTuple

from mcap.reader import make_reader

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "gen"))
from insertion.v1 import hal_pb2 as pb  # noqa: E402
from thread.v1 import thread_pb2 as tpb  # noqa: E402

ROBOT_CHANNELS = ("/bus/command", "/bus/sensors")  # what a robot records; /run, /truth and /events are the sim's
TYPES = {
    "/run": pb.RunInfo,
    "/bus/command": pb.Command,
    "/bus/sensors": pb.SensorFrame,
    "/truth": pb.Truth,
    "/events": pb.Event,
    "/thread/run": tpb.RunInfo,
    "/thread/bus/command": tpb.Command,
    "/thread/bus/sensors": tpb.SensorFrame,
    "/thread/truth": tpb.Truth,
    "/thread/events": tpb.Event,
    "/thread/insertions": tpb.Insertion,
}


class Record(NamedTuple):
    channel: str
    log_time: int
    msg: object


def read(path) -> list[Record]:
    """All messages of the run, sorted by (log_time, channel); file order breaks ties."""
    records = []
    with open(path, "rb") as f:
        for _, channel, message in make_reader(f).iter_messages(log_time_order=False):
            records.append(Record(channel.topic, message.log_time, TYPES[channel.topic].FromString(message.data)))
    records.sort(key=lambda r: (r.log_time, r.channel))
    return records


def by_channel(records: list[Record], channel: str) -> list:
    """The messages of one channel, in order."""
    return [r.msg for r in records if r.channel == channel]


def counts_per_rad() -> float:
    """Encoder resolution from models/robot.toml."""
    with open(ROOT / "models" / "robot.toml", "rb") as f:
        return tomllib.load(f)["encoders"]["counts_per_rev"] / (2 * math.pi)
