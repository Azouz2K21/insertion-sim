import repro
import robotlog
import runlog
import synth


def test_keeps_only_the_bus_channels(tmp_path):
    full, bus = tmp_path / "full.mcap", tmp_path / "bus.mcap"
    synth.write_run(full, duration_s=2.0)
    count = robotlog.keep_bus(full, bus)
    kept = runlog.read(bus)
    assert {r.channel for r in kept} == set(runlog.ROBOT_CHANNELS) and len(kept) == count == 2000
    original = [r for r in runlog.read(full) if r.channel in runlog.ROBOT_CHANNELS]
    assert [(r.channel, r.log_time, r.msg) for r in kept] == [(r.channel, r.log_time, r.msg) for r in original]
    assert repro.scenario_toml(bus, "x") == repro.scenario_toml(full, "x").replace("full.mcap", "bus.mcap")
