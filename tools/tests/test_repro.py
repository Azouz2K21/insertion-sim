import tomllib

import pytest

import repro
import runlog
import synth

FAULTS = [
    {"kind": "message_loss", "direction": "command", "count": 2, "start_s": 1.2},
    {"kind": "message_loss", "direction": "sensor", "count": 3, "start_s": 1.5},
    {"kind": "encoder_dropout", "joint": 2, "start_s": 2.0, "duration_s": 0.5},
    {"kind": "latency_spike", "sensor": "ft", "delay_ms": 60, "start_s": 3.2, "duration_s": 0.3},
    {"kind": "latency_spike", "sensor": "tracker", "delay_ms": 60, "start_s": 6.0, "duration_s": 0.3},
    {"kind": "ft_bias", "force_n": [0.0, 0.0, 25.0], "start_s": 2.6, "duration_s": 0.3},
]
TOL = 2 * synth.PERIOD_S


@pytest.fixture(scope="module")
def scenario(tmp_path_factory):
    path = tmp_path_factory.mktemp("repro") / "run.mcap"
    synth.write_run(path, faults=FAULTS)
    text = repro.scenario_toml(path)
    return text, tomllib.loads(text), path


def test_socket_pose_and_motion(scenario):
    _, s, _ = scenario
    assert s["socket"]["position_m"] == pytest.approx(synth.SOCKET.tolist(), abs=1e-4)
    assert s["socket"]["rpy_deg"] == pytest.approx([0.0, 0.0, 0.0], abs=0.01)
    motion = sorted(s["socket"]["motion"], key=lambda m: m["frequency_hz"])
    assert len(motion) == 2
    for fitted, (axis, amp, freq, phase) in zip(motion, synth.MOTION):
        assert fitted["axis"] == pytest.approx(axis.tolist(), abs=0.02)
        assert fitted["amplitude_mm"] == pytest.approx(amp, abs=0.05)
        assert fitted["frequency_hz"] == pytest.approx(freq, abs=0.005)
        assert fitted["phase_deg"] == pytest.approx(phase, abs=5.0)


def test_start_pose_devices_and_timing(scenario):
    _, s, _ = scenario
    assert s["start"]["joint_positions_rad"] == pytest.approx(synth.Q0.tolist(), abs=1e-4)
    assert s["control_period_s"] == pytest.approx(synth.PERIOD_S)
    assert s["duration_s"] == pytest.approx(8.0 + repro.EXTRA_S)
    d = s["devices"]
    assert (d["ft_latency_periods"], d["tracker_latency_periods"]) == (1, 5)
    assert d["tracker_rate_hz"] == pytest.approx(100.0)
    assert d["tracker_noise_mm"] == pytest.approx(0.2, abs=0.05)
    assert d["ft_noise_n"] == pytest.approx(0.5, abs=0.1)
    assert d["encoder_noise_counts"] == pytest.approx(1.0, abs=0.3)
    assert "randomize" not in s


def test_fault_windows_from_sensor_data(scenario):
    _, s, _ = scenario
    found = {(f["kind"], f.get("direction", f.get("sensor", ""))): f for f in s["faults"]}
    assert len(s["faults"]) == len(FAULTS)
    for f in FAULTS:
        got = found[(f["kind"], f.get("direction", f.get("sensor", "")))]
        assert got["start_s"] == pytest.approx(f["start_s"], abs=TOL)
        for key in ("duration_s", "joint", "count", "delay_ms"):
            if key in f:
                assert got[key] == pytest.approx(f[key], abs=TOL if key == "duration_s" else 0.5)
    # one step between two samples with 0.5 N noise each
    assert found[("ft_bias", "")]["force_n"] == pytest.approx([0.0, 0.0, 25.0], abs=2.0)
    assert s["criteria"]["outcome"] == "safe_abort" and s["criteria"]["expected_fault"] == "message_loss"


def test_output_is_deterministic_and_clean_runs_expect_success(scenario, tmp_path):
    text, _, path = scenario
    assert repro.scenario_toml(path) == text
    clean = tmp_path / "clean.mcap"
    synth.write_run(clean)
    out = tmp_path / "repro.toml"
    assert repro.main([str(clean), "--out", str(out)]) == 0
    s = tomllib.loads(out.read_text())
    assert s["faults"] == [] and s["criteria"]["outcome"] == "success" and s["seed"] == 1


def test_stale_ft_and_tracker_together_is_one_spike_on_all(tmp_path):
    path = tmp_path / "run.mcap"
    synth.write_run(path, duration_s=2.0, faults=[{"kind": "latency_spike", "sensor": "all", "delay_ms": 40,
                                                   "start_s": 1.0, "duration_s": 0.2}])
    faults = repro.find_faults(runlog.read(path), synth.PERIOD_S)
    assert [(f["kind"], f["sensor"], f["delay_ms"]) for f in faults] == [("latency_spike", "all", 40)]


def test_reads_only_what_a_robot_records(tmp_path):
    full, bus = tmp_path / "full" / "run.mcap", tmp_path / "bus" / "run.mcap"
    full.parent.mkdir()
    bus.parent.mkdir()
    synth.write_run(full)
    synth.write_run(bus, channel_order=("/bus/command", "/bus/sensors"))
    assert repro.scenario_toml(full, "same") == repro.scenario_toml(bus, "same")


def test_carrier_pushed_along_its_axis_is_not_motion(tmp_path):
    path = tmp_path / "run.mcap"
    synth.write_run(path, carrier_m_per_n=1 / 36000)
    s = tomllib.loads(repro.scenario_toml(path))
    assert s["socket"]["position_m"] == pytest.approx(synth.SOCKET.tolist(), abs=1e-4)
    assert len(s["socket"]["motion"]) == 2
    for m in s["socket"]["motion"]:
        assert abs(m["axis"] @ synth.SOCKET_AXIS) < 0.02


def test_force_steps_in_contact_are_not_bias(tmp_path):
    path = tmp_path / "run.mcap"
    synth.write_run(path, faults=[{"kind": "ft_bias", "force_n": [0.0, 30.0, 0.0], "start_s": 5.5, "duration_s": 0.5}])
    s = tomllib.loads(repro.scenario_toml(path))
    assert s["faults"] == [] and s["criteria"]["outcome"] == "success"


def test_out_names_the_scenario_and_friction_is_an_assumption(tmp_path):
    path, out = tmp_path / "run.mcap", tmp_path / "rail_jam.toml"
    synth.write_run(path, duration_s=2.0)
    assert repro.main([str(path), "-o", str(out), "--rail-friction", "0.4"]) == 0
    s = tomllib.loads(out.read_text())
    assert s["name"] == "rail_jam" and s["randomize"] == {"rail_friction": [0.4, 0.4]}


def test_criteria_are_the_nominal_requirements(scenario):
    _, s, _ = scenario
    with open(repro.NOMINAL, "rb") as f:
        nominal = tomllib.load(f)["criteria"]
    assert {k: v for k, v in s["criteria"].items() if k.startswith("max_")} == {
        k: v for k, v in nominal.items() if k.startswith("max_")}
    assert "max_final_side_load_n" in s["criteria"] and "max_seated_pull_n" in s["criteria"]
