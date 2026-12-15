import pytest

import detection
import runlog
import synth

FAULT = {"kind": "torque_limit", "start_s": 3.0, "duration_s": 1.0, "joint": 1, "limit_nm": 60.0}


def write(out, scenario, seed, abort_at_s, faults=(FAULT,)):
    folder = out / scenario / str(seed)
    folder.mkdir(parents=True)
    synth.write_run(folder / "run.mcap", faults=faults, abort_at_s=abort_at_s, abort_fault="torque_limit")


def test_detection_runs_from_the_fault_start_to_the_first_safe_stop(tmp_path):
    write(tmp_path, "fault_torque_limit", 1, abort_at_s=3.05)
    records = runlog.read(tmp_path / "fault_torque_limit" / "1" / "run.mcap")
    assert detection.detection_s(records) == pytest.approx(0.05, abs=0.0021)


def test_runs_without_a_fault_or_a_stop_are_left_out(tmp_path, capsys):
    write(tmp_path, "nominal", 1, abort_at_s=None, faults=())
    write(tmp_path, "fault_torque_limit", 1, abort_at_s=3.05)
    write(tmp_path, "fault_torque_limit", 2, abort_at_s=3.1)
    write(tmp_path, "fault_torque_limit", 3, abort_at_s=None)
    times = detection.collect(tmp_path)
    assert list(times) == ["fault_torque_limit"] and len(times["fault_torque_limit"]) == 2
    assert detection.main([str(tmp_path)]) == 0
    assert "fault_torque_limit: 2 runs, detection ms median 75" in capsys.readouterr().out
