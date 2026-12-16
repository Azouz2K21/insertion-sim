import json

import pytest

import check
import runlog
import synth

CRITERIA = {"outcome": "success", "expected_fault": "", "max_push_n": 136.0, "max_insert_time_s": 7.5,
            "max_final_position_error_mm": 0.5, "max_misalignment_deg": 1.0, "max_tracking_rms_mm": 1.0,
            "max_tracking_max_mm": 2.0, "max_seated_pull_n": 15.0, "max_final_side_load_n": 40.0}
ABORT = {**CRITERIA, "outcome": "safe_abort", "expected_fault": "encoder_dropout"}


def run(tmp_path, criteria=CRITERIA, **kwargs):
    path = tmp_path / "run.mcap"
    synth.write_run(path, **kwargs)
    return check.evaluate(runlog.read(path), criteria)


def test_nominal_metrics_and_pass(tmp_path):
    result = run(tmp_path)
    m = result["metrics"]
    assert result["outcome"] == "success" and result["passed"]
    assert m["peak_push_n"] == pytest.approx(90.0, abs=0.5)
    assert m["insertion_time_s"] == pytest.approx(1.5, abs=0.03)
    assert m["final_position_error_mm"] == pytest.approx(0.2, abs=1e-6)
    assert m["misalignment_deg"] == pytest.approx(0.3, abs=1e-6)
    assert m["tracking_rms_mm"] == pytest.approx(0.3 / 2**0.5, abs=0.01)
    assert m["tracking_max_mm"] == pytest.approx(0.3, abs=0.001)
    assert all(result["checks"].values())


def test_each_limit_fails_its_check(tmp_path):
    result = run(tmp_path, push_n=150.0, final_offset_mm=0.8, tilt_deg=1.5, tracking_mm=2.5)
    assert result["outcome"] == "success" and not result["passed"]
    failed = {k for k, ok in result["checks"].items() if not ok}
    assert failed == {"max_push_n", "max_final_position_error_mm", "max_misalignment_deg", "max_tracking_rms_mm",
                      "max_tracking_max_mm"}


def test_payload_left_pressed_into_the_rails_fails(tmp_path):
    def pressed(seq, truth):
        truth.lateral_force_n = 60.0 if seq * synth.PERIOD_S > 7.8 else 150.0

    result = run(tmp_path, edit=pressed)
    assert result["metrics"]["final_side_load_n"] == pytest.approx(60.0)
    assert result["outcome"] == "success" and not result["passed"]
    assert {k for k, ok in result["checks"].items() if not ok} == {"max_final_side_load_n"}


def test_safe_abort_with_the_expected_fault(tmp_path):
    result = run(tmp_path, ABORT, abort_at_s=3.5, abort_fault="encoder_dropout")
    assert result["outcome"] == "safe_abort" and result["passed"]
    assert result["final_state"] == "SafeStop" and result["fault"] == "encoder_dropout"
    assert result["metrics"]["insertion_time_s"] is None


def test_safe_abort_needs_the_named_fault_and_rest(tmp_path):
    assert run(tmp_path, ABORT, abort_at_s=3.5, abort_fault="ft_bias")["outcome"] == "failure"
    assert run(tmp_path, ABORT, abort_at_s=3.5, abort_fault="encoder_dropout", final_qd=0.1)["outcome"] == "failure"


def test_riding_the_socket_counts_as_rest(tmp_path):
    # Stopped 15 mm in, joints moving: at rest only while the tip moves with the socket.
    assert run(tmp_path, ABORT, abort_at_s=4.5, abort_fault="encoder_dropout", final_qd=0.1)["outcome"] == "safe_abort"

    def slide_out(seq, truth):
        truth.tool_pose[2] += 0.005 * seq * 0.002  # 5 mm/s along the socket axis: still backing out
    result = run(tmp_path, ABORT, abort_at_s=4.5, abort_fault="encoder_dropout", final_qd=0.1, edit=slide_out)
    assert result["outcome"] == "failure"


def test_unexpected_abort_fails_a_success_scenario(tmp_path):
    result = run(tmp_path, abort_at_s=3.5, abort_fault="ft_bias")
    assert result["outcome"] == "safe_abort" and not result["checks"]["outcome"] and not result["passed"]


def test_not_seated_is_a_failure(tmp_path):
    def shallow(seq, truth):
        truth.insertion_depth_m = min(truth.insertion_depth_m, 0.010)

    result = run(tmp_path, edit=shallow)
    assert result["outcome"] == "failure" and result["metrics"]["insertion_time_s"] is None


def test_cli_writes_json_and_exit_code(tmp_path):
    mcap, toml, out = tmp_path / "run.mcap", tmp_path / "s.toml", tmp_path / "result.json"
    synth.write_run(mcap, push_n=150.0)
    toml.write_text('name = "s"\n[criteria]\noutcome = "success"\nmax_push_n = 136.0\n')
    assert check.main([str(mcap), str(toml), "--out", str(out)]) == 1
    assert json.loads(out.read_text())["checks"] == {"outcome": True, "max_push_n": False}


def test_pulling_the_seated_plug_fails(tmp_path):
    def pull(seq, truth):
        if seq * synth.PERIOD_S > 6.0:  # seated from 4.5 s
            truth.axial_force_n = -20.0

    result = run(tmp_path, edit=pull)
    assert result["metrics"]["seated_pull_n"] == pytest.approx(20.0)
    assert result["outcome"] == "success" and not result["checks"]["max_seated_pull_n"] and not result["passed"]
