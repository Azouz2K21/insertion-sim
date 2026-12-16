import json

import xplat

METRICS = {"peak_push_n": 36.9, "insertion_time_s": 4.342, "final_position_error_mm": 0.18,
           "misalignment_deg": 0.004, "tracking_rms_mm": 0.16, "tracking_max_mm": 0.45}


def write(out, scenario="nominal", seed=1, hash_="aa", outcome="success", final_state="Done", fault="", fidelity=None,
          **metrics):
    folder = out / scenario / str(seed)
    folder.mkdir(parents=True)
    summary = {"scenario": scenario, "seed": seed, "hash": hash_, "hash_repeat": hash_, "outcome": outcome,
               "final_state": final_state, "fault": fault, "metrics": {**METRICS, **metrics}}
    if fidelity:
        summary["fidelity"] = fidelity
    (folder / "summary.json").write_text(json.dumps(summary))


def test_small_differences_pass_and_the_largest_is_reported(tmp_path):
    write(tmp_path / "a")
    write(tmp_path / "a", "jam", 2, peak_push_n=80.0)
    write(tmp_path / "b", hash_="bb", peak_push_n=36.9 + 1e-8)
    write(tmp_path / "b", "jam", 2, peak_push_n=80.0 + 2e-8)
    result = xplat.compare(xplat.load(tmp_path / "a"), xplat.load(tmp_path / "b"))
    assert result["passed"]
    assert not result["runs"][("nominal", 1)]["hash_equal"] and result["runs"][("jam", 2)]["hash_equal"]
    difference, run = result["largest"]["peak_push_n"]
    assert abs(difference - 2e-8) < 1e-12 and run == "jam/2"
    assert xplat.main([str(tmp_path / "a"), str(tmp_path / "b")]) == 0


def test_a_metric_over_its_tolerance_fails(tmp_path):
    write(tmp_path / "a")
    write(tmp_path / "b", final_position_error_mm=0.18 + 2 * xplat.TOLERANCES["final_position_error_mm"])
    result = xplat.compare(xplat.load(tmp_path / "a"), xplat.load(tmp_path / "b"))
    assert not result["passed"]
    assert "final_position_error_mm" in result["runs"][("nominal", 1)]["problems"][0]
    assert xplat.main([str(tmp_path / "a"), str(tmp_path / "b")]) == 1


def test_outcome_final_state_and_fault_must_be_equal(tmp_path):
    write(tmp_path / "a", outcome="safe_abort", final_state="SafeStop", fault="ft_bias")
    write(tmp_path / "b", outcome="safe_abort", final_state="SafeStop", fault="latency_spike")
    write(tmp_path / "a", "jam", 1, outcome="safe_abort", final_state="SafeStop")
    write(tmp_path / "b", "jam", 1, outcome="failure", final_state="Retract")
    runs = xplat.compare(xplat.load(tmp_path / "a"), xplat.load(tmp_path / "b"))["runs"]
    assert runs[("nominal", 1)]["problems"] == ["fault: ft_bias vs latency_spike"]
    assert len(runs[("jam", 1)]["problems"]) == 2


def test_a_missing_metric_or_run_fails(tmp_path):
    write(tmp_path / "a")
    write(tmp_path / "a", "jam", 1)
    write(tmp_path / "b", insertion_time_s=None)
    result = xplat.compare(xplat.load(tmp_path / "a"), xplat.load(tmp_path / "b"))
    assert result["runs"][("nominal", 1)]["problems"] == ["insertion_time_s: 4.342 vs None"]
    assert result["runs"][("jam", 1)]["problems"] == ["missing on one side"]
    assert not result["passed"]


def test_markdown_table_and_empty_trees(tmp_path):
    write(tmp_path / "a")
    write(tmp_path / "b", hash_="bb")
    md = tmp_path / "summary.md"
    assert xplat.main([str(tmp_path / "a"), str(tmp_path / "b"), "--markdown", str(md)]) == 0
    text = md.read_text()
    assert "| nominal | 1 | differs | pass |" in text and "Verdict: PASS" in text
    assert xplat.main([str(tmp_path / "x"), str(tmp_path / "y")]) == 1


def test_high_fidelity_runs_use_their_own_tolerances(tmp_path):
    push = 36.9 + 0.5 * xplat.HIGH_TOLERANCES["peak_push_n"]
    write(tmp_path / "a", fidelity="high")
    write(tmp_path / "b", fidelity="high", peak_push_n=push)
    assert xplat.compare(xplat.load(tmp_path / "a"), xplat.load(tmp_path / "b"))["passed"]
    write(tmp_path / "c")
    write(tmp_path / "d", peak_push_n=push)
    assert not xplat.compare(xplat.load(tmp_path / "c"), xplat.load(tmp_path / "d"))["passed"]


def test_a_safe_stops_back_out_distance_gets_a_relative_tolerance_at_high_fidelity(tmp_path):
    write(tmp_path / "a", fidelity="high", final_position_error_mm=203.354)
    write(tmp_path / "b", fidelity="high", final_position_error_mm=203.396)
    assert xplat.compare(xplat.load(tmp_path / "a"), xplat.load(tmp_path / "b"))["passed"]
    write(tmp_path / "c", fidelity="high", final_position_error_mm=0.30)
    write(tmp_path / "d", fidelity="high", final_position_error_mm=0.34)
    assert not xplat.compare(xplat.load(tmp_path / "c"), xplat.load(tmp_path / "d"))["passed"]
