import json

import pytest

import sweep

CRITERIA = {"outcome": "success", "max_push_n": 136.0}


def write(out, scenario, seed, push, outcome="success", faults=(), **extra):
    folder = out / scenario / str(seed)
    folder.mkdir(parents=True)
    checks = {"outcome": outcome == "success", "max_push_n": push <= 136.0}
    summary = {"scenario": scenario, "seed": seed, "faults": list(faults), "criteria": CRITERIA,
               "outcome": outcome, "metrics": {"peak_push_n": push, "tracking_rms_mm": None}, "checks": checks,
               "passed": all(checks.values()), "sim_exit": 0, "robot_exit": 0, **extra}
    (folder / "summary.json").write_text(json.dumps(summary))


def test_push_limit_holds_for_every_run(tmp_path):
    for seed in range(20):
        write(tmp_path, "nominal", seed, 150.0 if seed == 7 else 100.0 + seed)
    result = sweep.analyse(sweep.load(tmp_path))
    nominal = result["scenarios"]["nominal"]
    assert not nominal["passed"] and nominal["failed_seeds"] == [7] and nominal["push_max_n"] == 150.0
    push = result["distributions"]["nominal"]["peak_push_n"]
    assert push["max"] == 150.0 and push["median"] == pytest.approx(110.5) and push["n"] == 20
    assert result["distributions"]["nominal"]["tracking_rms_mm"]["n"] == 0


def test_markdown_tables(tmp_path):
    for seed in range(3):
        write(tmp_path, "nominal", seed, 100.0)
    md = tmp_path / "sweep.md"
    assert sweep.main([str(tmp_path), "--markdown", str(md)]) == 0
    text = md.read_text()
    assert "| nominal | none | 3 | 3 | 0 | 0 | 0 | pass |" in text and "| nominal | 100.0 / 100.0 / 100.0 |" in text


def test_any_other_failed_check_fails_the_scenario(tmp_path):
    write(tmp_path, "nominal", 1, 100.0)
    write(tmp_path, "nominal", 2, 100.0, outcome="failure")
    write(tmp_path, "nominal", 3, 100.0, deterministic=False)
    nominal = sweep.analyse(sweep.load(tmp_path))["scenarios"]["nominal"]
    assert not nominal["passed"] and nominal["failed_seeds"] == [2, 3]


def test_coverage_matrix_counts_outcomes_per_fault(tmp_path):
    write(tmp_path, "nominal", 1, 100.0)
    write(tmp_path, "dropout", 1, 50.0, outcome="safe_abort", faults=["encoder_dropout"])
    write(tmp_path, "dropout", 2, 50.0, outcome="failure", faults=["encoder_dropout"])
    rows = sweep.analyse(sweep.load(tmp_path))["coverage"]
    assert {"scenario": "dropout", "faults": "encoder_dropout", "success": 0, "safe_abort": 1, "failure": 1,
            "error": 0} in rows
    assert sweep.main([str(tmp_path)]) == 1
    assert (tmp_path / "sweep.json").exists()


def test_an_empty_sweep_fails(tmp_path):
    assert sweep.main([str(tmp_path)]) == 1
