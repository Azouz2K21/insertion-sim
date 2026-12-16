import json
from pathlib import Path

import pytest

import swap_faults
import swap_sweep

FAKE = Path(__file__).resolve().with_name("fake_swap.py")


def test_the_reference_run_gives_step_times_and_fault_windows(tmp_path):
    ref = swap_faults.reference(swap_sweep.command(FAKE), 1, tmp_path)
    assert ref["steps"][0] == ["pick_drone", 0, 2] or ref["steps"][0] == ("pick_drone", 0, 2)
    assert ref["windows"]["latch_stuck"] == 5.0
    assert 11.5 < ref["windows"]["stuck_joint_b"] < 12.0 and 13.5 < ref["windows"]["grip_slip_a"] < 14.0
    assert ref["faults"] == ["grip_slip_a", "latch_stuck", "stuck_joint_b"]
    jobs = swap_faults.plan(ref, ["latch_stuck"], [0.5])
    assert jobs[0] == ("latch_stuck", "pick_drone", 0.5, 1.0) and len(jobs) == 8


def test_a_live_run_injects_near_its_target_and_times_the_stop():
    r = swap_faults.live_run(swap_sweep.command(FAKE), 1, "stuck_joint_b", 3.0, speed=10)
    assert r["result"] == "stop" and "arm B tracking error" in r["stop_reason"]
    assert 3.0 <= r["injected_s"] < 3.2 and abs(r["detect_s"] - 0.4) < 0.06 and r["stop_after_s"] >= r["detect_s"]
    late = swap_faults.live_run(swap_sweep.command(FAKE), 1, "latch_stuck", 9.0, speed=10)
    assert late["result"] == "done" and late["detect_s"] is None


def test_judging_against_the_window():
    ref = {"windows": {"latch_stuck": 5.0}}
    run = {"fault": "latch_stuck", "injected_s": 3.0, "result": "stop", "stop_reason": "battery 1 latch did not release"}
    assert swap_faults.judge(run, ref) == {"expected": "stop: latch did not release", "safe": True, "correct": True}
    other = swap_faults.judge({**run, "stop_reason": "other"}, ref)
    assert other["safe"] and not other["correct"]
    assert swap_faults.judge({**run, "injected_s": 6.0, "result": "done"}, ref)["correct"]
    assert not swap_faults.judge({**run, "injected_s": 6.0}, ref)["correct"]
    assert swap_faults.judge({**run, "injected_s": None}, ref)["expected"] == "not injected"


def test_a_campaign_tabulates_every_fault_and_step(tmp_path):
    pytest.importorskip("matplotlib")
    png = tmp_path / "f.png"
    code = swap_faults.main(["--binary", str(FAKE), "--seeds", "1", "--points", "0.5", "--faults",
                             "latch_stuck,grip_slip_a", "--jobs", "8", "--out", str(tmp_path), "--plot", str(png)])
    assert code == 0
    r = json.loads((tmp_path / "faults.json").read_text())
    assert r["runs"] == r["safe"] == r["correct"] == 16 and r["wrong"] == []
    assert r["table"]["latch_stuck"]["pick_drone"]["stop"] == 1
    assert r["table"]["latch_stuck"]["remove_battery"]["done"] == 1
    assert r["table"]["grip_slip_a"]["takeoff"]["expected"] == ["done"]
    assert png.stat().st_size > 10000
    assert swap_faults.main(["--analyse", str(tmp_path), "--markdown", str(tmp_path / "f.md")]) == 0
    assert "16 of 16 runs end safely" in (tmp_path / "f.md").read_text()
