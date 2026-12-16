import json
import tomllib
from pathlib import Path

import swap_check
import swap_sweep

FAKE = Path(__file__).resolve().with_name("fake_swap.py")
CHECKS = tomllib.loads(swap_check.CHECKS.read_text(encoding="utf-8"))


def test_seeds_parse_ranges_and_lists():
    assert swap_sweep.parse_seeds("1-3,7") == [1, 2, 3, 7]
    assert swap_sweep.parse_seeds("5") == [5]


def test_a_sweep_reports_pass_rate_margins_steps_and_failing_seeds(tmp_path):
    code = swap_sweep.main(["--seeds", "1-4", "--jobs", "2", "--binary", str(FAKE), "--out", str(tmp_path),
                            "--arms", "--markdown", str(tmp_path / "sweep.md")])
    assert code == 1
    r = json.loads((tmp_path / "sweep.json").read_text())
    assert (r["runs"], r["passed"]) == (4, 3)
    assert r["outcomes"] == {"done": 3, "safe_stop": 1}
    assert [f["seed"] for f in r["failing"]] == [3]
    assert "arm B tracking error" in r["failing"][0]["stop_reason"]
    assert any(x.startswith("steps_in_order") for x in r["failing"][0]["failed"])
    contact = r["limited"]["peak_drone_contact_n"]
    assert (contact["max"], contact["limit"], contact["margin"]) == (54.0, 120.0, 66.0)
    assert r["limited"]["lift_m"]["side"] == "min" and r["limited"]["lift_m"]["min"] == 0.0
    assert r["steps"]["pick_drone"]["median"] == 2.0 and r["steps"]["move_to_pad"]["unfinished"] == 0
    assert r["other"]["peak_grip_n[0]"]["max"] == 100.0
    # Logs of passing runs are dropped, a failing run keeps its MCAP; each run's arms.json is combined.
    assert not (tmp_path / "1" / "run.mcap").exists() and (tmp_path / "3" / "run.mcap").exists()
    assert not (tmp_path / "1" / "run.jsonl").exists() and (tmp_path / "1" / "arms.json").exists()
    assert r["arms"]["runs"] == 4 and r["arms"]["tightest"]["A"]["torque_pct"]["value"] > 0
    md = (tmp_path / "sweep.md").read_text()
    assert "3 of 4 runs pass" in md and "| 3 | safe_stop |" in md


def test_settings_reach_every_run_and_analyse_only_rereads(tmp_path):
    swap_sweep.main(["--seeds", "1-2", "--jobs", "2", "--binary", str(FAKE), "--out", str(tmp_path), "--",
                     "--set", "speed_scale=1.6"])
    r = json.loads((tmp_path / "sweep.json").read_text())
    assert r["swap_args"] == ["--set", "speed_scale=1.6"]
    assert r["passed"] == 0 and r["limited"]["peak_button_force_n"]["margin"] < 0
    assert swap_sweep.main(["--analyse", str(tmp_path), "--json", str(tmp_path / "again.json")]) == 1
    assert json.loads((tmp_path / "again.json").read_text())["runs"] == 2


def test_a_run_without_summary_is_an_error_not_a_crash(tmp_path):
    bad = tmp_path / "bad.py"
    bad.write_text("import sys; print('boom'); sys.exit(2)\n")
    s = swap_sweep.run_one(swap_sweep.command(bad), 1, tmp_path / "1")
    assert s["exit"] == 2 and "boom" in s["error"]
    r = swap_sweep.analyse([s], CHECKS)
    assert r["passed"] == 0 and r["outcomes"] == {"error": 1}
