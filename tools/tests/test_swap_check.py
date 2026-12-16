import copy
import json

import pytest

import swap_check

REASON = {"reason": "r"}
CHECKS = {
    "steps_in_order": REASON, "charged_battery_latched": REASON, "deterministic": REASON,
    "depleted_in_rack": {"limit": 3.0, "unit": "mm", **REASON},
    "peak_button_force_n": {"limit": 30.0, "unit": "N", **REASON},
    "peak_drone_contact_n": {"limit": 120.0, "unit": "N", **REASON},
    "arm_contacts": {"limit": 0, "unit": "contacts", **REASON},
    "drone_drops": {"limit": 0, "unit": "drops", **REASON},
    "release_gap_mm": {"limit": 5.0, "unit": "mm", **REASON},
    "lift_m": {"limit": 0.5, "unit": "m", **REASON},
    "max_tracking_error_mm": {"limit": 10.0, "unit": "mm", **REASON},
    "max_following_error_mrad": {"limit": 10.0, "unit": "mrad", **REASON},
}


def summary(**metrics):
    steps = [{"name": n, "start_s": 10.0 * i, "end_s": 10.0 * i + 9.0, "timeout_s": 20.0}
             for i, n in enumerate(swap_check.STEPS)]
    m = {"peak_button_force_n": 24.5, "peak_drone_contact_n": 54.7, "arm_contacts": 0, "drone_drops": 0,
         "max_tracking_error_mm": 0.54, "max_following_error_mrad": 2.5, "release_gap_mm": 0.46, "lift_m": 1.0, "battery_in_drone": "battery_2",
         "battery_in_drone_latched": True, "depleted_slot_error_mm": 0.29, "depleted_in_rack": True}
    m.update(metrics)
    return {"seed": 1, "outcome": "done", "stop_reason": "", "steps": steps, "metrics": m, "hash": "abc123"}


def failed(rows):
    return [r["name"] for r in rows if not r["ok"]]


def test_a_good_pair_of_runs_passes_every_check():
    rows = swap_check.check([summary(), summary()], CHECKS)
    assert failed(rows) == []
    assert {r["name"] for r in rows} == set(CHECKS)


def test_one_run_cannot_show_determinism_and_different_hashes_fail():
    assert failed(swap_check.check([summary()], CHECKS)) == ["deterministic"]
    other = summary()
    other["hash"] = "def456"
    assert failed(swap_check.check([summary(), other], CHECKS)) == ["deterministic"]


@pytest.mark.parametrize("name, value", [
    ("peak_button_force_n", 30.1), ("peak_drone_contact_n", 121.0), ("arm_contacts", 1), ("drone_drops", 1),
    ("max_tracking_error_mm", 10.5), ("release_gap_mm", 6.0), ("release_gap_mm", None), ("lift_m", 0.4),
    ("depleted_slot_error_mm", 3.5),
])
def test_each_limit_fails_on_its_own(name, value):
    rows = swap_check.evaluate(summary(**{name: value}), CHECKS)
    expected = "depleted_in_rack" if name == "depleted_slot_error_mm" else name
    assert failed(rows) == [expected]


def test_the_wrong_or_unlatched_battery_fails():
    assert failed(swap_check.evaluate(summary(battery_in_drone="battery_1"), CHECKS)) == ["charged_battery_latched"]
    rows = swap_check.evaluate(summary(battery_in_drone_latched=False), CHECKS)
    assert failed(rows) == ["charged_battery_latched"]


def test_a_stopped_or_slow_run_fails_the_steps():
    stopped = summary()
    stopped.update(outcome="safe_stop", stop_reason="battery 1 latch did not release")
    rows = swap_check.evaluate(stopped, CHECKS)
    assert rows[0]["name"] == "steps_in_order" and not rows[0]["ok"]
    assert "latch did not release" in rows[0]["value"]
    slow = summary()
    slow["steps"][3]["end_s"] = slow["steps"][3]["start_s"] + 25.0
    assert failed(swap_check.evaluate(slow, CHECKS)) == ["steps_in_order"]


def test_a_later_run_failing_marks_the_check_failed():
    bad = copy.deepcopy(summary(arm_contacts=2))
    assert "arm_contacts" in failed(swap_check.check([summary(), bad], CHECKS))


def test_command_line_exit_status_and_json(tmp_path, capsys):
    checks = tmp_path / "checks.toml"
    checks.write_text("\n".join(
        f"[{k}]\n" + "".join(f"{f} = {json.dumps(v)}\n" for f, v in spec.items()) for k, spec in CHECKS.items()))
    good = [tmp_path / "a.json", tmp_path / "b.json"]
    for p in good:
        p.write_text(json.dumps(summary()))
    out = tmp_path / "rows.json"
    assert swap_check.main([*map(str, good), "--checks", str(checks), "--json", str(out)]) == 0
    assert "all checks pass" in capsys.readouterr().out
    assert len(json.loads(out.read_text())) == len(CHECKS)
    bad = tmp_path / "c.json"
    bad.write_text(json.dumps(summary(lift_m=0.1)))
    assert swap_check.main([str(good[0]), str(bad), "--checks", str(checks)]) == 1
