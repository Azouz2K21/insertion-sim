import json
from pathlib import Path

import pytest

import swap_sensitivity
import swap_sweep

FAKE = Path(__file__).resolve().with_name("fake_swap.py")


def test_ranges_come_from_the_binarys_hello():
    spec = swap_sensitivity.specs(swap_sweep.command(FAKE))
    assert spec["speed_scale"]["min"] == 0.25 and spec["press_depth_mm"]["value"] == 4.0
    assert swap_sensitivity.grid(spec["speed_scale"], 3) == [0.25, 1.0, 1.125, 2.0]


def test_breaks_pair_a_passing_value_with_a_failing_neighbour():
    ok = {"ok": True, "failed": []}
    bad = {"ok": False, "failed": ["peak_button_force_n"]}
    assert swap_sensitivity.breaks({1.0: [ok], 1.5: [ok, bad], 2.0: [bad]}) == [
        {"pass": 1.0, "fail": 1.5, "reasons": ["peak_button_force_n"]}]
    assert swap_sensitivity.breaks({0.5: [bad], 1.0: [ok]})[0]["pass"] == 1.0


def test_a_sweep_finds_where_a_setting_breaks(tmp_path):
    pytest.importorskip("matplotlib")
    png = tmp_path / "s.png"
    assert swap_sensitivity.main(["--binary", str(FAKE), "--params", "speed_scale,hover_m", "--values", "3",
                                  "--seeds", "1-2", "--jobs", "4", "--refine", "3", "--out", str(tmp_path),
                                  "--plot", str(png), "--markdown", str(tmp_path / "s.md")]) == 0
    t = json.loads((tmp_path / "sensitivity.json").read_text())
    assert set(t) == {"speed_scale", "hover_m"} and t["hover_m"]["breaks"] == []
    rows = t["speed_scale"]["values"]
    assert rows["1"]["passed"] == 2 and rows["2"]["passed"] == 0 and rows["2"]["failed"] == ["peak_button_force_n"]
    assert rows["1"]["torque_pct"] > rows["0.25"]["torque_pct"] and rows["1"]["cycle_s"] == 16.0
    # The fake breaks the 30 N button limit above speed 1.5; three bisection steps land within 0.11 of it.
    b = t["speed_scale"]["breaks"][0]
    assert b["pass"] <= 1.5 < b["fail"] and b["fail"] - b["pass"] < 0.11
    assert png.stat().st_size > 10000 and "Breaks between" in (tmp_path / "s.md").read_text()
    again = swap_sensitivity.main(["--analyse", str(tmp_path), "--json", str(tmp_path / "again.json")])
    assert again == 0 and json.loads((tmp_path / "again.json").read_text())["speed_scale"]["default"] == 1.0
