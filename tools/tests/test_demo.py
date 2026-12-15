import json
import sys

import pytest

import demo
import run
from test_run import FAKE, SCENARIO


@pytest.fixture
def scenario(tmp_path, monkeypatch):
    monkeypatch.setattr(run, "binary", lambda bin_dir, name: [sys.executable, str(FAKE), name])
    monkeypatch.setattr(demo, "build", lambda: None)
    path = tmp_path / "nominal.toml"
    path.write_text(SCENARIO)
    return path


def test_demo_runs_twice_writes_the_report_and_prints_the_table(scenario, tmp_path, capsys):
    out = tmp_path / "demo"
    assert demo.main(["--scenarios", str(scenario), "--out", str(out), "--no-browser"]) == 0
    rows = json.loads((out / "summary.json").read_text())
    assert [(r["scenario"], r["hash_match"], r["result"]) for r in rows] == [("nominal", "yes", "pass")]
    assert (out / "report.html").exists() and (out / "nominal" / "10" / "report.html").exists()
    printed = capsys.readouterr().out
    assert "hash match" in printed and "\nnominal " in printed and str(out / "report.html") in printed


def test_offline_shows_the_precomputed_results_without_building_or_running(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(demo, "RESULTS", tmp_path)
    monkeypatch.setattr(demo, "build", lambda: pytest.fail("built"))
    monkeypatch.setattr(run, "main", lambda argv: pytest.fail("ran"))
    opened = []
    monkeypatch.setattr(demo.webbrowser, "open", opened.append)
    rows = [{"scenario": "nominal", "outcome": "success", "peak_push_n": 90.0, "result": "pass"}]
    (tmp_path / "summary.json").write_text(json.dumps(rows))
    assert demo.main(["--offline"]) == 0
    assert opened == [(tmp_path / "report.html").as_uri()] and "90.0" in capsys.readouterr().out


def test_a_missing_scenario_stops_before_anything_runs(tmp_path):
    with pytest.raises(SystemExit, match="scenario not found"):
        demo.run_scenarios([tmp_path / "nope.toml"], tmp_path / "out")


def test_text_table_shows_a_dash_for_missing_values():
    header, line = demo.text_table([{"scenario": "jam", "outcome": "failure", "peak_push_n": 1.25}]).splitlines()
    assert header.startswith("scenario") and line.split() == ["jam", "failure", "1.2", *["-"] * 8]
