import json

import pytest

import check
import report
import runlog
import synth
import test_sweep

CRITERIA = {"outcome": "success", "max_push_n": 136.0, "max_tracking_max_mm": 2.0}


def make_run(folder, **kwargs):
    folder.mkdir(parents=True)
    synth.write_run(folder / "run.mcap", duration_s=6.0, **kwargs)
    summary = {"scenario": "nominal", "seed": 1, "criteria": CRITERIA, "faults": [],
               **check.evaluate(runlog.read(folder / "run.mcap"), CRITERIA)}
    (folder / "summary.json").write_text(json.dumps(summary))


def test_run_page_has_the_four_plots(tmp_path):
    make_run(tmp_path / "run")
    page = report.run_page(tmp_path / "run")
    html = page.read_text()
    assert page.name == "report.html" and html.count('src="data:image/png;base64,') == 4
    assert "success" in html and "peak_push_n" in html and "136" in html


def test_series_from_the_log(tmp_path):
    make_run(tmp_path / "run")
    s = report.series(runlog.read(tmp_path / "run" / "run.mcap"))
    assert s["states"][0] == (0.0, "Approach") and s["states"][-1][1] == "Done"
    assert max(s["axial_force_n"]) == pytest.approx(90.0, abs=0.5)
    assert len(s["measured_qd"]) == len(s["command_qd"]) == 3000
    assert abs(s["measured_qd"][1500][0] - s["command_qd"][1500][0]) < 0.02


def test_sweep_page_links_failed_runs(tmp_path):
    test_sweep.write(tmp_path, "nominal", 1, 100.0)
    test_sweep.write(tmp_path, "nominal", 2, 100.0, outcome="failure")
    synth.write_run(tmp_path / "nominal" / "2" / "run.mcap", duration_s=6.0)
    html = report.sweep_page(tmp_path).read_text()
    assert "Coverage" in html and 'href="nominal/2/report.html"' in html
    assert (tmp_path / "nominal" / "2" / "report.html").exists()
    assert not (tmp_path / "nominal" / "1" / "report.html").exists()


def test_sweep_page_with_every_run_page(tmp_path):
    test_sweep.write(tmp_path, "nominal", 1, 100.0)
    synth.write_run(tmp_path / "nominal" / "1" / "run.mcap", duration_s=6.0)
    assert 'href="nominal/1/report.html"' in report.sweep_page(tmp_path, every_run=True).read_text()
