import pytest

pytest.importorskip("mujoco")
pytest.importorskip("imageio")

import make_results  # noqa: E402
import replay  # noqa: E402
import test_demo  # noqa: E402

scenario = test_demo.scenario


def fake_render(folder):
    (folder / "replay.gif").write_bytes(b"GIF89a")
    return folder / "replay.gif"


def test_results_have_reports_replays_and_only_the_first_run_file(scenario, tmp_path, monkeypatch):
    monkeypatch.setattr(replay, "render", fake_render)
    out = tmp_path / "results"
    assert make_results.main(["--scenarios", str(scenario), "--out", str(out)]) == 0
    run_dir = out / "nominal" / "10"
    assert (run_dir / "run.mcap").exists() and not (run_dir / "run2.mcap").exists()
    assert 'src="replay.gif"' in (run_dir / "report.html").read_text()
    assert (out / "report.html").exists() and (out / "summary.json").exists()


def test_prune_drops_run_files_over_the_size_limit(tmp_path, monkeypatch):
    folder = tmp_path / "nominal" / "1"
    folder.mkdir(parents=True)
    (folder / "run.mcap").write_bytes(b"x" * 100)
    monkeypatch.setattr(make_results, "MAX_MCAP_BYTES", 50)
    assert make_results.prune(tmp_path) == [folder / "run.mcap"]
