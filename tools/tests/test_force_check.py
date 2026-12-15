import force_check
import synth


def test_sensed_and_true_force_are_read_and_plotted(tmp_path):
    path = tmp_path / "run.mcap"
    synth.write_run(path)
    d = force_check.load(path)
    assert len(d["t"]) == len(d["axial"]) == len(d["sensed"]) == len(d["state"])
    assert "Done" in d["state"] and d["axial"].max() > 80.0
    out = tmp_path / "plot.png"
    assert force_check.main([str(path), str(path), "--labels", "a", "b", "--window", "3", "6", "-o", str(out)]) == 0
    assert out.stat().st_size > 10_000
