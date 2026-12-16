import pytest

import compare
import synth


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    path = tmp_path_factory.mktemp("compare") / "run.mcap"
    synth.write_run(path, push_n=80.0)
    return path


def test_numbers_from_the_bus_channels(run):
    n = compare.numbers(compare.signals(run))
    assert n["insert_s"] == pytest.approx(synth.INSERT_START_S, abs=0.005)
    assert n["done_s"] == pytest.approx(synth.DONE_S, abs=0.005)
    assert n["end_s"] == pytest.approx(8.0) and n["end_state"] == "Done"
    assert n["peak_push_n"] == pytest.approx(80.0, abs=2.5)
    assert n["peak_side_n"] < 3.0 and n["end_side_n"] < 1.5
    assert n["deepest_mm"] == pytest.approx(synth.SEAT_DEPTH_M * 1000, abs=1.0)  # a maximum over 0.2 mm tracker noise


def test_abort_names_the_fault(tmp_path):
    path = tmp_path / "run.mcap"
    synth.write_run(path, abort_at_s=4.2, abort_fault="force_limit")
    n = compare.numbers(compare.signals(path))
    assert n["end_state"] == "SafeStop (force_limit)" and n["done_s"] != n["done_s"]


def test_table_and_plot(run, tmp_path):
    out = tmp_path / "plot.png"
    assert compare.main(["--run", "log", str(run), "--run", "again", str(run), "--plot", str(out)]) == 0
    assert out.stat().st_size > 10000
    table = compare.table([("log", compare.numbers(compare.signals(run)))])
    assert table.splitlines()[2].startswith("| log | 3.00 | 5.00 | 8.00 | Done |")
