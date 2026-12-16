import json
import socket
import sys
from pathlib import Path

import pytest

import run

FAKE = Path(__file__).with_name("fake_bins.py")
PORTS = ["--first-port", "8350", "--last-port", "8379"]
SCENARIO = """name = "nominal"
seed = 10
duration_s = 5.5
[[faults]]
kind = "ft_bias"
start_s = 9.0
[criteria]
outcome = "success"
max_push_n = 136.0
max_final_position_error_mm = 0.5
"""


@pytest.fixture
def scenario(tmp_path, monkeypatch):
    monkeypatch.setattr(run, "binary", lambda bin_dir, name: [sys.executable, str(FAKE), name])
    path = tmp_path / "nominal.toml"
    path.write_text(SCENARIO)
    return path


def summary(out, seed):
    return json.loads((out / "nominal" / str(seed) / "summary.json").read_text())


def test_one_run_writes_mcap_and_summary(scenario, tmp_path):
    out = tmp_path / "out"
    assert run.main([str(scenario), "--out", str(out)]) == 0
    s = summary(out, 10)
    assert (out / "nominal" / "10" / "run.mcap").exists()
    assert 8300 <= s["port"] <= 8399 and s["seed"] == 10 and s["faults"] == ["ft_bias"]
    assert s["outcome"] == "success" and s["passed"] and s["metrics"]["peak_push_n"] > 0
    assert s["sim_time_s"] == pytest.approx(5.5) and s["real_time_factor"] == pytest.approx(5.5 / s["wall_time_s"])


def test_twice_compares_hashes(scenario, tmp_path):
    out, md = tmp_path / "out", tmp_path / "summary.md"
    assert run.main([str(scenario), "--twice", "--out", str(out), "--markdown", str(md)]) == 0
    s = summary(out, 10)
    assert s["deterministic"] and s["hash"] == s["hash_repeat"]
    assert "| nominal | 10 | success | pass |" in md.read_text()


def test_twice_fails_on_a_hash_mismatch(scenario, tmp_path, monkeypatch):
    monkeypatch.setenv("FAKE_SIM_DRIFT", "1")
    assert run.main([str(scenario), "--twice", "--out", str(tmp_path / "out")]) == 1
    assert not summary(tmp_path / "out", 10)["deterministic"]


def test_paced_run_reports_the_sims_timing(scenario, tmp_path):
    out, md = tmp_path / "out", tmp_path / "summary.md"
    assert run.main([str(scenario), "--pace", "1", "--out", str(out), "--markdown", str(md), *PORTS]) == 0
    s = summary(out, 10)
    assert s["realtime"]["pace"] == 1.0 and s["realtime"]["deadline_misses"] == 1
    assert s["realtime"]["response_us"] == {"p50": 100.0, "p99": 900.0, "max": 2500.0}
    assert (out / "nominal" / "10" / "run.timing.csv").exists()
    assert "| nominal | 10 | 1.0 | 2750 | 1 | 100 / 900 / 2500 |" in md.read_text()


def test_unpaced_run_has_no_timing(scenario, tmp_path):
    assert run.main([str(scenario), "--out", str(tmp_path / "out"), *PORTS]) == 0
    assert "realtime" not in summary(tmp_path / "out", 10)


def test_seed_sweep_in_parallel(scenario, tmp_path):
    out = tmp_path / "out"
    assert run.main([str(scenario), "--seeds", "3", "--jobs", "2", "--out", str(out)]) == 0
    assert [summary(out, seed)["seed"] for seed in (10, 11, 12)] == [10, 11, 12]


def test_port_pool_skips_busy_ports():
    pool = run.PortPool()
    pool.ports = [8399, 8398, 8397]
    with socket.create_server(("127.0.0.1", 8399)):
        a, b = pool.acquire(), pool.acquire()
    assert (a, b) == (8398, 8397)
    pool.release(a)
    assert (pool.acquire(), pool.acquire()) == (8399, 8398)


def test_port_pool_starts_at_the_first_port_inside_the_range():
    assert run.PortPool(8350).ports[0] == 8350 and run.PortPool(8000).ports[0] == 8300
