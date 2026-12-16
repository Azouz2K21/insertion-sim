import json

import pytest

import live_mock
import swap

HELLO = {"type": "hello", "model": live_mock.MODEL, "steps": ["grip", "lift"],
         "checks": {"push_n": {"limit": 10.0, "unit": "N"}, "in_order": {"limit": None, "unit": ""}}}


def write_log(path, states):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [HELLO] + [dict(type="state", **s) for s in states]
    path.write_text("".join(json.dumps(m) + "\n" for m in lines), encoding="utf-8")


def test_the_mock_runs_twice_the_same_passes_and_is_saved(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(swap, "RESULTS", tmp_path / "results")
    assert swap.main(["--mock", "--no-render", "--no-open", "--out", str(tmp_path / "out"), "--save"]) == 0
    res = json.loads((tmp_path / "out" / "1" / "result.json").read_text())
    assert res["deterministic"] and res["passed"] and res["outcome"] == "done"
    assert [s["name"] for s in res["steps"]] == [name for name, _ in live_mock.STEPS]
    assert all(c["failed_at_s"] is None for c in res["checks"])
    capsys.readouterr()
    for name in ("result.json", "summary.json"):
        assert (tmp_path / "results" / name).exists()
    assert swap.main(["--offline", "--no-open"]) == 0
    out = capsys.readouterr().out
    assert "same" in out and "press_latch" in out and out.rstrip().endswith("PASS")


def test_steps_come_from_the_states_when_the_summary_has_none(tmp_path):
    states = [{"t": 0.0, "step_index": 0, "checks": {}}, {"t": 1.5, "step_index": 1, "checks": {}},
              {"t": 4.0, "step_index": 2, "checks": {}}]
    steps = swap.steps_of({}, HELLO, states)
    assert [(s["name"], s["start_s"], s["end_s"]) for s in steps] == [("grip", 0.0, 1.5), ("lift", 1.5, 4.0)]
    summary = {"steps": [{"name": "grip", "start_s": 0.0, "end_s": 2.0, "timeout_s": 9.0}]}
    assert swap.steps_of(summary, HELLO, states) == summary["steps"]


def test_a_failed_check_or_another_hash_fails_the_run(tmp_path):
    folder = tmp_path / "1"
    states = [{"t": 0.0, "step_index": 0, "checks": {"push_n": {"value": 4.0, "ok": True}, "in_order": {"value": True, "ok": True}}},
              {"t": 0.5, "step_index": 1, "checks": {"push_n": {"value": 12.0, "ok": False}, "in_order": {"value": True, "ok": True}}},
              {"t": 1.0, "step_index": 2, "checks": {"push_n": {"value": 3.0, "ok": True}, "in_order": {"value": True, "ok": True}}}]
    write_log(folder / "run.jsonl", states)
    write_log(folder / "repeat" / "run.jsonl", states)
    res = swap.result(1, folder, {"exit": 0, "outcome": "done"}, {"exit": 0}, True)
    assert res["deterministic"] and not res["passed"]
    push = next(c for c in res["checks"] if c["name"] == "push_n")
    assert (push["peak"], push["last"], push["failed_at_s"]) == (12.0, 3.0, 0.5)
    text = swap.table(res)
    assert "FAILED at 0.50 s" in text and text.endswith("FAIL")
    res = swap.result(1, folder, {"exit": 0, "outcome": "done", "hash": "aa"}, {"exit": 0, "hash": "bb"}, True)
    assert not res["deterministic"] and "MISMATCH" in swap.table(res)
    write_log(folder / "repeat" / "run.jsonl", states[:2])
    assert not swap.result(1, folder, {"exit": 0, "outcome": "done"}, {"exit": 0}, True)["deterministic"]


def test_offline_without_saved_results_says_how_to_make_them(tmp_path, monkeypatch):
    monkeypatch.setattr(swap, "RESULTS", tmp_path)
    with pytest.raises(SystemExit, match="--save"):
        swap.main(["--offline", "--no-open"])
