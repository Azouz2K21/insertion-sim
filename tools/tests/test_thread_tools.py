import argparse
import math

import numpy as np
import pytest
from mcap_protobuf.writer import Writer

import correlate
import runlog
import thread_check
import thread_report
import thread_run
from runlog import tpb

PERIOD_NS = 2_000_000
CRITERIA = {"outcome": "success", "expected_fault": "", "min_threads_placed": 1, "max_depth_error_um": 40.0,
            "max_lateral_error_um": 15.0, "min_vessel_clearance_um": 20.0, "max_peak_force_mn": 6.0,
            "max_tracking_rms_um": 10.0}

# (state, start s); the run ends at 2.0 s
NOMINAL = [("Acquire", 0.0), ("Move", 0.5), ("Track", 0.8), ("Insert", 1.0), ("Release", 1.2), ("Retract", 1.3),
           ("Verify", 1.4), ("Done", 1.5)]


def state_at(t, plan):
    return [s for s, start in plan if start <= t][-1]


def write_run(path, plan=NOMINAL, anchor=(1.0, 2.0, 505.0), fault=None, track_error_um=3.0, out_s=1.4):
    """One target at (0, 0) 500 um deep, a vessel 400 um away, one insertion; fault = (kind, start_s, named_s)."""
    with open(path, "wb") as f:
        w = Writer(f)
        w.write_message("/thread/run", tpb.RunInfo(
            scenario="synthetic", seed=1, threads=1,
            targets=[tpb.Target(id=0, u_px=0.0, v_px=0.0, depth_um=500.0)],
            vessels=[tpb.Vessel(u_px=[400.0, 400.0], v_px=[-800.0, 800.0], radius_px=20.0)]), log_time=0)
        if fault:
            w.write_message("/thread/events", tpb.Event(sim_time_ns=int(fault[1] * 1e9), kind="fault_start",
                                                       name=fault[0]), log_time=int(fault[1] * 1e9))
        for k in range(1000):
            ns = k * PERIOD_NS
            t = ns / 1e9
            state = state_at(t, plan)
            named = fault[0] if fault and t >= fault[2] else ""
            inside = 1.0 <= t < out_s
            w.write_message("/thread/bus/command", tpb.Command(seq=k, axis_velocity=[0.0] * 5, drives_enabled=True,
                                                              status=tpb.ControllerStatus(state=state, fault=named,
                                                                                          target=0, mode="predict")),
                            log_time=ns)
            surface = 50.0 * math.sin(2 * math.pi * 1.2 * t)
            tip = surface + thread_check.STANDOFF_UM + (track_error_um if state == "Track" else 0.0)
            w.write_message("/thread/truth", tpb.Truth(
                sim_time_ns=ns, axis_um=[0.0] * 5, axis_um_s=[0.0] * 5, surface_um=[0.0, 0.0, surface],
                tip_um=[0.0, 0.0, tip if not inside else surface - 300.0], contact="penetrated" if inside else "free",
                needle_force_mn=1.0 if inside else 0.0), log_time=ns)
        w.write_message("/thread/insertions", tpb.Insertion(
            sim_time_ns=int(out_s * 1e9), attempt=1, target=0, punctured=True, released=fault is None,
            entry_um=list(anchor[:2]), anchor_um=list(anchor), contact_s=1.0, puncture_s=1.05, release_s=1.2,
            out_s=out_s, peak_force_mn=2.0, dimple_at_puncture_um=150.0, rel_speed_at_puncture_um_s=4100.0,
            surface_speed_at_puncture_um_s=-50.0, max_depth_um=anchor[2]), log_time=int(out_s * 1e9))
        w.finish()


def evaluate(tmp_path, criteria=CRITERIA, **kwargs):
    path = tmp_path / "run.mcap"
    write_run(path, **kwargs)
    return thread_check.evaluate(runlog.read(path), criteria)


def test_nominal_thread_metrics_and_pass(tmp_path):
    r = evaluate(tmp_path)
    m = r["metrics"]
    assert r["outcome"] == "success" and r["passed"], r["checks"]
    assert m["threads_placed"] == 1
    assert m["max_depth_error_um"] == pytest.approx(5.0)
    assert m["max_lateral_error_um"] == pytest.approx(math.sqrt(5.0))
    assert m["min_vessel_clearance_um"] == pytest.approx(380.0 - 1.0)
    assert m["tracking_rms_um"] == pytest.approx(3.0, abs=1e-6)
    assert m["max_rel_speed_error_um_s"] == pytest.approx(100.0)
    assert m["threads_per_min"] == pytest.approx(60.0 / 0.9)


def test_each_thread_limit_fails_its_check(tmp_path):
    r = evaluate(tmp_path, anchor=(390.0, 0.0, 560.0), track_error_um=12.0)
    assert r["outcome"] == "success" and not r["passed"]
    failed = {k for k, ok in r["checks"].items() if not ok}
    assert failed == {"max_depth_error_um", "max_lateral_error_um", "min_vessel_clearance_um", "max_tracking_rms_um"}


def test_fault_ends_in_a_named_safe_abort_with_timings(tmp_path):
    plan = NOMINAL[:4] + [("SafeRetract", 1.12), ("SafeStop", 1.3)]
    criteria = {"outcome": "safe_abort", "expected_fault": "depth_dropout", "max_detection_s": 0.05,
                "max_retract_s": 0.1}
    r = evaluate(tmp_path, criteria, plan=plan, fault=("depth_dropout", 1.1, 1.12), out_s=1.2)
    assert r["outcome"] == "safe_abort" and r["passed"], r["checks"]
    assert r["metrics"]["detection_s"] == pytest.approx(0.02, abs=1e-9)
    assert r["metrics"]["retract_s"] == pytest.approx(0.08, abs=1e-9)
    wrong = evaluate(tmp_path, {**criteria, "expected_fault": "latency_spike"}, plan=plan,
                     fault=("depth_dropout", 1.1, 1.12), out_s=1.2)
    assert wrong["outcome"] == "failure" and not wrong["passed"]


def summary(seed, depth_errors, outcome="success", passed=True, fault=""):
    threads = [{"punctured": True, "depth_error_um": d, "lateral_error_um": 2.0, "vessel_clearance_um": 100.0,
                "rel_speed_at_puncture_um_s": 4000.0, "surface_speed_at_puncture_um_s": 50.0, "peak_force_mn": 2.0,
                "dimple_um": 150.0} for d in depth_errors]
    return {"seed": seed, "passed": passed, "outcome": outcome, "fault": fault, "threads": threads,
            "metrics": {"threads_out_of_tolerance": sum(abs(d) > 40 for d in depth_errors), "threads_per_min": 60.0,
                        "tracking_rms_um": 2.0}}


def test_sweep_aggregate_and_ablation_table():
    rows = [summary(1, [5.0] * 6), summary(2, [-10.0] * 5 + [50.0], passed=False),
            summary(3, [], outcome="failure", passed=False, fault="motion_anomaly")]
    a = thread_report.aggregate(rows)
    assert (a["runs"], a["passed"], a["threads_placed"]) == (3, 1, 12)
    assert a["failed_insertions"] == 18 - 12 + 1
    assert a["depth_error_max_um"] == 50.0
    assert a["outcomes"] == {"success": 2, "failure (motion_anomaly)": 1}
    table = thread_report.ablation_table({"predict": a, "none": a})
    assert "| Runs passing all criteria | 1 / 3 | 1 / 3 |" in table


def test_motion_fit_recovers_rates_and_amplitudes():
    t = np.arange(0, 6, 0.004)
    hr, rr = 72.0, 15.0
    c = np.sin(2 * np.pi * hr / 60 * t) + 0.4 * np.sin(2 * 2 * np.pi * hr / 60 * t + 0.7)
    r = np.sin(2 * np.pi * rr / 60 * t + 1.0)
    rng = np.random.default_rng(1)
    y = 40.0 * c + 90.0 * r + rng.normal(0, 1.5, t.size)
    fit = correlate.fit_motion(t, y)
    assert fit["heart_rate_bpm"] == pytest.approx(hr, abs=0.5)
    assert fit["respiratory_rate_bpm"] == pytest.approx(rr, abs=0.5)
    assert fit["respiratory_pp_um"] == pytest.approx(180.0, rel=0.05)
    assert fit["cardiac_harmonics"][1] == pytest.approx(0.4, abs=0.05)


def test_tissue_fit_recovers_stiffness_and_puncture_force():
    t = np.arange(0, 0.2, 0.002)
    u = np.minimum(4000.0 * t, 200.0)  # dimple grows at the insertion speed, um
    force = 12.0 * u / 1000 * (1 + 1.0 * u / 1000) + 0.5  # k = 12 N/m, 0.5 mN damping force
    force[u >= 200.0] = 0.6  # puncture: the force drops
    ins = {"t": t, "force": force, "tip": -u, "surface": np.zeros_like(t), "depth": np.zeros_like(t),
           "inserting": np.ones_like(t, dtype=bool)}
    fit = correlate.fit_tissue([ins], {"viscous_mn_s_per_mm2": 0.1})
    assert fit["stiffness_n_m"] == pytest.approx(12.0, rel=0.02)
    assert fit["puncture_force_mn"] == pytest.approx(12.0 * 0.192 * 1.192, rel=0.02)


def test_substitute_keeps_comments_and_needs_every_key():
    text = 'heart_rate_bpm = [60.0, 90.0]\nrelaxation_s = [0.005, 0.02]   # c = k tau\n'
    out = correlate.substitute(text, {"heart_rate_bpm": 72.0, "relaxation_s": 0.01})
    assert out == "heart_rate_bpm = 72.0\nrelaxation_s = 0.01   # c = k tau\n"
    with pytest.raises(KeyError):
        correlate.substitute(text, {"stiffness_n_m": 10.0})


def test_compensation_comes_from_the_command_line_then_the_scenario():
    args = argparse.Namespace(compensation=None)
    assert thread_run.compensation({}, args) == "predict"
    assert thread_run.compensation({"robot": {"compensation": "none"}}, args) == "none"
    args.compensation = "delayed"
    assert thread_run.compensation({"robot": {"compensation": "none"}}, args) == "delayed"
