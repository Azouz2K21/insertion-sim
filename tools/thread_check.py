"""Metrics and pass/fail of one thread-insertion run, from its MCAP and its scenario's [criteria]."""

import argparse
import json
import math
import re
import sys
import tomllib

import runlog

with open(runlog.ROOT / "models" / "thread_robot.toml", "rb") as _f:
    ROBOT = tomllib.load(_f)["controller"]
STANDOFF_UM = ROBOT["standoff_um"]  # the gap held while tracking
INSERT_SPEED_UM_S = ROBOT["insert_speed_um_s"]  # tip speed into the tissue the controller aims for
REST_UM_S = 200.0  # at rest: every axis slower than this at the end
THREAD_LIMITS = {  # criterion: (metric of each placed thread, sign: +1 upper limit on |value|, -1 lower limit)
    "max_depth_error_um": ("depth_error_um", 1),
    "max_lateral_error_um": ("lateral_error_um", 1),
    "min_vessel_clearance_um": ("vessel_clearance_um", -1),
    "max_peak_force_mn": ("peak_force_mn", 1),
}
RUN_LIMITS = {  # criterion: run metric; detection is from the fault's start, retract from detection to needle out
    "max_tracking_rms_um": "tracking_rms_um", "max_retract_s": "retract_s", "max_detection_s": "detection_s"}


def segment_distance(p, a, b) -> float:
    ab = (b[0] - a[0], b[1] - a[1])
    ap = (p[0] - a[0], p[1] - a[1])
    n = ab[0] ** 2 + ab[1] ** 2
    t = 0.0 if n == 0 else max(0.0, min(1.0, (ap[0] * ab[0] + ap[1] * ab[1]) / n))
    return math.hypot(ap[0] - t * ab[0], ap[1] - t * ab[1])


def vessels(run, events) -> list:
    """True vessels (points, radius) in the tissue frame, um: the run's map plus any revealed during the run."""
    out = [(list(zip(v.u_px, v.v_px)), v.radius_px) for v in run.vessels]
    for e in events:
        m = re.match(r"vessel from \((\S+), (\S+)\) to \((\S+), (\S+)\) um, radius (\S+) um", e.detail)
        if e.kind == "fault_start" and m:
            x0, y0, x1, y1, r = (float(v) for v in m.groups())
            out.append(([(x0, y0), (x1, y1)], r))
    return out


def clearance(p, vs) -> float:
    best = math.inf
    for points, radius in vs:
        d = min(segment_distance(p, a, b) for a, b in zip(points, points[1:]))
        best = min(best, d - radius)
    return best


def threads(run, insertions, vs) -> list[dict]:
    """One record per insertion attempt, with errors against its target."""
    targets = {t.id: t for t in run.targets}
    out = []
    for i in insertions:
        t = targets.get(i.target)
        row = {"attempt": i.attempt, "target": i.target, "punctured": i.punctured, "released": i.released,
               "peak_force_mn": i.peak_force_mn, "puncture_force_mn": i.puncture_force_mn,
               "dimple_um": i.dimple_at_puncture_um, "rel_speed_at_puncture_um_s": i.rel_speed_at_puncture_um_s,
               "surface_speed_at_puncture_um_s": i.surface_speed_at_puncture_um_s,
               "max_lateral_drag_um": i.max_lateral_drag_um, "max_depth_um": i.max_depth_um,
               "contact_s": i.contact_s, "out_s": i.out_s}
        if i.released and t is not None:
            ax, ay, depth = i.anchor_um
            row["depth_error_um"] = depth - t.depth_um
            row["lateral_error_um"] = math.hypot(ax - t.u_px, ay - t.v_px)
            row["vessel_clearance_um"] = min(clearance((ax, ay), vs), clearance(tuple(i.entry_um), vs))
        out.append(row)
    return out


def evaluate(records, criteria) -> dict:
    """Outcome, run and thread metrics, and one check per criterion."""
    run = runlog.by_channel(records, "/thread/run")[0]
    truths = runlog.by_channel(records, "/thread/truth")
    commands = [r for r in records if r.channel == "/thread/bus/command"]
    events = runlog.by_channel(records, "/thread/events")
    vs = vessels(run, events)
    rows = threads(run, runlog.by_channel(records, "/thread/insertions"), vs)
    placed = [r for r in rows if "depth_error_um" in r]
    final = commands[-1].msg.status
    last = truths[-1]
    needle_out = last.contact == "free"
    at_rest = max(abs(v) for v in last.axis_um_s) < REST_UM_S
    states = {}
    for r in commands:
        states.setdefault(r.msg.status.state, r.log_time / 1e9)
    track = []
    state_at = {}
    for r in commands:
        state_at[r.log_time] = r.msg.status.state
    current = ""
    times = sorted(state_at)
    k = 0
    for tr in truths:
        while k < len(times) and times[k] <= tr.sim_time_ns:
            current = state_at[times[k]]
            k += 1
        if current == "Track":
            track.append(tr.tip_um[2] - tr.surface_um[2] - STANDOFF_UM)
    fault_start = next((e.sim_time_ns / 1e9 for e in events if e.kind == "fault_start"), None)
    detection = retract = None
    if fault_start is not None:
        named = next((r.log_time / 1e9 for r in commands if r.log_time / 1e9 >= fault_start
                      and (r.msg.status.fault or any("vessel" in s for s in r.msg.status.skipped))), None)
        if named is not None:
            detection = named - fault_start
            out = next((t.sim_time_ns / 1e9 for t in truths if t.sim_time_ns / 1e9 >= named and t.contact == "free"),
                       None)
            retract = None if out is None else out - named
    first_move = states.get("Move")
    outs = [r["out_s"] for r in placed]
    rate = 60.0 * len(placed) / (max(outs) - first_move) if placed and first_move and max(outs) > first_move else None
    metrics = {
        "threads_placed": len(placed),
        "attempts": len(rows),
        "max_depth_error_um": max((abs(r["depth_error_um"]) for r in placed), default=None),
        "mean_depth_error_um": sum(r["depth_error_um"] for r in placed) / len(placed) if placed else None,
        "max_lateral_error_um": max((r["lateral_error_um"] for r in placed), default=None),
        "min_vessel_clearance_um": min((r["vessel_clearance_um"] for r in placed), default=None),
        "max_peak_force_mn": max((r["peak_force_mn"] for r in rows), default=None),
        "max_dimple_um": max((r["dimple_um"] for r in rows if r["punctured"]), default=None),
        "max_rel_speed_error_um_s": max((abs(r["rel_speed_at_puncture_um_s"] - INSERT_SPEED_UM_S)
                                         for r in rows if r["punctured"]), default=None),
        "max_lateral_drag_um": max((r["max_lateral_drag_um"] for r in rows), default=None),
        "tracking_rms_um": math.sqrt(sum(e * e for e in track) / len(track)) if track else None,
        "threads_per_min": rate,
        "detection_s": detection,
        "retract_s": retract,
    }
    expected = criteria.get("expected_fault", "")
    named = final.fault == expected if expected else final.fault == ""
    skip = criteria.get("expected_skip", "")
    skipped_ok = any(s.endswith(":" + skip) for s in final.skipped) if skip else not final.skipped
    out_of_tolerance = []
    for r in placed:
        bad = [key for key, (m, sign) in THREAD_LIMITS.items()
               if key in criteria and (abs(r[m]) > criteria[key] if sign > 0 else r[m] < criteria[key])]
        if bad:
            out_of_tolerance.append({"target": r["target"], "limits": bad})
    metrics["threads_out_of_tolerance"] = len(out_of_tolerance)
    if final.state == "Done" and needle_out and at_rest and named and skipped_ok:
        outcome = "success"
    elif final.state == "SafeStop" and final.fault and named and needle_out and at_rest:
        outcome = "safe_abort"
    else:
        outcome = "failure"
    checks = {"outcome": outcome == criteria.get("outcome", "success")}
    if outcome == "success" and "min_threads_placed" in criteria:
        checks["min_threads_placed"] = len(placed) >= criteria["min_threads_placed"]
    for key in THREAD_LIMITS:
        if key in criteria:
            checks[key] = not any(key in o["limits"] for o in out_of_tolerance)
    for key, metric in RUN_LIMITS.items():
        if key in criteria:
            checks[key] = metrics[metric] is not None and metrics[metric] <= criteria[key]
    return {"outcome": outcome, "final_state": final.state, "fault": final.fault, "skipped": list(final.skipped),
            "metrics": metrics, "threads": rows, "out_of_tolerance": out_of_tolerance, "checks": checks,
            "params": dict(run.params), "passed": all(checks.values())}


def check_run(mcap_path, scenario_path) -> dict:
    with open(scenario_path, "rb") as f:
        criteria = tomllib.load(f).get("criteria", {})
    return evaluate(runlog.read(mcap_path), criteria)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", help="run.mcap")
    parser.add_argument("scenario", help="scenario TOML with [criteria]")
    args = parser.parse_args(argv)
    result = check_run(args.run, args.scenario)
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
