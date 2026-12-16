"""Metrics and pass/fail of one run, from its MCAP and its scenario's [criteria]."""

import argparse
import bisect
import json
import math
import sys
import tomllib

import numpy as np

import runlog

SEATED_TOLERANCE_MM = 0.5  # seated: insertion depth within this of the seat depth
REST_SPEED_RAD_S = 0.01  # at rest: every joint slower than this
RIDE_SPEED_M_S = 0.002  # or in the socket and slower than this relative to it: under half the 5 mm/s back-out
RIDE_WINDOW_S = 0.5  # net motion over the last this long: tracking jitter of a tenth of a millimetre is not moving
ABORT_FORCE_N = 5.0  # safe abort: axial force under this at the end
FINAL_S = 0.1  # final side load: mean over the end of the run
LIMITS = {
    "max_push_n": "peak_push_n",
    "max_insert_time_s": "insertion_time_s",
    "max_final_position_error_mm": "final_position_error_mm",
    "max_misalignment_deg": "misalignment_deg",
    "max_tracking_rms_mm": "tracking_rms_mm",
    "max_tracking_max_mm": "tracking_max_mm",
    "max_seated_pull_n": "seated_pull_n",
}
REST_LIMITS = {"max_final_side_load_n": "final_side_load_n"}  # apart from LIMITS, which the report pages label and plot
ABORT_LIMITS = ("max_push_n",)  # the only limits that apply to a safe_abort scenario


def rotation(quat_wxyz) -> np.ndarray:
    """Rotation matrix of a unit quaternion."""
    w, x, y, z = quat_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def z_axis(quat_wxyz) -> np.ndarray:
    """Third column of the rotation matrix: the plug axis of the tool pose, the socket axis of the socket pose."""
    return rotation(quat_wxyz)[:, 2]


def tip_in_socket(truth) -> np.ndarray:
    """Plug tip position in the socket frame."""
    return rotation(truth.socket_pose[3:]).T @ (np.array(truth.tool_pose[:3]) - np.array(truth.socket_pose[:3]))


def rides_the_socket(truths) -> bool:
    """Payload in the socket at the end and moving only with it over the last RIDE_WINDOW_S."""
    last = truths[-1]
    start = next(t for t in truths if t.sim_time_ns >= last.sim_time_ns - RIDE_WINDOW_S * 1e9)
    dt = (last.sim_time_ns - start.sim_time_ns) / 1e9
    moved = float(np.linalg.norm(tip_in_socket(last) - tip_in_socket(start)))
    return last.insertion_depth_m > 0 and dt > 0 and moved < RIDE_SPEED_M_S * dt


def lateral_m(truth) -> float:
    """Distance from the plug tip to the socket axis line."""
    axis = z_axis(truth.socket_pose[3:])
    d = np.array(truth.tool_pose[:3]) - np.array(truth.socket_pose[:3])
    return float(np.linalg.norm(d - d.dot(axis) * axis))


def misalignment_deg(truth) -> float:
    """Angle between the plug axis and the socket axis, whichever way each points."""
    c = abs(float(z_axis(truth.tool_pose[3:]).dot(z_axis(truth.socket_pose[3:]))))
    return math.degrees(math.acos(min(c, 1.0)))


def state_lookup(records):
    """Function from a sim time (ns) to the controller state of the last command received by then."""
    commands = [r for r in records if r.channel == "/bus/command"]
    times = [r.log_time for r in commands]

    def state(t_ns):
        i = bisect.bisect_right(times, t_ns) - 1
        return commands[i].msg.status.state if i >= 0 else ""

    return state


def evaluate(records, criteria) -> dict:
    """Outcome, metrics and one check per criterion."""
    run = runlog.by_channel(records, "/run")[0]
    truths = runlog.by_channel(records, "/truth")
    commands = [r for r in records if r.channel == "/bus/command"]
    state = state_lookup(records)

    def seated(truth):
        return truth.insertion_depth_m >= run.seat_depth_m - SEATED_TOLERANCE_MM / 1000

    insert_start = next((r.log_time for r in commands if r.msg.status.state == "Insert"), None)
    seated_at = None
    if insert_start is not None:
        seated_at = next((t.sim_time_ns for t in truths if t.sim_time_ns >= insert_start and seated(t)), None)
    tracking = [lateral_m(t) * 1000 for t in truths if state(t.sim_time_ns) in ("Align", "Insert")]
    pulls = [t.axial_force_n for t in truths if seated(t)]  # negative axial force: the plug pulled out of the seat
    last = truths[-1]
    end = [t.lateral_force_n for t in truths if t.sim_time_ns >= last.sim_time_ns - FINAL_S * 1e9]
    metrics = {
        "peak_push_n": max(t.axial_force_n for t in truths),
        "insertion_time_s": (seated_at - insert_start) / 1e9 if seated_at is not None else None,
        "final_position_error_mm": math.hypot(last.insertion_depth_m - run.seat_depth_m, lateral_m(last)) * 1000,
        "final_side_load_n": sum(end) / len(end),
        "misalignment_deg": misalignment_deg(last),
        "tracking_rms_mm": math.sqrt(sum(e * e for e in tracking) / len(tracking)) if tracking else None,
        "tracking_max_mm": max(tracking) if tracking else None,
        "seated_pull_n": max(0.0, -min(pulls)) if pulls else None,
    }
    final = commands[-1].msg.status
    expected = criteria.get("expected_fault", "")
    named = final.fault == expected if expected else final.fault != ""
    still = max(abs(v) for v in last.qd) < REST_SPEED_RAD_S or rides_the_socket(truths)
    at_rest = still and last.axial_force_n < ABORT_FORCE_N
    if final.state == "Done" and seated(last):
        outcome = "success"
    elif final.state == "SafeStop" and named and at_rest:
        outcome = "safe_abort"
    else:
        outcome = "failure"
    checks = {"outcome": outcome == criteria.get("outcome", "success")}
    for key, metric in {**LIMITS, **REST_LIMITS}.items():
        if key in criteria and (outcome != "safe_abort" or key in ABORT_LIMITS):
            checks[key] = metrics[metric] is not None and metrics[metric] <= criteria[key]
    return {"outcome": outcome, "final_state": final.state, "fault": final.fault, "metrics": metrics,
            "checks": checks, "passed": all(checks.values())}


def check_run(mcap_path, scenario_path) -> dict:
    """Evaluates a run file against a scenario file."""
    with open(scenario_path, "rb") as f:
        criteria = tomllib.load(f).get("criteria", {})
    return evaluate(runlog.read(mcap_path), criteria)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", help="run.mcap")
    parser.add_argument("scenario", help="scenario TOML with [criteria]")
    parser.add_argument("--out", help="write the JSON result here as well")
    args = parser.parse_args(argv)
    result = check_run(args.run, args.scenario)
    text = json.dumps(result, indent=2)
    print(text)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text + "\n")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
