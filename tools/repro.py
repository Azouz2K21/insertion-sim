"""Scenario that reproduces a failed run, made from its log alone as if it came from hardware (no seed, no truth)."""

import argparse
import json
import math
import sys
import tomllib
from pathlib import Path

import numpy as np

import check
import runlog

MIN_AMPLITUDE_MM = 0.1  # smaller periodic components are left out of the motion
MAX_COMPONENTS = 4
JUMP_N = 10.0  # a force step this large between two samples is a bias step, not noise or contact
PHYSICS_DT_S = 0.0005  # not observable in a log; the scenario default
EXTRA_S = 10.0  # the run ends when the robot exits; room for a slower reproduction
NOMINAL = runlog.ROOT / "scenarios" / "nominal.toml"  # its criteria are the cell's requirements


def runs(flags):
    """(first, last) index of each run of True values."""
    out, start = [], None
    for i, flag in enumerate(list(flags) + [False]):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            out.append((start, i - 1))
            start = None
    return out


def robust_std(values) -> float:
    values = np.asarray(values)
    values = values[~np.isnan(values)]
    return float(1.4826 * np.median(np.abs(values - np.median(values))))


def sine_fit(t, p, freqs):
    """Least squares p ~ centre + sum(a_s sin + a_c cos) at the given frequencies; returns coefficients, residual."""
    columns = [np.ones_like(t)]
    for f in freqs:
        columns += [np.sin(2 * math.pi * f * t), np.cos(2 * math.pi * f * t)]
    x = np.column_stack(columns)
    coef = np.linalg.lstsq(x, p, rcond=None)[0]
    return coef, p - x @ coef


def best_frequency(t, r, grid):
    """The frequency whose sine fit removes the most of r."""
    return min(grid, key=lambda f: float(np.sum(sine_fit(t, r, [f])[1] ** 2)))


def fit_motion(t, p):
    """Centre, periodic components and fit residual of the socket positions p (N x 3) sampled at times t."""
    span = t[-1] - t[0]
    step = 0.1 / span
    grid = np.arange(0.5 / span, 5.0, step)
    freqs = []
    for _ in range(MAX_COMPONENTS):
        f = best_frequency(t, sine_fit(t, p, freqs)[1], grid)
        coef = sine_fit(t, p, freqs + [f])[0]
        if math.hypot(np.linalg.norm(coef[-2]), np.linalg.norm(coef[-1])) * 1000 < MIN_AMPLITUDE_MM:
            break
        freqs.append(f)
    for i, f in enumerate(freqs):
        others = freqs[:i] + freqs[i + 1:]
        freqs[i] = best_frequency(t, sine_fit(t, p, others)[1], np.linspace(f - step, f + step, 101))
    coef, residual = sine_fit(t, p, freqs)
    motion = []
    for i, f in enumerate(freqs):
        a_s, a_c = coef[1 + 2 * i], coef[2 + 2 * i]
        axis = a_s if np.linalg.norm(a_s) >= np.linalg.norm(a_c) else a_c
        axis = axis / np.linalg.norm(axis)
        axis = axis * np.sign(axis[np.argmax(np.abs(axis))])
        phase = math.degrees(math.atan2(a_c @ axis, a_s @ axis)) % 360.0
        motion.append({"axis": axis.tolist(), "amplitude_mm": math.hypot(a_s @ axis, a_c @ axis) * 1000,
                       "frequency_hz": f, "phase_deg": phase})
    return coef[0], sorted(motion, key=lambda m: -m["amplitude_mm"]), residual


def fit_socket(t, p, axis, free):
    """Rest position, motion and tracker noise; along the axis only free samples count: our push moves the carrier."""
    along = p @ axis
    centre, motion, residual = fit_motion(t, p - np.outer(along, axis))
    noise = math.sqrt(float(np.sum(np.var(residual, axis=0))) / 2)
    return centre + axis * float(np.mean(along[free])), motion, noise


def rpy_deg(q):
    """Roll, pitch, yaw (x, y, z fixed axes) of a w, x, y, z quaternion."""
    w, x, y, z = q
    return [math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
            math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))),
            math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))]


def samples(frames, field):
    """Valid samples of the wrench or target, one per stamp, in stamp order, with the age at each frame."""
    seen, out, ages = set(), [], []
    for frame in frames:
        if frame.frame_lost or (field == "target" and not frame.target.valid):
            ages.append(math.nan)
            continue
        sample = getattr(frame, field)
        ages.append((frame.sim_time_ns - sample.stamp_ns) / 1e9)
        if sample.stamp_ns not in seen:
            seen.add(sample.stamp_ns)
            out.append(sample)
    return sorted(out, key=lambda s: s.stamp_ns), np.array(ages)


def stale_windows(t, ages, interval, period):
    """Windows where samples are older than the device latency plus its sample interval; (start, end, delay)."""
    nominal_max = np.nanpercentile(ages, 1) + interval - period
    stale = np.nan_to_num(ages, nan=0.0) > nominal_max + period
    return [(t[a], t[b] + period, float(np.nanmax(ages[a:b + 1]) - nominal_max)) for a, b in runs(stale)]


def insert_start(records) -> float:
    """Time (ns) of the first Insert command, infinite if none: the plug touches nothing before it."""
    return next((r.log_time for r in records if r.channel == "/bus/command" and r.msg.status.state == "Insert"),
                math.inf)


def bias_steps(wrenches, insert):
    """Force steps before Insert (no contact yet), each closed by the opposite step; (start, end, force)."""
    out, open_step = [], None
    for prev, cur in zip(wrenches, wrenches[1:]):
        d = np.array(cur.force) - np.array(prev.force)
        if np.linalg.norm(d) < JUMP_N:
            continue
        if open_step is None and cur.stamp_ns < insert:
            open_step = (cur.stamp_ns / 1e9, d)
        elif open_step is not None and np.linalg.norm(d + open_step[1]) < 0.3 * np.linalg.norm(open_step[1]):
            out.append((open_step[0], cur.stamp_ns / 1e9, open_step[1]))
            open_step = None
    if open_step is not None:
        out.append((open_step[0], wrenches[-1].stamp_ns / 1e9, open_step[1]))
    return out


def find_faults(records, period):
    """Fault windows seen in the sensor frames: invalid encoders, stale stamps, lost messages, bias steps."""
    frames = runlog.by_channel(records, "/bus/sensors")
    t = np.array([f.sim_time_ns / 1e9 for f in frames])
    faults = []
    for direction, flags in (("command", [not f.frame_lost and f.applied_command_seq < f.seq for f in frames]),
                             ("sensor", [f.frame_lost for f in frames])):
        for a, b in runs(flags):
            faults.append({"kind": "message_loss", "start_s": t[a] - period, "duration_s": (b - a + 1) * period,
                           "direction": direction, "count": b - a + 1})
    for joint in range(len(next(f for f in frames if not f.frame_lost).encoders)):
        for a, b in runs([not f.frame_lost and not f.encoders[joint].valid for f in frames]):
            faults.append({"kind": "encoder_dropout", "start_s": t[a], "duration_s": t[b] - t[a] + period,
                           "joint": joint})
    stale = {}
    for sensor, field in (("ft", "wrench"), ("tracker", "target")):
        found, ages = samples(frames, field)
        interval = float(np.median(np.diff([s.stamp_ns for s in found]))) / 1e9
        stale[sensor] = stale_windows(t, ages, interval, period)

    def also_in(sensor, start):
        return any(abs(w[0] - start) <= 2 * period for w in stale[sensor])

    for sensor, other in (("ft", "tracker"), ("tracker", "ft")):
        for start, end, delay in stale[sensor]:
            if sensor == "tracker" and also_in("ft", start):
                continue
            faults.append({"kind": "latency_spike", "start_s": start, "duration_s": end - start,
                           "sensor": "all" if also_in(other, start) else sensor, "delay_ms": round(delay * 1000)})
    wrenches = samples(frames, "wrench")[0]
    for start, end, force in bias_steps(wrenches, insert_start(records)):
        faults.append({"kind": "ft_bias", "start_s": start, "duration_s": end - start, "force_n": force.tolist()})
    return sorted(faults, key=lambda f: (f["start_s"], f["kind"]))


def devices(records, period, tracker_noise_m, insert):
    """Device latencies, tracker rate and noise levels measured from the frames; force noise before contact."""
    frames = runlog.by_channel(records, "/bus/sensors")
    wrenches, ft_ages = samples(frames, "wrench")
    targets, tracker_ages = samples(frames, "target")
    counts = np.array([[e.counts if e.valid else math.nan for e in f.encoders] if not f.frame_lost
                       else [math.nan] * 6 for f in frames])
    force = np.array([w.force for w in wrenches if w.stamp_ns < insert])
    return {
        "encoder_noise_counts": float(np.mean([robust_std(np.diff(c, 2)) for c in counts.T])) / math.sqrt(6),
        "ft_noise_n": float(np.mean([robust_std(np.diff(c)) for c in force.T])) / math.sqrt(2),
        "ft_latency_periods": round(float(np.nanpercentile(ft_ages, 1)) / period),
        "tracker_noise_mm": tracker_noise_m * 1000,
        "tracker_rate_hz": 1e9 / float(np.median(np.diff([s.stamp_ns for s in targets]))),
        "tracker_latency_periods": round(float(np.nanpercentile(tracker_ages, 1)) / period),
    }


def toml_value(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, np.integer)):
        return str(v)
    if isinstance(v, (float, np.floating)):
        return repr(round(float(v), 6) + 0.0)
    if isinstance(v, str):
        return json.dumps(v)
    return "[" + ", ".join(toml_value(x) for x in v) + "]"


def table(header, values) -> list[str]:
    return ["", header] + [f"{k} = {toml_value(v)}" for k, v in values.items()]


def requirements() -> dict:
    """The pass criteria of the nominal scenario, without its outcome."""
    with open(NOMINAL, "rb") as f:
        criteria = tomllib.load(f)["criteria"]
    return {k: v for k, v in criteria.items() if k.startswith("max_")}


def scenario_toml(path, name=None, rail_friction=None) -> str:
    """The scenario text for the run log at path; the name defaults to the log's folders."""
    records = [r for r in runlog.read(path) if r.channel in runlog.ROBOT_CHANNELS]
    frames = runlog.by_channel(records, "/bus/sensors")
    period = float(np.median(np.diff([f.sim_time_ns for f in frames]))) / 1e9
    first = next(f for f in frames if not f.frame_lost and all(e.valid for e in f.encoders))
    targets = samples(frames, "target")[0]
    t = np.array([s.stamp_ns / 1e9 for s in targets])
    quat = np.mean([s.quat_wxyz for s in targets], axis=0)
    quat = quat / np.linalg.norm(quat)
    insert = insert_start(records)
    free = np.array([s.stamp_ns < insert for s in targets])
    centre, motion, noise = fit_socket(t, np.array([s.position for s in targets]), check.z_axis(quat), free)
    faults = find_faults(records, period)
    expected = faults[0]["kind"] if faults else ""
    name = name or f"repro_{Path(path).resolve().parent.parent.name}_{Path(path).resolve().parent.name}"
    top = {"name": name, "description": f"Reproduces {Path(path).name} from its sensor log", "seed": 1,
           "duration_s": frames[-1].sim_time_ns / 1e9 + EXTRA_S, "physics_dt_s": PHYSICS_DT_S,
           "control_period_s": period}
    lines = [f"{k} = {toml_value(v)}" for k, v in top.items()]
    if not faults:
        lines.append("faults = []")
    lines += table("[start]", {"joint_positions_rad": [e.counts / runlog.counts_per_rad() for e in first.encoders]})
    lines += table("[socket]", {"position_m": [float(c) for c in centre],
                                "rpy_deg": rpy_deg(quat)})
    for m in motion:
        lines += table("[[socket.motion]]", m)
    if rail_friction is not None:
        lines += table("[randomize]", {"rail_friction": [rail_friction, rail_friction]})
        lines.append("# assumed: a log cannot show the rail friction")
    lines += table("[devices]", devices(records, period, noise, insert))
    for f in faults:
        lines += table("[[faults]]", f)
    lines += table("[criteria]", {"outcome": "safe_abort" if faults else "success", "expected_fault": expected,
                                  **requirements()})
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="run.mcap of the failed run")
    parser.add_argument("-o", "--out", type=Path, help="scenario file to write, named after it (default: print)")
    parser.add_argument("--rail-friction", type=float,
                        help="rail friction to assume, as a log cannot show it (default: the model's)")
    args = parser.parse_args(argv)
    text = scenario_toml(args.run, args.out.stem if args.out else None, args.rail_friction)
    if args.out:
        args.out.write_text(text, encoding="utf-8")
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
