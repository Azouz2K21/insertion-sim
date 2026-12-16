"""Sim-to-real correlation for the thread-insertion cell.

Compares a simulated run with a reference log (a bench or real-robot run) on the signals the robot itself records
(/thread/bus/command and /thread/bus/sensors: encoders, depth sensor, needle force, controller status), fits the
tissue-motion and needle-tissue parameters from the reference, reruns the simulation with the fitted values and
compares again.

    python tools/correlate.py reference.mcap --scenario scenarios/thread/nominal.toml --out out/correlate

The reference needs no simulator channel. When it has one (a simulated bench run with hidden parameters), the
hidden values are printed next to the fitted ones for checking.
"""

import argparse
import json
import re
import sys
import tomllib
from pathlib import Path

import numpy as np

import runlog
import thread_run

ROOT = Path(__file__).resolve().parents[1]
with open(ROOT / "models" / "thread_robot.toml", "rb") as _f:
    ROBOT = tomllib.load(_f)
TIP_HOME_Z_UM = ROBOT["geometry"]["tip_home_um"][2]
RES_NM = ROBOT["encoders"]["resolution_nm"]
INSERT_SPEED_MM_S = ROBOT["controller"]["insert_speed_um_s"] / 1000
CONTACT_MN = 0.2
WINDOW_S = (0.5, 6.0)  # the robot holds the needle clear while it learns the motion: a clean motion record
LAGS_S = 0.6
RATE_HZ = 250.0
MOTION_DRAWS = ("heart_rate_bpm", "cardiac_pp_um", "respiratory_rate_bpm", "respiratory_pp_um", "lateral_gain")
TISSUE_DRAWS = ("stiffness_n_m", "stiffening_per_mm", "relaxation_s", "puncture_force_mn", "cutting_force_mn",
                "friction_mn_per_mm", "viscous_mn_s_per_mm2", "dimple_extent_um")


def robot_signals(records) -> dict:
    """Surface height seen by the depth sensor (needle clear), and per-insertion force records, from robot channels."""
    frames = [r.msg for r in records if r.channel == "/thread/bus/sensors"]
    status = [r.msg.status for r in records if r.channel == "/thread/bus/command"]
    n = min(len(frames), len(status))
    t = np.array([f.sim_time_ns / 1e9 for f in frames[:n]])
    tip = np.array([TIP_HOME_Z_UM + f.encoders[2].counts * RES_NM[2] * 1e-3 + f.encoders[3].counts * RES_NM[3] * 1e-3
                    for f in frames[:n]])
    force = np.array([f.needle_force.force_mn for f in frames[:n]])
    states = [s.state for s in status[:n]]
    surface_t, surface = [], []
    last = -1
    for k, f in enumerate(frames[:n]):
        d = f.depth
        if not d.valid or d.count == last:
            continue
        last = d.count
        stamp = d.stamp_ns / 1e9
        if states[k] in ("Acquire", "Move", "Track", "Verify") and abs(force[k]) < CONTACT_MN:
            surface_t.append(stamp)
            surface.append(np.interp(stamp, t, tip) - d.gap_um)
    insertions, k = [], 0
    while k < n:
        if states[k] != "Insert":
            k += 1
            continue
        j = k
        while j < n and states[j] in ("Insert", "Release"):
            j += 1
        seg = slice(k, j)
        insertions.append({"t": t[seg], "force": force[seg], "tip": tip[seg],
                           "inserting": np.array([s == "Insert" for s in states[seg]]),
                           "surface": np.array([s.surface_ref_um for s in status[seg]]),
                           "depth": np.array([s.depth_est_um for s in status[seg]])})
        k = j
    return {"surface_t": np.array(surface_t), "surface": np.array(surface), "insertions": insertions}


def harmonic_design(t, f, harmonics):
    cols = []
    for h in range(1, harmonics + 1):
        cols += [np.sin(2 * np.pi * h * f * t), np.cos(2 * np.pi * h * f * t)]
    return np.column_stack(cols)


def best_frequency(t, y, band, harmonics, extra=None):
    """Fundamental frequency by a grid of single-sine fits (no sub-harmonic ambiguity), then refined with all
    harmonics; returns it with the least-squares coefficients [offset, sin/cos per harmonic, extra columns]."""
    def residual(f, h):
        a = harmonic_design(t, f, h)
        a = np.column_stack([np.ones_like(t), a] + ([extra] if extra is not None else []))
        coef, *_ = np.linalg.lstsq(a, y, rcond=None)
        return float(np.sum((y - a @ coef) ** 2)), coef
    grid = np.arange(band[0], band[1], 0.004)
    f = grid[int(np.argmin([residual(f, 1)[0] for f in grid]))]
    for step in (0.001, 0.0002):
        local = np.arange(f - 5 * step, f + 5 * step, step)
        f = local[int(np.argmin([residual(g, harmonics)[0] for g in local]))]
    return f, residual(f, harmonics)[1]


def wave_params(coef, harmonics):
    """Relative amplitudes and phases (deg, relative to the fundamental) in the scenario's sum-of-sines convention,
    and the peak-to-peak of one cycle."""
    amps, phases = [], []
    for h in range(harmonics):
        s, c = coef[2 * h], coef[2 * h + 1]
        amps.append(float(np.hypot(s, c)))
        phases.append(float(np.arctan2(c, s)))
    rel_amps = [a / amps[0] for a in amps]
    rel_phases = [float(np.degrees(phases[h] - (h + 1) * phases[0]) % 360.0) for h in range(harmonics)]
    x = np.linspace(0, 1, 2000)
    wave = sum(amps[h] * np.sin(2 * np.pi * (h + 1) * x + phases[h]) for h in range(harmonics))
    return rel_amps, rel_phases, float(wave.max() - wave.min())


def fit_motion(t, y) -> dict:
    """Respiratory then cardiac harmonic fits of the surface record (frequency bands as the robot's estimator)."""
    est = ROBOT["estimator"]
    t = t - t[0]
    n = int(round(1.0 / np.median(np.diff(t))))  # samples per second
    trend = np.convolve(y, np.ones(n) / n, mode="same")
    inner = slice(n // 2, len(y) - n // 2)
    fc, _ = best_frequency(t[inner], (y - trend)[inner], est["cardiac_hz"], 3)
    fr, _ = best_frequency(t, y, est["respiratory_hz"], 2, extra=harmonic_design(t, fc, 3))
    resp = harmonic_design(t, fr, 2)
    fc, coef = best_frequency(t, y, est["cardiac_hz"], 3, extra=resp)
    c_amps, c_phases, c_pp = wave_params(coef[1:7], 3)
    a = np.column_stack([np.ones_like(t), resp, harmonic_design(t, fc, 3)])
    coef_all, *_ = np.linalg.lstsq(a, y, rcond=None)
    r_amps, r_phases, r_pp = wave_params(coef_all[1:5], 2)
    return {"heart_rate_bpm": 60 * fc, "cardiac_pp_um": c_pp, "cardiac_harmonics": c_amps,
            "cardiac_phases_deg": c_phases, "respiratory_rate_bpm": 60 * fr, "respiratory_pp_um": r_pp,
            "respiratory_harmonics": r_amps, "respiratory_phases_deg": r_phases}


def puncture_index(force) -> int:
    """Index of the force peak that ends the dimpling (first drop below 60 % of the running peak)."""
    peak = 0
    for k, f in enumerate(force):
        if f > force[peak]:
            peak = k
        if force[peak] > 0.3 and f < 0.6 * force[peak]:
            return peak
    return int(np.argmax(force))


def insertion_features(ins) -> dict:
    """Puncture force and timing, dimple at puncture and the post-puncture force-depth line of one insertion."""
    f, t = ins["force"], ins["t"]
    touching = np.nonzero(f > CONTACT_MN)[0]
    if len(touching) == 0:
        return {}
    c = touching[0]
    p = puncture_index(f)
    u = ins["surface"] - ins["tip"]
    out = {"contact_s": t[c], "puncture_force_mn": f[p], "contact_to_puncture_s": t[p] - t[c],
           "dimple_um": u[p], "dimple": (u[c:p + 1], f[c:p + 1])}
    after = np.nonzero((np.arange(len(f)) > p + 5) & (ins["depth"] > 100.0) & ins["inserting"])[0]
    if len(after) >= 5:
        depth = ins["depth"][after] / 1000.0
        slope, intercept = np.polyfit(depth, f[after], 1)
        out["post_slope_mn_per_mm"], out["post_intercept_mn"] = slope, intercept
        out["post_speed_mm_s"] = (depth[-1] - depth[0]) / (t[after][-1] - t[after][0])
    return out


def fit_tissue(insertions, prior: dict) -> dict:
    """Stiffness, stiffening and relaxation from force against dimple; puncture, cutting and friction forces."""
    feats = [x for x in (insertion_features(i) for i in insertions) if x]
    if not feats:
        return {}
    u = np.concatenate([x["dimple"][0] for x in feats]) / 1000.0
    f = np.concatenate([x["dimple"][1] for x in feats])
    keep = u > 0.01
    a = np.column_stack([u[keep], u[keep] ** 2, np.ones(keep.sum())])
    (k1, k2, c0), *_ = np.linalg.lstsq(a, f[keep], rcond=None)
    viscous_force = max(c0, 0.0)  # damping force while the dimple grows at about the insertion speed
    out = {"stiffness_n_m": float(k1), "stiffening_per_mm": float(max(k2 / k1, 0.0)),
           "relaxation_s": float(viscous_force / INSERT_SPEED_MM_S / k1),
           "puncture_force_mn": float(np.mean([x["puncture_force_mn"] for x in feats]) - viscous_force)}
    post = [x for x in feats if "post_slope_mn_per_mm" in x]
    if post:
        viscous = prior.get("viscous_mn_s_per_mm2", 0.1)
        out["cutting_force_mn"] = float(max(np.mean([x["post_intercept_mn"] for x in post]), 0.0))
        out["friction_mn_per_mm"] = float(max(np.mean([x["post_slope_mn_per_mm"] - viscous * x["post_speed_mm_s"]
                                                       for x in post]), 0.0))
    return out


def resample(t, y, start, stop):
    grid = np.arange(start, stop, 1 / RATE_HZ)
    return grid, np.interp(grid, t, y)


def motion_metrics(ref, sim) -> dict:
    """RMSE at the best lag, cross-correlation peak and lag, peak-to-peak and peak-timing (beat period) errors."""
    _, a = resample(ref["surface_t"], ref["surface"], *WINDOW_S)
    _, b = resample(sim["surface_t"], sim["surface"], *WINDOW_S)
    a, b = a - a.mean(), b - b.mean()
    best, lag_best, rmse = -2.0, 0, None
    m = int(LAGS_S * RATE_HZ)
    for lag in range(-m, m + 1):
        x, y = (a[lag:], b[: len(b) - lag]) if lag >= 0 else (a[: len(a) + lag], b[-lag:])
        rho = float(np.dot(x, y) / np.sqrt(np.dot(x, x) * np.dot(y, y)))
        if rho > best:
            best, lag_best, rmse = rho, lag, float(np.sqrt(np.mean((x - y) ** 2)))
    p2p = lambda v: float(np.percentile(v, 99.5) - np.percentile(v, 0.5))  # noqa: E731
    beat = lambda v: 1.0 / (fit_motion(np.arange(len(v)) / RATE_HZ, v)["heart_rate_bpm"] / 60.0)  # noqa: E731
    return {"rmse_um": rmse, "xcorr_peak": best, "xcorr_lag_s": lag_best / RATE_HZ,
            "peak_to_peak_error_um": p2p(b) - p2p(a), "beat_period_error_s": beat(b) - beat(a)}


def force_metrics(ref, sim) -> dict:
    """Mean puncture (peak) force, contact-to-puncture timing and dimple errors over the insertions."""
    def mean_of(sig, key):
        v = [x[key] for x in (insertion_features(i) for i in sig["insertions"]) if key in x]
        return float(np.mean(v)) if v else float("nan")
    keys = ("puncture_force_mn", "contact_to_puncture_s", "dimple_um", "post_slope_mn_per_mm")
    return {f"{k}_error": mean_of(sim, k) - mean_of(ref, k) for k in keys}


def substitute(text: str, values: dict) -> str:
    """Replace the value of each `key = ...` line of a scenario, keeping comments."""
    for key, value in values.items():
        v = json.dumps([round(x, 4) for x in value]) if isinstance(value, list) else repr(round(float(value), 4))
        text, n = re.subn(rf"^({re.escape(key)}\s*=\s*)[^#\n]*?(\s*(#.*)?)$", lambda m: m.group(1) + v + m.group(2),
                          text, count=1, flags=re.M)
        if n != 1:
            raise KeyError(f"no line for {key}")
    return text


def prior_values(spec: dict) -> dict:
    """Mid-range values of the scenario's motion and tissue draws: the model before any fitting."""
    out = {}
    for table, keys in (("motion", MOTION_DRAWS), ("tissue", TISSUE_DRAWS)):
        for key in keys:
            v = spec[table][key]
            out[key] = sum(v) / 2 if isinstance(v, list) else v
    return out


def simulate(scenario_text: str, name: str, seed: int, out: Path, args) -> dict:
    """Write the scenario next to the base one (for relative paths), run the sim and robot, return robot signals."""
    path = Path(args.scenario).with_name(f".correlate_{name}.toml")
    path.write_text(scenario_text, encoding="utf-8")
    try:
        pool = thread_run.PortPool(args.first_port, args.last_port)
        port = pool.acquire()
        run_args = argparse.Namespace(bin_dir=args.bin_dir, config=args.config, timeout=args.timeout)
        thread_run.run_once(path, seed, out / name / "run.mcap", run_args, port, "predict")
    finally:
        path.unlink(missing_ok=True)
    (out / name / "scenario.toml").write_text(scenario_text, encoding="utf-8")
    return robot_signals(runlog.read(out / name / "run.mcap"))


def export_trace(sig, path: Path) -> None:
    """The reference's surface record as a motion trace (t_s, z_um) for [motion] trace = ... in a scenario."""
    lines = ["t_s,z_um"] + [f"{t:.4f},{z:.2f}" for t, z in zip(sig["surface_t"], sig["surface"])]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def table(before: dict, after: dict) -> str:
    lines = ["| Metric | Prior model | Fitted model |", "|---|---|---|"]
    for key in before:
        lines.append(f"| {key} | {before[key]:.4g} | {after[key]:.4g} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("reference", type=Path, help="reference run log (robot channels are enough)")
    parser.add_argument("--scenario", type=Path, default=ROOT / "scenarios" / "thread" / "nominal.toml",
                        help="the model to start from; its ranges' mid values are the prior")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=ROOT / "out" / "correlate")
    parser.add_argument("--trace-out", type=Path, help="also write the reference surface record as a motion trace")
    parser.add_argument("--bin-dir", type=Path, default=ROOT / "target" / "release")
    parser.add_argument("--config", type=Path, default=ROOT / "models" / "thread_robot.toml")
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--first-port", type=int, default=thread_run.PORTS[0])
    parser.add_argument("--last-port", type=int, default=thread_run.PORTS[1])
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    records = runlog.read(args.reference)
    ref = robot_signals(records)
    if args.trace_out:
        export_trace(ref, args.trace_out)
    text = args.scenario.read_text(encoding="utf-8")
    spec = tomllib.loads(text)
    prior = prior_values(spec)
    prior_text = substitute(text, prior)
    sim_prior = simulate(prior_text, "prior", args.seed, args.out, args)
    fitted = {**prior}
    sel = (ref["surface_t"] >= WINDOW_S[0]) & (ref["surface_t"] <= WINDOW_S[1])
    fitted.update(fit_motion(ref["surface_t"][sel], ref["surface"][sel]))
    fitted.update(fit_tissue(ref["insertions"], prior))
    fitted_text = substitute(text, fitted)
    sim_fit = simulate(fitted_text, "fitted", args.seed, args.out, args)
    before = {**motion_metrics(ref, sim_prior), **force_metrics(ref, sim_prior)}
    after = {**motion_metrics(ref, sim_fit), **force_metrics(ref, sim_fit)}
    hidden = {}
    run = runlog.by_channel(records, "/thread/run")
    if run:
        hidden = {k: v for k, v in run[0].params.items() if k in fitted}
    result = {"before": before, "after": after, "fitted": fitted, "prior": prior, "hidden": hidden}
    (args.out / "correlation.json").write_text(json.dumps(result, indent=2) + "\n")
    params = ["| Parameter | Prior (mid of range) | Fitted | Hidden (simulated bench only) |", "|---|---|---|---|"]
    for key in sorted(set(fitted) & set(prior)):
        if isinstance(fitted[key], list):
            continue
        h = hidden.get(key)
        params.append(f"| {key} | {prior[key]:.4g} | {fitted[key]:.4g} | {'-' if h is None else f'{h:.4g}'} |")
    md = ("## Correlation with the reference\n\n" + table(before, after) + "\n## Parameters\n\n"
          + "\n".join(params) + "\n")
    (args.out / "correlation.md").write_text(md, encoding="utf-8")
    print(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
