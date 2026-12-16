"""Thread-insertion results: sweep, ablation and fault tables (Markdown, JSON) and plots from run summaries."""

import argparse
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import runlog  # noqa: E402
import thread_check  # noqa: E402

THREADS_PER_RUN = 6


def summaries(folder: Path) -> list[dict]:
    """Every summary.json under a scenario folder (one per seed)."""
    return [json.loads(p.read_text()) for p in sorted(Path(folder).glob("*/summary.json"))]


def quantile(values, q):
    if not values:
        return None
    v = sorted(values)
    return v[min(len(v) - 1, int(round(q * (len(v) - 1))))]


def mean(values):
    return sum(values) / len(values) if values else None


def aggregate(rows: list[dict]) -> dict:
    """Pass rate and per-thread metric distributions over a sweep."""
    placed = [t for s in rows for t in s.get("threads", []) if "depth_error_um" in t]
    punctured = [t for s in rows for t in s.get("threads", []) if t["punctured"]]
    out_of_tol = sum(s.get("metrics", {}).get("threads_out_of_tolerance", 0) for s in rows)
    depth = [abs(t["depth_error_um"]) for t in placed]
    lateral = [t["lateral_error_um"] for t in placed]
    rel = [abs(t["rel_speed_at_puncture_um_s"] - thread_check.INSERT_SPEED_UM_S) for t in punctured]
    surface = [abs(t["surface_speed_at_puncture_um_s"]) for t in punctured]
    outcomes = {}
    for s in rows:
        key = s.get("outcome", "error") + (f" ({s['fault']})" if s.get("fault") else "")
        outcomes[key] = outcomes.get(key, 0) + 1
    rate = [s["metrics"]["threads_per_min"] for s in rows if s.get("metrics", {}).get("threads_per_min")]
    requested = THREADS_PER_RUN * len(rows)
    return {
        "runs": len(rows),
        "passed": sum(bool(s["passed"]) for s in rows),
        "outcomes": outcomes,
        "threads_requested": requested,
        "threads_placed": len(placed),
        "threads_out_of_tolerance": out_of_tol,
        "failed_insertions": requested - len(placed) + out_of_tol,
        "depth_error_mean_um": mean([t["depth_error_um"] for t in placed]),
        "depth_error_abs_mean_um": mean(depth),
        "depth_error_p95_um": quantile(depth, 0.95),
        "depth_error_max_um": max(depth, default=None),
        "lateral_error_mean_um": mean(lateral),
        "lateral_error_p95_um": quantile(lateral, 0.95),
        "lateral_error_max_um": max(lateral, default=None),
        "vessel_clearance_min_um": min((t["vessel_clearance_um"] for t in placed), default=None),
        "speed_error_at_puncture_p95_um_s": quantile(rel, 0.95),
        "surface_speed_at_puncture_p95_um_s": quantile(surface, 0.95),
        "peak_force_p95_mn": quantile([t["peak_force_mn"] for t in punctured], 0.95),
        "dimple_p95_um": quantile([t["dimple_um"] for t in punctured], 0.95),
        "threads_per_min_mean": mean(rate),
        "tracking_rms_mean_um": mean([s["metrics"]["tracking_rms_um"] for s in rows
                                      if s.get("metrics", {}).get("tracking_rms_um") is not None]),
    }


def fmt(value, digits=1) -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return "-"
    return f"{value:.{digits}f}" if isinstance(value, float) else str(value)


def triple(a, name, first) -> str:
    return f"{fmt(a[f'{name}_{first}_um'])} / {fmt(a[f'{name}_p95_um'])} / {fmt(a[f'{name}_max_um'])}"


ABLATION_ROWS = [
    ("Runs passing all criteria", lambda a: f"{a['passed']} / {a['runs']}"),
    ("Threads placed (of requested)", lambda a: f"{a['threads_placed']} / {a['threads_requested']}"),
    ("Failed insertions (not placed or out of tolerance)", lambda a: str(a["failed_insertions"])),
    ("Depth error, mean signed (um)", lambda a: fmt(a["depth_error_mean_um"])),
    ("Depth error, mean / p95 / max abs (um)", lambda a: triple(a, "depth_error", "abs_mean")),
    ("Lateral error, mean / p95 / max (um)", lambda a: triple(a, "lateral_error", "mean")),
    ("Surface speed at puncture, p95 (um/s)", lambda a: fmt(a["surface_speed_at_puncture_p95_um_s"], 0)),
    ("Needle-surface speed error at puncture, p95 (um/s)", lambda a: fmt(a["speed_error_at_puncture_p95_um_s"], 0)),
    ("Closest placed thread to a vessel wall (um)", lambda a: fmt(a["vessel_clearance_min_um"])),
    ("Peak needle force, p95 (mN)", lambda a: fmt(a["peak_force_p95_mn"], 2)),
    ("Dimple depth at puncture, p95 (um)", lambda a: fmt(a["dimple_p95_um"], 0)),
    ("Tracking error RMS, mean (um)", lambda a: fmt(a["tracking_rms_mean_um"])),
    ("Threads per minute, mean", lambda a: fmt(a["threads_per_min_mean"])),
]


def ablation_table(aggregates: dict[str, dict]) -> str:
    names = list(aggregates)
    lines = ["| Metric | " + " | ".join(names) + " |", "|---" * (len(names) + 1) + "|"]
    for label, cell in ABLATION_ROWS:
        lines.append(f"| {label} | " + " | ".join(cell(aggregates[n]) for n in names) + " |")
    outcomes = sorted({k for a in aggregates.values() for k in a["outcomes"]})
    for key in outcomes:
        lines.append(f"| Runs ending {key} | " + " | ".join(str(aggregates[n]["outcomes"].get(key, 0)) for n in names)
                     + " |")
    return "\n".join(lines) + "\n"


def fault_rows(rows: list[dict]) -> list[dict]:
    out = []
    for s in rows:
        if not s.get("faults"):
            continue
        m = s.get("metrics", {})
        out.append({"scenario": s["scenario"], "injected": ", ".join(s["faults"]), "outcome": s.get("outcome"),
                    "named": s.get("fault") or ", ".join(s.get("skipped", [])), "detection_s": m.get("detection_s"),
                    "retract_s": m.get("retract_s"), "placed": m.get("threads_placed"), "passed": s["passed"]})
    return out


def fault_table(rows: list[dict]) -> str:
    lines = ["| Scenario | Injected | Outcome | Named | Detection (ms) | Needle out after detection (ms) | Placed | "
             "Result |", "|---" * 8 + "|"]
    ms = lambda v: "-" if v is None else f"{1000 * v:.0f}"  # noqa: E731
    for r in rows:
        lines.append(f"| {r['scenario']} | {r['injected']} | {r['outcome']} | {r['named']} | {ms(r['detection_s'])} | "
                     f"{ms(r['retract_s'])} | {r['placed']} | {'pass' if r['passed'] else 'FAIL'} |")
    return "\n".join(lines) + "\n"


def fault_sweep_table(folders: list[Path]) -> tuple[str, dict]:
    """Per fault scenario over its seeds: right outcome and name, detection and retract spread, failed checks."""
    lines = ["| Scenario | Runs | Passing all criteria | Right outcome and fault named | Detection min / median / max (ms) | "
             "Needle out after detection, max (ms) | Checks failed (runs) |", "|---" * 7 + "|"]
    data = {}
    for folder in folders:
        rows = summaries(folder)
        if not rows:
            continue
        crit = rows[0].get("criteria", {})
        named = sum(s.get("outcome") == crit.get("outcome") and (s.get("fault") == crit.get("expected_fault", "")
                                                                 or crit.get("expected_skip")) for s in rows)
        det = sorted(1000 * s["metrics"]["detection_s"] for s in rows if s["metrics"].get("detection_s") is not None)
        ret = [1000 * s["metrics"]["retract_s"] for s in rows if s["metrics"].get("retract_s") is not None]
        failed = {}
        for s in rows:
            for key, ok in s.get("checks", {}).items():
                if not ok:
                    failed[key] = failed.get(key, 0) + 1
        data[folder.name] = {"runs": len(rows), "passed": sum(bool(s["passed"]) for s in rows), "named": named,
                             "detection_ms": det, "retract_max_ms": max(ret, default=None), "failed": failed}
        spread = f"{det[0]:.0f} / {det[len(det) // 2]:.0f} / {det[-1]:.0f}" if det else "-"
        lines.append(f"| {folder.name} | {len(rows)} | {data[folder.name]['passed']} | {named} | {spread} | "
                     f"{fmt(max(ret, default=None), 0)} | "
                     + (", ".join(f"{k} ({v})" for k, v in sorted(failed.items())) or "-") + " |")
    return "\n".join(lines) + "\n", data


def distribution_figure(sweeps: dict[str, list[dict]]):
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    for name, rows in sweeps.items():
        placed = [t for s in rows for t in s.get("threads", []) if "depth_error_um" in t]
        axes[0].hist([t["depth_error_um"] for t in placed], bins=60, range=(-150, 150), histtype="step", lw=1.5,
                     label=name)
        axes[1].hist([t["lateral_error_um"] for t in placed], bins=60, range=(0, 30), histtype="step", lw=1.5,
                     label=name)
    axes[0].set_xlabel("Depth error at release (um, + = too deep)")
    axes[1].set_xlabel("Lateral error at release (um)")
    for ax in axes:
        ax.set_ylabel("Threads")
        ax.legend(title="compensation")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    return fig


def run_series(records) -> dict:
    """Time series of one run for the telemetry figure."""
    truths = runlog.by_channel(records, "/thread/truth")
    commands = {r.log_time: r.msg.status for r in records if r.channel == "/thread/bus/command"}
    s = {k: [] for k in ("t", "surface", "tip", "pred", "depth", "force", "state")}
    for tr in truths:
        st = commands.get(tr.sim_time_ns)
        if st is None:
            continue
        s["t"].append(tr.sim_time_ns / 1e9)
        s["surface"].append(tr.surface_um[2])
        s["tip"].append(tr.tip_um[2])
        s["pred"].append(st.surface_ref_um if st.state != "Acquire" else math.nan)
        s["depth"].append(tr.tip_depth_um)
        s["force"].append(tr.needle_force_mn)
        s["state"].append(st.state)
    return s


def telemetry_figure(s):
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
    axes[0].plot(s["t"], s["surface"], lw=1.2, label="tissue surface (true)")
    axes[0].plot(s["t"], s["pred"], lw=1.0, ls="--", label="surface the controller predicts")
    axes[0].plot(s["t"], s["tip"], lw=1.0, label="needle tip")
    axes[0].set_ylabel("Height (um)")
    axes[0].set_ylim(min(s["surface"]) - 900, max(s["surface"]) + 500)
    axes[0].legend(loc="lower left", fontsize=8, ncol=3)
    err = [p - q for p, q in zip(s["pred"], s["surface"])]
    axes[1].plot(s["t"], err, lw=0.8, color="#8250df")
    axes[1].set_ylabel("Prediction error (um)")
    axes[1].set_ylim(-40, 40)
    ax2 = axes[2]
    ax2.plot(s["t"], s["depth"], lw=1.0, color="#1a7f37", label="needle depth in tissue (um)")
    ax2.set_ylabel("Depth (um)")
    ax3 = ax2.twinx()
    ax3.plot(s["t"], s["force"], lw=0.8, color="#cf222e", label="needle force (mN)")
    ax3.set_ylabel("Force (mN)")
    ax2.set_xlabel("Time (s)")
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    return fig


def save(fig, path: Path) -> str:
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return path.name


def report(args) -> dict:
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    result = {}
    md = ["# Thread insertion results", ""]
    if args.run:
        run_dir = Path(args.run)
        s = json.loads((run_dir / "summary.json").read_text())
        result["run"] = {k: s.get(k) for k in ("scenario", "seed", "compensation", "outcome", "hash", "hash_repeat",
                                               "deterministic", "metrics", "threads", "passed")}
        md += [f"## Single run: {s['scenario']} seed {s['seed']} ({s['compensation']})", "",
               f"Outcome {s['outcome']}, determinism hash `{s.get('hash', '')[:12]}`"
               + (f", repeat `{s['hash_repeat'][:12]}`" if s.get("hash_repeat") else ""), "",
               "| Target | Depth error (um) | Lateral error (um) | Vessel clearance (um) | Peak force (mN) | "
               "Dimple (um) | Surface speed at puncture (um/s) |", "|---" * 7 + "|"]
        for t in s["threads"]:
            if "depth_error_um" in t:
                md.append(f"| {t['target']} | {t['depth_error_um']:.1f} | {t['lateral_error_um']:.1f} | "
                          f"{t['vessel_clearance_um']:.0f} | {t['peak_force_mn']:.2f} | {t['dimple_um']:.0f} | "
                          f"{t['surface_speed_at_puncture_um_s']:.0f} |")
        mcap = run_dir / "run.mcap"
        if mcap.exists():
            md += ["", f"![telemetry]({save(telemetry_figure(run_series(runlog.read(mcap))), out / 'telemetry.png')})"]
        md.append("")
    sweeps = {}
    for spec in args.sweep or []:
        name, folder = spec.split("=", 1)
        sweeps[name] = summaries(Path(folder))
    if sweeps:
        aggregates = {name: aggregate(rows) for name, rows in sweeps.items()}
        result["sweeps"] = aggregates
        md += ["## Sweep and ablation (same seeds, one column per motion compensation)", "", ablation_table(aggregates),
               f"![distributions]({save(distribution_figure(sweeps), out / 'distributions.png')})", ""]
    if args.faults:
        rows = fault_rows([s for folder in sorted(Path(args.faults).glob("thread_fault_*"))
                           for s in summaries(folder)])
        result["faults"] = rows
        md += ["## Faults (seed 1)", "", fault_table(rows)]
    if args.fault_sweep:
        table_md, data = fault_sweep_table(sorted(Path(args.fault_sweep).glob("thread_fault_*")))
        result["fault_sweep"] = data
        md += ["## Faults over seeds", "", table_md]
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8", newline="\n")
    (out / "report.md").write_text("\n".join(md) + "\n", encoding="utf-8", newline="\n")
    return result


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", help="run folder (summary.json, run.mcap) for the single-run table and plot")
    parser.add_argument("--sweep", action="append", help="NAME=FOLDER of a scenario sweep (one per compensation)")
    parser.add_argument("--faults", help="output folder holding thread_fault_* runs")
    parser.add_argument("--fault-sweep", help="output folder holding thread_fault_* runs over many seeds")
    parser.add_argument("--out", default="results/thread")
    args = parser.parse_args(argv)
    report(args)
    print((Path(args.out) / "report.md").read_text(encoding="utf-8"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
