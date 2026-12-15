"""Static HTML report of one run (plots from its MCAP) or of a sweep (coverage and distributions)."""

import argparse
import base64
import html
import io
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import check  # noqa: E402
import runlog  # noqa: E402
import sweep  # noqa: E402

STATES = ["Approach", "Align", "Insert", "Retract", "Done", "SafeStop"]
STYLE = "body{font-family:sans-serif;margin:2em}table{border-collapse:collapse}td,th{border:1px solid #ccc;" \
        "padding:3px 8px;text-align:right}.FAIL{color:#b00;font-weight:bold}"


def series(records) -> dict:
    """Time series for the plots: truth, controller states, commanded and encoder-measured joint velocity."""
    run = runlog.by_channel(records, "/run")[0]
    truths = runlog.by_channel(records, "/truth")
    commands = [r for r in records if r.channel == "/bus/command"]
    frames = runlog.by_channel(records, "/bus/sensors")
    state = check.state_lookup(records)
    states = []
    for r in commands:
        if not states or states[-1][1] != r.msg.status.state:
            states.append((r.log_time / 1e9, r.msg.status.state))
    scale = runlog.counts_per_rad() * run.control_period_s
    measured, previous = [], None
    for frame in frames:
        ok = not frame.frame_lost and all(e.valid for e in frame.encoders)
        if ok and previous is not None:
            measured.append([(e.counts - p.counts) / scale for e, p in zip(frame.encoders, previous.encoders)])
        else:
            measured.append([math.nan] * 6)
        previous = frame if ok else None
    return {
        "t": [t.sim_time_ns / 1e9 for t in truths],
        "axial_force_n": [t.axial_force_n for t in truths],
        "tracking_mm": [check.lateral_m(t) * 1000 if state(t.sim_time_ns) in ("Align", "Insert") else math.nan
                        for t in truths],
        "states": states,
        "command_t": [r.log_time / 1e9 for r in commands],
        "command_qd": [list(r.msg.joint_velocity) for r in commands],
        "frame_t": [f.sim_time_ns / 1e9 for f in frames],
        "measured_qd": measured,
    }


def png(fig) -> str:
    """An <img> tag with the figure inlined."""
    buffer = io.BytesIO()
    fig.savefig(buffer, format="png", dpi=90, bbox_inches="tight")
    plt.close(fig)
    return f'<img src="data:image/png;base64,{base64.b64encode(buffer.getvalue()).decode()}">'


def plots(s, criteria) -> list[str]:
    fig, ax = plt.subplots(figsize=(10, 3))
    ax.plot(s["t"], s["axial_force_n"])
    if "max_push_n" in criteria:
        ax.axhline(criteria["max_push_n"], color="r", ls="--", label="max push")
        ax.legend()
    ax.set(title="Axial contact force", xlabel="sim time (s)", ylabel="N")
    images = [png(fig)]
    fig, ax = plt.subplots(figsize=(10, 3))
    ax.plot(s["t"], s["tracking_mm"])
    for key in ("max_tracking_rms_mm", "max_tracking_max_mm"):
        if key in criteria:
            ax.axhline(criteria[key], ls="--", color="r" if key.endswith("max_mm") else "orange", label=key)
    ax.set(title="Tracking error during Align and Insert", xlabel="sim time (s)", ylabel="mm")
    images.append(png(fig))
    fig, ax = plt.subplots(figsize=(10, 2.5))
    times = [t for t, _ in s["states"]] + [s["t"][-1] if s["t"] else 0.0]
    levels = [STATES.index(name) if name in STATES else -1 for _, name in s["states"]]
    ax.step(times, levels + levels[-1:], where="post")
    ax.set(title="Controller state", xlabel="sim time (s)", yticks=range(len(STATES)), yticklabels=STATES)
    images.append(png(fig))
    fig, axes = plt.subplots(2, 3, figsize=(12, 5), sharex=True)
    for j, ax in enumerate(axes.flat):
        ax.plot(s["frame_t"], [v[j] for v in s["measured_qd"]], label="measured (encoder)")
        ax.plot(s["command_t"], [v[j] if len(v) > j else math.nan for v in s["command_qd"]], label="commanded")
        ax.set(title=f"joint {j}", ylabel="rad/s" if j % 3 == 0 else "", xlabel="sim time (s)" if j >= 3 else "")
    axes.flat[0].legend()
    fig.suptitle("Commanded and measured joint velocity")
    images.append(png(fig))
    return images


def cell(value) -> str:
    return '<td class="FAIL">FAIL</td>' if value == "FAIL" else f"<td>{html.escape(str(value))}</td>"


def table(rows, header) -> str:
    head = "".join(f"<th>{html.escape(str(h))}</th>" for h in header)
    body = "".join("<tr>" + "".join(cell(c) for c in row) + "</tr>" for row in rows)
    return f"<table><tr>{head}</tr>{body}</table>"


def fmt(value) -> str:
    return f"{value:.3f}" if isinstance(value, float) else str(value)


def page(title, body) -> str:
    return f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>{html.escape(title)}</title>" \
           f"<style>{STYLE}</style></head><body><h1>{html.escape(title)}</h1>{body}</body></html>\n"


def run_page(folder: Path) -> Path:
    """Writes folder/report.html for folder/run.mcap and folder/summary.json."""
    summary_path = folder / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    criteria = summary.get("criteria", {})
    keys = ("scenario", "seed", "outcome", "final_state", "fault", "wall_time_s", "real_time_factor", "hash")
    facts = table([[k, fmt(summary[k])] for k in keys if k in summary], ["", ""])
    rows = []
    for limit, metric in check.LIMITS.items():
        verdict = summary.get("checks", {}).get(limit)
        rows.append([metric, fmt(summary.get("metrics", {}).get(metric)), fmt(criteria.get(limit, "")),
                     "" if verdict is None else ("pass" if verdict else "FAIL")])
    images = plots(series(runlog.read(folder / "run.mcap")), criteria)
    title = f"{summary.get('scenario', folder.name)} seed {summary.get('seed', '')}"
    out = folder / "report.html"
    out.write_text(page(title, facts + "<h2>Metrics</h2>" + table(rows, ["metric", "value", "limit", "check"]) +
                        "<h2>Plots</h2>" + "<br>".join(images)), encoding="utf-8")
    return out


def sweep_page(out_dir: Path, every_run: bool = False) -> Path:
    """Writes out_dir/report.html for every summary under it, with run pages for the failed runs (or all)."""
    summaries = sweep.load(out_dir)
    result = sweep.analyse(summaries)
    verdicts = table([[name, s["runs"], s["failed_seeds"], fmt(s["push_p95_n"]), fmt(s["push_limit_n"]),
                       "pass" if s["passed"] else "FAIL"] for name, s in result["scenarios"].items()],
                     ["scenario", "runs", "failed seeds", "push p95 (N)", "push limit (N)", "verdict"])
    coverage = table([[r["scenario"], r["faults"], *(r[o] for o in sweep.OUTCOMES)] for r in result["coverage"]],
                     ["scenario", "faults", *sweep.OUTCOMES])
    dist_rows = [[name, metric, d["n"], fmt(d["median"]), fmt(d["p95"]), fmt(d["max"])]
                 for name, metrics in result["distributions"].items() for metric, d in metrics.items()]
    distributions = table(dist_rows, ["scenario", "metric", "n", "median", "p95", "max"])
    links = []
    for s in summaries:
        if (every_run or not s.get("passed")) and (out_dir / s["scenario"] / str(s["seed"]) / "run.mcap").exists():
            run_page(out_dir / s["scenario"] / str(s["seed"]))
            href = f"{s['scenario']}/{s['seed']}/report.html"
            verdict = "pass" if s.get("passed") else "FAIL"
            links.append(f'<li><a href="{href}">{html.escape(s["scenario"])} seed {s["seed"]}</a> {verdict}</li>')
    body = "<h2>Verdict</h2>" + verdicts + "<h2>Coverage</h2>" + coverage + "<h2>Distributions</h2>" + \
        distributions + "<h2>Runs</h2><ul>" + "".join(links) + "</ul>"
    out = out_dir / "report.html"
    out.write_text(page("Sweep", body), encoding="utf-8")
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="a run folder (run.mcap) or, with --sweep, the output folder")
    parser.add_argument("--sweep", action="store_true", help="report every run under the folder")
    parser.add_argument("--every-run", action="store_true", help="with --sweep: a page for each run, not only failed")
    args = parser.parse_args(argv)
    print(sweep_page(args.folder, args.every_run) if args.sweep else run_page(args.folder))
    return 0


if __name__ == "__main__":
    sys.exit(main())
