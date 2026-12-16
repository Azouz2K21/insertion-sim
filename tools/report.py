"""Static HTML report of one run (plots from its MCAP) or of a sweep (coverage and distributions), with PNG plots."""

import argparse
import html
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
STATE_COLOURS = {"Approach": "#9aa5b1", "Align": "#4c8bf5", "Insert": "#2e9d58", "Retract": "#e3a21a",
                 "Done": "#1d6b3a", "SafeStop": "#d64545"}
OUTCOME_COLOURS = {"success": "#dafbe1", "safe_abort": "#ddf4ff", "failure": "#ffebe9", "error": "#eaeef2"}
LABELS = {
    "outcome": "Outcome",
    "max_push_n": "Peak push (N)",
    "max_insert_time_s": "Insertion time (s)",
    "max_final_position_error_mm": "Final position error (mm)",
    "max_misalignment_deg": "Misalignment (deg)",
    "max_tracking_rms_mm": "Tracking error RMS (mm)",
    "max_tracking_max_mm": "Tracking error max (mm)",
    "max_seated_pull_n": "Seated pull (N)",
}
STYLE = """
body{font:15px/1.45 system-ui,"Segoe UI",Helvetica,Arial,sans-serif;color:#1f2328;background:#f6f8fa;margin:0}
main{max-width:1100px;margin:0 auto;padding:24px 36px 48px;background:#fff;min-height:100vh}
h1{font-size:26px;margin:0 0 4px}h2{font-size:18px;margin:28px 0 8px;border-bottom:1px solid #d0d7de;padding-bottom:4px}
.sub{color:#59636e;margin:0 0 12px}
.badge{display:inline-block;padding:1px 12px;border-radius:12px;color:#fff;font-size:15px;vertical-align:middle}
.badge.PASS{background:#1a7f37}.badge.FAIL{background:#cf222e}
table{border-collapse:collapse;margin:6px 0}th,td{border-bottom:1px solid #d0d7de;padding:5px 14px;text-align:left}
th{background:#f6f8fa;font-weight:600}td.num{text-align:right;font-variant-numeric:tabular-nums}
td.pass{color:#1a7f37;font-weight:600}td.FAIL{color:#cf222e;font-weight:600}
img{max-width:100%;border:1px solid #d0d7de;border-radius:6px}a{color:#0969da}
"""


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
        "depth_mm": [t.insertion_depth_m * 1000 for t in truths],
        "seat_mm": run.seat_depth_m * 1000,
        "tracking_mm": [check.lateral_m(t) * 1000 if state(t.sim_time_ns) in ("Align", "Insert") else math.nan
                        for t in truths],
        "states": states,
        "command_t": [r.log_time / 1e9 for r in commands],
        "command_qd": [list(r.msg.joint_velocity) for r in commands],
        "frame_t": [f.sim_time_ns / 1e9 for f in frames],
        "measured_qd": measured,
    }


def spans(s) -> list[tuple[float, float, str]]:
    """Controller states as (start, end, name) in sim seconds."""
    starts = [t for t, _ in s["states"]] + [s["t"][-1] if s["t"] else 0.0]
    return [(starts[i], starts[i + 1], name) for i, (_, name) in enumerate(s["states"])]


def telemetry_figure(s, criteria, figsize=(10, 7)):
    """Axial force, insertion depth, tracking error and controller state on one time axis; returns (fig, axes)."""
    fig, axes = plt.subplots(4, 1, figsize=figsize, sharex=True, height_ratios=[3, 3, 3, 1])
    force, depth, tracking, band = axes
    force.plot(s["t"], s["axial_force_n"], color="#1f2328", lw=1)
    if "max_push_n" in criteria:
        force.axhline(criteria["max_push_n"], color="#cf222e", ls="--", lw=1.2,
                      label=f"limit {criteria['max_push_n']:g} N")
    force.set_ylabel("axial force (N)")
    depth.plot(s["t"], s["depth_mm"], color="#0969da", lw=1.2)
    depth.axhline(s["seat_mm"], color="#1a7f37", ls="--", lw=1.2, label=f"seat {s['seat_mm']:.0f} mm")
    depth.set_ylabel("depth (mm)")
    tracking.plot(s["t"], s["tracking_mm"], color="#8250df", lw=1)
    limits = (("max_tracking_rms_mm", "#bf8700", "RMS limit"), ("max_tracking_max_mm", "#cf222e", "max"))
    for key, colour, name in limits:
        if key in criteria:
            tracking.axhline(criteria[key], color=colour, ls="--", lw=1.2, label=f"{name} {criteria[key]:g} mm")
    tracking.set_ylabel("tracking (mm)")
    for ax in (force, depth, tracking):
        ax.grid(alpha=0.3)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="upper left", fontsize=8, framealpha=0.8)
    total = s["t"][-1] if s["t"] else 1.0
    for start, end, name in spans(s):
        band.axvspan(start, end, color=STATE_COLOURS.get(name, "#6e7781"))
        if end - start > 0.06 * total:
            band.text((start + end) / 2, 0.5, name, ha="center", va="center", color="white", fontsize=8,
                      fontweight="bold")
    band.set(yticks=[], xlabel="sim time (s)", xlim=(0, total))
    fig.align_ylabels(axes)
    fig.tight_layout(h_pad=0.4)
    return fig, axes


def joints_figure(s):
    """Commanded and encoder-measured velocity of each joint."""
    fig, axes = plt.subplots(2, 3, figsize=(12, 5), sharex=True)
    for j, ax in enumerate(axes.flat):
        ax.plot(s["frame_t"], [v[j] for v in s["measured_qd"]], lw=1, label="measured (encoder)")
        ax.plot(s["command_t"], [v[j] if len(v) > j else math.nan for v in s["command_qd"]], lw=1, label="commanded")
        ax.set(title=f"joint {j}", ylabel="rad/s" if j % 3 == 0 else "", xlabel="sim time (s)" if j >= 3 else "")
        ax.grid(alpha=0.3)
    axes.flat[0].legend(fontsize=8)
    fig.tight_layout()
    return fig


def distributions_figure(summaries):
    """Each metric's value per run, one column per scenario, with the scenario's limit."""
    names = sorted({s["scenario"] for s in summaries})
    fig, axes = plt.subplots(2, 3, figsize=(12, 6))
    for ax, (limit, metric) in zip(axes.flat, check.LIMITS.items()):
        for x, name in enumerate(names):
            runs = [s for s in summaries if s["scenario"] == name]
            values = [v for v in (s.get("metrics", {}).get(metric) for s in runs) if v is not None]
            ax.plot([x] * len(values), values, "o", alpha=0.5, color="#0969da")
            criteria = runs[0].get("criteria", {})
            applies = criteria.get("outcome") != "safe_abort" or limit in check.ABORT_LIMITS
            bound = criteria.get(limit)
            if bound is not None and applies:
                ax.hlines(bound, x - 0.3, x + 0.3, color="#cf222e", lw=2)
        ax.set_title(LABELS[limit], fontsize=10)
        ax.set_xticks(range(len(names)), names, rotation=20, ha="right", fontsize=8)
        ax.set_xlim(-0.5, len(names) - 0.5)
        ax.grid(alpha=0.3)
    fig.suptitle("Metric per run (dots) and limit (red)")
    fig.tight_layout()
    return fig


def save(fig, path: Path) -> str:
    """Writes the figure as a PNG and returns its <img> tag with a path relative to the page."""
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return f'<p><img src="{path.name}" alt="{path.stem}"></p>'


def fmt(value) -> str:
    if value is None:
        return "-"
    return f"{value:.3f}" if isinstance(value, float) else str(value)


def cell(value) -> str:
    """A table cell: raw HTML if it is already a <td>, pass/FAIL coloured, numbers right-aligned."""
    if isinstance(value, str) and value.startswith("<td"):
        return value
    if value in ("pass", "FAIL"):
        return f'<td class="{value}">{value}</td>'
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return f'<td class="num">{fmt(value)}</td>'
    return f"<td>{html.escape(fmt(value))}</td>"


def table(rows, header=None) -> str:
    head = "<tr>" + "".join(f"<th>{html.escape(str(h))}</th>" for h in header) + "</tr>" if header else ""
    body = "".join("<tr>" + "".join(cell(c) for c in row) + "</tr>" for row in rows)
    return f"<table>{head}{body}</table>"


def verdict(ok) -> str:
    return "pass" if ok else "FAIL"


def page(title, body, ok=None) -> str:
    badge = "" if ok is None else f' <span class="badge {"PASS" if ok else "FAIL"}">{"PASS" if ok else "FAIL"}</span>'
    return f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>{html.escape(title)}</title>" \
           f"<style>{STYLE}</style></head><body><main><h1>{html.escape(title)}{badge}</h1>{body}</main></body></html>\n"


def criteria_rows(summary) -> list:
    """One row per criterion of the scenario: value, limit and result ('-' where it does not apply)."""
    criteria, checks, metrics = summary.get("criteria", {}), summary.get("checks", {}), summary.get("metrics", {})
    expected = criteria.get("outcome", "success")
    if criteria.get("expected_fault"):
        expected += f" ({criteria['expected_fault']})"
    rows = [[LABELS["outcome"], summary.get("outcome"), expected,
             verdict(checks["outcome"]) if "outcome" in checks else "-"]]
    for limit, metric in check.LIMITS.items():
        if limit in criteria:
            rows.append([LABELS[limit], metrics.get(metric), criteria[limit],
                         verdict(checks[limit]) if limit in checks else "-"])
    return rows


def run_facts(summary) -> list:
    return [["Final state", summary.get("final_state")], ["Fault named", summary.get("fault") or "-"],
            ["Sim time (s)", summary.get("sim_time_s")], ["Wall time (s)", summary.get("wall_time_s")],
            ["Real-time factor", summary.get("real_time_factor")],
            ["Determinism hash", summary.get("hash", "-")[:16]],
            ["Repeat run, same hash", verdict(summary["deterministic"]) if "deterministic" in summary else "-"]]


def run_page(folder: Path, back: bool = False) -> Path:
    """Writes folder/report.html with its PNGs for folder/run.mcap and folder/summary.json."""
    summary_path = folder / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    s = series(runlog.read(folder / "run.mcap"))
    fig, _ = telemetry_figure(s, summary.get("criteria", {}))
    body = '<p><a href="../../report.html">All runs</a></p>' if back else ""
    if "error" in summary:
        body += f"<p class='sub'>Error: {html.escape(summary['error'])}</p>"
    body += "<h2>Criteria</h2>" + table(criteria_rows(summary), ["criterion", "value", "limit", "result"])
    body += "<h2>Run</h2>" + table(run_facts(summary))
    if (folder / "replay.gif").exists():
        body += '<h2>Replay</h2><p><img src="replay.gif" alt="replay"></p>'
    body += "<h2>Telemetry</h2>" + save(fig, folder / "telemetry.png")
    body += "<h2>Joint velocity: commanded and measured</h2>" + save(joints_figure(s), folder / "joints.png")
    title = f"{summary.get('scenario', folder.name)}, seed {summary.get('seed', '')}"
    out = folder / "report.html"
    out.write_text(page(title, body, summary.get("passed") if summary else None), encoding="utf-8")
    return out


def coverage_table(rows) -> str:
    """Scenario and faults against outcomes; non-zero cells shaded by outcome."""
    head = "".join(f"<th>{h}</th>" for h in ("scenario", "faults", *sweep.OUTCOMES))
    body = ""
    for r in rows:
        counts = "".join(f'<td class="num" style="background:{OUTCOME_COLOURS[o] if r[o] else "none"}">{r[o]}</td>'
                         for o in sweep.OUTCOMES)
        body += f"<tr><td>{html.escape(r['scenario'])}</td><td>{html.escape(r['faults'])}</td>{counts}</tr>"
    return f"<table><tr>{head}</tr>{body}</table>"


def sweep_page(out_dir: Path, every_run: bool = False) -> Path:
    """Writes out_dir/report.html for every summary under it, with run pages for the failed runs (or all)."""
    summaries = sweep.load(out_dir)
    result = sweep.analyse(summaries)
    verdicts = table([[name, s["runs"], ", ".join(map(str, s["failed_seeds"])) or "-", s["push_p95_n"],
                       s["push_limit_n"], verdict(s["passed"])] for name, s in result["scenarios"].items()],
                     ["scenario", "runs", "failed seeds", "push p95 (N)", "push limit (N)", "verdict"])
    runs = []
    for s in summaries:
        folder = out_dir / s["scenario"] / str(s["seed"])
        if (every_run or not s.get("passed")) and (folder / "run.mcap").exists():
            run_page(folder, back=True)
        href = f"{s['scenario']}/{s['seed']}/report.html"
        link = f'<td><a href="{href}">report</a></td>' if (out_dir / href).exists() else "-"
        repeat = verdict(s["deterministic"]) if "deterministic" in s else "-"
        runs.append([s["scenario"], s["seed"], s.get("outcome", "error"), repeat, verdict(s.get("passed")), link])
    dist_rows = [[name, metric, d["n"], d["median"], d["p95"], d["max"]]
                 for name, metrics in result["distributions"].items() for metric, d in metrics.items()]
    body = f"<p class='sub'>{len(summaries)} runs of {len(result['scenarios'])} scenarios</p>"
    body += "<h2>Verdict</h2>" + verdicts
    body += "<h2>Runs</h2>" + table(runs, ["scenario", "seed", "outcome", "repeat, same hash", "result", "page"])
    body += "<h2>Coverage</h2>" + coverage_table(result["coverage"])
    body += "<h2>Distributions</h2>" + save(distributions_figure(summaries), out_dir / "distributions.png")
    body += table(dist_rows, ["scenario", "metric", "n", "median", "p95", "max"])
    out = out_dir / "report.html"
    out.write_text(page("Test results", body, result["passed"]), encoding="utf-8")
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
