"""Runs as the robot saw them: contact force and depth from the bus channels only; prints the numbers, plots them."""

import argparse
import math
import sys
from pathlib import Path

import matplotlib
import numpy as np

import check
import runlog

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ZERO_S = 0.1  # the wrist sensor is zeroed on the end of Align: free space, insertion orientation
END_S = 0.1  # end values: mean over the end of the run
LEAD_S = 0.5  # plots start this long before Insert
COLORS = ("black", "tab:red", "tab:blue", "tab:green")


def signals(path) -> dict:
    """Time, state, push along the plug axis, side load across it and depth (tool target on the tracked socket axis)."""
    rows, command = [], None
    for r in runlog.read(path):
        if r.channel == "/bus/command":
            command = r.msg.status
        elif r.channel == "/bus/sensors" and command is not None and not r.msg.frame_lost and r.msg.target.valid:
            frame = r.msg
            target = np.array(command.tool_target[:3]) - np.array(frame.target.position)
            rows.append((frame.sim_time_ns / 1e9, command.state, command.fault, *frame.wrench.force,
                         target @ check.z_axis(frame.target.quat_wxyz)))
    t = np.array([row[0] for row in rows])
    state = [row[1] for row in rows]
    force = np.array([row[3:6] for row in rows])
    insert = t[state.index("Insert")]
    contact = force - force[(t >= insert - ZERO_S) & (t < insert)].mean(axis=0)
    return {"t": t, "state": state, "fault": rows[-1][2], "push": contact[:, 2],
            "side": np.hypot(contact[:, 0], contact[:, 1]), "depth": np.array([row[6] for row in rows])}


def numbers(s) -> dict:
    """Timing, peak and end forces and the final depth of one run."""
    t, end = s["t"], s["t"] >= s["t"][-1] - END_S
    inside = np.array([state in ("Insert", "Done") for state in s["state"]])
    first = {state: t[s["state"].index(state)] for state in ("Insert", "Done") if state in s["state"]}
    return {"insert_s": first["Insert"], "done_s": first.get("Done", math.nan), "end_s": t[-1],
            "end_state": s["state"][-1] + (f" ({s['fault']})" if s["fault"] else ""),
            "peak_push_n": s["push"][inside].max(), "peak_side_n": s["side"][inside].max(),
            "end_side_n": s["side"][end].mean(), "end_depth_mm": s["depth"][end].mean() * 1000}


def table(runs) -> str:
    """Markdown table of the numbers of each (label, numbers) run."""
    lines = ["| Run | Insert (s) | Done (s) | End (s) | End state | Peak push (N) | Peak side load (N) | "
             "End side load (N) | End depth (mm) |", "|---|---|---|---|---|---|---|---|---|"]
    for label, n in runs:
        lines.append(f"| {label} | {n['insert_s']:.2f} | {n['done_s']:.2f} | {n['end_s']:.2f} | {n['end_state']} | "
                     f"{n['peak_push_n']:.0f} | {n['peak_side_n']:.0f} | {n['end_side_n']:.0f} | "
                     f"{n['end_depth_mm']:.2f} |")
    return "\n".join(lines) + "\n"


def plot(runs, path, title) -> None:
    """Side load, push and depth against time, one line per (label, signals) run."""
    fig, axes = plt.subplots(3, 1, figsize=(8, 7.5), sharex=True)
    for (label, s), color in zip(runs, COLORS):
        k = s["t"] >= s["t"][s["state"].index("Insert")] - LEAD_S
        axes[0].plot(s["t"][k], s["side"][k], color=color, lw=0.8, label=label)
        axes[1].plot(s["t"][k], s["push"][k], color=color, lw=0.8)
        axes[2].plot(s["t"][k], s["depth"][k] * 1000, color=color, lw=0.8)
    for ax, name in zip(axes, ("side load (N)", "push along the axis (N)", "depth aimed at (mm)")):
        ax.set_ylabel(name)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper left", fontsize=8)
    axes[0].set_title(title, fontsize=10)
    axes[2].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", nargs=2, action="append", required=True, metavar=("LABEL", "MCAP"))
    parser.add_argument("--plot", type=Path, help="PNG to write")
    parser.add_argument("--title", default="Wrist sensor and depth as the robot measured them")
    args = parser.parse_args(argv)
    runs = [(label, signals(path)) for label, path in args.run]
    print(table([(label, numbers(s)) for label, s in runs]), end="")
    if args.plot:
        plot(runs, args.plot, args.title)
    return 0


if __name__ == "__main__":
    sys.exit(main())
