"""Plots what the robot's wrist sensor felt against the true contact force, for one or more runs side by side."""

import argparse
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import runlog

STATE_COLORS = {"Approach": "#bbbbbb", "Align": "#88aabb", "Insert": "#99cc99", "Done": "#336633",
                "SafeStop": "#cc6666", "Retract": "#cccc66"}


def load(path) -> dict:
    """Per-frame time, true axial force, sensed axial force, relative plug speed, tip-to-seat distance and state."""
    records = runlog.read(path)
    run = runlog.by_channel(records, "/run")[0]
    truths = runlog.by_channel(records, "/truth")
    sensors = {s.sim_time_ns: s for s in runlog.by_channel(records, "/bus/sensors")}
    commands = [(r.log_time, r.msg.status.state) for r in records if r.channel == "/bus/command"]
    t = np.array([x.sim_time_ns for x in truths]) / 1e9
    depth = np.array([x.insertion_depth_m for x in truths])

    def sensed(x):
        frame = sensors.get(x.sim_time_ns)
        # Plug axes equal the flange axes, so force z is the push along the plug (robot.toml [tool]).
        return frame.wrench.force[2] if frame is not None and len(frame.wrench.force) == 3 else np.nan

    times = np.array([c[0] for c in commands]) / 1e9
    state = [commands[max(0, np.searchsorted(times, ti, side="right") - 1)][1] for ti in t]
    return {"t": t, "axial": np.array([x.axial_force_n for x in truths]), "sensed": np.array([sensed(x) for x in truths]),
            "speed_mm_s": 1000 * np.gradient(depth, t), "to_seat_mm": 1000 * (run.seat_depth_m - depth), "state": state}


def shade(ax, d, window):
    m = (d["t"] >= window[0]) & (d["t"] <= window[1])
    t, states = d["t"][m], np.array(d["state"])[m]
    start = 0
    for i in range(1, len(t) + 1):
        if i == len(t) or states[i] != states[start]:
            ax.axvspan(t[start], t[i - 1], color=STATE_COLORS.get(states[start], "#eeeeee"), alpha=0.15, lw=0)
            if t[i - 1] - t[start] > 0.15:
                ax.text((t[start] + t[i - 1]) / 2, 0.97, states[start], transform=ax.get_xaxis_transform(),
                        ha="center", va="top", fontsize=8, color="#333333")
            start = i


def plot(runs, labels, out, window):
    fig, axes = plt.subplots(3, len(runs), figsize=(6.2 * len(runs), 8), sharex=True, sharey="row", squeeze=False)
    for col, (d, label) in enumerate(zip(runs, labels)):
        m = (d["t"] >= window[0]) & (d["t"] <= window[1])
        t = d["t"][m]
        a = axes[0][col]
        a.plot(t, d["axial"][m], lw=1.2, label="true axial force on the payload")
        a.plot(t, d["sensed"][m], lw=0.8, alpha=0.8, label="wrist sensor, along the plug (what the robot feels)")
        a.axhline(0, color="k", lw=0.5)
        low = int(np.argmin(np.where(np.array(d["state"])[m] == "Done", d["axial"][m], np.inf)))
        a.annotate(f"{d['axial'][m][low]:.1f} N", (t[low], d["axial"][m][low]), xytext=(-60, -4),
                   textcoords="offset points", fontsize=9, arrowprops={"arrowstyle": "->"})
        a.set_title(label, fontsize=10)
        axes[1][col].plot(t, d["speed_mm_s"][m], lw=1)
        axes[1][col].axhline(0, color="k", lw=0.5)
        axes[2][col].plot(t, d["to_seat_mm"][m], lw=1)
        axes[2][col].axhline(0, color="k", lw=0.5)
        axes[2][col].set_xlabel("sim time (s)")
        for ax in axes[:, col]:
            shade(ax, d, window)
            ax.grid(alpha=0.3)
    axes[0][0].set_ylabel("axial force (N)\npush > 0, pull < 0")
    axes[1][0].set_ylabel("plug speed into the\nsocket, relative (mm/s)")
    axes[2][0].set_ylabel("plug tip to seat (mm)")
    axes[1][0].set_ylim(-3, 10)
    axes[2][0].set_ylim(-0.5, 5)
    axes[0][0].legend(fontsize=8, loc="lower left")
    fig.tight_layout()
    fig.savefig(out, dpi=90)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", help="run.mcap files")
    parser.add_argument("--labels", nargs="+", help="one title per run")
    parser.add_argument("--window", nargs=2, type=float, default=(5.0, 7.7), metavar=("FROM", "TO"))
    parser.add_argument("-o", "--out", required=True, help="PNG to write")
    args = parser.parse_args(argv)
    plot([load(p) for p in args.runs], args.labels or args.runs, args.out, args.window)
    return 0


if __name__ == "__main__":
    sys.exit(main())
