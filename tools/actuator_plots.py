"""Plots and a summary table of the actuator-level checks (crates/sim/tests/actuator_checks.rs), limits in red.

    python tools/actuator_plots.py                       runs the checks (cargo, release) and writes docs/images/actuator_*.png
    python tools/actuator_plots.py --data out/checks     uses CSV files the checks already wrote
"""

import argparse
import csv
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
NAMES = ["base", "shoulder", "elbow", "wrist 1", "wrist 2", "wrist 3"]
COLOURS = ["#1f6feb", "#2e9d58", "#8250df", "#bf8700", "#cf222e", "#57606a"]
BLUE = "#1f6feb"


def read(folder: Path, name: str) -> list[dict]:
    with open(folder / f"{name}.csv", newline="", encoding="utf-8") as f:
        return [{k: (float(v) if v not in ("", None) else None) for k, v in row.items()} for row in csv.DictReader(f)]


def run_checks(folder: Path) -> None:
    env = dict(os.environ, FIDELITY_CHECKS_OUT=str(folder))
    subprocess.run(["cargo", "test", "--release", "-p", "sim", "--test", "actuator_checks"], cwd=ROOT, env=env,
                   check=True)


def by_joint(rows, j):
    return [r for r in rows if int(r["joint"]) == j]


def plots(data: Path, images: Path) -> list[Path]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    images.mkdir(parents=True, exist_ok=True)
    joints = read(data, "joints")
    rated = [r["rated_nm"] for r in joints]
    paths = []

    def save(fig, name):
        fig.tight_layout()
        paths.append(images / name)
        fig.savefig(paths[-1], dpi=100)
        plt.close(fig)

    # Friction: model curve and what the current-based estimate reads at constant speed.
    rows = read(data, "friction")
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    for ax, j in zip(axes, sorted({int(r["joint"]) for r in rows})):
        model = [r for r in by_joint(rows, j) if r["estimate_nm"] is None]
        meas = [r for r in by_joint(rows, j) if r["estimate_nm"] is not None]
        ax.plot([r["speed_rad_s"] for r in model], [r["model_nm"] for r in model], color=BLUE, lw=1.2,
                label="model: Coulomb + Stribeck + viscous")
        ax.plot([r["speed_rad_s"] for r in meas], [r["estimate_nm"] for r in meas], "o", ms=4, color="black",
                label="drive's estimate at constant speed")
        peak = max(abs(r["model_nm"]) for r in model if abs(r["speed_rad_s"]) < 0.1)
        ax.axhline(peak, color="red", lw=1, ls="--", label=f"breakaway {peak:.1f} N m")
        ax.axhline(-peak, color="red", lw=1, ls="--")
        ax.set_xlabel("joint speed, rad/s")
        ax.set_ylabel("friction torque, N m")
        ax.set_title(f"{NAMES[j]}: friction at the joint output", fontsize=10)
        ax.legend(fontsize=8)
    save(fig, "actuator_friction.png")

    # Static stiffness: link deflection behind a held motor against the external torque.
    rows = read(data, "stiffness")
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    for ax, js in zip(axes, ([0, 1], [2], [3, 4, 5])):
        for j in js:
            r = by_joint(rows, j)
            ax.plot([x["torque_nm"] for x in r], [1000 * x["expected_rad"] for x in r], color=COLOURS[j], lw=1,
                    label=f"{NAMES[j]}: torque / K")
            ax.plot([x["torque_nm"] for x in r], [1000 * x["deflection_rad"] for x in r], "o", ms=4,
                    color=COLOURS[j], label=f"{NAMES[j]}: simulated")
        ax.axvline(rated[js[0]], color="red", lw=1, label=f"rated torque {rated[js[0]]:g} N m")
        ax.axvline(-rated[js[0]], color="red", lw=1)
        ax.set_xlabel("external torque on the link, N m")
        ax.set_ylabel("link deflection, mrad")
        ax.legend(fontsize=8)
    save(fig, "actuator_stiffness.png")

    # Speed steps and frequency response.
    steps, bode = read(data, "steps"), read(data, "bode")
    table = read(data, "step_table")
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.4))
    for j in range(6):
        r = by_joint(steps, j)
        axes[0].plot([1000 * x["time_s"] for x in r], [x["speed_rad_s"] for x in r], color=COLOURS[j], lw=1,
                     label=NAMES[j])
        b = by_joint(bode, j)
        bw = table[j]["bandwidth_hz"]
        axes[1].semilogx([x["frequency_hz"] for x in b], [x["gain_db"] for x in b], color=COLOURS[j], lw=1,
                         label=f"{NAMES[j]}: {bw:.0f} Hz")
    axes[0].axhline(0.1 * 1.02, color="red", lw=0.8, ls="--", label="2 % band")
    axes[0].axhline(0.1 * 0.98, color="red", lw=0.8, ls="--")
    axes[0].set_xlim(0, 300)
    axes[0].set_xlabel("time, ms")
    axes[0].set_ylabel("link speed, rad/s")
    axes[0].set_title("0.1 rad/s speed step (drive in position mode: the speed overshoots to win back the lag)",
                      fontsize=9)
    axes[0].legend(fontsize=8)
    axes[1].axhline(-3, color="red", lw=1, label="-3 dB")
    axes[1].axvline(15, color="red", lw=1, ls="--", label="checked bandwidth 15 Hz")
    axes[1].set_xlabel("frequency, Hz")
    axes[1].set_ylabel("link speed / speed command, dB")
    axes[1].set_title("frequency response about 0.2 rad/s (0.02 rad/s amplitude)", fontsize=9)
    axes[1].legend(fontsize=8)
    save(fig, "actuator_steps.png")

    # Torque-speed: full-torque acceleration against the voltage-limited line.
    rows = read(data, "torque_speed")
    speeds = read_speeds()
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    for ax, j in zip(axes, (1, 2, 4)):
        r = by_joint(rows, j)
        w = np.array([x["speed_rad_s"] for x in r])
        order = np.argsort(w)
        ax.plot(w[order], np.array([x["limit_nm"] for x in r])[order], color=BLUE, lw=1.2,
                label="limit: current, then voltage (back-EMF)")
        ax.plot(w[::8], np.array([x["torque_nm"] for x in r])[::8], ".", ms=3, color="black",
                label="drive's torque, accelerating flat out")
        ax.axhline(rated[j], color="red", lw=1, label=f"rated torque {rated[j]:g} N m")
        ax.axvline(speeds[j], color="red", lw=1, ls="--", label=f"rated max speed {speeds[j]:.2f} rad/s")
        ax.set_xlabel("joint speed, rad/s")
        ax.set_ylabel("joint torque, N m")
        ax.set_title(NAMES[j], fontsize=10)
        ax.legend(fontsize=8)
    save(fig, "actuator_torque_speed.png")

    # Gravity hold: motor current against the expected one, and the torque estimate's friction error.
    hold, trace = read(data, "gravity_hold"), read(data, "estimate_trace")
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.4))
    x = np.arange(6)
    axes[0].bar(x - 0.2, [r["expected_a"] for r in hold], 0.4, color=BLUE, label="load / (ratio x torque constant)")
    axes[0].bar(x + 0.2, [r["current_a"] for r in hold], 0.4, color="#57606a",
                yerr=[r["friction_band_a"] for r in hold], capsize=3, label="simulated, with the friction band")
    for k, r in enumerate(hold):
        axes[0].plot([k - 0.4, k + 0.4], [r["peak_a"]] * 2, color="red", lw=1.2,
                     label="current limit" if k == 0 else None)
    axes[0].set_xticks(x, NAMES, fontsize=8)
    axes[0].set_ylabel("motor current, A")
    axes[0].set_title("holding the arm's weight at the start pose", fontsize=10)
    axes[0].legend(fontsize=8)
    t = [r["time_s"] for r in trace]
    axes[1].plot(t, [r["gear_nm"] for r in trace], color=BLUE, lw=1, label="true gear torque")
    axes[1].plot(t, [r["estimate_nm"] for r in trace], color="black", lw=1, label="estimate from motor current")
    load, band = hold[1]["load_nm"], hold[1]["friction_band_a"] * hold[1]["load_nm"] / hold[1]["expected_a"]
    axes[1].axhline(load + band, color="red", lw=1, ls="--", label="load +- friction band")
    axes[1].axhline(load - band, color="red", lw=1, ls="--")
    axes[1].set_xlabel("time, s")
    axes[1].set_ylabel("shoulder torque, N m")
    axes[1].set_title("shoulder moving up and down at 0.05 rad/s under its load", fontsize=10)
    axes[1].legend(fontsize=8)
    save(fig, "actuator_gravity.png")
    return paths


def read_speeds() -> list[float]:
    import tomllib

    robot = tomllib.loads((ROOT / "models" / "robot.toml").read_text(encoding="utf-8"))
    return robot["arm"]["max_joint_speed_rad_s"]


def summary(data: Path) -> str:
    """Markdown table of the checks' numbers."""
    joints, steps, hold = read(data, "joints"), read(data, "step_table"), read(data, "gravity_hold")
    ts = read(data, "torque_speed")
    speeds = read_speeds()
    lines = ["| Joint | Link inertia, kg m^2 | Rise, ms | Overshoot, % | Settling, ms | Bandwidth, Hz | "
             "Torque at max speed, N m | Hold current, A (expected) |", "|" + "---|" * 8]
    for j in range(6):
        r = [x for x in by_joint(ts, j) if x["speed_rad_s"] >= speeds[j]]
        at = r[0]["torque_nm"] if r else float("nan")
        s, h = steps[j], hold[j]
        lines.append(f"| {NAMES[j]} | {joints[j]['inertia_kg_m2']:.2f} | {1000 * s['rise_s']:.1f} | "
                     f"{s['overshoot_pct']:.0f} | {1000 * s['settling_s']:.0f} | {s['bandwidth_hz']:.0f} | "
                     f"{at:.0f} | {h['current_a']:.2f} ({h['expected_a']:.2f}) |")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, help="folder with the checks' CSV files (default: run the checks)")
    ap.add_argument("--images", type=Path, default=ROOT / "docs" / "images")
    args = ap.parse_args(argv)
    with tempfile.TemporaryDirectory() as tmp:
        data = args.data or Path(tmp)
        if args.data is None:
            run_checks(data)
        for p in plots(data, args.images):
            print(p)
        print(summary(data))
    return 0


if __name__ == "__main__":
    sys.exit(main())
