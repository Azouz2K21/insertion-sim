"""Replay GIF of a thread-insertion run: side view of the moving tissue and the needle, with a micrometre inset.

    python tools/thread_replay.py out/thread/thread_nominal/1/run.mcap results/thread/replay.gif --insertions 2
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

import runlog  # noqa: E402

FRAME_S = 0.008  # sim time per frame
FPS = 20
NEEDLE_UM = 40.0
VIEW_UM = 2000.0  # half width of the side view
INSET_UM = 60.0  # half width of the inset


def load(path: Path) -> dict:
    """Truth, controller status, insertions and run parameters of a run."""
    records = runlog.read(path)
    run = runlog.by_channel(records, "/thread/run")[0]
    status = {r.log_time: r.msg.status for r in records if r.channel == "/thread/bus/command"}
    truths = runlog.by_channel(records, "/thread/truth")
    return {"run": run, "status": status, "truths": truths,
            "insertions": runlog.by_channel(records, "/thread/insertions")}


def windows(data, count: int) -> list[tuple[float, float]]:
    """Time spans around the first `count` insertions: from 0.25 s before contact to just after the needle is out."""
    return [(i.contact_s - 0.25, i.out_s + 0.12) for i in data["insertions"][:count]]


def frames(data, spans) -> list:
    """Truth samples (with the status of the same cycle) every FRAME_S inside the spans."""
    out, next_t = [], -1.0
    for tr in data["truths"]:
        t = tr.sim_time_ns / 1e9
        if any(a <= t <= b for a, b in spans) and t >= next_t and tr.sim_time_ns in data["status"]:
            out.append((tr, data["status"][tr.sim_time_ns]))
            next_t = t + FRAME_S
    return out


def build(data, spans, path: Path) -> int:
    run = data["run"]
    extent = run.params.get("dimple_extent_um", 150.0)
    targets = {t.id: t for t in run.targets}
    samples = frames(data, spans)
    fig = plt.figure(figsize=(8.0, 4.2), dpi=80)
    side = fig.add_axes([0.11, 0.13, 0.49, 0.74])
    inset = fig.add_axes([0.68, 0.13, 0.29, 0.74])
    title = fig.text(0.08, 0.93, "", fontsize=10)
    xs = np.linspace(-VIEW_UM, VIEW_UM, 400)
    xi = np.linspace(-INSET_UM, INSET_UM, 200)

    def draw(k):
        tr, st = samples[k]
        t = tr.sim_time_ns / 1e9
        s = tr.surface_um[2]
        x_n = tr.tip_um[0] - tr.surface_um[0]  # needle in the tissue frame
        u = tr.dimple_um if tr.contact != "free" else 0.0
        side.clear()
        inset.clear()
        surface = s - u * np.exp(-np.abs(xs - x_n) / extent)
        side.fill_between(xs, surface, -1400, color="#f3c4bd", lw=0)
        side.plot(xs, surface, color="#b0473a", lw=1.2)
        side.axhline(st.surface_ref_um, color="#8250df", lw=0.8, ls="--")
        for i in data["insertions"]:
            if i.released and i.release_s <= t:
                ax_, depth = i.anchor_um[0], i.anchor_um[2]
                side.plot([ax_, ax_], [s - depth, s], color="#0969da", lw=0.8)
                side.plot(ax_, s - depth, "o", color="#0969da", ms=3)
        tip = tr.tip_um[2]
        side.add_patch(plt.Rectangle((x_n - NEEDLE_UM / 2, tip), NEEDLE_UM, 1600, color="#57606a"))
        cur = targets.get(st.target)
        if cur is not None and st.state in ("Track", "Insert", "Release"):
            side.plot(cur.u_px, s - cur.depth_um, "x", color="#1a7f37", ms=6)
        side.set_xlim(-VIEW_UM, VIEW_UM)
        side.set_ylim(-1300, 700)
        side.set_xlabel("Across the patch (um, tissue frame)")
        side.set_ylabel("Height (um)")
        side.set_title("Side view: tissue (red), predicted surface (dashed), needle", fontsize=8)
        # inset: micrometres around the tip, heights relative to the undeformed surface
        local = -u * np.exp(-np.abs(xi) / extent)
        inset.fill_between(xi, local, -1200, color="#f3c4bd", lw=0)
        inset.plot(xi, local, color="#b0473a", lw=1.2)
        rel_tip = tip - s
        inset.add_patch(plt.Rectangle((-NEEDLE_UM / 2, rel_tip), NEEDLE_UM, 600, color="#57606a"))
        if tr.thread_on_needle:
            inset.plot([3, 3], [rel_tip, rel_tip + 600], color="#0969da", lw=1.5)
        if cur is not None and st.state in ("Track", "Insert", "Release"):
            inset.axhline(-cur.depth_um, color="#1a7f37", lw=0.8, ls=":")
        centre = min(max(rel_tip + 60, -900), 250)
        inset.set_xlim(-INSET_UM, INSET_UM)
        inset.set_ylim(centre - 180, centre + 180)
        inset.set_xlabel("um")
        inset.set_title("Inset at the tip (um): target depth dotted", fontsize=8)
        title.set_text(f"t = {t:6.3f} s   {st.state:<8}  depth {tr.tip_depth_um:5.0f} um   "
                       f"force {tr.needle_force_mn:4.2f} mN   ({1 / (FPS * FRAME_S):.1f}x slower than real time)")
        return []

    anim = FuncAnimation(fig, draw, frames=len(samples), blit=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    anim.save(path, writer=PillowWriter(fps=FPS))
    plt.close(fig)
    return len(samples)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mcap", type=Path)
    parser.add_argument("gif", type=Path)
    parser.add_argument("--insertions", type=int, default=2, help="how many insertions to show")
    args = parser.parse_args(argv)
    data = load(args.mcap)
    if not data["insertions"]:
        print("no insertion in this run", file=sys.stderr)
        return 1
    n = build(data, windows(data, args.insertions), args.gif)
    print(f"{args.gif}: {n} frames, {args.gif.stat().st_size / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
