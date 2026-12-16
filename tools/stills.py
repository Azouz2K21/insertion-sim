"""High-resolution stills of a run at one moment: the cell, and the arm with each joint and its axis labelled.

    python tools/stills.py results/nominal/1 --time 4.0 --out docs/images
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import replay  # noqa: E402
import runlog  # noqa: E402

NAMES = ("J1 base", "J2 shoulder", "J3 elbow", "J4 wrist 1", "J5 wrist 2", "J6 wrist 3")
AXIS_RED, JOINT_YELLOW, TIP_GREEN = "#d62728", "#ffdd00", "#2ca02c"


class View:
    """One rendered camera view and the projection of world points into its pixels."""

    def __init__(self, model, data, lookat, distance, azimuth, elevation, size):
        width, height = size
        camera = mujoco.MjvCamera()
        camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = lookat, distance, azimuth, elevation
        with mujoco.Renderer(model, height, width) as renderer:
            renderer.update_scene(data, camera=camera)
            self.image = renderer.render()
            gl = renderer.scene.camera[0]
        self.pos, self.forward, self.up = np.array(gl.pos), np.array(gl.forward), np.array(gl.up)
        self.right = np.cross(self.forward, self.up)
        self.half_h, self.near, self.size = gl.frustum_top, gl.frustum_near, size

    def pixel(self, point):
        width, height = self.size
        v = np.asarray(point) - self.pos
        depth = v @ self.forward
        half_w = self.half_h * width / height
        return (width / 2 * (1 + (v @ self.right) * self.near / depth / half_w),
                height / 2 * (1 - (v @ self.up) * self.near / depth / self.half_h))


def label_joint(ax, view, anchor, axis, name, offset, arrow_m):
    u, v = view.pixel(anchor)
    u2, v2 = view.pixel(anchor + arrow_m * axis)
    ax.annotate("", xy=(u2, v2), xytext=(u, v),
                arrowprops=dict(arrowstyle="-|>", color=AXIS_RED, lw=2.5, mutation_scale=18))
    ax.plot(u, v, "o", ms=10, mfc=JOINT_YELLOW, mec="black", mew=1.5)
    ax.annotate(name, xy=(u, v), xytext=(u + offset[0], v + offset[1]), fontsize=14, weight="bold",
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="black"), arrowprops=dict(arrowstyle="-", lw=1.3))


def joints_figure(model, data, truth, out: Path) -> None:
    """Whole arm (J1-J3) beside a zoom on the wrist (J4-J6), each joint with the axis it turns about."""
    ids = [model.joint(name).id for name in replay.ARM_JOINTS]
    anchors = [data.xanchor[i].copy() for i in ids]
    axes = [data.xaxis[i].copy() for i in ids]
    tip = np.array(truth.tool_pose[:3])
    wrist = np.mean(anchors[3:], axis=0)
    size = (900, 760)
    whole = View(model, data, [-0.45, 0.3, 0.5], 2.5, -150, -12, size)
    zoom = View(model, data, 0.6 * wrist + 0.4 * tip, 1.05, -150, -15, size)
    fig, (left, right) = plt.subplots(1, 2, figsize=(2 * size[0] / 100, size[1] / 100 + 0.5), dpi=100)
    for ax, view, title in ((left, whole, "Whole arm"), (right, zoom, "Wrist, zoomed")):
        ax.imshow(view.image)
        ax.axis("off")
        ax.set_title(title, fontsize=15, weight="bold")
    for i, offset in ((0, (70, 30)), (1, (-230, -40)), (2, (-60, -110))):
        label_joint(left, whole, anchors[i], axes[i], NAMES[i], offset, 0.2)
    u, v = whole.pixel(wrist)
    left.add_patch(plt.Rectangle((u - 70, v - 60), 140, 120, fill=False, ec="#1f77b4", lw=2.5, ls="--"))
    left.text(u - 70, v - 70, "wrist: zoomed on the right", color="#1f77b4", fontsize=13, weight="bold")
    for i, offset in ((3, (-200, -110)), (4, (120, -120)), (5, (-220, 110))):
        label_joint(right, zoom, anchors[i], axes[i], NAMES[i], offset, 0.09)
    u, v = zoom.pixel(tip)
    right.plot(u, v, "o", ms=10, mfc=TIP_GREEN, mec="black")
    right.annotate("plug tip", xy=(u, v), xytext=(u + 40, v + 120), fontsize=13,
                   bbox=dict(boxstyle="round,pad=0.3", fc="#e8ffe8", ec="black"), arrowprops=dict(arrowstyle="-", lw=1.3))
    depth = truth.insertion_depth_m * 1000
    fig.text(0.01, 0.01, f"Yellow dot: the joint.  Red arrow: the axis it turns about.  "
             f"t = {truth.sim_time_ns / 1e9:.1f} s, plug {depth:.0f} mm into the socket.", fontsize=13)
    fig.subplots_adjust(left=0.01, right=0.99, top=0.93, bottom=0.06, wspace=0.03)
    fig.savefig(out)
    plt.close(fig)


def cell_still(model, data, truth, out: Path) -> None:
    """A three-quarter view of the whole cell: arm, gripper, payload and the socket on its sprung carrier."""
    lookat = 0.6 * np.array(truth.socket_pose[:3]) + 0.4 * np.array([0.0, 0.0, 0.45])
    view = View(model, data, lookat, 1.3, -62, -18, (1600, 1000))
    plt.imsave(out, view.image)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path, help="run folder with run.mcap")
    parser.add_argument("--time", type=float, default=4.0, help="sim time of the still (s)")
    parser.add_argument("--out", type=Path, default=Path("."), help="folder for cell.png and arm-joints.png")
    args = parser.parse_args(argv)
    truths = runlog.by_channel(runlog.read(args.run / "run.mcap"), "/truth")
    truth = min(truths, key=lambda m: abs(m.sim_time_ns / 1e9 - args.time))
    model, data = replay.load_model()
    model.vis.global_.offwidth, model.vis.global_.offheight = 1800, 1100
    replay.pose(model, data, truth)
    args.out.mkdir(parents=True, exist_ok=True)
    cell_still(model, data, truth, args.out / "cell.png")
    joints_figure(model, data, truth, args.out / "arm-joints.png")
    print(args.out / "cell.png", args.out / "arm-joints.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
