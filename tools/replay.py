"""Replays a run from its MCAP: the arm and the moving socket in MuJoCo beside the telemetry, as a GIF and an MP4."""

import argparse
import bisect
import json
import math
import sys
from pathlib import Path

import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import report  # noqa: E402
import runlog  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models" / "cell.xml"
ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
              "wrist_3_joint")
WIDTH, HEIGHT = 512, 416  # each half of a frame; multiples of 16 for the MP4 encoder
GIF_COLOURS = 128


def load_model():
    """The cell with a sky, a floor and a light added for rendering; returns (model, data)."""
    spec = mujoco.MjSpec.from_file(str(MODEL))
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.97, 0.98, 1.0], rgb2=[0.75, 0.8, 0.86], width=256, height=256)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[10, 10, 0.05], rgba=[0.8, 0.82, 0.85, 1],
                            contype=0, conaffinity=0)
    spec.worldbody.add_light(pos=[1, -1, 3], dir=[-0.3, 0.3, -1], diffuse=[0.6, 0.6, 0.6], castshadow=0,
                             type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    model = spec.compile()
    return model, mujoco.MjData(model)


def pose(model, data, truth) -> None:
    """Arm at the logged joint angles, socket mouth at the logged pose (the anchor sits at the mouth)."""
    for name, q in zip(ARM_JOINTS, truth.q):
        data.qpos[model.joint(name).qposadr[0]] = q
    anchor = model.body("anchor").mocapid[0]
    data.mocap_pos[anchor] = truth.socket_pose[:3]
    data.mocap_quat[anchor] = truth.socket_pose[3:]
    mujoco.mj_forward(model, data)


def aim(camera, truth) -> None:
    """A fixed three-quarter view of the payload and the socket with the arm behind."""
    camera.lookat[:] = 0.7 * np.array(truth.socket_pose[:3]) + 0.3 * np.array([0.0, 0.0, 0.5])
    camera.distance = 1.45
    camera.azimuth = -60.0
    camera.elevation = -15.0


def at(truths, times, t):
    """The last truth record at or before sim time t (s)."""
    return truths[max(bisect.bisect_right(times, t) - 1, 0)]


def state_at(spans, t) -> str:
    """Controller state at sim time t from report.spans."""
    return next((name for start, _, name in reversed(spans) if start <= t), "")


def frame_times(t_end, fps, speed) -> list[float]:
    """Sim times of the frames: fps frames per wall second, speed sim seconds per wall second."""
    step = speed / fps
    return [min(i * step, t_end) for i in range(math.ceil(t_end / step) + 1)]


class Panel:
    """The run's telemetry figure with a cursor at the current time."""

    def __init__(self, s, criteria, name):
        with plt.rc_context({"font.size": 8}):
            self.fig, axes = report.telemetry_figure(s, criteria, figsize=(WIDTH / 100, HEIGHT / 100))
            self.fig.subplots_adjust(top=0.92)
        self.fig.set_dpi(100)
        self.cursors = [ax.axvline(0.0, color="#1f2328", lw=1.5) for ax in axes]
        self.title = self.fig.suptitle("", fontsize=10, fontweight="bold")
        self.name = name
        self.spans = report.spans(s)

    def image(self, t) -> np.ndarray:
        self.title.set_text(f"{self.name}   t = {t:5.2f} s   {state_at(self.spans, t)}")
        for cursor in self.cursors:
            cursor.set_xdata([t, t])
        self.fig.canvas.draw()
        return np.asarray(self.fig.canvas.buffer_rgba())[..., :3].copy()


def render(folder: Path, fps: float = 10.0, speed: float = 1.0, mp4: bool = True) -> Path:
    """Writes folder/replay.gif (and replay.mp4) for folder/run.mcap; criteria come from folder/summary.json."""
    records = runlog.read(folder / "run.mcap")
    summary_path = folder / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    run = runlog.by_channel(records, "/run")[0]
    truths = runlog.by_channel(records, "/truth")
    times = [t.sim_time_ns / 1e9 for t in truths]
    panel = Panel(report.series(records), summary.get("criteria", {}), summary.get("scenario", run.scenario))
    model, data = load_model()
    camera = mujoco.MjvCamera()
    aim(camera, truths[0])
    with mujoco.Renderer(model, HEIGHT, WIDTH) as renderer:

        def frame(t):
            pose(model, data, at(truths, times, t))
            renderer.update_scene(data, camera=camera)
            return np.hstack([renderer.render(), panel.image(t)])

        # one palette for all frames, from the first and the last: no flicker, small frame-to-frame changes
        sample = np.vstack([frame(0.0), frame(times[-1])])
        palette = Image.fromarray(sample).quantize(colors=GIF_COLOURS)
        video = imageio.get_writer(folder / "replay.mp4", fps=fps, quality=7) if mp4 else None
        images = []
        for t in frame_times(times[-1], fps, speed):
            rgb = frame(t)
            images.append(Image.fromarray(rgb).quantize(palette=palette, dither=Image.Dither.NONE))
            if video is not None:
                video.append_data(rgb)
        if video is not None:
            video.close()
    plt.close(panel.fig)
    durations = [round(1000 / fps)] * (len(images) - 1) + [2500]
    out = folder / "replay.gif"
    images[0].save(out, save_all=True, append_images=images[1:], duration=durations, loop=0)
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="run folder with run.mcap (and summary.json for the limits)")
    parser.add_argument("--fps", type=float, default=10.0, help="frames per second of the animation")
    parser.add_argument("--speed", type=float, default=1.0, help="sim seconds per second of animation")
    parser.add_argument("--no-mp4", action="store_true", help="write only the GIF")
    args = parser.parse_args(argv)
    out = render(args.folder, args.fps, args.speed, not args.no_mp4)
    print(f"{out} ({out.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
