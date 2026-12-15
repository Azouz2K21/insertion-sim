import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("imageio")

from PIL import Image  # noqa: E402

import check  # noqa: E402
import replay  # noqa: E402
import runlog  # noqa: E402
import synth  # noqa: E402


class FakeRenderer:
    """Stands in for the offscreen renderer, which needs a display or a GPU context."""

    def __init__(self, model, height, width):
        self.shape = (height, width, 3)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def update_scene(self, data, camera):
        pass

    def render(self):
        return np.full(self.shape, 200, np.uint8)


def test_frame_times_cover_the_run_at_the_given_rate():
    assert replay.frame_times(1.0, fps=4, speed=1.0) == [0.0, 0.25, 0.5, 0.75, 1.0]
    assert replay.frame_times(1.1, fps=1, speed=2.0) == [0.0, 1.1]


def test_lookups_take_the_last_record_at_or_before_t():
    truths, times = ["a", "b", "c"], [0.0, 1.0, 2.0]
    assert [replay.at(truths, times, t) for t in (-1.0, 1.5, 9.0)] == ["a", "b", "c"]
    spans = [(0.0, 1.0, "Approach"), (1.0, 3.0, "Align")]
    assert replay.state_at(spans, 0.5) == "Approach" and replay.state_at(spans, 1.0) == "Align"


def test_pose_puts_the_arm_and_the_socket_where_the_log_says(tmp_path):
    synth.write_run(tmp_path / "run.mcap", duration_s=6.0)
    truth = runlog.by_channel(runlog.read(tmp_path / "run.mcap"), "/truth")[1000]
    model, data = replay.load_model()
    replay.pose(model, data, truth)
    assert [data.qpos[model.joint(name).qposadr[0]] for name in replay.ARM_JOINTS] == pytest.approx(list(truth.q))
    mouth = data.site("socket_mouth")
    assert mouth.xpos == pytest.approx(list(truth.socket_pose[:3]))
    assert mouth.xmat.reshape(3, 3)[:, 2] == pytest.approx(check.z_axis(truth.socket_pose[3:]))


def test_render_writes_a_gif_and_an_mp4_with_the_plot_beside_the_view(tmp_path, monkeypatch):
    monkeypatch.setattr(mujoco, "Renderer", FakeRenderer)
    synth.write_run(tmp_path / "run.mcap", duration_s=6.0)
    gif = replay.render(tmp_path, fps=2.0)
    with Image.open(gif) as image:
        assert image.size == (2 * replay.WIDTH, replay.HEIGHT) and image.n_frames == 13
    assert (tmp_path / "replay.mp4").stat().st_size > 0
