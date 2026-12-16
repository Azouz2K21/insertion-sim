import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("imageio")

from PIL import Image  # noqa: E402

import live  # noqa: E402
import live_mock  # noqa: E402
import swap_replay  # noqa: E402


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


@pytest.fixture(scope="module")
def log(tmp_path_factory):
    folder = tmp_path_factory.mktemp("swap")
    live_mock.batch(1, folder, folder / "run.jsonl")
    return folder / "run.jsonl"


def test_frames_slow_down_while_the_button_works():
    assert swap_replay.frame_times(0.0, 1.0, fps=4, speed=1.0) == [0.0, 0.25, 0.5, 0.75, 1.0]
    ts = swap_replay.frame_times(0.0, 4.0, fps=10, speed=2.0, slow=(0.5, lambda t: 1.0 <= t < 2.0))
    gaps = [round(b - a, 6) for a, b in zip(ts, ts[1:])]
    assert gaps[0] == 0.2 and 0.05 in gaps and ts[-1] == 4.0


def test_the_inset_shows_a_press_up_to_the_latch_change_and_just_after_it():
    travel = {0.0: 0.0, 1.0: 1.0, 5.0: 2.5, 9.0: 2.0, 30.0: 0.0, 40.0: 0.0, 41.0: 1.0, 42.0: 0.0}
    latched = {0.0: True, 5.0: False, 41.0: True}
    states = [{"t": t, "button_travel_mm": mm, "latched": latched.get(t, None)} for t, mm in travel.items()]
    for s, prev in zip(states[1:], states):
        if s["latched"] is None:
            s["latched"] = prev["latched"]
    windows = swap_replay.button_windows(states)
    assert windows == [(1.0, 4.0, "pressed"), (5.0, 6.2, "released"), (41.0, 41.0, "pressed"), (41.0, 42.2, "tick")]
    reason = lambda t: swap_replay.inset_reason(windows, t)  # noqa: E731
    assert [reason(t) for t in (0.5, 2.0, 4.5, 5.5, 20.0, 41.5, 43.0)] == ["", "pressed", "", "released", "", "tick", ""]


def test_latch_changes_come_from_the_states(log):
    _, states, _ = live.read_log(log)
    changes = swap_replay.latch_changes(states)
    assert [latched for _, latched in changes] == [False, True]


def test_render_writes_a_small_gif_and_an_mp4_with_the_button_inset(log, monkeypatch):
    monkeypatch.setattr(mujoco, "Renderer", FakeRenderer)
    gif = swap_replay.render(log, fps=4, speed=8.0, slow=2.0)
    assert gif.stat().st_size < 2_000_000 and (log.parent / "replay.mp4").stat().st_size > 0
    _, states, _ = live.read_log(log)
    times = [s["t"] for s in states]
    windows = swap_replay.button_windows(states)
    ts = swap_replay.frame_times(times[0], times[-1], 4, 8.0, (2.0, lambda t: bool(swap_replay.inset_reason(windows, t))))
    im = Image.open(gif)
    assert im.size == (swap_replay.WIDTH, swap_replay.HEIGHT) and im.n_frames == len(ts)
    reasons = [swap_replay.inset_reason(windows, t) for t in ts]
    shown = next(i for i, r in enumerate(reasons) if r)
    im.seek(shown)
    x, y = swap_replay.VIEW_W - swap_replay.INSET_W - 11, swap_replay.HEIGHT - swap_replay.INSET_H - 11
    border = swap_replay.GOOD if reasons[shown] == "tick" else swap_replay.WARN
    assert np.abs(np.array(im.convert("RGB").getpixel((x, y))) - border).max() < 40
