"""Replays a battery-swap run from its JSON-lines log: the cell in MuJoCo beside a status panel, as a GIF and an MP4.

    python tools/swap_replay.py out/swap/1/run.jsonl     writes replay.gif and replay.mp4 next to the log

The log holds the lines of `swap --live` (hello, state, event), as `swap --log-jsonl` writes them. The panel shows the
step, the latch button travel and state, both batteries' charge and the checks; an inset zooms on the latch button while
it is pressed and when it ticks back into the notch.
"""

import argparse
import bisect
import json
import math
import re
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import live
import look

WIDTH, HEIGHT = 960, 544  # multiples of 16 for the MP4 encoder
VIEW_W = 640
PANEL_W = WIDTH - VIEW_W
INSET_W, INSET_H = 256, 192
GIF_COLOURS = 127  # and one more, transparent: a pixel that did not change since the last frame
PRESSED_MM = 0.15  # button travel that opens the inset
LEAD_S = 3.0  # longest press shown before the latch changes
AFTER_S = 1.2  # inset stays this long after the latch changes
MP4_SPEED, MP4_SLOW = 2.0, 0.5  # the MP4 has no size budget: it plays slower than the GIF
BG, CARD, LINE = (22, 26, 31), (30, 35, 42), (48, 54, 62)
INK, INK2, INK3 = (236, 238, 241), (160, 168, 177), (112, 120, 130)
GOOD, WARN, BAD, ACCENT = (10, 172, 35), (251, 179, 21), (220, 60, 61), (51, 140, 237)
BATTERY_COLOURS = [(210, 142, 5), (0, 168, 136)]


def frame_times(t0: float, t1: float, fps: float, speed: float, slow=None) -> list[float]:
    """Sim times of the frames: fps frames per second of video, speed sim seconds per second of video,
    and slow sim seconds per second of video while slow_at(t) holds (slow = (slow speed, slow_at))."""
    out, t = [], t0
    while t < t1:
        out.append(t)
        t += (slow[0] if slow and slow[1](t) else speed) / fps
    return out + [t1]


def at(states, times, t):
    """The last state at or before sim time t."""
    return states[max(bisect.bisect_right(times, t) - 1, 0)]


def latch_changes(states) -> list[tuple[float, bool]]:
    """(sim time, latched) each time the latch changes."""
    out, last = [], states[0].get("latched")
    for s in states:
        if s.get("latched") != last:
            last = s.get("latched")
            out.append((s["t"], last))
    return out


def button_windows(states) -> list[tuple[float, float, str]]:
    """(start, end, reason) of the inset: each press up to the latch change (at most LEAD_S), then AFTER_S after
    each change ("released" or "tick")."""
    changes = latch_changes(states)
    presses, up = [], None
    for s in states:
        pressed = s.get("button_travel_mm", 0.0) > PRESSED_MM
        if pressed and up is None:
            up = s["t"]
        elif not pressed and up is not None:
            presses.append((up, s["t"]))
            up = None
    if up is not None:
        presses.append((up, states[-1]["t"]))
    out = []
    for up, down in presses:
        change = min((when for when, _ in changes if when >= up), default=math.inf)
        out.append((up, min(down, up + LEAD_S, change), "pressed"))
    out += [(when, when + AFTER_S, "tick" if latched else "released") for when, latched in changes]
    return sorted(out)


def inset_reason(windows, t) -> str:
    """Why the button inset shows at sim time t ("pressed", "released", "tick"), or ""; a latch change wins."""
    hits = [reason for start, end, reason in windows if start <= t < end]
    return next((r for r in hits if r != "pressed"), hits[0] if hits else "")


def font(size: int, bold: bool = False):
    """DejaVu Sans from matplotlib's data, else Pillow's own font."""
    try:
        import matplotlib

        name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
        return ImageFont.truetype(str(Path(matplotlib.get_data_path()) / "fonts" / "ttf" / name), size)
    except (ImportError, OSError):
        return ImageFont.load_default(size)


def pretty(name: str) -> str:
    """A name to read: spaces for underscores, without a unit suffix."""
    return re.sub(r"(_(per|mm|n|nm|pct|kg|deg|m|s))+$", "", name, flags=re.IGNORECASE).replace("_", " ")


class Panel:
    """The status column beside the 3D view."""

    def __init__(self, hello, states, events=()):
        self.hello = hello
        self.steps = hello.get("steps", [])
        self.limits = hello.get("checks", {})
        self.done_t = next((e["t"] for e in events if e.get("text", "").startswith("sequence done")), None)
        self.stop = next(((e["t"], e["text"]) for e in events if e.get("text", "").startswith("safe stop")), None)
        th = live.thresholds(hello)
        self.release = next((v for k, v in th.items() if "release" in k), None)
        self.latch = next((v for k, v in th.items() if "latch" in k and "release" not in k), None)
        self.starts = {}
        self.first_fail = {}
        for s in states:
            self.starts.setdefault(s.get("step_index"), s["t"])
            for name, c in s.get("checks", {}).items():
                if not c.get("ok", True):
                    self.first_fail.setdefault(name, s["t"])
        self.f = {k: font(size, bold) for k, size, bold in
                  (("title", 17, True), ("head", 11, True), ("text", 13, False), ("bold", 13, True),
                   ("small", 11, False), ("big", 20, True))}

    def section(self, d, y, title) -> int:
        d.text((16, y), title.upper(), font=self.f["head"], fill=INK3)
        return y + 18

    def bar(self, d, x, y, w, frac, colour, h=8):
        d.rounded_rectangle((x, y, x + w, y + h), radius=h // 2, fill=LINE)
        if frac > 0:
            d.rounded_rectangle((x, y, x + max(h, w * min(frac, 1.0)), y + h), radius=h // 2, fill=colour)

    def image(self, state, t) -> np.ndarray:
        img = Image.new("RGB", (PANEL_W, HEIGHT), BG)
        d = ImageDraw.Draw(img)
        d.text((16, 12), "Battery swap", font=self.f["title"], fill=INK)
        d.text((PANEL_W - 16, 14), f"t = {t:5.1f} s", font=self.f["text"], fill=INK2, anchor="ra")
        y = self.section(d, 42, "Sequence")
        y = self.sequence(d, y, state, t)
        y = self.section(d, y + 8, "Latch button")
        y = self.button(d, y, state)
        y = self.section(d, y + 8, "Batteries")
        y = self.batteries(d, y, state)
        y = self.section(d, y + 8, "Checks")
        self.checks(d, y, state, t)
        return np.asarray(img)

    def sequence(self, d, y, state, t) -> int:
        done = self.done_t is not None and t >= self.done_t
        stopped = self.stop is not None and t >= self.stop[0]
        i = len(self.steps) if done else state.get("step_index", 0)
        row = min(19, (HEIGHT - 300) // max(1, len(self.steps)))
        for k, name in enumerate(self.steps):
            colour = GOOD if k < i else (BAD if stopped else ACCENT) if k == i else LINE
            if k == i:
                d.rounded_rectangle((10, y - 2, PANEL_W - 10, y + row - 3), radius=5, fill=CARD)
            d.ellipse((18, y + 3, 28, y + 13), fill=colour)
            d.text((36, y), pretty(name), font=self.f["bold" if k == i else "text"], fill=INK if k <= i else INK3)
            start, end = self.starts.get(k), self.starts.get(k + 1)
            if k < i and start is not None and end is not None:
                d.text((PANEL_W - 16, y), f"{end - start:.1f} s", font=self.f["small"], fill=INK2, anchor="ra")
            elif k == i and start is not None:
                shown = (self.stop[0] if stopped else t) - start
                d.text((PANEL_W - 16, y), f"{shown:.1f} s", font=self.f["small"], fill=INK, anchor="ra")
            elif k == len(self.steps) - 1 and done and start is not None:
                d.text((PANEL_W - 16, y), f"{self.done_t - start:.1f} s", font=self.f["small"], fill=INK2, anchor="ra")
            y += row
        if done or stopped:
            text, colour = ("sequence done", GOOD) if done else (self.stop[1], BAD)
            while d.textlength(text, font=self.f["bold"]) > PANEL_W - 52:
                text = text[:-2] + "…"
            d.text((36, y), text, font=self.f["bold"], fill=colour)
            y += row
        return y

    def button(self, d, y, state) -> int:
        travel = max(state.get("button_travel_mm", 0.0), 0.0)
        latched = state.get("latched")
        d.text((16, y), f"{travel:.2f} mm", font=self.f["big"], fill=INK)
        label, colour = ("locked", GOOD) if latched else ("open", WARN)
        w = d.textlength(label, font=self.f["bold"]) + 16
        d.rounded_rectangle((PANEL_W - 16 - w, y + 2, PANEL_W - 16, y + 22), radius=10, fill=colour)
        d.text((PANEL_W - 16 - w / 2, y + 12), label, font=self.f["bold"], fill=BG, anchor="mm")
        top = max(4.0, 1.3 * (self.release or 0.0))
        y += 30
        self.bar(d, 16, y, PANEL_W - 32, travel / top, WARN if travel > PRESSED_MM else INK3)
        for value, name, colour in ((self.release, "release", WARN), (self.latch, "latch", GOOD)):
            if value is not None:
                x = 16 + (PANEL_W - 32) * value / top
                d.line((x, y - 3, x, y + 11), fill=colour, width=2)
                d.text((x, y + 13), f"{name} {value:g}", font=self.f["small"], fill=INK2, anchor="ma")
        return y + 30

    def batteries(self, d, y, state) -> int:
        for k, (name, soc) in enumerate(sorted(state.get("soc", {}).items())):
            d.text((16, y), pretty(name), font=self.f["text"], fill=INK)
            d.text((PANEL_W - 16, y), f"{soc:.0f} %", font=self.f["bold"], fill=INK, anchor="ra")
            self.bar(d, 16, y + 19, PANEL_W - 32, soc / 100, BATTERY_COLOURS[k % 2])
            y += 34
        return y

    def checks(self, d, y, state, t) -> None:
        checks = state.get("checks", {})
        failing = [n for n, c in checks.items() if not c.get("ok", True)]
        earlier = [n for n, when in self.first_fail.items() if when <= t and n not in failing]
        if failing:
            summary, colour = f"{len(failing)} failing", BAD
        elif earlier:
            summary, colour = f"{len(earlier)} failed earlier", WARN
        else:
            summary, colour = f"all {len(checks)} within limits", GOOD
        d.text((16, y), summary, font=self.f["bold"], fill=colour)
        y += 20

        def fraction(item):
            name, c = item
            limit = self.limits.get(name, {}).get("limit")
            value = c.get("value")
            failed = not c.get("ok", True) or name in earlier
            return (failed, value / limit if isinstance(value, (int, float)) and limit else 0.0)

        for name, c in sorted(checks.items(), key=fraction, reverse=True):
            if y > HEIGHT - 18:
                break
            limit = self.limits.get(name, {})
            value = c.get("value")
            ok = c.get("ok", True)
            colour = BAD if not ok else WARN if name in earlier else GOOD
            d.ellipse((18, y + 4, 26, y + 12), fill=colour)
            d.text((34, y), pretty(name), font=self.f["small"], fill=INK if not ok else INK2)
            shown = f"{value:.3g}" if isinstance(value, (int, float)) and not isinstance(value, bool) else str(value)
            if isinstance(limit.get("limit"), (int, float)):
                shown += f" / {limit['limit']:g} {limit.get('unit', '')}".rstrip()
            d.text((PANEL_W - 16, y), shown, font=self.f["small"], fill=INK if not ok else INK2, anchor="ra")
            y += 17


def inset_frame(rgb: np.ndarray, reason: str, travel: float, fonts) -> np.ndarray:
    """The button close-up with a border and a caption."""
    img = Image.fromarray(rgb)
    d = ImageDraw.Draw(img)
    colour = GOOD if reason == "tick" else WARN
    d.rectangle((0, 0, INSET_W - 1, INSET_H - 1), outline=colour, width=3)
    caption = {"tick": "tick: latched", "released": "latch released"}.get(reason, f"pressed {travel:.2f} mm")
    w = d.textlength(caption, font=fonts["bold"]) + 14
    d.rectangle((3, INSET_H - 24, 3 + w, INSET_H - 4), fill=BG)
    d.text((10, INSET_H - 14), caption, font=fonts["bold"], fill=colour, anchor="lm")
    return np.asarray(img)


def render(log: Path, out: Path | None = None, fps: float = 10.0, speed: float = 6.0, slow: float = 1.0,
           mp4: bool = True) -> Path:
    """Writes replay.gif (and replay.mp4) for a JSON-lines log into out (default: the log's folder). The GIF plays
    speed sim seconds per second, slow ones while the latch button works; the MP4 plays MP4_SPEED and MP4_SLOW."""
    out = out or log.parent
    out.mkdir(parents=True, exist_ok=True)
    hello, states, events = live.read_log(log)
    times = [s["t"] for s in states]
    windows = button_windows(states)
    panel = Panel(hello, states, events)
    model, data = live.load_model(live.ROOT / hello["model"], VIEW_W, HEIGHT, "replay")
    looks = live.targets(model, hello["model"])
    main_cam, inset_cam = mujoco.MjvCamera(), mujoco.MjvCamera()
    with look.renderer(model, HEIGHT, VIEW_W) as view, look.renderer(model, INSET_H, INSET_W) as close:

        def frame(t):
            state = at(states, times, t)
            if len(state.get("qpos", ())) == model.nq:
                data.qpos[:] = state["qpos"]
            look.spin(model, *look.rotors(states, times, t))
            mujoco.mj_kinematics(model, data)
            mujoco.mj_camlight(model, data)  # places the lights too
            live.aim(main_cam, model, data, looks, "cell")
            view.update_scene(data, camera=main_cam)
            rgb = view.render().copy()
            reason = inset_reason(windows, t)
            if reason:
                live.aim(inset_cam, model, data, looks, "button")
                close.update_scene(data, camera=inset_cam)
                small = inset_frame(close.render(), reason, state.get("button_travel_mm", 0.0), panel.f)
                rgb[HEIGHT - INSET_H - 12:HEIGHT - 12, VIEW_W - INSET_W - 12:VIEW_W - 12] = small
            return np.hstack([rgb, panel.image(state, t)])

        working = lambda t: bool(inset_reason(windows, t))  # noqa: E731
        ts = frame_times(times[0], times[-1], fps, speed, (slow, working))
        pressed = windows[0][0] if windows else ts[len(ts) // 2]
        # one palette for every frame, from the start, a pressed button and the end: no flicker
        sample = np.vstack([frame(ts[0]), frame(pressed), frame(ts[-1])])
        palette = Image.fromarray(sample).quantize(colors=GIF_COLOURS)
        images, last = [], None
        for t in ts:
            index = np.asarray(Image.fromarray(frame(t)).quantize(palette=palette, dither=Image.Dither.NONE))
            delta = index.copy()
            if last is not None:
                delta[index == last] = GIF_COLOURS
            last = index
            images.append(gif_frame(delta, palette))
        if mp4:
            with imageio.get_writer(out / "replay.mp4", fps=fps, quality=7) as video:
                for t in frame_times(times[0], times[-1], fps, MP4_SPEED, (MP4_SLOW, working)):
                    video.append_data(frame(t))
    durations = [round(1000 / fps)] * (len(images) - 1) + [3000]
    gif = out / "replay.gif"
    images[0].save(gif, save_all=True, append_images=images[1:], duration=durations, loop=0, disposal=1,
                   transparency=GIF_COLOURS, optimize=False)
    return gif


def gif_frame(index: np.ndarray, palette: Image.Image) -> Image.Image:
    """A palette frame whose last colour is transparent."""
    img = Image.fromarray(index.astype(np.uint8), "P")
    img.putpalette(palette.getpalette()[:3 * GIF_COLOURS] + [0, 0, 0])
    img.info["transparency"] = GIF_COLOURS
    return img


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path, help="JSON-lines log of a swap run (swap --log-jsonl)")
    parser.add_argument("--out", type=Path, help="folder for replay.gif and replay.mp4 (default: the log's folder)")
    parser.add_argument("--fps", type=float, default=10.0, help="frames per second of video")
    parser.add_argument("--speed", type=float, default=6.0, help="sim seconds per second of the GIF")
    parser.add_argument("--slow", type=float, default=1.0, help="the same while the latch button works")
    parser.add_argument("--no-mp4", action="store_true", help="write the GIF only")
    args = parser.parse_args(argv)
    gif = render(args.log, args.out, fps=args.fps, speed=args.speed, slow=args.slow, mp4=not args.no_mp4)
    print(f"{gif} ({gif.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
