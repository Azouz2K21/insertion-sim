"""Close-camera video of the two-arm battery swap from its JSON-lines log, rendered with the look of tools/look.py.

    python tools/swap_video.py out/swap/1/run.jsonl                         writes results/swap/two-arm-swap.mp4
    python tools/swap_video.py LOG --out clip.mp4 --stills 27,72            PNG stills at those sim times instead

The camera follows each step of the sequence (it eases from one framing to the next), the clip slows to real time
around the latch release and the tick, and an overlay names the step, both batteries' charge and the latch button.
"""

import argparse
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import live
import look

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "swap" / "two-arm-swap.mp4"
W, H = 1920, 1080
FPS, FAST = 30, 3.0  # frames per second; sim seconds per video second outside the slow windows
CRF = 27  # x264 quality: lower is sharper and bigger
STEP_TEXT = {
    "pick_drone": "Arm A picks up the drone",
    "carry_to_swap": "Arm A carries it to the swap station",
    "remove_battery": "Arm B presses the latch button and slides the battery out",
    "place_depleted": "Arm B puts the used battery on charge",
    "take_charged": "Arm B takes the charged battery",
    "insert_battery": "Arm B slides it in until the button ticks",
    "move_to_pad": "Arm A sets the drone on the pad",
    "takeoff": "Takeoff",
}
# camera per step: lookat, distance, azimuth, elevation
WIDE = ((0.93, -0.05, 0.75), 3.1, 90, -24)
CAM = {
    "pick_drone": ((0.55, -0.45, 0.85), 2.3, 90, -22),
    "carry_to_swap": ((0.85, -0.1, 0.9), 2.3, 90, -20),
    "remove_battery": ((1.02, 0.03, 0.97), 1.05, 60, -38),
    "place_depleted": ((1.25, -0.35, 0.9), 1.9, 100, -26),
    "take_charged": ((1.25, -0.35, 0.9), 1.9, 100, -26),
    "insert_battery": ((1.02, 0.03, 0.97), 1.05, 60, -38),
    "move_to_pad": ((0.75, 0.35, 0.85), 2.5, 90, -22),
    "takeoff": ((0.7, 0.8, 1.25), 2.6, 90, -12),
}
BATTERIES = [("battery_1", (230, 150, 20)), ("battery_2", (20, 180, 130))]


def font(size: int, bold: bool = False):
    """Segoe UI where it exists, else DejaVu Sans from matplotlib, else Pillow's own font."""
    for path in (Path(r"C:\Windows\Fonts") / ("segoeuib.ttf" if bold else "segoeui.ttf"),):
        if path.exists():
            return ImageFont.truetype(str(path), size)
    try:
        import matplotlib

        name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
        return ImageFont.truetype(str(Path(matplotlib.get_data_path()) / "fonts" / "ttf" / name), size)
    except (ImportError, OSError):
        return ImageFont.load_default(size)


class Overlay:
    """Step title, sim time, battery charge, latch button and the event note, laid out for 1280 x 720 and scaled."""

    def __init__(self, n_steps: int, width: int = W, height: int = H):
        self.n, self.w, self.h, self.k = n_steps, width, height, width / 1280
        self.fonts = {}

    def f(self, size: int, bold: bool = False):
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = font(round(size * self.k), bold)
        return self.fonts[key]

    def __call__(self, img: np.ndarray, s: dict, note: str) -> np.ndarray:
        k, w, h = self.k, self.w, self.h
        im = Image.fromarray(img)
        d = ImageDraw.Draw(im, "RGBA")

        def box(x0, y0, x1, y1, fill):
            d.rounded_rectangle(tuple(round(v * k) for v in (x0, y0, x1, y1)), round(10 * k), fill=fill)

        def text(x, y, value, size, colour, bold=False):
            d.text((round(x * k), round(y * k)), value, font=self.f(size, bold), fill=colour)

        title = STEP_TEXT.get(s.get("step"), str(s.get("step", "")).replace("_", " "))
        bw = max(560, int(d.textlength(title, font=self.f(28, True)) / k) + 40)
        box(20, 20, 20 + bw, 112, (12, 16, 22, 200))
        text(36, 28, f"Step {min(s.get('step_index', 0) + 1, self.n)}/{self.n}", 20, (170, 180, 190))
        text(36, 54, title, 28, (255, 255, 255), True)
        text(bw - 70, 28, f"{s['t']:6.1f} s", 20, (170, 180, 190))
        right = w / k
        box(right - 300, 20, right - 20, 150, (12, 16, 22, 200))
        text(right - 284, 28, "Battery charge", 18, (170, 180, 190))
        for i, (name, colour) in enumerate(BATTERIES):
            y = 60 + i * 42
            soc = s.get("soc", {}).get(name, 0.0)
            text(right - 284, y, f"battery {i + 1}", 18, (230, 230, 230))
            text(right - 90, y, f"{soc:4.0f} %", 18, (230, 230, 230), True)
            d.rounded_rectangle(tuple(round(v * k) for v in (right - 284, y + 26, right - 36, y + 32)), round(3 * k),
                                fill=(60, 66, 74))
            d.rounded_rectangle(tuple(round(v * k) for v in (right - 284, y + 26, right - 284 + 248 * soc / 100, y + 32)),
                                round(3 * k), fill=colour)
        bottom = h / k
        latch = "locked" if s.get("latched") else "open"
        box(20, bottom - 70, 480, bottom - 20, (12, 16, 22, 200))
        text(36, bottom - 62, f"Latch button {max(s.get('button_travel_mm', 0.0), 0):4.2f} mm   latch {latch}", 22,
             (255, 255, 255))
        if note:
            tw = d.textlength(note, font=self.f(30, True)) / k
            box((right - tw) / 2 - 18, bottom - 80, (right + tw) / 2 + 18, bottom - 24, (20, 140, 60, 230))
            text((right - tw) / 2, bottom - 76, note, 30, (255, 255, 255), True)
        return np.asarray(im)


def render(log: Path, out: Path = OUT, stills=None, width: int = W, height: int = H) -> list[Path]:
    """Writes the video to out, or with stills (sim times) PNGs named after out; returns the files written."""
    hello, states, events = live.read_log(log)
    model, data = look.load(ROOT / hello["model"], width, height)
    times = np.array([s["t"] for s in states])
    press = [e["t"] for e in events if "latch released" in e["text"]]
    tick = [e["t"] for e in events if "engaged" in e["text"] or "latched" in e["text"]]
    notes = ([(t, t + 2.5, "button pressed: latch released") for t in press[:1]]
             + [(t, t + 3.0, "tick: battery latched") for t in tick[:1]])
    slow = [(t - 2.0, t + 2.5) for t in press[:1] + tick[:1]]
    overlay = Overlay(len(hello["steps"]), width, height)
    out.parent.mkdir(parents=True, exist_ok=True)
    plan = sorted(stills) if stills else None
    written = []
    writer = None if plan is not None else imageio.get_writer(
        out, fps=FPS, codec="libx264", quality=None, macro_block_size=8,
        ffmpeg_params=["-crf", str(CRF), "-preset", "slow", "-movflags", "+faststart"])
    cam = mujoco.MjvCamera()
    cur = np.array([*WIDE[0], *WIDE[1:]], float)
    t, first, end = 0.0, True, states[-1]["t"]
    with look.renderer(model, height, width) as r:
        while t <= end:
            s = states[min(int(np.searchsorted(times, t)), len(states) - 1)]
            target = CAM.get(s.get("step"), WIDE)
            goal = np.array([*target[0], *target[1:]], float)
            dt = (1.0 if any(a <= t <= b for a, b in slow) else FAST) / FPS
            cur = goal if first else cur + (goal - cur) * min(1.0, dt / 1.8)
            first = False
            if plan is not None:
                if not plan:
                    break
                if t + dt < plan[0]:
                    t += dt
                    continue
            data.qpos[:] = s["qpos"]
            look.spin(model, *look.rotors(states, times, s["t"]))
            mujoco.mj_forward(model, data)
            cam.lookat[:] = cur[:3]
            cam.distance, cam.azimuth, cam.elevation = cur[3], cur[4], cur[5]
            r.update_scene(data, cam)
            note = next((n for a, b, n in notes if a <= s["t"] <= b), "")
            img = overlay(look.grade(r.render()), s, note)
            if plan is not None:
                path = out.parent / f"{out.stem}_{plan.pop(0):05.1f}.png"
                Image.fromarray(img).save(path)
                written.append(path)
            else:
                writer.append_data(img)
            t += dt
    if writer is not None:
        writer.close()
        written.append(out)
    return written


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path, help="JSON-lines log of a swap run (swap --log-jsonl)")
    parser.add_argument("--out", type=Path, default=OUT, help="video file (default: results/swap/two-arm-swap.mp4)")
    parser.add_argument("--stills", help="comma-separated sim times: write PNG stills there instead of the video")
    parser.add_argument("--size", default=f"{W}x{H}", help="frame size, WIDTHxHEIGHT (default 1920x1080)")
    args = parser.parse_args(argv)
    width, height = (int(v) for v in args.size.lower().split("x"))
    stills = [float(x) for x in args.stills.split(",")] if args.stills else None
    for path in render(args.log, args.out, stills, width, height):
        print(f"{path} ({path.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
