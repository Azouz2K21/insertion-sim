"""Live dashboard for the battery-swap cell: runs `swap --live` and serves its state, events and 3D view to a browser.

    python tools/live.py           build if needed, start swap --live, open http://127.0.0.1:8370
    python tools/live.py --mock    the same with the built-in mock of the protocol (tools/live_mock.py)

The page (tools/live/) gets the cell's lines over Server-Sent Events at /events, posts commands to /command (forwarded
to the cell's stdin) and shows /stream.mjpg, the cell rendered with MuJoCo at the latest qpos.
"""

import argparse
import contextlib
import json
import os
import queue
import shutil
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PAGE = Path(__file__).resolve().parent / "live"
MOCK = Path(__file__).resolve().parent / "live_mock.py"
PORTS = range(8370, 8380)
COMMANDS = ("set", "fault", "pause", "speed", "restart")
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".png": "image/png"}
BOUNDARY = "frame"
# camera presets: key, label, body or site names to look at (first found), offset from it (m), distance (m), azimuth, elevation (deg)
CAMERAS = [
    ("cell", "Whole cell", (), (0.0, 0.0, -0.1), 2.5, 112.0, -24.0),
    ("swap", "Swap station", ("drone",), (0.1, 0.0, 0.0), 1.0, 118.0, -18.0),
    ("button", "Latch button", ("drone_bay", "bay_seat", "button"), (0.03, 0.0, 0.0), 0.38, 96.0, -14.0),
    ("rack", "Charging rack", ("rack_view", "slot_1", "rack"), (0.0, 0.0, 0.0), 1.25, 135.0, -48.0),
    ("pad", "Landing pad", ("pad",), (0.0, 0.0, 0.55), 2.3, 25.0, -10.0),
]
# presets tuned for a model: key -> (names, offset, distance, azimuth, elevation)
CAMERA_TUNING = {
    "models/swap_cell.xml": {
        "cell": (("swap_drone",), (-0.05, 0.0, -0.35), 3.0, 105.0, -30.0),
        "swap": (("swap_drone",), (0.0, 0.0, 0.0), 1.3, -75.0, -22.0),
        "button": (("bay_seat",), (0.06, 0.0, 0.02), 0.3, 45.0, -28.0),
        "rack": (("slot_1",), (0.0, -0.08, 0.0), 0.7, 135.0, -40.0),
        "pad": (("pad_drone",), (0.0, 0.0, 0.25), 1.5, -70.0, -15.0),
    },
}


def sse(kind: str, data: str) -> bytes:
    """One Server-Sent Event: its type, then each line of data on its own data: line, then a blank line."""
    lines = data.split("\n")
    return (f"event: {kind}\n" + "".join(f"data: {line}\n" for line in lines) + "\n").encode()


def mjpeg_part(jpeg: bytes) -> bytes:
    """One part of a multipart/x-mixed-replace MJPEG stream."""
    head = f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n".encode()
    return head + jpeg + b"\r\n"


def describe(cmd: dict, hello: dict | None) -> str:
    """The event-log line for a command sent from the dashboard."""
    if "set" in cmd:
        params = (hello or {}).get("params", {})
        return ", ".join(f"set {k} = {v:g} {params.get(k, {}).get('unit', '')}".rstrip() if isinstance(v, (int, float))
                         else f"set {k} = {v}" for k, v in cmd["set"].items())
    if "fault" in cmd:
        return f"fault {cmd['fault']} {'on' if cmd.get('on', True) else 'off'}"
    if "pause" in cmd:
        return "pause" if cmd["pause"] else "resume"
    if "speed" in cmd:
        return f"sim speed {cmd['speed']:g}x"
    return "restart"


def check_command(cmd) -> None:
    """Raises ValueError unless cmd is one of the protocol's commands."""
    if not isinstance(cmd, dict) or sum(key in cmd for key in COMMANDS) != 1:
        raise ValueError("a command is a JSON object with exactly one of: " + ", ".join(COMMANDS))
    if "set" in cmd and not (isinstance(cmd["set"], dict) and cmd["set"]):
        raise ValueError('set takes an object of param values, e.g. {"set": {"gain": 1.2}}')
    if "fault" in cmd and not isinstance(cmd["fault"], str):
        raise ValueError('fault takes a name and on, e.g. {"fault": "button_jam", "on": true}')
    if "speed" in cmd and not isinstance(cmd["speed"], (int, float)):
        raise ValueError("speed takes a number")


# latch button thresholds of cells whose hello does not carry them (crates/swap/src/latch.rs)
KNOWN_THRESHOLDS = {"models/swap_cell.xml": {"button_release_mm": 3.0, "button_latch_mm": 0.5}}


def thresholds(hello: dict) -> dict:
    """The latch button's release and latch travel (mm): the hello's own, else the known ones of its model."""
    return hello.get("thresholds") or KNOWN_THRESHOLDS.get(hello.get("model"), {})


def read_log(path: Path):
    """(hello, states, events) of a JSON-lines log of the protocol, as `swap --log-jsonl` writes it."""
    hello, states, events = None, [], []
    with open(path, encoding="utf-8") as f:
        for line in f:
            msg = json.loads(line) if line.strip() else {}
            kind = msg.get("type")
            if kind == "hello":
                hello = msg
            elif kind == "state":
                states.append(msg)
            elif kind == "event":
                events.append(msg)
    if hello is None or not states:
        raise ValueError(f"{path}: needs a hello and at least one state")
    return hello, states, events


class Relay:
    """Runs the cell process, keeps its hello, recent states and events, and fans its lines out to the pages."""

    def __init__(self, argv: list[str], keep_s: float = 90.0, backlog: int = 900):
        self.argv = argv
        self.keep_s = keep_s
        self.backlog = backlog
        self.hello = None
        self.state = None
        self.states = deque()  # (sim time, line), the last keep_s sim seconds
        self.events = deque(maxlen=300)
        self.listeners = []
        self.lock = threading.RLock()
        self.proc = None
        self.junk = 0  # lines from the cell that were not JSON

    def start(self) -> None:
        self.proc = subprocess.Popen(self.argv, cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                     encoding="utf-8", errors="replace", bufsize=1)
        threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def stop(self) -> None:
        if self.alive():
            self.proc.terminate()
            with contextlib.suppress(subprocess.TimeoutExpired):
                self.proc.wait(timeout=3)
            if self.alive():
                self.proc.kill()

    def _read(self, proc) -> None:
        for line in proc.stdout:
            self.feed(line)
        code = proc.wait()
        if proc is self.proc:
            self.note(f"cell process exited with code {code}", "error" if code else "info")

    def feed(self, line: str) -> None:
        """Takes one line from the cell: keeps what a page joining later needs and passes it on."""
        line = line.strip()
        if not line:
            return
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            self.junk += 1
            if self.junk <= 5:
                more = " (further ones not shown)" if self.junk == 5 else ""
                self.note(f"not JSON from the cell: {line[:160]}{more}", "warn")
            return
        kind = msg.get("type") if isinstance(msg, dict) else None
        with self.lock:
            if kind == "hello":
                if "thresholds" not in msg and thresholds(msg):
                    msg["thresholds"] = thresholds(msg)
                    line = json.dumps(msg)
                self.hello, self.state = msg, None
                self.states.clear()
            elif kind == "state":
                t = msg.get("t", 0.0)
                if self.state is not None and t < self.state.get("t", 0.0):
                    self.states.clear()  # the cell restarted
                self.state = msg
                self.states.append((t, line))
                while self.states and t - self.states[0][0] > self.keep_s:
                    self.states.popleft()
            elif kind == "event":
                self.events.append(line)
            else:
                kind = "message"
            self.publish(kind, line)

    def note(self, text: str, level: str = "info") -> None:
        """An event from the dashboard itself, stamped with the latest sim time."""
        with self.lock:
            t = self.state.get("t", 0.0) if self.state else 0.0
            line = json.dumps({"type": "event", "t": t, "text": text, "level": level, "source": "dashboard"})
            self.events.append(line)
            self.publish("event", line)

    def publish(self, kind: str, data: str) -> None:
        with self.lock:
            for q in list(self.listeners):
                with contextlib.suppress(queue.Full):  # a stalled page misses lines rather than stalling the cell
                    q.put_nowait((kind, data))

    def subscribe(self) -> queue.Queue:
        """A queue of (kind, line), primed with the hello, recent states (thinned) and events."""
        q = queue.Queue(maxsize=4000)
        with self.lock:
            if self.hello is not None:
                q.put(("hello", json.dumps(self.hello)))
            states = list(self.states)
            stride = max(1, -(-len(states) // self.backlog))
            for _, line in states[::-stride][::-1]:
                q.put(("state", line))
            for line in self.events:
                q.put(("event", line))
            self.listeners.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self.lock:
            with contextlib.suppress(ValueError):
                self.listeners.remove(q)

    def send(self, cmd: dict) -> None:
        """Forwards one command to the cell's stdin (a restart relaunches a cell that has exited)."""
        check_command(cmd)
        if not self.alive():
            if not cmd.get("restart"):
                raise RuntimeError("the cell process is not running: restart it")
            self.start()
            self.note("cell process started again")
            return
        with self.lock:
            try:
                self.proc.stdin.write(json.dumps(cmd) + "\n")
                self.proc.stdin.flush()
            except OSError as e:
                raise RuntimeError(f"the cell process stopped reading commands: {e}") from e
            self.note("dashboard: " + describe(cmd, self.hello))


def find(model, names):
    """Position of the first body or site of the model whose name contains one of names, else None."""
    import mujoco

    for name in names:
        for kind, count in ((mujoco.mjtObj.mjOBJ_SITE, model.nsite), (mujoco.mjtObj.mjOBJ_BODY, model.nbody)):
            for i in range(count):
                if name in (mujoco.mj_id2name(model, kind, i) or ""):
                    return kind, i
    return None


def load_model(path: Path, width: int, height: int):
    """The model with a sky and a light added when it has none, and an offscreen buffer big enough to render into."""
    import mujoco

    spec = mujoco.MjSpec.from_file(str(path))
    probe = spec.compile()
    if not any(t == mujoco.mjtTexture.mjTEXTURE_SKYBOX for t in probe.tex_type):
        spec.add_texture(name="live_sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                         builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT, rgb1=[0.96, 0.97, 0.99],
                         rgb2=[0.72, 0.77, 0.84], width=256, height=256)
    if probe.nlight == 0:
        spec.worldbody.add_light(pos=[0.5, -1, 3], dir=[-0.2, 0.3, -1], diffuse=[0.6, 0.6, 0.6],
                                 type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    model = spec.compile()
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    return model, mujoco.MjData(model)


def aim(camera, model, data, targets: dict, preset: str, adjust=(0.0, 0.0, 1.0)) -> None:
    """Points a free camera as a preset says, at its target's current position, turned and zoomed by adjust."""
    import mujoco

    found, offset, distance, azimuth, elevation = targets[preset]
    if found is None:
        camera.lookat[:] = model.stat.center + offset
    else:
        kind, i = found
        camera.lookat[:] = (data.site_xpos[i] if kind == mujoco.mjtObj.mjOBJ_SITE else data.xpos[i]) + offset
    camera.distance = distance * adjust[2]
    camera.azimuth = azimuth + adjust[0]
    camera.elevation = max(-89.0, min(89.0, elevation + adjust[1]))


def targets(model, name: str = "") -> dict:
    """Preset key -> (what it looks at in this model or None for its centre, offset, distance, azimuth, elevation);
    name is the model's path as the hello gives it, for its tuned presets."""
    out = {}
    for key, _, *preset in CAMERAS:
        names, offset, *view = CAMERA_TUNING.get(name, {}).get(key, preset)
        out[key] = (find(model, names), tuple(offset), *view)
    return out


class Viewer:
    """Renders the cell at the latest qpos into JPEG frames while at least one page watches."""

    def __init__(self, relay: Relay, fps: float = 18.0, width: int = 1280, height: int = 720, quality: int = 82):
        self.relay = relay
        self.fps, self.width, self.height, self.quality = fps, width, height, quality
        self.cond = threading.Condition()
        self.frame, self.seq = None, 0
        self.watchers = 0
        self.preset = CAMERAS[0][0]
        self.adjust = [0.0, 0.0, 1.0]  # the page's drag: azimuth (deg), elevation (deg), zoom factor
        self.error = None
        self.running = True

    def start(self) -> None:
        threading.Thread(target=self.run, daemon=True).start()

    def stop(self) -> None:
        self.running = False

    def fail(self, message: str) -> None:
        """Records why the view is off or wrong, and logs it once."""
        if message != self.error:
            self.error = message
            self.relay.note(message, "warn")

    def cameras(self) -> dict:
        return {"presets": [{"key": c[0], "label": c[1]} for c in CAMERAS], "current": self.preset,
                "error": self.error}

    def set_camera(self, req: dict) -> None:
        if "preset" in req:
            if req["preset"] not in [c[0] for c in CAMERAS]:
                raise ValueError(f"no camera preset {req['preset']}")
            self.preset, self.adjust = req["preset"], [0.0, 0.0, 1.0]
        if "orbit" in req:
            daz, delev = (float(x) for x in req["orbit"])
            self.adjust[0] += daz
            self.adjust[1] = max(-80.0, min(80.0, self.adjust[1] + delev))
        if "zoom" in req:
            self.adjust[2] = max(0.2, min(5.0, self.adjust[2] * float(req["zoom"])))

    def run(self) -> None:
        try:
            import mujoco
            from PIL import Image
        except ImportError as e:
            self.fail(f"3D view off: {e.name} is not installed")
            return
        loaded, renderer = None, None
        camera = mujoco.MjvCamera()
        while self.running:
            hello = self.relay.hello
            if hello is None or self.watchers == 0:
                time.sleep(0.05)
                continue
            if hello.get("model") != loaded:
                try:
                    if renderer is not None:
                        renderer.close()
                    model, data = load_model(ROOT / hello["model"], self.width, self.height)
                    renderer = mujoco.Renderer(model, self.height, self.width)
                    looks = targets(model, hello["model"])
                    loaded, self.error = hello.get("model"), None
                except Exception as e:  # noqa: BLE001 - a broken view must not stop the dashboard
                    renderer = None
                    self.fail(f"3D view off: {hello.get('model')}: {e}")
                    time.sleep(2.0)
                    continue
            try:
                started = time.monotonic()
                state = self.relay.state
                if state is not None:
                    qpos = state.get("qpos", ())
                    if len(qpos) == model.nq:
                        data.qpos[:] = qpos
                    else:
                        self.fail(f"3D view frozen: qpos has {len(qpos)} values, {hello['model']} has nq = {model.nq}")
                mujoco.mj_kinematics(model, data)
                aim(camera, model, data, looks, self.preset, self.adjust)
                renderer.update_scene(data, camera=camera)
                rgb = renderer.render()
            except Exception as e:  # noqa: BLE001
                self.fail(f"3D view off: {e}")
                time.sleep(1.0)
                continue
            self.publish(rgb, Image)
            time.sleep(max(0.0, 1 / self.fps - (time.monotonic() - started)))
        if renderer is not None:
            renderer.close()

    def publish(self, rgb, image_module) -> None:
        import io

        buf = io.BytesIO()
        image_module.fromarray(rgb).save(buf, format="JPEG", quality=self.quality)
        with self.cond:
            self.frame, self.seq = buf.getvalue(), self.seq + 1
            self.cond.notify_all()

    def next_frame(self, seen: int, timeout: float = 2.0):
        """(jpeg, seq) of the first frame newer than seen, or (None, seen) after timeout."""
        with self.cond:
            self.cond.wait_for(lambda: self.seq != seen, timeout=timeout)
            return (self.frame, self.seq) if self.seq != seen else (None, seen)

    @contextlib.contextmanager
    def watching(self):
        with self.cond:
            self.watchers += 1
        try:
            yield
        finally:
            with self.cond:
                self.watchers -= 1


class Handler(BaseHTTPRequestHandler):
    relay: Relay
    viewer: Viewer

    def log_message(self, fmt, *args):  # quiet: the page polls nothing, but streams would flood the console
        pass

    def reply(self, code: int, body: bytes = b"", kind: str = "application/json") -> None:
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/events":
            return self.events()
        if path == "/stream.mjpg":
            return self.stream()
        if path == "/info":
            info = {"hello": self.relay.hello, "alive": self.relay.alive(), "argv": self.relay.argv,
                    "camera": self.viewer.cameras()}
            return self.reply(200, json.dumps(info).encode())
        file = (PAGE / (path.lstrip("/") or "index.html")).resolve()
        if file.parent != PAGE.resolve() or not file.is_file() or file.suffix not in TYPES:
            return self.reply(404, b"not found", "text/plain")
        self.reply(200, file.read_bytes(), TYPES[file.suffix])

    def do_POST(self):
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"null")
            if self.path == "/command":
                self.relay.send(body)
            elif self.path == "/camera":
                self.viewer.set_camera(body)
            elif self.path == "/log":
                print(f"page: {body}", file=sys.stderr)
            else:
                return self.reply(404, b'{"error": "not found"}')
        except (ValueError, TypeError, RuntimeError) as e:
            return self.reply(400, json.dumps({"error": str(e)}).encode())
        self.reply(204)

    def events(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        q = self.relay.subscribe()
        try:
            while True:
                try:
                    kind, data = q.get(timeout=10)
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
                    continue
                chunk = sse(kind, data)
                while not q.empty() and len(chunk) < 1 << 20:
                    chunk += sse(*q.get_nowait())
                self.wfile.write(chunk)
                self.wfile.flush()
        except OSError:
            pass
        finally:
            self.relay.unsubscribe(q)

    def stream(self):
        if self.viewer.error and self.viewer.frame is None:
            return self.reply(503, json.dumps({"error": self.viewer.error}).encode())
        self.send_response(200)
        self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seen = 0
        with self.viewer.watching():
            try:
                while True:
                    jpeg, seen = self.viewer.next_frame(seen)
                    jpeg = jpeg or self.viewer.frame  # a repeat now and then finds a page that has gone
                    if jpeg is not None:
                        self.wfile.write(mjpeg_part(jpeg))
                        self.wfile.flush()
            except OSError:
                pass


def serve(relay: Relay, viewer: Viewer, port: int) -> ThreadingHTTPServer:
    handler = type("LiveHandler", (Handler,), {"relay": relay, "viewer": viewer})
    server = ThreadingHTTPServer(("127.0.0.1", port), handler)
    server.daemon_threads = True
    return server


def free_port(ports=PORTS) -> int:
    for port in ports:
        with socket.socket() as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    raise SystemExit(f"no free port in {ports.start}-{ports.stop - 1}")


def cell_command(args) -> list[str]:
    """The command line of the cell: the mock, or swap --live built from the workspace."""
    if args.mock:
        return [sys.executable, str(MOCK), "--live", "--speed", str(args.speed)]
    exe = ROOT / "target" / "release" / ("swap.exe" if os.name == "nt" else "swap")
    if not args.no_build:
        if shutil.which("cargo") is None:
            print("cargo not found: using target/release/swap as built")
        elif subprocess.run(["cargo", "build", "--release", "-p", "swap"], cwd=ROOT).returncode != 0:
            raise SystemExit("build failed: python tools/live.py --mock runs the dashboard on the mock")
    if not exe.exists():
        raise SystemExit(f"{exe} not found: build it, or run python tools/live.py --mock")
    return [str(exe), "--live", "--speed", str(args.speed)]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mock", action="store_true", help="run the built-in mock of the protocol")
    parser.add_argument("--speed", type=float, default=1.0, help="sim seconds per wall second at start")
    parser.add_argument("--port", type=int, help="port (default: the first free one in 8370-8379)")
    parser.add_argument("--fps", type=float, default=18.0, help="frames per second of the 3D view")
    parser.add_argument("--no-build", action="store_true", help="use target/release/swap as built")
    parser.add_argument("--no-browser", action="store_true", help="do not open the page")
    args = parser.parse_args(argv)
    relay = Relay(cell_command(args))
    viewer = Viewer(relay, fps=args.fps)
    server = serve(relay, viewer, args.port or free_port())
    relay.start()
    viewer.start()
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"live dashboard on {url}  ({'mock' if args.mock else 'swap --live'}; Ctrl+C stops)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        viewer.stop()
        relay.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
