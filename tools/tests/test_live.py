import http.client
import json
import sys
import threading
import time

import pytest

import live
import live_mock

MOCK = [sys.executable, str(live.MOCK), "--live", "--speed", "4"]


def wait_for(predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError("timed out")


@pytest.fixture
def relay():
    r = live.Relay(MOCK)
    r.start()
    wait_for(lambda: r.state)
    yield r
    r.stop()


class StillViewer(live.Viewer):
    """A viewer that serves one fixed frame and renders nothing."""

    def __init__(self, relay, jpeg=b"\xff\xd8fake jpeg\xff\xd9"):
        super().__init__(relay)
        self.frame, self.seq = jpeg, 1


@pytest.fixture
def server(relay):
    srv = live.serve(relay, StillViewer(relay), 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv.server_address[1]
    srv.shutdown()
    srv.server_close()


def request(port, method, path, body=None):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    conn.request(method, path, body=None if body is None else json.dumps(body).encode(),
                 headers={"Content-Type": "application/json"})
    return conn, conn.getresponse()


def test_sse_frames_one_event_with_a_data_line_per_line():
    assert live.sse("state", '{"t":1}') == b'event: state\ndata: {"t":1}\n\n'
    assert live.sse("event", "a\nb") == b"event: event\ndata: a\ndata: b\n\n"


def test_mjpeg_part_has_the_boundary_type_length_and_bytes():
    part = live.mjpeg_part(b"\xff\xd8abc\xff\xd9")
    head, body = part.split(b"\r\n\r\n", 1)
    assert head.split(b"\r\n") == [b"--frame", b"Content-Type: image/jpeg", b"Content-Length: 7"]
    assert body == b"\xff\xd8abc\xff\xd9\r\n"


@pytest.mark.parametrize("cmd", [{"set": {"gain": 1.2}}, {"fault": "button_jam", "on": True}, {"pause": True},
                                 {"speed": 2}, {"restart": True}])
def test_protocol_commands_pass(cmd):
    live.check_command(cmd)


@pytest.mark.parametrize("cmd", [None, [], {}, {"jump": 1}, {"pause": True, "speed": 2}, {"set": {}},
                                 {"set": 3}, {"fault": 1}, {"speed": "fast"}])
def test_other_commands_are_refused(cmd):
    with pytest.raises(ValueError):
        live.check_command(cmd)


def test_commands_read_as_log_lines_with_units():
    hello = {"params": {"grip_A_n": {"unit": "N"}}}
    assert live.describe({"set": {"grip_A_n": 40}}, hello) == "set grip_A_n = 40 N"
    assert live.describe({"fault": "button_jam", "on": False}, hello) == "fault button_jam off"
    assert live.describe({"pause": False}, None) == "resume"
    assert live.describe({"speed": 0.5}, None) == "sim speed 0.5x"


def test_hello_names_the_model_steps_params_faults_and_checks(relay):
    h = relay.hello
    assert h["type"] == "hello" and h["model"] == live_mock.MODEL and h["nq"] == 39
    assert h["steps"][0] == "present" and h["steps"][-1] == "takeoff"
    for p in h["params"].values():
        assert set(p) == {"value", "min", "max", "unit", "desc"} and p["min"] <= p["value"] <= p["max"]
    assert all(isinstance(text, str) for text in h["faults"].values())
    assert all(set(c) == {"limit", "unit"} for c in h["checks"].values())


def test_states_carry_every_field_of_the_protocol(relay):
    s = relay.state
    assert s["type"] == "state" and len(s["qpos"]) == relay.hello["nq"]
    assert s["step"] in relay.hello["steps"] and s["step_index"] == relay.hello["steps"].index(s["step"])
    for arm in ("A", "B"):
        a = s["arms"][arm]
        assert all(len(a[k]) == 6 for k in ("q", "qd", "torque", "torque_limit"))
        assert len(a["tcp"]) == len(a["tcp_target"]) == 3 and a["tcp_error_mm"] >= 0
        assert isinstance(a["gripper_closed"], bool)
    assert set(s["forces"]) == {"button_n", "drone_contact_n", "grip_A_n", "grip_B_n"}
    assert set(s["soc"]) == {"battery_1", "battery_2"} and isinstance(s["latched"], bool)
    assert set(s["checks"]) == set(relay.hello["checks"])
    assert all(set(c) == {"value", "ok"} for c in s["checks"].values())
    assert s["params"] == {k: p["value"] for k, p in relay.hello["params"].items()}


def test_a_param_change_reaches_the_cell_and_the_log(relay):
    q = relay.subscribe()
    relay.send({"set": {"gain": 1.6}})
    wait_for(lambda: relay.state["params"]["gain"] == 1.6)
    texts = [json.loads(line)["text"] for kind, line in list(q.queue) if kind == "event"]
    assert "dashboard: set gain = 1.6" in texts and "param gain = 1.6" in texts


def test_faults_pause_speed_and_restart_act_on_the_cell(relay):
    relay.send({"fault": "button_jam", "on": True})
    wait_for(lambda: relay.state["faults_active"] == ["button_jam"])
    relay.send({"pause": True})
    time.sleep(0.2)
    t = relay.state["t"]
    time.sleep(0.3)
    assert relay.state["t"] == t
    relay.send({"pause": False})
    relay.send({"speed": 0.25})
    wait_for(lambda: relay.state["t"] > t)
    t = relay.state["t"]
    time.sleep(1.0)
    assert 0.1 < relay.state["t"] - t < 0.6  # a quarter of wall time
    relay.send({"restart": True})
    wait_for(lambda: relay.state["t"] < t)
    assert all(st < t for st, _ in relay.states)


def test_a_cell_that_exited_starts_again_on_restart(relay):
    relay.stop()
    wait_for(lambda: not relay.alive())
    with pytest.raises(RuntimeError):
        relay.send({"pause": True})
    relay.send({"restart": True})
    assert relay.alive()


def test_a_late_page_gets_the_hello_recent_states_thinned_and_the_events():
    r = live.Relay([], backlog=10)
    r.feed('{"type": "hello", "steps": []}')
    r.feed("cargo says hi")
    for i in range(100):
        r.feed(json.dumps({"type": "state", "t": i / 30}))
    r.feed('{"type": "event", "t": 3.3, "text": "x", "level": "info"}')
    items = list(r.subscribe().queue)
    kinds = [kind for kind, _ in items]
    assert kinds[0] == "hello" and kinds.count("state") <= 10 and kinds[-2:] == ["event", "event"]
    times = [json.loads(line)["t"] for kind, line in items if kind == "state"]
    assert times == sorted(times) and times[-1] == pytest.approx(99 / 30)
    assert "not JSON from the cell" in json.loads(items[-2][1])["text"]


def test_a_restart_of_the_cell_drops_the_old_states():
    r = live.Relay([])
    for t in (1.0, 2.0, 0.1):
        r.feed(json.dumps({"type": "state", "t": t}))
    assert [t for t, _ in r.states] == [0.1]


def test_the_page_and_its_files_are_served_and_nothing_else(server):
    _, res = request(server, "GET", "/")
    assert res.status == 200 and b"app.js" in res.read()
    for path, kind in (("/app.js", "text/javascript"), ("/charts.js", "text/javascript"), ("/style.css", "text/css")):
        _, res = request(server, "GET", path)
        assert res.status == 200 and res.getheader("Content-Type").startswith(kind)
    for path in ("/../live.py", "/mock_cell.xml", "/nothing.js"):
        _, res = request(server, "GET", path)
        assert res.status == 404


def test_events_stream_starts_with_the_hello_then_states(server):
    conn, res = request(server, "GET", "/events")
    assert res.getheader("Content-Type") == "text/event-stream"
    assert res.readline() == b"event: hello\n"
    assert json.loads(res.readline().removeprefix(b"data: "))["type"] == "hello"
    assert res.readline() == b"\n"
    assert res.readline() == b"event: state\n"
    conn.close()


def test_commands_are_posted_and_bad_ones_refused(server, relay):
    _, res = request(server, "POST", "/command", {"set": {"grip_A_n": 90}})
    assert res.status == 204
    wait_for(lambda: relay.state["params"]["grip_A_n"] == 90)
    _, res = request(server, "POST", "/command", {"jump": True})
    assert res.status == 400 and "exactly one of" in json.loads(res.read())["error"]
    _, res = request(server, "POST", "/camera", {"preset": "nowhere"})
    assert res.status == 400


def test_the_view_streams_jpeg_parts(server):
    conn, res = request(server, "GET", "/stream.mjpg")
    assert res.getheader("Content-Type") == "multipart/x-mixed-replace; boundary=frame"
    assert res.read(len(live.mjpeg_part(b"\xff\xd8fake jpeg\xff\xd9"))) == live.mjpeg_part(b"\xff\xd8fake jpeg\xff\xd9")
    conn.close()


def test_camera_presets_orbit_and_zoom():
    v = live.Viewer(live.Relay([]))
    v.set_camera({"preset": "button"})
    v.set_camera({"orbit": [30, -100], "zoom": 0.5})
    assert v.preset == "button" and v.adjust == [30.0, -80.0, 0.5]
    v.set_camera({"preset": "cell"})
    assert v.adjust == [0.0, 0.0, 1.0]


def test_mock_inverse_kinematics_reaches_its_targets():
    for arm, points in live_mock.POINTS.items():
        for p in points.values():
            assert live_mock.fk(arm, live_mock.ik(arm, p)) == pytest.approx(list(p), abs=1e-9)


def test_mock_sequence_runs_to_the_end_with_every_check_passing():
    mock = live_mock.Mock()
    states, events = [], []
    for _ in range(40 * live_mock.RATE):
        mock.tick(1 / live_mock.RATE)
        states += [m for m in mock.out if m["type"] == "state"]
        events += [m["text"] for m in mock.out if m["type"] == "event"]
        mock.out.clear()
    assert states[-1]["step"] == "done" and states[-1]["latched"]
    assert any(text.startswith("sequence done") for text in events)  # the end the page looks for, as swap says it
    assert all(c["ok"] for s in states for c in s["checks"].values())
    assert max(s["button_travel_mm"] for s in states) >= live_mock.RELEASE_MM


def test_mock_press_too_soft_stalls_at_the_latch():
    mock = live_mock.Mock()
    mock.command({"set": {"press_force_n": 25}})
    for _ in range(15 * live_mock.RATE):
        mock.tick(1 / live_mock.RATE)
    state = mock.out[-1]
    assert state["step"] == "press_latch" and state["latched"]
    assert any(m.get("level") == "warn" and "latch not released" in m.get("text", "") for m in mock.out)


def test_mock_model_matches_the_mock_kinematics():
    mujoco = pytest.importorskip("mujoco")
    model, data = live.load_model(live.ROOT / live_mock.MODEL, 1280, 720)
    mock = live_mock.Mock()
    for _ in range(9 * live_mock.RATE):  # into the stow, battery 1 in arm B's fingers
        mock.tick(1 / live_mock.RATE)
    state = mock.out[-1]
    assert model.nq == len(state["qpos"]) == mock.hello()["nq"]
    data.qpos[:] = state["qpos"]
    mujoco.mj_kinematics(model, data)
    for arm in "AB":
        assert data.site(f"{arm}_tcp").xpos == pytest.approx(state["arms"][arm]["tcp"], abs=1e-4)
    assert model.vis.global_.offwidth >= 1280
    assert all(live.find(model, c[2]) for c in live.CAMERAS if c[2])


class FakeRenderer:
    """Stands in for the offscreen renderer, which needs a display or a GPU context."""

    def __init__(self, model, height, width):
        self.shape = (height, width, 3)

    def update_scene(self, data, camera):
        pass

    def render(self):
        import numpy as np

        return np.full(self.shape, 128, np.uint8)

    def close(self):
        pass


@pytest.fixture
def mock_viewer(monkeypatch):
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("PIL.Image")
    monkeypatch.setattr(mujoco, "Renderer", FakeRenderer)
    relay = live.Relay([])
    relay.feed(json.dumps(live_mock.Mock().hello()))
    viewer = live.Viewer(relay, fps=30, width=320, height=180)
    viewer.start()
    yield viewer
    viewer.stop()


def test_viewer_renders_jpeg_frames_while_watched(mock_viewer):
    import io

    from PIL import Image

    with mock_viewer.watching():
        jpeg, seq = mock_viewer.next_frame(0, timeout=10)
    assert seq > 0 and mock_viewer.error is None
    assert Image.open(io.BytesIO(jpeg)).size == (320, 180)


def test_viewer_logs_a_qpos_that_does_not_fit_the_model(mock_viewer):
    mock_viewer.relay.feed(json.dumps({"type": "state", "t": 0.0, "qpos": [0.0] * 5}))
    with mock_viewer.watching():
        wait_for(lambda: mock_viewer.error)
    assert "qpos has 5 values" in mock_viewer.error
    assert sum("qpos has 5 values" in line for line in mock_viewer.relay.events) == 1


def test_the_swap_cell_presets_find_their_targets():
    mujoco = pytest.importorskip("mujoco")
    model = mujoco.MjModel.from_xml_path(str(live.ROOT / "models" / "swap_cell.xml"))
    looks = live.targets(model, "models/swap_cell.xml")
    assert set(looks) == {c[0] for c in live.CAMERAS}
    assert all(found is not None for found, *_ in looks.values())
