"""Render-only look of a cell: lights with a clean key shadow, a polished concrete floor with safety markings, a fence,
materials and two-blade propellers. Physics never sees it: it changes a copy of the model used for drawing only.

    model, data = look.load(path, 1920, 1080)                 the full look, for videos and stills
    model, data = look.load(path, 1280, 720, preset="live")   lighter shadows for the dashboard's live view
    renderer = look.renderer(model, 1080, 1920)               mujoco.Renderer with the look's fog turned on
    look.spin(model, phase, level)                            turns the propellers (level 0 stopped, 1 full speed)
    frame = look.grade(renderer.render())                     a camera-like finish (contrast, warmth, vignette)

Everything added is visual: geoms with contype and conaffinity 0 on existing bodies, lights, textures and materials
made here with numpy, no joints or bodies, so qpos and the body list stay those of the XML. Textures are procedural.
"""

from pathlib import Path

import numpy as np

# shadow map size and MSAA samples: full for the video, stills and replay, live for the dashboard's stream
PRESETS = {"full": (8192, 8), "live": (2048, 4)}
SKY_TOP, SKY_HORIZON = (0.80, 0.83, 0.87), (0.93, 0.94, 0.95)
FENCE = (-1.9, 3.8, -3.4, 3.2)  # x0, x1, y0, y1 of the safety fence (m)
ZONE = (-0.75, 2.6, -1.35, 1.45)  # hazard tape round the stations, clear of every stand (m)
WALKWAY = 1.2  # width of the marked walkway outside the fence on its back and left sides (m)
HALL = (0.95, 0.0, 9.0, 8.0)  # centre x, y and half sizes of the hall round the cell (m)
PROP_BLADE = (0.046, 0.0085, 0.0014)  # half sizes of one blade (m)
PROP_PITCH = 0.22  # blade pitch (rad)


def _noise(n: int, beta: float, rng, aniso=(1.0, 1.0)) -> np.ndarray:
    """Seamless (periodic) 1/f^beta noise in [0, 1]; aniso stretches it along x or y."""
    fy, fx = np.meshgrid(np.fft.fftfreq(n) * aniso[1], np.fft.fftfreq(n) * aniso[0], indexing="ij")
    k = np.hypot(fx, fy)
    k[0, 0] = 1.0
    spectrum = (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) / k ** beta
    spectrum[0, 0] = 0.0
    x = np.fft.ifft2(spectrum).real
    return (x - x.min()) / (x.max() - x.min())


def _rgb(v: np.ndarray, tint=(1.0, 1.0, 1.0)) -> np.ndarray:
    return (np.clip(v[..., None] * np.asarray(tint), 0, 1) * 255).astype(np.uint8)


def concrete(n: int = 1024, seed: int = 7) -> np.ndarray:
    """Polished concrete: mottling, fine aggregate and a saw-cut joint along two edges (one floor slab)."""
    rng = np.random.default_rng(seed)
    v = 0.78 + 0.10 * (_noise(n, 1.7, rng) - 0.5) + 0.05 * (_noise(n, 1.2, rng) - 0.5)
    v[:3, :] *= 0.55
    v[:, :3] *= 0.55
    return _rgb(v, (1.0, 0.99, 0.965))


def hazard(w: int = 256, h: int = 32) -> np.ndarray:
    """Yellow and black diagonal hazard tape, a little worn."""
    rng = np.random.default_rng(3)
    y, x = np.mgrid[0:h, 0:w]
    black = ((x + y) // (h // 2)) % 2 == 1
    rgb = np.where(black[..., None], np.array([0.07, 0.07, 0.07]), np.array([0.96, 0.76, 0.06]))
    rgb *= 0.92 + 0.08 * _noise(w, 1.2, rng)[:h, :, None]
    return (np.clip(rgb, 0, 1) * 255).astype(np.uint8)


def carbon(n: int = 128, tow: int = 8) -> np.ndarray:
    """2x2 twill carbon weave: each tow brighter in its middle, the two directions catching light differently."""
    y, x = np.mgrid[0:n, 0:n]
    warp = ((x // tow + y // tow) // 2) % 2 == 0
    across = np.where(warp, (y % tow + 0.5) / tow, (x % tow + 0.5) / tow)
    v = np.where(warp, 0.40, 0.34) + 0.18 * np.sin(np.pi * across) ** 2
    return _rgb(v)


def brushed(n: int = 512, seed: int = 11) -> np.ndarray:
    """Brushed metal: fine streaks along x."""
    rng = np.random.default_rng(seed)
    v = 0.82 + 0.16 * (_noise(n, 0.9, rng, aniso=(14.0, 1.0)) - 0.5) + 0.04 * (_noise(n, 1.5, rng) - 0.5)
    return _rgb(v)


def powder(n: int = 256, seed: int = 5) -> np.ndarray:
    """Powder coat: a faint orange-peel texture."""
    rng = np.random.default_rng(seed)
    return _rgb(0.9 + 0.1 * (_noise(n, 1.3, rng) - 0.5) + 0.03 * (rng.random((n, n)) - 0.5))


def rubber(n: int = 256, seed: int = 9) -> np.ndarray:
    """Rubber: dark with fine grain."""
    rng = np.random.default_rng(seed)
    return _rgb(0.85 + 0.25 * (rng.random((n, n)) - 0.5) * _noise(n, 0.5, rng))


def mesh_panel(n: int = 256, pitch: int = 16) -> np.ndarray:
    """Welded wire mesh: grey wires on a clear background (RGBA)."""
    y, x = np.mgrid[0:n, 0:n]
    wire = (x % pitch < 2) | (y % (2 * pitch) < 2)
    out = np.zeros((n, n, 4), np.uint8)
    out[..., :3] = 70
    out[..., 3] = np.where(wire, 255, 0)
    return out


def contact(n: int = 128, soft: float = 0.45) -> np.ndarray:
    """A soft contact shadow for under a stand (RGBA): dark in the middle, fading out towards the edges."""
    y, x = (np.mgrid[0:n, 0:n] + 0.5) / n * 2 - 1
    r = np.clip((1 - (np.abs(x) ** 3 + np.abs(y) ** 3) ** (1 / 3)) / soft, 0, 1)
    out = np.zeros((n, n, 4), np.uint8)
    out[..., 3] = (255 * 0.28 * r ** 1.5).astype(np.uint8)
    return out


def cladding(n: int = 256, ribs: int = 4) -> np.ndarray:
    """Ribbed wall cladding: light grey with a groove and a highlight every 1/ribs of the tile, across x."""
    rng = np.random.default_rng(13)
    x = np.arange(n)
    pitch = n // ribs
    rib = 0.92 - 0.25 * (x % pitch < 3) + 0.05 * ((x % pitch >= 3) & (x % pitch < 6))
    v = np.tile(rib, (n, 1)) * (0.97 + 0.03 * _noise(n, 1.4, rng))
    return _rgb(v)


def windows(n: int = 256) -> np.ndarray:
    """A strip of factory windows: pale glass with a dark mullion at one edge of the tile."""
    x = np.arange(n)
    glass = np.tile(np.where(x < n // 24, 0.25, 0.95), (n, 1))
    y = np.arange(n)[:, None]
    glass = np.where((y < n // 16) | (y > n - n // 16), 0.25, glass)
    return _rgb(glass, (0.92, 0.96, 1.0))


def label(colour, title: str, w: int = 512, h: int = 128) -> np.ndarray:
    """A battery label: colour band, battery symbol, ratings and a barcode."""
    from PIL import Image, ImageDraw, ImageFont

    img = Image.new("RGB", (w, h), (232, 233, 230))
    d = ImageDraw.Draw(img)
    band = tuple(int(255 * c) for c in colour)
    d.rectangle((0, 0, 150, h), fill=band)
    d.rounded_rectangle((26, 40, 112, 88), radius=6, outline=(255, 255, 255), width=6)
    d.rectangle((112, 54, 122, 74), fill=(255, 255, 255))
    d.rectangle((38, 52, 80, 76), fill=(255, 255, 255))
    try:
        import matplotlib

        fonts = Path(matplotlib.get_data_path()) / "fonts" / "ttf"
        big = ImageFont.truetype(str(fonts / "DejaVuSans-Bold.ttf"), 30)
        small = ImageFont.truetype(str(fonts / "DejaVuSans.ttf"), 18)
    except (ImportError, OSError):
        big = small = ImageFont.load_default()
    d.text((168, 14), title, font=big, fill=(30, 32, 36))
    d.text((168, 56), "6S Li-ion  22.2 V  8.0 Ah", font=small, fill=(60, 62, 66))
    d.text((168, 84), "swap only at the station", font=small, fill=(90, 92, 96))
    rng = np.random.default_rng(len(title))
    x = 430
    while x < w - 12:
        bar = int(rng.integers(1, 5))
        d.rectangle((x, 70, x + bar - 1, 112), fill=(25, 25, 25))
        x += bar + int(rng.integers(1, 4))
    return np.asarray(img)


def top_label(colour, number: int, w: int = 320, h: int = 192) -> np.ndarray:
    """The battery's top label: a colour band with its number, the rating and an arrow to the latch button."""
    from PIL import Image, ImageDraw, ImageFont

    img = Image.new("RGB", (w, h), (236, 237, 234))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, 118, h), fill=tuple(int(255 * c) for c in colour))
    try:
        import matplotlib

        fonts = Path(matplotlib.get_data_path()) / "fonts" / "ttf"
        big = ImageFont.truetype(str(fonts / "DejaVuSans-Bold.ttf"), 120)
        small = ImageFont.truetype(str(fonts / "DejaVuSans-Bold.ttf"), 30)
    except (ImportError, OSError):
        big = small = ImageFont.load_default()
    d.text((59, h / 2), str(number), font=big, fill=(255, 255, 255), anchor="mm")
    d.text((140, 34), "22.2 V", font=small, fill=(30, 32, 36))
    d.text((140, 76), "8.0 Ah", font=small, fill=(30, 32, 36))
    d.polygon([(250, 128), (300, 150), (250, 172)], fill=(30, 32, 36))
    d.rectangle((140, 142, 252, 158), fill=(30, 32, 36))
    return np.asarray(img)


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def _axis_quat(axis, angle):
    s = np.sin(angle / 2)
    return np.array([np.cos(angle / 2), *(s * np.asarray(axis, float))])


def _blade_pose(hub, k: int, turn: float, phase: float):
    """Position and quaternion of blade k (0, 1) of a propeller turning in direction turn (+1, -1) at phase."""
    angle = turn * phase + np.pi * k
    out = np.array([np.cos(angle), np.sin(angle), 0.0])
    pos = np.asarray(hub) + (PROP_BLADE[0] + 0.006) * out
    quat = _quat_mul(_axis_quat((0, 0, 1), angle), _axis_quat((1, 0, 0), turn * PROP_PITCH))
    return pos, quat


class _Spec:
    """Adds textures and materials to a spec by name, once each."""

    def __init__(self, spec):
        import mujoco

        self.mj, self.spec, self.done = mujoco, spec, set()

    def texture(self, name: str, pixels: np.ndarray) -> str:
        if ("tex", name) not in self.done:
            h, w, c = pixels.shape
            tex = self.spec.add_texture(name=name, type=self.mj.mjtTexture.mjTEXTURE_2D, width=w, height=h, nchannel=c)
            tex.data = np.ascontiguousarray(pixels).tobytes()
            self.done.add(("tex", name))
        return name

    def material(self, name: str, rgba, texture: str = "", repeat=(1, 1), uniform=True, specular=0.3,
                 shininess=0.3, reflectance=0.0, emission=0.0) -> str:
        if ("mat", name) not in self.done:
            mat = self.spec.add_material(name=name, rgba=list(rgba), specular=specular, shininess=shininess,
                                         reflectance=reflectance, emission=emission, texrepeat=list(repeat),
                                         texuniform=uniform)
            if texture:
                mat.textures[self.mj.mjtTextureRole.mjTEXROLE_RGB] = texture
            self.done.add(("mat", name))
        return name


def _materials(s: _Spec) -> dict:
    """The look's materials by role."""
    s.texture("look_concrete", concrete())
    s.texture("look_hazard", hazard())
    s.texture("look_carbon", carbon())
    s.texture("look_brushed", brushed())
    s.texture("look_powder", powder())
    s.texture("look_rubber", rubber())
    s.texture("look_mesh", mesh_panel())
    s.texture("look_cladding", cladding())
    s.texture("look_contact", contact())
    s.texture("look_windows", windows())
    return {
        "floor": s.material("look_floor", (0.78, 0.79, 0.80, 1), "look_concrete", (1 / 3, 1 / 3), specular=0.3,
                            shininess=0.5),
        "hazard": s.material("look_hazard", (1, 1, 1, 1), "look_hazard", (4, 16), specular=0.2, shininess=0.3),
        "yellow": s.material("look_yellow", (0.93, 0.72, 0.05, 1), "look_powder", (20, 20), specular=0.35,
                             shininess=0.45),
        "steel": s.material("look_steel", (0.23, 0.24, 0.26, 1), "look_powder", (12, 12), specular=0.35,
                            shininess=0.4),
        "alu": s.material("look_alu", (0.80, 0.81, 0.83, 1), "look_brushed", (6, 6), specular=0.8, shininess=0.85,
                          reflectance=0.04),
        "rack": s.material("look_rack", (0.86, 0.87, 0.86, 1), "look_powder", (12, 12), specular=0.3,
                           shininess=0.35),
        "rubber": s.material("look_rubber", (0.11, 0.11, 0.12, 1), "look_rubber", (40, 40), specular=0.08,
                             shininess=0.05),
        "carbon": s.material("look_carbon", (0.55, 0.56, 0.6, 1), "look_carbon", (90, 90), specular=0.7,
                             shininess=0.8),
        "plastic": s.material("look_plastic", (0.07, 0.07, 0.08, 1), specular=0.45, shininess=0.6),
        "motor": s.material("look_motor", (0.62, 0.64, 0.68, 1), "look_brushed", (40, 40), specular=0.9,
                            shininess=0.9),
        "anodised": s.material("look_anodised", (0.30, 0.32, 0.36, 1), "look_brushed", (30, 30), specular=0.6,
                               shininess=0.7),
        "paint": s.material("look_paint", (0.95, 0.95, 0.93, 1), specular=0.2, shininess=0.3),
        "mesh": s.material("look_fence_mesh", (1, 1, 1, 0.99), "look_mesh", (2, 2), specular=0.3, shininess=0.4),
        "glow_blue": s.material("look_glow_blue", (0.25, 0.55, 1.0, 1), emission=0.6, specular=0.5, shininess=0.8),
        "glow_green": s.material("look_glow_green", (0.2, 0.95, 0.35, 1), emission=0.8),
        "glow_red": s.material("look_glow_red", (1.0, 0.18, 0.12, 1), emission=0.8),
        "shell": s.material("look_shell", (0.72, 0.74, 0.77, 1), "look_powder", (30, 30), specular=0.4,
                            shininess=0.5),
        "button": s.material("look_button", (1.0, 0.78, 0.05, 1), emission=0.3, specular=0.6, shininess=0.7),
        "contact": s.material("look_contact", (1, 1, 1, 0.99), "look_contact", (1, 1), uniform=False, specular=0.0,
                              shininess=0.0),
        "dado": s.material("look_dado", (0.40, 0.44, 0.47, 1), "look_powder", (1, 1), specular=0.15, shininess=0.2,
                           emission=0.2),
        "cladding": s.material("look_cladding", (0.86, 0.87, 0.88, 1), "look_cladding", (1, 1), specular=0.1,
                               shininess=0.2, emission=0.3),
        "windows": s.material("look_windows", (1, 1, 1, 1), "look_windows", (1 / 1.5, 1 / 1.2), emission=0.55,
                              specular=0.4, shininess=0.8),
        "column": s.material("look_column", (0.30, 0.34, 0.40, 1), "look_powder", (4, 4), specular=0.3,
                             shininess=0.35),
    }


def _lights(spec, mj) -> None:
    """One shadow-casting key light; a top light, a fill and a cool rim light without shadows (a top light's shadow
    map streaks upright tubes, and several shadow casters leave ghost copies); almost no headlight."""
    for light in list(spec.lights):
        spec.delete(light)
    spot, sun = mj.mjtLightType.mjLIGHT_SPOT, mj.mjtLightType.mjLIGHT_DIRECTIONAL
    target = np.array([0.9, 0.0, 0.6])
    key = np.array([3.6, -3.4, 4.6])
    lights = [  # pos, kind, diffuse, specular, cutoff (deg), casts a shadow
        (key, spot, np.array([0.80, 0.78, 0.74]), 0.45, 38, True),
        (np.array([0.9, 0.0, 6.0]), sun, np.array([0.24, 0.24, 0.24]), 0.1, 45, False),
        (np.array([-2.4, 2.6, 4.0]), spot, np.array([0.34, 0.36, 0.40]), 0.15, 50, False),
        (np.array([0.9, 4.5, 2.6]), sun, np.array([0.18, 0.20, 0.24]), 0.3, 45, False),
    ]
    for pos, kind, diffuse, specular, cutoff, shadow in lights:
        top = kind == sun and pos[2] > 5
        direction = np.array([0.0, 0.0, -1.0]) if top else target - pos
        spec.worldbody.add_light(pos=list(pos), dir=list(direction / np.linalg.norm(direction)), type=kind,
                                 diffuse=list(diffuse), specular=[specular] * 3, ambient=[0.10 if top else 0.0] * 3,
                                 castshadow=shadow, cutoff=cutoff, exponent=1)
    spec.visual.headlight.diffuse = [0.10] * 3
    spec.visual.headlight.ambient = [0.10] * 3
    spec.visual.headlight.specular = [0.0] * 3


def _sky(spec, mj) -> None:
    for tex in list(spec.textures):
        if tex.type == mj.mjtTexture.mjTEXTURE_SKYBOX:
            spec.delete(tex)
    spec.add_texture(name="look_sky", type=mj.mjtTexture.mjTEXTURE_SKYBOX, builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=list(SKY_TOP), rgb2=list(SKY_HORIZON), width=512, height=512)
    spec.visual.rgba.haze = [*SKY_HORIZON, 1.0]
    spec.visual.rgba.fog = [*SKY_HORIZON, 1.0]
    spec.visual.map.haze = 0.4


def _box(body, mat, pos, half, quat=(1, 0, 0, 0), rgba=None, shadow=True, name="", mj=None):
    g = body.add_geom(name=name, type=mj.mjtGeom.mjGEOM_BOX, pos=list(pos), size=list(half), quat=list(quat),
                      contype=0, conaffinity=0, group=2, material=mat, mass=0, density=0)
    if rgba is not None:
        g.rgba = list(rgba)
    g.castshadow = shadow
    return g


def _floor(spec, mj, m: dict, fenced: bool) -> None:
    """Polished concrete to the horizon and, for the swap cell, hazard tape round the arms' reach and a mesh fence."""
    planes = [g for g in spec.geoms if g.type == mj.mjtGeom.mjGEOM_PLANE]
    if not planes:
        planes = [spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, contype=0, conaffinity=0)]
    for g in planes:
        g.size = [30.0, 30.0, 0.05]
        g.material, g.rgba = m["floor"], [0.78, 0.79, 0.80, 1.0]
    if not fenced:
        return
    world = spec.worldbody
    x0, x1, y0, y1 = ZONE
    w, z = 0.03, 0.0006
    along_y = (np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4))
    for y in (y0, y1):
        _box(world, m["hazard"], ((x0 + x1) / 2, y, z), ((x1 - x0) / 2 + w, w, z), shadow=False, mj=mj)
    for x in (x0, x1):
        _box(world, m["hazard"], (x, (y0 + y1) / 2, z), ((y1 - y0) / 2 - w, w, z), along_y, shadow=False, mj=mj)
    fx0, fx1, fy0, fy1 = FENCE
    hx1, hy0 = HALL[0] + HALL[2], HALL[1] - HALL[3]
    for d in (0.3, 0.3 + WALKWAY):  # an L-shaped walkway: back line from the left one to the far wall
        x, y = fx0 - d, fy1 + d
        _box(world, m["yellow"], ((x + hx1) / 2, y, z), ((hx1 - x) / 2, 0.04, z), shadow=False, mj=mj)
        _box(world, m["yellow"], (x, (hy0 + y) / 2, z), ((y - hy0) / 2, 0.04, z), along_y, shadow=False, mj=mj)
    height, post = 1.8, 0.03
    xs, ys = np.linspace(fx0, fx1, 5), np.linspace(fy0, fy1, 6)
    corners = [(x, y) for x in xs for y in (fy0, fy1)] + [(x, y) for y in ys[1:-1] for x in (fx0, fx1)]
    for x, y in corners:
        _box(world, m["yellow"], (x, y, height / 2), (post, post, height / 2), mj=mj)
    segments = ([((xs[i], y), (xs[i + 1], y)) for y in (fy0, fy1) for i in range(len(xs) - 1)]
                + [((x, ys[i]), (x, ys[i + 1])) for x in (fx0, fx1) for i in range(len(ys) - 1)])
    upright = _axis_quat((1, 0, 0), np.pi / 2)  # local z across the panel, local y up
    for (ax, ay), (bx, by) in segments:
        length = np.hypot(bx - ax, by - ay) / 2 - post
        along_y = abs(by - ay) > 1e-9
        turn = _axis_quat((0, 0, 1), np.pi / 2) if along_y else np.array([1.0, 0, 0, 0])
        cx, cy = (ax + bx) / 2, (ay + by) / 2
        _box(world, m["mesh"], (cx, cy, 1.0), (length, 0.75, 0.002), _quat_mul(turn, upright), shadow=False, mj=mj)
        for zz in (0.24, 1.76):
            _box(world, m["yellow"], (cx, cy, zz), (length, 0.012, 0.012), turn, mj=mj)


def _plane(body, mat, pos, half, quat, rgba=None, mj=None):
    g = body.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, pos=list(pos), size=[*half, 1.0], quat=list(quat), contype=0,
                      conaffinity=0, group=2, material=mat)
    if rgba is not None:
        g.rgba = list(rgba)
    g.castshadow = False
    return g


def _hall(spec, mj, m: dict) -> None:
    """Walls of a factory hall round the cell (planes facing in, so a camera outside sees through them), with a
    painted dado, ribbed cladding and a strip of windows, and steel columns along them."""
    world = spec.worldbody
    cx, cy, hx, hy = HALL
    up = _axis_quat((1, 0, 0), np.pi / 2)
    down = _axis_quat((1, 0, 0), -np.pi / 2)
    turn = _axis_quat((0, 0, 1), np.pi / 2)
    walls = [((cx, cy + hy), hx, up), ((cx, cy - hy), hx, down),
             ((cx + hx, cy), hy, _quat_mul(turn, down)), ((cx - hx, cy), hy, _quat_mul(turn, up))]
    for (x, y), half, quat in walls:
        for (z0, z1), mat in (((0.0, 1.2), m["dado"]), ((1.2, 5.2), m["cladding"]), ((5.2, 6.4), m["windows"]),
                              ((6.4, 7.2), m["cladding"])):
            _plane(world, mat, (x, y, (z0 + z1) / 2), (half, (z1 - z0) / 2), quat, mj=mj)
    for x in np.arange(cx - hx + 3.0, cx + hx - 1.0, 6.0):
        for y in (cy - hy + 0.2, cy + hy - 0.2):
            _box(world, m["column"], (x, y, 3.6), (0.15, 0.15, 3.6), shadow=False, mj=mj)
    for y in np.arange(cy - hy + 4.0, cy + hy - 1.0, 6.0):
        for x in (cx - hx + 0.2, cx + hx - 0.2):
            _box(world, m["column"], (x, y, 3.6), (0.15, 0.15, 3.6), shadow=False, mj=mj)


def _rack(spec, mj, m: dict) -> None:
    """A kick plate, an aluminium top, vents and a status light per slot on the charging rack."""
    rack = next((g for g in spec.geoms if g.name == "rack"), None)
    if rack is None:
        return
    (x, y, z), (hx, hy, hz) = rack.pos, rack.size
    body = rack.parent
    _box(body, m["steel"], (x, y, 0.035), (hx + 0.003, hy + 0.003, 0.035), rgba=(0.16, 0.17, 0.18, 1), mj=mj)
    _contact(body, m, x, y, hx + 0.06, hy + 0.06, mj)
    _box(body, m["alu"], (x, y, z + hz + 0.003), (hx + 0.004, hy + 0.004, 0.003), mj=mj)
    for side in (1, -1):
        for k in range(6):
            _box(body, m["plastic"], (x + side * (hx + 0.0004), y, 0.16 + 0.035 * k), (0.0006, hy * 0.6, 0.006),
                 rgba=(0.05, 0.05, 0.06, 1), shadow=False, mj=mj)
    for g in spec.geoms:
        if g.name.startswith("cradle_"):
            _box(body, m["glow_green"], (x + hx + 0.0008, g.pos[1], z + hz - 0.05), (0.001, 0.012, 0.004),
                 shadow=False, mj=mj)


def _contact(body, m: dict, x: float, y: float, hx: float, hy: float, mj) -> None:
    """A soft dark patch on the floor round the foot of a stand, for the ambient occlusion the renderer lacks."""
    _box(body, m["contact"], (x, y, 0.0004), (hx, hy, 0.0003), shadow=False, mj=mj)


def _base_plate(g, mj, m: dict) -> None:
    """A steel plate bolted to the floor under a stand that stands on it."""
    box = g.type == mj.mjtGeom.mjGEOM_BOX
    hz = g.size[2] if box else g.size[1]
    if abs(g.pos[2] - hz) > 1e-3:
        return
    half = max(g.size[0], g.size[1] if box else g.size[0]) + 0.05
    body = g.parent
    _contact(body, m, g.pos[0], g.pos[1], half + 0.05, half + 0.05, mj)
    _box(body, m["steel"], (g.pos[0], g.pos[1], 0.006), (half, half, 0.006), rgba=(0.22, 0.23, 0.25, 1), mj=mj)
    for sx in (-1, 1):
        for sy in (-1, 1):
            bolt = body.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, pos=[g.pos[0] + sx * (half - 0.025),
                                 g.pos[1] + sy * (half - 0.025), 0.015], size=[0.009, 0.004, 0], contype=0,
                                 conaffinity=0, group=2, material=m["motor"], rgba=[0.6, 0.62, 0.65, 1])
            bolt.castshadow = False


def _geoms_by_rgba(spec, rgba) -> list:
    return [g for g in spec.geoms if np.allclose(g.rgba, rgba, atol=2e-3)]


def _swap_cell(spec, mj, m: dict) -> None:
    """Materials for the stands, rack, pad, grippers, batteries and drone of the swap cell, and its propellers."""
    names = {g.name: g for g in spec.geoms if g.name}
    for g in _geoms_by_rgba(spec, (0.55, 0.57, 0.6, 1)):
        g.material = m["rack"] if g.name == "rack" else m["steel"]
        g.rgba = [0.86, 0.87, 0.86, 1] if g.name == "rack" else [0.30, 0.31, 0.33, 1]
        if g.name != "rack" and g.parent.name == "world":
            _base_plate(g, mj, m)
    for g in _geoms_by_rgba(spec, (0.78, 0.8, 0.83, 1)):
        g.material, g.rgba = m["alu"], [0.80, 0.81, 0.83, 1]
    if "pad" in names:
        names["pad"].material, names["pad"].rgba = m["rubber"], [0.11, 0.11, 0.12, 1]
    for g in _geoms_by_rgba(spec, (0.95, 0.95, 0.95, 1)):
        g.material = m["paint"]
    for g in _geoms_by_rgba(spec, (0.2, 0.4, 0.75, 1)):
        g.material, g.rgba = m["plastic"], [0.10, 0.11, 0.13, 1]
        body = g.parent
        _box(body, m["glow_blue"], (g.pos[0] + 0.0045, g.pos[1], g.pos[2] + 0.02), (0.0008, 0.012, 0.0025), mj=mj)
    for name in ("a_palm", "b_palm"):
        if name in names:
            names[name].material = m["anodised"]
    for g in spec.geoms:
        if g.name.endswith(("pad_l", "pad_r")) and g.name[:2] in ("a_", "b_"):
            g.material, g.rgba = m["rubber"], [0.13, 0.13, 0.14, 1]
    drone = next((b for b in spec.bodies if b.name == "drone"), None)
    if drone is None:
        return
    for g in drone.geoms:
        if g.name in ("lip", "lip_ramp"):  # a metal catch, so the yellow latch tooth and button stand out against it
            g.material, g.rgba = m["alu"], [0.80, 0.81, 0.83, 1]
        elif np.allclose(g.rgba, (0.22, 0.23, 0.25, 1), atol=2e-3) or (
                np.allclose(g.rgba, (0.12, 0.12, 0.13, 1), atol=2e-3) and g.type == mj.mjtGeom.mjGEOM_CAPSULE
                and abs(g.fromto[2] - g.fromto[5]) < 1e-6):
            g.material, g.rgba = m["carbon"], [0.55, 0.56, 0.6, 1]
        elif np.allclose(g.rgba, (0.12, 0.12, 0.13, 1), atol=2e-3):
            g.material, g.rgba = m["plastic"], [0.07, 0.07, 0.08, 1]
        elif np.allclose(g.rgba, (0.3, 0.3, 0.32, 1), atol=2e-3):
            g.material, g.rgba = m["plastic"], [0.09, 0.09, 0.1, 1]
            r, h = g.size[0], g.size[1]
            bell = drone.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, pos=[g.pos[0], g.pos[1], g.pos[2] + h * 0.35],
                                  size=[r * 1.04, h * 0.62, 0], contype=0, conaffinity=0, group=2,
                                  material=m["motor"], rgba=[0.62, 0.64, 0.68, 1])
            bell.mass = 0
            led = drone.add_geom(type=mj.mjtGeom.mjGEOM_SPHERE, pos=[g.pos[0], g.pos[1], g.pos[2] - h - 0.004],
                                 size=[0.005, 0, 0], contype=0, conaffinity=0, group=2,
                                 material=m["glow_green"] if g.pos[0] > 0 else m["glow_red"])
            led.castshadow = False
        elif g.name.startswith("rotor"):
            g.rgba = [0.08, 0.08, 0.09, 0.0]
            hub = [g.pos[0], g.pos[1], g.pos[2] + 0.002]
            turn = 1 if int(g.name[-1]) % 2 == 0 else -1
            for k in (0, 1):
                pos, quat = _blade_pose(hub, k, turn, 0.6)
                drone.add_geom(name=f"look_{g.name}_blade{k}", type=mj.mjtGeom.mjGEOM_ELLIPSOID, pos=list(pos),
                               quat=list(quat), size=list(PROP_BLADE), contype=0, conaffinity=0, group=2,
                               material=m["plastic"], rgba=[0.07, 0.07, 0.08, 1])
            drone.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, pos=[hub[0], hub[1], hub[2] + 0.002],
                           size=[0.007, 0.003, 0], contype=0, conaffinity=0, group=2, material=m["motor"],
                           rgba=[0.75, 0.76, 0.78, 1])
    for k in (1, 2):
        battery = next((b for b in spec.bodies if b.name == f"battery_{k}"), None)
        if battery is None:
            continue
        band = next((g for g in battery.geoms if not g.name and g.type == mj.mjtGeom.mjGEOM_BOX), None)
        colour = (0.2, 0.45, 0.9) if band is None else tuple(band.rgba[:3])
        tex = _Spec(spec)
        tex.texture(f"look_label_{k}", label(colour, f"BATTERY {k}"))
        mat = tex.material(f"look_label_{k}", (1, 1, 1, 1), f"look_label_{k}", (1, 1), uniform=False, specular=0.25,
                           shininess=0.35)
        if band is not None:
            band.rgba = [band.rgba[0], band.rgba[1], band.rgba[2], 0.0]
        body_geom = next((g for g in battery.geoms if g.name == f"battery_{k}"), None)
        if body_geom is not None:
            body_geom.material, body_geom.rgba = m["shell"], [0.72, 0.74, 0.77, 1]
        for side in (1, -1):
            angle = -side * np.pi / 2
            _box(battery, mat, (0.0, side * 0.0323, 0.0), (0.058, 0.0145, 0.0002),
                 (np.cos(angle / 2), np.sin(angle / 2), 0, 0), mj=mj)
        tex.texture(f"look_top_{k}", top_label(colour, k))
        top = tex.material(f"look_top_{k}", (1, 1, 1, 1), f"look_top_{k}", (1, 1), uniform=False, specular=0.25,
                           shininess=0.35)
        _box(battery, top, (-0.028, 0.0, 0.0202), (0.046, 0.027, 0.0002), mj=mj)
        _box(battery, m["plastic"], (0.059, 0.0, 0.0202), (0.0175, 0.0185, 0.0003), rgba=(0.04, 0.04, 0.045, 1),
             mj=mj)  # a dark bezel round the latch button
        for g in spec.geoms:
            if g.parent.name == f"button_{k}":
                g.material, g.rgba = m["button"], [1.0, 0.78, 0.05, 1]


def build(path, preset: str = "full"):
    """The spec of the model at path with the look added (compile it for rendering only)."""
    import mujoco

    shadowsize, samples = PRESETS[preset]
    spec = mujoco.MjSpec.from_file(str(path))
    probe = spec.compile()
    spec.stat.extent, spec.stat.center = float(probe.stat.extent), list(probe.stat.center)
    spec.visual.quality.shadowsize = shadowsize
    spec.visual.quality.offsamples = samples
    spec.visual.map.fogstart, spec.visual.map.fogend = 9.0 / spec.stat.extent, 30.0 / spec.stat.extent  # metres
    spec.visual.map.shadowscale = 0.6
    s = _Spec(spec)
    m = _materials(s)
    _lights(spec, mujoco)
    _sky(spec, mujoco)
    _floor(spec, mujoco, m, fenced=any(b.name == "drone" for b in spec.bodies))
    _hall(spec, mujoco, m)
    _rack(spec, mujoco, m)
    _swap_cell(spec, mujoco, m)
    for mat in spec.materials:
        if mat.name in ("black", "jointgray", "linkgray", "urblue"):
            mat.specular, mat.shininess = {"black": (0.35, 0.45), "urblue": (0.25, 0.3)}.get(mat.name, (0.5, 0.6))
    for g in spec.geoms:
        if g.material in ("urblue", "jointgray"):
            g.castshadow = False  # small curved caps: their own shadow map speckles them
    return spec


def load(path, width: int = 1280, height: int = 720, preset: str = "full"):
    """(model, data) of the model at path with the look, for rendering only, with an offscreen buffer to fit."""
    import mujoco

    model = build(path, preset).compile()
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)  # the lights sit in the world: place them once
    return model, data


def renderer(model, height: int, width: int):
    """mujoco.Renderer for a look model, with distance fog on."""
    import mujoco

    r = mujoco.Renderer(model, height, width)
    scene = getattr(r, "scene", None)
    if scene is not None:
        scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = 1
    return r


_VIGNETTES = {}


def grade(rgb: np.ndarray, contrast: float = 0.15, vignette: float = 0.22) -> np.ndarray:
    """A camera-like finish for a rendered frame: a gentle S-curve, a touch of warmth and a soft vignette."""
    v = np.arange(256) / 255.0
    curve = v - contrast * np.sin(2 * np.pi * v) / (2 * np.pi)
    lut = np.clip(np.stack([curve * 1.012, curve, curve * 0.985], axis=1), 0, 1) * 255
    h, w = rgb.shape[:2]
    if (h, w) not in _VIGNETTES:
        y, x = np.mgrid[0:h, 0:w]
        r = np.hypot((x - w / 2) / (w / 2), (y - h / 2) / (h / 2)) / np.sqrt(2)
        _VIGNETTES[(h, w)] = (1 - vignette * r ** 2.2).astype(np.float32)[..., None]
    out = np.stack([lut[rgb[..., k], k] for k in range(3)], axis=-1).astype(np.float32)
    return (out * _VIGNETTES[(h, w)] + 0.5).astype(np.uint8)


def spin(model, phase: float, level: float) -> None:
    """Turns the propellers to phase (rad) and fades in their blur disc with level (0 stopped, 1 full speed)."""
    import mujoco

    for i in range(4):
        disc = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"rotor{i}")
        if disc < 0:
            return
        hub = model.geom_pos[disc] + np.array([0.0, 0.0, 0.002])
        turn = 1 if i % 2 == 0 else -1
        model.geom_rgba[disc, 3] = 0.22 * level
        for k in (0, 1):
            blade = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"look_rotor{i}_blade{k}")
            pos, quat = _blade_pose(hub, k, turn, phase + 0.6)
            model.geom_pos[blade], model.geom_quat[blade] = pos, quat
            model.geom_rgba[blade, 3] = 1.0 - 0.55 * level


def rotors(states, times, t: float, spool_s: float = 1.0, rate: float = 25.0):
    """(phase, level) of the propellers at sim time t of a logged run: they spool up over spool_s from the start of
    the takeoff step and turn at rate rad per sim second (slow enough to read as turning in a video)."""
    import bisect

    i = max(bisect.bisect_right(times, t) - 1, 0)
    if states[i].get("step") != "takeoff":
        return 0.0, 0.0
    start = i
    while start > 0 and states[start - 1].get("step") == "takeoff":
        start -= 1
    run = t - times[start]
    level = min(1.0, max(0.0, run / spool_s))
    return rate * (run - spool_s / 2 if run > spool_s else run * run / (2 * spool_s)), level
