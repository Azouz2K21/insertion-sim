"""Render-only look of a cell: lights with a clean key shadow, a polished concrete floor and a factory hall round it.
Physics never sees it: it changes a copy of the model used for drawing only.

    model, data = look.load(path, 1920, 1080)                 the full look, for stills
    model, data = look.load(path, 1280, 720, preset="live")   lighter shadows for a real-time view
    renderer = look.renderer(model, 1080, 1920)               mujoco.Renderer with the look's fog turned on
    frame = look.grade(renderer.render())                     a camera-like finish (contrast, warmth, vignette)

Everything added is visual: geoms with contype and conaffinity 0 on existing bodies, lights, textures and materials
made here with numpy, no joints or bodies, so qpos and the body list stay those of the XML. Textures are procedural.
"""

import numpy as np

import dress

# shadow map size and MSAA samples: full for stills, live for a real-time view
PRESETS = {"full": (8192, 8), "live": (2048, 4)}
SKY_TOP, SKY_HORIZON = (0.80, 0.83, 0.87), (0.93, 0.94, 0.95)
HALL = (9.0, 8.0)  # half sizes of the hall round the cell (m)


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


def powder(n: int = 256, seed: int = 5) -> np.ndarray:
    """Powder coat: a faint orange-peel texture."""
    rng = np.random.default_rng(seed)
    return _rgb(0.9 + 0.1 * (_noise(n, 1.3, rng) - 0.5) + 0.03 * (rng.random((n, n)) - 0.5))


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


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def _axis_quat(axis, angle):
    s = np.sin(angle / 2)
    return np.array([np.cos(angle / 2), *(s * np.asarray(axis, float))])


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
    s.texture("look_powder", powder())
    s.texture("look_cladding", cladding())
    s.texture("look_windows", windows())
    return {
        "floor": s.material("look_floor", (0.78, 0.79, 0.80, 1), "look_concrete", (1 / 3, 1 / 3), specular=0.3,
                            shininess=0.5),
        "dado": s.material("look_dado", (0.40, 0.44, 0.47, 1), "look_powder", (1, 1), specular=0.15, shininess=0.2,
                           emission=0.2),
        "cladding": s.material("look_cladding", (0.86, 0.87, 0.88, 1), "look_cladding", (1, 1), specular=0.1,
                               shininess=0.2, emission=0.3),
        "windows": s.material("look_windows", (1, 1, 1, 1), "look_windows", (1 / 1.5, 1 / 1.2), emission=0.55,
                              specular=0.4, shininess=0.8),
        "column": s.material("look_column", (0.30, 0.34, 0.40, 1), "look_powder", (4, 4), specular=0.3,
                             shininess=0.35),
    }


def _lights(spec, mj, target) -> None:
    """One shadow-casting key light; a top light, a fill and a cool rim light without shadows (a top light's shadow
    map streaks upright tubes, and several shadow casters leave ghost copies); almost no headlight."""
    for light in list(spec.lights):
        spec.delete(light)
    spot, sun = mj.mjtLightType.mjLIGHT_SPOT, mj.mjtLightType.mjLIGHT_DIRECTIONAL
    lights = [  # offset from the target, kind, diffuse, specular, cutoff (deg), casts a shadow
        ((0.9, 3.4, 4.2), spot, np.array([0.80, 0.78, 0.74]), 0.45, 38, True),
        ((0.0, 0.0, 5.4), sun, np.array([0.24, 0.24, 0.24]), 0.1, 45, False),
        ((-3.4, 0.9, 2.5), spot, np.array([0.34, 0.36, 0.40]), 0.15, 50, False),
        ((2.0, -3.4, 2.6), sun, np.array([0.18, 0.20, 0.24]), 0.3, 45, False),
    ]
    for offset, kind, diffuse, specular, cutoff, shadow in lights:
        pos = target + np.array(offset)
        top = kind == sun and offset[2] > 5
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


def _floor(spec, mj, m: dict) -> None:
    """Polished concrete to the horizon."""
    planes = [g for g in spec.geoms if g.type == mj.mjtGeom.mjGEOM_PLANE]
    if not planes:
        planes = [spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, contype=0, conaffinity=0)]
    for g in planes:
        g.size = [30.0, 30.0, 0.05]
        g.material, g.rgba = m["floor"], [0.78, 0.79, 0.80, 1.0]


def _plane(body, mat, pos, half, quat, rgba=None, mj=None):
    g = body.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, pos=list(pos), size=[*half, 1.0], quat=list(quat), contype=0,
                      conaffinity=0, group=2, material=mat)
    if rgba is not None:
        g.rgba = list(rgba)
    g.castshadow = False
    return g


def _hall(spec, mj, m: dict, centre) -> None:
    """Walls of a factory hall round the cell (planes facing in, so a camera outside sees through them), with a
    painted dado, ribbed cladding and a strip of windows, and steel columns along them."""
    world = spec.worldbody
    (cx, cy), (hx, hy) = centre, HALL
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


def _target(probe) -> np.ndarray:
    """Where the lights aim: halfway between the arm's base and the socket, else the model's centre."""
    import mujoco

    names = [probe.body(i).name for i in range(probe.nbody)]
    if "socket" not in names:
        return np.array([*probe.stat.center[:2], 0.6])
    data = mujoco.MjData(probe)
    mujoco.mj_kinematics(probe, data)
    return np.array([*(data.xpos[probe.body("socket").id][:2] / 2), 0.6])


def build(path, preset: str = "full", debris: bool = False):
    """The spec of the model at path with the look added (compile it for rendering only); debris shows the
    cell's foreign object, which only some scenarios turn on."""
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
    target = _target(probe)
    _lights(spec, mujoco, target)
    _sky(spec, mujoco)
    _floor(spec, mujoco, m)
    _hall(spec, mujoco, m, target[:2])
    if dress.applies(spec):
        dress.dress(spec, mujoco, probe, debris)
    for mat in spec.materials:
        if mat.name in ("black", "jointgray", "linkgray", "urblue"):
            mat.specular, mat.shininess = {"black": (0.35, 0.45), "urblue": (0.25, 0.3)}.get(mat.name, (0.5, 0.6))
    for g in spec.geoms:
        if g.material in ("urblue", "jointgray"):
            g.castshadow = False  # small curved caps: their own shadow map speckles them
    return spec


def load(path, width: int = 1280, height: int = 720, preset: str = "full", debris: bool = False):
    """(model, data) of the model at path with the look, for rendering only, with an offscreen buffer to fit."""
    import mujoco

    model = build(path, preset, debris).compile()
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
