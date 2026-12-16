"""Render-only detail for the plug insertion cell: F/T sensor, gripper, module, socket, its motion stage and stands.

Every collision shape keeps its size and place: plain boxes are drawn as rounded parts of the same size, and parts
with no physics (stands, base plates, back wall) are drawn round them. Physics never sees any of it.
"""

import numpy as np

MATERIALS = {  # rgba, specular, shininess, reflectance
    "dr_alu": ((0.74, 0.76, 0.79, 1), 0.7, 0.6, 0.04),
    "dr_alu_dark": ((0.38, 0.40, 0.43, 1), 0.5, 0.5, 0.0),
    "dr_graphite": ((0.13, 0.14, 0.16, 1), 0.4, 0.45, 0.0),
    "dr_rubber": ((0.05, 0.05, 0.06, 1), 0.1, 0.1, 0.0),
    "dr_module": ((0.11, 0.30, 0.58, 1), 0.45, 0.55, 0.02),
    "dr_lug": ((0.93, 0.52, 0.12, 1), 0.3, 0.4, 0.0),
    "dr_gold": ((0.86, 0.66, 0.28, 1), 0.9, 0.8, 0.05),
    "dr_rail": ((0.50, 0.53, 0.57, 1), 0.6, 0.6, 0.02),
    "dr_steel": ((0.52, 0.55, 0.58, 1), 0.5, 0.5, 0.02),
    "dr_paint": ((0.88, 0.89, 0.90, 1), 0.25, 0.3, 0.0),
    "dr_column": ((0.42, 0.45, 0.49, 1), 0.3, 0.35, 0.0),
    "dr_label": ((0.95, 0.95, 0.93, 1), 0.1, 0.2, 0.0),
    "dr_led": ((0.15, 0.95, 0.45, 1), 0.2, 0.2, 0.0),
}

MATERIAL_RGBA = [0.5, 0.5, 0.5, 1]  # a geom rgba other than this default overrides its material's colour


def applies(spec) -> bool:
    return all(spec.body(name) is not None for name in ("tool", "payload", "socket", "anchor"))


def _rounded(spec, done: set, half, r: float) -> str:
    """Name of a convex mesh: a box of these half sizes with its edges rounded to radius r."""
    half = np.round(np.asarray(half, float), 5)
    name = "dr_rb_" + "_".join(f"{v * 1e4:.0f}" for v in (*half, r))
    if name not in done:
        inner, u = half - r, np.linspace(0, np.pi / 2, 6)
        pts = [[sx * (inner[0] + r * np.cos(a) * np.cos(b)), sy * (inner[1] + r * np.sin(a) * np.cos(b)),
                sz * (inner[2] + r * np.sin(b))]
               for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1) for a in u for b in u]
        spec.add_mesh(name=name, uservert=np.unique(np.round(pts, 7), axis=0).ravel().tolist())
        done.add(name)
    return name


class _Dresser:
    def __init__(self, spec, mj):
        self.spec, self.mj, self.meshes = spec, mj, set()
        for name, (rgba, specular, shininess, reflectance) in MATERIALS.items():
            spec.add_material(name=name, rgba=list(rgba), specular=specular, shininess=shininess,
                              reflectance=reflectance)

    def _geom(self, body, kind, mat, pos, size, quat=(1, 0, 0, 0), shadow=True, **kw):
        g = body.add_geom(type=kind, pos=list(pos), size=list(size), quat=list(quat), contype=0, conaffinity=0,
                          group=2, material=mat, mass=0, density=0, **kw)
        g.castshadow = shadow
        return g

    def box(self, body, mat, pos, half, quat=(1, 0, 0, 0), r=0.0, shadow=True):
        if r <= 0:
            return self._geom(body, self.mj.mjtGeom.mjGEOM_BOX, mat, pos, half, quat, shadow)
        mesh = _rounded(self.spec, self.meshes, half, r)
        return self._geom(body, self.mj.mjtGeom.mjGEOM_MESH, mat, pos, [0, 0, 0], quat, shadow, meshname=mesh)

    def cyl(self, body, mat, pos, radius, half, quat=(1, 0, 0, 0), shadow=True):
        return self._geom(body, self.mj.mjtGeom.mjGEOM_CYLINDER, mat, pos, [radius, half, 0], quat, shadow)


def _hide(geom) -> None:
    geom.group = 3  # drawn by its rounded twin instead


def _restyle(body, mat: str, keep=()) -> None:
    for g in body.geoms:
        if g.contype or g.conaffinity:
            if g.name not in keep:
                g.material, g.rgba = mat, MATERIAL_RGBA


Y_TO_X = (0.7071068, 0, 0, 0.7071068)
Z_TO_X = (0.7071068, 0, 0.7071068, 0)
Z_TO_Y = (0.7071068, -0.7071068, 0, 0)


def _tool(d: _Dresser, spec) -> None:
    """F/T sensor, adapter, gripper housing and fingers; the tool's z axis points at the module."""
    tool = spec.body("tool")
    for g in tool.geoms:
        if g.name in ("ft_body", "grip_body"):
            _hide(g)
    d.cyl(tool, "dr_alu", (0, 0, 0.0035), 0.0395, 0.0035)  # tool flange
    d.cyl(tool, "dr_alu_dark", (0, 0, 0.0195), 0.0375, 0.0125)  # F/T sensor body
    d.cyl(tool, "dr_alu", (0, 0, 0.0195), 0.0378, 0.0016)  # its parting line
    d.cyl(tool, "dr_graphite", (0.0, -0.0425, 0.0195), 0.006, 0.006, Z_TO_Y)  # sensor connector
    d.cyl(tool, "dr_alu", (0, 0, 0.0345), 0.042, 0.003)  # adapter plate
    d.box(tool, "dr_graphite", (0, 0, 0.0815), (0.061, 0.036, 0.044), r=0.008)  # gripper housing
    for x in (-0.0612, 0.0612):
        d.box(tool, "dr_alu", (x, 0, 0.083), (0.0008, 0.027, 0.034), r=0.0006, shadow=False)  # side covers
    d.box(tool, "dr_alu_dark", (0, 0, 0.1275), (0.056, 0.03, 0.002), r=0.0015)  # jaw guide
    d.cyl(tool, "dr_led", (0.042, -0.0365, 0.11), 0.003, 0.0006, Z_TO_Y, shadow=False).rgba = [0.2, 1, 0.5, 1]
    for g in (spec.body("finger0").geoms + spec.body("finger1").geoms):
        g.material, g.rgba = ("dr_rubber" if g.name.startswith("pad") else "dr_alu"), MATERIAL_RGBA


def _module(d: _Dresser, spec) -> None:
    """The module the arm inserts: rounded housing, label, LED and gold contacts; front is -x."""
    body = spec.body("payload")
    for g in body.geoms:
        if g.type == d.mj.mjtGeom.mjGEOM_BOX and np.allclose(g.size, [0.0765, 0.0715, 0.0405]):
            _hide(g)
        elif g.conaffinity == 32:
            g.material, g.rgba = "dr_gold", MATERIAL_RGBA
        elif g.contype == 8:
            g.material, g.rgba = "dr_lug", MATERIAL_RGBA
        elif g.contype == 4:
            g.material, g.rgba = "dr_graphite", MATERIAL_RGBA
    d.box(body, "dr_module", (0.0175, 0, 0), (0.0765, 0.0715, 0.0405), r=0.007)
    d.box(body, "dr_label", (0.03, 0, 0.0406), (0.04, 0.045, 0.0004), shadow=False)
    d.box(body, "dr_graphite", (0.055, 0.03, 0.0411), (0.009, 0.009, 0.0002), shadow=False)  # code square
    d.box(body, "dr_graphite", (0.03, -0.012, 0.0411), (0.025, 0.0015, 0.0002), shadow=False)  # text line
    for y in (-0.0716, 0.0716):
        for k in range(5):
            d.box(body, "dr_graphite", (0.005 + 0.012 * k, y, 0), (0.0025, 0.0004, 0.022), shadow=False)
    d.box(body, "dr_graphite", (0.0941, 0, 0), (0.0004, 0.055, 0.03), r=0.0003, shadow=False)  # rear panel
    d.cyl(body, "dr_led", (0.078, 0.05, 0.0407), 0.003, 0.0004, shadow=False).rgba = [0.2, 1, 0.5, 1]


def _socket(d: _Dresser, spec, show_debris: bool) -> None:
    """Rails on a base plate, a back wall holding the gold plug pins, and a collar round the lead-in."""
    body = spec.body("socket")
    _restyle(body, "dr_rail", keep=("debris",))
    for g in body.geoms:
        if g.name == "debris":
            g.material, g.rgba = "dr_rubber", [0.35, 0.25, 0.15, 1 if show_debris else 0]
            g.group = 2 if show_debris else 3
    plug = spec.body("plug")
    for g in plug.geoms:
        g.material, g.rgba = "dr_gold", MATERIAL_RGBA
    d.box(body, "dr_graphite", (0.028, 0, -0.064), (0.142, 0.104, 0.006), r=0.003)  # base plate
    for y in (-0.05, 0.05):
        for x in (-0.07, 0.0, 0.07):
            d.box(body, "dr_alu_dark", (x, y, -0.053), (0.004, 0.004, 0.005))  # rail posts
    d.box(body, "dr_graphite", (-0.114, 0, -0.012), (0.01, 0.104, 0.058), r=0.004)  # back wall
    d.box(body, "dr_alu_dark", (-0.1035, 0, -0.002), (0.0006, 0.05, 0.016), shadow=False)  # pin header
    for (y, z, hy, hz) in ((0.096, 0, 0.008, 0.072), (-0.096, 0, 0.008, 0.072), (0, 0.065, 0.088, 0.007),
                           (0, -0.065, 0.088, 0.007)):
        d.box(body, "dr_alu_dark", (0.168, y, z), (0.004, hy, hz), r=0.002)  # collar round the lead-in
    d.box(body, "dr_paint", (0.01, 0, -0.1), (0.1, 0.09, 0.03), r=0.006)  # motion stage carriage
    d.box(body, "dr_graphite", (0.01, 0.0901, -0.1), (0.07, 0.0004, 0.012), shadow=False)  # its access panel


def _stands(d: _Dresser, spec, socket_xyz, stage_bottom: float) -> None:
    """Fixed parts: a base plate under the arm and a column under the motion stage."""
    world = spec.worldbody
    d.box(world, "dr_steel", (0, 0, 0.004), (0.16, 0.16, 0.005), r=0.002)
    for sx in (-1, 1):
        for sy in (-1, 1):
            d.cyl(world, "dr_alu", (0.13 * sx, 0.13 * sy, 0.011), 0.008, 0.003)
    x, y = socket_xyz[0] + 0.01, socket_xyz[1]
    top = stage_bottom - 0.006
    d.box(world, "dr_steel", (x, y, 0.008), (0.17, 0.17, 0.008), r=0.003)  # foot
    d.box(world, "dr_column", (x, y, (0.016 + top - 0.012) / 2), (0.07, 0.07, (top - 0.012 - 0.016) / 2), r=0.008)
    d.box(world, "dr_steel", (x, y, top - 0.006), (0.105, 0.095, 0.006), r=0.003)  # top flange
    d.box(world, "dr_rubber", (x, y, top + 0.004), (0.085, 0.075, 0.008), r=0.004)  # bellows under the stage


def dress(spec, mj, probe, show_debris: bool = False) -> None:
    """Adds the detail to spec; probe is the compiled model before the look (for where the socket sits)."""
    import mujoco

    data = mujoco.MjData(probe)
    mujoco.mj_kinematics(probe, data)
    socket = data.xpos[probe.body("socket").id]
    d = _Dresser(spec, mj)
    _tool(d, spec)
    _module(d, spec)
    _socket(d, spec, show_debris)
    _stands(d, spec, socket, socket[2] - 0.13)
