import os
import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

import look  # noqa: E402

CELL = Path(look.__file__).resolve().parents[1] / "models" / "cell.xml"


def physics(model):
    """What the physics depends on, per body and joint."""
    return {
        "nq": model.nq, "nv": model.nv, "nu": model.nu, "neq": model.neq,
        "bodies": [model.body(i).name for i in range(model.nbody)],
        "joints": [model.joint(i).name for i in range(model.njnt)],
        "mass": model.body_mass.copy(), "inertia": model.body_inertia.copy(), "qpos0": model.qpos0.copy(),
    }


@pytest.mark.parametrize("preset", sorted(look.PRESETS))
def test_the_look_keeps_bodies_joints_and_qpos(preset):
    plain = mujoco.MjModel.from_xml_path(str(CELL))
    model, data = look.load(CELL, 1920, 1080, preset)
    a, b = physics(plain), physics(model)
    for key in a:
        assert np.array_equal(a[key], b[key]) if isinstance(a[key], np.ndarray) else a[key] == b[key], key
    assert model.vis.global_.offwidth >= 1920 and model.vis.quality.shadowsize == look.PRESETS[preset][0]
    assert model.nlight > 1 and model.light_castshadow.any()


def test_added_geoms_never_collide_and_the_old_ones_keep_their_contacts():
    plain = mujoco.MjModel.from_xml_path(str(CELL))
    model, _ = look.load(CELL, 640, 480)
    names = {model.geom(i).name: i for i in range(model.ngeom) if model.geom(i).name}
    for i in range(plain.ngeom):
        name = plain.geom(i).name
        if name:
            j = names[name]
            assert model.geom_contype[j] == plain.geom_contype[i]
            assert model.geom_conaffinity[j] == plain.geom_conaffinity[i]
            assert model.geom_bodyid[j] == plain.geom_bodyid[i]
    colliding = lambda m: sum(1 for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i])  # noqa: E731
    assert model.ngeom > plain.ngeom and colliding(model) == colliding(plain)


def test_the_cell_gets_a_concrete_floor():
    model, _ = look.load(CELL, 640, 480)
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, "look_floor")
    planes = [i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE]
    assert any(model.geom_matid[i] == floor for i in planes)


def test_textures_are_made_here_and_small():
    for pixels in (look.concrete(), look.powder(), look.cladding(), look.windows()):
        assert pixels.dtype == np.uint8 and pixels.nbytes <= 1024 * 1024 * 3
    assert look.concrete().std() > 2  # not flat


@pytest.mark.skipif(sys.platform.startswith("linux") and not os.environ.get("DISPLAY")
                    and os.environ.get("MUJOCO_GL") not in ("egl", "osmesa"), reason="no OpenGL context")
def test_the_look_renders():
    model, data = look.load(CELL, 320, 240, "live")
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = (-0.4, 0.3, 0.5), 2.5, -150.0, -12.0
    try:
        renderer = look.renderer(model, 240, 320)
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"no OpenGL context: {e}")
    with renderer:
        renderer.update_scene(data, camera=camera)
        img = renderer.render()
    assert img.shape == (240, 320, 3) and img.std() > 10


def test_the_debris_shows_only_when_asked():
    for debris in (False, True):
        model, _ = look.load(CELL, 320, 240, debris=debris)
        g = model.geom("debris")
        assert (model.geom_rgba[g.id][3] > 0) == debris and (model.geom_group[g.id] == 2) == debris


def test_each_hidden_collision_box_has_a_drawn_twin_on_its_body():
    model, _ = look.load(CELL, 320, 240)
    hidden = [i for i in range(model.ngeom) if model.geom_group[i] == 3 and model.geom_contype[i]]
    assert hidden
    for i in hidden:
        twins = [j for j in range(model.ngeom) if model.geom_bodyid[j] == model.geom_bodyid[i]
                 and model.geom_group[j] == 2 and not model.geom_contype[j]]
        assert twins, model.geom(i).name
