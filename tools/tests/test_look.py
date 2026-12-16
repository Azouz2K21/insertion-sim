import os
import sys

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

import live  # noqa: E402
import live_mock  # noqa: E402
import look  # noqa: E402

SWAP = live.ROOT / "models" / "swap_cell.xml"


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
    plain = mujoco.MjModel.from_xml_path(str(SWAP))
    model, data = look.load(SWAP, 1920, 1080, preset)
    a, b = physics(plain), physics(model)
    for key in a:
        assert np.array_equal(a[key], b[key]) if isinstance(a[key], np.ndarray) else a[key] == b[key], key
    assert model.vis.global_.offwidth >= 1920 and model.vis.quality.shadowsize == look.PRESETS[preset][0]
    assert model.nlight > 1 and model.light_castshadow.any()


def test_added_geoms_never_collide_and_the_old_ones_keep_their_contacts():
    plain = mujoco.MjModel.from_xml_path(str(SWAP))
    model, _ = look.load(SWAP, 640, 480)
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


def test_propellers_spin_in_the_render_model_only():
    model, data = look.load(SWAP, 640, 480)
    blade = model.geom("look_rotor0_blade0").id
    look.spin(model, 0.0, 0.0)
    still = model.geom_quat[blade].copy()
    look.spin(model, 1.0, 1.0)
    assert not np.allclose(model.geom_quat[blade], still) and model.geom_rgba[model.geom("rotor0").id, 3] > 0
    mujoco.mj_kinematics(model, data)
    states = [{"t": 0.0, "step": "move_to_pad"}, {"t": 1.0, "step": "takeoff"}, {"t": 3.0, "step": "takeoff"}]
    times = [s["t"] for s in states]
    assert look.rotors(states, times, 0.5) == (0.0, 0.0)
    assert look.rotors(states, times, 1.5)[1] == pytest.approx(0.5) and look.rotors(states, times, 3.0)[1] == 1.0


def test_the_mock_cell_and_the_insertion_cell_load_with_the_look():
    model, _ = look.load(live.ROOT / live_mock.MODEL, 640, 480, "live")
    assert model.nq == live_mock.Mock().hello()["nq"]
    cell, _ = look.load(live.ROOT / "models" / "cell.xml", 640, 480)
    assert any(cell.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE for i in range(cell.ngeom))


def test_textures_are_made_here_and_small():
    for pixels in (look.concrete(), look.hazard(), look.carbon(), look.brushed(), look.label((0.2, 0.4, 0.9), "B")):
        assert pixels.dtype == np.uint8 and pixels.nbytes <= 1024 * 1024 * 3
    assert look.concrete().std() > 2  # not flat


@pytest.mark.skipif(sys.platform.startswith("linux") and not os.environ.get("DISPLAY")
                    and os.environ.get("MUJOCO_GL") not in ("egl", "osmesa"), reason="no OpenGL context")
def test_the_look_renders():
    model, data = look.load(SWAP, 320, 240, "live")
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = (0.9, 0.0, 0.6), 3.0, 105.0, -30.0
    try:
        renderer = look.renderer(model, 240, 320)
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"no OpenGL context: {e}")
    with renderer:
        renderer.update_scene(data, camera=camera)
        img = renderer.render()
    assert img.shape == (240, 320, 3) and img.std() > 10
