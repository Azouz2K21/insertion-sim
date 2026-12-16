import math
import tomllib
from pathlib import Path

import numpy as np
import pytest

import fidelity

FAKE = Path(__file__).resolve().with_name("fake_swap.py")


def test_rotation_helpers_agree():
    axis = np.array([0.0, 0.0, 1.0])
    r = fidelity.axis_angle(axis, math.pi / 2)
    assert np.allclose(r @ [1, 0, 0], [0, 1, 0])
    q = np.array([math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)])
    assert np.allclose(fidelity.quat_mat(q), r)


@pytest.mark.parametrize("model", ["cell.xml", "swap_cell.xml"])
def test_mujoco_bias_torques_match_our_newton_euler_sum(model):
    pytest.importorskip("mujoco")
    r = fidelity.check_bias(model, poses=10, seed=3)
    assert r["dofs"] >= 6 and r["largest_torque"] > 50
    assert r["max_error"] <= fidelity.BIAS_TOL, r["max_error"]


def test_a_nudged_hanging_arm_keeps_its_energy_and_the_drift_is_first_order():
    mj = pytest.importorskip("mujoco")
    coarse = fidelity.check_energy("swap_cell.xml", seconds=4.0)
    fine = fidelity.check_energy("swap_cell.xml", seconds=4.0, dt=0.00025)
    rk4 = fidelity.check_energy("swap_cell.xml", seconds=2.0, integrator=int(mj.mjtIntegrator.mjINT_RK4))
    assert coarse["ok"] and fine["ok"] and rk4["ok"], (coarse["drift_pct"], fine["drift_pct"], rk4["drift_pct"])
    assert coarse["integrator"] == "IMPLICITFAST" and coarse["dt_s"] == 0.0005 and coarse["max_kinetic_j"] > 0.1
    assert 0.3 < fine["drift_pct"] / coarse["drift_pct"] < 0.7
    assert rk4["drift_pct"] < 1e-5


def test_the_energy_copy_has_no_losses_constraints_or_slides():
    mj = pytest.importorskip("mujoco")
    m = fidelity.conservative("swap_cell.xml")
    assert not np.any(m.dof_damping) and not np.any(m.dof_armature) and not np.any(m.jnt_stiffness)
    assert m.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_CONSTRAINT)
    assert all(t != fidelity.SLIDE for t in m.jnt_type)


def test_a_battery_in_its_slot_and_the_drone_on_the_pad_stay_put():
    pytest.importorskip("mujoco")
    rest = fidelity.check_rest(seconds=1.5)
    assert set(rest) == {"battery_2 in slot 2", "drone on the pad"}
    for name, r in rest.items():
        assert r["ok"], (name, {k: v for k, v in r.items() if k != "series"})
    assert abs(rest["drone on the pad"]["weight_n"] - 2.01 * 9.81) < 0.05


def test_scenario_copies_change_only_the_step_and_the_name(tmp_path):
    path = fidelity.scenario_with_dt(fidelity.ROOT / "scenarios" / "nominal.toml", 0.000125, tmp_path)
    a = tomllib.loads((fidelity.ROOT / "scenarios" / "nominal.toml").read_text(encoding="utf-8"))
    b = tomllib.loads(path.read_text(encoding="utf-8"))
    assert b["physics_dt_s"] == 0.000125 and b["name"] == "nominal_dt125us"
    assert {k: v for k, v in a.items() if k not in ("physics_dt_s", "name")} == \
        {k: v for k, v in b.items() if k not in ("physics_dt_s", "name")}


def test_convergence_verdicts_and_a_swap_without_a_step_option():
    assert fidelity.converged([10.0, 10.4, 10.5])["ok"]
    assert not fidelity.converged([10.0, 14.0, 20.0])["ok"]
    assert fidelity.converged([1, None, 2])["ok"] is None
    assert fidelity.run_swap(FAKE) is None


def test_plots_draw_each_check(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("matplotlib")
    results = {"bias": [fidelity.check_bias("cell.xml", poses=3)],
               "energy": [fidelity.check_energy("cell.xml", seconds=0.5)],
               "rest": fidelity.check_rest(seconds=0.6),
               "convergence": {"dt_s": [0.0005, 0.00025, 0.000125], "insertion": {"peak_push_n": [70, 71, 71.2]},
                               "swap": "skipped"}}
    paths = fidelity.plots(results, tmp_path)
    assert [p.name for p in paths] == ["fidelity_bias.png", "fidelity_energy.png", "fidelity_rest.png",
                                       "fidelity_convergence.png"]
    assert all(p.stat().st_size > 5000 for p in paths)
    stripped = fidelity.strip(results)
    assert "pairs" not in stripped["bias"][0] and "series" not in stripped["rest"]["drone on the pad"]
