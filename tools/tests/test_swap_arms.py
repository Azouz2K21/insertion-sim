import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

import swap_arms

FAKE = Path(__file__).resolve().with_name("fake_swap.py")
ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def log(tmp_path_factory):
    out = tmp_path_factory.mktemp("run")
    subprocess.run([sys.executable, str(FAKE), "--seed", "1", "--out", str(out), "--log-jsonl", str(out / "run.jsonl")],
                   check=True, capture_output=True)
    return out / "run.jsonl"


def test_manipulability_vanishes_at_the_wrist_singularity_and_matches_the_batch_form():
    arm = swap_arms.robot()
    q = [0.3, -1.2, 1.4, -1.9, -1.5, 0.2]
    assert swap_arms.manipulability(q, arm) > 0.1
    # Wrist 2 at zero lines up the wrist 1 and wrist 3 axes.
    assert swap_arms.manipulability([0.3, -1.2, 1.4, -1.9, 0.0, 0.2], arm) < 1e-6
    qs = np.random.default_rng(1).uniform(-3, 3, (20, 6))
    batch = swap_arms.manipulability_many(qs, arm)
    assert np.allclose(batch, [swap_arms.manipulability(q, arm) for q in qs], atol=1e-12)


def test_dh_tcp_and_jacobian_match_the_mujoco_model():
    mujoco = pytest.importorskip("mujoco")
    m = mujoco.MjModel.from_xml_path(str(ROOT / "models" / "swap_cell.xml"))
    d = mujoco.MjData(m)
    arm = swap_arms.robot()
    names = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
             "wrist_3_joint"]
    rng = np.random.default_rng(2)
    for prefix in ("a_", "b_"):
        ids = [m.joint(prefix + n).id for n in names]
        for _ in range(5):
            q = rng.uniform(-2.5, 2.5, 6)
            for j, v in zip(ids, q):
                d.qpos[m.jnt_qposadr[j]] = v
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            mount = m.body(prefix + "mount").id
            site = m.site(prefix + "tcp").id
            r = d.xmat[mount].reshape(3, 3)
            tcp = r.T @ (d.site_xpos[site] - d.xpos[mount])
            assert np.allclose(tcp, swap_arms.chain(q, arm)[-1][:3, 3], atol=1e-9)
            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, jp, jr, site)
            cols = [m.jnt_dofadr[j] for j in ids]
            j = np.vstack([jp[:, cols], jr[:, cols]])
            assert math.isclose(math.sqrt(np.linalg.det(j @ j.T)), swap_arms.manipulability(q, arm), rel_tol=1e-9)


def test_steps_come_from_the_events_and_the_end_opens_after_end():
    hello = {"steps": ["a", "b"]}
    events = [{"t": 0, "text": "step 1 a started"}, {"t": 2, "text": "step 1 a done"},
              {"t": 2, "text": "step 2 b started"}, {"t": 3.5, "text": "safe stop: x"}]
    rows = swap_arms.windows(hello, events)
    assert rows == [("a", 0, 2), ("b", 2, 3.5), ("after_end", 3.5, math.inf)]
    assert swap_arms.slot_of(1.99, rows) == "a" and swap_arms.slot_of(3.5, rows) == "after_end"


def test_per_step_peaks_and_tightest_margins(log):
    r = swap_arms.analyse_file(log)
    assert r["slots"][:2] == ["pick_drone", "carry_to_swap"] and r["slots"][-1] == "after_end"
    a = r["arms"]["A"]["pick_drone"]
    assert 0 < a["torque_pct"][3] <= 100 * 20 / 56 + 1e-9 and a["samples"] == 8
    assert 0 < a["tracking_rms_mm"] <= a["tracking_max_mm"] <= 0.3
    assert a["manipulability_min"] > 0 and a["grip_n"] == 80.0
    # The remove step presses the button; the run-wide peak in the checks lands in that step.
    assert r["forces"]["remove_battery"]["button_n"] == 20.0 and r["forces"]["pick_drone"]["button_n"] == 0.0
    t = r["tightest"]
    assert t["A"]["torque_pct"]["joint"] in range(3, 6) and t["button_n"]["limit"] == 30
    assert "| Tightest | Arm A | Arm B |" in swap_arms.markdown(r)
    both = swap_arms.combine([r, json.loads(json.dumps(r))])
    assert both["runs"] == 2 and both["arms"]["B"]["pick_drone"]["samples"] == 16


def test_the_cli_writes_tables_json_and_a_plot(log, tmp_path):
    pytest.importorskip("matplotlib")
    png = tmp_path / "arms.png"
    assert swap_arms.main([str(log), "--plot", str(png), "--json", str(tmp_path / "a.json")]) == 0
    assert png.stat().st_size > 10000
    assert json.loads((tmp_path / "a.json").read_text())["samples"] > 0
