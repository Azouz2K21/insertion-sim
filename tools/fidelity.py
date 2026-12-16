"""Whole-system fidelity checks of the two MuJoCo cells, independent of the drive model.

    python tools/fidelity.py                      bias, energy and rest checks; JSON in results/fidelity/
    python tools/fidelity.py --convergence        also the time-step convergence runs (builds needed, a few minutes)
    python tools/fidelity.py --images docs/images also the plots

(a) bias: MuJoCo's bias torques (gravity and velocity terms, qfrc_bias) against our own Newton-Euler sum over the
    model's bodies, at random poses and speeds of every UR10e: the insertion arm and both swap arms.
(b) energy: in a copy of each cell with damping, joint friction, armature, springs and all constraints off (and its
    slide joints frozen), the arms hang at rest, get random joint speeds up to 0.5 rad/s and swing freely for 10 s;
    their energy (kinetic plus gravity, our own sum over the bodies) must stay within 1 % of the peak kinetic energy
    with the cells' integrator and 0.5 ms step, halve its drift at 0.25 ms, and stay within 0.001 % with RK4.
(c) convergence: insertion nominal at 0.5, 0.25 and 0.125 ms physics steps (scenario copies), and swap seed 1 when
    the binary has a physics step option; which metrics converge.
(d) rest: the charged battery in its rack slot and the drone (with its latched battery) on the takeoff pad, both
    arms held at home, settle without drift or jitter beyond the limits below.
"""

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "models"
G = 9.81
HINGE, SLIDE = 3, 2
# (a) Largest allowed difference between MuJoCo's bias torque and ours, N m (or N for slides).
BIAS_TOL = 1e-6
# (b) Largest allowed energy drift over the swing, % of the largest kinetic energy reached: with the cells'
# integrator and step (first order, so the drift halves with the step), and with RK4 (fourth order).
ENERGY_TOL_PCT = 1.0
ENERGY_TOL_RK4_PCT = 0.001
ENERGY_S = 10.0
ENERGY_NUDGE = 0.5  # rad/s, random per joint; swap seed 1 peaks at 0.75 rad/s (arm A base and wrist 2)
# (d) Rest: settle time, then over the rest of the window: drift, speed and support force limits.
REST_S, SETTLE_S = 5.0, 0.5
DRIFT_MM, SPEED_MM_S, FORCE_PCT, JITTER_PCT = 0.1, 1.0, 1.0, 2.0
# Joint angles near each swap arm's home pose (crates/swap/src/cell.rs HOME_SEEDS); the arms are held there in (d).
HOME = {"a_": [-0.215, -1.278, -1.593, 2.872, -1.786, 0.0], "b_": [-2.361, -1.432, -1.189, -2.091, 1.571, 0.78]}
ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
              "wrist_3_joint")
OPEN_M = 0.045


def mujoco():
    import mujoco as mj

    return mj


def load(name):
    return mujoco().MjModel.from_xml_path(str(MODELS / name))


def quat_mat(q) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def axis_angle(axis, angle) -> np.ndarray:
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def fixed_trees(m) -> list[int]:
    """Bodies whose chain to the world has only hinge and slide joints (the arms, their loads, the socket)."""
    keep = []
    for b in range(1, m.nbody):
        ok, c = True, b
        while c > 0:
            js = range(m.body_jntadr[c], m.body_jntadr[c] + m.body_jntnum[c])
            ok &= all(m.jnt_type[j] in (HINGE, SLIDE) for j in js)
            c = m.body_parentid[c]
        if ok:
            keep.append(b)
    return keep


def motion(m, qpos, qvel, bodies, mocap=None) -> dict:
    """Our forward pass: per body its frame, centre of mass, angular velocity and acceleration, centre of mass
    velocity and acceleration (zero joint accelerations), and each joint's world axis and anchor.
    A mocap body sits at its (pos, quat) in `mocap`, at rest."""
    n = m.nbody
    rot, pos = [np.eye(3)] * n, [np.zeros(3)] * n
    w, al, v, a, ref = ([np.zeros(3)] * n for _ in range(5))
    com, vc, ac, inertia, joints = {}, {}, {}, {}, {}
    for b in bodies:
        par = m.body_parentid[b]
        k = m.body_mocapid[b]
        if k >= 0 and mocap is not None:
            r_b, p_b = quat_mat(mocap[1][k]), np.array(mocap[0][k])
        else:
            r_b = rot[par] @ quat_mat(m.body_quat[b])
            p_b = pos[par] + rot[par] @ m.body_pos[b]
        w_b, al_b, ref_b = w[par], al[par], p_b
        d = p_b - ref[par]
        v_b = v[par] + np.cross(w[par], d)
        a_b = a[par] + np.cross(al[par], d) + np.cross(w[par], np.cross(w[par], d))
        for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
            axis = r_b @ m.jnt_axis[j]
            anchor = p_b + r_b @ m.jnt_pos[j]
            th = qpos[m.jnt_qposadr[j]] - m.qpos0[m.jnt_qposadr[j]]
            qd = qvel[m.jnt_dofadr[j]]
            joints[j] = (axis, anchor)
            if m.jnt_type[j] == HINGE:
                d = anchor - ref_b
                v_b = v_b + np.cross(w_b, d)
                a_b = a_b + np.cross(al_b, d) + np.cross(w_b, np.cross(w_b, d))
                turn = axis_angle(axis, th)
                r_b, p_b = turn @ r_b, anchor + turn @ (p_b - anchor)
                al_b = al_b + np.cross(w_b, axis * qd)
                w_b = w_b + axis * qd
                ref_b = anchor
            else:
                p_b = p_b + axis * th
                a_b = a_b + 2 * np.cross(w_b, axis * qd)
                v_b = v_b + axis * qd
        rot[b], pos[b], w[b], al[b], v[b], a[b], ref[b] = r_b, p_b, w_b, al_b, v_b, a_b, ref_b
        c = p_b + r_b @ m.body_ipos[b]
        d = c - ref_b
        com[b] = c
        vc[b] = v_b + np.cross(w_b, d)
        ac[b] = a_b + np.cross(al_b, d) + np.cross(w_b, np.cross(w_b, d))
        ri = r_b @ quat_mat(m.body_iquat[b])
        inertia[b] = ri @ np.diag(m.body_inertia[b]) @ ri.T
    return {"rot": rot, "pos": pos, "w": w, "al": al, "com": com, "vc": vc, "ac": ac, "inertia": inertia,
            "joints": joints}


def bias(m, qpos, qvel, bodies, mocap=None) -> dict:
    """Our bias force per dof (Newton-Euler with zero joint accelerations): dof -> N m or N."""
    k = motion(m, qpos, qvel, bodies, mocap)
    g = np.array(m.opt.gravity)
    force, moment = {}, {}
    for b in bodies:
        f = m.body_mass[b] * (k["ac"][b] - g)
        i = k["inertia"][b]
        moment[b] = i @ k["al"][b] + np.cross(k["w"][b], i @ k["w"][b]) + np.cross(k["com"][b], f)
        force[b] = f
    for b in reversed(bodies):
        par = m.body_parentid[b]
        if par in force:
            force[par] = force[par] + force[b]
            moment[par] = moment[par] + moment[b]
    out = {}
    for j, (axis, anchor) in k["joints"].items():
        b = m.jnt_bodyid[j]
        dof = m.jnt_dofadr[j]
        if m.jnt_type[j] == HINGE:
            out[dof] = float(axis @ (moment[b] - np.cross(anchor, force[b])))
        else:
            out[dof] = float(axis @ force[b])
    return out


def random_state(m, rng, bodies) -> tuple[np.ndarray, np.ndarray]:
    qpos, qvel = m.qpos0.copy(), np.zeros(m.nv)
    for b in bodies:
        for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
            lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-math.pi, math.pi)
            lo, hi = max(lo, -math.pi), min(hi, math.pi)
            qpos[m.jnt_qposadr[j]] = rng.uniform(lo, hi)
            qvel[m.jnt_dofadr[j]] = rng.uniform(-1.5, 1.5) if m.jnt_type[j] == HINGE else rng.uniform(-0.05, 0.05)
    return qpos, qvel


def check_bias(model="swap_cell.xml", poses=50, seed=1) -> dict:
    """(a) Max difference between qfrc_bias and our Newton-Euler sum over random poses and speeds."""
    mj = mujoco()
    m = load(model)
    d = mj.MjData(m)
    bodies = fixed_trees(m)
    rng = np.random.default_rng(seed)
    worst, scale, pairs = 0.0, 0.0, []
    for _ in range(poses):
        d.qpos[:], d.qvel[:] = random_state(m, rng, bodies)
        d.mocap_pos[:] += rng.uniform(-0.05, 0.05, d.mocap_pos.shape)
        mj.mj_forward(m, d)
        ours = bias(m, d.qpos, d.qvel, bodies, (d.mocap_pos, d.mocap_quat))
        for dof, tau in ours.items():
            err = abs(tau - d.qfrc_bias[dof])
            worst, scale = max(worst, err), max(scale, abs(tau))
            pairs.append((int(dof), float(d.qfrc_bias[dof]), tau))
    return {"model": model, "poses": poses, "dofs": len(ours), "max_error": worst, "largest_torque": scale,
            "limit": BIAS_TOL, "ok": bool(worst <= BIAS_TOL), "pairs": pairs}


def energy(m, d, bodies) -> tuple[float, float]:
    """Kinetic and gravity energy of these bodies, J, from our own forward pass."""
    k = motion(m, d.qpos, d.qvel, bodies)
    ke = sum(0.5 * m.body_mass[b] * k["vc"][b] @ k["vc"][b] + 0.5 * k["w"][b] @ k["inertia"][b] @ k["w"][b]
             for b in bodies)
    pe = sum(m.body_mass[b] * G * k["com"][b][2] for b in bodies)
    return float(ke), float(pe)


def conservative(model) -> object:
    """A copy of the cell with damping, joint friction, armature, springs and every constraint off, and its slide
    joints (fingers, floating plug, carrier, buttons) frozen: without their limits they would fly apart."""
    mj = mujoco()
    spec = mj.MjSpec.from_file(str(MODELS / model))
    for j in [j for j in spec.joints if j.type == mj.mjtJoint.mjJNT_SLIDE]:
        spec.delete(j)
    for k in list(spec.keys):
        spec.delete(k)
    m = spec.compile()
    m.dof_damping[:] = 0.0
    m.dof_frictionloss[:] = 0.0
    m.dof_armature[:] = 0.0
    m.jnt_stiffness[:] = 0.0
    m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONSTRAINT)
    return m


def hanging(model) -> np.ndarray:
    """qpos with every arm hanging at its stable rest under gravity (found in a heavily damped copy)."""
    mj = mujoco()
    m = conservative(model)
    m.dof_damping[:] = 20.0
    d = mj.MjData(m)
    for b in fixed_trees(m):
        for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
            if m.body(b).name.endswith("upper_arm_link"):
                d.qpos[m.jnt_qposadr[j]] = 1.3
    for _ in range(int(20.0 / m.opt.timestep)):
        mj.mj_step(m, d)
    return d.qpos.copy()


def check_energy(model="swap_cell.xml", seconds=ENERGY_S, seed=1, integrator=None, dt=None, nudge=ENERGY_NUDGE,
                 every_s=0.01) -> dict:
    """(b) Arms hanging at rest, nudged with random joint speeds, swing freely; energy drift against time,
    as % of the largest kinetic energy reached."""
    mj = mujoco()
    m = conservative(model)
    if integrator is not None:
        m.opt.integrator = integrator
    if dt is not None:
        m.opt.timestep = dt
    d = mj.MjData(m)
    bodies = fixed_trees(m)
    d.qpos[:] = hanging(model)
    rng = np.random.default_rng(seed)
    for b in bodies:
        for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
            d.qvel[m.jnt_dofadr[j]] = rng.uniform(-nudge, nudge)
    mj.mj_forward(m, d)
    t, e, ke_max = [], [], 0.0
    every = max(1, int(round(every_s / m.opt.timestep)))
    for i in range(int(round(seconds / m.opt.timestep)) + 1):
        if i % every == 0:
            ke, pe = energy(m, d, bodies)
            t.append(d.time)
            e.append(ke + pe)
            ke_max = max(ke_max, ke)
        mj.mj_step(m, d)
    e = np.array(e)
    drift = float(np.max(np.abs(e - e[0])))
    pct = 100.0 * drift / ke_max
    rk4 = m.opt.integrator == int(mj.mjtIntegrator.mjINT_RK4)
    limit = ENERGY_TOL_RK4_PCT if rk4 else ENERGY_TOL_PCT
    return {"model": model, "integrator": mj.mjtIntegrator(m.opt.integrator).name.removeprefix("mjINT_"),
            "dt_s": m.opt.timestep, "seconds": seconds, "nudge_rad_s": nudge, "max_kinetic_j": ke_max,
            "max_drift_j": drift, "drift_pct": pct, "limit_pct": limit, "ok": bool(pct <= limit), "t": t,
            "e": (e - e[0]).tolist()}


def body_set(m, root) -> list[int]:
    """A body and its descendants."""
    out = [root]
    for b in range(root + 1, m.nbody):
        if m.body_parentid[b] in out:
            out.append(b)
    return out


def support(m, d, bodies) -> np.ndarray:
    """Total contact force on these bodies from everything else, world frame, N."""
    mj = mujoco()
    total, f6 = np.zeros(3), np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if (b1 in bodies) == (b2 in bodies):
            continue
        mj.mj_contactForce(m, d, i, f6)
        f = c.frame.reshape(3, 3).T @ f6[:3]
        total += f if b2 in bodies else -f
    return total


def hold_arms(m, d, adr) -> None:
    for q_adr, v_adr, value in adr:
        d.qpos[q_adr] = value
        d.qvel[v_adr] = 0.0


def check_rest(seconds=REST_S, settle=SETTLE_S) -> dict:
    """(d) Battery 2 in rack slot 2 and the drone with battery 1 on the takeoff pad, arms held at home."""
    mj = mujoco()
    m = load("swap_cell.xml")
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    adr = []
    for prefix, q in HOME.items():
        for name, value in zip(ARM_JOINTS, q):
            j = m.joint(prefix + name).id
            adr.append((m.jnt_qposadr[j], m.jnt_dofadr[j], value))
        for f in ("finger_l", "finger_r"):
            j = m.joint(prefix + f).id
            adr.append((m.jnt_qposadr[j], m.jnt_dofadr[j], OPEN_M))
    drone, battery = m.body("drone").id, m.body("battery_1").id
    pad = m.site("pad_drone").id
    r0, p0 = d.xmat[drone].reshape(3, 3).copy(), d.xpos[drone].copy()
    rb, pb = d.xmat[battery].reshape(3, 3).copy(), d.xpos[battery].copy()
    r_new, p_new = d.site_xmat[pad].reshape(3, 3).copy(), d.site_xpos[pad] + np.array([0, 0, 0.0005])
    for body, (r, p) in ((drone, (r_new, p_new)), (battery, (r_new @ r0.T @ rb, p_new + r_new @ r0.T @ (pb - p0)))):
        q_adr = m.jnt_qposadr[m.body_jntadr[body]]
        d.qpos[q_adr:q_adr + 3] = p
        quat = np.zeros(4)
        mj.mju_mat2Quat(quat, r.flatten())
        d.qpos[q_adr + 3:q_adr + 7] = quat
    hold_arms(m, d, adr)
    mj.mj_forward(m, d)
    parts = {"battery_2 in slot 2": body_set(m, m.body("battery_2").id),
             "drone on the pad": body_set(m, drone) + body_set(m, battery)}
    weight = {k: G * sum(m.body_mass[b] for b in v) for k, v in parts.items()}
    track = {k: {"t": [], "p": [], "speed": [], "fz": [], "rot": []} for k in parts}
    every = 4
    for i in range(int(round(seconds / m.opt.timestep))):
        hold_arms(m, d, adr)
        mj.mj_step(m, d)
        if i % every:
            continue
        for k, bodies in parts.items():
            main = bodies[0] if k.startswith("battery") else drone
            tr = track[k]
            tr["t"].append(d.time)
            tr["p"].append(d.xpos[main].copy())
            tr["rot"].append(d.xmat[main].reshape(3, 3).copy())
            dof = m.jnt_dofadr[m.body_jntadr[main]]
            tr["speed"].append(float(np.linalg.norm(d.qvel[dof:dof + 3])))
            tr["fz"].append(float(support(m, d, set(bodies))[2]))
    out = {}
    for k, tr in track.items():
        t = np.array(tr["t"])
        after = t >= settle
        p = np.array(tr["p"])
        p_settled = p[after][0]
        drift = 1000 * np.linalg.norm(p - p_settled, axis=1)
        r_settled = tr["rot"][int(np.argmax(after))]
        turn = [math.degrees(math.acos(min(1.0, max(-1.0, (np.trace(r_settled.T @ r) - 1) / 2))))
                for r in tr["rot"]]
        speed = 1000 * np.array(tr["speed"])
        fz = 100 * np.array(tr["fz"]) / weight[k]
        row = {"weight_n": weight[k], "drift_mm": float(drift[after].max()), "turn_deg": float(np.max(
            np.array(turn)[after])), "speed_max_mm_s": float(speed[after].max()),
               "speed_rms_mm_s": float(np.sqrt(np.mean(speed[after] ** 2))),
               "support_mean_pct": float(fz[after].mean()), "support_std_pct": float(fz[after].std()),
               "limits": {"drift_mm": DRIFT_MM, "speed_max_mm_s": SPEED_MM_S, "support_error_pct": FORCE_PCT,
                          "support_std_pct": JITTER_PCT}}
        row["ok"] = bool(row["drift_mm"] <= DRIFT_MM and row["speed_max_mm_s"] <= SPEED_MM_S
                         and abs(row["support_mean_pct"] - 100) <= FORCE_PCT and row["support_std_pct"] <= JITTER_PCT)
        row["series"] = {"t": t.tolist(), "drift_mm": drift.tolist(), "speed_mm_s": speed.tolist(),
                         "support_pct": fz.tolist()}
        out[k] = row
    return out


def scenario_with_dt(src: Path, dt: float, folder: Path) -> Path:
    """A copy of a scenario with another physics step and its own name."""
    text = src.read_text(encoding="utf-8")
    name = tomllib.loads(text)["name"]
    tag = f"{name}_dt{dt * 1e6:g}us"
    lines = []
    for line in text.splitlines():
        if line.startswith("physics_dt_s"):
            line = f"physics_dt_s = {dt!r}"
        elif line.startswith("name ="):
            line = f'name = "{tag}"'
        lines.append(line)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{tag}.toml"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return path


CONVERGENCE_DT = (0.0005, 0.00025, 0.000125)
INSERTION_METRICS = ("peak_push_n", "insertion_time_s", "final_position_error_mm", "final_side_load_n",
                     "misalignment_deg", "tracking_rms_mm", "tracking_max_mm", "seated_pull_n")
SWAP_METRICS = ("sim_time_s", "peak_button_force_n", "peak_drone_contact_n", "max_tracking_error_mm",
                "release_gap_mm", "depleted_slot_error_mm", "lift_m")


# A metric has converged when halving the step from 0.25 to 0.125 ms changes it by at most 5 %, or by at most this
# much for metrics that sit near zero (unit by suffix).
CONVERGED_PCT = 5.0
ABS_TOL = {"_mm": 0.02, "_deg": 0.02, "_n": 0.5, "_s": 0.01, "_m": 0.005}


def abs_tol(metric) -> float:
    return next((v for k, v in ABS_TOL.items() if metric.endswith(k)), 0.0)


def converged(values, rel=CONVERGED_PCT / 100, abs_tol=0.0) -> dict:
    """Whether the change from the middle to the finest step is small: within rel of the value or abs_tol."""
    v = [x for x in values if isinstance(x, (int, float)) and not isinstance(x, bool)]
    if len(v) < 3:
        return {"ok": None, "change_pct": None}
    d1, d2 = abs(v[1] - v[0]), abs(v[2] - v[1])
    scale = max(abs(v[2]), 1e-9)
    small = d2 <= abs_tol or d2 / scale <= rel
    return {"ok": bool(small), "change_pct": 100.0 * d2 / scale,
            "coarse_change_pct": 100.0 * d1 / scale}


def run_insertion(dts=CONVERGENCE_DT, seed=1, out=ROOT / "out" / "fidelity", port=8320) -> dict:
    """Insertion nominal at each physics step through tools/run.py; metric -> values in dt order."""
    rows = {}
    for dt in dts:
        path = scenario_with_dt(ROOT / "scenarios" / "nominal.toml", dt, out / "scenarios")
        name = tomllib.loads(path.read_text(encoding="utf-8"))["name"]
        subprocess.run([sys.executable, str(ROOT / "tools" / "run.py"), str(path), "--out", str(out / "runs"),
                        "--first-port", str(port)], cwd=ROOT, capture_output=True, text=True, timeout=3600)
        summary = json.loads((out / "runs" / name / str(seed) / "summary.json").read_text(encoding="utf-8"))
        rows[dt] = summary
    return {m: [rows[dt].get("metrics", {}).get(m) for dt in dts] for m in INSERTION_METRICS} | {
        "outcome": [rows[dt].get("outcome") for dt in dts]}


def swap_has_dt_option(binary) -> bool:
    import swap_sweep

    try:
        text = subprocess.run(swap_sweep.command(binary) + ["--help"], capture_output=True, text=True,
                              timeout=60).stdout
    except OSError:
        return False
    return "--physics-dt" in text


def run_swap(binary, dts=CONVERGENCE_DT, seed=1, out=ROOT / "out" / "fidelity") -> dict | None:
    """Swap seed 1 at each physics step, if the binary can change it (`--physics-dt`); else None."""
    if not swap_has_dt_option(binary):
        return None
    rows = {}
    for dt in dts:
        folder = out / "swap" / f"dt{dt * 1e6:g}us"
        subprocess.run([str(binary), "--seed", str(seed), "--out", str(folder), "--physics-dt", repr(dt)], cwd=ROOT,
                       capture_output=True, timeout=3600)
        rows[dt] = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    return {m: [rows[dt].get("metrics", {}).get(m, rows[dt].get(m)) for dt in dts] for m in SWAP_METRICS} | {
        "outcome": [rows[dt].get("outcome") for dt in dts]}


def convergence(binary_dir=ROOT / "target" / "release", out=ROOT / "out" / "fidelity") -> dict:
    swap_bin = binary_dir / ("swap.exe" if os.name == "nt" else "swap")
    result = {"dt_s": list(CONVERGENCE_DT), "insertion": run_insertion(out=out)}
    swap = run_swap(swap_bin, out=out)
    result["swap"] = swap if swap is not None else "skipped: this swap binary has no --physics-dt option"
    for cell in ("insertion", "swap"):
        if isinstance(result[cell], dict):
            result[cell + "_converged"] = {k: converged(v, abs_tol=abs_tol(k)) for k, v in result[cell].items()
                                           if k != "outcome"}
    return result


def plots(results, images: Path) -> list[Path]:
    """One PNG per check, limits in red."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    images.mkdir(parents=True, exist_ok=True)
    paths = []
    if "bias" in results:
        fig, axes = plt.subplots(1, len(results["bias"]), figsize=(5 * len(results["bias"]), 4.2), squeeze=False)
        for ax, r in zip(axes[0], results["bias"]):
            p = np.array([(mj_v, ours) for _, mj_v, ours in r["pairs"]])
            err = np.abs(p[:, 0] - p[:, 1])
            ax.semilogy(np.abs(p[:, 0]), np.maximum(err, 1e-16), ".", ms=3, color="#1f6feb",
                        label=f"{r['dofs']} joints x {r['poses']} poses")
            ax.axhline(BIAS_TOL, color="red", lw=1.2, label=f"limit {BIAS_TOL:g}")
            ax.set_xlabel("|MuJoCo bias torque|, N m (N for slides)")
            ax.set_ylabel("|MuJoCo - Newton-Euler|, N m")
            ax.set_title(r["model"], fontsize=10)
            ax.legend(fontsize=8)
        fig.tight_layout()
        paths.append(images / "fidelity_bias.png")
        fig.savefig(paths[-1], dpi=100)
        plt.close(fig)
    if "energy" in results:
        models = sorted({r["model"] for r in results["energy"]})
        fig, axes = plt.subplots(1, len(models), figsize=(6 * len(models), 4.2), squeeze=False)
        for ax, model in zip(axes[0], models):
            rows = [r for r in results["energy"] if r["model"] == model]
            for r, colour in zip(rows, ("#1f6feb", "#2e9d58", "#8250df")):
                ax.plot(r["t"], 100 * np.array(r["e"]) / r["max_kinetic_j"], lw=1, color=colour,
                        label=f"{r['integrator'].lower()}, {r['dt_s'] * 1000:g} ms: {r['drift_pct']:.3g} %")
            ax.axhline(ENERGY_TOL_PCT, color="red", lw=1.2, label=f"limit {ENERGY_TOL_PCT:g} % (cell integrator)")
            ax.axhline(-ENERGY_TOL_PCT, color="red", lw=1.2)
            ax.set_xlabel("sim time, s")
            ax.set_ylabel("energy change, % of peak kinetic energy")
            ax.set_title(f"{model}: free swing from rest, nudged {rows[0]['nudge_rad_s']:g} rad/s", fontsize=10)
            ax.legend(fontsize=8)
        fig.tight_layout()
        paths.append(images / "fidelity_energy.png")
        fig.savefig(paths[-1], dpi=100)
        plt.close(fig)
    if "rest" in results:
        fig, axes = plt.subplots(3, len(results["rest"]), figsize=(6 * len(results["rest"]), 7.5), squeeze=False,
                                 sharex=True)
        for col, (name, r) in enumerate(results["rest"].items()):
            s = r["series"]
            for row, (key, label, limit) in enumerate((
                    ("drift_mm", "drift from the settled pose, mm", DRIFT_MM),
                    ("speed_mm_s", "speed, mm/s", SPEED_MM_S),
                    ("support_pct", "support force, % of weight", None))):
                ax = axes[row, col]
                ax.plot(s["t"], s[key], lw=0.9, color="#1f6feb")
                if limit is not None:
                    ax.axhline(limit, color="red", lw=1.2, label=f"limit {limit:g}")
                else:
                    for y in (100 - FORCE_PCT, 100 + FORCE_PCT):
                        ax.axhline(y, color="red", lw=1.2)
                    ax.set_ylim(100 - 5 * FORCE_PCT, 100 + 5 * FORCE_PCT)
                ax.axvline(SETTLE_S, color="#888", lw=0.8, ls=":")
                if key == "speed_mm_s":
                    ax.set_yscale("symlog", linthresh=1e-3)
                    ax.set_ylim(bottom=0)
                ax.set_ylabel(label, fontsize=8)
                if row == 0:
                    ax.set_title(name, fontsize=10)
            axes[-1, col].set_xlabel("sim time, s (dotted: end of settling)")
        fig.tight_layout()
        paths.append(images / "fidelity_rest.png")
        fig.savefig(paths[-1], dpi=100)
        plt.close(fig)
    conv = results.get("convergence")
    if conv:
        cells = [c for c in ("insertion", "swap") if isinstance(conv.get(c), dict)]
        keys = [(c, k) for c in cells for k in conv[c] if k != "outcome"
                and all(isinstance(x, (int, float)) for x in conv[c][k])]
        cols = 4
        rows = math.ceil(len(keys) / cols)
        fig, axes = plt.subplots(rows, cols, figsize=(4 * cols, 2.9 * rows), squeeze=False)
        dts = [x * 1000 for x in conv["dt_s"]]
        for ax, (c, k) in zip(axes.flat, keys):
            v = np.array(conv[c][k], dtype=float)
            ax.plot(dts, 100 * (v - v[-1]) / max(abs(v[-1]), 1e-9), "-o", ms=4, color="#1f6feb")
            for y in (CONVERGED_PCT, -CONVERGED_PCT):
                ax.axhline(y, color="red", lw=1.1)
            ax.set_xscale("log")
            ax.set_xticks(dts, [f"{x:g}" for x in dts])
            ax.minorticks_off()
            ax.invert_xaxis()
            ax.set_title(f"{c}: {k} ({v[-1]:.4g} at {dts[-1]:g} ms)", fontsize=8)
            ax.set_xlabel("physics step, ms", fontsize=8)
            ax.set_ylabel("% from the finest step", fontsize=7)
            ax.tick_params(labelsize=7)
        for ax in list(axes.flat)[len(keys):]:
            ax.axis("off")
        fig.tight_layout()
        paths.append(images / "fidelity_convergence.png")
        fig.savefig(paths[-1], dpi=100)
        plt.close(fig)
    return paths


def strip(results) -> dict:
    """The results without their long series, for the JSON file."""
    out = json.loads(json.dumps(results))
    for r in out.get("bias", []):
        r.pop("pairs", None)
    for r in out.get("energy", []):
        r.pop("t", None)
        r.pop("e", None)
    for r in out.get("rest", {}).values():
        r.pop("series", None)
    return out


def run_all(convergence_runs=False) -> dict:
    mj = mujoco()
    results = {"mujoco": mj.__version__,
               "bias": [check_bias("cell.xml"), check_bias("swap_cell.xml")],
               "energy": [check_energy("cell.xml"), check_energy("cell.xml", dt=0.00025),
                          check_energy("cell.xml", integrator=int(mj.mjtIntegrator.mjINT_RK4)),
                          check_energy("swap_cell.xml"), check_energy("swap_cell.xml", dt=0.00025),
                          check_energy("swap_cell.xml", integrator=int(mj.mjtIntegrator.mjINT_RK4))],
               "rest": check_rest()}
    if convergence_runs:
        results["convergence"] = convergence()
    return results


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "fidelity", help="folder for checks.json")
    ap.add_argument("--images", type=Path, help="write the plots here")
    ap.add_argument("--convergence", action="store_true", help="also run the time-step convergence (builds needed)")
    args = ap.parse_args(argv)
    results = run_all(args.convergence)
    if not args.convergence and (args.out / "checks.json").exists():
        old = json.loads((args.out / "checks.json").read_text(encoding="utf-8"))
        if "convergence" in old:
            results["convergence"] = old["convergence"]
    if args.images:
        for p in plots(results, args.images):
            print("wrote", p)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "checks.json").write_text(json.dumps(strip(results), indent=1) + "\n", encoding="utf-8",
                                          newline="\n")
    ok = all(r["ok"] for r in results["bias"]) and all(r["ok"] for r in results["energy"]) and all(
        r["ok"] for r in results["rest"].values())
    for r in results["bias"]:
        print(f"bias {r['model']}: max error {r['max_error']:.2e} over {r['dofs']} joints x {r['poses']} poses "
              f"(largest {r['largest_torque']:.1f}), {'ok' if r['ok'] else 'FAIL'}")
    for r in results["energy"]:
        print(f"energy {r['model']} integrator {r['integrator']}: drift {r['drift_pct']:.4f} % of "
              f"{r['max_kinetic_j']:.1f} J, {'ok' if r['ok'] else 'FAIL'}")
    for k, r in results["rest"].items():
        print(f"rest {k}: drift {r['drift_mm']:.4f} mm, speed max {r['speed_max_mm_s']:.4f} mm/s, support "
              f"{r['support_mean_pct']:.2f} +- {r['support_std_pct']:.3f} %, {'ok' if r['ok'] else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
