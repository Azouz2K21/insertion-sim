"""Per-arm, per-step behaviour of one battery swap run, from its JSON-lines log (`swap --log-jsonl`).

    python tools/swap_arms.py out/swap/1/run.jsonl [--plot arms.png] [--markdown arms.md]

For each arm and each step: peak joint torque as % of the drive's limit (per joint), peak joint speed as % of the
joint's speed limit (models/robot.toml), peak and RMS TCP tracking error, the lowest manipulability (how far from a
singularity), the peak grip force; per step the peak button and drone contact forces. Then the tightest margin of each.

The log has a state every 33 ms of sim time, so torques, speeds and tracking errors are sampled peaks: a spike shorter
than that can be missed. Button and drone contact forces also use the run-wide peaks that each state line carries in
its checks (updated every physics step): the slot in which such a peak rises gets the exact value.
Manipulability comes from the UR10e DH table of models/robot.toml with the gripper TCP 0.105 m past the flange
(crates/swap/src/arm.rs); it does not depend on where an arm's base stands, so the log's joint angles are enough.
"""

import argparse
import json
import math
import sys
import tomllib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ROBOT = ROOT / "models" / "robot.toml"
TCP_M = 0.105
ARMS = ("A", "B")
# Floor of the swap's own reachability test (every station pose above it); drawn on the plots for scale.
MANIPULABILITY_FLOOR = 0.02
# Forces whose run-wide peak (every physics step) the state lines carry in their checks.
RUNNING = {"button_n": "peak_button_force_n", "drone_contact_n": "peak_drone_contact_n"}


def robot(path=ROBOT) -> dict:
    return tomllib.loads(Path(path).read_text(encoding="utf-8"))["arm"]


def chain(q, arm, tcp_m=TCP_M) -> list[np.ndarray]:
    """4x4 frames of the base, each joint (standard DH) and the TCP, base frame."""
    frames = [np.eye(4)]
    for th, d, a, al in zip(q, arm["dh_d"], arm["dh_a"], arm["dh_alpha"]):
        ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
        frames.append(frames[-1] @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                                             [0, sa, ca, d], [0, 0, 0, 1]]))
    tool = np.eye(4)
    tool[2, 3] = tcp_m
    frames.append(frames[-1] @ tool)
    return frames


def jacobian(q, arm, tcp_m=TCP_M) -> np.ndarray:
    """Geometric Jacobian at the TCP (6 x 6: linear rows then angular), base frame."""
    f = chain(q, arm, tcp_m)
    p = f[-1][:3, 3]
    cols = []
    for i in range(6):
        z, o = f[i][:3, 2], f[i][:3, 3]
        cols.append(np.concatenate([np.cross(z, p - o), z]))
    return np.array(cols).T


def manipulability(q, arm, tcp_m=TCP_M) -> float:
    j = jacobian(q, arm, tcp_m)
    return float(math.sqrt(max(np.linalg.det(j @ j.T), 0.0)))


def manipulability_many(qs, arm, tcp_m=TCP_M) -> np.ndarray:
    """Manipulability of each row of an N x 6 array of joint angles."""
    qs = np.asarray(qs, dtype=float).reshape(-1, 6)
    n = len(qs)
    frame = np.tile(np.eye(4), (n, 1, 1))
    origins, axes = [frame[:, :3, 3].copy()], [frame[:, :3, 2].copy()]
    for i, (d, a, al) in enumerate(zip(arm["dh_d"], arm["dh_a"], arm["dh_alpha"])):
        ct, st = np.cos(qs[:, i]), np.sin(qs[:, i])
        ca, sa = math.cos(al), math.sin(al)
        t = np.zeros((n, 4, 4))
        t[:, 0] = np.stack([ct, -st * ca, st * sa, a * ct], 1)
        t[:, 1] = np.stack([st, ct * ca, -ct * sa, a * st], 1)
        t[:, 2] = [0, sa, ca, d]
        t[:, 3] = [0, 0, 0, 1]
        frame = frame @ t
        origins.append(frame[:, :3, 3].copy())
        axes.append(frame[:, :3, 2].copy())
    tip = frame[:, :3, 3] + tcp_m * frame[:, :3, 2]
    j = np.concatenate([np.stack([np.cross(axes[i], tip - origins[i]) for i in range(6)], 2),
                        np.stack(axes[:6], 2)], 1)
    return np.sqrt(np.clip(np.linalg.det(j @ np.transpose(j, (0, 2, 1))), 0.0, None))


def read(path) -> tuple[dict, list[dict], list[dict]]:
    """hello, state lines and event lines of a JSON-lines log."""
    hello, states, events = {}, [], []
    with open(path, encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue
            d = json.loads(line)
            kind = d.get("type")
            if kind == "hello":
                hello = d
            elif kind == "state":
                states.append(d)
            elif kind == "event":
                events.append(d)
    return hello, states, events


def windows(hello, events) -> list[tuple[str, float, float]]:
    """(slot, start, end) of each step that started, then after_end from the end of the sequence."""
    names = hello.get("steps", [])
    starts, ends, finish = {}, {}, math.inf
    for e in events:
        words = e["text"].split()
        if len(words) == 4 and words[0] == "step" and words[2] in names:
            (starts if words[3] == "started" else ends if words[3] == "done" else {})[words[2]] = e["t"]
        if e["text"] == "sequence done" or e["text"].startswith("safe stop"):
            finish = min(finish, e["t"])
    rows = []
    for n in names:
        if n in starts:
            rows.append((n, starts[n], min(ends.get(n, math.inf), finish)))
    if math.isfinite(finish):
        rows.append(("after_end", finish, math.inf))
    return rows


def slot_of(t, rows) -> str | None:
    for name, start, end in rows:
        if start <= t < end:
            return name
    return None


def new_arm_slot() -> dict:
    return {"torque_pct": [0.0] * 6, "speed_pct": [0.0] * 6, "tracking_max_mm": 0.0, "_sq": 0.0, "samples": 0,
            "manipulability_min": math.inf, "grip_n": 0.0}


def analyse(hello, states, events, arm=None) -> dict:
    """Per arm and step peaks, RMS, minimum manipulability and forces; then the tightest margins."""
    arm = arm or robot()
    speed_limit = arm["max_joint_speed_rad_s"]
    rows = windows(hello, events)
    slots = [r[0] for r in rows]
    per_arm = {a: {s: new_arm_slot() for s in slots} for a in ARMS}
    forces = {s: {"button_n": 0.0, "drone_contact_n": 0.0} for s in slots}
    torque_limit = {}
    running = {key: 0.0 for key in RUNNING}
    manip = {a: manipulability_many([st["arms"][a]["q"] for st in states], arm) for a in ARMS} if states else {}
    for i, st in enumerate(states):
        slot = slot_of(st["t"], rows)
        checks = st.get("checks", {})
        f = st.get("forces", {})
        for key, check in RUNNING.items():
            # A run-wide peak that rose since the last sample happened in this slot: exact, not sampled.
            peak = checks.get(check, {}).get("value", 0.0)
            if slot is not None and peak > running[key]:
                forces[slot][key] = max(forces[slot][key], peak)
            running[key] = max(running[key], peak)
        if slot is None:
            continue
        forces[slot]["button_n"] = max(forces[slot]["button_n"], f.get("button_n", 0.0))
        forces[slot]["drone_contact_n"] = max(forces[slot]["drone_contact_n"], f.get("drone_contact_n", 0.0))
        for a in ARMS:
            s, x = per_arm[a][slot], st["arms"][a]
            lim = x.get("torque_limit") or [math.inf] * 6
            torque_limit[a] = lim
            for j in range(6):
                s["torque_pct"][j] = max(s["torque_pct"][j], 100.0 * abs(x["torque"][j]) / lim[j])
                s["speed_pct"][j] = max(s["speed_pct"][j], 100.0 * abs(x["qd"][j]) / speed_limit[j])
            e = x.get("tcp_error_mm", 0.0)
            s["tracking_max_mm"] = max(s["tracking_max_mm"], e)
            s["_sq"] += e * e
            s["samples"] += 1
            s["manipulability_min"] = min(s["manipulability_min"], float(manip[a][i]))
            s["grip_n"] = max(s["grip_n"], f.get(f"grip_{a}_n", 0.0))
    for a in ARMS:
        for s in per_arm[a].values():
            s["tracking_rms_mm"] = math.sqrt(s.pop("_sq") / s["samples"]) if s["samples"] else None
            if not math.isfinite(s["manipulability_min"]):
                s["manipulability_min"] = None
    limits = {k: v.get("limit") for k, v in hello.get("checks", {}).items()}
    result = {"slots": slots, "windows": [[n, s, e if math.isfinite(e) else None] for n, s, e in rows],
              "samples": len(states), "speed_limit_rad_s": speed_limit, "torque_limit_nm": torque_limit,
              "arms": per_arm, "forces": forces, "limits": limits}
    result["tightest"] = tightest(result)
    return result


def tightest(result) -> dict:
    """For each arm: the highest torque %, speed %, tracking error and the lowest manipulability, with where."""
    out = {}
    for a in ARMS:
        best = {"torque_pct": (-1.0, None, None), "speed_pct": (-1.0, None, None),
                "tracking_max_mm": (-1.0, None, None), "manipulability_min": (math.inf, None, None)}
        for slot, s in result["arms"][a].items():
            if not s["samples"]:
                continue
            for key in ("torque_pct", "speed_pct"):
                j = int(np.argmax(s[key]))
                if s[key][j] > best[key][0]:
                    best[key] = (s[key][j], slot, j)
            if s["tracking_max_mm"] > best["tracking_max_mm"][0]:
                best["tracking_max_mm"] = (s["tracking_max_mm"], slot, None)
            m = s["manipulability_min"]
            if m is not None and m < best["manipulability_min"][0]:
                best["manipulability_min"] = (m, slot, None)
        out[a] = {k: {"value": v if math.isfinite(v) and v >= 0 else None, "step": slot, "joint": j}
                  for k, (v, slot, j) in best.items()}
    for key, limit_key in (("button_n", "peak_button_force_n"), ("drone_contact_n", "peak_drone_contact_n")):
        peak = max(((f[key], s) for s, f in result["forces"].items()), default=(None, None))
        out[key] = {"value": peak[0], "step": peak[1], "limit": result["limits"].get(limit_key)}
    return out


def analyse_file(path) -> dict:
    return analyse(*read(path))


def combine(results) -> dict:
    """Worst case over several runs' results: per arm and slot, the max of peaks and the min of manipulability."""
    if not results:
        return {}
    slots = []
    for r in results:
        slots += [s for s in r["slots"] if s not in slots]
    arms = {}
    for a in ARMS:
        arms[a] = {}
        for slot in slots:
            rows = [r["arms"][a][slot] for r in results if slot in r["arms"][a] and r["arms"][a][slot]["samples"]]
            if not rows:
                continue
            m = [x["manipulability_min"] for x in rows if x["manipulability_min"] is not None]
            arms[a][slot] = {
                "torque_pct": [max(x["torque_pct"][j] for x in rows) for j in range(6)],
                "speed_pct": [max(x["speed_pct"][j] for x in rows) for j in range(6)],
                "tracking_max_mm": max(x["tracking_max_mm"] for x in rows),
                "tracking_rms_mm": max(x["tracking_rms_mm"] or 0.0 for x in rows),
                "manipulability_min": min(m) if m else None,
                "grip_n": max(x["grip_n"] for x in rows), "samples": sum(x["samples"] for x in rows)}
    forces = {s: {k: max(r["forces"][s][k] for r in results if s in r["forces"]) for k in ("button_n",
                                                                                          "drone_contact_n")}
              for s in slots}
    out = {"runs": len(results), "slots": slots, "arms": arms, "forces": forces, "limits": results[0]["limits"],
           "speed_limit_rad_s": results[0]["speed_limit_rad_s"], "torque_limit_nm": results[0]["torque_limit_nm"]}
    out["tightest"] = tightest(out)
    return out


JOINT_NAMES = ("base", "shoulder", "elbow", "wrist 1", "wrist 2", "wrist 3")


def markdown(result) -> str:
    def f(v, d=1):
        return "-" if v is None else f"{v:.{d}f}"

    lines = []
    for a in ARMS:
        lines += [f"Arm {a} (peak % of the limit; joints base, shoulder, elbow, wrist 1, wrist 2, wrist 3):", "",
                  "| Step | Torque % | Speed % | Tracking max (mm) | Tracking RMS (mm) | Min manipulability | "
                  "Grip (N) |", "|---|---|---|---|---|---|---|"]
        for slot, s in result["arms"][a].items():
            if not s["samples"]:
                continue
            lines.append(f"| {slot} | {' / '.join(f'{x:.0f}' for x in s['torque_pct'])} | "
                         f"{' / '.join(f'{x:.0f}' for x in s['speed_pct'])} | {f(s['tracking_max_mm'], 3)} | "
                         f"{f(s['tracking_rms_mm'], 3)} | {f(s['manipulability_min'], 3)} | {f(s['grip_n'])} |")
        lines.append("")
    t = result["tightest"]
    lines += ["| Tightest | Arm A | Arm B |", "|---|---|---|"]
    for key, label in (("torque_pct", "Torque, % of limit"), ("speed_pct", "Speed, % of limit"),
                       ("tracking_max_mm", "Tracking error, mm"), ("manipulability_min", "Manipulability")):
        cells = []
        for a in ARMS:
            x = t[a][key]
            joint = f", {JOINT_NAMES[x['joint']]}" if x["joint"] is not None else ""
            cells.append("-" if x["value"] is None else f"{x['value']:.3g} ({x['step']}{joint})")
        lines.append(f"| {label} | {cells[0]} | {cells[1]} |")
    for key, label in (("button_n", "Button force"), ("drone_contact_n", "Drone contact force")):
        x = t[key]
        lines.append(f"| {label}, N | {f(x['value'])} ({x['step']}) | limit {f(x['limit'], 0)} |")
    return "\n".join(lines) + "\n"


def plot(hello, states, events, png, arm=None) -> Path:
    """Torque % of limit per joint, tracking error and manipulability of both arms against time; limits in red."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    arm = arm or robot()
    t = np.array([s["t"] for s in states])
    fig, axes = plt.subplots(3, 2, figsize=(13, 8.5), sharex=True)
    limit = hello.get("checks", {}).get("max_tracking_error_mm", {}).get("limit")
    for col, a in enumerate(ARMS):
        x = [s["arms"][a] for s in states]
        torque = np.array([[100 * abs(v) / l for v, l in zip(r["torque"], r["torque_limit"])] for r in x])
        ax = axes[0, col]
        for j in range(6):
            ax.plot(t, torque[:, j], lw=0.9, label=JOINT_NAMES[j])
        ax.axhline(100, color="red", lw=1.2, label="drive limit")
        ax.set_ylabel("|torque|, % of limit")
        ax.set_title(f"Arm {a}")
        ax.legend(fontsize=7, ncol=4, loc="upper right")
        ax = axes[1, col]
        ax.plot(t, [r["tcp_error_mm"] for r in x], lw=0.9, color="#1f6feb")
        if limit:
            ax.axhline(limit, color="red", lw=1.2, label=f"limit {limit:g} mm")
            ax.legend(fontsize=7, loc="upper right")
        ax.set_yscale("symlog", linthresh=0.1)
        ax.set_ylabel("TCP tracking error, mm")
        ax = axes[2, col]
        ax.plot(t, manipulability_many([r["q"] for r in x], arm), lw=0.9, color="#2e9d58")
        ax.axhline(MANIPULABILITY_FLOOR, color="red", lw=1.2, label=f"reach test floor {MANIPULABILITY_FLOOR}")
        ax.set_ylabel("manipulability")
        ax.set_xlabel("sim time, s")
        ax.legend(fontsize=7, loc="upper right")
    for name, start, end in windows(hello, events):
        for ax in axes.flat:
            ax.axvline(start, color="#888", lw=0.5, ls=":")
    fig.tight_layout()
    png = Path(png)
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=110)
    plt.close(fig)
    return png


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path, help="run.jsonl of a swap run")
    ap.add_argument("--json", type=Path, help="write the result here")
    ap.add_argument("--markdown", type=Path, help="write the tables here")
    ap.add_argument("--plot", type=Path, help="write the time plot here (PNG)")
    args = ap.parse_args(argv)
    hello, states, events = read(args.log)
    if not states:
        print(f"no state lines in {args.log}")
        return 1
    result = analyse(hello, states, events)
    text = markdown(result)
    if args.json:
        args.json.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")
    if args.markdown:
        args.markdown.write_text(text, encoding="utf-8", newline="\n")
    if args.plot:
        plot(hello, states, events, args.plot)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
