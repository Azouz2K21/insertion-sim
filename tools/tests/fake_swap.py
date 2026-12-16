"""Stand-in for the swap binary: a batch run writes summary.json (and run.jsonl), --live speaks the line protocol.

Seed 3 ends in a safe stop; --set speed_scale above 1.5 breaks the button force limit; a fault switched on in live
mode stops the run 0.4 s later with the reason the real cell gives, unless it comes after its window (WINDOW).
"""

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

STEPS = ["pick_drone", "carry_to_swap", "remove_battery", "place_depleted", "take_charged", "insert_battery",
         "move_to_pad", "takeoff"]
PARAMS = {"speed_scale": (1.0, 0.25, 2.0), "tip_gain_per_s": (8.0, 1.0, 20.0), "grip_force_n": (40.0, 10.0, 80.0),
          "press_depth_mm": (4.0, 1.0, 6.0), "insert_speed_mm_s": (30.0, 5.0, 80.0),
          "charge_rate_pct_s": (1.0, 0.1, 10.0), "hover_m": (1.0, 0.3, 1.5)}
REASONS = {"stuck_joint_b": "arm B tracking error 10.1 mm over 10 mm", "latch_stuck": "battery 1 latch did not release",
           "grip_slip_a": "the drone was dropped before the pad"}
LIMITS = {"peak_button_force_n": 30, "peak_drone_contact_n": 120, "max_tracking_error_mm": 10, "arm_contacts": 0,
          "drone_drops": 0, "release_gap_mm": 5, "lift_m": 0.5}
STEP_S = 2.0
# Until when each fault matters: arm B last moves at 12 s, the latch is released at 5 s, arm A opens its hand at 14 s.
WINDOW = {"stuck_joint_b": 12.0, "latch_stuck": 5.0, "grip_slip_a": 14.0}
Q = {"A": [0.0, -1.3, -1.6, 2.9, -1.8, 0.0], "B": [-2.4, -1.4, -1.2, -2.1, 1.6, 0.8]}


def hello():
    params = {k: {"value": v, "min": lo, "max": hi, "unit": "", "desc": k} for k, (v, lo, hi) in PARAMS.items()}
    return {"type": "hello", "model": "fake", "nq": 39, "steps": STEPS, "params": params,
            "faults": {k: k for k in REASONS}, "checks": {k: {"limit": v, "unit": ""} for k, v in LIMITS.items()}}


def state(t, params):
    i = min(int(t / STEP_S), len(STEPS) - 1)
    wave = math.sin(t)
    arms = {a: {"q": [q + 0.1 * wave for q in Q[a]], "qd": [0.1 if t < WINDOW["stuck_joint_b"] else 0.0] * 6,
                "torque": [10.0 * params["speed_scale"] * (1 + wave)] * 6, "torque_limit": [330, 330, 150, 56, 56, 56],
                "tcp": [0, 0, 1], "tcp_target": [0, 0, 1], "tcp_error_mm": 0.3 * abs(wave),
                "gripper_closed": a == "B" or t < WINDOW["grip_slip_a"]}
            for a in ("A", "B")}
    button = 20.0 * params["speed_scale"] if STEPS[i] == "remove_battery" else 0.0
    checks = {"peak_button_force_n": {"value": button, "ok": True}, "peak_drone_contact_n": {"value": 50.0, "ok": True}}
    return {"type": "state", "t": round(t, 3), "step": STEPS[i], "step_index": i, "qpos": [0.0] * 39, "arms": arms,
            "forces": {"button_n": button, "drone_contact_n": 40.0, "grip_A_n": 80.0, "grip_B_n": 60.0},
            "checks": checks}


def event(t, text, level="info"):
    return {"type": "event", "t": round(t, 3), "text": text, "level": level}


def batch(args, params):
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stop = args.seed == 3
    end = 5.5 if stop else STEP_S * len(STEPS)
    lines = [hello()]
    steps = []
    for i, name in enumerate(STEPS):
        start = i * STEP_S
        if start >= end:
            break
        lines.append(event(start, f"step {i + 1} {name} started"))
        done = start + STEP_S if start + STEP_S <= end else None
        steps.append({"name": name, "start_s": start, "end_s": done, "timeout_s": 20})
        t = start
        while t < min(start + STEP_S, end):
            lines.append(state(t, params))
            t += 0.25
        if name == "remove_battery":
            lines.append(event(start + 1.0, "battery 1 latch released (button pressed)"))
        if done is not None:
            lines.append(event(done, f"step {i + 1} {name} done"))
    lines.append(event(end, "safe stop: arm B tracking error" if stop else "sequence done", "error" if stop else "info"))
    lines.append(state(end + 0.5, params))
    button = 20.0 * params["speed_scale"]
    metrics = {"peak_button_force_n": button, "peak_drone_contact_n": 50.0 + args.seed, "arm_contacts": 0,
               "max_tracking_error_mm": 0.3 + 0.01 * args.seed, "max_following_error_mrad": 2.0, "drone_drops": 0, "release_gap_mm": 0.5,
               "lift_m": 0.0 if stop else 1.0, "battery_in_drone": None if stop else "battery_2",
               "battery_in_drone_latched": not stop, "depleted_slot_error_mm": 0.3, "depleted_in_rack": not stop,
               "peak_grip_n": [100.0, 90.0]}
    summary = {"seed": args.seed, "outcome": "safe_stop" if stop else "done",
               "stop_reason": "arm B tracking error" if stop else "", "sim_time_s": end + 1, "wall_time_s": 0.1,
               "real_time_factor": 100, "params": params, "steps": steps, "metrics": metrics, "hash": f"h{args.seed}"}
    (out / "summary.json").write_text(json.dumps(summary))
    (out / "run.mcap").write_bytes(b"mcap")
    if args.log_jsonl:
        Path(args.log_jsonl).write_text("\n".join(json.dumps(x) for x in lines) + "\n")
    print(json.dumps(summary))
    return 0 if not stop else 1


def live(params):
    commands = []
    threading.Thread(target=lambda: [commands.append(line) for line in sys.stdin], daemon=True).start()
    emit = lambda d: print(json.dumps(d), flush=True)  # noqa: E731
    emit(hello())
    t, stop_at, stopped, step = 0.0, None, False, -1
    while t < 60:
        while commands:
            c = json.loads(commands.pop(0))
            if "fault" in c and not stopped:
                emit(event(t, f"fault {c['fault']} on: test", "warn"))
                if t < WINDOW[c["fault"]]:
                    stop_at, reason = t + 0.4, REASONS[c["fault"]]
        i = min(int(t / STEP_S), len(STEPS) - 1)
        if i != step and not stopped and t < STEP_S * len(STEPS):
            step = i
            emit(event(t, f"step {i + 1} {STEPS[i]} started"))
        if stop_at is not None and t >= stop_at and not stopped:
            emit(event(t, f"check max_tracking_error_mm failed: 10.1 mm against a limit of 10 mm", "error"))
            emit(event(t, f"safe stop: {reason}", "error"))
            stopped = True
        if t >= STEP_S * len(STEPS) and not stopped:
            emit(event(t, "sequence done"))
            stopped = True
        emit(state(t, params))
        t += 0.05
        time.sleep(0.002)
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="out")
    ap.add_argument("--log-jsonl")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args()
    params = {k: v for k, (v, _, _) in PARAMS.items()}
    for pair in args.set:
        name, value = pair.split("=")
        lo, hi = PARAMS[name][1:]
        params[name] = min(max(float(value), lo), hi)
    return live(params) if args.live else batch(args, params)


if __name__ == "__main__":
    sys.exit(main())
