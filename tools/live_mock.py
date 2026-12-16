"""Stand-in for `swap --live`: the battery-swap live protocol on stdin/stdout, with synthetic but plausible data.

    python tools/live_mock.py --live [--speed 1.0]                 paced, like swap --live
    python tools/live_mock.py --seed 1 --log-jsonl out/run.jsonl   a whole run as fast as it goes, like swap --log-jsonl

Two simple six-joint arms (tools/live/mock_cell.xml): arm A holds the drone, arm B presses the latch, swaps the battery
in the rack and slides the charged one back in; arm A then sets the drone on the pad and it takes off. Params, faults,
pause, speed and restart act on the motion, the forces and the checks as they would in the real cell.
"""

import argparse
import hashlib
import json
import math
import queue
import random
import sys
import threading
import time
from pathlib import Path

MODEL = "tools/live/mock_cell.xml"
RATE = 30  # states per wall second
G = 9.81
H, L1, L2, T = 0.45, 0.55, 0.5, 0.24  # shoulder height, upper arm, forearm, wrist pitch joint to tip (m)
BASE = {"A": (-0.7, 0.0), "B": (0.7, 0.0)}
PITCH = {"A": math.pi, "B": math.pi / 2}  # A's tool points down, B's points level
LINK_KG = (12.0, 5.0, 3.0)  # upper arm, forearm, wrist with gripper
TORQUE_LIMIT = [330.0, 330.0, 150.0, 56.0, 56.0, 56.0]  # N m
BATTERY_KG, BATTERY_REACH = 0.45, 0.09  # mass; B's grip point (button tip) to the battery centre (m)
GRIP_DZ = 0.05  # A's tip above the drone origin when holding it (m)
PAD = (-0.7, 0.72, 0.33)  # drone origin resting on the pad
SLOTS = {"slot_1": math.radians(50), "slot_2": math.radians(85)}  # rack docks, as yaw seen from B's base
MU = 0.4  # finger friction
SLIDE_N = 12.0  # friction of the battery rails
RELEASE_MM, LATCH_MM, MAX_TRAVEL_MM = 2.0, 0.8, 3.0
PRELOAD_N, SPRING_N_PER_MM = 8.0, 12.0
QPOS = ["A_j1..j6", "A_fingers", "B_j1..j6", "B_fingers", "drone", "battery_1", "button_1", "battery_2", "button_2"]

PARAMS = {
    "speed_scale": (1.0, 0.4, 1.8, "x", "Arm motion speed; faster raises torque, tracking error and touchdown force"),
    "payload_kg": (1.6, 0.8, 4.0, "kg", "Drone mass without its battery; loads arm A and the pad"),
    "press_force_n": (35.0, 10.0, 80.0, "N", "Arm B's push on the latch button; about 32 N releases it"),
    "grip_A_n": (60.0, 10.0, 150.0, "N", "Arm A's grip on the drone frame"),
    "grip_B_n": (30.0, 5.0, 80.0, "N", "Arm B's grip on the battery"),
    "gain": (1.0, 0.3, 2.5, "", "Joint servo gain of both arms; low lags, high rings"),
}
FAULTS = {
    "stuck_joint_B": "Arm B's elbow stops moving: its tip falls behind until the cell holds",
    "button_jam": "The latch button jams at 1.2 mm: the latch cannot release",
    "derate_A": "Arm A's drives derated to 25 % of their torque",
    "force_noise": "Noise of a few newtons on every force reading",
}
CHECKS = {
    "tcp_error_A_mm": (5.0, "mm"), "tcp_error_B_mm": (5.0, "mm"),
    "torque_A_pct": (100.0, "%"), "torque_B_pct": (100.0, "%"),
    "button_n": (60.0, "N"), "drone_contact_n": (45.0, "N"),
    "grip_A_n": (120.0, "N"), "grip_B_n": (60.0, "N"),
    "grip_needed_A_pct": (100.0, "%"), "grip_needed_B_pct": (100.0, "%"),
}


def slot(name, reach):
    """A point `reach` m out from B's base towards a rack dock, at dock height."""
    return (BASE["B"][0] + reach * math.cos(SLOTS[name]), reach * math.sin(SLOTS[name]), 0.55)


POINTS = {
    "A": {"home": (-0.45, 0.3, 1.0), "swap": (-0.05, 0.0, 0.8), "above_pad": (-0.7, 0.72, 0.62),
          "pad": (-0.7, 0.72, PAD[2] + GRIP_DZ)},
    "B": {"home": (0.42, -0.32, 0.85), "pre_button": (0.13, 0.0, 0.75), "button": (0.04, 0.0, 0.75),
          "out": (0.25, 0.0, 0.75), "clear": (0.3, 0.0, 0.82),
          "slot_1": slot("slot_1", 0.53), "slot_1_pre": slot("slot_1", 0.4),
          "slot_2": slot("slot_2", 0.53), "slot_2_pre": slot("slot_2", 0.4)},
}
# each step: waypoints of (sim seconds at speed_scale 1, arm A target, arm B target, action)
STEPS = [
    ("present", [(2.5, "swap", None, None)]),
    ("approach", [(1.5, None, "pre_button", None), (0.8, None, "button", None)]),
    ("press_latch", [(0.8, None, "button", "press")]),
    ("slide_out", [(0.4, None, None, "grip_B battery_1"), (1.6, None, "out", None), (0.6, None, "clear", None)]),
    ("stow", [(2.2, None, "slot_1_pre", None), (1.2, None, "slot_1", None), (0.3, None, None, "open_B slot_1"),
              (0.8, None, "slot_1_pre", None)]),
    ("pick_charged", [(1.4, None, "slot_2_pre", None), (1.0, None, "slot_2", None),
                      (0.4, None, None, "grip_B battery_2"), (1.0, None, "slot_2_pre", None)]),
    ("slide_in", [(2.2, None, "out", None), (1.6, None, "button", "seat"), (0.3, None, None, "open_B drone")]),
    ("retract", [(1.0, None, "pre_button", None), (1.5, None, "home", None)]),
    ("place", [(2.5, "above_pad", None, None), (1.2, "pad", None, "touchdown"), (0.4, None, None, "open_A pad"),
               (0.8, "above_pad", None, None)]),
    ("takeoff", [(3.0, "home", None, "fly")]),
]


def fk(arm, q):
    """Tip position (world, m) of an arm at joint angles q."""
    a2, a3, a4 = q[1], q[1] + q[2], q[1] + q[2] + q[3]
    r = L1 * math.sin(a2) + L2 * math.sin(a3) + T * math.sin(a4)
    z = H + L1 * math.cos(a2) + L2 * math.cos(a3) + T * math.cos(a4)
    return [BASE[arm][0] + r * math.cos(q[0]), BASE[arm][1] + r * math.sin(q[0]), z]


def ik(arm, p, yaw_hint=0.0):
    """Joint angles that put the tip at p with the arm's tool pitch, elbow up, base yaw unwrapped near yaw_hint."""
    bx, by = BASE[arm]
    yaw = math.atan2(p[1] - by, p[0] - bx)
    yaw += 2 * math.pi * round((yaw_hint - yaw) / (2 * math.pi))
    rw = math.hypot(p[0] - bx, p[1] - by) - T * math.sin(PITCH[arm])
    zw = p[2] - H - T * math.cos(PITCH[arm])
    d = max(-1.0, min(1.0, (rw * rw + zw * zw - L1 * L1 - L2 * L2) / (2 * L1 * L2)))
    solutions = []
    for q3 in (math.acos(d), -math.acos(d)):
        solutions.append((math.atan2(rw, zw) - math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3)), q3))
    q2, q3 = max(solutions, key=lambda s: math.cos(s[0]))  # elbow up: the elbow higher
    return [yaw, q2, q3, PITCH[arm] - q2 - q3, 0.0, math.pi / 2 if arm == "A" else 0.0]


def cylinder(arm, p):
    """(yaw, reach, height) of a point around an arm's base."""
    dx, dy = p[0] - BASE[arm][0], p[1] - BASE[arm][1]
    return math.atan2(dy, dx), math.hypot(dx, dy), p[2]


def blend(arm, a, b, s):
    """Point between a and b at progress s, minimum jerk, swept around the arm's base so the arm never folds in."""
    s = s * s * s * (10 - 15 * s + 6 * s * s)
    (ya, ra, za), (yb, rb, zb) = cylinder(arm, a), cylinder(arm, b)
    yaw = ya + s * ((yb - ya + math.pi) % (2 * math.pi) - math.pi)
    r, z = ra + s * (rb - ra), za + s * (zb - za)
    return (BASE[arm][0] + r * math.cos(yaw), BASE[arm][1] + r * math.sin(yaw), z)


def joint_torques(q, qdd, payload_kg, push_n):
    """Joint torques (N m): gravity on the links and the payload, their inertia, and a push at the tip against the tool."""
    a = (q[1], q[1] + q[2], q[1] + q[2] + q[3])
    pts = [(0.0, 0.0)]
    for length, angle in zip((L1, L2, T), a):
        pts.append((pts[-1][0] + length * math.sin(angle), pts[-1][1] + length * math.cos(angle)))
    masses = [(m, ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2)) for m, p0, p1 in zip(LINK_KG, pts, pts[1:])]
    masses.append((payload_kg, pts[3]))
    tau = [0.0] * 6
    for j in (1, 2, 3):
        ox, oz = pts[j - 1]
        beyond = masses[j - 1:]
        tau[j] = sum(m * G * (x - ox) for m, (x, _) in beyond) + push_n * (pts[3][1] - oz)
        tau[j] += sum(m * ((x - ox) ** 2 + (z - oz) ** 2) for m, (x, z) in beyond) * qdd[j]
    tau[0] = sum(m * x * x for m, (x, _) in masses) * qdd[0]
    tau[4], tau[5] = 0.08 * qdd[4], 0.05 * qdd[5] + 0.4 * payload_kg * math.sin(q[0])
    return tau


def yaw_quat(yaw):
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


class Mock:
    """The cell: sequence, arms, latch, batteries; one tick per state."""

    def __init__(self, speed=1.0, seed=1):
        self.params = {name: p[0] for name, p in PARAMS.items()}
        self.faults = set()
        self.speed = speed
        self.paused = False
        self.rng = random.Random(seed)
        self.reset()

    def reset(self):
        self.t = 0.0
        self.step = self.wp = 0
        self.s = 0.0
        self.done = self.hold = False
        self.start = {arm: POINTS[arm]["home"] for arm in "AB"}
        self.target = dict(self.start)
        self.q = {arm: ik(arm, self.target[arm]) for arm in "AB"}
        self.q_target = {arm: list(self.q[arm]) for arm in "AB"}
        self.qd = {arm: [0.0] * 6 for arm in "AB"}
        self.qdd = {arm: [0.0] * 6 for arm in "AB"}
        self.holder = {"drone": "A", "battery_1": "drone", "battery_2": "slot_2"}
        self.closed = {"A": True, "B": False}
        self.grip = {"A": 1.0, "B": 0.0}  # finger closure 0..1
        self.slip = {"A": 0.0, "B": 0.0}  # m the held object has slid in the fingers
        self.travel = 0.0  # latch button, mm
        self.latched = True
        self.soc = {"battery_1": 22.0, "battery_2": 97.0}
        self.contact = self.button_n = 0.0
        self.drone_yaw = 0.0
        self.takeoff_t = None
        self.stuck = None
        self.stall_warned = -1e9
        self.level = {}  # check name -> 0 ok, 1 near, 2 failed
        self.m_drone = self.params["payload_kg"] + BATTERY_KG
        self.out = []
        self.event(f"step 1/{len(STEPS)}: {STEPS[0][0]}")

    # --- protocol ---
    def hello(self):
        return {"type": "hello", "model": MODEL, "nq": 39, "steps": [name for name, _ in STEPS],
                "params": {n: {"value": v, "min": lo, "max": hi, "unit": u, "desc": d}
                           for n, (v, lo, hi, u, d) in PARAMS.items()},
                "faults": dict(FAULTS),
                "checks": {n: {"limit": lim, "unit": u} for n, (lim, u) in CHECKS.items()},
                "thresholds": {"button_release_mm": RELEASE_MM, "button_latch_mm": LATCH_MM}}

    def event(self, text, level="info"):
        self.out.append({"type": "event", "t": round(self.t, 3), "text": text, "level": level})

    def command(self, cmd):
        if "set" in cmd:
            for name, value in cmd["set"].items():
                if name not in PARAMS:
                    self.event(f"unknown param {name}", "warn")
                    continue
                lo, hi = PARAMS[name][1:3]
                self.params[name] = max(lo, min(hi, float(value)))
                self.event(f"param {name} = {self.params[name]:g} {PARAMS[name][3]}".rstrip(), "info")
        elif "fault" in cmd:
            name, on = cmd["fault"], bool(cmd.get("on", True))
            if name not in FAULTS:
                self.event(f"unknown fault {name}", "warn")
                return
            (self.faults.add if on else self.faults.discard)(name)
            self.event(f"fault {name} {'on' if on else 'off'}", "warn" if on else "info")
        elif "pause" in cmd:
            self.paused = bool(cmd["pause"])
            self.event("paused" if self.paused else "resumed")
        elif "speed" in cmd:
            self.speed = max(0.25, min(4.0, float(cmd["speed"])))
            self.event(f"sim speed {self.speed:g}x")
        elif cmd.get("restart"):
            self.reset()
            self.event("restarted")
        else:
            self.event(f"unknown command {json.dumps(cmd)}", "warn")

    # --- sequence ---
    def waypoint(self):
        return STEPS[self.step][1][self.wp]

    def now(self):
        """(step name, verb of the current waypoint's action)."""
        if self.done:
            return "done", ""
        return STEPS[self.step][0], (self.waypoint()[3] or "").split(" ")[0]

    def advance(self, dt):
        if self.done or self.hold:
            return
        dur, a, b, action = self.waypoint()
        first = self.s == 0.0
        self.s = min(1.0, self.s + dt * self.params["speed_scale"] / dur)
        if first:
            self.begin(action)
        for arm, name in (("A", a), ("B", b)):
            if name:
                self.target[arm] = blend(arm, self.start[arm], POINTS[arm][name], self.s)
        if action == "press":
            self.target["B"] = (POINTS["B"]["button"][0] - self.travel / 1000, 0.0, POINTS["B"]["button"][2])
        if self.s >= 1.0 and self.finish(action):
            self.start = dict(self.target)
            self.s = 0.0
            self.wp += 1
            if self.wp == len(STEPS[self.step][1]):
                self.step, self.wp = self.step + 1, 0
                if self.step == len(STEPS):
                    self.done = True
                    self.event(f"sequence complete in {self.t:.1f} s")
                else:
                    self.event(f"step {self.step + 1}/{len(STEPS)}: {STEPS[self.step][0]}")

    def begin(self, action):
        verb, _, what = (action or "").partition(" ")
        if verb in ("grip_A", "grip_B"):
            self.closed[verb[-1]] = True
        elif verb in ("open_A", "open_B"):
            arm = verb[-1]
            self.closed[arm] = False
            held = [obj for obj, h in self.holder.items() if h == arm]
            for obj in held:
                self.holder[obj] = what
                self.slip[arm] = 0.0
                self.event(f"{obj.replace('_', ' ')} released {'on the pad' if what == 'pad' else 'in ' + what}")
                if what == "pad":
                    self.drone_yaw = self.q["A"][0]
        elif verb == "fly":
            self.holder["drone"] = "air"
            self.takeoff_t = self.t
            self.event("drone takes off")

    def finish(self, action):
        """True when the waypoint may end; the latch press waits for the release."""
        verb, _, what = (action or "").partition(" ")
        if verb == "press":
            if self.travel >= RELEASE_MM:
                self.latched = False
                self.event(f"latch released at {self.travel:.2f} mm")
                return True
            if self.t - self.stall_warned > 2.0:
                self.stall_warned = self.t
                self.event(f"latch not released: button at {self.travel:.2f} mm, needs {RELEASE_MM} mm", "warn")
            return False
        if verb in ("grip_A", "grip_B"):
            self.holder[what] = verb[-1]
            self.event(f"{what.replace('_', ' ')} gripped by arm {verb[-1]}")
        if verb == "seat":
            self.travel = 0.0
            self.latched = True
            self.event("latch tick: charged battery locked in")
        return True

    # --- physics stand-in ---
    def tick(self, dt):
        """Advances the cell by dt sim seconds and queues its state."""
        if not self.paused:
            self.t += dt
            self.advance(dt)
            self.move(dt)
            self.forces(dt)
            self.batteries(dt)
        self.out.append(self.state())

    def move(self, dt):
        lag = 0.0035 / self.params["gain"]
        for arm in "AB":
            qt = ik(arm, self.target[arm], self.q_target[arm][0])
            qd = [(n - o) / dt for n, o in zip(qt, self.q_target[arm])]
            self.qdd[arm] = [(n - o) / dt for n, o in zip(qd, self.qd[arm])]
            self.q_target[arm], self.qd[arm] = qt, qd
            self.q[arm] = [a - v * lag for a, v in zip(qt, qd)]
        if "stuck_joint_B" in self.faults:
            self.stuck = self.q["B"][2] if self.stuck is None else self.stuck
            self.q["B"][2] = self.stuck
        else:
            self.stuck = None
        gain = self.params["gain"]
        if gain > 1.8:  # servo ringing
            ring = 0.0006 * (gain - 1.8) * math.sin(2 * math.pi * 11 * self.t)
            for arm in "AB":
                self.q[arm][1] += ring
        for arm in "AB":
            self.grip[arm] = min(1.0, self.grip[arm] + dt * 4) if self.closed[arm] else max(0.0, self.grip[arm] - dt * 4)

    def forces(self, dt):
        step, verb = self.now()
        press = self.params["press_force_n"]
        jam = MAX_TRAVEL_MM if "button_jam" not in self.faults else 1.2
        self.button_n = 0.0
        if verb == "press" and not self.done:
            self.button_n = press * min(1.0, self.s * 1.5)
            self.travel = min(jam, max(0.0, (self.button_n - PRELOAD_N) / SPRING_N_PER_MM))
        elif verb == "seat":
            ramp = max(0.0, (self.s - 0.7) / 0.3)
            self.travel = min(jam, 2.4 * ramp)
            self.button_n = PRELOAD_N * (ramp > 0) + SPRING_N_PER_MM * self.travel
        else:
            self.travel = max(0.0, self.travel - dt * 10)
        m_drone = self.params["payload_kg"] + BATTERY_KG * (self.holder["battery_1"] == "drone")
        m_drone += BATTERY_KG * (self.holder["battery_2"] == "drone")
        self.contact = 0.0
        if verb == "touchdown" and self.s > 0.85:
            self.contact = (m_drone * G + 12 * self.params["speed_scale"] ** 2) * (self.s - 0.85) / 0.15
        elif self.holder["drone"] == "pad" or (step == "place" and self.wp >= 2):
            self.contact = m_drone * G
        self.m_drone = m_drone

    def batteries(self, dt):
        for name in self.soc:
            where = self.holder[name]
            rate = {"slot_1": 0.8, "slot_2": 0.8, "drone": -0.004}.get(where, 0.0)
            if where == "drone" and self.holder["drone"] == "air":
                rate = -0.35
            self.soc[name] = max(0.0, min(100.0, self.soc[name] + rate * dt))

    # --- state ---
    def tcp_accel(self, arm):
        """Rough tip acceleration (m/s^2) from the shoulder's."""
        return abs(self.qdd[arm][1]) * 0.8

    def state(self):
        noise = (lambda: self.rng.gauss(0, 2.5)) if "force_noise" in self.faults else (lambda: 0.0)
        arms, checks = {}, {}
        held_kg = {"A": self.m_drone if self.holder["drone"] == "A" else 0.0,
                   "B": BATTERY_KG if "B" in (self.holder["battery_1"], self.holder["battery_2"]) else 0.0}
        grip_n = {arm: self.params[f"grip_{arm}_n"] * self.grip[arm] for arm in "AB"}
        sliding = self.now()[0] in ("slide_out", "slide_in") and self.wp == 1
        for arm in "AB":
            limit = [lim * (0.25 if arm == "A" and "derate_A" in self.faults else 1.0) for lim in TORQUE_LIMIT]
            push = self.button_n if arm == "B" else 0.0
            tau = joint_torques(self.q[arm], self.qdd[arm], held_kg[arm], push)
            gain = self.params["gain"]
            if gain > 1.8:
                tau = [x + 0.12 * lim * (gain - 1.8) * math.sin(2 * math.pi * 11 * self.t + j)
                       for j, (x, lim) in enumerate(zip(tau, limit))]
            pct = max(abs(x) / lim * 100 for x, lim in zip(tau, limit))
            tcp = fk(arm, self.q[arm])
            if pct > 100:  # the drive saturates and the tip sags
                tcp[2] -= (pct - 100) * 0.00005
            err = math.dist(tcp, self.target[arm]) * 1000 + abs(self.rng.gauss(0, 0.04))
            arms[arm] = {"q": [round(x, 5) for x in self.q[arm]], "qd": [round(x, 4) for x in self.qd[arm]],
                         "torque": [round(x, 2) for x in tau], "torque_limit": limit,
                         "tcp": [round(x, 5) for x in tcp], "tcp_target": [round(x, 5) for x in self.target[arm]],
                         "tcp_error_mm": round(err, 3), "gripper_closed": self.closed[arm]}
            needed = 0.0
            if held_kg[arm] and grip_n[arm] > 0:
                load = held_kg[arm] * (G + self.tcp_accel(arm)) + (SLIDE_N if arm == "B" and sliding else 0.0)
                needed = 100 * load / (2 * MU * grip_n[arm])
            checks[f"tcp_error_{arm}_mm"] = err
            checks[f"torque_{arm}_pct"] = pct
            checks[f"grip_needed_{arm}_pct"] = needed
            if needed > 100 and not self.paused:
                self.slip[arm] = min(0.04, self.slip[arm] + 0.02 * (needed - 100) / 100 / RATE)
        forces = {"button_n": max(0.0, self.button_n + noise() * (self.button_n > 0)),
                  "drone_contact_n": max(0.0, self.contact + noise() * (self.contact > 0)),
                  "grip_A_n": max(0.0, grip_n["A"] + noise() * (grip_n["A"] > 0)),
                  "grip_B_n": max(0.0, grip_n["B"] + noise() * (grip_n["B"] > 0))}
        checks.update(forces)
        self.supervise(checks)
        return {"type": "state", "t": round(self.t, 4),
                "step": "done" if self.done else STEPS[self.step][0],
                "step_index": len(STEPS) if self.done else self.step,
                "qpos": [round(x, 5) for x in self.qpos()], "arms": arms,
                "forces": {k: round(v, 2) for k, v in forces.items()},
                "button_travel_mm": round(self.travel, 3), "latched": self.latched,
                "soc": {k: round(v, 2) for k, v in self.soc.items()},
                "checks": {n: {"value": round(v, 3), "ok": v <= CHECKS[n][0]} for n, v in checks.items()},
                "faults_active": sorted(self.faults), "params": dict(self.params)}

    def supervise(self, checks):
        """Events when a check nears or passes its limit; a protective hold when a tip is far off its path."""
        if self.paused:
            return
        for name, value in checks.items():
            limit, unit = CHECKS[name]
            level = 2 if value > limit else 1 if value > 0.8 * limit else 0
            if level > self.level.get(name, 0):
                self.event(f"{name} {value:.1f} {unit} {'over' if level == 2 else 'near'} its {limit:g} {unit} limit",
                           "error" if level == 2 else "warn")
            self.level[name] = level
        worst = max(checks["tcp_error_A_mm"], checks["tcp_error_B_mm"])
        if not self.hold and worst > 3 * CHECKS["tcp_error_A_mm"][0]:
            self.hold = True
            self.event(f"protective hold: tip {worst:.1f} mm off its path", "error")
        elif self.hold and worst < CHECKS["tcp_error_A_mm"][0]:
            self.hold = False
            self.event("tips back on their paths: sequence resumes")

    def qpos(self):
        def fingers(arm):
            closed, opened = (0.076, 0.11) if arm == "A" else (0.026, 0.05)
            w = opened + (closed - opened) * self.grip[arm]
            return [w, w]

        tcp = {arm: fk(arm, self.q[arm]) for arm in "AB"}
        drone = self.drone_pose(tcp["A"])
        out = self.q["A"] + fingers("A") + self.q["B"] + fingers("B") + drone
        for name in ("battery_1", "battery_2"):
            out += self.battery_pose(name, tcp["B"], drone)
            out.append(self.travel / 1000 if self.active_battery() == name else 0.0)
        return out

    def active_battery(self):
        return "battery_1" if self.step <= 3 else "battery_2"

    def drone_pose(self, tcp_a):
        where = self.holder["drone"]
        if where == "A":
            return [tcp_a[0], tcp_a[1], tcp_a[2] - GRIP_DZ - self.slip["A"]] + yaw_quat(self.q["A"][0])
        if where == "pad":
            return list(PAD) + yaw_quat(self.drone_yaw)
        k = min(1.0, (self.t - self.takeoff_t) / 3.0)
        k = k * k * (3 - 2 * k)
        drift = 0.04 * math.sin(1.3 * (self.t - self.takeoff_t))
        return [PAD[0] + drift, PAD[1] + 0.5 * drift, PAD[2] + 0.8 * k] + yaw_quat(self.drone_yaw + 0.3 * k)

    def battery_pose(self, name, tcp_b, drone):
        where = self.holder[name]
        if where == "B":
            yaw = self.q["B"][0]
            reach = BATTERY_REACH + self.slip["B"]
            return [tcp_b[0] + reach * math.cos(yaw), tcp_b[1] + reach * math.sin(yaw), tcp_b[2]] + yaw_quat(yaw + math.pi)
        if where == "drone":
            return list(drone)
        p = slot(where, 0.62)
        return list(p) + yaw_quat(SLOTS[where] + math.pi)


def live(speed):
    """Paced to wall clock x speed: lines on stdout, commands from stdin, until stdin closes."""
    mock = Mock(speed=speed)
    commands = queue.Queue()

    def read():
        for line in sys.stdin:
            if line.strip():
                try:
                    commands.put(json.loads(line))
                except json.JSONDecodeError:
                    commands.put({"bad": line.strip()})
        commands.put(None)

    threading.Thread(target=read, daemon=True).start()
    print(json.dumps(mock.hello()), flush=True)
    next_tick = time.monotonic()
    while True:
        try:
            while True:
                cmd = commands.get_nowait()
                if cmd is None:
                    return 0
                mock.command(cmd)
        except queue.Empty:
            pass
        mock.tick(mock.speed / RATE)
        lines = "".join(json.dumps(msg, separators=(",", ":")) + "\n" for msg in mock.out)
        mock.out.clear()
        try:
            sys.stdout.write(lines)
            sys.stdout.flush()
        except (BrokenPipeError, OSError):
            return 0
        next_tick += 1 / RATE
        time.sleep(max(0.0, next_tick - time.monotonic()))


def batch(seed, out, log_path, tail_s=1.5, max_s=90.0):
    """As fast as it goes: the protocol's lines into log_path and out/summary.json, like `swap --log-jsonl`."""
    mock = Mock(seed=seed)
    out.mkdir(parents=True, exist_ok=True)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    steps = [{"name": name, "start_s": None, "end_s": None, "timeout_s": 20.0} for name, _ in STEPS]
    steps[0]["start_s"] = 0.0
    peaks, index, end = {}, 0, None
    started = time.monotonic()
    with open(log_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(mock.hello(), separators=(",", ":")) + "\n")
        while not (end is not None and mock.t >= end) and mock.t < max_s:
            mock.tick(1 / RATE)
            for msg in mock.out:
                f.write(json.dumps(msg, separators=(",", ":")) + "\n")
                if msg["type"] != "state":
                    continue
                if msg["step_index"] != index:
                    steps[index]["end_s"] = msg["t"]
                    index = msg["step_index"]
                    if index < len(steps):
                        steps[index]["start_s"] = msg["t"]
                for name, c in msg["checks"].items():
                    peaks[name] = max(peaks.get(name, 0.0), c["value"])
            mock.out.clear()
            if mock.done and end is None:
                end = mock.t + tail_s
    wall_s = time.monotonic() - started
    summary = {"seed": seed, "outcome": "done" if mock.done else "safe_stop", "sim_time_s": round(mock.t, 3),
               "wall_time_s": round(wall_s, 2), "real_time_factor": round(mock.t / max(wall_s, 1e-9), 1),
               "steps": steps, "metrics": {k: round(v, 3) for k, v in peaks.items()},
               "hash": hashlib.sha256(log_path.read_bytes()).hexdigest()}
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary))
    return 0 if mock.done else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--live", action="store_true", help="paced, commands on stdin (else a batch run)")
    parser.add_argument("--speed", type=float, default=1.0, help="sim seconds per wall second")
    parser.add_argument("--seed", type=int, default=1, help="noise seed of a batch run")
    parser.add_argument("--out", type=Path, help="folder for summary.json (default: the log's folder)")
    parser.add_argument("--log-jsonl", type=Path, help="write the run's lines here (batch run)")
    args = parser.parse_args(argv)
    if args.live:
        return live(args.speed)
    if not args.log_jsonl:
        parser.error("give --live, or --log-jsonl for a batch run")
    return batch(args.seed, args.out or args.log_jsonl.parent, args.log_jsonl)


if __name__ == "__main__":
    sys.exit(main())
