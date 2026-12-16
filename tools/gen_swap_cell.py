"""Writes models/swap_cell.xml and models/swap_cell_high.xml: two UR10e arms, a quadcopter with a slide-in battery,
a charging rack, stations.

    python tools/gen_swap_cell.py

swap_cell.xml is the ideal cell (welds hold grasps and the latch). swap_cell_high.xml is the physical one: friction-only
grasps on rubber pads, a carry handle above the drone's centre of mass, the latch held by its tooth alone, charger
contacts in the rack slots, no welds.

Collision categories (contype bit; each geom's conaffinity is the set it collides with):
environment 1, arm A 2, arm B 4, drone 16, batteries 32. Arms A and B collide with each other so a touch shows up as a
contact; neither arm collides with itself.
"""

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "models" / "swap_cell.xml"
OUT_HIGH = ROOT / "models" / "swap_cell_high.xml"

ENV, ARM_A, ARM_B, DRONE, BAT = 1, 2, 4, 16, 32
AFFINITY = {
    ENV: ARM_A | ARM_B | DRONE | BAT,
    ARM_A: ENV | ARM_B | DRONE | BAT,
    ARM_B: ENV | ARM_A | DRONE | BAT,
    DRONE: ENV | ARM_A | ARM_B | BAT,
    BAT: ENV | ARM_A | ARM_B | DRONE | BAT,
}

# Layout, world frame (m): arm bases on plinths, stations on arm A's side, the rack on arm B's side.
BASE_A = (0.0, 0.0, 0.30)
BASE_B = (1.85, 0.0, 0.30)
ARRIVAL = (0.70, -0.80, 0.656)  # drone origin (the seated battery's centre) standing on the arrival stand
SWAP = (0.95, 0.0, 0.95)  # drone origin held at the swap station
PAD = (0.70, 0.80, 0.556)  # drone origin standing on the takeoff pad
SLOTS = ((1.45, -0.60, 0.80), (1.45, -0.76, 0.80))  # battery centres resting in the rack slots
HOME_A = (0.55, -0.25, 1.10)
HOME_B = (1.35, -0.25, 1.15)
SKID_DROP = 0.106  # drone origin above its skid bottoms
TOOL_A_QUAT = "0.5 0.5 0.5 0.5"  # tool z along world x, fingers closing along world y
TOOL_B_QUAT = "0 0.707107 0.707107 0"  # tool z down, fingers closing along world y
SLIDE = 'friction="0.2"'  # bay surfaces the battery slides on
LATCH = 'friction="0.2" solref="0.001 1"'  # button tooth, pad and lip: low friction, stiff contact
# Rubber finger pads (high): their friction rules every pad contact (priority), soft over a 1 mm layer.
# Rubber pads (high): priority 1 makes the pad's friction rule its contacts; 5 ms critically damped, default impedance.
PAD_HIGH = 'friction="1.2" priority="1" solref="0.005 1" solimp="0.95 0.99 0.001 0.5 2"'
FIN = (-0.04, 0.01), (-0.012, 0.012), (0.026, 0.105)  # carry handle above the drone's centre of mass (high)
GRIP_HIGH = (-0.02, 0, 0.08)  # arm A's TCP on the carry handle: the pads' centre over the centre of mass (high)
PAD_YAW_HIGH = 45.0  # drone yaw on the takeoff pad, deg (high): arm A reaches it with its wrist away from singular
CHARGER_HIGH = (-0.035, -0.005)  # charger contact block along each slot, from the slot centre (high)


def col(cat):
    """contype and conaffinity attributes of a category."""
    return f'contype="{cat}" conaffinity="{AFFINITY[cat]}"'


def v(*xs):
    return " ".join(f"{x:.6g}" for x in xs)


def box(name, center, half, cat, rgba, extra=""):
    n = f'name="{name}" ' if name else ""
    c = col(cat) if cat else 'contype="0" conaffinity="0"'
    return f'<geom {n}type="box" pos="{v(*center)}" size="{v(*half)}" {c} rgba="{rgba}" {extra}/>'


def span(lo, hi):
    """Centre and half size of an interval."""
    return (lo + hi) / 2, abs(hi - lo) / 2


def slab(name, x, y, z, cat, rgba, extra=""):
    """Box from three (lo, hi) intervals."""
    (cx, hx), (cy, hy), (cz, hz) = span(*x), span(*y), span(*z)
    return box(name, (cx, cy, cz), (hx, hy, hz), cat, rgba, extra)


def arm(p, cat, high=False):
    """UR10e chain of models/cell.xml (link offsets of the DH in robot.toml) with a two-finger gripper."""
    c = col(cat)
    pad = PAD_HIGH if high else 'friction="1.2"'
    return f"""
      <body name="{p}base" childclass="ur10e" quat="0 0 0 -1">
        <inertial pos="0 0 0" mass="4" diaginertia="0.0061063 0.0061063 0.01125"/>
        <geom class="visual" material="black" mesh="base_0"/>
        <geom class="visual" material="jointgray" mesh="base_1"/>
        <body name="{p}shoulder_link" pos="0 0 0.1807">
          <inertial pos="0 0 0" mass="7.778" diaginertia="0.0314743 0.0314743 0.0218756"/>
          <joint name="{p}shoulder_pan_joint" class="size4" axis="0 0 1"/>
          <geom class="visual" material="urblue" mesh="shoulder_0"/>
          <geom class="visual" material="black" mesh="shoulder_1"/>
          <geom class="visual" material="jointgray" mesh="shoulder_2"/>
          <geom class="collision" size="0.078 0.05" pos="0 0 -0.02" {c}/>
          <body name="{p}upper_arm_link" pos="0 0.176 0" quat="0.707107 0 0.707107 0">
            <inertial pos="0 0 0.3065" mass="12.93" diaginertia="0.423074 0.423074 0.0363656"/>
            <joint name="{p}shoulder_lift_joint" class="size4"/>
            <geom class="visual" material="black" mesh="upperarm_0"/>
            <geom class="visual" material="jointgray" mesh="upperarm_1"/>
            <geom class="visual" material="urblue" mesh="upperarm_2"/>
            <geom class="visual" material="linkgray" mesh="upperarm_3"/>
            <geom class="collision" size="0.078 0.08" pos="0 -0.05 0" quat="0.707107 0.707107 0 0" {c}/>
            <geom class="collision" size="0.06 0.3" pos="0 0 0.3" {c}/>
            <body name="{p}forearm_link" pos="0 -0.137 0.6127">
              <inertial pos="0 0 0.2855" mass="3.87" diaginertia="0.11059 0.11059 0.0108844"/>
              <joint name="{p}elbow_joint" class="size3_limited"/>
              <geom class="visual" material="urblue" mesh="forearm_0"/>
              <geom class="visual" material="black" mesh="forearm_1"/>
              <geom class="visual" material="jointgray" mesh="forearm_2"/>
              <geom class="visual" material="linkgray" mesh="forearm_3"/>
              <geom class="collision" size="0.058 0.065" pos="0 0.08 0" quat="0.707107 0.707107 0 0" {c}/>
              <geom class="collision" size="0.043 0.28" pos="0 0 0.29" {c}/>
              <body name="{p}wrist_1_link" pos="0 0 0.57155" quat="0.707107 0 0.707107 0">
                <inertial pos="0 0.135 0" quat="0.5 0.5 -0.5 0.5" mass="1.96" diaginertia="0.0055125 0.0051082 0.0051082"/>
                <joint name="{p}wrist_1_joint" class="size2"/>
                <geom class="visual" material="black" mesh="wrist1_0"/>
                <geom class="visual" material="urblue" mesh="wrist1_1"/>
                <geom class="visual" material="jointgray" mesh="wrist1_2"/>
                <geom class="collision" size="0.05 0.07" pos="0 0.06 0" quat="0.707107 0.707107 0 0" {c}/>
                <body name="{p}wrist_2_link" pos="0 0.13515 0">
                  <inertial pos="0 0 0.12" quat="0.5 0.5 -0.5 0.5" mass="1.96" diaginertia="0.0055125 0.0051082 0.0051082"/>
                  <joint name="{p}wrist_2_joint" class="size2" axis="0 0 1"/>
                  <geom class="visual" material="black" mesh="wrist2_0"/>
                  <geom class="visual" material="urblue" mesh="wrist2_1"/>
                  <geom class="visual" material="jointgray" mesh="wrist2_2"/>
                  <geom class="collision" size="0.046 0.065" pos="0 0 0.05" {c}/>
                  <geom class="collision" size="0.046 0.043" pos="0 0.028 0.12" quat="0.707107 0.707107 0 0" {c}/>
                  <body name="{p}wrist_3_link" pos="0 0 0.11985">
                    <inertial pos="0 0.092 0" quat="0 0.707107 -0.707107 0" mass="0.202" diaginertia="0.0002045 0.0001443 0.0001443"/>
                    <joint name="{p}wrist_3_joint" class="size2"/>
                    <geom class="visual" material="linkgray" mesh="wrist3"/>
                    <geom class="eef_collision" size="0.046 0.02" pos="0 0.097 0" quat="0.707107 0.707107 0 0" {c}/>
                    <body name="{p}tool" pos="0 0.11655 0" quat="-0.707107 0.707107 0 0">
                      <inertial pos="0 0 0.05" mass="1.0" diaginertia="0.002 0.002 0.0015"/>
                      <geom type="cylinder" size="0.04 0.01" pos="0 0 0.01" {c} group="1" rgba="0.15 0.15 0.17 1"/>
                      <geom name="{p}palm" type="box" size="0.05 0.03 0.025" pos="0 0 0.045" {c} group="1" rgba="0.3 0.32 0.36 1"/>
                      <geom name="{p}nub" type="sphere" size="0.008" pos="0 0 0.072" {c} group="1" rgba="0.85 0.45 0.1 1" friction="0.2"/>
                      <site name="{p}tcp" pos="0 0 0.105" size="0.004" group="4"/>
                      <body name="{p}finger_l" pos="0 0 0.07">
                        <inertial pos="0.005 0 0.027" mass="0.1" diaginertia="5e-5 5e-5 2e-5"/>
                        <joint name="{p}finger_l" type="slide" axis="1 0 0" range="0 0.06" damping="1000" armature="0.05"/>
                        <geom name="{p}pad_l" type="box" size="0.005 0.017 0.027" pos="0.005 0 0.027" {c} group="1" rgba="0.2 0.2 0.22 1" {pad}/>
                      </body>
                      <body name="{p}finger_r" pos="0 0 0.07">
                        <inertial pos="-0.005 0 0.027" mass="0.1" diaginertia="5e-5 5e-5 2e-5"/>
                        <joint name="{p}finger_r" type="slide" axis="-1 0 0" range="0 0.06" damping="1000" armature="0.05"/>
                        <geom name="{p}pad_r" type="box" size="0.005 0.017 0.027" pos="-0.005 0 0.027" {c} group="1" rgba="0.2 0.2 0.22 1" {pad}/>
                      </body>
                    </body>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>"""


def drone(pos, high=False):
    """Generic X quadcopter; origin at the seated battery's centre, x towards the bay mouth (rear), z up."""
    hull, dark, accent = "0.22 0.23 0.25 1", "0.12 0.12 0.13 1", "0.95 0.5 0.1 1"
    g = [
        slab("hull_bottom", (-0.12, 0.04), (-0.042, 0.042), (-0.03, -0.024), DRONE, hull, SLIDE),
        slab("rail_l", (-0.08, 0.04), (0.018, 0.026), (-0.024, -0.02), DRONE, "0.7 0.7 0.72 1", SLIDE),
        slab("rail_r", (-0.08, 0.04), (-0.026, -0.018), (-0.024, -0.02), DRONE, "0.7 0.7 0.72 1", SLIDE),
        slab("wall_l", (-0.12, 0.04), (0.033, 0.042), (-0.024, 0.021), DRONE, hull, SLIDE),
        slab("wall_r", (-0.12, 0.04), (-0.042, -0.033), (-0.024, 0.021), DRONE, hull, SLIDE),
        slab("top_plate", (-0.12, 0.013), (-0.042, 0.042), (0.021, 0.026), DRONE, hull, SLIDE),
        slab("notch_l", (0.013, 0.025), (0.012, 0.042), (0.021, 0.026), DRONE, hull, LATCH),
        slab("notch_r", (0.013, 0.025), (-0.042, -0.012), (0.021, 0.026), DRONE, hull, LATCH),
        slab("lip", (0.025, 0.033), (-0.042, 0.042), (0.021, 0.026), DRONE, accent, LATCH),
        slab("bay_stop", (-0.12, -0.08), (-0.033, 0.033), (-0.024, 0.021), DRONE, dark, SLIDE),
    ]
    if high:
        g.append(slab("handle", *FIN, DRONE, accent, 'friction="1"'))
    else:
        g.append(slab("handle", (-0.22, -0.12), (-0.015, 0.015), (-0.015, 0.015), DRONE, accent))
    # Chamfer under the lip's outer edge, from 4.5 mm above the lip's underside down to it: the button rides it in.
    theta = math.atan2(0.0045, 0.007)
    half_len, half_t = math.hypot(0.007, 0.0045) / 2, 0.0012
    mid = (0.0365, 0.02325)
    centre = (mid[0] - half_t * math.sin(theta), 0, mid[1] + half_t * math.cos(theta))
    g.append(box("lip_ramp", centre, (half_len, 0.042, half_t), DRONE, accent, f'euler="0 {-theta:.6f} 0" {LATCH}'))
    centre_x = -0.03
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):
        mx, my = centre_x + sx * 0.177, sy * 0.177
        g.append(f'<geom type="capsule" fromto="{v(centre_x + sx * 0.05, sy * 0.05, 0, mx, my, 0)}" size="0.01" '
                 f'{col(DRONE)} rgba="{dark}"/>')
        g.append(f'<geom type="cylinder" pos="{v(mx, my, 0.015)}" size="0.016 0.015" {col(DRONE)} rgba="0.3 0.3 0.32 1"/>')
        g.append(f'<geom name="rotor{i}" type="cylinder" pos="{v(mx, my, 0.035)}" size="0.1 0.0015" contype="0" '
                 f'conaffinity="0" rgba="0.6 0.62 0.66 0.35"/>')
        g.append(f'<site name="rotor{i}" pos="{v(mx, my, 0.035)}" size="0.005" group="4"/>')
    for sy in (1, -1):
        g.append(f'<geom type="capsule" fromto="{v(-0.15, sy * 0.075, -0.1, 0.07, sy * 0.075, -0.1)}" size="0.006" '
                 f'{col(DRONE)} rgba="{dark}"/>')
        for x in (-0.1, 0.02):
            g.append(f'<geom type="capsule" fromto="{v(x, sy * 0.042, -0.03, x, sy * 0.075, -0.1)}" size="0.005" '
                     f'{col(DRONE)} rgba="{dark}"/>')
    g.append(f'<geom type="cylinder" pos="{v(-0.07, 0, 0.032)}" size="0.02 0.006" contype="0" conaffinity="0" '
             f'rgba="0.9 0.9 0.92 1"/>')
    body = "\n        ".join(g)
    return f"""
    <body name="drone" pos="{v(*pos)}">
      <freejoint name="drone"/>
      <inertial pos="-0.03 0 0" mass="1.4" diaginertia="0.012 0.014 0.024"/>
      <site name="drone_grip" pos="{v(*GRIP_HIGH) if high else '-0.2 0 0'}" quat="{TOOL_A_QUAT}" size="0.004" group="4"/>
      <site name="bay_seat" size="0.004" group="4"/>
        {body}
    </body>"""



def battery(n, pos, stripe, high=False):
    """Slide-in battery, 0.6 kg; a spring-loaded latch button (tooth, bridge, pad) on its top at the tail end."""
    t = BAT
    lo, hi = CHARGER_HIGH
    terminals = "".join(f"""
      {box("", ((lo + hi) / 2, s * 0.008, -0.0199), ((hi - lo) / 2 - 0.002, 0.003, 0.0002), 0, "0.85 0.6 0.25 1")}"""
                        for s in (1, -1)) if high else ""
    return f"""
    <body name="battery_{n}" pos="{v(*pos)}">
      <freejoint name="battery_{n}"/>
      <inertial pos="0 0 0" mass="0.6" diaginertia="0.00025 0.0014 0.0015"/>
      {box(f"battery_{n}", (0, 0, 0), (0.08, 0.032, 0.02), t, "0.16 0.17 0.19 1", 'friction="0.3"')}
      {box("", (0, 0, 0.0001), (0.06, 0.0322, 0.008), 0, stripe)}
      {box(f"led_{n}", (0.0805, 0.02, 0.012), (0.0008, 0.005, 0.004), 0, "0.2 0.9 0.2 1")}{terminals}
      <site name="bat{n}_press" pos="0.06 0 -0.003" quat="{TOOL_B_QUAT}" size="0.004" group="4"/>
      <site name="bat{n}_carry" pos="0.06 0 0.0045" quat="{TOOL_B_QUAT}" size="0.004" group="4"/>
      <body name="button_{n}">
        <inertial pos="0.04 0 0.02" mass="0.01" diaginertia="1e-6 1e-6 1e-6"/>
        <joint name="button_{n}" type="slide" axis="0 0 1" range="-0.006 0" stiffness="1000" springref="0.004" damping="2" armature="{0 if high else 0.2}" solreflimit="0.001 1"/>
        <geom name="tooth_{n}" type="capsule" fromto="0.021 -0.008 0.0205 0.021 0.008 0.0205" size="0.003" {col(t)} rgba="0.95 0.8 0.1 1" {LATCH}/>
        {box(f"tooth_face_{n}", (0.0225, 0, 0.01725), (0.0015, 0.008, 0.00525), t, "0.95 0.8 0.1 1", LATCH)}
        {box("", (0.035, 0, 0.0175), (0.011, 0.006, 0.0015), 0, "0.95 0.8 0.1 1")}
        {box(f"button_pad_{n}", (0.059, 0, 0.021), (0.013, 0.014, 0.005), t, "0.95 0.8 0.1 1", SLIDE)}
      </body>
    </body>"""


def stations(high=False):
    """Plinths, arrival stand, takeoff pad and the two-slot charging rack (static)."""
    grey, light = "0.55 0.57 0.6 1", "0.78 0.8 0.83 1"
    g = []
    for name, (x, y, z) in (("plinth_a", BASE_A), ("plinth_b", BASE_B)):
        g.append(slab(name, (x - 0.11, x + 0.11), (y - 0.11, y + 0.11), (0, z), ENV, grey))
    ax, ay, az = ARRIVAL
    top = az - SKID_DROP
    g.append(slab("arrival_top", (ax - 0.16, ax + 0.10), (ay - 0.12, ay + 0.12), (top - 0.02, top), ENV, light))
    g.append(slab("", (ax - 0.05, ax + 0.0), (ay - 0.03, ay + 0.03), (0, top - 0.02), ENV, grey))
    px, py, pz = PAD
    top = pz - SKID_DROP
    g.append(f'<geom name="pad" type="cylinder" pos="{v(px - 0.03, py, top - 0.01)}" size="0.22 0.01" {col(ENV)} '
             f'rgba="0.25 0.27 0.3 1"/>')
    g.append(f'<geom type="cylinder" pos="{v(px - 0.03, py, (top - 0.02) / 2)}" size="0.04 {(top - 0.02) / 2:.4f}" '
             f'{col(ENV)} rgba="{grey}"/>')
    for dx in (-0.05, 0.05):
        g.append(box("", (px - 0.03 + dx, py, top + 0.0003), (0.012, 0.08, 0.0003), 0, "0.95 0.95 0.95 1"))
    g.append(box("", (px - 0.03, py, top + 0.0003), (0.05, 0.012, 0.0003), 0, "0.95 0.95 0.95 1"))
    sx = SLOTS[0][0]
    ys = [s[1] for s in SLOTS]
    floor_z = SLOTS[0][2] - 0.02
    g.append(slab("rack", (sx - 0.12, sx - 0.0), (min(ys) - 0.08, max(ys) + 0.08), (0, floor_z - 0.04), ENV, grey))
    for i, (x, y, z) in enumerate(SLOTS, 1):
        bottom = z - 0.02
        if high:
            # The battery rests on three blocks; the middle one carries the charger contacts.
            lo, hi = x + CHARGER_HIGH[0], x + CHARGER_HIGH[1]
            g.append(slab("", (x - 0.07, x + 0.025), (y - 0.025, y + 0.025), (bottom - 0.04, bottom - 0.004), ENV, light))
            g.append(slab(f"cradle_{i}", (x - 0.07, lo), (y - 0.025, y + 0.025), (bottom - 0.004, bottom), ENV, light))
            g.append(slab(f"charger_contact_{i}", (lo, hi), (y - 0.025, y + 0.025), (bottom - 0.004, bottom), ENV,
                          "0.85 0.6 0.25 1"))
            g.append(slab("", (hi, x + 0.025), (y - 0.025, y + 0.025), (bottom - 0.004, bottom), ENV, light))
        else:
            g.append(slab(f"cradle_{i}", (x - 0.07, x + 0.025), (y - 0.025, y + 0.025), (bottom - 0.04, bottom), ENV,
                          light))
        for s in (1, -1):
            g.append(slab("", (x - 0.07, x + 0.025), (y + s * 0.034, y + s * 0.040), (bottom, bottom + 0.01), ENV, light))
        g.append(slab(f"charger_{i}", (x - 0.09, x - 0.082), (y - 0.03, y + 0.03), (bottom - 0.04, bottom + 0.03), ENV,
                      "0.2 0.4 0.75 1"))
    return "\n    ".join(g)


def site(name, pos, quat="1 0 0 0"):
    return f'<site name="{name}" pos="{v(*pos)}" quat="{quat}" size="0.01" group="4"/>'


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return v(math.cos(h), 0, 0, math.sin(h))


def xml(high=False):
    sites = [
        site("home_a", HOME_A, TOOL_A_QUAT),
        site("home_b", HOME_B, TOOL_B_QUAT),
        site("swap_drone", SWAP),
        site("pad_drone", PAD, yaw_quat(PAD_YAW_HIGH)) if high else site("pad_drone", PAD),
        site("slot_1", SLOTS[0]),
        site("slot_2", SLOTS[1]),
    ]
    holds = ("Friction alone holds a gripped object; the button's tooth in the bay's notch holds a latched battery; "
             "no welds." if high else "Welds grasp_* hold a gripped object; latch_* hold a latched battery.")
    # Elliptic cones with impratio 10 keep friction stiff against the normal force. MuJoCo's friction acts on
    # velocities through a soft constraint, so a held object creeps; the noslip pass solves friction again without the
    # softness, to a tight tolerance (the default 1e-6 stops early), so a grip below its limit does not slide.
    option = ('impratio="10" integrator="implicitfast" cone="elliptic" noslip_iterations="20" '
              'noslip_tolerance="1e-12"' if high
              else 'impratio="10" integrator="implicitfast" cone="elliptic"')
    return f"""<!-- Generated by tools/gen_swap_cell.py; edit that file, not this one.
     Battery swap cell: arm A (holder) and arm B (swapper), UR10e chains of models/cell.xml with two-finger grippers;
     a generic X quadcopter with a slide-in battery and a spring-loaded latch button; a two-slot charging rack;
     the arrival stand and the takeoff pad. {holds} -->
<mujoco model="swap_cell">
  <compiler angle="radian" meshdir="ur10e/assets" autolimits="true"/>

  <option timestep="0.0005" {option}/>

  <visual>
    <headlight diffuse="0.5 0.5 0.5" ambient="0.35 0.35 0.35"/>
    <global offwidth="1280" offheight="960"/>
  </visual>

  <default>
    <geom solref="0.004 1" solimp="0.95 0.99 0.0005 0.5 2" group="1"/>
    <equality solref="0.005 1"/>
    <default class="ur10e">
      <material shininess="0.25"/>
      <joint range="-6.28319 6.28319" armature="0.1" axis="0 1 0"/>
      <site size="0.001 0.005 0.005" group="4" rgba="0.5 0.5 0.5 0.3"/>
      <default class="size4"/>
      <default class="size3">
        <default class="size3_limited">
          <joint range="-3.1415 3.1415"/>
        </default>
      </default>
      <default class="size2"/>
      <default class="visual">
        <geom type="mesh" contype="0" conaffinity="0" group="2"/>
      </default>
      <default class="collision">
        <geom type="capsule" group="3"/>
        <default class="eef_collision">
          <geom type="cylinder"/>
        </default>
      </default>
    </default>
  </default>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.97 0.98 1" rgb2="0.75 0.8 0.86" width="256" height="256"/>
    <texture name="floor" type="2d" builtin="checker" rgb1="0.82 0.84 0.87" rgb2="0.76 0.78 0.81" width="512" height="512"/>
    <material name="floor" texture="floor" texrepeat="8 8"/>
    <material name="black" class="ur10e" rgba="0.033 0.033 0.033 1"/>
    <material name="jointgray" class="ur10e" rgba="0.278 0.278 0.278 1"/>
    <material name="linkgray" class="ur10e" rgba="0.82 0.82 0.82 1"/>
    <material name="urblue" class="ur10e" rgba="0.49 0.678 0.8 1"/>
    {"".join(f'''
    <mesh name="{m}" file="{m}.stl"/>''' for m in ("base_0", "base_1", "shoulder_0", "shoulder_1", "shoulder_2",
      "upperarm_0", "upperarm_1", "upperarm_2", "upperarm_3", "forearm_0", "forearm_1", "forearm_2", "forearm_3",
      "wrist1_0", "wrist1_1", "wrist1_2", "wrist2_0", "wrist2_1", "wrist2_2", "wrist3"))}
  </asset>

  <worldbody>
    <light pos="1 -1 3" dir="-0.3 0.3 -1" diffuse="0.6 0.6 0.6" directional="true" castshadow="false"/>
    <geom name="floor" type="plane" size="4 4 0.05" material="floor" {col(ENV)}/>
    {stations(high)}
    {chr(10).join("    " + s for s in sites).strip()}
    <body name="a_mount" pos="{v(*BASE_A)}">{arm("a_", ARM_A, high)}
    </body>
    <body name="b_mount" pos="{v(*BASE_B)}">{arm("b_", ARM_B, high)}
    </body>
    {drone(ARRIVAL, high).strip()}
    {battery(1, ARRIVAL, "0.2 0.45 0.9 1", high).strip()}
    {battery(2, SLOTS[1], "0.95 0.55 0.1 1", high).strip()}
  </worldbody>
{"" if high else EQUALITY}</mujoco>
"""


EQUALITY = """
  <equality>
    <weld name="grasp_a" body1="a_tool" body2="drone" active="false"/>
    <weld name="grasp_b1" body1="b_tool" body2="battery_1" active="false"/>
    <weld name="grasp_b2" body1="b_tool" body2="battery_2" active="false"/>
    <weld name="latch_1" body1="drone" body2="battery_1"/>
    <weld name="latch_2" body1="drone" body2="battery_2" active="false"/>
  </equality>
"""


def main() -> None:
    for out, high in ((OUT, False), (OUT_HIGH, True)):
        out.write_text(xml(high), newline="\n")
        print("wrote", out)


if __name__ == "__main__":
    main()
