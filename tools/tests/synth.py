"""Synthetic run logs made from the proto messages, standing in for the sim in the tests."""

import math

import numpy as np
from mcap.writer import CompressionType
from mcap_protobuf.writer import Writer

import runlog
from runlog import pb

PERIOD_S = 0.002
COUNTS_PER_RAD = runlog.counts_per_rad()
SOCKET = np.array([0.80, 0.00, 0.40])
SOCKET_AXIS = np.array([0.0, 0.0, 1.0])
MOTION_AXIS = np.array([0.0, 1.0, 0.0])  # across the socket axis, as breathing is in the cell
# (axis, amplitude_mm, frequency_hz, phase_deg), the nominal scenario's breathing and heartbeat
MOTION = [(MOTION_AXIS, 2.0, 0.25, 30.0), (MOTION_AXIS, 0.5, 1.2, 0.0)]
SEAT_DEPTH_M = 0.015
Q0 = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
INSERT_START_S, CONTACT_S, SEATED_S, DONE_S = 3.0, 4.0, 4.5, 5.0


def socket_position(t):
    """Socket mouth position at time t."""
    p = SOCKET.copy()
    for axis, amp_mm, freq, phase in MOTION:
        p += axis * amp_mm / 1000 * math.sin(2 * math.pi * freq * t + math.radians(phase))
    return p


def state_at(t, abort_at_s):
    if abort_at_s is not None and t >= abort_at_s:
        return "SafeStop"
    for end, name in ((1.0, "Approach"), (INSERT_START_S, "Align"), (DONE_S, "Insert")):
        if t < end:
            return name
    return "Done"


def depth_at(t, abort_at_s):
    """Plug tip past the socket mouth: hovering 30 mm out, then a linear insertion to the seat."""
    t = min(t, abort_at_s) if abort_at_s is not None else t
    if t < INSERT_START_S:
        return -0.03
    return min(-0.03 + 0.045 * (t - INSERT_START_S) / (SEATED_S - INSERT_START_S), SEAT_DEPTH_M)


def axial_force_at(t, push_n, abort_at_s):
    if abort_at_s is not None and t >= abort_at_s:
        return 0.0
    if t < CONTACT_S:
        return 0.0
    if t < SEATED_S:
        return push_n * (t - CONTACT_S) / (SEATED_S - CONTACT_S)
    return 10.0


def tool_quat(tilt_deg):
    """Plug pointing down the socket axis, tilted about x by tilt_deg."""
    a = math.pi - math.radians(tilt_deg)
    return [math.cos(a / 2), math.sin(a / 2), 0.0, 0.0]


def active(fault, t):
    return fault["start_s"] <= t < fault["start_s"] + fault.get("duration_s", 0.0)


def lost_at(faults, seq):
    """True when message seq is one of the count lost from a message_loss start."""
    return any(0 <= seq - 1 - round(f["start_s"] / PERIOD_S) < f["count"] for f in faults)


def write_run(path, duration_s=8.0, faults=(), abort_at_s=None, abort_fault="", push_n=90.0, tracking_mm=0.3,
              final_offset_mm=0.2, tilt_deg=0.3, final_qd=0.0, tracker_latency=5, ft_latency=1, seed=1,
              compression=CompressionType.ZSTD, channel_order=("/bus/command", "/bus/sensors", "/truth"), edit=None,
              carrier_m_per_n=0.0):
    """Writes a run with Approach, Align, Insert (seated at 4.5 s) and Done; edit(seq, truth) may alter a Truth."""
    rng = np.random.default_rng(seed)
    q = Q0.copy()
    counts = np.round(q * COUNTS_PER_RAD).astype(int)
    lost = {"command": [], "sensor": []}
    for f in faults:
        if f["kind"] == "message_loss":
            lost[f["direction"]].append(f)
    applied = 0
    with open(path, "wb") as out:
        writer = Writer(out, compression=compression)
        writer.write_message("/run", pb.RunInfo(scenario="synthetic", seed=seed, physics_dt_s=0.0005,
                                                control_period_s=PERIOD_S, seat_depth_m=SEAT_DEPTH_M), log_time=0)
        for f in faults:
            writer.write_message("/events", pb.Event(sim_time_ns=int(f["start_s"] * 1e9), kind="fault_start",
                                                     name=f["kind"]), log_time=int(f["start_s"] * 1e9))
        for seq in range(1, int(round(duration_s / PERIOD_S)) + 1):
            t0, t = (seq - 1) * PERIOD_S, seq * PERIOD_S
            state = state_at(t0, abort_at_s)
            moving = state in ("Approach", "Align", "Insert")
            v_cmd = 0.05 * math.sin(2 * math.pi * 0.5 * t0) * np.ones(6) if moving else np.zeros(6)
            aimed = socket_position(t0) + depth_at(t0, abort_at_s) * SOCKET_AXIS
            status = pb.ControllerStatus(state=state, fault=abort_fault if state == "SafeStop" else "",
                                         tool_target=[*aimed, 1.0, 0.0, 0.0, 0.0])
            command = pb.Command(seq=seq, joint_velocity=v_cmd, drives_enabled=True, status=status)
            if not lost_at(lost["command"], seq):
                applied = seq
                q = q + v_cmd * PERIOD_S
            frame = pb.SensorFrame(seq=seq, sim_time_ns=round(t * 1e9), applied_command_seq=applied)
            if lost_at(lost["sensor"], seq):
                frame.frame_lost = True
            else:
                fill_frame(frame, t, q, counts, faults, rng, push_n, abort_at_s, tracker_latency, ft_latency,
                           carrier_m_per_n)
            truth = make_truth(t, q, v_cmd if moving else np.full(6, final_qd), faults, push_n, abort_at_s,
                               tracking_mm, final_offset_mm, tilt_deg)
            if edit:
                edit(seq, truth)
            messages = {"/bus/command": (command, round(t0 * 1e9)), "/bus/sensors": (frame, round(t * 1e9)),
                        "/truth": (truth, round(t * 1e9))}
            for channel in channel_order:
                msg, log_time = messages[channel]
                writer.write_message(channel, msg, log_time=log_time)
        writer.finish()


def fill_frame(frame, t, q, counts, faults, rng, push_n, abort_at_s, tracker_latency, ft_latency, carrier_m_per_n):
    for j in range(6):
        dropped = any(f["kind"] == "encoder_dropout" and f["joint"] == j and active(f, t) for f in faults)
        if not dropped:
            counts[j] = round(q[j] * COUNTS_PER_RAD + rng.normal(0.0, 1.0))
        frame.encoders.add(counts=int(counts[j]), valid=not dropped)
        frame.drives.add(enabled=True, torque_nm=10.0)
    ft_delay = sum(f["delay_ms"] / 1000 for f in faults if f["kind"] == "latency_spike"
                   and f["sensor"] in ("ft", "all") and active(f, t))
    stamp = max(0.0, t - ft_latency * PERIOD_S - ft_delay)
    force = np.array([0.0, 0.0, axial_force_at(stamp, push_n, abort_at_s)]) + rng.normal(0.0, 0.5, 3)
    for f in faults:
        if f["kind"] == "ft_bias" and active(f, stamp):
            force += np.array(f["force_n"])
    frame.wrench.force.extend(force)
    frame.wrench.torque.extend(rng.normal(0.0, 0.05, 3))
    frame.wrench.stamp_ns = round(stamp * 1e9)
    tr_delay = sum(f["delay_ms"] / 1000 for f in faults if f["kind"] == "latency_spike"
                   and f["sensor"] in ("tracker", "all") and active(f, t))
    sample = max(0, math.floor(round((t - tracker_latency * PERIOD_S - tr_delay) / 0.01, 6))) * 0.01
    sample_rng = np.random.default_rng(round(sample * 100))
    pushed = SOCKET_AXIS * carrier_m_per_n * axial_force_at(sample, push_n, abort_at_s)  # the sprung carrier gives way
    frame.target.position.extend(socket_position(sample) + pushed + sample_rng.normal(0.0, 0.0002, 3))
    frame.target.quat_wxyz.extend([1.0, 0.0, 0.0, 0.0])
    frame.target.stamp_ns = round(sample * 1e9)
    frame.target.valid = True


def make_truth(t, q, qd, faults, push_n, abort_at_s, tracking_mm, final_offset_mm, tilt_deg):
    mouth = socket_position(t)
    depth = depth_at(t, abort_at_s)
    state = state_at(t, abort_at_s)
    if state == "Approach":
        lateral = 0.05
    elif state in ("Align", "Insert"):
        lateral = tracking_mm / 1000 * math.sin(2 * math.pi * 3.0 * t)
    else:
        lateral = final_offset_mm / 1000
    tip = mouth - depth * SOCKET_AXIS + np.array([lateral, 0.0, 0.0])
    return pb.Truth(sim_time_ns=round(t * 1e9), q=q, qd=qd, tool_pose=[*tip, *tool_quat(tilt_deg)],
                    socket_pose=[*mouth, 1.0, 0.0, 0.0, 0.0], insertion_depth_m=depth,
                    axial_force_n=axial_force_at(t, push_n, abort_at_s),
                    active_faults=[f["kind"] for f in faults if active(f, t)])
