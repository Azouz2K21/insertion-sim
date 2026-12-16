//! JSON lines of the live protocol: hello, state and event; `--live` prints them, `--log-jsonl` writes them.

use crate::cell::{Fault, Level, Note, Swap, PARAM_SPECS};
use crate::log::{num, nums, object, text};
use crate::world::{A, B};

/// First line: what the cell has and what can be changed.
pub fn hello(s: &Swap) -> String {
    let values = s.params.values();
    let params: Vec<(&str, String)> = PARAM_SPECS
        .iter()
        .zip(values)
        .map(|(p, v)| {
            let spec = object(&[
                ("value", num(v, 4)),
                ("min", num(p.min, 4)),
                ("max", num(p.max, 4)),
                ("unit", text(p.unit)),
                ("desc", text(p.desc)),
            ]);
            (p.name, spec)
        })
        .collect();
    let faults: Vec<(&str, String)> = Fault::ALL
        .iter()
        .map(|f| (f.name(), text(f.describe())))
        .collect();
    let checks: Vec<(&str, String)> = s
        .checks()
        .iter()
        .map(|c| {
            let spec = object(&[("limit", num(c.limit, 3)), ("unit", text(c.unit))]);
            (c.name, spec)
        })
        .collect();
    let steps: Vec<String> = s.seq.steps.iter().map(|st| text(st.name)).collect();
    object(&[
        ("type", text("hello")),
        ("model", text("models/swap_cell.xml")),
        ("nq", s.world.data.qpos().len().to_string()),
        ("steps", format!("[{}]", steps.join(","))),
        ("params", object(&params)),
        ("faults", object(&faults)),
        ("checks", object(&checks)),
    ])
}

fn arm(s: &Swap, a: usize) -> String {
    let q = s.world.q(a);
    let c = &s.arms[a];
    let tcp = c.kin.tcp(&q).translation.vector;
    let target = c.reference.translation.vector;
    object(&[
        ("q", nums(&q, 4)),
        ("qd", nums(&s.world.qd(a), 4)),
        ("torque", nums(&c.torque, 2)),
        ("torque_limit", nums(&c.torque_limit(), 1)),
        ("tcp", nums(tcp.as_slice(), 4)),
        ("tcp_target", nums(target.as_slice(), 4)),
        ("tcp_error_mm", num(c.tracking_error(&q) * 1000.0, 3)),
        ("gripper_closed", s.grippers[a].closing.to_string()),
    ])
}

/// One state line.
pub fn state(s: &Swap) -> String {
    let k = s.work_battery();
    let c = &s.contacts;
    let checks: Vec<(&str, String)> = s
        .checks()
        .iter()
        .map(|c| {
            let v = object(&[("value", num(c.value, 3)), ("ok", c.ok.to_string())]);
            (c.name, v)
        })
        .collect();
    let faults: Vec<String> = s.faults.iter().map(|f| text(f.name())).collect();
    let params: Vec<(&str, String)> = PARAM_SPECS
        .iter()
        .zip(s.params.values())
        .map(|(p, v)| (p.name, num(v, 4)))
        .collect();
    object(&[
        ("type", text("state")),
        ("t", num(s.t, 3)),
        ("step", text(s.seq.step_name())),
        (
            "step_index",
            s.seq.step.min(s.seq.steps.len() - 1).to_string(),
        ),
        ("qpos", nums(s.world.data.qpos(), 5)),
        ("arms", object(&[("A", arm(s, A)), ("B", arm(s, B))])),
        (
            "forces",
            object(&[
                ("button_n", num(c.button_n[k], 2)),
                ("drone_contact_n", num(c.drone_max_n, 2)),
                ("grip_A_n", num(c.grip_n[A], 2)),
                ("grip_B_n", num(c.grip_n[B], 2)),
            ]),
        ),
        (
            "button_travel_mm",
            num(s.world.button_travel(k) * 1000.0, 3),
        ),
        ("latched", s.latch[k].engaged.to_string()),
        (
            "soc",
            object(&[
                ("battery_1", num(s.soc[0], 2)),
                ("battery_2", num(s.soc[1], 2)),
            ]),
        ),
        ("checks", object(&checks)),
        ("faults_active", format!("[{}]", faults.join(","))),
        ("params", object(&params)),
    ])
}

/// One event line.
pub fn event(n: &Note) -> String {
    let level = match n.level {
        Level::Info => "info",
        Level::Warn => "warn",
        Level::Error => "error",
    };
    object(&[
        ("type", text("event")),
        ("t", num(n.t, 3)),
        ("text", text(&n.text)),
        ("level", text(level)),
    ])
}
