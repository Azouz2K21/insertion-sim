//! A whole run in one process: the sequence to its end, the MCAP log and `summary.json`.

use crate::cell::{arm_name, Level, Limits, Note, Params, Swap, PERIOD};
use crate::charge;
use crate::fidelity::{CellModel, Fidelity};
use crate::log::{num, nums, object, text, Log};
use crate::stream;
use crate::world::{A, B};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// Log a state record every this many control periods (20 ms).
pub const STATE_EVERY: u64 = 10;
/// Sim time between state lines of the JSON-lines log, ms.
const JSONL_EVERY_MS: u64 = 33;
/// Sim time the run goes on after the sequence ends, s.
const TAIL_S: f64 = 1.0;
/// Longest run, s.
const MAX_S: f64 = 300.0;

/// Default models folder of this repository.
pub fn default_models() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models")
}

/// Limits from `models/swap_checks.toml` that the run stops at.
pub fn limits(models: &Path) -> Result<Limits, String> {
    let text = std::fs::read_to_string(models.join("swap_checks.toml"))
        .map_err(|e| format!("swap_checks.toml: {e}"))?;
    let t: toml::Table = text.parse().map_err(|e| format!("swap_checks.toml: {e}"))?;
    let get = |k: &str| -> Result<f64, String> {
        let v = t
            .get(k)
            .and_then(|s| s.get("limit"))
            .ok_or(format!("swap_checks.toml: no {k}.limit"))?;
        v.as_float()
            .or(v.as_integer().map(|i| i as f64))
            .ok_or(format!("{k}.limit is not a number"))
    };
    Ok(Limits {
        tracking_m: get("max_tracking_error_mm")? / 1000.0,
        following_rad: get("max_following_error_mrad")? / 1000.0,
        button_n: get("peak_button_force_n")?,
        drone_contact_n: get("peak_drone_contact_n")?,
        release_gap_m: get("release_gap_mm")? / 1000.0,
        lift_m: get("lift_m")?,
    })
}

fn ns(n: u64) -> u64 {
    n * (PERIOD * 1e9).round() as u64
}

fn level(l: Level) -> &'static str {
    match l {
        Level::Info => "info",
        Level::Warn => "warn",
        Level::Error => "error",
    }
}

/// JSON of an event.
pub fn note_json(n: &Note) -> String {
    object(&[
        ("t", num(n.t, 3)),
        ("text", text(&n.text)),
        ("level", text(level(n.level))),
    ])
}

/// Compact state record of the log.
pub fn state_json(s: &mut Swap) -> String {
    let latched = s.latched();
    let grasp = s.grasps();
    let w = &mut s.world;
    let travel = [w.button_travel(0) * 1000.0, w.button_travel(1) * 1000.0];
    let err = [A, B].map(|a| s.arms[a].tracking_error(&w.q(a)) * 1000.0);
    let c = &s.contacts;
    let mut fields = vec![
        ("t", num(s.t, 3)),
        ("step", s.seq.step.to_string()),
        ("qpos", nums(w.data.qpos(), 5)),
        ("travel_mm", nums(&travel, 3)),
        ("latched", format!("[{},{}]", latched[0], latched[1])),
        ("grasp", format!("[{},{},{}]", grasp[0], grasp[1], grasp[2])),
        ("soc", nums(&s.soc, 2)),
        ("thrust", nums(&s.thrust, 2)),
        ("button_n", nums(&c.button_n, 2)),
        ("drone_n", num(c.drone_max_n, 2)),
        ("grip_n", nums(&c.grip_n, 1)),
        ("err_mm", nums(&err, 3)),
    ];
    if s.fidelity == Fidelity::High {
        let force = [A, B].map(|a| {
            let w = &s.arms[a].sensors.wrench;
            (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt()
        });
        fields.push(("wrist_force_n", nums(&force, 2)));
        fields.push(("slip_mm", nums(&s.grip.map(|g| g.slip_m * 1000.0), 3)));
        fields.push(("pad_n", nums(&c.pad_normal_n, 1)));
        fields.push(("charge_a", nums(&s.charge.map(|c| c.current_a), 2)));
        fields.push(("charger_n", nums(&c.charger_n, 2)));
    }
    object(&fields)
}

/// What a finished run reports.
pub struct Outcome {
    pub summary: String,
    pub hash: String,
    pub passed_sequence: bool,
}

/// JSON-lines log of the live protocol, written as the run goes.
struct Lines {
    file: std::io::BufWriter<std::fs::File>,
    path: PathBuf,
    last: Option<u64>,
}

impl Lines {
    fn create(path: &Path) -> Result<Lines, String> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(Lines {
            file: std::io::BufWriter::new(file),
            path: path.to_path_buf(),
            last: None,
        })
    }

    fn line(&mut self, text: &str) -> Result<(), String> {
        writeln!(self.file, "{text}").map_err(|e| format!("{}: {e}", self.path.display()))
    }

    /// A state line when the sim clock enters a new 33 ms slot.
    fn state(&mut self, s: &Swap) -> Result<(), String> {
        let slot = s.n * (PERIOD * 1000.0).round() as u64 / JSONL_EVERY_MS;
        if self.last != Some(slot) {
            self.last = Some(slot);
            self.line(&stream::state(s))?;
        }
        Ok(())
    }
}

/// Run the sequence with this seed and these settings; writes `out/run.mcap`, `out/summary.json` and, if asked, a JSON-lines log.
pub fn run(
    models: &Path,
    seed: u64,
    params: Params,
    out: &Path,
    jsonl: Option<&Path>,
) -> Result<Outcome, String> {
    std::fs::create_dir_all(out).map_err(|e| format!("{}: {e}", out.display()))?;
    let mut swap = Swap::new(models, seed, params.clone(), limits(models)?)?;
    let mut log = Log::create(&out.join("run.mcap"))?;
    let mut lines = jsonl.map(Lines::create).transpose()?;
    if let Some(l) = &mut lines {
        l.line(&stream::hello(&swap))?;
    }
    let mut info = vec![
        ("model", text(&format!("models/{}", swap.fidelity.model()))),
        ("seed", seed.to_string()),
        ("physics_dt_s", num(swap.world.dt(), 6)),
        ("control_period_s", num(PERIOD, 6)),
        (
            "steps",
            format!(
                "[{}]",
                swap.seq
                    .steps
                    .iter()
                    .map(|s| text(s.name))
                    .collect::<Vec<_>>()
                    .join(",")
            ),
        ),
        ("mujoco_version", text(&sim::mujoco::version())),
        ("params", params_json(&params)),
    ];
    // Ideal runs keep the log they wrote before the fidelity switch existed.
    if swap.fidelity == Fidelity::High {
        info.push(("fidelity", text("high")));
    }
    log.write(0, 0, &object(&info))?;
    let wall = Instant::now();
    let mut end = None;
    loop {
        for n in std::mem::take(&mut swap.notes) {
            log.write(2, (n.t * 1e9).round() as u64, &note_json(&n))?;
            if let Some(l) = &mut lines {
                l.line(&stream::event(&n))?;
            }
        }
        if let Some(l) = &mut lines {
            l.state(&swap)?;
        }
        if swap.n % STATE_EVERY == 0 {
            let state = state_json(&mut swap);
            log.write(1, ns(swap.n), &state)?;
        }
        if end.is_some_and(|e| swap.t >= e) || swap.t >= MAX_S {
            break;
        }
        swap.period();
        if swap.over() && end.is_none() {
            end = Some(swap.t + TAIL_S);
        }
    }
    let wall_s = wall.elapsed().as_secs_f64();
    let hash = log.finish()?;
    if let Some(mut l) = lines {
        l.file
            .flush()
            .map_err(|e| format!("{}: {e}", l.path.display()))?;
    }
    let summary = summary_json(&mut swap, seed, &hash, wall_s);
    std::fs::write(out.join("summary.json"), &summary).map_err(|e| format!("summary.json: {e}"))?;
    Ok(Outcome {
        summary,
        hash,
        passed_sequence: swap.seq.phase == crate::sequencer::Phase::Done,
    })
}

/// JSON of the settings.
pub fn params_json(p: &Params) -> String {
    object(&[
        ("speed_scale", num(p.speed_scale, 4)),
        ("tip_gain_per_s", num(p.tip_gain_per_s, 4)),
        ("grip_force_n", num(p.grip_force_n, 4)),
        ("press_depth_mm", num(p.press_depth_mm, 4)),
        ("insert_speed_mm_s", num(p.insert_speed_mm_s, 4)),
        ("charge_rate_pct_s", num(p.charge_rate_pct_s, 4)),
        ("hover_m", num(p.hover_m, 4)),
    ])
}

/// Grip, latch and charge metrics of a high-fidelity run.
fn high_metrics(s: &Swap) -> Vec<(&'static str, String)> {
    let m = &s.metrics;
    let objects = ["drone", "battery_1", "battery_2"];
    let per_object = |v: [f64; 3], scale: f64, digits: usize| {
        let fields: Vec<(&str, String)> = objects
            .iter()
            .zip(v)
            .map(|(&o, x)| (o, num(x * scale, digits)))
            .collect();
        object(&fields)
    };
    let opt = |v: Option<f64>| v.map_or("null".into(), |x| num(x, 2));
    let charge = |k: usize| {
        object(&[
            ("start_s", opt(m.charge_start_s[k])),
            ("soc_pct", num(s.soc[k], 2)),
            ("current_a", num(s.charge[k].current_a, 2)),
            ("peak_current_a", num(m.peak_charge_a[k], 2)),
            ("cv_phase", s.charge[k].cv.to_string()),
        ])
    };
    vec![
        ("max_slip_mm", per_object(m.max_slip_m, 1000.0, 3)),
        ("min_grip_margin", per_object(m.min_grip_margin, 1.0, 2)),
        (
            "latch_release_n",
            format!(
                "[{},{}]",
                opt(m.latch_release_n[0]),
                opt(m.latch_release_n[1])
            ),
        ),
        (
            "latch_engage_n",
            format!(
                "[{},{}]",
                opt(m.latch_engage_n[0]),
                opt(m.latch_engage_n[1])
            ),
        ),
        (
            "charge",
            object(&[("battery_1", charge(0)), ("battery_2", charge(1))]),
        ),
        (
            "charge_model",
            object(&[
                ("capacity_ah", num(charge::CAPACITY_AH, 2)),
                ("cc_rate_c", num(charge::C_RATE, 2)),
                ("cv_volts", num(charge::CELLS * charge::CV_CELL_V, 2)),
                (
                    "time_compression",
                    num(charge::speedup(s.params.charge_rate_pct_s), 1),
                ),
                ("contact_min_n", num(charge::CONTACT_N, 2)),
            ]),
        ),
    ]
}

fn summary_json(s: &mut Swap, seed: u64, hash: &str, wall_s: f64) -> String {
    let steps: Vec<String> = s
        .seq
        .steps
        .iter()
        .zip(&s.seq.records)
        .enumerate()
        .map(|(i, (step, r))| {
            object(&[
                ("name", text(step.name)),
                ("start_s", num(r.start_s, 3)),
                ("end_s", r.end_s.map_or("null".into(), |e| num(e, 3))),
                ("timeout_s", num(s.seq.timeout(i), 1)),
            ])
        })
        .collect();
    let latched = s.latched();
    let depleted_held = s.holds_battery(0);
    let w = &mut s.world;
    let in_drone: Vec<usize> = (0..2)
        .filter(|&k| latched[k] && w.seat_error(k) < crate::latch::SEAT_TOLERANCE)
        .collect();
    let slot = w.site("slot_1").expect("slot_1").translation.vector;
    let slot_error = (w.body(w.battery[0]).translation.vector - slot).norm();
    let m = &s.metrics;
    let name = |k: usize| format!("battery_{}", k + 1);
    let wrist = [A, B].map(|a| s.arms[a].sensors.peak_force_n);
    let mut metrics = vec![
        (
            "peak_button_force_n",
            num(m.peak_button_n[0].max(m.peak_button_n[1]), 2),
        ),
        ("peak_button_force_n_per_battery", nums(&m.peak_button_n, 2)),
        ("peak_drone_contact_n", num(m.peak_drone_contact_n, 2)),
        ("peak_grip_n", nums(&m.peak_grip_n, 2)),
        ("arm_contacts", m.arm_contacts.to_string()),
        (
            "max_tracking_error_mm",
            num(m.max_tracking_m[0].max(m.max_tracking_m[1]) * 1000.0, 3),
        ),
        (
            "max_tracking_error_mm_per_arm",
            nums(&m.max_tracking_m.map(|x| x * 1000.0), 3),
        ),
        ("drone_drops", m.drops.to_string()),
        (
            "release_gap_mm",
            m.release_gap_m
                .map_or("null".into(), |g| num(g * 1000.0, 2)),
        ),
        ("lift_m", num(m.lift_m, 3)),
        (
            "battery_in_drone",
            in_drone.first().map_or("null".into(), |&k| text(&name(k))),
        ),
        (
            "battery_in_drone_latched",
            (!in_drone.is_empty()).to_string(),
        ),
        (
            "battery_in_drone_soc_pct",
            in_drone
                .first()
                .map_or("null".into(), |&k| num(s.soc[k], 1)),
        ),
        ("depleted_slot_error_mm", num(slot_error * 1000.0, 2)),
        (
            "depleted_in_rack",
            (!depleted_held && slot_error < 0.003).to_string(),
        ),
        (
            "soc_pct",
            object(&[(&name(0), num(s.soc[0], 1)), (&name(1), num(s.soc[1], 1))]),
        ),
        (
            "max_following_error_mrad",
            num(
                m.max_following_rad[0].max(m.max_following_rad[1]) * 1000.0,
                3,
            ),
        ),
        (
            "max_following_error_mrad_per_arm",
            nums(&m.max_following_rad.map(|x| x * 1000.0), 3),
        ),
        ("min_manipulability_per_arm", nums(&m.min_manipulability, 4)),
    ];
    if s.fidelity == Fidelity::High {
        metrics.push(("peak_wrist_force_n_per_arm", nums(&wrist, 2)));
        metrics.extend(high_metrics(s));
    }
    let metrics = object(&metrics);
    let rtf = s.t / wall_s.max(1e-9);
    object(&[
        ("seed", seed.to_string()),
        ("fidelity", text(s.fidelity.name())),
        (
            "outcome",
            text(if s.seq.phase == crate::sequencer::Phase::Done {
                "done"
            } else {
                "safe_stop"
            }),
        ),
        ("stop_reason", text(&s.seq.reason)),
        ("sim_time_s", num(s.t, 3)),
        ("wall_time_s", num(wall_s, 2)),
        ("real_time_factor", num(rtf, 1)),
        ("physics_dt_s", num(s.world.dt(), 6)),
        ("control_period_s", num(PERIOD, 6)),
        ("params", params_json(&s.params)),
        ("steps", format!("[{}]", steps.join(","))),
        ("metrics", metrics),
        (
            "arms",
            format!("[{},{}]", text(arm_name(A)), text(arm_name(B))),
        ),
        ("hash", text(hash)),
    ]) + "\n"
}
