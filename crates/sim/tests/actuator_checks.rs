//! Actuator-level checks of the high-fidelity joint model on one joint and a rigid link (docs/fidelity.md).
//!
//! With `FIDELITY_CHECKS_OUT=<folder>` each check also writes its data as CSV for `tools/actuator_plots.py`.

use sim::cell::Cell;
use sim::devices::{ActuatorParams, Bench};
use sim::hardware::{default_models, RobotConfig};
use sim::rng::{SeededRng, Stream};
use std::f64::consts::TAU;
use std::fmt::Write as _;

struct Setup {
    params: Vec<ActuatorParams>,
    rated_nm: [f64; 6],
    max_speed: [f64; 6],
    dt: f64,
    /// Link inertia about each joint at the start pose, the other joints held, kg m^2.
    inertia: [f64; 6],
    /// Gravity torque on each joint at the start pose, N m.
    gravity: [f64; 6],
}

fn setup() -> Setup {
    let text = std::fs::read_to_string(default_models().join("robot.toml")).unwrap();
    let robot: RobotConfig = toml::from_str(&text).unwrap();
    let table: toml::Table = text.parse().unwrap();
    let max_speed: [f64; 6] = table["arm"]["max_joint_speed_rad_s"]
        .clone()
        .try_into()
        .unwrap();
    let rated = robot.drives.rated_torque_nm;
    let dt = robot.fidelity.physics_dt_s;
    let mut cell = Cell::load(&default_models().join("cell.xml"), dt).unwrap();
    cell.use_actuators([0.0; 6]);
    let gravity = cell.holding_torque();
    let inertia = std::array::from_fn(|j| {
        let mut c = Cell::load(&default_models().join("cell.xml"), dt).unwrap();
        c.use_actuators([0.0; 6]);
        (0..6)
            .filter(|&k| k != j)
            .for_each(|k| c.set_joint_locked(k, true));
        let mut torque = c.holding_torque();
        let push = 1.0;
        torque[j] += push;
        c.step(0.0, &torque);
        push * dt / c.qd()[j]
    });
    Setup {
        params: (0..6).map(|j| robot.actuators.joint(j, rated[j])).collect(),
        rated_nm: rated,
        max_speed,
        dt,
        inertia,
        gravity,
    }
}

fn bench(s: &Setup, j: usize, load_nm: f64) -> Bench {
    let mut b = Bench::new(s.params[j], s.inertia[j], load_nm);
    b.dt = s.dt;
    b
}

fn rng() -> SeededRng {
    SeededRng::new(1, Stream::MotorEncoders)
}

/// Write `text` as `<name>.csv` when FIDELITY_CHECKS_OUT is set.
fn save(name: &str, text: &str) {
    if let Ok(dir) = std::env::var("FIDELITY_CHECKS_OUT") {
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(std::path::Path::new(&dir).join(format!("{name}.csv")), text).unwrap();
    }
}

#[test]
fn link_inertias_and_gravity_are_plausible() {
    let s = setup();
    let mut csv = String::from("joint,inertia_kg_m2,gravity_nm,reflected_rotor_kg_m2,rated_nm\n");
    for j in 0..6 {
        writeln!(
            csv,
            "{j},{},{},{},{}",
            s.inertia[j],
            s.gravity[j],
            s.params[j].reflected_inertia(),
            s.rated_nm[j]
        )
        .unwrap();
        assert!(
            s.inertia[j] > 0.01 && s.inertia[j] < 50.0,
            "{j}: {}",
            s.inertia[j]
        );
        assert!(
            s.gravity[j].abs() < 0.6 * s.rated_nm[j],
            "{j}: {}",
            s.gravity[j]
        );
    }
    save("joints", &csv);
}

#[test]
fn friction_seen_through_the_current_matches_the_model() {
    let s = setup();
    let mut csv = String::from("joint,speed_rad_s,model_nm,estimate_nm\n");
    let speeds = [0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0];
    for j in [0, 2, 4] {
        let f = s.params[j].friction;
        for w in speeds.iter().flat_map(|&w| [-w, w]) {
            let mut b = bench(&s, j, 0.0);
            let mut r = rng();
            let steps = (1.0 / s.dt) as usize;
            let mut sum = 0.0;
            for k in 0..2 * steps {
                b.step(w, 0.0, &mut r);
                if k >= steps {
                    sum += b.actuator.torque_estimate();
                }
            }
            let estimate = sum / steps as f64;
            let model = f.torque(w, 0.0).0;
            writeln!(csv, "{j},{w},{model},{estimate}").unwrap();
            // At constant speed the motor current carries the friction alone.
            assert!(
                (estimate - model).abs() < 0.03 * model.abs() + 0.05,
                "joint {j} at {w} rad/s: {estimate} vs {model}"
            );
        }
        for k in -300..=300 {
            let w = k as f64 * 0.001;
            writeln!(csv, "{j},{w},{},", f.torque(w, 0.0).0).unwrap();
        }
    }
    save("friction", &csv);
}

#[test]
fn static_deflection_is_torque_over_stiffness() {
    let s = setup();
    let mut csv = String::from("joint,torque_nm,deflection_rad,expected_rad\n");
    for j in 0..6 {
        let k = s.params[j].stiffness_nm_rad;
        for share in [-0.8, -0.4, 0.0, 0.4, 0.8] {
            let torque = share * s.rated_nm[j];
            let mut b = bench(&s, j, 0.0);
            let mut r = rng();
            for _ in 0..(1.5 / s.dt) as usize {
                b.step(0.0, torque, &mut r);
            }
            // The drive holds its motor encoder angle; the link deflects through the gear.
            let deflection = b.q - b.actuator.motor().0;
            writeln!(csv, "{j},{torque},{deflection},{}", torque / k).unwrap();
            assert!(
                (deflection - torque / k).abs() < 0.01 * (torque / k).abs() + 2e-6,
                "joint {j} at {torque} N m: {deflection} rad"
            );
        }
    }
    save("stiffness", &csv);
}

/// Rise time 10 to 90 %, overshoot (%) and 2 % settling time of the link speed after a speed step.
fn step_response(s: &Setup, j: usize, csv: &mut String) -> (f64, f64, f64) {
    let step = 0.1;
    let mut b = bench(s, j, 0.0);
    let mut r = rng();
    let n = (0.4 / s.dt) as usize;
    let mut speed = Vec::with_capacity(n);
    for k in 0..n {
        b.step(step, 0.0, &mut r);
        speed.push(b.qd);
        if k % 4 == 0 {
            writeln!(csv, "{j},{},{}", (k + 1) as f64 * s.dt, b.qd).unwrap();
        }
    }
    let time = |i: usize| (i + 1) as f64 * s.dt;
    let first = |level: f64| speed.iter().position(|&v| v >= level * step).unwrap();
    let rise = time(first(0.9)) - time(first(0.1));
    let peak = speed.iter().cloned().fold(f64::MIN, f64::max);
    let last_out = speed
        .iter()
        .rposition(|&v| (v - step).abs() > 0.02 * step)
        .unwrap_or(0);
    (rise, 100.0 * (peak / step - 1.0), time(last_out))
}

/// Gain (dB) and phase (deg) from speed command to link speed at `hz`, about a 0.2 rad/s offset.
fn frequency_point(s: &Setup, j: usize, hz: f64) -> (f64, f64) {
    let (offset, amplitude) = (0.2, 0.02);
    let mut b = bench(s, j, 0.0);
    let mut r = rng();
    let settle = (0.3 / s.dt) as usize;
    for _ in 0..settle {
        b.step(offset, 0.0, &mut r);
    }
    let periods = (hz * 0.5).ceil().max(5.0);
    let n = (periods / hz / s.dt).round() as usize;
    let (mut c, mut si) = (0.0, 0.0);
    for k in 0..n {
        let phase = TAU * hz * k as f64 * s.dt;
        b.step(offset + amplitude * phase.sin(), 0.0, &mut r);
        // Link speed sampled at the end of the step, phase taken at its middle.
        let mid = phase + 0.5 * TAU * hz * s.dt;
        si += (b.qd - offset) * mid.sin();
        c += (b.qd - offset) * mid.cos();
    }
    let gain = 2.0 * c.hypot(si) / n as f64 / amplitude;
    (20.0 * gain.log10(), c.atan2(si).to_degrees())
}

#[test]
fn speed_steps_settle_and_bandwidth_is_above_15_hz() {
    let s = setup();
    let mut steps = String::from("joint,time_s,speed_rad_s\n");
    let mut bode = String::from("joint,frequency_hz,gain_db,phase_deg\n");
    let mut table = String::from("joint,rise_s,overshoot_pct,settling_s,bandwidth_hz\n");
    let mut results = Vec::new();
    for j in 0..6 {
        let (rise, overshoot, settling) = step_response(&s, j, &mut steps);
        let mut bandwidth = None;
        for k in 0..=24 {
            let hz = 10f64.powf(k as f64 / 10.0);
            let (gain, phase) = frequency_point(&s, j, hz);
            writeln!(bode, "{j},{hz},{gain},{phase}").unwrap();
            if bandwidth.is_none() && gain < -3.0 {
                bandwidth = Some(hz);
            }
        }
        let bandwidth = bandwidth.unwrap_or(f64::INFINITY);
        writeln!(table, "{j},{rise},{overshoot},{settling},{bandwidth}").unwrap();
        results.push((j, rise, overshoot, settling, bandwidth));
    }
    save("steps", &steps);
    save("bode", &bode);
    save("step_table", &table);
    println!("{table}");
    for (j, rise, overshoot, settling, bandwidth) in results {
        assert!(rise < 0.05, "joint {j}: rise {rise} s");
        // The position loop wins back the lag of the ramp, so the speed overshoots: a regression guard, not a requirement.
        assert!(overshoot < 70.0, "joint {j}: overshoot {overshoot} %");
        assert!(settling < 0.3, "joint {j}: settling {settling} s");
        assert!(bandwidth > 15.0, "joint {j}: bandwidth {bandwidth} Hz");
    }
}

#[test]
fn full_torque_runs_along_the_torque_speed_line() {
    let s = setup();
    let mut csv = String::from("joint,speed_rad_s,torque_nm,limit_nm\n");
    for j in 0..6 {
        let p = &s.params[j];
        let mut b = bench(&s, j, 0.0);
        let mut r = rng();
        let wmax = s.max_speed[j];
        let mut at_max = None;
        for k in 0..(1.0 / s.dt) as usize {
            b.step(1.5 * p.no_load_speed(), 0.0, &mut r);
            let (w, torque) = (b.actuator.motor().1, b.actuator.torque_estimate());
            if k % 2 == 0 {
                writeln!(csv, "{j},{w},{torque},{}", p.torque_speed_limit(w)).unwrap();
            }
            if at_max.is_none() && w >= wmax {
                at_max = Some((torque, p.torque_speed_limit(w)));
            }
        }
        let (torque, limit) = at_max.expect("reaches the maximum joint speed");
        // At the rated maximum speed the drive delivers what the voltage leaves, a fraction of its peak.
        assert!(
            (torque - limit).abs() < 0.03 * limit,
            "joint {j}: {torque} vs {limit} N m"
        );
        assert!(
            limit > 0.3 * p.peak_torque() && limit < 0.7 * p.peak_torque(),
            "joint {j}: {limit}"
        );
        assert!(b.actuator.motor().1 < p.no_load_speed());
    }
    save("torque_speed", &csv);
}

#[test]
fn gravity_load_is_held_with_the_expected_current() {
    let s = setup();
    let mut table = String::from(
        "joint,load_nm,current_a,expected_a,friction_band_a,peak_a,sag_rad,deflection_rad\n",
    );
    let mut trace = String::from("time_s,command_rad_s,estimate_nm,gear_nm\n");
    for j in 0..6 {
        let p = &s.params[j];
        let load = s.gravity[j];
        // The drive starts holding nothing; the load then comes on at once.
        let mut b = bench(&s, j, 0.0);
        b.load_nm = load;
        let mut r = rng();
        let mut sag: f64 = 0.0;
        for _ in 0..(2.0 / s.dt) as usize {
            b.step(0.0, 0.0, &mut r);
            sag = sag.max(b.q.abs());
        }
        let per_amp = p.torque_per_amp();
        let expected = load / per_amp;
        let band = (p.friction.breakaway_nm + (1.0 - p.friction.efficiency) * load.abs()) / per_amp;
        let current = b.actuator.current();
        let deflection = b.q - b.actuator.motor().0;
        writeln!(
            table,
            "{j},{load},{current},{expected},{band},{},{sag},{deflection}",
            p.peak_current_a
        )
        .unwrap();
        assert!(
            (current - expected).abs() <= band,
            "joint {j}: {current} A vs {expected} A"
        );
        assert!(
            b.actuator.motor().0.abs() < 1e-4,
            "joint {j}: motor at {} rad",
            b.actuator.motor().0
        );
        assert!(
            (deflection + load / p.stiffness_nm_rad).abs() < 1e-5,
            "joint {j}: {deflection}"
        );
        if j == 1 {
            // Slow moves under the load: the current-based torque estimate is off by the friction.
            for k in 0..(3.0 / s.dt) as usize {
                let t = k as f64 * s.dt;
                let command = 0.05 * (TAU * t / 1.5).sin().signum();
                b.step(command, 0.0, &mut r);
                if k % 8 == 0 {
                    let gear = b.actuator.gear_torque();
                    writeln!(
                        trace,
                        "{t},{command},{},{gear}",
                        b.actuator.torque_estimate()
                    )
                    .unwrap();
                }
            }
        }
    }
    save("gravity_hold", &table);
    save("estimate_trace", &trace);
}
