//! Joint actuator: motor with current loop and voltage limit, harmonic drive as a two-mass spring with friction, and the drive's cascaded loops.
//!
//! Angles and torques are referred to the joint output unless named motor. The motor side is integrated here in
//! sub-steps; the link side is the MuJoCo joint, which receives the gear torque and carries the gear damping itself.

use crate::rng::SeededRng;
use proto::v1::Drive as DriveMsg;
use serde::Deserialize;
use std::f64::consts::TAU;

/// Longest sub-step of the motor-side integration, s.
const MAX_SUBSTEP_S: f64 = 62.5e-6;

/// Joint friction: Coulomb, Stribeck and viscous, plus a load-dependent part from the gear efficiency.
#[derive(Clone, Copy, Debug)]
pub struct Friction {
    pub coulomb_nm: f64,
    /// Breakaway torque at rest (Coulomb plus the Stribeck peak), N m.
    pub breakaway_nm: f64,
    pub stribeck_rad_s: f64,
    pub viscous_nm_s_rad: f64,
    /// Speed over which friction builds up from zero (tanh), rad/s.
    pub smoothing_rad_s: f64,
    /// Gear efficiency: (1 - efficiency) times the transmitted torque is added to the Coulomb level.
    pub efficiency: f64,
}

impl Friction {
    /// Friction torque (N m) at output speed `w` with the gear carrying `load` N m, and its slope with speed.
    pub fn torque(&self, w: f64, load: f64) -> (f64, f64) {
        let level = self.coulomb_nm + (1.0 - self.efficiency) * load.abs();
        let x = w / self.stribeck_rad_s;
        let bump = (self.breakaway_nm - self.coulomb_nm) * (-x * x).exp();
        let s = (w / self.smoothing_rad_s).tanh();
        let f = (level + bump) * s + self.viscous_nm_s_rad * w;
        let slope = (level + bump) * (1.0 - s * s) / self.smoothing_rad_s
            - bump * 2.0 * x / self.stribeck_rad_s * s
            + self.viscous_nm_s_rad;
        (f, slope)
    }
}

/// The drive's cascaded loops: position (P) on the motor encoder, velocity (PI) on the estimated speed, current reference out.
#[derive(Clone, Copy, Debug)]
pub struct Loops {
    pub rate_hz: f64,
    pub position_gain_per_s: f64,
    /// Velocity loop gains, output torque per output speed error: N m per rad/s and N m per rad.
    pub velocity_kp: f64,
    pub velocity_ki: f64,
    /// Largest position error kept; the reference is dragged along beyond it (anti-windup), rad.
    pub following_limit_rad: f64,
    /// First-order filter on the encoder difference speed, Hz.
    pub speed_filter_hz: f64,
    /// Share of the nominal friction added as feedforward from the commanded speed.
    pub friction_feedforward: f64,
    /// Commanded speed over which the feedforward's Coulomb part changes sign (tanh), rad/s.
    pub feedforward_smoothing_rad_s: f64,
}

/// Everything about one joint actuator.
#[derive(Clone, Copy, Debug)]
pub struct ActuatorParams {
    pub ratio: f64,
    /// Rotor and wave generator inertia, motor side, kg m^2.
    pub rotor_inertia_kg_m2: f64,
    /// Torque constant, N m/A (equal to the back-EMF constant in V s/rad).
    pub torque_constant_nm_a: f64,
    pub resistance_ohm: f64,
    pub bus_voltage_v: f64,
    pub peak_current_a: f64,
    /// Time constant of the closed current loop, s.
    pub current_time_constant_s: f64,
    pub stiffness_nm_rad: f64,
    pub damping_nm_s_rad: f64,
    pub friction: Friction,
    pub loops: Loops,
    pub motor_counts_per_rev: f64,
    pub motor_noise_counts: f64,
}

impl ActuatorParams {
    /// Rotor inertia seen at the output, kg m^2.
    pub fn reflected_inertia(&self) -> f64 {
        self.rotor_inertia_kg_m2 * self.ratio * self.ratio
    }

    /// Output torque per motor ampere, N m/A.
    pub fn torque_per_amp(&self) -> f64 {
        self.ratio * self.torque_constant_nm_a
    }

    /// Output torque at the current limit, N m.
    pub fn peak_torque(&self) -> f64 {
        self.peak_current_a * self.torque_per_amp()
    }

    /// Output speed at which the back-EMF uses the whole bus voltage, rad/s.
    pub fn no_load_speed(&self) -> f64 {
        self.bus_voltage_v / self.torque_per_amp()
    }

    /// Current window (A) the voltage allows at output speed `w`, within the current limit `limit_a`.
    pub fn current_window(&self, w: f64, limit_a: f64) -> (f64, f64) {
        let emf = self.torque_per_amp() * w;
        let r = self.resistance_ohm;
        let hi = ((self.bus_voltage_v - emf) / r).min(limit_a);
        let lo = ((-self.bus_voltage_v - emf) / r).max(-limit_a);
        (lo.min(hi), hi.max(lo))
    }

    /// Largest output torque the motor gives at output speed `w` in its direction of motion, N m.
    pub fn torque_speed_limit(&self, w: f64) -> f64 {
        let (_, hi) = self.current_window(w.abs(), self.peak_current_a);
        hi.max(0.0) * self.torque_per_amp()
    }
}

/// Per-joint actuator parameters of `models/robot.toml` (`[actuators]`), base to wrist.
#[derive(Clone, Debug, Deserialize)]
pub struct ActuatorsConfig {
    pub gear_ratio: [f64; 6],
    pub rotor_inertia_kg_m2: [f64; 6],
    pub torque_constant_nm_a: [f64; 6],
    pub resistance_ohm: [f64; 6],
    pub bus_voltage_v: f64,
    pub current_time_constant_s: f64,
    pub stiffness_nm_rad: [f64; 6],
    pub gear_damping_nm_s_rad: [f64; 6],
    pub coulomb_nm: [f64; 6],
    pub breakaway_nm: [f64; 6],
    pub stribeck_speed_rad_s: f64,
    pub viscous_nm_s_rad: [f64; 6],
    pub friction_smoothing_rad_s: f64,
    pub efficiency: f64,
    pub control_rate_hz: f64,
    pub position_gain_per_s: [f64; 6],
    pub velocity_kp: [f64; 6],
    pub velocity_ki: [f64; 6],
    pub following_limit_rad: f64,
    pub speed_filter_hz: f64,
    pub friction_feedforward: f64,
    pub feedforward_smoothing_rad_s: f64,
    pub motor_counts_per_rev: u64,
    pub motor_encoder_noise_counts: f64,
}

impl ActuatorsConfig {
    /// Parameters of joint `j`; the current limit gives the rated joint torque through the gear.
    pub fn joint(&self, j: usize, rated_torque_nm: f64) -> ActuatorParams {
        let per_amp = self.gear_ratio[j] * self.torque_constant_nm_a[j];
        ActuatorParams {
            ratio: self.gear_ratio[j],
            rotor_inertia_kg_m2: self.rotor_inertia_kg_m2[j],
            torque_constant_nm_a: self.torque_constant_nm_a[j],
            resistance_ohm: self.resistance_ohm[j],
            bus_voltage_v: self.bus_voltage_v,
            peak_current_a: rated_torque_nm / per_amp,
            current_time_constant_s: self.current_time_constant_s,
            stiffness_nm_rad: self.stiffness_nm_rad[j],
            damping_nm_s_rad: self.gear_damping_nm_s_rad[j],
            friction: Friction {
                coulomb_nm: self.coulomb_nm[j],
                breakaway_nm: self.breakaway_nm[j],
                stribeck_rad_s: self.stribeck_speed_rad_s,
                viscous_nm_s_rad: self.viscous_nm_s_rad[j],
                smoothing_rad_s: self.friction_smoothing_rad_s,
                efficiency: self.efficiency,
            },
            loops: Loops {
                rate_hz: self.control_rate_hz,
                position_gain_per_s: self.position_gain_per_s[j],
                velocity_kp: self.velocity_kp[j],
                velocity_ki: self.velocity_ki[j],
                following_limit_rad: self.following_limit_rad,
                speed_filter_hz: self.speed_filter_hz,
                friction_feedforward: self.friction_feedforward,
                feedforward_smoothing_rad_s: self.feedforward_smoothing_rad_s,
            },
            motor_counts_per_rev: self.motor_counts_per_rev as f64,
            motor_noise_counts: self.motor_encoder_noise_counts,
        }
    }
}

/// One joint actuator and its drive.
pub struct Actuator {
    p: ActuatorParams,
    reflected: f64,
    per_amp: f64,
    control_s: f64,
    speed_alpha: f64,
    // Plant: motor angle and speed (output side), motor current.
    theta: f64,
    omega: f64,
    current: f64,
    // Drive.
    enabled: bool,
    counts: i64,
    speed: f64,
    q_ref: f64,
    integral: f64,
    current_ref: f64,
    elapsed_s: f64,
    limited: bool,
    saturated: bool,
    // Outputs of the last physics step.
    gear_nm: f64,
}

impl Actuator {
    /// Actuator at rest with its link at `q`, the gear already wound up to hold `holding_nm`.
    pub fn new(p: ActuatorParams, q: f64, holding_nm: f64) -> Actuator {
        let per_amp = p.torque_per_amp();
        let hold = holding_nm.clamp(-p.peak_torque(), p.peak_torque());
        let theta = q + hold / p.stiffness_nm_rad;
        let counts = (theta * p.ratio / TAU * p.motor_counts_per_rev).round() as i64;
        let control_s = 1.0 / p.loops.rate_hz;
        let mut a = Actuator {
            reflected: p.reflected_inertia(),
            per_amp,
            control_s,
            speed_alpha: 1.0 - (-TAU * p.loops.speed_filter_hz * control_s).exp(),
            theta,
            omega: 0.0,
            current: hold / per_amp,
            enabled: true,
            counts,
            speed: 0.0,
            q_ref: 0.0,
            integral: hold,
            current_ref: hold / per_amp,
            elapsed_s: control_s,
            limited: false,
            saturated: false,
            gear_nm: hold,
            p,
        };
        a.q_ref = a.encoder_angle(counts);
        a
    }

    /// The parameters.
    pub fn params(&self) -> &ActuatorParams {
        &self.p
    }

    fn encoder_angle(&self, counts: i64) -> f64 {
        counts as f64 * TAU / (self.p.motor_counts_per_rev * self.p.ratio)
    }

    /// Start a control period: enable state from the command (off: current off, motor brake on), flag cleared.
    pub fn start_period(&mut self, enabled: bool) {
        self.enabled = enabled;
        self.limited = false;
    }

    fn torque_limit(&self, fault_limit_nm: Option<f64>) -> f64 {
        let peak = self.p.peak_torque();
        fault_limit_nm.map_or(peak, |l| l.min(peak))
    }

    /// One update of the drive's loops: encoder, speed estimate, position and velocity loops, current reference.
    fn control(&mut self, command: f64, limit_nm: f64, rng: &mut SeededRng) {
        let t = self.control_s;
        let cpr = self.p.motor_counts_per_rev;
        let noise = self.p.motor_noise_counts * rng.gaussian();
        let counts = (self.theta * self.p.ratio / TAU * cpr + noise).round() as i64;
        let angle = self.encoder_angle(counts);
        let raw = self.encoder_angle(counts - self.counts) / t;
        self.counts = counts;
        self.speed += (raw - self.speed) * self.speed_alpha;
        if !self.enabled {
            self.q_ref = angle;
            self.integral = 0.0;
            self.current_ref = 0.0;
            return;
        }
        let l = &self.p.loops;
        // Anti-windup: the position reference holds while the torque is saturated and is kept within the following limit.
        if !self.saturated {
            self.q_ref += command * t;
        }
        let e = (self.q_ref - angle).clamp(-l.following_limit_rad, l.following_limit_rad);
        self.q_ref = angle + e;
        let v_ref = command + l.position_gain_per_s * e;
        let ev = v_ref - self.speed;
        // Friction feedforward from the commanded speed, its load part from the integral (the held load).
        let f = &self.p.friction;
        let level = f.coulomb_nm + (1.0 - f.efficiency) * self.integral.abs();
        let ff = l.friction_feedforward
            * (level * (command / l.feedforward_smoothing_rad_s).tanh()
                + f.viscous_nm_s_rad * command);
        let (lo, hi) = self.p.current_window(self.speed, limit_nm / self.per_amp);
        let (lo, hi) = (lo * self.per_amp, hi * self.per_amp);
        let integral = self.integral + l.velocity_ki * ev * t;
        let wanted = l.velocity_kp * ev + integral + ff;
        let torque = wanted.clamp(lo, hi);
        // Conditional integration: the integral grows only while it does not push further into saturation.
        if torque == wanted || (wanted > hi && ev < 0.0) || (wanted < lo && ev > 0.0) {
            self.integral = integral.clamp(-limit_nm - ff, limit_nm - ff);
        }
        self.saturated = torque != wanted;
        self.limited |= self.saturated;
        self.current_ref = torque / self.per_amp;
    }

    /// Advance one physics step of `dt` s with the link at `q`, `qd` (its start); returns the torque to apply to the link.
    ///
    /// The link's own MuJoCo damping must be `damping_nm_s_rad`: the gear damper's link-speed part is integrated there, implicitly.
    pub fn step(
        &mut self,
        command: f64,
        q: f64,
        qd: f64,
        dt: f64,
        fault_limit_nm: Option<f64>,
        rng: &mut SeededRng,
    ) -> f64 {
        let n = (dt / MAX_SUBSTEP_S).ceil().max(1.0);
        let h = dt / n;
        let limit_nm = self.torque_limit(fault_limit_nm);
        let limit_a = limit_nm / self.per_amp;
        let (k, d, b) = (
            self.p.stiffness_nm_rad,
            self.p.damping_nm_s_rad,
            self.reflected,
        );
        let lag = 1.0 - (-h / self.p.current_time_constant_s).exp();
        let mut link = 0.0;
        let mut gear = 0.0;
        for s in 0..n as usize {
            if self.elapsed_s >= self.control_s - 1e-9 {
                self.elapsed_s -= self.control_s;
                self.control(command, limit_nm, rng);
            }
            self.elapsed_s += h;
            let ql = q + qd * s as f64 * h;
            let target = if self.enabled { self.current_ref } else { 0.0 };
            self.current += (target - self.current) * lag;
            let (lo, hi) = self.p.current_window(self.omega, limit_a);
            self.limited |= self.enabled && (target > hi || target < lo);
            self.current = self.current.clamp(lo, hi);
            let spring = k * (self.theta - ql);
            if self.enabled {
                let motor = self.per_amp * self.current;
                let load = spring + d * (self.omega - qd);
                let (f, slope) = self.p.friction.torque(self.omega, load);
                let inertia = b / h;
                let num = inertia * self.omega + motor - spring + d * qd - f + slope * self.omega;
                self.omega = num / (inertia + d + slope);
                self.theta += h * self.omega;
            } else {
                self.omega = 0.0;
            }
            link += spring + d * self.omega;
            gear += spring + d * (self.omega - qd);
        }
        self.gear_nm = gear / n;
        link / n
    }

    /// Joint torque estimated from the motor current, N m: friction makes it differ from the gear torque.
    pub fn torque_estimate(&self) -> f64 {
        self.per_amp * self.current
    }

    /// Mean torque the gear passed to the link in the last step, N m.
    pub fn gear_torque(&self) -> f64 {
        self.gear_nm
    }

    /// Motor current, A.
    pub fn current(&self) -> f64 {
        self.current
    }

    /// Motor angle and speed referred to the output, rad and rad/s.
    pub fn motor(&self) -> (f64, f64) {
        (self.theta, self.omega)
    }

    /// The drive's speed estimate from encoder differences, rad/s at the output.
    pub fn speed_estimate(&self) -> f64 {
        self.speed
    }

    /// Status of the period so far, with the torque estimated from the current.
    pub fn status(&self) -> DriveMsg {
        DriveMsg {
            enabled: self.enabled,
            torque_limited: self.limited,
            torque_nm: if self.enabled {
                self.torque_estimate()
            } else {
                0.0
            },
        }
    }
}

/// A rigid link on one actuator, stepped like the MuJoCo joint (gear damping implicit): the actuator checks' bench.
pub struct Bench {
    pub actuator: Actuator,
    /// Link inertia, kg m^2.
    pub inertia: f64,
    /// Constant load torque on the link (gravity), N m.
    pub load_nm: f64,
    pub q: f64,
    pub qd: f64,
    pub dt: f64,
    pub locked: bool,
}

impl Bench {
    /// Link at rest at 0 under `load_nm`, the actuator holding it.
    pub fn new(p: ActuatorParams, inertia: f64, load_nm: f64) -> Bench {
        Bench {
            actuator: Actuator::new(p, 0.0, load_nm),
            inertia,
            load_nm,
            q: 0.0,
            qd: 0.0,
            dt: 0.0005,
            locked: false,
        }
    }

    /// One physics step with this velocity command and extra torque on the link; returns the gear torque.
    pub fn step(&mut self, command: f64, extra_nm: f64, rng: &mut SeededRng) -> f64 {
        let tau = self
            .actuator
            .step(command, self.q, self.qd, self.dt, None, rng);
        if self.locked {
            self.qd = 0.0;
        } else {
            let d = self.actuator.params().damping_nm_s_rad;
            let a = self.inertia / self.dt;
            self.qd = (a * self.qd + tau - self.load_nm + extra_nm) / (a + d);
            self.q += self.dt * self.qd;
        }
        self.actuator.gear_torque()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Stream;

    fn config() -> ActuatorsConfig {
        let text =
            std::fs::read_to_string(crate::hardware::default_models().join("robot.toml")).unwrap();
        let t: toml::Table = text.parse().unwrap();
        t["actuators"].clone().try_into().unwrap()
    }

    const RATED: [f64; 6] = [330.0, 330.0, 150.0, 56.0, 56.0, 56.0];

    #[test]
    fn probe_holding_ring() {
        let c = config();
        let mut rng = SeededRng::new(1, Stream::MotorEncoders);
        for (j, inertia, load) in [
            (1, 16.0, 90.0),
            (0, 6.4, 0.0),
            (2, 4.46, 69.0),
            (3, 0.29, 9.0),
            (4, 0.8, 0.0),
            (5, 0.0128, 0.0),
            (5, 0.0017, 0.0),
        ] {
            let mut b = Bench::new(c.joint(j, RATED[j]), inertia, load);
            let mut lo = f64::MAX;
            let mut hi = f64::MIN;
            for k in 0..8000 {
                let kick = if k == 100 { 2000.0 * inertia } else { 0.0 };
                b.step(0.0, kick, &mut rng);
                if k > 6000 {
                    lo = lo.min(b.q);
                    hi = hi.max(b.q);
                }
            }
            let mut peaks = vec![];
            let mut b = Bench::new(c.joint(j, RATED[j]), inertia, load);
            let mut prev = 0.0;
            for k in 0..2000 {
                let kick = if k == 10 { 2000.0 * inertia } else { 0.0 };
                b.step(0.0, kick, &mut rng);
                if k % 20 == 0 {
                    peaks.push(format!("{:.2e}", b.q - prev));
                    prev = b.q;
                }
            }
            println!(
                "joint {j} I {inertia}: p2p after 3 s {:.3e} rad; {}",
                hi - lo,
                peaks[..40].join(" ")
            );
        }
    }
}
