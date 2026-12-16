//! A joint's drive at either fidelity, and the fidelity switch with its command timing.

use super::{Actuator, ActuatorsConfig, Drive};
use crate::rng::SeededRng;
use proto::v1::Drive as DriveMsg;
use serde::Deserialize;

/// How much of the joint hardware is modelled.
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Fidelity {
    /// PI velocity loop on the true joint speed, torque straight to a rigid joint (the original model).
    Ideal,
    /// Motor, current loop, flexible gear with friction, encoder-based loops and command delay.
    #[default]
    High,
}

impl std::str::FromStr for Fidelity {
    type Err = String;
    fn from_str(s: &str) -> Result<Fidelity, String> {
        match s {
            "ideal" => Ok(Fidelity::Ideal),
            "high" => Ok(Fidelity::High),
            _ => Err(format!("fidelity must be ideal or high, not {s}")),
        }
    }
}

impl Fidelity {
    pub fn name(self) -> &'static str {
        match self {
            Fidelity::Ideal => "ideal",
            Fidelity::High => "high",
        }
    }
}

/// `[fidelity]` of `models/robot.toml`.
#[derive(Clone, Debug, Deserialize)]
pub struct FidelityConfig {
    #[serde(default)]
    pub mode: Fidelity,
    /// Largest physics step at high fidelity, s.
    pub physics_dt_s: f64,
    /// A new velocity command takes effect this long into its period, s, rounded to whole physics steps (uniform, inclusive).
    pub command_delay_s: [f64; 2],
    /// Swap cell sensors (the insertion cell takes its own from the scenario).
    pub swap_encoder_noise_counts: f64,
    pub swap_ft_noise_n: f64,
    pub swap_ft_latency_periods: u32,
}

impl FidelityConfig {
    /// Physics step at this fidelity: `base_s` (the model's or scenario's), capped at `physics_dt_s` at high fidelity.
    pub fn physics_dt(&self, fidelity: Fidelity, base_s: f64) -> f64 {
        match fidelity {
            Fidelity::Ideal => base_s,
            Fidelity::High => base_s.min(self.physics_dt_s),
        }
    }

    /// Physics steps of `dt` s before this period's command applies (under `steps`): none at ideal fidelity.
    pub fn draw_delay(
        &self,
        fidelity: Fidelity,
        dt: f64,
        steps: usize,
        rng: &mut SeededRng,
    ) -> usize {
        match fidelity {
            Fidelity::Ideal => 0,
            Fidelity::High => {
                let [lo, hi] = self.command_delay_s.map(|s| (s / dt).round() as u32);
                (rng.integer([lo, hi]) as usize).min(steps - 1)
            }
        }
    }
}

/// Physics steps in one control period of `period_s`; an error unless it is a whole multiple of `dt`.
pub fn steps_per_period(period_s: f64, dt: f64) -> Result<usize, String> {
    let ratio = period_s / dt;
    if dt <= 0.0 || ratio < 1.0 || (ratio - ratio.round()).abs() > 1e-9 {
        return Err(format!(
            "control period {period_s} s is not a whole multiple of the physics step {dt} s"
        ));
    }
    Ok(ratio.round() as usize)
}

/// One joint's drive.
pub enum JointDrive {
    Ideal(Drive),
    High(Box<Actuator>),
}

impl JointDrive {
    /// Drive of joint `j` at rest at `q`, holding `holding_nm`.
    pub fn new(
        fidelity: Fidelity,
        j: usize,
        drives: &crate::hardware::DrivesConfig,
        actuators: &ActuatorsConfig,
        q: f64,
        holding_nm: f64,
    ) -> JointDrive {
        match fidelity {
            Fidelity::Ideal => JointDrive::Ideal(Drive::new(
                drives.velocity_kp[j],
                drives.velocity_ki[j],
                drives.rated_torque_nm[j],
                holding_nm,
            )),
            Fidelity::High => JointDrive::High(Box::new(Actuator::new(
                actuators.joint(j, drives.rated_torque_nm[j]),
                q,
                holding_nm,
            ))),
        }
    }

    pub fn start_period(&mut self, enabled: bool) {
        match self {
            JointDrive::Ideal(d) => d.start_period(enabled),
            JointDrive::High(a) => a.start_period(enabled),
        }
    }

    /// Torque on the link for one physics step from the link state at its start, N m.
    pub fn torque(
        &mut self,
        command: f64,
        q: f64,
        qd: f64,
        dt: f64,
        fault_limit_nm: Option<f64>,
        rng: &mut SeededRng,
    ) -> f64 {
        match self {
            JointDrive::Ideal(d) => d.update(command, qd, dt, fault_limit_nm),
            JointDrive::High(a) => a.step(command, q, qd, dt, fault_limit_nm, rng),
        }
    }

    pub fn status(&self) -> DriveMsg {
        match self {
            JointDrive::Ideal(d) => d.status(),
            JointDrive::High(a) => a.status(),
        }
    }

    /// Damping the link's MuJoCo joint must carry when free, N m s/rad.
    pub fn link_damping(&self) -> f64 {
        match self {
            JointDrive::Ideal(_) => 0.0,
            JointDrive::High(a) => a.params().damping_nm_s_rad,
        }
    }

    /// The actuator, at high fidelity.
    pub fn actuator(&self) -> Option<&Actuator> {
        match self {
            JointDrive::Ideal(_) => None,
            JointDrive::High(a) => Some(a),
        }
    }
}
