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
    /// A new velocity command takes effect this many whole physics steps into the period (uniform, inclusive).
    pub command_delay_steps: [u32; 2],
    /// Swap cell sensors (the insertion cell takes its own from the scenario).
    pub swap_encoder_noise_counts: f64,
    pub swap_ft_noise_n: f64,
    pub swap_ft_latency_periods: u32,
}

impl FidelityConfig {
    /// Physics steps before this period's command applies: none at ideal fidelity.
    pub fn draw_delay(&self, fidelity: Fidelity, rng: &mut SeededRng) -> usize {
        match fidelity {
            Fidelity::Ideal => 0,
            Fidelity::High => rng.integer(self.command_delay_steps) as usize,
        }
    }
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
