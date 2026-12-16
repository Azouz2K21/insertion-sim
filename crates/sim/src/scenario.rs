//! Scenario files (TOML), as described in `docs/scenario-format.md`.

use serde::Deserialize;
use std::path::Path;

/// One scenario: timing, socket pose and motion, device settings, randomization, faults and pass criteria.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub seed: u64,
    pub duration_s: f64,
    pub physics_dt_s: f64,
    pub control_period_s: f64,
    #[serde(default)]
    pub start: Start,
    pub socket: Socket,
    pub devices: Devices,
    #[serde(default)]
    pub randomize: Randomize,
    #[serde(default)]
    pub faults: Vec<Fault>,
    /// Device model fidelity; robot.toml's `[fidelity] mode` when absent.
    #[serde(default)]
    pub fidelity: Option<crate::devices::Fidelity>,
    /// Pass criteria; read by the tools, not by the sim.
    #[serde(default)]
    pub criteria: toml::Table,
}

/// Start pose of the arm.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Start {
    /// Joint angles, rad; the model's `start` keyframe when absent.
    pub joint_positions_rad: Option<[f64; 6]>,
}

/// Nominal socket mouth pose in the robot base frame and its periodic motion.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Socket {
    pub position_m: [f64; 3],
    /// Roll, pitch, yaw about fixed x, y, z (R = Rz Ry Rx).
    pub rpy_deg: [f64; 3],
    #[serde(default)]
    pub motion: Vec<Motion>,
    /// A soft foreign object 24 mm before the seat.
    #[serde(default)]
    pub debris: bool,
}

/// One sine component of the socket carrier motion.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motion {
    pub axis: [f64; 3],
    pub amplitude_mm: f64,
    pub frequency_hz: f64,
    #[serde(default)]
    pub phase_deg: f64,
}

/// Device model settings.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Devices {
    pub encoder_noise_counts: f64,
    pub ft_noise_n: f64,
    pub ft_latency_periods: u32,
    pub tracker_noise_mm: f64,
    pub tracker_rate_hz: f64,
    pub tracker_latency_periods: u32,
}

/// Uniform ranges drawn once per run; an absent range keeps the nominal value.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Randomize {
    pub rail_friction: Option<[f64; 2]>,
    pub socket_offset_mm: Option<[f64; 2]>,
    pub socket_yaw_deg: Option<[f64; 2]>,
    pub motion_phase_deg: Option<[f64; 2]>,
}

/// Kinds of injected faults.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FaultKind {
    EncoderDropout,
    StuckJoint,
    FtBias,
    LatencySpike,
    TorqueLimit,
    MessageLoss,
}

impl FaultKind {
    /// Name used in the scenario, the telemetry and the controller status.
    pub fn name(self) -> &'static str {
        match self {
            FaultKind::EncoderDropout => "encoder_dropout",
            FaultKind::StuckJoint => "stuck_joint",
            FaultKind::FtBias => "ft_bias",
            FaultKind::LatencySpike => "latency_spike",
            FaultKind::TorqueLimit => "torque_limit",
            FaultKind::MessageLoss => "message_loss",
        }
    }
}

/// Sensors a latency spike delays.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SpikeSensor {
    Ft,
    Tracker,
    All,
}

/// Which side of the bus loses messages.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum LossDirection {
    Command,
    Sensor,
}

/// One injected fault.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fault {
    pub kind: FaultKind,
    pub start_s: f64,
    /// Until the end of the run when absent; message_loss counts messages instead.
    pub duration_s: Option<f64>,
    pub joint: Option<usize>,
    pub force_n: Option<[f64; 3]>,
    pub delay_ms: Option<f64>,
    pub sensor: Option<SpikeSensor>,
    pub limit_nm: Option<f64>,
    pub direction: Option<LossDirection>,
    pub count: Option<u32>,
}

impl Scenario {
    /// Parse and check a scenario.
    pub fn parse(text: &str) -> Result<Scenario, String> {
        let s: Scenario = toml::from_str(text).map_err(|e| e.to_string())?;
        s.check()?;
        Ok(s)
    }

    /// Read, parse and check a scenario file; also returns the file text.
    pub fn load(path: &Path) -> Result<(Scenario, String), String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok((Scenario::parse(&text)?, text))
    }

    /// Physics steps per control period.
    pub fn steps_per_period(&self) -> u32 {
        (self.control_period_s / self.physics_dt_s).round() as u32
    }

    fn check(&self) -> Result<(), String> {
        let ratio = self.control_period_s / self.physics_dt_s;
        if self.physics_dt_s <= 0.0 || ratio < 1.0 || (ratio - ratio.round()).abs() > 1e-9 {
            return Err("control_period_s must be a whole multiple of physics_dt_s".into());
        }
        if self.duration_s <= 0.0 || self.devices.tracker_rate_hz <= 0.0 {
            return Err("duration_s and tracker_rate_hz must be positive".into());
        }
        for f in &self.faults {
            let needs = |ok: bool, what: &str| {
                if ok {
                    Ok(())
                } else {
                    Err(format!("{} fault needs {what}", f.kind.name()))
                }
            };
            match f.kind {
                FaultKind::EncoderDropout | FaultKind::StuckJoint => {
                    needs(f.joint.is_some_and(|j| j < 6), "joint 0..5")?
                }
                FaultKind::TorqueLimit => needs(
                    f.joint.is_some_and(|j| j < 6) && f.limit_nm.is_some(),
                    "joint 0..5 and limit_nm",
                )?,
                FaultKind::FtBias => needs(f.force_n.is_some(), "force_n")?,
                FaultKind::LatencySpike => needs(
                    f.delay_ms.is_some() && f.sensor.is_some(),
                    "delay_ms and sensor",
                )?,
                FaultKind::MessageLoss => needs(f.direction.is_some(), "direction")?,
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOMINAL: &str = include_str!("../../../scenarios/nominal.toml");

    #[test]
    fn nominal_parses() {
        let s = Scenario::parse(NOMINAL).unwrap();
        assert_eq!(s.name, "nominal");
        assert_eq!(s.steps_per_period(), 4);
        assert_eq!(s.socket.motion.len(), 2);
        assert!(s.start.joint_positions_rad.is_none());
        assert!(s.faults.is_empty());
        assert!(s.criteria.contains_key("max_push_n"));
    }

    #[test]
    fn faults_parse_with_their_fields() {
        let text = format!(
            "{NOMINAL}\n[[faults]]\nkind = \"latency_spike\"\nstart_s = 4.0\nduration_s = 0.5\ndelay_ms = 60\nsensor = \"all\"\n\
             [[faults]]\nkind = \"message_loss\"\nstart_s = 1.0\ndirection = \"command\"\ncount = 3\n"
        );
        let s = Scenario::parse(&text).unwrap();
        assert_eq!(s.faults[0].kind, FaultKind::LatencySpike);
        assert_eq!(s.faults[0].sensor, Some(SpikeSensor::All));
        assert_eq!(s.faults[1].direction, Some(LossDirection::Command));
        assert_eq!(s.faults[1].duration_s, None);
    }

    #[test]
    fn empty_fault_list_loads() {
        let text = NOMINAL.replace("seed = 1", "seed = 1\nfaults = []");
        assert!(Scenario::parse(&text).unwrap().faults.is_empty());
    }

    #[test]
    fn missing_fault_field_is_an_error() {
        let text = format!("{NOMINAL}\n[[faults]]\nkind = \"stuck_joint\"\nstart_s = 1.0\n");
        assert!(Scenario::parse(&text).unwrap_err().contains("joint"));
    }

    #[test]
    fn unknown_key_is_an_error() {
        let text = NOMINAL.replace("seed = 1", "seed = 1\nsed = 2");
        assert!(Scenario::parse(&text).is_err());
    }

    #[test]
    fn period_must_be_a_multiple_of_the_step() {
        let text = NOMINAL.replace("control_period_s = 0.002", "control_period_s = 0.0021");
        assert!(Scenario::parse(&text).is_err());
    }
}
