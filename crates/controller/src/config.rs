//! Configuration read from `models/robot.toml`.

use serde::Deserialize;

/// The parts of `models/robot.toml` the robot software reads.
#[derive(Clone, Debug, Deserialize)]
pub struct Config {
    pub arm: ArmConfig,
    pub encoders: EncoderConfig,
    pub socket: SocketConfig,
    /// Written by the model export; absent until then.
    pub tool: Option<ToolConfig>,
    pub controller: ControllerConfig,
    pub faults: FaultConfig,
    pub drives: DrivesConfig,
}

impl Config {
    /// Parse the TOML text of `models/robot.toml`.
    pub fn from_toml(text: &str) -> Result<Self, toml::de::Error> {
        toml::from_str(text)
    }
}

/// UR10e standard DH parameters and joint speed limits.
#[derive(Clone, Debug, Deserialize)]
pub struct ArmConfig {
    pub dh_d: [f64; 6],
    pub dh_a: [f64; 6],
    pub dh_alpha: [f64; 6],
    pub max_joint_speed_rad_s: [f64; 6],
}

/// Absolute encoder resolution.
#[derive(Clone, Debug, Deserialize)]
pub struct EncoderConfig {
    pub counts_per_rev: i64,
}

/// Socket geometry, a property of the hardware.
#[derive(Clone, Debug, Deserialize)]
pub struct SocketConfig {
    pub seat_depth_m: f64,
}

/// Flange-to-plug-tip transform (flange frame) and the mass the wrist sensor carries.
#[derive(Clone, Debug, Deserialize)]
pub struct ToolConfig {
    pub flange_to_tip_m: [f64; 3],
    pub flange_to_tip_quat_wxyz: [f64; 4],
    pub payload_mass_kg: f64,
}

/// Motion and insertion parameters; units in the key names.
#[derive(Clone, Debug, Deserialize)]
pub struct ControllerConfig {
    pub standoff_m: f64,
    pub approach_speed_m_s: f64,
    pub track_speed_m_s: f64,
    pub max_angular_speed_rad_s: f64,
    pub gain_per_s: f64,
    pub damping: f64,
    pub joint_accel_rad_s2: f64,
    pub capture_m: f64,
    pub align_tolerance_m: f64,
    pub align_tolerance_deg: f64,
    pub align_settle_s: f64,
    pub insert_speed_m_s: f64,
    pub mate_speed_m_s: f64,
    pub entry_m: f64,
    pub mate_zone_m: f64,
    pub landing_per_s: f64,
    pub insert_timeout_s: f64,
    pub slowdown_from_n: f64,
    pub push_setpoint_n: f64,
    pub abort_force_n: f64,
    pub seat_tolerance_m: f64,
    pub give_way_m_s_per_n: f64,
    pub tare_s: f64,
    pub backout_speed_m_s: f64,
    pub release_force_n: f64,
    pub backout_max_m: f64,
    pub tracker_alpha: f64,
    pub tracker_beta: f64,
    pub end_hold_s: f64,
}

/// Fault detection thresholds; units in the key names.
#[derive(Clone, Debug, Deserialize)]
pub struct FaultConfig {
    pub frozen_hold_s: f64,
    pub moving_rad_s: f64,
    pub stuck_lag_rad: f64,
    pub stuck_leak_s: f64,
    pub ft_free_limit_n: f64,
    pub ft_plausible_n: f64,
    pub contact_clearance_m: f64,
    pub ft_hold_s: f64,
    pub ft_max_age_s: f64,
    pub tracker_max_age_s: f64,
    pub torque_hold_s: f64,
    pub blocked_hold_s: f64,
    pub loss_window: usize,
    pub loss_tolerated: usize,
}

/// The joint drives as the robot software knows them.
#[derive(Clone, Debug, Deserialize)]
pub struct DrivesConfig {
    pub rated_torque_nm: [f64; 6],
}

/// Placeholder tool for tests until the model export writes `[tool]`: a 10 cm plug along the flange z axis.
pub fn placeholder_tool() -> ToolConfig {
    ToolConfig {
        flange_to_tip_m: [0.0, 0.0, 0.1],
        flange_to_tip_quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        payload_mass_kg: 1.0,
    }
}

/// `models/robot.toml` as compiled in, with the placeholder tool if `[tool]` is still missing; for tests.
pub fn test_config() -> Config {
    let mut config =
        Config::from_toml(include_str!("../../../models/robot.toml")).expect("robot.toml parses");
    config.tool.get_or_insert_with(placeholder_tool);
    config
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn robot_toml_parses() {
        let config = test_config();
        assert_eq!(config.encoders.counts_per_rev, 1 << 20);
        assert_eq!(config.arm.dh_d[0], 0.1807);
        assert!(config.controller.abort_force_n < 136.0);
        assert!(config.controller.push_setpoint_n < config.controller.abort_force_n);
    }
}
