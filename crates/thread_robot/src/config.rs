//! Configuration read from `models/thread_robot.toml`.

use hal::thread::AXES;
use serde::Deserialize;

/// The parts of `models/thread_robot.toml` the robot software reads.
#[derive(Clone, Debug, Deserialize)]
pub struct Config {
    pub geometry: GeometryConfig,
    pub encoders: EncoderConfig,
    pub limits: LimitsConfig,
    pub controller: ControllerConfig,
    pub estimator: EstimatorConfig,
    pub faults: FaultConfig,
}

impl Config {
    pub fn from_toml(text: &str) -> Result<Self, toml::de::Error> {
        toml::from_str(text)
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct GeometryConfig {
    pub tip_home_um: [f64; 3],
}

#[derive(Clone, Debug, Deserialize)]
pub struct EncoderConfig {
    pub resolution_nm: [f64; 5],
}

#[derive(Clone, Debug, Deserialize)]
pub struct LimitsConfig {
    pub max_speed_m_s: [f64; 5],
    pub max_accel_m_s2: [f64; 5],
    pub travel_m: [[f64; 2]; 5],
}

#[derive(Clone, Debug, Deserialize)]
pub struct ControllerConfig {
    pub position_gain_per_s: [f64; 5],
    pub acquire_s: f64,
    pub standoff_um: f64,
    pub insert_speed_um_s: f64,
    pub retract_speed_um_s: f64,
    pub hold_s: f64,
    pub holder_open_um: f64,
    pub holder_closed_um: f64,
    pub verify_timeout_s: f64,
    pub move_speed_um_s: f64,
    pub settle_um: f64,
    pub gate_window_s: [f64; 2],
    pub gate_quantile: f64,
    pub gate_timeout_s: f64,
    pub min_clearance_um: f64,
    pub puncture_drop: f64,
    pub min_puncture_force_mn: f64,
    pub max_dimple_um: f64,
    pub force_lowpass_s: f64,
    pub stiffening_prior_per_mm: f64,
}

#[derive(Clone, Debug, Deserialize)]
pub struct EstimatorConfig {
    pub cardiac_hz: [f64; 2],
    pub respiratory_hz: [f64; 2],
    pub noise_um: f64,
    pub cardiac_walk_um2_s: f64,
    pub respiratory_walk_um2_s: f64,
    pub frequency_walk_rad2_s3: f64,
    pub offset_walk_um2_s: f64,
    pub lateral_forgetting_s: f64,
    pub arm_s: f64,
}

#[derive(Clone, Debug, Deserialize)]
pub struct FaultConfig {
    pub depth_timeout_s: f64,
    pub max_depth_age_s: f64,
    pub anomaly_um: f64,
    pub anomaly_sigma: f64,
    pub anomaly_count: u32,
    pub stuck_pull_mn: f64,
    pub extract_speed_um_s: f64,
    pub extract_force_mn: f64,
    pub encoder_jump_um: [f64; AXES],
    pub safe_lift_um: f64,
    pub end_hold_s: f64,
}

/// The configuration in `models/thread_robot.toml`, for tests.
pub fn test_config() -> Config {
    Config::from_toml(include_str!("../../../models/thread_robot.toml"))
        .expect("models/thread_robot.toml parses")
}
