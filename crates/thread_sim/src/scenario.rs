//! Thread-insertion scenario files (TOML): timing, patch, motion, tissue, devices, faults and pass criteria.

use serde::Deserialize;
use std::path::Path;

/// A value fixed in the scenario or drawn uniformly per seed from a range.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum Draw {
    Value(f64),
    Range([f64; 2]),
}

impl Draw {
    /// The middle of the range (or the value).
    pub fn mid(self) -> f64 {
        match self {
            Draw::Value(v) => v,
            Draw::Range([lo, hi]) => 0.5 * (lo + hi),
        }
    }
}

/// One scenario.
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
    /// Threads to place in the patch.
    pub threads: u32,
    /// Robot settings, read by the tools and passed to the robot; the sim ignores them.
    #[serde(default)]
    pub robot: toml::Table,
    pub patch: Patch,
    pub motion: Motion,
    pub tissue: Tissue,
    pub devices: Devices,
    #[serde(default)]
    pub faults: Vec<Fault>,
    /// Pass criteria; read by the tools, not by the sim.
    #[serde(default)]
    pub criteria: toml::Table,
}

/// The tissue patch: candidate targets on a jittered grid and surface vessels.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Patch {
    pub size_um: [f64; 2],
    pub grid: [u32; 2],
    pub pitch_um: f64,
    pub jitter_um: f64,
    pub depth_um: Draw,
    pub vessels: u32,
    pub vessel_radius_um: Draw,
}

/// Surface motion: cardiac and respiratory components, or a recorded trace.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motion {
    pub heart_rate_bpm: Draw,
    pub cardiac_pp_um: Draw,
    pub cardiac_harmonics: Vec<f64>,
    pub cardiac_phases_deg: Vec<f64>,
    pub rr_variability: f64,
    pub cardiac_amplitude_variability: f64,
    pub respiratory_rate_bpm: Draw,
    pub respiratory_pp_um: Draw,
    pub respiratory_harmonics: Vec<f64>,
    pub respiratory_phases_deg: Vec<f64>,
    pub breath_variability: f64,
    /// Lateral displacement per normal displacement, drawn per axis and component.
    pub lateral_gain: Draw,
    /// CSV with columns t_s, z_um and optionally x_um, y_um; replaces the cardiac and respiratory model.
    #[serde(default)]
    pub trace: Option<String>,
}

/// Needle-tissue interaction parameters.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tissue {
    pub stiffness_n_m: Draw,
    pub stiffening_per_mm: Draw,
    pub relaxation_s: Draw,
    pub puncture_force_mn: Draw,
    pub cutting_force_mn: Draw,
    pub friction_mn_per_mm: Draw,
    pub viscous_mn_s_per_mm2: Draw,
    pub dimple_extent_um: Draw,
}

/// Sensor settings.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Devices {
    pub oct_rate_hz: f64,
    pub oct_latency_ms: f64,
    pub oct_noise_um: f64,
    pub oct_offset_um: f64,
    pub oct_range_um: f64,
    pub force_noise_mn: f64,
    pub force_latency_periods: u32,
    pub camera_rate_hz: f64,
    pub camera_latency_ms: f64,
    pub camera_noise_px: f64,
    pub camera_um_per_px: f64,
    pub camera_calibration_um: Draw,
    pub vessel_map_noise_px: f64,
    pub encoder_noise_counts: f64,
}

/// Kinds of injected faults.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FaultKind {
    DepthDropout,
    LatencySpike,
    Arrhythmia,
    MotionSurge,
    NeedleStuck,
    ThreadNotReleased,
    EncoderGlitch,
    VesselTooClose,
}

impl FaultKind {
    /// Name used in the scenario and the telemetry.
    pub fn name(self) -> &'static str {
        match self {
            FaultKind::DepthDropout => "depth_dropout",
            FaultKind::LatencySpike => "latency_spike",
            FaultKind::Arrhythmia => "arrhythmia",
            FaultKind::MotionSurge => "motion_surge",
            FaultKind::NeedleStuck => "needle_stuck",
            FaultKind::ThreadNotReleased => "thread_not_released",
            FaultKind::EncoderGlitch => "encoder_glitch",
            FaultKind::VesselTooClose => "vessel_too_close",
        }
    }
}

/// Physics events a fault can start on.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Trigger {
    Contact,
    Puncture,
    Release,
}

/// One injected fault, started at a time or on the n-th contact, puncture or release.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fault {
    pub kind: FaultKind,
    pub at_s: Option<f64>,
    pub on: Option<Trigger>,
    /// 1-based insertion attempt for `on`.
    pub attempt: Option<u32>,
    #[serde(default)]
    pub delay_s: f64,
    /// Until the end of the run when absent.
    pub duration_s: Option<f64>,
    pub delay_ms: Option<f64>,
    pub axis: Option<usize>,
    pub counts: Option<i64>,
    pub amplitude_um: Option<f64>,
    pub break_force_mn: Option<f64>,
    pub offset_um: Option<f64>,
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
        let m = &self.motion;
        if m.cardiac_harmonics.len() != m.cardiac_phases_deg.len()
            || m.respiratory_harmonics.len() != m.respiratory_phases_deg.len()
        {
            return Err("each harmonic needs a phase".into());
        }
        let d = &self.devices;
        if d.oct_rate_hz <= 0.0 || d.camera_rate_hz <= 0.0 || self.duration_s <= 0.0 {
            return Err("rates and duration_s must be positive".into());
        }
        for f in &self.faults {
            let needs = |ok: bool, what: &str| {
                if ok {
                    Ok(())
                } else {
                    Err(format!("{} fault needs {what}", f.kind.name()))
                }
            };
            needs(f.at_s.is_some() != f.on.is_some(), "either at_s or on")?;
            needs(f.on.is_none() || f.attempt.is_some(), "attempt with on")?;
            match f.kind {
                FaultKind::LatencySpike => needs(f.delay_ms.is_some(), "delay_ms")?,
                FaultKind::EncoderGlitch => needs(
                    f.axis.is_some_and(|a| a < 5) && f.counts.is_some(),
                    "axis and counts",
                )?,
                FaultKind::Arrhythmia | FaultKind::MotionSurge => {
                    needs(f.amplitude_um.is_some(), "amplitude_um")?
                }
                FaultKind::NeedleStuck => needs(f.break_force_mn.is_some(), "break_force_mn")?,
                FaultKind::VesselTooClose => needs(f.offset_um.is_some(), "offset_um")?,
                FaultKind::DepthDropout | FaultKind::ThreadNotReleased => {}
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOMINAL: &str = include_str!("../../../scenarios/thread/nominal.toml");

    #[test]
    fn nominal_parses() {
        let s = Scenario::parse(NOMINAL).unwrap();
        assert_eq!(s.steps_per_period(), 4);
        assert!(s.faults.is_empty());
        assert!(matches!(s.motion.heart_rate_bpm, Draw::Range(_)));
        assert!(s.criteria.contains_key("max_depth_error_um"));
    }

    #[test]
    fn triggered_fault_needs_its_attempt() {
        let bad = format!("{NOMINAL}\n[[faults]]\nkind = \"depth_dropout\"\non = \"puncture\"\n");
        assert!(Scenario::parse(&bad).unwrap_err().contains("attempt"));
        let good = format!("{NOMINAL}\n[[faults]]\nkind = \"depth_dropout\"\non = \"puncture\"\nattempt = 2\nduration_s = 0.5\n");
        assert_eq!(
            Scenario::parse(&good).unwrap().faults[0].on,
            Some(Trigger::Puncture)
        );
    }

    #[test]
    fn unknown_key_is_an_error() {
        assert!(Scenario::parse(&NOMINAL.replace("seed = 1", "seed = 1\nsed = 2")).is_err());
    }
}
