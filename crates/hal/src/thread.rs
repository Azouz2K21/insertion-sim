//! The thread-insertion cell: five stage axes, an OCT-like depth sensor, a needle load cell and a surgical camera.
//!
//! Same cyclic bus model as the insertion cell: commands are latched and sent at the next `cycle`,
//! reads return the inputs of the last completed cycle.

use std::future::Future;
use std::time::Duration;

pub use crate::{CycleInfo, HalError};

/// Stage axes: X, Y, Z (coarse), W (insertion, along the needle), P (thread holder).
pub const AXES: usize = 5;
/// Axis indices.
pub const X: usize = 0;
pub const Y: usize = 1;
pub const Z: usize = 2;
pub const W: usize = 3;
pub const P: usize = 4;

/// Hardware time; the robot software never reads the OS clock.
pub trait Clock {
    fn now(&self) -> Duration;
}

/// Linear encoders, one per axis.
pub trait StageEncoders {
    fn encoders(&self) -> [EncoderReading; AXES];
}

/// Stage drives running a velocity loop.
pub trait StageDrives {
    /// Latch the command sent at the next cycle.
    fn command(&mut self, cmd: &StageCommand);
    fn drive_status(&self) -> [DriveStatus; AXES];
}

/// OCT-like depth sensor looking along the needle.
pub trait DepthSensor {
    fn depth(&self) -> DepthReading;
}

/// Axial load cell in the needle holder.
pub trait NeedleForce {
    fn needle_force(&self) -> ForceReading;
}

/// Surgical camera: tissue tracking, the surface map and placed-thread checks.
pub trait Camera {
    fn camera(&self) -> CameraReading;
    /// The latest surface map received, with its version.
    fn surface_map(&self) -> Option<(u32, SurfaceMap)>;
}

/// Diagnostics output to the logger; the hardware never acts on it.
pub trait Diagnostics {
    fn publish_status(&mut self, status: &ThreadStatus);
}

/// The bus itself: one exchange of process data per control period.
pub trait Bus {
    fn cycle(&mut self) -> impl Future<Output = Result<CycleInfo, HalError>> + Send;
}

/// Everything the thread-insertion controller needs, as one bound.
pub trait ThreadHal:
    Bus + Clock + StageEncoders + StageDrives + DepthSensor + NeedleForce + Camera + Diagnostics
{
}

impl<T> ThreadHal for T where
    T: Bus + Clock + StageEncoders + StageDrives + DepthSensor + NeedleForce + Camera + Diagnostics
{
}

/// Velocity command for all stage axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StageCommand {
    /// m/s, one per axis.
    pub velocity: [f64; AXES],
    /// false: drives off and brakes on.
    pub enabled: bool,
}

/// One encoder sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EncoderReading {
    pub counts: i64,
    pub valid: bool,
}

/// One drive status sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveStatus {
    pub enabled: bool,
    pub force_limited: bool,
    pub force_n: f64,
}

/// One depth sample: tip height above the surface the sensor sees, um.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DepthReading {
    pub valid: bool,
    pub gap_um: f64,
    pub stamp: Duration,
    /// Samples taken so far; a change means a new sample.
    pub count: u64,
}

/// One load-cell sample, mN, resisting insertion positive.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ForceReading {
    pub force_mn: f64,
    pub stamp: Duration,
}

/// One camera frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CameraReading {
    pub valid: bool,
    pub stamp: Duration,
    pub count: u64,
    /// Lateral shift of the tracked surface since the map image, px (u, v).
    pub tissue_offset_px: [f64; 2],
    /// Targets with a thread seen anchored at the site.
    pub placed: Vec<i32>,
}

/// Surface map in camera pixels.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceMap {
    pub um_per_px: f64,
    pub origin_um: [f64; 2],
    pub targets: Vec<Target>,
    pub vessels: Vec<Vessel>,
    pub threads: u32,
}

/// One planned insertion site.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Target {
    pub id: i32,
    pub u_px: f64,
    pub v_px: f64,
    pub depth_um: f64,
}

/// One surface vessel: centreline and radius, px.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Vessel {
    pub u_px: Vec<f64>,
    pub v_px: Vec<f64>,
    pub radius_px: f64,
}

/// Controller status for the logger.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ThreadStatus {
    pub state: String,
    pub fault: String,
    pub target: i32,
    pub mode: String,
    pub surface_ref_um: f64,
    pub surface_vel_ref_um_s: f64,
    pub tip_ref_um: f64,
    pub depth_est_um: f64,
    pub cardiac_hz: f64,
    pub respiratory_hz: f64,
    pub gate_open: bool,
    pub innovation_um: f64,
    pub stiffness_est_n_m: f64,
    pub skipped: Vec<String>,
}
