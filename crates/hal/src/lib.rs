//! Hardware abstraction layer: the only way the robot software reaches joints, encoders, drives, sensors and time.
//!
//! The model is a cyclic fieldbus: commands written to the drives are latched and sent at the next `cycle`,
//! and reads return the inputs of the last completed cycle. A real bus driver and the simulator implement it alike.

use std::future::Future;
use std::time::Duration;

/// Number of arm joints.
pub const JOINTS: usize = 6;

/// Hardware time; the robot software never reads the OS clock.
pub trait Clock {
    /// Hardware time at the end of the last completed cycle.
    fn now(&self) -> Duration;
}

/// Absolute joint encoders.
pub trait Encoders {
    /// Readings of the last completed cycle, one per joint.
    fn encoders(&self) -> [EncoderReading; JOINTS];
}

/// Joint motor drives running a velocity loop.
pub trait MotorDrivers {
    /// Latch the command sent at the next cycle.
    fn command(&mut self, cmd: &MotorCommand);
    /// Drive status of the last completed cycle, one per joint.
    fn drive_status(&self) -> [DriveStatus; JOINTS];
}

/// Six-axis force/torque sensor at the wrist.
pub trait ForceTorqueSensor {
    /// Sample of the last completed cycle.
    fn wrench(&self) -> WrenchReading;
}

/// Tracker that measures the pose of the moving socket.
pub trait TargetTracker {
    /// Sample of the last completed cycle.
    fn target(&self) -> TargetReading;
}

/// Diagnostics output to the logger; the hardware never acts on it.
pub trait Diagnostics {
    /// Latch the controller status sent with the next cycle.
    fn publish_status(&mut self, status: &ControllerStatus);
}

/// The bus itself: one exchange of process data per control period.
pub trait Bus {
    /// Send the latched outputs, wait one control period, receive the inputs.
    fn cycle(&mut self) -> impl Future<Output = Result<CycleInfo, HalError>> + Send;
}

/// Everything the controller needs, as one bound.
pub trait Hal:
    Bus + Clock + Encoders + MotorDrivers + ForceTorqueSensor + TargetTracker + Diagnostics
{
}

impl<
        T: Bus + Clock + Encoders + MotorDrivers + ForceTorqueSensor + TargetTracker + Diagnostics,
    > Hal for T
{
}

/// Joint velocity command for all drives.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorCommand {
    /// rad/s, one per joint.
    pub joint_velocity: [f64; JOINTS],
    /// false: drives off and brakes on.
    pub enabled: bool,
}

/// One encoder sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EncoderReading {
    /// Absolute position in counts.
    pub counts: i64,
    /// false when the encoder reports an error.
    pub valid: bool,
}

/// One drive status sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveStatus {
    pub enabled: bool,
    /// Torque output saturated during the last period.
    pub torque_limited: bool,
    /// Torque applied, N m.
    pub torque_nm: f64,
}

/// One force/torque sample in the sensor frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WrenchReading {
    /// N.
    pub force: [f64; 3],
    /// N m.
    pub torque: [f64; 3],
    /// Hardware time the sample was taken.
    pub stamp: Duration,
}

/// One socket pose sample in the robot base frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TargetReading {
    /// m.
    pub position: [f64; 3],
    pub quat_wxyz: [f64; 4],
    /// Hardware time the sample was taken.
    pub stamp: Duration,
    pub valid: bool,
}

/// Controller status for the logger.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ControllerStatus {
    pub state: String,
    /// Detected fault, empty when none.
    pub fault: String,
    /// Commanded tool pose: x, y, z, qw, qx, qy, qz.
    pub tool_target: [f64; 7],
}

/// Bookkeeping of one completed cycle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CycleInfo {
    /// Sequence number of this cycle.
    pub seq: u64,
    /// Sequence number of the last command the drives applied.
    pub applied_command_seq: u64,
}

/// Bus errors the controller must handle.
#[derive(Clone, Debug, PartialEq)]
pub enum HalError {
    /// The inputs of this cycle did not arrive; the previous readings are still returned.
    FrameLost { seq: u64 },
    /// The link to the hardware is gone.
    Disconnected(String),
}

impl std::fmt::Display for HalError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            HalError::FrameLost { seq } => write!(f, "frame {seq} lost"),
            HalError::Disconnected(why) => write!(f, "disconnected: {why}"),
        }
    }
}

impl std::error::Error for HalError {}

/// Hardware abstraction of the thread-insertion cell.
pub mod thread;
