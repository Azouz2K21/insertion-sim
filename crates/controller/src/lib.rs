//! Insertion controller: a pure function of time and inputs, with no I/O and no clock reads.

pub mod config;
pub mod controller;
pub mod faults;
pub mod force;
pub mod hold;
pub mod kinematics;
pub mod motion;
pub mod socket;

pub use config::Config;
pub use controller::{Controller, State};
pub use faults::Fault;

use hal::{CycleInfo, DriveStatus, EncoderReading, TargetReading, WrenchReading, JOINTS};

/// Everything the controller reads in one cycle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Inputs {
    pub cycle: CycleInfo,
    /// The frame's inputs did not arrive; the readings are those of the previous frame.
    pub frame_lost: bool,
    pub encoders: [EncoderReading; JOINTS],
    pub drives: [DriveStatus; JOINTS],
    pub wrench: WrenchReading,
    pub target: TargetReading,
}
