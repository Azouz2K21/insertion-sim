//! Two-arm drone battery swap in MuJoCo: arm A holds the drone, arm B swaps its battery through the charging rack.

pub mod arm;
pub mod cell;
pub mod charge;
pub mod fidelity;
pub mod flight;
pub mod frames;
pub mod grip;
pub mod json;
pub mod latch;
pub mod live;
pub mod log;
pub mod run;
pub mod sequencer;
pub mod stream;
pub mod world;
