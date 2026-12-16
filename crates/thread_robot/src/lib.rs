//! Thread-insertion robot software: motion estimator and predictor, target planner and insertion controller.
//! Pure functions of time and inputs, with no I/O and no clock reads; the binary adds the bus behind the hal traits.

pub mod config;
pub mod controller;
pub mod estimator;
pub mod plan;

pub use config::Config;
pub use controller::{Controller, Inputs, Mode, State};
