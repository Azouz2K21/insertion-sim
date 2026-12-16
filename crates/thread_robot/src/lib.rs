//! Thread-insertion robot software as pure functions of time and inputs; the binary adds the bus behind the hal traits.

pub mod config;
pub mod controller;
pub mod estimator;
pub mod plan;

pub use config::Config;
pub use controller::{Controller, Inputs, Mode, State};
