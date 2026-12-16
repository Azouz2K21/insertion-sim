//! Per-seed values drawn from the scenario ranges, recorded by name for the run log.

use crate::rng::{Rng64, Stream};
use crate::scenario::Draw;
use std::collections::BTreeMap;

/// The drawn values of one run.
pub struct Draws {
    rng: Rng64,
    pub params: BTreeMap<String, f64>,
}

impl Draws {
    pub fn new(seed: u64) -> Draws {
        Draws {
            rng: Rng64::new(seed, Stream::Draw),
            params: BTreeMap::new(),
        }
    }

    /// Draw (or take) a value and record it under `name`.
    pub fn take(&mut self, name: &str, d: Draw) -> f64 {
        let v = match d {
            Draw::Value(v) => v,
            Draw::Range([lo, hi]) => self.rng.uniform(lo, hi),
        };
        self.params.insert(name.to_string(), v);
        v
    }

    /// Record a value that was not drawn.
    pub fn set(&mut self, name: &str, v: f64) {
        self.params.insert(name.to_string(), v);
    }
}
