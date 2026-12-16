//! Seeded random streams of the thread cell, one per consumer, all derived from the run seed.

use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::StandardNormal;

/// Consumers of random numbers; numbered apart from the insertion cell's streams.
#[derive(Clone, Copy, Debug)]
pub enum Stream {
    Draw = 100,
    Motion = 101,
    Patch = 102,
    Depth = 103,
    Force = 104,
    Camera = 105,
    Encoders = 106,
}

/// A deterministic random stream.
pub struct Rng64 {
    inner: ChaCha8Rng,
}

impl Rng64 {
    pub fn new(seed: u64, stream: Stream) -> Rng64 {
        let mut inner = ChaCha8Rng::seed_from_u64(seed);
        inner.set_stream(stream as u64);
        Rng64 { inner }
    }

    /// Standard normal sample.
    pub fn gaussian(&mut self) -> f64 {
        self.inner.sample(StandardNormal)
    }

    /// Uniform sample in [lo, hi).
    pub fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.inner.random::<f64>()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn streams_repeat_and_differ() {
        let first = |seed, s| Rng64::new(seed, s).gaussian();
        assert_eq!(
            first(3, Stream::Depth).to_bits(),
            first(3, Stream::Depth).to_bits()
        );
        assert_ne!(first(3, Stream::Depth), first(3, Stream::Force));
        assert_ne!(first(3, Stream::Depth), first(4, Stream::Depth));
    }
}
