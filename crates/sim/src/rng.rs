//! Seeded random numbers: one independent ChaCha stream per device, all derived from the run seed.

use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::StandardNormal;

/// The consumers of random numbers; each gets its own stream so that one cannot shift another.
#[derive(Clone, Copy, Debug)]
pub enum Stream {
    Randomize = 0,
    Encoders = 1,
    ForceTorque = 2,
    Tracker = 3,
    MotorEncoders = 4,
    Timing = 5,
    ArmA = 6,
    ArmB = 7,
}

/// A deterministic random stream.
pub struct SeededRng {
    inner: ChaCha8Rng,
}

impl SeededRng {
    /// Stream `stream` of the run seed `seed`.
    pub fn new(seed: u64, stream: Stream) -> SeededRng {
        let mut inner = ChaCha8Rng::seed_from_u64(seed);
        inner.set_stream(stream as u64);
        SeededRng { inner }
    }

    /// Standard normal sample.
    pub fn gaussian(&mut self) -> f64 {
        self.inner.sample(StandardNormal)
    }

    /// Uniform whole number in [lo, hi].
    pub fn integer(&mut self, [lo, hi]: [u32; 2]) -> u32 {
        self.inner.random_range(lo..=hi.max(lo))
    }

    /// Uniform sample in [lo, hi).
    pub fn uniform(&mut self, [lo, hi]: [f64; 2]) -> f64 {
        lo + (hi - lo) * self.inner.random::<f64>()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_seed_and_stream_repeat() {
        let mut a = SeededRng::new(7, Stream::Encoders);
        let mut b = SeededRng::new(7, Stream::Encoders);
        for _ in 0..100 {
            assert_eq!(a.gaussian().to_bits(), b.gaussian().to_bits());
        }
    }

    #[test]
    fn streams_and_seeds_differ() {
        let first = |seed, stream| SeededRng::new(seed, stream).gaussian();
        assert_ne!(first(7, Stream::Encoders), first(7, Stream::Tracker));
        assert_ne!(first(7, Stream::Encoders), first(8, Stream::Encoders));
    }

    #[test]
    fn uniform_stays_in_range() {
        let mut r = SeededRng::new(1, Stream::Randomize);
        for _ in 0..1000 {
            let x = r.uniform([0.15, 0.40]);
            assert!((0.15..0.40).contains(&x));
        }
    }

    #[test]
    fn gaussian_has_unit_spread() {
        let mut r = SeededRng::new(3, Stream::ForceTorque);
        let n = 20000;
        let xs: Vec<f64> = (0..n).map(|_| r.gaussian()).collect();
        let mean = xs.iter().sum::<f64>() / n as f64;
        let var = xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n as f64;
        assert!(
            mean.abs() < 0.03 && (var - 1.0).abs() < 0.05,
            "{mean} {var}"
        );
    }
}
