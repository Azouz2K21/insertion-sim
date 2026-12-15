//! Absolute joint encoder: quantised counts with Gaussian noise; a dropout freezes the counts and clears `valid`.

use crate::rng::SeededRng;
use proto::v1::Encoder as EncoderMsg;
use std::f64::consts::TAU;

/// One absolute encoder.
pub struct Encoder {
    counts_per_rev: f64,
    noise_counts: f64,
    last_counts: i64,
}

impl Encoder {
    /// Encoder with this resolution and noise (standard deviation, counts).
    pub fn new(counts_per_rev: u64, noise_counts: f64) -> Encoder {
        Encoder {
            counts_per_rev: counts_per_rev as f64,
            noise_counts,
            last_counts: 0,
        }
    }

    /// Reading of joint angle `q` (rad); `dropout` reports an error with the last counts.
    pub fn read(&mut self, q: f64, dropout: bool, rng: &mut SeededRng) -> EncoderMsg {
        let noise = self.noise_counts * rng.gaussian();
        if dropout {
            return EncoderMsg {
                counts: self.last_counts,
                valid: false,
            };
        }
        self.last_counts = (q / TAU * self.counts_per_rev + noise).round() as i64;
        EncoderMsg {
            counts: self.last_counts,
            valid: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Stream;

    #[test]
    fn counts_match_the_angle_within_the_noise() {
        let mut rng = SeededRng::new(1, Stream::Encoders);
        let mut e = Encoder::new(1 << 20, 1.0);
        let q = 1.234;
        let exact = q / TAU * (1u64 << 20) as f64;
        let n = 2000;
        let mean = (0..n)
            .map(|_| e.read(q, false, &mut rng).counts as f64)
            .sum::<f64>()
            / n as f64;
        assert!((mean - exact).abs() < 0.2, "{mean} {exact}");
    }

    #[test]
    fn noiseless_encoder_quantises() {
        let mut rng = SeededRng::new(1, Stream::Encoders);
        let mut e = Encoder::new(4096, 0.0);
        assert_eq!(
            e.read(-TAU / 4.0, false, &mut rng),
            EncoderMsg {
                counts: -1024,
                valid: true
            }
        );
    }

    #[test]
    fn dropout_freezes_counts_and_clears_valid() {
        let mut rng = SeededRng::new(1, Stream::Encoders);
        let mut e = Encoder::new(4096, 0.0);
        e.read(1.0, false, &mut rng);
        let before = e.read(1.0, false, &mut rng).counts;
        let r = e.read(2.0, true, &mut rng);
        assert_eq!(
            r,
            EncoderMsg {
                counts: before,
                valid: false
            }
        );
        assert!(e.read(2.0, false, &mut rng).counts > before);
    }
}
