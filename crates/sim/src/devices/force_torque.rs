//! Wrist force/torque sensor: the MuJoCo reading plus bias and Gaussian noise, delivered after a latency.

use super::DelayLine;
use crate::rng::SeededRng;
use proto::v1::Wrench;

/// Torque noise per newton of force noise, m (the same gauges read both).
const TORQUE_NOISE_ARM_M: f64 = 0.01;

/// The wrist sensor.
pub struct ForceTorque {
    noise_n: f64,
    latency_ns: u64,
    line: DelayLine<[f64; 6]>,
}

impl ForceTorque {
    /// Sensor with force noise (standard deviation, N) and a fixed latency.
    pub fn new(noise_n: f64, latency_ns: u64) -> ForceTorque {
        ForceTorque {
            noise_n,
            latency_ns,
            line: DelayLine::new(1024),
        }
    }

    /// Sample the true wrench (force N, torque N m, sensor frame) at `now_ns`, with a force bias.
    pub fn sample(&mut self, now_ns: u64, wrench: [f64; 6], bias_n: [f64; 3], rng: &mut SeededRng) {
        let mut s = wrench;
        for (i, v) in s.iter_mut().enumerate() {
            let sigma = if i < 3 {
                self.noise_n
            } else {
                self.noise_n * TORQUE_NOISE_ARM_M
            };
            *v += sigma * rng.gaussian() + if i < 3 { bias_n[i] } else { 0.0 };
        }
        self.line.push(now_ns, s);
    }

    /// Reading delivered at `now_ns`: the sample from the latency (plus `extra_delay_ns`) ago.
    pub fn reading(&self, now_ns: u64, extra_delay_ns: u64) -> Wrench {
        let cutoff = now_ns.saturating_sub(self.latency_ns + extra_delay_ns);
        let (stamp_ns, s) = self
            .line
            .at(cutoff)
            .or(self.line.oldest())
            .unwrap_or((0, [0.0; 6]));
        Wrench {
            force: s[..3].to_vec(),
            torque: s[3..].to_vec(),
            stamp_ns,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Stream;

    const MS: u64 = 1_000_000;

    #[test]
    fn delivers_after_the_latency() {
        let mut rng = SeededRng::new(1, Stream::ForceTorque);
        let mut ft = ForceTorque::new(0.0, 2 * MS);
        for k in 0..5u64 {
            ft.sample(
                k * 2 * MS,
                [k as f64, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0; 3],
                &mut rng,
            );
        }
        let r = ft.reading(8 * MS, 0);
        assert_eq!((r.force[0], r.stamp_ns), (3.0, 6 * MS));
        let late = ft.reading(8 * MS, 4 * MS);
        assert_eq!((late.force[0], late.stamp_ns), (1.0, 2 * MS));
    }

    #[test]
    fn adds_bias_to_the_force_only() {
        let mut rng = SeededRng::new(1, Stream::ForceTorque);
        let mut ft = ForceTorque::new(0.0, 0);
        ft.sample(
            0,
            [1.0, 2.0, 3.0, 0.1, 0.2, 0.3],
            [0.0, 0.0, 25.0],
            &mut rng,
        );
        let r = ft.reading(0, 0);
        assert_eq!(r.force, vec![1.0, 2.0, 28.0]);
        assert_eq!(r.torque, vec![0.1, 0.2, 0.3]);
    }

    #[test]
    fn noise_has_the_set_spread() {
        let mut rng = SeededRng::new(1, Stream::ForceTorque);
        let mut ft = ForceTorque::new(0.5, 0);
        let n = 4000;
        let mut sq = 0.0;
        for k in 0..n {
            ft.sample(k, [0.0; 6], [0.0; 3], &mut rng);
            sq += ft.reading(k, 0).force[0].powi(2);
        }
        let sd = (sq / n as f64).sqrt();
        assert!((sd - 0.5).abs() < 0.03, "{sd}");
    }
}
