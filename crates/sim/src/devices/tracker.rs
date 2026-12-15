//! Socket tracker: the true socket pose plus position noise, sampled at its own rate, delivered after a latency.

use super::DelayLine;
use crate::geometry::Pose;
use crate::rng::SeededRng;
use proto::v1::TargetPose;

/// The tracker that measures the moving socket.
pub struct Tracker {
    noise_m: f64,
    interval_ns: u64,
    latency_ns: u64,
    next_ns: u64,
    line: DelayLine<Pose>,
}

impl Tracker {
    /// Tracker with position noise (standard deviation, m), sample rate and latency.
    pub fn new(noise_m: f64, rate_hz: f64, latency_ns: u64) -> Tracker {
        let interval_ns = (1e9 / rate_hz).round() as u64;
        Tracker {
            noise_m,
            interval_ns,
            latency_ns,
            next_ns: 0,
            line: DelayLine::new(256),
        }
    }

    /// Offer the true pose at `now_ns`; a sample is taken when the tracker's next frame is due.
    pub fn sample(&mut self, now_ns: u64, truth: Pose, rng: &mut SeededRng) {
        if now_ns < self.next_ns {
            return;
        }
        let mut p = truth;
        for c in p.position.iter_mut() {
            *c += self.noise_m * rng.gaussian();
        }
        self.line.push(now_ns, p);
        self.next_ns += self.interval_ns * ((now_ns - self.next_ns) / self.interval_ns + 1);
    }

    /// Reading delivered at `now_ns`; not valid until a sample is old enough.
    pub fn reading(&self, now_ns: u64, extra_delay_ns: u64) -> TargetPose {
        match now_ns
            .checked_sub(self.latency_ns + extra_delay_ns)
            .and_then(|c| self.line.at(c))
        {
            Some((stamp_ns, p)) => TargetPose {
                position: p.position.to_vec(),
                quat_wxyz: p.quat_wxyz().to_vec(),
                stamp_ns,
                valid: true,
            },
            None => TargetPose {
                valid: false,
                ..Default::default()
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Stream;

    const MS: u64 = 1_000_000;
    const EYE: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

    fn at(x: f64) -> Pose {
        Pose {
            position: [x, 0.0, 0.0],
            rotation: EYE,
        }
    }

    #[test]
    fn samples_at_its_rate_and_delivers_after_the_latency() {
        let mut rng = SeededRng::new(1, Stream::Tracker);
        let mut t = Tracker::new(0.0, 100.0, 10 * MS);
        assert!(!t.reading(0, 0).valid);
        for k in 0..20u64 {
            let now = k * 2 * MS;
            t.sample(now, at(now as f64), &mut rng);
        }
        let r = t.reading(38 * MS, 0);
        assert!(r.valid);
        assert_eq!(r.stamp_ns, 20 * MS);
        assert_eq!(r.position[0], (20 * MS) as f64);
        assert_eq!(r.quat_wxyz, vec![1.0, 0.0, 0.0, 0.0]);
        assert_eq!(t.reading(38 * MS, 20 * MS).stamp_ns, 0);
        assert!(!t.reading(38 * MS, 40 * MS).valid);
    }

    #[test]
    fn position_noise_has_the_set_spread() {
        let mut rng = SeededRng::new(1, Stream::Tracker);
        let mut t = Tracker::new(0.0002, 100.0, 0);
        let n = 4000u64;
        let mut sq = 0.0;
        for k in 0..n {
            t.sample(k * 10 * MS, at(0.0), &mut rng);
            sq += t.reading(k * 10 * MS, 0).position[1].powi(2);
        }
        let sd = (sq / n as f64).sqrt();
        assert!((sd - 0.0002).abs() < 0.00002, "{sd}");
    }
}
