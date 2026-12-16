//! Sensor models of the thread cell: depth sensor (OCT-like), needle load cell, camera and linear encoders.

use crate::rng::Rng64;
use proto::thread::v1::{CameraFrame, DepthSample, Encoder, ForceSample};
use sim::devices::DelayLine;

fn interval_ns(rate_hz: f64) -> u64 {
    (1e9 / rate_hz).round() as u64
}

/// Depth sensor: samples at its own rate the signed gap from the needle tip to the surface it sees,
/// with Gaussian noise, and delivers each sample after a latency. Out of range or dropped out: invalid.
pub struct DepthSensor {
    interval_ns: u64,
    latency_ns: u64,
    noise_um: f64,
    range_um: f64,
    next_ns: u64,
    count: u64,
    line: DelayLine<(u64, bool, f64)>,
}

impl DepthSensor {
    pub fn new(rate_hz: f64, latency_ns: u64, noise_um: f64, range_um: f64) -> DepthSensor {
        DepthSensor {
            interval_ns: interval_ns(rate_hz),
            latency_ns,
            noise_um,
            range_um,
            next_ns: 0,
            count: 0,
            line: DelayLine::new(512),
        }
    }

    /// Offer the true gap at `now_ns`; a sample is taken when one is due.
    pub fn sample(&mut self, now_ns: u64, gap_um: f64, dropout: bool, rng: &mut Rng64) {
        if now_ns < self.next_ns {
            return;
        }
        let noisy = gap_um + self.noise_um * rng.gaussian();
        self.count += 1;
        let valid = !dropout && gap_um.abs() <= self.range_um;
        self.line
            .push(now_ns, (self.count, valid, if valid { noisy } else { 0.0 }));
        self.next_ns += self.interval_ns * ((now_ns - self.next_ns) / self.interval_ns + 1);
    }

    /// The newest sample old enough to be delivered at `now_ns`.
    pub fn reading(&self, now_ns: u64, extra_delay_ns: u64) -> DepthSample {
        match now_ns
            .checked_sub(self.latency_ns + extra_delay_ns)
            .and_then(|c| self.line.at(c))
        {
            Some((stamp_ns, (count, valid, gap_um))) => DepthSample {
                valid,
                gap_um,
                stamp_ns,
                count,
            },
            None => DepthSample::default(),
        }
    }
}

/// Needle load cell: the tissue force plus Gaussian noise, delivered after a whole number of periods.
pub struct LoadCell {
    noise_mn: f64,
    latency_ns: u64,
    line: DelayLine<f64>,
}

impl LoadCell {
    pub fn new(noise_mn: f64, latency_ns: u64) -> LoadCell {
        LoadCell {
            noise_mn,
            latency_ns,
            line: DelayLine::new(256),
        }
    }

    pub fn sample(&mut self, now_ns: u64, force_mn: f64, rng: &mut Rng64) {
        self.line
            .push(now_ns, force_mn + self.noise_mn * rng.gaussian());
    }

    pub fn reading(&self, now_ns: u64) -> ForceSample {
        let (stamp_ns, force_mn) = self
            .line
            .at(now_ns.saturating_sub(self.latency_ns))
            .or(self.line.oldest())
            .unwrap_or((0, 0.0));
        ForceSample { force_mn, stamp_ns }
    }
}

/// What the camera saw in one frame.
#[derive(Clone, Debug)]
struct Seen {
    count: u64,
    offset_px: [f64; 2],
    map_version: u32,
    placed: Vec<i32>,
}

/// Camera: frames at its own rate, tissue tracking with pixel noise, delivered after a latency.
pub struct Camera {
    interval_ns: u64,
    latency_ns: u64,
    noise_px: f64,
    next_ns: u64,
    count: u64,
    line: DelayLine<Seen>,
}

impl Camera {
    pub fn new(rate_hz: f64, latency_ns: u64, noise_px: f64) -> Camera {
        Camera {
            interval_ns: interval_ns(rate_hz),
            latency_ns,
            noise_px,
            next_ns: 0,
            count: 0,
            line: DelayLine::new(64),
        }
    }

    /// Offer the true tissue shift (px), map version and placed threads at `now_ns`.
    pub fn sample(
        &mut self,
        now_ns: u64,
        shift_px: [f64; 2],
        map_version: u32,
        placed: &[i32],
        rng: &mut Rng64,
    ) {
        if now_ns < self.next_ns {
            return;
        }
        self.count += 1;
        let offset_px = shift_px.map(|s| s + self.noise_px * rng.gaussian());
        self.line.push(
            now_ns,
            Seen {
                count: self.count,
                offset_px,
                map_version,
                placed: placed.to_vec(),
            },
        );
        self.next_ns += self.interval_ns * ((now_ns - self.next_ns) / self.interval_ns + 1);
    }

    /// The newest frame delivered at `now_ns`, without its map; the map version tells whether one is due.
    pub fn reading(&self, now_ns: u64) -> CameraFrame {
        match now_ns
            .checked_sub(self.latency_ns)
            .and_then(|c| self.line.at(c))
        {
            Some((stamp_ns, seen)) => CameraFrame {
                valid: true,
                stamp_ns,
                count: seen.count,
                tissue_offset_px: seen.offset_px.to_vec(),
                map_version: seen.map_version,
                map: None,
                placed: seen.placed,
            },
            None => CameraFrame::default(),
        }
    }
}

/// Linear encoder: counts of a fixed resolution with Gaussian noise; a glitch adds a count offset.
pub struct LinearEncoder {
    resolution_m: f64,
    noise_counts: f64,
}

impl LinearEncoder {
    pub fn new(resolution_m: f64, noise_counts: f64) -> LinearEncoder {
        LinearEncoder {
            resolution_m,
            noise_counts,
        }
    }

    pub fn read(&self, position_m: f64, glitch_counts: i64, rng: &mut Rng64) -> Encoder {
        let noise = self.noise_counts * rng.gaussian();
        Encoder {
            counts: (position_m / self.resolution_m + noise).round() as i64 + glitch_counts,
            valid: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Stream;

    const MS: u64 = 1_000_000;

    #[test]
    fn depth_samples_at_its_rate_after_its_latency() {
        let mut rng = Rng64::new(1, Stream::Depth);
        let mut d = DepthSensor::new(250.0, 12 * MS, 0.0, 1500.0);
        for k in 0..20u64 {
            d.sample(k * 2 * MS, k as f64, false, &mut rng);
        }
        let r = d.reading(38 * MS, 0);
        assert!(r.valid);
        assert_eq!((r.stamp_ns, r.gap_um, r.count), (24 * MS, 12.0, 7));
        assert_eq!(d.reading(38 * MS, 20 * MS).stamp_ns, 4 * MS);
        assert!(!d.reading(4 * MS, 0).valid);
    }

    #[test]
    fn depth_out_of_range_or_dropped_is_invalid() {
        let mut rng = Rng64::new(1, Stream::Depth);
        let mut d = DepthSensor::new(500.0, 0, 0.0, 100.0);
        d.sample(0, 150.0, false, &mut rng);
        assert!(!d.reading(0, 0).valid);
        d.sample(2 * MS, 50.0, true, &mut rng);
        assert!(!d.reading(2 * MS, 0).valid);
        d.sample(4 * MS, 50.0, false, &mut rng);
        assert!(d.reading(4 * MS, 0).valid);
    }

    #[test]
    fn camera_frames_carry_their_count_and_map_version() {
        let mut rng = Rng64::new(1, Stream::Camera);
        let mut c = Camera::new(30.0, 35 * MS, 0.0);
        for k in 0..100u64 {
            c.sample(
                k * 2 * MS,
                [1.0, -1.0],
                1 + u32::from(k >= 50),
                &[],
                &mut rng,
            );
        }
        let f = c.reading(200 * MS);
        assert!(f.valid);
        assert_eq!(f.tissue_offset_px, vec![1.0, -1.0]);
        assert_eq!(f.map_version, 2);
        assert!(f.stamp_ns <= 165 * MS);
    }

    #[test]
    fn encoder_quantises_and_glitches() {
        let mut rng = Rng64::new(1, Stream::Encoders);
        let e = LinearEncoder::new(50e-9, 0.0);
        assert_eq!(e.read(1e-6, 0, &mut rng).counts, 20);
        assert_eq!(e.read(1e-6, 400, &mut rng).counts, 420);
    }
}
