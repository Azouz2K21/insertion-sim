//! Socket estimate from the tracker: an alpha-beta filter gives position and velocity, the velocity covers the latency.

use hal::TargetReading;
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::time::Duration;

/// Insertion direction in the socket frame: the socket pose z axis, pointing into the socket.
pub const SOCKET_AXIS: Vector3<f64> = Vector3::new(0.0, 0.0, 1.0);

/// The socket as the controller sees it at one instant, in the base frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Socket {
    /// m.
    pub mouth: Vector3<f64>,
    /// Unit insertion direction.
    pub axis: Vector3<f64>,
    /// m/s.
    pub velocity: Vector3<f64>,
}

/// Alpha-beta filter over the tracker samples.
#[derive(Clone, Debug)]
pub struct SocketEstimator {
    alpha: f64,
    beta: f64,
    estimate: Option<(Socket, Duration)>,
}

impl SocketEstimator {
    /// Filter with position gain `alpha` and velocity gain `beta`.
    pub fn new(alpha: f64, beta: f64) -> Self {
        SocketEstimator {
            alpha,
            beta,
            estimate: None,
        }
    }

    /// Take a tracker reading; invalid samples and samples already seen are ignored.
    pub fn update(&mut self, reading: &TargetReading) {
        if !reading.valid {
            return;
        }
        let [w, x, y, z] = reading.quat_wxyz;
        let axis = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z)) * SOCKET_AXIS;
        let measured = Vector3::from(reading.position);
        let socket = match self.estimate {
            None => Socket {
                mouth: measured,
                axis,
                velocity: Vector3::zeros(),
            },
            Some((_, stamp)) if reading.stamp <= stamp => return,
            Some((old, stamp)) => {
                let dt = (reading.stamp - stamp).as_secs_f64();
                let predicted = old.mouth + old.velocity * dt;
                let residual = measured - predicted;
                Socket {
                    mouth: predicted + self.alpha * residual,
                    axis: (old.axis + self.alpha * (axis - old.axis)).normalize(),
                    velocity: old.velocity + self.beta / dt * residual,
                }
            }
        };
        self.estimate = Some((socket, reading.stamp));
    }

    /// Socket extrapolated from the last sample to `now`.
    pub fn predict(&self, now: Duration) -> Option<Socket> {
        self.estimate.map(|(socket, stamp)| {
            let age = now.saturating_sub(stamp).as_secs_f64();
            Socket {
                mouth: socket.mouth + socket.velocity * age,
                ..socket
            }
        })
    }

    /// Stamp of the last sample used.
    pub fn stamp(&self) -> Option<Duration> {
        self.estimate.map(|(_, stamp)| stamp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reading(t: f64, z: f64) -> TargetReading {
        TargetReading {
            position: [0.8, 0.0, z],
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            stamp: Duration::from_secs_f64(t),
            valid: true,
        }
    }

    #[test]
    fn velocity_estimate_covers_the_latency() {
        let mut est = SocketEstimator::new(0.4, 0.05);
        let speed = 0.004;
        for k in 0..200 {
            let t = k as f64 * 0.01;
            est.update(&reading(t, 0.4 + speed * t));
        }
        let now = 1.99 + 0.02;
        let socket = est.predict(Duration::from_secs_f64(now)).unwrap();
        assert!((socket.velocity.z - speed).abs() < 1e-6);
        assert!((socket.mouth.z - (0.4 + speed * now)).abs() < 1e-6);
        assert_eq!(socket.axis, Vector3::z());
    }

    #[test]
    fn invalid_and_repeated_samples_are_ignored() {
        let mut est = SocketEstimator::new(0.4, 0.05);
        assert!(est.predict(Duration::ZERO).is_none());
        est.update(&TargetReading {
            valid: false,
            ..reading(0.0, 0.4)
        });
        assert!(est.stamp().is_none());
        est.update(&reading(0.01, 0.4));
        est.update(&reading(0.01, 0.5));
        assert_eq!(
            est.predict(Duration::from_secs_f64(0.01)).unwrap().mouth.z,
            0.4
        );
    }

    #[test]
    fn noise_is_smoothed() {
        let mut est = SocketEstimator::new(0.4, 0.05);
        let mut worst: f64 = 0.0;
        for k in 0..300 {
            let t = k as f64 * 0.01;
            let noise = if k % 2 == 0 { 0.0002 } else { -0.0002 };
            est.update(&reading(t, 0.4 + noise));
            if k > 100 {
                worst = worst
                    .max((est.predict(Duration::from_secs_f64(t)).unwrap().mouth.z - 0.4).abs());
            }
        }
        assert!(worst < 0.0001, "{worst}");
    }
}
