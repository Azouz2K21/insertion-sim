//! Contact force from the wrist sensor: payload weight removed, sensor bias tared at the start.

use hal::WrenchReading;
use nalgebra::{UnitQuaternion, Vector3};
use std::time::Duration;

const GRAVITY: f64 = 9.81;

/// Tare and gravity compensation of the force/torque sensor (sensor frame = flange frame).
#[derive(Clone, Debug)]
pub struct ContactForce {
    mass_kg: f64,
    tare_until: Duration,
    sum: Vector3<f64>,
    samples: u32,
    tare: Option<Vector3<f64>>,
}

impl ContactForce {
    /// Payload of `mass_kg`; samples before `tare_until` set the bias.
    pub fn new(mass_kg: f64, tare_until: Duration) -> Self {
        ContactForce {
            mass_kg,
            tare_until,
            sum: Vector3::zeros(),
            samples: 0,
            tare: None,
        }
    }

    /// Force the arm applies to hold the payload up, in the sensor frame of a flange at `rotation`.
    pub fn weight(&self, rotation: &UnitQuaternion<f64>) -> Vector3<f64> {
        rotation.inverse() * Vector3::new(0.0, 0.0, self.mass_kg * GRAVITY)
    }

    /// Contact force in the sensor frame, `None` while taring.
    pub fn update(
        &mut self,
        now: Duration,
        reading: &WrenchReading,
        rotation: &UnitQuaternion<f64>,
    ) -> Option<Vector3<f64>> {
        let unloaded = Vector3::from(reading.force) - self.weight(rotation);
        if let Some(tare) = self.tare {
            return Some(unloaded - tare);
        }
        if now < self.tare_until {
            self.sum += unloaded;
            self.samples += 1;
            return None;
        }
        let tare = self.sum / f64::from(self.samples.max(1));
        self.tare = Some(tare);
        Some(unloaded - tare)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reading(force: Vector3<f64>) -> WrenchReading {
        WrenchReading {
            force: force.into(),
            ..Default::default()
        }
    }

    #[test]
    fn bias_and_weight_are_removed() {
        let mut force = ContactForce::new(2.0, Duration::from_millis(10));
        let level = UnitQuaternion::identity();
        let bias = Vector3::new(1.0, -2.0, 3.0);
        let held = force.weight(&level) + bias;
        assert!(force
            .update(Duration::from_millis(2), &reading(held), &level)
            .is_none());
        assert!(
            force
                .update(Duration::from_millis(10), &reading(held), &level)
                .unwrap()
                .norm()
                < 1e-12
        );
        let tilted = UnitQuaternion::from_euler_angles(0.5, -1.0, 0.3);
        let push = Vector3::new(0.0, 0.0, 40.0);
        let contact = force.update(
            Duration::from_millis(12),
            &reading(force.weight(&tilted) + bias + push),
            &tilted,
        );
        assert!((contact.unwrap() - push).norm() < 1e-9);
    }
}
