//! Takeoff of the quadcopter: a minimum-jerk climb tracked by thrust and tilt, four rotor thrusts about the centre of mass.

use crate::frames::min_jerk;
use nalgebra::{Matrix4, UnitQuaternion, Vector3, Vector4};

/// Most thrust one rotor gives, N (thrust to weight 3 for 2 kg).
pub const MAX_THRUST_N: f64 = 15.0;
/// Yaw torque per newton of rotor thrust, N m/N.
pub const DRAG_M: f64 = 0.016;
/// Spin direction of each rotor (diagonal pairs turn the same way).
pub const SPIN: [f64; 4] = [1.0, -1.0, 1.0, -1.0];
const G: f64 = 9.81;
const MAX_TILT_RAD: f64 = 0.26;

/// What the flight controller measures.
#[derive(Clone, Copy, Debug)]
pub struct State {
    /// Centre of mass, world, m.
    pub com: Vector3<f64>,
    /// Velocity, world, m/s.
    pub velocity: Vector3<f64>,
    pub attitude: UnitQuaternion<f64>,
    /// Angular velocity in the body frame, rad/s.
    pub rate: Vector3<f64>,
    pub mass: f64,
}

/// A climb from the takeoff point to a hover height above it.
#[derive(Clone, Debug)]
pub struct Flight {
    pub start: Vector3<f64>,
    pub yaw: f64,
    pub t0: f64,
    pub climb_m: f64,
    pub climb_s: f64,
}

impl Flight {
    /// Reference position, velocity and acceleration at time `t`.
    pub fn reference(&self, t: f64) -> (Vector3<f64>, Vector3<f64>, Vector3<f64>) {
        let tau = (t - self.t0) / self.climb_s;
        let (s, ds) = min_jerk(tau);
        let c = tau.clamp(0.0, 1.0);
        let dds = 60.0 * c * (1.0 - c) * (1.0 - 2.0 * c);
        let up = Vector3::z() * self.climb_m;
        (
            self.start + up * s,
            up * (ds / self.climb_s),
            up * (dds / (self.climb_s * self.climb_s)),
        )
    }

    /// Thrust of each rotor (N) for rotors at `rotors` (body frame, relative to the centre of mass).
    pub fn thrusts(&self, t: f64, s: &State, rotors: &[Vector3<f64>; 4]) -> [f64; 4] {
        let (p, v, a) = self.reference(t);
        let kp = Vector3::new(4.0, 4.0, 9.0);
        let kd = Vector3::new(3.5, 3.5, 6.0);
        let accel = a + kp.component_mul(&(p - s.com)) + kd.component_mul(&(v - s.velocity));
        let mut wanted = (accel + Vector3::z() * G) * s.mass;
        let horizontal = wanted.xy().norm();
        let cap = wanted.z.max(0.1) * MAX_TILT_RAD.tan();
        if horizontal > cap {
            let k = cap / horizontal;
            wanted.x *= k;
            wanted.y *= k;
        }
        let body_z = s.attitude * Vector3::z();
        let thrust = wanted.dot(&body_z).max(0.0);
        let tilt_error = body_z.cross(&wanted.normalize());
        let heading = s.attitude * Vector3::x();
        let yaw_error = wrap(self.yaw - heading.y.atan2(heading.x));
        let world = tilt_error * 1.5 + Vector3::z() * (0.3 * yaw_error);
        let torque = s.attitude.inverse() * world - s.rate * 0.3;
        allocate(thrust, &torque, rotors)
    }
}

/// Rotor thrusts giving a total thrust and a body torque, each within 0 and the rotor's maximum.
pub fn allocate(thrust: f64, torque: &Vector3<f64>, rotors: &[Vector3<f64>; 4]) -> [f64; 4] {
    let a = Matrix4::from_fn(|r, c| match r {
        0 => 1.0,
        1 => rotors[c].y,
        2 => -rotors[c].x,
        _ => DRAG_M * SPIN[c],
    });
    let f = a
        .lu()
        .solve(&Vector4::new(thrust, torque.x, torque.y, torque.z))
        .unwrap_or_else(|| Vector4::repeat(thrust / 4.0));
    std::array::from_fn(|i| f[i].clamp(0.0, MAX_THRUST_N))
}

fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rotors(offset_x: f64) -> [Vector3<f64>; 4] {
        [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)]
            .map(|(x, y)| Vector3::new(0.177 * x - offset_x, 0.177 * y, 0.035))
    }

    fn flight() -> Flight {
        Flight {
            start: Vector3::zeros(),
            yaw: 0.0,
            t0: 0.0,
            climb_m: 1.0,
            climb_s: 3.0,
        }
    }

    fn at_rest() -> State {
        State {
            com: Vector3::zeros(),
            velocity: Vector3::zeros(),
            attitude: UnitQuaternion::identity(),
            rate: Vector3::zeros(),
            mass: 2.0,
        }
    }

    #[test]
    fn hover_thrust_carries_the_weight_with_no_torque() {
        let f = flight().thrusts(-1.0, &at_rest(), &rotors(0.0));
        assert!((f.iter().sum::<f64>() - 2.0 * G).abs() < 1e-9);
        assert!(f.iter().all(|x| (x - f[0]).abs() < 1e-9));
    }

    #[test]
    fn an_offset_centre_of_mass_shifts_thrust_to_the_heavy_side() {
        let r = rotors(0.02);
        let f = allocate(2.0 * G, &Vector3::zeros(), &r);
        let pitch: f64 = (0..4).map(|i| -r[i].x * f[i]).sum();
        assert!(pitch.abs() < 1e-9 && f[0] > f[2], "{f:?}");
    }

    #[test]
    fn the_climb_ends_at_the_hover_height_and_at_rest() {
        let (p, v, a) = flight().reference(3.0);
        assert!((p.z - 1.0).abs() < 1e-12 && v.norm() < 1e-12 && a.norm() < 1e-9);
        let (_, v, _) = flight().reference(1.5);
        assert!((v.z - 1.875 / 3.0).abs() < 1e-12);
    }

    #[test]
    fn thrusts_stay_within_the_rotor_range() {
        let f = allocate(100.0, &Vector3::new(5.0, 0.0, 0.0), &rotors(0.0));
        assert!(f.iter().all(|x| (0.0..=MAX_THRUST_N).contains(x)));
    }
}
