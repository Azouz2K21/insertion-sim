//! Motion laws: tool twist toward an aim, insertion speed from force, joint acceleration limit.

use crate::config::ControllerConfig;
use hal::JOINTS;
use nalgebra::{Isometry3, UnitQuaternion, Vector3, Vector6};

/// Plug axis in the tool frame, pointing out of the tip.
pub const PLUG_AXIS: Vector3<f64> = Vector3::new(0.0, 0.0, 1.0);

/// What a phase asks of the motion: put the tip on `point` with the plug along `axis` while moving with `velocity`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aim {
    pub point: Vector3<f64>,
    /// Unit vector.
    pub axis: Vector3<f64>,
    /// Feedforward, m/s.
    pub velocity: Vector3<f64>,
    /// Cap on the position correction, m/s.
    pub max_speed: f64,
}

/// Rotation vector (axis times angle, rad) that turns unit vector `from` onto unit vector `to`.
pub fn axis_error(from: &Vector3<f64>, to: &Vector3<f64>) -> Vector3<f64> {
    let cross = from.cross(to);
    let angle = cross.norm().atan2(from.dot(to));
    match cross.try_normalize(1e-12) {
        Some(n) => n * angle,
        None if angle > 1.0 => {
            from.cross(&Vector3::x())
                .try_normalize(1e-6)
                .unwrap_or(Vector3::y())
                * angle
        }
        None => Vector3::zeros(),
    }
}

/// Part of `v` across the unit vector `axis`.
pub fn across(v: Vector3<f64>, axis: Vector3<f64>) -> Vector3<f64> {
    v - axis * v.dot(&axis)
}

fn clamp_norm(v: Vector3<f64>, max: f64) -> Vector3<f64> {
    let norm = v.norm();
    if norm > max {
        v * (max / norm)
    } else {
        v
    }
}

/// Tip twist (linear, angular) toward the aim: feedforward plus proportional corrections, each capped.
pub fn track(tip: &Isometry3<f64>, aim: &Aim, gain: f64, max_angular: f64) -> Vector6<f64> {
    let linear =
        aim.velocity + clamp_norm((aim.point - tip.translation.vector) * gain, aim.max_speed);
    let angular = clamp_norm(
        axis_error(&(tip.rotation * PLUG_AXIS), &aim.axis) * gain,
        max_angular,
    );
    Vector6::new(
        linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
    )
}

/// Tool pose that meets the aim, reached from `tip` by the smallest rotation: x, y, z, qw, qx, qy, qz.
pub fn aimed_pose(tip: &Isometry3<f64>, aim: &Aim) -> [f64; 7] {
    let turn = UnitQuaternion::from_scaled_axis(axis_error(&(tip.rotation * PLUG_AXIS), &aim.axis));
    let q = (turn * tip.rotation).into_inner();
    [aim.point.x, aim.point.y, aim.point.z, q.w, q.i, q.j, q.k]
}

/// Insertion speed before the force slow-down, at `depth` past the mouth of a socket seated at `seat`:
/// slow through the lead-ins and the connector zone, fast in the free rails between, and at most
/// `landing_per_s` times the distance left so the plug lands on the seat instead of striking the end stop.
pub fn depth_speed(depth: f64, seat: f64, c: &ControllerConfig) -> f64 {
    let to_seat = seat - depth;
    let free = depth > c.entry_m && to_seat > c.mate_zone_m;
    let profile = if free {
        c.insert_speed_m_s
    } else {
        c.mate_speed_m_s
    };
    profile.min(c.landing_per_s * to_seat.max(0.0))
}

/// Insertion speed: `full` below `slowdown_from_n`, falling linearly to zero at `push_setpoint_n`.
pub fn insert_speed(
    axial_force_n: f64,
    full: f64,
    slowdown_from_n: f64,
    push_setpoint_n: f64,
) -> f64 {
    full * ((push_setpoint_n - axial_force_n) / (push_setpoint_n - slowdown_from_n)).clamp(0.0, 1.0)
}

/// Step from `previous` toward `wanted`, scaled as a whole so no joint changes by more than `max_step`.
pub fn limit_accel(
    previous: &[f64; JOINTS],
    wanted: &[f64; JOINTS],
    max_step: f64,
) -> [f64; JOINTS] {
    let worst = (0..JOINTS)
        .map(|i| (wanted[i] - previous[i]).abs())
        .fold(0.0, f64::max);
    let scale = if worst > max_step {
        max_step / worst
    } else {
        1.0
    };
    std::array::from_fn(|i| previous[i] + (wanted[i] - previous[i]) * scale)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    #[test]
    fn axis_error_turns_from_onto_to() {
        let e = axis_error(&Vector3::z(), &Vector3::x());
        assert!((e - Vector3::y() * FRAC_PI_2).norm() < 1e-12);
        assert_eq!(axis_error(&Vector3::z(), &Vector3::z()), Vector3::zeros());
        assert!((axis_error(&Vector3::z(), &-Vector3::z()).norm() - PI).abs() < 1e-12);
    }

    #[test]
    fn track_feeds_forward_and_caps_the_correction() {
        let tip = Isometry3::identity();
        let aim = Aim {
            point: Vector3::new(1.0, 0.0, 0.0),
            axis: Vector3::z(),
            velocity: Vector3::new(0.0, 0.01, 0.0),
            max_speed: 0.05,
        };
        let twist = track(&tip, &aim, 4.0, 0.5);
        assert!((twist - Vector6::new(0.05, 0.01, 0.0, 0.0, 0.0, 0.0)).norm() < 1e-12);
        assert_eq!(aimed_pose(&tip, &aim), [1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn across_drops_the_part_along_the_axis() {
        let v = Vector3::new(0.02, 0.003, -0.001);
        assert_eq!(across(v, Vector3::x()), Vector3::new(0.0, 0.003, -0.001));
    }

    #[test]
    fn insert_is_slow_at_both_ends() {
        let c = crate::config::test_config().controller;
        let speed = |depth| depth_speed(depth, 0.229, &c);
        assert_eq!(speed(-0.01), c.mate_speed_m_s);
        assert_eq!(speed(0.1), c.insert_speed_m_s);
        assert_eq!(speed(0.229 - c.mate_zone_m), c.mate_speed_m_s);
        assert!((speed(0.227) - c.landing_per_s * 0.002).abs() < 1e-12);
        assert_eq!(speed(0.23), 0.0);
    }

    #[test]
    fn insert_speed_falls_with_force() {
        assert_eq!(insert_speed(0.0, 0.015, 20.0, 70.0), 0.015);
        assert!((insert_speed(45.0, 0.015, 20.0, 70.0) - 0.0075).abs() < 1e-12);
        assert_eq!(insert_speed(90.0, 0.015, 20.0, 70.0), 0.0);
    }

    #[test]
    fn accel_limit_scales_the_whole_step() {
        let next = limit_accel(&[0.0; JOINTS], &[1.0, -0.5, 0.0, 0.0, 0.0, 0.2], 0.1);
        assert!(
            (next[0] - 0.1).abs() < 1e-12
                && (next[1] + 0.05).abs() < 1e-12
                && (next[5] - 0.02).abs() < 1e-12
        );
        assert_eq!(
            limit_accel(&[0.0; JOINTS], &[0.05; JOINTS], 0.1),
            [0.05; JOINTS]
        );
    }
}
