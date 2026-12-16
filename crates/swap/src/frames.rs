//! Poses in the world frame and smooth straight-line motion between them.

use nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3, Vector6};

/// World pose from a MuJoCo position and row-major rotation matrix.
pub fn pose(position: &[f64], xmat: &[f64]) -> Isometry3<f64> {
    let m = Matrix3::from_row_slice(&xmat[..9]);
    let r = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(m));
    Isometry3::from_parts(Translation3::new(position[0], position[1], position[2]), r)
}

/// Twist that moves `from` onto `to`: position difference then rotation vector, world frame.
pub fn error(to: &Isometry3<f64>, from: &Isometry3<f64>) -> Vector6<f64> {
    let dp = to.translation.vector - from.translation.vector;
    let dr = (to.rotation * from.rotation.inverse()).scaled_axis();
    Vector6::new(dp.x, dp.y, dp.z, dr.x, dr.y, dr.z)
}

/// Pose shifted by a world-frame offset.
pub fn shifted(p: &Isometry3<f64>, offset: Vector3<f64>) -> Isometry3<f64> {
    Isometry3::from_parts(
        Translation3::from(p.translation.vector + offset),
        p.rotation,
    )
}

/// Minimum-jerk profile: progress (0 to 1) and its rate per unit of normalised time.
pub fn min_jerk(tau: f64) -> (f64, f64) {
    let t = tau.clamp(0.0, 1.0);
    let s = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
    let ds = 30.0 * t * t * (1.0 - t) * (1.0 - t);
    (s, ds)
}

/// A straight-line move with a minimum-jerk speed profile, rotation by slerp.
#[derive(Clone, Debug)]
pub struct Move {
    pub from: Isometry3<f64>,
    pub to: Isometry3<f64>,
    pub start: f64,
    pub duration: f64,
}

impl Move {
    /// Move taking long enough that neither the speed nor the turn rate exceeds its cap (peak of min-jerk: 1.875 x mean).
    pub fn new(
        from: Isometry3<f64>,
        to: Isometry3<f64>,
        start: f64,
        speed: f64,
        turn: f64,
    ) -> Move {
        let e = error(&to, &from);
        let linear = e.fixed_rows::<3>(0).norm() / speed;
        let angular = e.fixed_rows::<3>(3).norm() / turn;
        let duration = (1.875 * linear.max(angular)).max(0.05);
        Move {
            from,
            to,
            start,
            duration,
        }
    }

    /// Reference pose and feed-forward twist at time `t`.
    pub fn at(&self, t: f64) -> (Isometry3<f64>, Vector6<f64>) {
        let (s, ds) = min_jerk((t - self.start) / self.duration);
        let e = error(&self.to, &self.from);
        let p = self.from.translation.vector + e.fixed_rows::<3>(0) * s;
        let r = self.from.rotation.slerp(&self.to.rotation, s);
        let ff = e * (ds / self.duration);
        (Isometry3::from_parts(Translation3::from(p), r), ff)
    }

    /// True once the reference has reached the end.
    pub fn finished(&self, t: f64) -> bool {
        t >= self.start + self.duration
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn min_jerk_starts_and_ends_at_rest() {
        assert_eq!(min_jerk(0.0), (0.0, 0.0));
        assert_eq!(min_jerk(1.0), (1.0, 0.0));
        let (s, ds) = min_jerk(0.5);
        assert!((s - 0.5).abs() < 1e-12 && (ds - 1.875).abs() < 1e-12);
    }

    #[test]
    fn move_respects_the_speed_cap_and_ends_on_target() {
        let a = Isometry3::translation(0.0, 0.0, 0.0);
        let b = Isometry3::from_parts(
            Translation3::new(0.3, 0.4, 0.0),
            UnitQuaternion::from_euler_angles(0.0, 0.0, 0.2),
        );
        let m = Move::new(a, b, 1.0, 0.25, 0.5);
        assert!((m.duration - 1.875 * 0.5 / 0.25).abs() < 1e-12);
        let peak = (0..=100)
            .map(|k| {
                m.at(1.0 + m.duration * k as f64 / 100.0)
                    .1
                    .fixed_rows::<3>(0)
                    .norm()
            })
            .fold(0.0, f64::max);
        assert!(peak <= 0.25 + 1e-9, "{peak}");
        let (end, ff) = m.at(1.0 + m.duration);
        assert!(error(&b, &end).norm() < 1e-12 && ff.norm() < 1e-12);
    }

    #[test]
    fn pose_reads_mujoco_layout() {
        let p = pose(
            &[1.0, 2.0, 3.0],
            &[0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        );
        let x = p.rotation * Vector3::x();
        assert!((x - Vector3::y()).norm() < 1e-12);
        assert_eq!(p.translation.vector, Vector3::new(1.0, 2.0, 3.0));
    }
}
