//! UR10e forward kinematics, geometric Jacobian and resolved-rate motion (damped least squares).

use crate::config::{ArmConfig, ToolConfig};
use hal::JOINTS;
use nalgebra::{Isometry3, Matrix6, Quaternion, Translation3, UnitQuaternion, Vector3, Vector6};

/// The arm's kinematic chain from the base to the plug tip.
#[derive(Clone, Debug)]
pub struct Arm {
    d: [f64; JOINTS],
    a: [f64; JOINTS],
    alpha: [f64; JOINTS],
    flange_to_tip: Isometry3<f64>,
    max_speed: [f64; JOINTS],
}

impl Arm {
    /// Chain from the DH table and the tool transform.
    pub fn new(arm: &ArmConfig, tool: &ToolConfig) -> Self {
        let [w, x, y, z] = tool.flange_to_tip_quat_wxyz;
        let rotation = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z));
        let [tx, ty, tz] = tool.flange_to_tip_m;
        Arm {
            d: arm.dh_d,
            a: arm.dh_a,
            alpha: arm.dh_alpha,
            flange_to_tip: Isometry3::from_parts(Translation3::new(tx, ty, tz), rotation),
            max_speed: arm.max_joint_speed_rad_s,
        }
    }

    /// Flange-to-tip transform.
    pub fn flange_to_tip(&self) -> &Isometry3<f64> {
        &self.flange_to_tip
    }

    /// Frame of each joint axis (index i: joint i turns about its z axis) and the flange last.
    fn frames(&self, q: &[f64; JOINTS]) -> [Isometry3<f64>; JOINTS + 1] {
        let mut frames = [Isometry3::identity(); JOINTS + 1];
        for i in 0..JOINTS {
            // Standard DH: rotate theta about z, move d along z and a along the new x, rotate alpha about x.
            let (s, c) = q[i].sin_cos();
            let link = Isometry3::from_parts(
                Translation3::new(self.a[i] * c, self.a[i] * s, self.d[i]),
                UnitQuaternion::from_axis_angle(&Vector3::z_axis(), q[i])
                    * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), self.alpha[i]),
            );
            frames[i + 1] = frames[i] * link;
        }
        frames
    }

    /// Base-to-flange pose.
    pub fn flange(&self, q: &[f64; JOINTS]) -> Isometry3<f64> {
        self.frames(q)[JOINTS]
    }

    /// Base-to-plug-tip pose.
    pub fn tip(&self, q: &[f64; JOINTS]) -> Isometry3<f64> {
        self.flange(q) * self.flange_to_tip
    }

    /// Geometric Jacobian at the plug tip in the base frame: rows are linear then angular velocity.
    pub fn jacobian(&self, q: &[f64; JOINTS]) -> Matrix6<f64> {
        let frames = self.frames(q);
        let tip = (frames[JOINTS] * self.flange_to_tip).translation.vector;
        let mut j = Matrix6::zeros();
        for (i, frame) in frames.iter().take(JOINTS).enumerate() {
            let z = frame.rotation * Vector3::z();
            let linear = z.cross(&(tip - frame.translation.vector));
            j.fixed_view_mut::<3, 1>(0, i).copy_from(&linear);
            j.fixed_view_mut::<3, 1>(3, i).copy_from(&z);
        }
        j
    }

    /// Joint velocities for a tip twist (linear, angular) by damped least squares, scaled into the joint speed limits.
    pub fn joint_velocities(
        &self,
        q: &[f64; JOINTS],
        twist: &Vector6<f64>,
        damping: f64,
    ) -> [f64; JOINTS] {
        let j = self.jacobian(q);
        let jjt = j * j.transpose() + Matrix6::identity() * damping * damping;
        let y = jjt.lu().solve(twist).unwrap_or_else(Vector6::zeros);
        let qd = j.transpose() * y;
        let worst = (0..JOINTS)
            .map(|i| qd[i].abs() / self.max_speed[i])
            .fold(1.0, f64::max);
        std::array::from_fn(|i| qd[i] / worst)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::test_config;
    use std::f64::consts::FRAC_PI_2;

    fn arm() -> Arm {
        let config = test_config();
        Arm::new(&config.arm, config.tool.as_ref().unwrap())
    }

    fn assert_near(a: Vector3<f64>, b: Vector3<f64>, tol: f64) {
        assert!((a - b).norm() < tol, "{a:?} != {b:?}");
    }

    const POSES: [[f64; JOINTS]; 3] = [
        [0.3, -1.2, 1.4, -1.9, -1.5, 0.2],
        [-0.7, -2.0, 0.9, -0.5, 1.1, -2.3],
        [1.9, -0.6, 2.2, 0.4, -0.8, 1.0],
    ];

    #[test]
    fn zero_pose_is_the_stretched_arm() {
        let flange = arm().flange(&[0.0; JOINTS]);
        assert_near(
            flange.translation.vector,
            Vector3::new(-1.18425, -0.2907, 0.06085),
            1e-9,
        );
        assert_near(flange.rotation * Vector3::z(), -Vector3::y(), 1e-9);
    }

    #[test]
    fn shoulder_up_pose() {
        let flange = arm().flange(&[0.0, -FRAC_PI_2, 0.0, 0.0, 0.0, 0.0]);
        assert_near(
            flange.translation.vector,
            Vector3::new(-0.11985, -0.2907, 1.36495),
            1e-9,
        );
    }

    #[test]
    fn base_joint_turns_the_arm_about_z() {
        let flange = arm().flange(&[FRAC_PI_2, 0.0, 0.0, 0.0, 0.0, 0.0]);
        assert_near(
            flange.translation.vector,
            Vector3::new(0.2907, -1.18425, 0.06085),
            1e-9,
        );
    }

    #[test]
    fn tip_is_the_tool_offset_along_the_flange_z_axis() {
        let tip = arm().tip(&[0.0; JOINTS]);
        assert_near(
            tip.translation.vector,
            Vector3::new(-1.18425, -0.3907, 0.06085),
            1e-9,
        );
    }

    #[test]
    fn jacobian_matches_finite_differences() {
        let arm = arm();
        let h = 1e-6;
        for q in POSES {
            let j = arm.jacobian(&q);
            let tip = arm.tip(&q);
            for i in 0..JOINTS {
                let mut qh = q;
                qh[i] += h;
                let tip_h = arm.tip(&qh);
                let linear = (tip_h.translation.vector - tip.translation.vector) / h;
                let angular = (tip_h.rotation * tip.rotation.inverse()).scaled_axis() / h;
                assert_near(j.fixed_view::<3, 1>(0, i).into(), linear, 1e-5);
                assert_near(j.fixed_view::<3, 1>(3, i).into(), angular, 1e-5);
            }
        }
    }

    #[test]
    fn joint_velocities_produce_the_twist() {
        let arm = arm();
        let twist = Vector6::new(0.05, -0.02, 0.03, 0.1, 0.0, -0.05);
        for q in POSES {
            let qd = arm.joint_velocities(&q, &twist, 1e-4);
            assert!((arm.jacobian(&q) * Vector6::from(qd) - twist).norm() < 1e-4);
        }
    }

    #[test]
    fn joint_velocities_keep_the_speed_limits_and_the_direction() {
        let arm = arm();
        let q = POSES[0];
        let slow = arm.joint_velocities(&q, &Vector6::new(0.01, 0.0, 0.0, 0.0, 0.0, 0.0), 1e-4);
        let fast = arm.joint_velocities(&q, &Vector6::new(100.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1e-4);
        let limits = test_config().arm.max_joint_speed_rad_s;
        let worst = (0..JOINTS)
            .map(|i| fast[i].abs() / limits[i])
            .fold(0.0, f64::max);
        assert!((worst - 1.0).abs() < 1e-9);
        let ratio = fast[0] / slow[0];
        assert!((0..JOINTS).all(|i| (fast[i] - ratio * slow[i]).abs() < 1e-9));
    }
}
