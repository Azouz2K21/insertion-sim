//! One UR10e of the cell: DH kinematics at its base pose, inverse kinematics, motion tracking, drives and gripper.

use crate::frames::{error, Move};
use controller::config::{ArmConfig, ToolConfig};
use controller::kinematics::Arm;
use nalgebra::{Isometry3, Matrix6, Vector6};
use serde::Deserialize;
use sim::devices::{ActuatorsConfig, Encoder, Fidelity, FidelityConfig, ForceTorque, JointDrive};
use sim::rng::{SeededRng, Stream};
use std::f64::consts::TAU;

pub const JOINTS: usize = 6;
/// Gripper TCP between the finger pads, along the flange axis, m.
pub const TCP_M: f64 = 0.105;
/// Finger opening when open (each finger's pad face from the centre line), m.
pub const OPEN_M: f64 = 0.045;

/// The parts of `models/robot.toml` the swap arms use: the UR10e DH table, limits, drives and sensors.
#[derive(Debug, Deserialize)]
pub struct RobotToml {
    pub arm: ArmToml,
    pub drives: sim::hardware::DrivesConfig,
    pub encoders: sim::hardware::EncodersConfig,
    pub fidelity: FidelityConfig,
    pub actuators: ActuatorsConfig,
}

#[derive(Clone, Debug, Deserialize)]
pub struct ArmToml {
    pub dh_d: [f64; 6],
    pub dh_a: [f64; 6],
    pub dh_alpha: [f64; 6],
    pub joint_limits_rad: [f64; 6],
    pub max_joint_speed_rad_s: [f64; 6],
}

impl RobotToml {
    pub fn parse(text: &str) -> Result<RobotToml, String> {
        toml::from_str(text).map_err(|e| format!("robot.toml: {e}"))
    }
}

/// Forward and inverse kinematics of one arm in the world frame.
#[derive(Clone, Debug)]
pub struct Kinematics {
    arm: Arm,
    base: Isometry3<f64>,
    limits: [f64; JOINTS],
}

impl Kinematics {
    /// Chain of robot.toml with the gripper TCP, its DH base frame at `base`.
    pub fn new(robot: &ArmToml, base: Isometry3<f64>) -> Kinematics {
        let cfg = ArmConfig {
            dh_d: robot.dh_d,
            dh_a: robot.dh_a,
            dh_alpha: robot.dh_alpha,
            max_joint_speed_rad_s: robot.max_joint_speed_rad_s,
        };
        let tool = ToolConfig {
            flange_to_tip_m: [0.0, 0.0, TCP_M],
            flange_to_tip_quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            payload_mass_kg: 0.0,
        };
        Kinematics {
            arm: Arm::new(&cfg, &tool),
            base,
            limits: robot.joint_limits_rad,
        }
    }

    /// TCP pose in the world.
    pub fn tcp(&self, q: &[f64; JOINTS]) -> Isometry3<f64> {
        self.base * self.arm.tip(q)
    }

    fn rotate(&self, v: &Vector6<f64>, inverse: bool) -> Vector6<f64> {
        let r = if inverse {
            self.base.rotation.inverse()
        } else {
            self.base.rotation
        };
        let (a, b) = (r * v.fixed_rows::<3>(0), r * v.fixed_rows::<3>(3));
        Vector6::new(a.x, a.y, a.z, b.x, b.y, b.z)
    }

    /// Geometric Jacobian at the TCP in the world frame.
    pub fn jacobian(&self, q: &[f64; JOINTS]) -> Matrix6<f64> {
        let mut j = self.arm.jacobian(q);
        for c in 0..JOINTS {
            let col = self.rotate(&j.column(c).into_owned(), false);
            j.set_column(c, &col);
        }
        j
    }

    /// Joint velocities for a world-frame TCP twist: damped least squares, scaled into the speed limits.
    pub fn joint_velocities(
        &self,
        q: &[f64; JOINTS],
        twist: &Vector6<f64>,
        damping: f64,
    ) -> [f64; JOINTS] {
        self.arm
            .joint_velocities(q, &self.rotate(twist, true), damping)
    }

    /// Yoshikawa manipulability, sqrt(det(J J^T)); zero at a singularity.
    pub fn manipulability(&self, q: &[f64; JOINTS]) -> f64 {
        let j = self.jacobian(q);
        (j * j.transpose()).determinant().max(0.0).sqrt()
    }

    /// True if every joint is inside its limit.
    pub fn within_limits(&self, q: &[f64; JOINTS]) -> bool {
        q.iter().zip(self.limits).all(|(a, l)| a.abs() <= l)
    }

    /// Joint angles that put the TCP on `target`, by damped least squares from `seed`.
    pub fn ik(&self, target: &Isometry3<f64>, seed: [f64; JOINTS]) -> Option<[f64; JOINTS]> {
        let mut q = seed;
        for _ in 0..300 {
            let e = error(target, &self.tcp(&q));
            if e.norm() < 1e-10 {
                break;
            }
            let j = self.jacobian(&q);
            let jjt = j * j.transpose() + Matrix6::identity() * 1e-4;
            let dq = j.transpose() * jjt.lu().solve(&e)?;
            let scale = (0.2 / dq.amax()).min(1.0);
            for i in 0..JOINTS {
                q[i] += scale * dq[i];
            }
        }
        let ok = error(target, &self.tcp(&q)).norm() < 1e-8 && self.within_limits(&q);
        ok.then_some(q)
    }
}

/// Tracking and drive settings shared by both arms.
#[derive(Clone, Copy, Debug)]
pub struct Tuning {
    /// TCP pose error to twist, 1/s.
    pub gain_per_s: f64,
    /// Damped least squares lambda.
    pub damping: f64,
    /// Limit on the change of the joint velocity command, rad/s^2.
    pub accel_rad_s2: f64,
}

/// Joint encoders, wrist force/torque sensor and command timing of one arm; at ideal fidelity, true states.
pub struct Sensors {
    fidelity: Fidelity,
    timing: FidelityConfig,
    encoders: Vec<Encoder>,
    counts_per_rad: f64,
    ft: ForceTorque,
    rng: SeededRng,
    /// Physics steps per control period, and those before the new command applies.
    steps: usize,
    delay: usize,
    /// Last wrist reading: force (N) then torque (N m) in the tool frame.
    pub wrench: [f64; 6],
    /// Largest wrist force read so far, N.
    pub peak_force_n: f64,
}

impl Sensors {
    /// Sensors of arm `arm` (0 or 1) for this run seed, `steps` physics steps per control period.
    pub fn new(
        robot: &RobotToml,
        fidelity: Fidelity,
        seed: u64,
        arm: usize,
        steps: usize,
    ) -> Sensors {
        let f = &robot.fidelity;
        let cpr = robot.encoders.counts_per_rev;
        let period_ns = (crate::cell::PERIOD * 1e9).round() as u64;
        Sensors {
            fidelity,
            timing: f.clone(),
            encoders: (0..JOINTS)
                .map(|_| Encoder::new(cpr, f.swap_encoder_noise_counts))
                .collect(),
            counts_per_rad: cpr as f64 / TAU,
            ft: ForceTorque::new(
                f.swap_ft_noise_n,
                u64::from(f.swap_ft_latency_periods) * period_ns,
            ),
            rng: SeededRng::new(seed, [Stream::ArmA, Stream::ArmB][arm]),
            steps,
            delay: 0,
            wrench: [0.0; 6],
            peak_force_n: 0.0,
        }
    }

    /// Physics steps per control period.
    pub fn steps(&self) -> usize {
        self.steps
    }

    /// True when the arm is read through sensor models.
    pub fn modelled(&self) -> bool {
        self.fidelity == Fidelity::High
    }

    /// Joint angles as the controller reads them.
    pub fn joints(&mut self, q: &[f64; JOINTS]) -> [f64; JOINTS] {
        if !self.modelled() {
            return *q;
        }
        std::array::from_fn(|j| {
            let c = self.encoders[j].read(q[j], false, &mut self.rng).counts;
            c as f64 / self.counts_per_rad
        })
    }

    /// Sample the true wrist wrench at `now_ns` and read the sensor's output.
    pub fn sense_wrench(&mut self, now_ns: u64, wrench: [f64; 6]) {
        self.ft.sample(now_ns, wrench, [0.0; 3], &mut self.rng);
        let r = self.ft.reading(now_ns, 0);
        self.wrench = std::array::from_fn(|k| if k < 3 { r.force[k] } else { r.torque[k - 3] });
        let f = r.force.iter().map(|v| v * v).sum::<f64>().sqrt();
        self.peak_force_n = self.peak_force_n.max(f);
    }
}

/// Motion and drives of one arm: tracks a straight-line move with resolved-rate control.
pub struct ArmCtl {
    pub kin: Kinematics,
    drives: Vec<JointDrive>,
    pub sensors: Sensors,
    /// Velocity the drives run on until this period's command applies.
    applied: [f64; JOINTS],
    rated: [f64; JOINTS],
    motion: Option<Move>,
    /// Reference TCP pose now.
    pub reference: Isometry3<f64>,
    /// Joint velocity command, rad/s.
    pub command: [f64; JOINTS],
    /// Last torques, N m.
    pub torque: [f64; JOINTS],
    pub tuning: Tuning,
}

impl ArmCtl {
    /// Arm at rest at `q`, drives preset to the torques that hold it there.
    pub fn new(
        kin: Kinematics,
        robot: &RobotToml,
        q: &[f64; JOINTS],
        holding: [f64; JOINTS],
        tuning: Tuning,
        sensors: Sensors,
    ) -> ArmCtl {
        let fidelity = sensors.fidelity;
        ArmCtl {
            reference: kin.tcp(q),
            kin,
            drives: (0..JOINTS)
                .map(|j| {
                    JointDrive::new(
                        fidelity,
                        j,
                        &robot.drives,
                        &robot.actuators,
                        q[j],
                        holding[j],
                    )
                })
                .collect(),
            sensors,
            applied: [0.0; JOINTS],
            rated: robot.drives.rated_torque_nm,
            motion: None,
            command: [0.0; JOINTS],
            torque: [0.0; JOINTS],
            tuning,
        }
    }

    /// Damping each free joint must carry in MuJoCo (the gear's), N m s/rad.
    pub fn link_damping(&self) -> [f64; JOINTS] {
        std::array::from_fn(|j| self.drives[j].link_damping())
    }

    /// Rated torque of each joint, N m.
    pub fn torque_limit(&self) -> [f64; JOINTS] {
        self.rated
    }

    /// Start a straight-line move from the current reference to `to`.
    pub fn move_to(&mut self, to: Isometry3<f64>, t: f64, speed: f64, turn: f64) {
        self.motion = Some(Move::new(self.reference, to, t, speed, turn));
    }

    /// The move's end pose, or the held pose.
    pub fn goal(&self) -> Isometry3<f64> {
        self.motion.as_ref().map_or(self.reference, |m| m.to)
    }

    /// True when no move is running.
    pub fn idle(&self, t: f64) -> bool {
        self.motion.as_ref().is_none_or(|m| m.finished(t))
    }

    /// Stop where the TCP is now and hold.
    pub fn hold_here(&mut self, q: &[f64; JOINTS]) {
        self.motion = None;
        self.reference = self.kin.tcp(q);
    }

    /// New joint velocity command for this control period.
    pub fn update(&mut self, t: f64, q: &[f64; JOINTS], period: f64) {
        let ff = match &self.motion {
            Some(m) => {
                let (pose, ff) = m.at(t);
                self.reference = pose;
                if m.finished(t) {
                    self.motion = None;
                }
                ff
            }
            None => Vector6::zeros(),
        };
        let twist = ff + error(&self.reference, &self.kin.tcp(q)) * self.tuning.gain_per_s;
        let wanted = self.kin.joint_velocities(q, &twist, self.tuning.damping);
        let step = self.tuning.accel_rad_s2 * period;
        for (c, w) in self.command.iter_mut().zip(wanted) {
            *c += (w - *c).clamp(-step, step);
        }
        let s = &mut self.sensors;
        let dt = period / s.steps as f64;
        s.delay = s.timing.draw_delay(s.fidelity, dt, s.steps, &mut s.rng);
    }

    /// Torques on the links for physics step `step` of the period from their true state, N m.
    pub fn torques(
        &mut self,
        step: usize,
        q: &[f64; JOINTS],
        qd: &[f64; JOINTS],
        dt: f64,
    ) -> [f64; JOINTS] {
        if step == self.sensors.delay {
            self.applied = self.command;
        }
        let mut link = [0.0; JOINTS];
        for j in 0..JOINTS {
            self.drives[j].start_period(true);
            let rng = &mut self.sensors.rng;
            link[j] = self.drives[j].torque(self.applied[j], q[j], qd[j], dt, None, rng);
            self.torque[j] = self.drives[j]
                .actuator()
                .map_or(link[j], |a| a.torque_estimate());
        }
        link
    }

    /// Distance from the TCP to its reference, m.
    pub fn tracking_error(&self, q: &[f64; JOINTS]) -> f64 {
        (self.reference.translation.vector - self.kin.tcp(q).translation.vector).norm()
    }
}

/// Two-finger gripper: fingers close at a set speed and squeeze with at most `force_n` each.
#[derive(Clone, Copy, Debug)]
pub struct Gripper {
    pub closing: bool,
    pub force_n: f64,
}

impl Gripper {
    /// Force on one finger joint (positive opens) at opening `q` (m); the joint's damping limits its speed.
    pub fn force(&self, q: f64) -> f64 {
        let target = if self.closing { 0.0 } else { OPEN_M };
        (4000.0 * (target - q)).clamp(-self.force_n, self.force_n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion, Vector3};

    fn robot() -> RobotToml {
        RobotToml::parse(include_str!("../../../models/robot.toml")).unwrap()
    }

    fn kin() -> Kinematics {
        let base = Isometry3::from_parts(
            Translation3::new(1.85, 0.0, 0.3),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.4),
        );
        Kinematics::new(&robot().arm, base)
    }

    const Q: [f64; 6] = [0.3, -1.2, 1.4, -1.9, -1.5, 0.2];

    #[test]
    fn world_jacobian_matches_finite_differences() {
        let k = kin();
        let j = k.jacobian(&Q);
        for i in 0..JOINTS {
            let mut qh = Q;
            qh[i] += 1e-7;
            let d = error(&k.tcp(&qh), &k.tcp(&Q)) / 1e-7;
            assert!((j.column(i) - d).norm() < 1e-5, "joint {i}");
        }
    }

    #[test]
    fn ik_returns_to_a_known_pose() {
        let k = kin();
        let target = k.tcp(&Q);
        let seed = Q.map(|a| a + 0.2);
        let q = k.ik(&target, seed).unwrap();
        assert!(error(&target, &k.tcp(&q)).norm() < 1e-8);
    }

    #[test]
    fn world_twist_gives_that_tcp_motion() {
        let k = kin();
        let twist = Vector6::new(0.02, -0.01, 0.03, 0.0, 0.05, 0.0);
        let qd = k.joint_velocities(&Q, &twist, 1e-4);
        assert!((k.jacobian(&Q) * Vector6::from(qd) - twist).norm() < 1e-4);
    }

    #[test]
    fn gripper_closes_slowly_and_squeezes_with_its_force() {
        let g = Gripper {
            closing: true,
            force_n: 40.0,
        };
        assert_eq!(g.force(0.02), -40.0);
        let open = Gripper {
            closing: false,
            force_n: 40.0,
        };
        assert_eq!(open.force(0.02), 40.0);
        assert!(open.force(OPEN_M).abs() < 1e-9);
    }
}
