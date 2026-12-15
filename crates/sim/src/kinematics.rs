//! MuJoCo's forward kinematics of the arm, to check the robot's own kinematics against the model.

use crate::cell::ARM_JOINTS;
use crate::geometry::Pose;
use crate::mujoco::{Data, Model, Obj};
use std::path::Path;

/// Flange and plug tip poses of the model for any joint vector.
pub struct ArmKinematics {
    model: Model,
    data: Data,
    qpos_adr: [usize; 6],
    flange: usize,
    tip: usize,
}

impl ArmKinematics {
    /// Load the cell model (`models/cell.xml`).
    pub fn load(path: &Path) -> Result<ArmKinematics, String> {
        let model = Model::from_xml(path)?;
        let need = |kind, name: &str| model.id(kind, name).ok_or(format!("model has no {name}"));
        let mut qpos_adr = [0; 6];
        for (adr, name) in qpos_adr.iter_mut().zip(ARM_JOINTS) {
            *adr = model.joint_qpos_adr(need(Obj::Joint, name)?);
        }
        Ok(ArmKinematics {
            qpos_adr,
            flange: need(Obj::Site, "flange")?,
            tip: need(Obj::Site, "plug_tip")?,
            data: Data::new(&model),
            model,
        })
    }

    /// Flange pose in the robot base frame at joint angles `q` (rad).
    pub fn flange(&mut self, q: &[f64; 6]) -> Pose {
        self.site(q, self.flange)
    }

    /// Plug tip pose in the robot base frame at joint angles `q` (rad).
    pub fn plug_tip(&mut self, q: &[f64; 6]) -> Pose {
        self.site(q, self.tip)
    }

    fn site(&mut self, q: &[f64; 6], id: usize) -> Pose {
        for (i, &adr) in self.qpos_adr.iter().enumerate() {
            self.data.qpos_mut()[adr] = q[i];
        }
        self.data.kinematics(&self.model);
        Pose {
            position: self.data.site_xpos()[3 * id..3 * id + 3]
                .try_into()
                .unwrap(),
            rotation: self.data.site_xmat()[9 * id..9 * id + 9]
                .try_into()
                .unwrap(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::mat_mul;
    use crate::hardware::default_models;

    #[derive(serde::Deserialize)]
    struct Robot {
        arm: Arm,
        tool: Tool,
    }

    #[derive(serde::Deserialize)]
    struct Arm {
        dh_d: [f64; 6],
        dh_a: [f64; 6],
        dh_alpha: [f64; 6],
    }

    #[derive(serde::Deserialize)]
    struct Tool {
        flange_to_tip_m: [f64; 3],
    }

    fn robot() -> Robot {
        toml::from_str(&std::fs::read_to_string(default_models().join("robot.toml")).unwrap())
            .unwrap()
    }

    /// Standard DH forward kinematics, written out to check the model against robot.toml.
    fn dh_flange(r: &Arm, q: &[f64; 6]) -> Pose {
        let mut pose = Pose {
            position: [0.0; 3],
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        };
        for i in 0..6 {
            let (st, ct) = q[i].sin_cos();
            let (sa, ca) = r.dh_alpha[i].sin_cos();
            let rot = [ct, -st * ca, st * sa, st, ct * ca, -ct * sa, 0.0, sa, ca];
            let p = [r.dh_a[i] * ct, r.dh_a[i] * st, r.dh_d[i]];
            let m = pose.rotation;
            for k in 0..3 {
                pose.position[k] += m[3 * k] * p[0] + m[3 * k + 1] * p[1] + m[3 * k + 2] * p[2];
            }
            pose.rotation = mat_mul(&m, &rot);
        }
        pose
    }

    #[test]
    fn model_matches_the_dh_parameters_and_tool_of_robot_toml() {
        let r = robot();
        let mut k = ArmKinematics::load(&default_models().join("cell.xml")).unwrap();
        let qs = [
            [0.0; 6],
            [0.3, -1.2, 1.9, -0.4, 2.2, -2.9],
            [2.0, -1.7, -0.9, 2.6, -2.7, 3.1],
            [-3.0, 0.5, -2.5, 1.0, 0.1, 1.5],
        ];
        for q in &qs {
            let (mj, dh) = (k.flange(q), dh_flange(&r.arm, q));
            for i in 0..3 {
                assert!((mj.position[i] - dh.position[i]).abs() < 1e-9, "{q:?}");
            }
            for i in 0..9 {
                assert!((mj.rotation[i] - dh.rotation[i]).abs() < 1e-9, "{q:?}");
            }
            let tip = k.plug_tip(q);
            for i in 0..3 {
                let t = r.tool.flange_to_tip_m;
                let expected =
                    dh.position[i] + (0..3).map(|j| dh.rotation[3 * i + j] * t[j]).sum::<f64>();
                assert!((tip.position[i] - expected).abs() < 1e-6, "{q:?}");
            }
            assert!(tip
                .rotation
                .iter()
                .zip(dh.rotation)
                .all(|(a, b)| (a - b).abs() < 1e-6));
        }
    }
}
