//! The thread cell in MuJoCo: five slide axes, the needle on the W carriage, the tissue patch as a mocap body.

use sim::mujoco::{Data, Model, Obj};
use std::path::Path;

/// Axis joint names in the model: X, Y, Z, W, P.
pub const AXIS_JOINTS: [&str; 5] = ["x", "y", "z", "w", "p"];

/// MuJoCo model and state of the cell.
pub struct Cell {
    model: Model,
    data: Data,
    qpos_adr: [usize; 5],
    dof_adr: [usize; 5],
    needle_body: usize,
    tissue: usize,
    tip_home: [f64; 3],
}

impl Cell {
    /// Load `thread_cell.xml` with the given physics step, at the `start` keyframe.
    pub fn load(path: &Path, dt: f64) -> Result<Cell, String> {
        let mut model = Model::from_xml(path)?;
        model.set_timestep(dt);
        let need = |kind, name: &str| model.id(kind, name).ok_or(format!("model has no {name}"));
        let joints: Vec<usize> = AXIS_JOINTS
            .iter()
            .map(|j| need(Obj::Joint, j))
            .collect::<Result<_, _>>()?;
        let key = need(Obj::Key, "start")?;
        let tip = need(Obj::Site, "needle_tip")?;
        let tissue_body = need(Obj::Body, "tissue")?;
        let mut cell = Cell {
            qpos_adr: std::array::from_fn(|i| model.joint_qpos_adr(joints[i])),
            dof_adr: std::array::from_fn(|i| model.joint_dof_adr(joints[i])),
            needle_body: need(Obj::Body, "w_carriage")?,
            tissue: model
                .mocap_index(tissue_body)
                .ok_or("tissue is not a mocap body")?,
            tip_home: [0.0; 3],
            data: Data::new(&model),
            model,
        };
        cell.data.reset_to_key(&cell.model, key);
        cell.data.forward(&cell.model);
        let q = cell.q();
        let xyz = &cell.data.site_xpos()[3 * tip..3 * tip + 3];
        cell.tip_home = [xyz[0] - q[0], xyz[1] - q[1], xyz[2] - q[2] - q[3]];
        Ok(cell)
    }

    /// Axis positions, m.
    pub fn q(&self) -> [f64; 5] {
        self.qpos_adr.map(|a| self.data.qpos()[a])
    }

    /// Axis velocities, m/s.
    pub fn qd(&self) -> [f64; 5] {
        self.dof_adr.map(|a| self.data.qvel()[a])
    }

    /// Needle tip position, m: the axes are aligned with the base frame, so it follows from the axis positions.
    pub fn tip(&self) -> [f64; 3] {
        let q = self.q();
        [
            self.tip_home[0] + q[0],
            self.tip_home[1] + q[1],
            self.tip_home[2] + q[2] + q[3],
        ]
    }

    /// Needle tip velocity, m/s.
    pub fn tip_velocity(&self) -> [f64; 3] {
        let v = self.qd();
        [v[0], v[1], v[2] + v[3]]
    }

    /// Forces that hold each axis against gravity at rest, N.
    pub fn holding_force(&self) -> [f64; 5] {
        self.dof_adr.map(|a| self.data.qfrc_bias()[a])
    }

    /// Lock an axis with a large viscous force (brake), or release it.
    pub fn set_braked(&mut self, axis: usize, braked: bool, free_damping: f64) {
        const BRAKE_DAMPING: f64 = 1.0e5;
        self.model.dof_damping_mut()[self.dof_adr[axis]] =
            if braked { BRAKE_DAMPING } else { free_damping };
    }

    /// Guide damping of an axis as loaded, N s/m.
    pub fn damping(&mut self, axis: usize) -> f64 {
        self.model.dof_damping_mut()[self.dof_adr[axis]]
    }

    /// Advance one physics step with these axis forces (N), the tissue force on the needle (N, up positive)
    /// and the tissue patch displaced to `surface` (m).
    pub fn step(&mut self, force: &[f64; 5], needle_up_n: f64, surface: [f64; 3]) {
        let i = self.tissue;
        self.data.mocap_pos_mut()[3 * i..3 * i + 3].copy_from_slice(&surface);
        self.data.qfrc_applied_mut().fill(0.0);
        self.data.xfrc_applied_mut().fill(0.0);
        for (k, &dof) in self.dof_adr.iter().enumerate() {
            self.data.qfrc_applied_mut()[dof] = force[k];
        }
        let b = self.needle_body;
        let at: [f64; 3] = std::array::from_fn(|k| self.data.xipos()[3 * b + k]);
        self.data
            .apply_force(&self.model, [0.0, 0.0, needle_up_n], at, b);
        self.data.step(&self.model);
    }

    /// Recompute derived quantities of the current state.
    pub fn update_outputs(&mut self) {
        self.data.forward(&self.model);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cell() -> Cell {
        let models = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models");
        Cell::load(&models.join("thread_cell.xml"), 0.0005).unwrap()
    }

    #[test]
    fn tip_starts_a_millimetre_above_the_surface() {
        let c = cell();
        let tip = c.tip();
        assert!(tip[0].abs() < 1e-12 && tip[1].abs() < 1e-12);
        assert!((tip[2] - 0.001).abs() < 1e-9, "{tip:?}");
        let hold = c.holding_force();
        assert!((hold[2] - 0.838 * 9.81).abs() < 0.01, "{hold:?}");
        assert!((hold[3] - 0.038 * 9.81).abs() < 0.001, "{hold:?}");
    }

    #[test]
    fn a_force_moves_its_axis_only() {
        let mut c = cell();
        let hold = c.holding_force();
        for _ in 0..200 {
            let mut f = hold;
            f[0] += 1.0;
            c.step(&f, 0.0, [0.0; 3]);
        }
        let q = c.q();
        assert!(q[0] > 1e-4, "{q:?}");
        assert!(q[1].abs() < 1e-9 && q[3].abs() < 1e-6, "{q:?}");
    }
}
