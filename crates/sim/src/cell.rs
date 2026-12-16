//! The physical cell in MuJoCo: arm, payload, socket on its sprung carrier, and the connector's sliding force.

use crate::geometry::{add_scaled, dot, mat_to_quat, norm, sub, Pose};
use crate::mujoco::{Data, Model, Obj};
use std::f64::consts::TAU;
use std::path::Path;

/// Arm joint names in the model, base to wrist.
pub const ARM_JOINTS: [&str; 6] = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
];

/// Sliding force of the fully mated connector contacts, N (4 x 5.5 N power, 12 N signal and pre-charge).
pub const F_MATE: f64 = 34.0;
/// Distance to the seat at which the power contacts start to slide, m.
pub const MATE_DEPTH: f64 = 0.020;
/// Distance to the seat at which the long pre-charge pin starts to slide, m.
pub const PRE_DEPTH: f64 = 0.026;
/// Speed over which the sliding force builds up from zero, m/s (smooth Coulomb friction).
pub const V_SMOOTH: f64 = 0.002;
/// Contact priority that marks the rail surfaces of the payload and the socket in the model.
pub const RAIL_PRIORITY: i32 = 1;

/// Connector sliding force on the payload along the socket axis (into the socket positive).
///
/// `to_seat` is the plug tip's distance to the seat (m), `speed_in` its speed into the socket relative to it (m/s).
pub fn connector_force(to_seat: f64, speed_in: f64) -> f64 {
    if to_seat > PRE_DEPTH {
        return 0.0;
    }
    let share = 0.15 + 0.85 * ((MATE_DEPTH - to_seat) / 0.003).clamp(0.0, 1.0);
    -F_MATE * share * (speed_in / V_SMOOTH).tanh()
}

/// One sine component of the carrier motion, in SI units.
#[derive(Clone, Copy, Debug)]
pub struct Sine {
    pub axis: [f64; 3],
    pub amplitude_m: f64,
    pub frequency_hz: f64,
    pub phase_rad: f64,
}

/// MuJoCo model and state of the cell with the ids the sim uses.
pub struct Cell {
    model: Model,
    data: Data,
    qpos_adr: [usize; 6],
    dof_adr: [usize; 6],
    payload: usize,
    plug: usize,
    tip: usize,
    mouth: usize,
    seat: usize,
    anchor: usize,
    ft_adr: [usize; 2],
    socket_rest: Pose,
    motion: Vec<Sine>,
    connector_n: f64,
    free_damping: [f64; 6],
}

impl Cell {
    /// Load `cell.xml` with the given physics step, at the `start` keyframe.
    pub fn load(path: &Path, dt: f64) -> Result<Cell, String> {
        let mut model = Model::from_xml(path)?;
        model.set_timestep(dt);
        let need = |kind, name: &str| model.id(kind, name).ok_or(format!("model has no {name}"));
        let joints: Vec<usize> = ARM_JOINTS
            .iter()
            .map(|j| need(Obj::Joint, j))
            .collect::<Result<_, _>>()?;
        let anchor_body = need(Obj::Body, "anchor")?;
        let key = need(Obj::Key, "start")?;
        let mut cell = Cell {
            qpos_adr: std::array::from_fn(|i| model.joint_qpos_adr(joints[i])),
            dof_adr: std::array::from_fn(|i| model.joint_dof_adr(joints[i])),
            payload: need(Obj::Body, "payload")?,
            plug: need(Obj::Body, "plug")?,
            tip: need(Obj::Site, "plug_tip")?,
            mouth: need(Obj::Site, "socket_mouth")?,
            seat: need(Obj::Site, "socket_seat")?,
            anchor: model
                .mocap_index(anchor_body)
                .ok_or("anchor is not a mocap body")?,
            ft_adr: [
                model.sensor_adr(need(Obj::Sensor, "ft_force")?),
                model.sensor_adr(need(Obj::Sensor, "ft_torque")?),
            ],
            socket_rest: Pose {
                position: [0.0; 3],
                rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            },
            motion: Vec::new(),
            connector_n: 0.0,
            free_damping: [0.0; 6],
            data: Data::new(&model),
            model,
        };
        cell.set_debris(false);
        cell.data.reset_to_key(&cell.model, key);
        cell.data.forward(&cell.model);
        cell.socket_rest = cell.socket();
        Ok(cell)
    }

    /// Set the sliding friction of every rail surface.
    pub fn set_rail_friction(&mut self, mu: f64) {
        let rails: Vec<usize> = (0..self.model.geom_priority().len())
            .filter(|&g| self.model.geom_priority()[g] == RAIL_PRIORITY)
            .collect();
        let friction = self.model.geom_friction_mut();
        for g in rails {
            friction[3 * g] = mu;
        }
    }

    /// Put the soft foreign object in the socket (it collides with the payload) or take it out.
    pub fn set_debris(&mut self, present: bool) {
        if let Some(g) = self.model.id(Obj::Geom, "debris") {
            self.model.geom_contype_mut()[g] = i32::from(present);
        }
    }

    /// Put the arm at a joint vector, at rest.
    pub fn set_arm(&mut self, q: &[f64; 6]) {
        for (i, &adr) in self.qpos_adr.iter().enumerate() {
            self.data.qpos_mut()[adr] = q[i];
        }
        self.data.forward(&self.model);
    }

    /// Socket mouth pose with the carrier at rest (the anchor sits there), and the carrier motion around it.
    pub fn set_socket(&mut self, rest: Pose, motion: Vec<Sine>) {
        self.socket_rest = rest;
        self.motion = motion;
        self.move_anchor(0.0);
        self.data.forward(&self.model);
    }

    /// Hand the rotor inertia to actuator models (armature off) and give each free joint its gear damping, N m s/rad.
    pub fn use_actuators(&mut self, damping: [f64; 6]) {
        for (j, &dof) in self.dof_adr.iter().enumerate() {
            self.model.dof_armature_mut()[dof] = 0.0;
            self.model.dof_damping_mut()[dof] = damping[j];
        }
        self.free_damping = damping;
    }

    /// Lock a joint with a large viscous torque (brake or seized gear), or release it.
    pub fn set_joint_locked(&mut self, joint: usize, locked: bool) {
        const LOCK_DAMPING: f64 = 1.0e5;
        self.model.dof_damping_mut()[self.dof_adr[joint]] = if locked {
            LOCK_DAMPING
        } else {
            self.free_damping[joint]
        };
    }

    /// Advance one physics step at time `t` (s) with these arm joint torques (N m).
    pub fn step(&mut self, t: f64, torque: &[f64; 6]) {
        self.move_anchor(t);
        self.data.qfrc_applied_mut().fill(0.0);
        self.data.xfrc_applied_mut().fill(0.0);
        for (i, &dof) in self.dof_adr.iter().enumerate() {
            self.data.qfrc_applied_mut()[dof] = torque[i];
        }
        let axis = self.socket().axis(2);
        let tip = self.site(self.tip).position;
        // Contacts slide with the tip's speed relative to the socket, which moves on its sprung carrier.
        let relative = sub(
            self.data.site_linear_velocity(&self.model, self.tip),
            self.data.site_linear_velocity(&self.model, self.seat),
        );
        let speed_in = dot(relative, axis);
        self.connector_n = connector_force(self.to_seat(), speed_in);
        if self.connector_n != 0.0 {
            let f = axis.map(|a| a * self.connector_n);
            self.data.apply_force(&self.model, f, tip, self.payload);
            self.data
                .apply_force(&self.model, f.map(|c| -c), tip, self.plug);
        }
        self.data.step(&self.model);
    }

    /// Recompute sensors, poses and contacts for the current state (a step leaves them one step behind).
    pub fn update_outputs(&mut self) {
        self.data.forward(&self.model);
    }

    fn move_anchor(&mut self, t: f64) {
        let mut p = self.socket_rest.position;
        for s in &self.motion {
            p = add_scaled(
                p,
                s.amplitude_m * (TAU * s.frequency_hz * t + s.phase_rad).sin(),
                s.axis,
            );
        }
        let quat = mat_to_quat(&self.socket_rest.rotation);
        let i = self.anchor;
        self.data.mocap_pos_mut()[3 * i..3 * i + 3].copy_from_slice(&p);
        self.data.mocap_quat_mut()[4 * i..4 * i + 4].copy_from_slice(&quat);
    }

    fn site(&self, id: usize) -> Pose {
        Pose {
            position: self.data.site_xpos()[3 * id..3 * id + 3]
                .try_into()
                .unwrap(),
            rotation: self.data.site_xmat()[9 * id..9 * id + 9]
                .try_into()
                .unwrap(),
        }
    }

    /// Arm joint angles, rad.
    pub fn q(&self) -> [f64; 6] {
        self.qpos_adr.map(|a| self.data.qpos()[a])
    }

    /// Arm joint velocities, rad/s.
    pub fn qd(&self) -> [f64; 6] {
        self.dof_adr.map(|a| self.data.qvel()[a])
    }

    /// Joint torques that hold the arm against gravity in its current state, N m.
    pub fn holding_torque(&self) -> [f64; 6] {
        self.dof_adr.map(|a| self.data.qfrc_bias()[a])
    }

    /// Wrist force/torque sensor reading: force (N) then torque (N m) in the sensor frame.
    pub fn wrench(&self) -> [f64; 6] {
        let s = self.data.sensordata();
        let [f, t] = self.ft_adr;
        [s[f], s[f + 1], s[f + 2], s[t], s[t + 1], s[t + 2]]
    }

    /// Plug tip pose (the tool point).
    pub fn tip(&self) -> Pose {
        self.site(self.tip)
    }

    /// Socket mouth pose; its z axis points into the socket.
    pub fn socket(&self) -> Pose {
        self.site(self.mouth)
    }

    /// Plug tip distance to the seat along the socket axis, m (negative past the seat).
    pub fn to_seat(&self) -> f64 {
        dot(
            sub(self.site(self.seat).position, self.tip().position),
            self.socket().axis(2),
        )
    }

    /// Insertion depth at which the plug is seated, m.
    pub fn seat_depth(&self) -> f64 {
        dot(
            sub(self.site(self.seat).position, self.socket().position),
            self.socket().axis(2),
        )
    }

    /// Plug tip depth past the socket mouth along the socket axis, m.
    pub fn insertion_depth(&self) -> f64 {
        dot(
            sub(self.tip().position, self.socket().position),
            self.socket().axis(2),
        )
    }

    /// Contact force on the payload (contacts and connector), split into push along the socket axis and lateral, N.
    pub fn payload_force(&self) -> (f64, f64) {
        let axis = self.socket().axis(2);
        let mut f = axis.map(|a| a * self.connector_n);
        let body = self.model.geom_body();
        for i in 0..self.data.ncon() {
            let [g0, g1] = self
                .data
                .contact_geoms(i)
                .map(|g| body[g as usize] as usize == self.payload);
            if g0 != g1 {
                let sign = if g1 { 1.0 } else { -1.0 };
                f = add_scaled(f, sign, self.data.contact_force_world(&self.model, i));
            }
        }
        let along = dot(f, axis);
        (-along, norm(add_scaled(f, -along, axis)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hardware::default_models;

    fn cell() -> Cell {
        Cell::load(
            &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/cell.xml"),
            0.0005,
        )
        .unwrap()
    }

    #[test]
    fn connector_force_profile() {
        assert_eq!(connector_force(0.03, 0.1), 0.0);
        assert!((connector_force(0.022, 1.0) + 0.15 * F_MATE).abs() < 1e-9);
        assert!((connector_force(0.0, 1.0) + F_MATE).abs() < 1e-9);
        assert!((connector_force(0.0, -1.0) - F_MATE).abs() < 1e-9);
        assert_eq!(connector_force(0.0, 0.0), 0.0);
    }

    #[test]
    fn start_pose_is_in_front_of_the_socket() {
        let c = cell();
        let rest = c.socket();
        let d = sub(c.tip().position, rest.position);
        assert!((dot(d, rest.axis(2)) + 0.20).abs() < 1e-5, "{d:?}");
        assert!((dot(d, rest.axis(1)) + 0.10).abs() < 1e-5, "{d:?}");
        assert!((c.to_seat() - c.seat_depth() - 0.20).abs() < 1e-5);
        assert!((c.insertion_depth() + 0.20).abs() < 1e-5);
    }

    #[test]
    fn seat_depth_of_robot_toml_is_the_model_seat() {
        let text = std::fs::read_to_string(default_models().join("robot.toml")).unwrap();
        let robot: toml::Table = text.parse().unwrap();
        let seat = robot["socket"]["seat_depth_m"].as_float().unwrap();
        assert!(
            (cell().seat_depth() - seat).abs() < 1e-9,
            "{}",
            cell().seat_depth()
        );
    }

    #[test]
    fn debris_collides_only_when_asked() {
        let mut c = cell();
        let g = c.model.id(Obj::Geom, "debris").unwrap();
        assert_eq!(c.model.geom_contype_mut()[g], 0);
        c.set_debris(true);
        assert_eq!(c.model.geom_contype_mut()[g], 1);
    }

    #[test]
    fn anchor_follows_the_motion() {
        let mut c = cell();
        let rest = c.socket();
        let sine = Sine {
            axis: [0.0, 0.0, 1.0],
            amplitude_m: 0.002,
            frequency_hz: 0.25,
            phase_rad: 0.0,
        };
        c.set_socket(rest, vec![sine]);
        let q = c.q();
        for k in 0..2000 {
            c.step(k as f64 * 0.0005, &c.holding_torque());
        }
        let dz = c.socket().position[2] - rest.position[2];
        let expected = 0.002 * (TAU * 0.25 * 2000.0 * 0.0005).sin();
        assert!((dz - expected).abs() < 2e-4, "{dz} {expected}");
        assert!(c.q().iter().zip(q).all(|(a, b)| (a - b).abs() < 0.05));
    }

    #[test]
    fn rail_friction_reaches_rail_geoms_only() {
        let mut c = cell();
        c.set_rail_friction(0.33);
        let pri = c.model.geom_priority().to_vec();
        let fr = c.model.geom_friction_mut().to_vec();
        assert!(pri.iter().filter(|&&p| p == RAIL_PRIORITY).count() >= 10);
        for (g, p) in pri.iter().enumerate() {
            assert_eq!(fr[3 * g] == 0.33, *p == RAIL_PRIORITY, "geom {g}");
        }
    }

    #[test]
    fn locked_joint_barely_moves_under_its_rated_torque() {
        let mut c = cell();
        c.set_joint_locked(5, true);
        let q5 = c.q()[5];
        let mut tau = [0.0; 6];
        tau[5] = 56.0;
        for k in 0..200 {
            let mut hold = c.holding_torque();
            hold[5] = tau[5];
            c.step(k as f64 * 0.0005, &hold);
        }
        assert!((c.q()[5] - q5).abs() < 1e-3);
    }

    #[test]
    fn wrench_is_the_force_the_arm_applies_to_the_tool() {
        let mut c = cell();
        c.step(0.0, &c.holding_torque());
        let (w, r) = (c.wrench(), c.tip().rotation);
        let up: f64 = (0..3).map(|j| r[6 + j] * w[j]).sum();
        assert!((up - 6.33 * 9.81).abs() < 0.5, "{up}");
    }

    #[test]
    fn held_payload_feels_only_its_weight() {
        let mut c = cell();
        c.step(0.0, &c.holding_torque());
        let (push, side) = c.payload_force();
        assert_eq!((push, side), (0.0, 0.0));
        let weight = norm(c.wrench()[..3].try_into().unwrap());
        assert!((weight - 6.33 * 9.81).abs() < 0.5, "{weight}");
    }
}
