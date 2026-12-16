//! The swap cell in MuJoCo (`models/swap_cell.xml`): ids, forces in, poses and contacts out.

use crate::arm::JOINTS;
use crate::frames::pose;
use nalgebra::{Isometry3, Vector3};
use sim::mujoco::{Data, Model, Obj, EQ_DATA};
use std::path::Path;

pub const A: usize = 0;
pub const B: usize = 1;
/// Id of something the model does not have (the high-fidelity cell has no welds).
pub const NONE: usize = usize::MAX;
/// Tooth centre on the button body, m.
const TOOTH: [f64; 3] = [0.021, 0.0, 0.0205];
/// Full button travel, m.
pub const BUTTON_TRAVEL: f64 = 0.006;
const ARM_JOINTS: [&str; JOINTS] = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
];
const ARM_BODIES: [&str; 10] = [
    "base",
    "shoulder_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_1_link",
    "wrist_2_link",
    "wrist_3_link",
    "tool",
    "finger_l",
    "finger_r",
];
const PREFIX: [&str; 2] = ["a_", "b_"];

/// What a body belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cat {
    Env,
    Arm(usize),
    Drone,
    Battery(usize),
    Button(usize),
}

/// Contact facts of one physics step.
#[derive(Clone, Debug, Default)]
pub struct Contacts {
    /// Contacts between arm A and arm B that touch (distance below zero).
    pub arm_touch: usize,
    /// Largest single contact force on the drone, N.
    pub drone_max_n: f64,
    /// Total contact force from the stations on the drone, N.
    pub drone_env_n: f64,
    /// Total contact force on each battery's button, N.
    pub button_n: [f64; 2],
    /// What each finger pad (left, right) of each arm touches.
    pub pads: [[Option<Cat>; 2]; 2],
    /// Total contact force on the finger pads of each arm, N.
    pub grip_n: [f64; 2],
    /// Total contact force from the stations on each battery, N.
    pub battery_env_n: [f64; 2],
    /// Normal force on each arm's pads, N.
    pub pad_normal_n: [f64; 2],
    /// Friction force each arm's pads carry (sum of magnitudes), N.
    pub pad_friction_n: [f64; 2],
    /// Most friction each arm's pads could carry at their normal forces, N.
    pub pad_capacity_n: [f64; 2],
    /// Normal force between each battery and the rack's charger contacts, N.
    pub charger_n: [f64; 2],
    /// Total contact force between each battery and the drone, N.
    pub battery_drone_n: [f64; 2],
}

struct ArmIds {
    qpos: [usize; JOINTS],
    dof: [usize; JOINTS],
    finger_qpos: [usize; 2],
    finger_dof: [usize; 2],
    pads: [usize; 2],
    tool: usize,
    mount: usize,
}

/// Forces applied in one physics step.
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    pub torque: [[f64; JOINTS]; 2],
    /// Force on each finger joint (left, right) of each arm, N, positive opens.
    pub finger: [[f64; 2]; 2],
    /// Rotor thrusts, N.
    pub thrust: [f64; 4],
}

/// MuJoCo model and state of the swap cell.
pub struct World {
    pub model: Model,
    pub data: Data,
    arms: [ArmIds; 2],
    pub drone: usize,
    drone_qpos: usize,
    drone_dof: usize,
    pub battery: [usize; 2],
    battery_qpos: [usize; 2],
    battery_dof: [usize; 2],
    button_qpos: [usize; 2],
    button: [usize; 2],
    pub grasp_a: usize,
    pub grasp_b: [usize; 2],
    pub latch: [usize; 2],
    rotors: [usize; 4],
    bay_seat: usize,
    cat: Vec<Cat>,
    pad_friction: [f64; 2],
    free_damping: [[f64; JOINTS]; 2],
    /// Charger contact geom of each rack slot (NONE in the ideal cell).
    charger: [usize; 2],
    button_joint: [usize; 2],
}

fn find(model: &Model, kind: Obj, name: &str) -> Result<usize, String> {
    model
        .id(kind, name)
        .ok_or(format!("swap cell has no {name}"))
}

fn find_or_none(model: &Model, kind: Obj, name: &str) -> usize {
    model.id(kind, name).unwrap_or(NONE)
}

impl World {
    /// Physics step, s.
    pub fn dt(&self) -> f64 {
        self.model.timestep()
    }

    /// Change the physics step, s.
    pub fn set_dt(&mut self, dt: f64) {
        self.model.set_timestep(dt);
    }

    /// Load the cell at its reference pose.
    pub fn load(path: &Path) -> Result<World, String> {
        let model = Model::from_xml(path)?;
        let id = |kind, name: &str| find(&model, kind, name);
        let joint = |name: &str| -> Result<(usize, usize), String> {
            let j = find(&model, Obj::Joint, name)?;
            Ok((model.joint_qpos_adr(j), model.joint_dof_adr(j)))
        };
        let mut arms = Vec::new();
        let mut cat = vec![Cat::Env; model.body_mass().len()];
        for (k, p) in PREFIX.iter().enumerate() {
            let mut qpos = [0; JOINTS];
            let mut dof = [0; JOINTS];
            for (i, name) in ARM_JOINTS.iter().enumerate() {
                (qpos[i], dof[i]) = joint(&format!("{p}{name}"))?;
            }
            let (l, r) = (
                joint(&format!("{p}finger_l"))?,
                joint(&format!("{p}finger_r"))?,
            );
            for b in ARM_BODIES {
                cat[id(Obj::Body, &format!("{p}{b}"))?] = Cat::Arm(k);
            }
            arms.push(ArmIds {
                qpos,
                dof,
                finger_qpos: [l.0, r.0],
                finger_dof: [l.1, r.1],
                pads: [
                    id(Obj::Geom, &format!("{p}pad_l"))?,
                    id(Obj::Geom, &format!("{p}pad_r"))?,
                ],
                tool: id(Obj::Body, &format!("{p}tool"))?,
                mount: id(Obj::Body, &format!("{p}mount"))?,
            });
        }
        let drone = id(Obj::Body, "drone")?;
        cat[drone] = Cat::Drone;
        let mut battery = [0; 2];
        let mut battery_qpos = [0; 2];
        let mut battery_dof = [0; 2];
        let mut button_qpos = [0; 2];
        let mut button = [0; 2];
        let mut button_joint = [0; 2];
        for k in 0..2 {
            battery[k] = id(Obj::Body, &format!("battery_{}", k + 1))?;
            cat[battery[k]] = Cat::Battery(k);
            button[k] = id(Obj::Body, &format!("button_{}", k + 1))?;
            cat[button[k]] = Cat::Button(k);
            (battery_qpos[k], battery_dof[k]) = joint(&format!("battery_{}", k + 1))?;
            button_qpos[k] = joint(&format!("button_{}", k + 1))?.0;
            button_joint[k] = id(Obj::Joint, &format!("button_{}", k + 1))?;
        }
        let (drone_qpos, drone_dof) = joint("drone")?;
        let eq = |name: &str| find_or_none(&model, Obj::Equality, name);
        let mut world = World {
            grasp_a: eq("grasp_a"),
            grasp_b: [eq("grasp_b1"), eq("grasp_b2")],
            latch: [eq("latch_1"), eq("latch_2")],
            charger: [1, 2]
                .map(|i| find_or_none(&model, Obj::Geom, &format!("charger_contact_{i}"))),
            button_joint,
            rotors: [
                id(Obj::Site, "rotor0")?,
                id(Obj::Site, "rotor1")?,
                id(Obj::Site, "rotor2")?,
                id(Obj::Site, "rotor3")?,
            ],
            bay_seat: id(Obj::Site, "bay_seat")?,
            arms: arms.try_into().map_err(|_| "two arms")?,
            drone,
            drone_qpos,
            drone_dof,
            battery,
            battery_qpos,
            battery_dof,
            button_qpos,
            button,
            cat,
            pad_friction: [0.0; 2],
            free_damping: [[0.0; JOINTS]; 2],
            data: Data::new(&model),
            model,
        };
        for k in [A, B] {
            let g = world.arms[k].pads[0];
            world.pad_friction[k] = world.model.geom_friction_mut()[3 * g];
        }
        world.data.forward(&world.model);
        Ok(world)
    }

    /// Pose of a named site in the world.
    pub fn site(&self, name: &str) -> Result<Isometry3<f64>, String> {
        let s = find(&self.model, Obj::Site, name)?;
        Ok(self.site_pose(s))
    }

    fn site_pose(&self, s: usize) -> Isometry3<f64> {
        pose(
            &self.data.site_xpos()[3 * s..],
            &self.data.site_xmat()[9 * s..],
        )
    }

    /// Pose of a body frame in the world.
    pub fn body(&self, b: usize) -> Isometry3<f64> {
        pose(&self.data.xpos()[3 * b..], &self.data.xmat()[9 * b..])
    }

    /// DH base frame of an arm (its mount).
    pub fn base(&self, arm: usize) -> Isometry3<f64> {
        self.body(self.arms[arm].mount)
    }

    /// Tool body of an arm.
    pub fn tool(&self, arm: usize) -> usize {
        self.arms[arm].tool
    }

    pub fn q(&self, arm: usize) -> [f64; JOINTS] {
        self.arms[arm].qpos.map(|a| self.data.qpos()[a])
    }

    pub fn qd(&self, arm: usize) -> [f64; JOINTS] {
        self.arms[arm].dof.map(|a| self.data.qvel()[a])
    }

    /// Joint torques that hold an arm still against gravity now, N m.
    pub fn holding(&self, arm: usize) -> [f64; JOINTS] {
        self.arms[arm].dof.map(|a| self.data.qfrc_bias()[a])
    }

    /// Finger openings (left, right), m.
    pub fn fingers(&self, arm: usize) -> [f64; 2] {
        self.arms[arm].finger_qpos.map(|a| self.data.qpos()[a])
    }

    /// Finger speeds (left, right), m/s.
    pub fn finger_speeds(&self, arm: usize) -> [f64; 2] {
        self.arms[arm].finger_dof.map(|a| self.data.qvel()[a])
    }

    /// Put an arm at joint angles with its fingers open at `opening`, at rest.
    pub fn set_arm(&mut self, arm: usize, q: &[f64; JOINTS], opening: f64) {
        let ids = &self.arms[arm];
        let (qpos, fingers) = (ids.qpos, ids.finger_qpos);
        for (i, a) in qpos.into_iter().enumerate() {
            self.data.qpos_mut()[a] = q[i];
        }
        for a in fingers {
            self.data.qpos_mut()[a] = opening;
        }
        self.data.forward(&self.model);
    }

    /// Move the drone and its seated battery together by a yaw (rad) about the drone origin and a shift (m).
    pub fn shift_drone(&mut self, shift: Vector3<f64>, yaw: f64) {
        let origin = self.body(self.drone).translation.vector;
        let turn = nalgebra::UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
        for adr in [self.drone_qpos, self.battery_qpos[0]] {
            let qp = self.data.qpos_mut();
            let p = Vector3::new(qp[adr], qp[adr + 1], qp[adr + 2]);
            let moved = origin + turn * (p - origin) + shift;
            let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                qp[adr + 3],
                qp[adr + 4],
                qp[adr + 5],
                qp[adr + 6],
            ));
            let r = turn * q;
            qp[adr..adr + 3].copy_from_slice(moved.as_slice());
            qp[adr + 3..adr + 7].copy_from_slice(&[r.w, r.i, r.j, r.k]);
        }
        self.data.forward(&self.model);
    }

    /// Put a battery's button at a travel (m), at rest.
    pub fn set_button_travel(&mut self, k: usize, travel: f64) {
        self.data.qpos_mut()[self.button_qpos[k]] = -travel;
        self.data.forward(&self.model);
    }

    /// Button travel of a battery, m (0 up, 6 mm fully pressed).
    pub fn button_travel(&self, k: usize) -> f64 {
        -self.data.qpos()[self.button_qpos[k]]
    }

    /// Distance from a battery's centre to the bay seat, m.
    pub fn seat_error(&self, k: usize) -> f64 {
        let seat = self.site_pose(self.bay_seat).translation.vector;
        (self.body(self.battery[k]).translation.vector - seat).norm()
    }

    /// Pose of the bay seat (where a seated battery's centre sits) in the world.
    pub fn bay_seat(&self) -> Isometry3<f64> {
        self.site_pose(self.bay_seat)
    }

    /// Linear speed of a free body (drone or battery), m/s.
    pub fn speed(&self, body: usize) -> f64 {
        let dof = if body == self.drone {
            self.drone_dof
        } else {
            self.battery_dof[self
                .battery
                .iter()
                .position(|&b| b == body)
                .expect("free body")]
        };
        Vector3::from_column_slice(&self.data.qvel()[dof..dof + 3]).norm()
    }

    /// Vertical velocity of the drone, m/s.
    pub fn drone_velocity(&self) -> Vector3<f64> {
        Vector3::from_column_slice(&self.data.qvel()[self.drone_dof..self.drone_dof + 3])
    }

    /// Angular velocity of the drone in its body frame, rad/s.
    pub fn drone_rate(&self) -> Vector3<f64> {
        Vector3::from_column_slice(&self.data.qvel()[self.drone_dof + 3..self.drone_dof + 6])
    }

    /// Rotor centres in the drone frame, m.
    pub fn rotors(&self) -> [Vector3<f64>; 4] {
        let inv = self.body(self.drone).inverse();
        self.rotors
            .map(|s| inv * nalgebra::Point3::from(self.site_pose(s).translation.vector))
            .map(|p| p.coords)
    }

    /// Mass (kg) and centre of mass (world) of the drone with the batteries latched to it.
    pub fn drone_mass(&self, latched: [bool; 2]) -> (f64, Vector3<f64>) {
        let mut bodies = vec![self.drone];
        for k in 0..2 {
            if latched[k] {
                bodies.push(self.battery[k]);
                bodies.push(self.button[k]);
            }
        }
        let mass = self.model.body_mass();
        let total: f64 = bodies.iter().map(|&b| mass[b]).sum();
        let com = bodies
            .iter()
            .map(|&b| Vector3::from_column_slice(&self.data.xipos()[3 * b..3 * b + 3]) * mass[b])
            .sum::<Vector3<f64>>()
            / total;
        (total, com)
    }

    /// Whether an equality is on (never for one the model does not have).
    pub fn active(&self, eq: usize) -> bool {
        self.data.eq_active().get(eq).copied().unwrap_or(false)
    }

    /// Whether this is the high-fidelity cell (no welds, charger contacts in the rack).
    pub fn physical(&self) -> bool {
        self.latch[0] == NONE
    }

    /// Centre of a battery's latch tooth in the drone frame, m.
    pub fn tooth_in_drone(&self, k: usize) -> Vector3<f64> {
        let at = self.body(self.button[k]) * nalgebra::Point3::from(TOOTH);
        (self.body(self.drone).inverse() * at).coords
    }

    /// Limit a battery's button travel (a jam), or give it back its full travel.
    pub fn jam_button(&mut self, k: usize, travel: Option<f64>) {
        let j = self.button_joint[k];
        self.model.jnt_range_mut()[2 * j] = -travel.unwrap_or(BUTTON_TRAVEL);
    }

    /// Whether battery `k`'s button is jammed short of its full travel.
    pub fn button_jammed(&mut self, k: usize) -> bool {
        let j = self.button_joint[k];
        self.model.jnt_range_mut()[2 * j] > -BUTTON_TRAVEL
    }

    /// Weld body2 of `eq` to its body1 at their current relative pose.
    pub fn weld(&mut self, eq: usize, body1: usize, body2: usize) {
        let rel = self.body(body1).inverse() * self.body(body2);
        let (p, r) = (rel.translation.vector, rel.rotation);
        let d = &mut self.model.eq_data_mut()[EQ_DATA * eq..EQ_DATA * eq + 10];
        d[..3].fill(0.0);
        d[3..6].copy_from_slice(p.as_slice());
        d[6..10].copy_from_slice(&[r.w, r.i, r.j, r.k]);
        self.data.eq_active_mut()[eq] = true;
    }

    /// Switch an equality off (nothing for one the model does not have).
    pub fn unweld(&mut self, eq: usize) {
        if let Some(on) = self.data.eq_active_mut().get_mut(eq) {
            *on = false;
        }
    }

    /// Hand an arm's rotor inertia to actuator models (armature off) and give its free joints their gear damping.
    pub fn use_actuators(&mut self, arm: usize, damping: [f64; JOINTS]) {
        for (j, &dof) in self.arms[arm].dof.iter().enumerate() {
            self.model.dof_armature_mut()[dof] = 0.0;
            self.model.dof_damping_mut()[dof] = damping[j];
        }
        self.free_damping[arm] = damping;
    }

    /// Lock an arm joint with a large viscous torque (a seized gear) or free it.
    pub fn set_joint_locked(&mut self, arm: usize, joint: usize, locked: bool) {
        let dof = self.arms[arm].dof[joint];
        self.model.dof_damping_mut()[dof] = if locked {
            1.0e5
        } else {
            self.free_damping[arm][joint]
        };
    }

    /// Wrench the wrist passes to an arm's tool (gripper and what it holds): force then torque in the tool frame.
    pub fn wrist_wrench(&mut self, arm: usize) -> [f64; 6] {
        let b = self.arms[arm].tool;
        let point: [f64; 3] = self.data.xpos()[3 * b..3 * b + 3].try_into().unwrap();
        let rot: [f64; 9] = self.data.xmat()[9 * b..9 * b + 9].try_into().unwrap();
        self.data.body_wrench(&self.model, b, point, rot)
    }

    /// Scale the friction of an arm's finger pads (1 is the model's value).
    pub fn set_pad_friction(&mut self, arm: usize, scale: f64) {
        let mu = self.pad_friction[arm] * scale;
        let pads = self.arms[arm].pads;
        for g in pads {
            self.model.geom_friction_mut()[3 * g] = mu;
        }
    }

    /// One physics step with these forces.
    pub fn step(&mut self, input: &Inputs) {
        self.data.qfrc_applied_mut().fill(0.0);
        self.data.xfrc_applied_mut().fill(0.0);
        for arm in [A, B] {
            let (dof, fdof) = (self.arms[arm].dof, self.arms[arm].finger_dof);
            for j in 0..JOINTS {
                self.data.qfrc_applied_mut()[dof[j]] = input.torque[arm][j];
            }
            for f in 0..2 {
                self.data.qfrc_applied_mut()[fdof[f]] = input.finger[arm][f];
            }
        }
        if input.thrust.iter().any(|&f| f > 0.0) {
            let drone = self.body(self.drone);
            let up = drone.rotation * Vector3::z();
            let mut yaw = 0.0;
            for (i, &s) in self.rotors.iter().enumerate() {
                let at = self.site_pose(s).translation.vector;
                let f = up * input.thrust[i];
                self.data
                    .apply_force(&self.model, f.into(), at.into(), self.drone);
                yaw += crate::flight::DRAG_M * crate::flight::SPIN[i] * input.thrust[i];
            }
            let x = &mut self.data.xfrc_applied_mut()[6 * self.drone + 3..6 * self.drone + 6];
            for k in 0..3 {
                x[k] += up[k] * yaw;
            }
        }
        self.data.step(&self.model);
    }

    /// Contact facts of the last step; forces are summed per geom pair, so redundant contacts of one pair cannot fight.
    pub fn contacts(&self) -> Contacts {
        let mut c = Contacts::default();
        let geom_body = self.model.geom_body();
        let mut pairs: Vec<([usize; 2], Vector3<f64>)> = Vec::new();
        for i in 0..self.data.ncon() {
            let g = self.data.contact_geoms(i).map(|g| g as usize);
            let cat = g.map(|g| self.cat[geom_body[g] as usize]);
            let dist = self.data.contact_dist(i);
            if let [Cat::Arm(x), Cat::Arm(y)] = cat {
                c.arm_touch += usize::from(x != y && dist < 0.0);
                continue;
            }
            if dist >= 0.0 {
                continue;
            }
            self.frame_forces(i, g, cat, &mut c);
            let f = Vector3::from(self.data.contact_force_world(&self.model, i));
            match pairs.iter_mut().find(|(p, _)| *p == g) {
                Some((_, sum)) => *sum += f,
                None => pairs.push((g, f)),
            }
        }
        for (g, f) in pairs {
            let f = f.norm();
            let cat = g.map(|g| self.cat[geom_body[g] as usize]);
            for side in 0..2 {
                let (mine, other) = (cat[side], cat[1 - side]);
                match mine {
                    Cat::Drone => {
                        c.drone_max_n = c.drone_max_n.max(f);
                        if other == Cat::Env {
                            c.drone_env_n += f;
                        }
                    }
                    Cat::Button(k) => c.button_n[k] += f,
                    Cat::Battery(k) if other == Cat::Env => c.battery_env_n[k] += f,
                    Cat::Battery(k) if other == Cat::Drone => c.battery_drone_n[k] += f,
                    Cat::Arm(a) => {
                        for (p, &pad) in self.arms[a].pads.iter().enumerate() {
                            if g[side] == pad {
                                c.pads[a][p] = Some(other);
                                c.grip_n[a] += f;
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        c
    }

    /// Pad friction use and charger contact force of contact `i` (geoms `g`, categories `cat`).
    fn frame_forces(&self, i: usize, g: [usize; 2], cat: [Cat; 2], c: &mut Contacts) {
        for side in 0..2 {
            if let (Cat::Arm(a), Cat::Drone | Cat::Battery(_) | Cat::Button(_)) =
                (cat[side], cat[1 - side])
            {
                if self.arms[a].pads.contains(&g[side]) {
                    let f = self.data.contact_frame_force(&self.model, i);
                    c.pad_normal_n[a] += f[0];
                    c.pad_friction_n[a] += f[1].hypot(f[2]);
                    c.pad_capacity_n[a] += self.data.contact_friction(i) * f[0];
                }
            }
            if let Cat::Battery(k) = cat[side] {
                if self.charger.contains(&g[1 - side]) {
                    c.charger_n[k] += self.data.contact_frame_force(&self.model, i)[0];
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frames::error;

    fn world() -> World {
        World::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/swap_cell.xml"))
            .unwrap()
    }

    #[test]
    fn the_seated_battery_starts_latched_with_its_button_up() {
        let w = world();
        assert!(w.active(w.latch[0]) && !w.active(w.latch[1]) && !w.active(w.grasp_a));
        assert!(w.seat_error(0) < 1e-9);
        assert!(w.button_travel(0).abs() < 1e-9);
    }

    #[test]
    fn standing_drone_and_battery_settle_without_moving() {
        let mut w = world();
        let before = w.body(w.drone);
        for _ in 0..1000 {
            w.step(&Inputs {
                torque: [w.holding(A), w.holding(B)],
                ..Inputs::default()
            });
        }
        assert!(error(&before, &w.body(w.drone)).norm() < 1e-4);
        let c = w.contacts();
        // The drone stands on the arrival stand with its 2 kg; nothing presses its button.
        assert!((c.drone_env_n - 2.02 * 9.81).abs() < 1.0, "{c:?}");
        assert!(c.button_n[0] < 1e-6 && c.arm_touch == 0);
    }

    #[test]
    fn weld_holds_the_current_relative_pose() {
        let mut w = world();
        let (tool, drone) = (w.tool(A), w.drone);
        let rel = w.body(tool).inverse() * w.body(drone);
        w.weld(w.grasp_a, tool, drone);
        w.data.forward(&w.model);
        assert!(w.active(w.grasp_a));
        let d = &w.model.eq_data_mut()[EQ_DATA * w.grasp_a + 3..EQ_DATA * w.grasp_a + 6];
        assert!((Vector3::from_column_slice(d) - rel.translation.vector).norm() < 1e-12);
        w.unweld(w.grasp_a);
        assert!(!w.active(w.grasp_a));
    }

    #[test]
    fn categories_cover_both_arms_and_the_buttons() {
        let w = world();
        let arms = w.cat.iter().filter(|c| matches!(c, Cat::Arm(_))).count();
        assert_eq!(arms, 20);
        assert!(w.cat.contains(&Cat::Button(0)) && w.cat.contains(&Cat::Button(1)));
    }
}
