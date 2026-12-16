//! Safe wrappers over the MuJoCo C library: the only `unsafe` code of the simulator.

#[allow(
    non_camel_case_types,
    non_snake_case,
    non_upper_case_globals,
    dead_code,
    clippy::all
)]
mod ffi;

use std::ffi::{CStr, CString};
use std::path::Path;
use std::ptr::NonNull;

/// Kinds of named MuJoCo objects.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Obj {
    Body,
    Joint,
    Geom,
    Site,
    Sensor,
    Key,
    Equality,
}

impl Obj {
    fn raw(self) -> ffi::mjtObj {
        match self {
            Obj::Body => ffi::mjtObj_mjOBJ_BODY,
            Obj::Joint => ffi::mjtObj_mjOBJ_JOINT,
            Obj::Geom => ffi::mjtObj_mjOBJ_GEOM,
            Obj::Site => ffi::mjtObj_mjOBJ_SITE,
            Obj::Sensor => ffi::mjtObj_mjOBJ_SENSOR,
            Obj::Key => ffi::mjtObj_mjOBJ_KEY,
            Obj::Equality => ffi::mjtObj_mjOBJ_EQUALITY,
        }
    }
}

/// Numbers per equality in `eq_data` (mjNEQDATA of MuJoCo 4.1).
pub const EQ_DATA: usize = 12;

/// Version string of the linked MuJoCo library.
pub fn version() -> String {
    // SAFETY: MuJoCo returns a pointer to a static NUL-terminated string.
    unsafe { CStr::from_ptr(ffi::mj_versionString()) }
        .to_string_lossy()
        .into_owned()
}

/// A compiled MuJoCo model; freed on drop.
pub struct Model {
    ptr: NonNull<ffi::mjModel>,
}

// SAFETY: the model is plain heap memory with no thread affinity; it is moved between threads, never shared.
unsafe impl Send for Model {}

impl Model {
    /// Load and compile an MJCF file.
    pub fn from_xml(path: &Path) -> Result<Model, String> {
        let c_path = CString::new(path.to_string_lossy().as_bytes()).map_err(|e| e.to_string())?;
        let mut err = [0 as std::os::raw::c_char; 1000];
        // SAFETY: the path is NUL-terminated and the error buffer length is passed with it.
        let raw = unsafe {
            ffi::mj_loadXML(
                c_path.as_ptr(),
                std::ptr::null(),
                err.as_mut_ptr(),
                err.len() as i32,
            )
        };
        NonNull::new(raw).map(|ptr| Model { ptr }).ok_or_else(|| {
            // SAFETY: MuJoCo writes a NUL-terminated message into the buffer.
            unsafe { CStr::from_ptr(err.as_ptr()) }
                .to_string_lossy()
                .into_owned()
        })
    }

    fn raw(&self) -> &ffi::mjModel {
        // SAFETY: the pointer is valid from load until drop.
        unsafe { self.ptr.as_ref() }
    }

    fn raw_mut(&mut self) -> &mut ffi::mjModel {
        // SAFETY: as in `raw`, and `&mut self` makes the access exclusive.
        unsafe { self.ptr.as_mut() }
    }

    /// Number of position coordinates.
    pub fn nq(&self) -> usize {
        self.raw().nq as usize
    }

    /// Number of degrees of freedom.
    pub fn nv(&self) -> usize {
        self.raw().nv as usize
    }

    /// Id of a named object, if it exists.
    pub fn id(&self, kind: Obj, name: &str) -> Option<usize> {
        let c_name = CString::new(name).ok()?;
        // SAFETY: the model is valid and the name NUL-terminated.
        let id = unsafe { ffi::mj_name2id(self.ptr.as_ptr(), kind.raw(), c_name.as_ptr()) };
        usize::try_from(id).ok()
    }

    /// Physics time step, s.
    pub fn timestep(&self) -> f64 {
        self.raw().opt.timestep
    }

    /// Set the physics time step, s.
    pub fn set_timestep(&mut self, dt: f64) {
        self.raw_mut().opt.timestep = dt;
    }

    /// Body of each geom.
    pub fn geom_body(&self) -> &[i32] {
        let m = self.raw();
        // SAFETY: MuJoCo allocates ngeom entries.
        unsafe { std::slice::from_raw_parts(m.geom_bodyid, m.ngeom as usize) }
    }

    /// Contact priority of each geom.
    pub fn geom_priority(&self) -> &[i32] {
        let m = self.raw();
        // SAFETY: MuJoCo allocates ngeom entries.
        unsafe { std::slice::from_raw_parts(m.geom_priority, m.ngeom as usize) }
    }

    /// Friction of each geom: sliding, torsional, rolling (3 per geom).
    pub fn geom_friction_mut(&mut self) -> &mut [f64] {
        let m = self.raw_mut();
        // SAFETY: MuJoCo allocates 3 * ngeom entries; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(m.geom_friction, 3 * m.ngeom as usize) }
    }

    /// Lower and upper limit of each joint (2 per joint), m or rad; MuJoCo reads them every step.
    pub fn jnt_range_mut(&mut self) -> &mut [f64] {
        let m = self.raw_mut();
        // SAFETY: MuJoCo allocates 2 * njnt entries; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(m.jnt_range, 2 * m.njnt as usize) }
    }

    /// Contact type bits of each geom (0: collides with nothing it does not accept).
    pub fn geom_contype_mut(&mut self) -> &mut [i32] {
        let m = self.raw_mut();
        // SAFETY: MuJoCo allocates ngeom entries; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(m.geom_contype, m.ngeom as usize) }
    }

    /// Viscous damping of each degree of freedom, N m s/rad or N s/m.
    pub fn dof_damping_mut(&mut self) -> &mut [f64] {
        let m = self.raw_mut();
        // SAFETY: MuJoCo allocates nv entries; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(m.dof_damping, m.nv as usize) }
    }

    /// Rotor inertia added to each degree of freedom (armature), kg m^2 or kg.
    pub fn dof_armature_mut(&mut self) -> &mut [f64] {
        let m = self.raw_mut();
        // SAFETY: MuJoCo allocates nv entries; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(m.dof_armature, m.nv as usize) }
    }

    /// Number of equality constraints.
    pub fn neq(&self) -> usize {
        self.raw().neq as usize
    }

    /// Numeric data of each equality (EQ_DATA per equality); a weld holds anchor (3), relative pose (3 + 4), torque scale.
    pub fn eq_data_mut(&mut self) -> &mut [f64] {
        let m = self.raw_mut();
        // SAFETY: MuJoCo allocates EQ_DATA * neq entries; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(m.eq_data, EQ_DATA * m.neq as usize) }
    }

    /// Mass of each body, kg.
    pub fn body_mass(&self) -> &[f64] {
        let m = self.raw();
        // SAFETY: MuJoCo allocates nbody entries.
        unsafe { std::slice::from_raw_parts(m.body_mass, m.nbody as usize) }
    }

    /// Position address of a joint in qpos.
    pub fn joint_qpos_adr(&self, joint: usize) -> usize {
        let m = self.raw();
        // SAFETY: MuJoCo allocates njnt entries.
        let adr = unsafe { std::slice::from_raw_parts(m.jnt_qposadr, m.njnt as usize) };
        adr[joint] as usize
    }

    /// Velocity address of a joint in qvel.
    pub fn joint_dof_adr(&self, joint: usize) -> usize {
        let m = self.raw();
        // SAFETY: MuJoCo allocates njnt entries.
        let adr = unsafe { std::slice::from_raw_parts(m.jnt_dofadr, m.njnt as usize) };
        adr[joint] as usize
    }

    /// Index of a mocap body in mocap_pos, if the body is one.
    pub fn mocap_index(&self, body: usize) -> Option<usize> {
        let m = self.raw();
        // SAFETY: MuJoCo allocates nbody entries.
        let ids = unsafe { std::slice::from_raw_parts(m.body_mocapid, m.nbody as usize) };
        usize::try_from(ids[body]).ok()
    }

    /// Body a site is attached to.
    pub fn site_body(&self, site: usize) -> usize {
        let m = self.raw();
        // SAFETY: MuJoCo allocates nsite entries.
        let ids = unsafe { std::slice::from_raw_parts(m.site_bodyid, m.nsite as usize) };
        ids[site] as usize
    }

    /// Address of a sensor in sensordata.
    pub fn sensor_adr(&self, sensor: usize) -> usize {
        let m = self.raw();
        // SAFETY: MuJoCo allocates nsensor entries.
        let adr = unsafe { std::slice::from_raw_parts(m.sensor_adr, m.nsensor as usize) };
        adr[sensor] as usize
    }
}

impl Drop for Model {
    fn drop(&mut self) {
        // SAFETY: the pointer came from mj_loadXML and is freed once.
        unsafe { ffi::mj_deleteModel(self.ptr.as_ptr()) }
    }
}

/// Simulation state for one model; freed on drop.
pub struct Data {
    ptr: NonNull<ffi::mjData>,
    model: *const ffi::mjModel,
    sizes: Sizes,
}

// SAFETY: as for `Model`: plain heap memory, moved between threads, never shared.
unsafe impl Send for Data {}

#[derive(Clone, Copy)]
struct Sizes {
    nq: usize,
    nv: usize,
    nbody: usize,
    nsite: usize,
    nmocap: usize,
    nsensordata: usize,
    nkey: usize,
    neq: usize,
}

impl Data {
    /// Allocate the state of a model, at the model's default pose.
    pub fn new(model: &Model) -> Data {
        let m = model.raw();
        // SAFETY: the model is valid.
        let raw = unsafe { ffi::mj_makeData(model.ptr.as_ptr()) };
        let sizes = Sizes {
            nq: m.nq as usize,
            nv: m.nv as usize,
            nbody: m.nbody as usize,
            nsite: m.nsite as usize,
            nmocap: m.nmocap as usize,
            nsensordata: m.nsensordata as usize,
            nkey: m.nkey as usize,
            neq: m.neq as usize,
        };
        Data {
            ptr: NonNull::new(raw).expect("mj_makeData out of memory"),
            model: model.ptr.as_ptr(),
            sizes,
        }
    }

    fn check(&self, model: &Model) {
        assert!(
            std::ptr::eq(self.model, model.ptr.as_ptr()),
            "data used with another model"
        );
    }

    fn raw(&self) -> &ffi::mjData {
        // SAFETY: the pointer is valid from creation until drop.
        unsafe { self.ptr.as_ref() }
    }

    fn slice(&self, ptr: *const f64, len: usize) -> &[f64] {
        // SAFETY: callers pass a buffer of this data with the length MuJoCo allocated for it.
        unsafe { std::slice::from_raw_parts(ptr, len) }
    }

    fn slice_mut(&mut self, ptr: *mut f64, len: usize) -> &mut [f64] {
        // SAFETY: as in `slice`; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(ptr, len) }
    }

    /// Reset to a keyframe of the model.
    pub fn reset_to_key(&mut self, model: &Model, key: usize) {
        self.check(model);
        assert!(key < self.sizes.nkey, "no keyframe {key}");
        // SAFETY: model and data belong together and the key exists.
        unsafe { ffi::mj_resetDataKeyframe(model.ptr.as_ptr(), self.ptr.as_ptr(), key as i32) }
    }

    /// Compute every derived quantity of the current state without advancing time.
    pub fn forward(&mut self, model: &Model) {
        self.check(model);
        // SAFETY: model and data belong together.
        unsafe { ffi::mj_forward(model.ptr.as_ptr(), self.ptr.as_ptr()) }
    }

    /// Compute body and site poses of the current qpos only.
    pub fn kinematics(&mut self, model: &Model) {
        self.check(model);
        // SAFETY: model and data belong together.
        unsafe { ffi::mj_kinematics(model.ptr.as_ptr(), self.ptr.as_ptr()) }
    }

    /// Advance one physics step.
    pub fn step(&mut self, model: &Model) {
        self.check(model);
        // SAFETY: model and data belong together.
        unsafe { ffi::mj_step(model.ptr.as_ptr(), self.ptr.as_ptr()) }
    }

    /// Joint positions.
    pub fn qpos(&self) -> &[f64] {
        self.slice(self.raw().qpos, self.sizes.nq)
    }

    /// Joint positions, writable.
    pub fn qpos_mut(&mut self) -> &mut [f64] {
        let (p, n) = (self.raw().qpos, self.sizes.nq);
        self.slice_mut(p, n)
    }

    /// Joint velocities.
    pub fn qvel(&self) -> &[f64] {
        self.slice(self.raw().qvel, self.sizes.nv)
    }

    /// Bias forces (gravity, Coriolis) per degree of freedom.
    pub fn qfrc_bias(&self) -> &[f64] {
        self.slice(self.raw().qfrc_bias, self.sizes.nv)
    }

    /// Applied generalized forces, kept until changed.
    pub fn qfrc_applied_mut(&mut self) -> &mut [f64] {
        let (p, n) = (self.raw().qfrc_applied, self.sizes.nv);
        self.slice_mut(p, n)
    }

    /// Applied Cartesian force then torque per body, at its centre of mass (6 per body), kept until changed.
    pub fn xfrc_applied_mut(&mut self) -> &mut [f64] {
        let (p, n) = (self.raw().xfrc_applied, 6 * self.sizes.nbody);
        self.slice_mut(p, n)
    }

    /// Body centres of mass in the world frame (3 per body).
    pub fn xipos(&self) -> &[f64] {
        self.slice(self.raw().xipos, 3 * self.sizes.nbody)
    }

    /// Body positions in the world frame (3 per body).
    pub fn xpos(&self) -> &[f64] {
        self.slice(self.raw().xpos, 3 * self.sizes.nbody)
    }

    /// Body orientations as row-major rotation matrices (9 per body).
    pub fn xmat(&self) -> &[f64] {
        self.slice(self.raw().xmat, 9 * self.sizes.nbody)
    }

    /// Whether each equality constraint is on.
    pub fn eq_active(&self) -> &[bool] {
        // SAFETY: MuJoCo allocates neq flags of 0 or 1.
        unsafe { std::slice::from_raw_parts(self.raw().eq_active, self.sizes.neq) }
    }

    /// Whether each equality constraint is on, writable.
    pub fn eq_active_mut(&mut self) -> &mut [bool] {
        let (p, n) = (self.raw().eq_active, self.sizes.neq);
        // SAFETY: MuJoCo allocates neq flags of 0 or 1; `&mut self` makes the access exclusive.
        unsafe { std::slice::from_raw_parts_mut(p, n) }
    }

    /// Site positions in the world frame (3 per site).
    pub fn site_xpos(&self) -> &[f64] {
        self.slice(self.raw().site_xpos, 3 * self.sizes.nsite)
    }

    /// Site orientations as row-major rotation matrices (9 per site).
    pub fn site_xmat(&self) -> &[f64] {
        self.slice(self.raw().site_xmat, 9 * self.sizes.nsite)
    }

    /// Sensor outputs.
    pub fn sensordata(&self) -> &[f64] {
        self.slice(self.raw().sensordata, self.sizes.nsensordata)
    }

    /// Mocap body positions (3 per mocap body).
    pub fn mocap_pos_mut(&mut self) -> &mut [f64] {
        let (p, n) = (self.raw().mocap_pos, 3 * self.sizes.nmocap);
        self.slice_mut(p, n)
    }

    /// Mocap body orientations as quaternions w, x, y, z (4 per mocap body).
    pub fn mocap_quat_mut(&mut self) -> &mut [f64] {
        let (p, n) = (self.raw().mocap_quat, 4 * self.sizes.nmocap);
        self.slice_mut(p, n)
    }

    /// Number of active contacts.
    pub fn ncon(&self) -> usize {
        self.raw().ncon as usize
    }

    /// Geoms of contact `i`; geom 0 to geom 1 is the normal direction.
    pub fn contact_geoms(&self, i: usize) -> [i32; 2] {
        assert!(i < self.ncon());
        // SAFETY: MuJoCo holds ncon contacts in this array.
        unsafe { (*self.raw().contact.add(i)).geom }
    }

    /// Signed distance of contact `i`, m: negative when the geoms overlap.
    pub fn contact_dist(&self, i: usize) -> f64 {
        assert!(i < self.ncon());
        // SAFETY: MuJoCo holds ncon contacts in this array.
        unsafe { (*self.raw().contact.add(i)).dist }
    }

    /// Force of contact `i` on geom 1 from geom 0, in the world frame.
    pub fn contact_force_world(&self, model: &Model, i: usize) -> [f64; 3] {
        self.check(model);
        assert!(i < self.ncon());
        let mut f = [0.0; 6];
        // SAFETY: model and data belong together, the contact exists and the result buffer holds 6 numbers.
        let frame = unsafe {
            ffi::mj_contactForce(
                model.ptr.as_ptr(),
                self.ptr.as_ptr(),
                i as i32,
                f.as_mut_ptr(),
            );
            (*self.raw().contact.add(i)).frame
        };
        std::array::from_fn(|k| f[0] * frame[k] + f[1] * frame[3 + k] + f[2] * frame[6 + k])
    }

    /// Force of contact `i` on geom 1 from geom 0 in the contact frame: normal, then the two tangents.
    pub fn contact_frame_force(&self, model: &Model, i: usize) -> [f64; 3] {
        self.check(model);
        assert!(i < self.ncon());
        let mut f = [0.0; 6];
        // SAFETY: model and data belong together, the contact exists and the result buffer holds 6 numbers.
        unsafe {
            ffi::mj_contactForce(
                model.ptr.as_ptr(),
                self.ptr.as_ptr(),
                i as i32,
                f.as_mut_ptr(),
            )
        };
        [f[0], f[1], f[2]]
    }

    /// Sliding friction coefficient of contact `i` (the pair's, after priority and mixing).
    pub fn contact_friction(&self, i: usize) -> f64 {
        assert!(i < self.ncon());
        // SAFETY: MuJoCo holds ncon contacts in this array.
        unsafe { (*self.raw().contact.add(i)).friction[0] }
    }

    /// Add a force acting at a world point on a body to xfrc_applied: force sensors see it (they miss qfrc_applied).
    pub fn apply_force(&mut self, model: &Model, force: [f64; 3], point: [f64; 3], body: usize) {
        self.check(model);
        assert!(body < self.sizes.nbody);
        let c: [f64; 3] = std::array::from_fn(|k| point[k] - self.xipos()[3 * body + k]);
        let torque = [
            c[1] * force[2] - c[2] * force[1],
            c[2] * force[0] - c[0] * force[2],
            c[0] * force[1] - c[1] * force[0],
        ];
        let x = &mut self.xfrc_applied_mut()[6 * body..6 * body + 6];
        for k in 0..3 {
            x[k] += force[k];
            x[3 + k] += torque[k];
        }
    }

    /// Force then torque (about `point`) that a body's parent exerts on the body's subtree, in the frame `rot` (row-major, to world).
    ///
    /// Computed like MuJoCo's force/torque sensors, from the state of the last step's start.
    pub fn body_wrench(
        &mut self,
        model: &Model,
        body: usize,
        point: [f64; 3],
        rot: [f64; 9],
    ) -> [f64; 6] {
        self.check(model);
        assert!(body < self.sizes.nbody);
        // SAFETY: model and data belong together.
        unsafe { ffi::mj_rnePostConstraint(model.ptr.as_ptr(), self.ptr.as_ptr()) };
        let m = model.raw();
        // SAFETY: MuJoCo allocates nbody root ids.
        let root = unsafe { *m.body_rootid.add(body) } as usize;
        let cfrc = self.slice(self.raw().cfrc_int, 6 * self.sizes.nbody);
        let com = self.slice(self.raw().subtree_com, 3 * self.sizes.nbody);
        let (t, f) = (
            &cfrc[6 * body..6 * body + 3],
            &cfrc[6 * body + 3..6 * body + 6],
        );
        let r: [f64; 3] = std::array::from_fn(|k| point[k] - com[3 * root + k]);
        let moved = [
            t[0] - (r[1] * f[2] - r[2] * f[1]),
            t[1] - (r[2] * f[0] - r[0] * f[2]),
            t[2] - (r[0] * f[1] - r[1] * f[0]),
        ];
        let local = |v: &[f64]| -> [f64; 3] {
            std::array::from_fn(|c| (0..3).map(|k| rot[3 * k + c] * v[k]).sum())
        };
        let (fl, tl) = (local(f), local(&moved));
        [fl[0], fl[1], fl[2], tl[0], tl[1], tl[2]]
    }

    /// Linear velocity of a site in the world frame.
    pub fn site_linear_velocity(&self, model: &Model, site: usize) -> [f64; 3] {
        self.check(model);
        assert!(site < self.sizes.nsite);
        let mut v = [0.0; 6];
        // SAFETY: model and data belong together, the site exists and the result buffer holds 6 numbers.
        unsafe {
            ffi::mj_objectVelocity(
                model.ptr.as_ptr(),
                self.ptr.as_ptr(),
                Obj::Site.raw(),
                site as i32,
                v.as_mut_ptr(),
                0,
            )
        };
        [v[3], v[4], v[5]]
    }
}

impl Drop for Data {
    fn drop(&mut self) {
        // SAFETY: the pointer came from mj_makeData and is freed once.
        unsafe { ffi::mj_deleteData(self.ptr.as_ptr()) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cell() -> Model {
        Model::from_xml(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/cell.xml"))
            .unwrap()
    }

    #[test]
    fn force_sensor_feels_a_force_applied_to_a_body_below_it() {
        // Two bodies welded to the world: no motion, so the sensor reads the static load only.
        let xml = r#"<mujoco><worldbody><body name="a"><site name="s"/><geom size="0.1" mass="1"/>
            <body name="b" pos="0 0 -0.3"><geom size="0.1" mass="1"/></body></body></worldbody>
            <sensor><force site="s"/></sensor></mujoco>"#;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("two.xml");
        std::fs::write(&path, xml).unwrap();
        let model = Model::from_xml(&path).unwrap();
        let b = model.id(Obj::Body, "b").unwrap();
        let mut data = Data::new(&model);
        data.forward(&model);
        let before = data.sensordata()[..3].to_vec();
        data.apply_force(&model, [30.0, 0.0, 0.0], [0.0, 0.0, -0.3], b);
        data.forward(&model);
        let felt: Vec<f64> = (0..3).map(|k| data.sensordata()[k] - before[k]).collect();
        // The whole 30 N reaches the sensor; only its size is checked, the sign follows MuJoCo's convention.
        assert!(
            (felt[0].abs() - 30.0).abs() < 1e-6 && felt[1].abs() < 1e-6 && felt[2].abs() < 1e-6,
            "{felt:?}"
        );
    }

    fn load(xml: &str) -> Model {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("m.xml");
        std::fs::write(&path, xml).unwrap();
        Model::from_xml(&path).unwrap()
    }

    #[test]
    fn weld_data_and_switch() {
        let mut m = load(
            r#"<mujoco><worldbody><body name="a"><freejoint/><geom size="0.1"/></body>
            <body name="b" pos="0.5 0.2 0"><freejoint/><geom size="0.1"/></body></worldbody>
            <equality><weld name="w" body1="a" body2="b" active="false"/></equality></mujoco>"#,
        );
        assert_eq!(m.neq(), 1);
        assert_eq!(m.id(Obj::Equality, "w"), Some(0));
        // Relative pose of b in a at the reference pose, then the torque scale.
        assert_eq!(
            &m.eq_data_mut()[3..11],
            &[0.5, 0.2, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        );
        let mut d = Data::new(&m);
        assert_eq!(d.eq_active_mut(), &[false]);
        d.eq_active_mut()[0] = true;
        assert_eq!(d.eq_active(), &[true]);
        for _ in 0..1000 {
            d.step(&m);
        }
        // Welded, the pair falls together.
        let x = d.xpos();
        assert!((x[5] - x[8]).abs() < 1e-3 && x[5] < -0.5, "{x:?}");
    }

    #[test]
    fn body_orientation_and_mass() {
        let m = load(
            r#"<mujoco><worldbody><body name="a" euler="0 0 90"><geom size="0.1" mass="2"/></body></worldbody></mujoco>"#,
        );
        let mut d = Data::new(&m);
        d.forward(&m);
        let r = &d.xmat()[9..18];
        let want = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        assert!(
            r.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9),
            "{r:?}"
        );
        assert_eq!(m.body_mass()[1], 2.0);
    }

    #[test]
    fn contact_distance_is_negative_when_overlapping() {
        let m = load(
            r#"<mujoco><worldbody><geom size="0.1"/><body pos="0 0 0.15"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#,
        );
        let mut d = Data::new(&m);
        d.forward(&m);
        assert_eq!(d.ncon(), 1);
        assert!(
            (d.contact_dist(0) + 0.05).abs() < 1e-9,
            "{}",
            d.contact_dist(0)
        );
    }

    #[test]
    fn body_wrench_matches_the_force_torque_sensor() {
        let m = cell();
        let mut d = Data::new(&m);
        d.reset_to_key(&m, m.id(Obj::Key, "start").unwrap());
        d.forward(&m);
        let sensor = |name| m.sensor_adr(m.id(Obj::Sensor, name).unwrap());
        let (f, t) = (sensor("ft_force"), sensor("ft_torque"));
        let site = m.id(Obj::Site, "ft").unwrap();
        let body = m.site_body(site);
        let pos: [f64; 3] = d.site_xpos()[3 * site..3 * site + 3].try_into().unwrap();
        let rot: [f64; 9] = d.site_xmat()[9 * site..9 * site + 9].try_into().unwrap();
        let w = d.body_wrench(&m, body, pos, rot);
        let s = d.sensordata();
        let want = [s[f], s[f + 1], s[f + 2], s[t], s[t + 1], s[t + 2]];
        for k in 0..6 {
            assert!((w[k] - want[k]).abs() < 1e-9, "{w:?} {want:?}");
        }
        let weight = w[..3].iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!(weight > 2.0, "{weight}");
    }

    #[test]
    fn contact_frame_force_holds_the_weight_with_its_friction() {
        let m = load(
            r#"<mujoco><worldbody><geom type="plane" size="1 1 0.1" friction="0.7"/>
            <body pos="0 0 0.1"><freejoint/><geom size="0.1" mass="2" friction="0.3" priority="1"/></body></worldbody></mujoco>"#,
        );
        let mut d = Data::new(&m);
        for _ in 0..500 {
            d.step(&m);
        }
        assert_eq!(d.ncon(), 1);
        let f = d.contact_frame_force(&m, 0);
        assert!((f[0] - 2.0 * 9.81).abs() < 0.05, "{f:?}");
        assert!(f[1].abs() < 1e-6 && f[2].abs() < 1e-6);
        assert_eq!(d.contact_friction(0), 0.3);
        let mut m = m;
        let r = m.jnt_range_mut();
        assert_eq!(r.len(), 2);
    }

    #[test]
    fn version_is_4_1() {
        assert!(version().starts_with("4.1"), "{}", version());
    }

    #[test]
    fn bad_path_reports_an_error() {
        assert!(Model::from_xml(Path::new("no/such/file.xml")).is_err());
    }

    #[test]
    fn cell_loads_with_names() {
        let m = cell();
        assert_eq!((m.nq(), m.nv()), (9, 9));
        for site in ["flange", "ft", "plug_tip", "socket_mouth", "socket_seat"] {
            assert!(m.id(Obj::Site, site).is_some(), "{site}");
        }
        assert!(m.id(Obj::Body, "nothing").is_none());
        assert!(m.mocap_index(m.id(Obj::Body, "anchor").unwrap()).is_some());
    }

    #[test]
    fn free_fall_of_the_arm_moves_it() {
        let m = cell();
        let mut d = Data::new(&m);
        d.reset_to_key(&m, m.id(Obj::Key, "start").unwrap());
        let q0 = d.qpos()[1];
        for _ in 0..200 {
            d.step(&m);
        }
        assert!((d.qpos()[1] - q0).abs() > 1e-3);
    }

    #[test]
    #[should_panic(expected = "another model")]
    fn data_refuses_another_model() {
        let (a, b) = (cell(), cell());
        let mut d = Data::new(&a);
        d.step(&b);
    }
}
