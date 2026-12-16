//! The battery swap: both arms, grippers, latches, charge, flight and the eight-step sequence, one control period at a time.

use crate::arm::{ArmCtl, Gripper, Kinematics, RobotToml, Sensors, Tuning, JOINTS, OPEN_M};
use crate::charge::{self, Charge};
use crate::fidelity::{CellModel, Fidelity};
use crate::flight::{self, Flight};
use crate::frames::{error, shifted};
use crate::grip::Watch;
use crate::latch::{tooth_in_notch, Change, Latch};
use crate::sequencer::{Event as SeqEvent, Phase, Sequencer, Step};
use crate::world::{Cat, Contacts, Inputs, World, A, B};
use nalgebra::{Isometry3, Translation3, Vector3};
use sim::rng::{SeededRng, Stream};
use std::path::Path;

/// Control period, s (a whole number of physics steps).
pub const PERIOD: f64 = 0.002;
/// State of charge of the battery that arrives in the drone and of the one waiting in the rack, %.
pub const SOC_START: [f64; 2] = [18.0, 100.0];
/// Hover time after the climb, s.
pub const HOVER_S: f64 = 2.0;
const CLIMB_S: f64 = 3.0;
const FAST_M_S: f64 = 0.25;
const SLOW_M_S: f64 = 0.08;
const PRESS_M_S: f64 = 0.02;
const TURN_RAD_S: f64 = 0.5;
/// Arm B stops a press when the button pushes back harder than this for 20 ms, N (high fidelity; the check stops at
/// 30 N; the nub's first touch alone gives a shorter spike).
pub const PRESS_GUARD_N: f64 = 20.0;
const PRESS_GUARD_S: f64 = 0.02;
/// Damping of each finger joint in both cells, N s/m.
const FINGER_DAMPING: f64 = 1000.0;
/// Travel a jammed button still has, m: short of the 2.5 mm the tooth needs to clear the lip.
pub const JAM_TRAVEL: f64 = 0.0015;
/// Joint names for messages.
const JOINT_NAMES: [&str; JOINTS] = [
    "shoulder pan",
    "shoulder lift",
    "elbow",
    "wrist 1",
    "wrist 2",
    "wrist 3",
];

/// Settings a run (or the live dashboard) can change.
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Device model fidelity, fixed for a run; robot.toml's when None.
    pub fidelity: Option<Fidelity>,
    /// Physics step, s, fixed for a run; the fidelity's when None.
    pub physics_dt_s: Option<f64>,
    /// Scales every arm speed.
    pub speed_scale: f64,
    /// TCP pose error to twist, 1/s.
    pub tip_gain_per_s: f64,
    /// Squeeze of each finger, N.
    pub grip_force_n: f64,
    /// How far arm B presses the latch button to free the battery, mm (it frees past 3 mm).
    pub press_depth_mm: f64,
    /// Speed of the battery along the bay rails, mm/s.
    pub insert_speed_mm_s: f64,
    /// Charge rate in the rack, %/s: a 1C charge (100 %/h) shown 60 times faster.
    pub charge_rate_pct_s: f64,
    /// Hover height above the pad, m.
    pub hover_m: f64,
}

/// Name, range, unit and meaning of a setting.
pub struct ParamSpec {
    pub name: &'static str,
    pub min: f64,
    pub max: f64,
    pub unit: &'static str,
    pub desc: &'static str,
}

/// Every setting, in the order of `Params::values`.
pub const PARAM_SPECS: [ParamSpec; 7] = [
    ParamSpec {
        name: "speed_scale",
        min: 0.25,
        max: 2.0,
        unit: "x",
        desc: "scales the speed of every arm move",
    },
    ParamSpec {
        name: "tip_gain_per_s",
        min: 1.0,
        max: 20.0,
        unit: "1/s",
        desc: "how hard each arm pulls its tool back onto its path",
    },
    ParamSpec {
        name: "grip_force_n",
        min: 10.0,
        max: 80.0,
        unit: "N",
        desc: "squeeze of each finger; also how fast the fingers close",
    },
    ParamSpec {
        name: "press_depth_mm",
        min: 1.0,
        max: 6.0,
        unit: "mm",
        desc: "how far arm B pushes the latch button; the tooth clears the lip past 2.5 mm (3 mm at ideal fidelity)",
    },
    ParamSpec {
        name: "insert_speed_mm_s",
        min: 5.0,
        max: 80.0,
        unit: "mm/s",
        desc: "speed of the battery along the bay rails, out and in",
    },
    ParamSpec {
        name: "charge_rate_pct_s",
        min: 0.1,
        max: 10.0,
        unit: "%/s",
        desc: "charge rate in the rack, time-compressed (high fidelity: of the constant-current phase)",
    },
    ParamSpec {
        name: "hover_m",
        min: 0.3,
        max: 1.5,
        unit: "m",
        desc: "hover height above the pad after takeoff",
    },
];

impl Params {
    /// Values in the order of `PARAM_SPECS`.
    pub fn values(&self) -> [f64; 7] {
        [
            self.speed_scale,
            self.tip_gain_per_s,
            self.grip_force_n,
            self.press_depth_mm,
            self.insert_speed_mm_s,
            self.charge_rate_pct_s,
            self.hover_m,
        ]
    }

    /// Set a setting by name, clamped to its range; returns the value set, or None for an unknown name.
    pub fn set(&mut self, name: &str, value: f64) -> Option<f64> {
        let spec = PARAM_SPECS.iter().find(|p| p.name == name)?;
        if !value.is_finite() {
            return None;
        }
        let v = value.clamp(spec.min, spec.max);
        let slot = match name {
            "speed_scale" => &mut self.speed_scale,
            "tip_gain_per_s" => &mut self.tip_gain_per_s,
            "grip_force_n" => &mut self.grip_force_n,
            "press_depth_mm" => &mut self.press_depth_mm,
            "insert_speed_mm_s" => &mut self.insert_speed_mm_s,
            "charge_rate_pct_s" => &mut self.charge_rate_pct_s,
            _ => &mut self.hover_m,
        };
        *slot = v;
        Some(v)
    }
}

impl Default for Params {
    fn default() -> Params {
        Params {
            fidelity: None,
            physics_dt_s: None,
            speed_scale: 1.0,
            tip_gain_per_s: 8.0,
            grip_force_n: 40.0,
            press_depth_mm: 4.0,
            insert_speed_mm_s: 30.0,
            charge_rate_pct_s: 1.0,
            hover_m: 1.0,
        }
    }
}

/// Faults the live dashboard can switch on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fault {
    /// Arm B's elbow seizes.
    StuckJointB,
    /// The battery latch does not let go when the button is pressed.
    LatchStuck,
    /// Arm A's grasp of the drone slips: the weld lets go and the pads lose most of their friction.
    GripSlipA,
}

impl Fault {
    pub const ALL: [Fault; 3] = [Fault::StuckJointB, Fault::LatchStuck, Fault::GripSlipA];

    pub fn name(self) -> &'static str {
        match self {
            Fault::StuckJointB => "stuck_joint_b",
            Fault::LatchStuck => "latch_stuck",
            Fault::GripSlipA => "grip_slip_a",
        }
    }

    pub fn describe(self) -> &'static str {
        match self {
            Fault::StuckJointB => "arm B's elbow joint seizes, so its tool falls behind its path",
            Fault::LatchStuck => {
                "the battery latch ignores its button, so the battery cannot be freed"
            }
            Fault::GripSlipA => {
                "arm A's finger pads lose their grip, so the drone slips out of its hand"
            }
        }
    }

    pub fn from_name(name: &str) -> Option<Fault> {
        Fault::ALL.into_iter().find(|f| f.name() == name)
    }
}

/// Something held by a gripper.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Object {
    Drone,
    Battery(usize),
}

/// Where a move goes.
#[derive(Clone, Copy, Debug)]
pub enum Target {
    /// TCP onto a site, shifted in the site's own frame.
    Site(&'static str, [f64; 3]),
    /// Arm B's TCP onto battery k's button press pose, as deep as the press setting.
    Button(usize),
    /// The goal raised, m.
    Up(f64),
    /// The goal moved back along the tool axis, m.
    Back(f64),
    /// The goal moved out of the bay along its axis, m.
    OutOfBay(f64),
    /// The held object's frame onto a site, shifted in the world.
    Carry(&'static str, [f64; 3]),
    /// The held battery onto the bay seat, out along the bay axis and up, m.
    Seat(f64, f64),
}

#[derive(Clone, Copy, Debug)]
pub enum Speed {
    Fast,
    Slow,
    Press,
    Insert,
}

#[derive(Clone, Copy, Debug)]
pub enum Cond {
    LatchReleased(usize),
    LatchEngaged(usize),
}

/// One thing a step does.
#[derive(Clone, Copy, Debug)]
pub enum Action {
    Move(usize, Target, Speed),
    Grasp(usize, Object),
    Release(usize),
    Wait(Cond, f64),
    Fly,
}

/// The eight steps in order.
pub fn plan() -> Vec<Step<Action>> {
    use Action::*;
    use Speed::*;
    use Target::*;
    vec![
        Step {
            name: "pick_drone",
            timeout_s: 20.0,
            actions: vec![
                Move(A, Site("drone_grip", [0.0, 0.0, -0.12]), Fast),
                Move(A, Site("drone_grip", [0.0; 3]), Slow),
                Grasp(A, Object::Drone),
                Move(A, Up(0.06), Slow),
            ],
        },
        Step {
            name: "carry_to_swap",
            timeout_s: 20.0,
            actions: vec![Move(A, Carry("swap_drone", [0.0; 3]), Fast)],
        },
        Step {
            name: "remove_battery",
            timeout_s: 30.0,
            actions: vec![
                Move(B, Site("bat1_press", [0.0, 0.0, -0.08]), Fast),
                Move(B, Button(0), Press),
                Wait(Cond::LatchReleased(0), 2.0),
                Grasp(B, Object::Battery(0)),
                Move(B, OutOfBay(0.15), Insert),
                Move(B, Up(0.08), Slow),
            ],
        },
        Step {
            name: "place_depleted",
            timeout_s: 25.0,
            actions: vec![
                Move(B, Carry("slot_1", [0.0, 0.0, 0.23]), Fast),
                Move(B, Carry("slot_1", [0.0, 0.0, 0.03]), Fast),
                Move(B, Carry("slot_1", [0.0, 0.0, 0.001]), Slow),
                Release(B),
                Move(B, Up(0.08), Slow),
            ],
        },
        Step {
            name: "take_charged",
            timeout_s: 25.0,
            actions: vec![
                Move(B, Site("bat2_carry", [0.0, 0.0, -0.08]), Fast),
                Move(B, Site("bat2_carry", [0.0; 3]), Slow),
                Grasp(B, Object::Battery(1)),
                Move(B, Up(0.05), Slow),
                Move(B, Up(0.2), Fast),
            ],
        },
        Step {
            name: "insert_battery",
            timeout_s: 30.0,
            actions: vec![
                Move(B, Seat(0.15, 0.08), Fast),
                Move(B, Seat(0.15, 0.0), Slow),
                Move(B, Seat(0.0003, 0.0), Insert),
                Wait(Cond::LatchEngaged(1), 2.0),
                Release(B),
                Move(B, Up(0.08), Slow),
                Move(B, Site("home_b", [0.0; 3]), Fast),
            ],
        },
        Step {
            name: "move_to_pad",
            timeout_s: 30.0,
            actions: vec![
                Move(A, Carry("pad_drone", [0.0, 0.0, 0.10]), Fast),
                Move(A, Carry("pad_drone", [0.0, 0.0, 0.0005]), Slow),
                Release(A),
                Move(A, Back(0.15), Slow),
                Move(A, Site("home_a", [0.0; 3]), Fast),
            ],
        },
        Step {
            name: "takeoff",
            timeout_s: 20.0,
            actions: vec![Fly],
        },
    ]
}

/// Where the drone is in its handling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DroneState {
    Standing,
    Held,
    Released,
    Dropped,
}

/// Peaks and counts over the run.
#[derive(Clone, Debug, Default)]
pub struct Metrics {
    pub peak_button_n: [f64; 2],
    pub peak_drone_contact_n: f64,
    pub arm_contacts: usize,
    pub max_tracking_m: [f64; 2],
    pub drops: usize,
    pub release_gap_m: Option<f64>,
    pub lift_m: f64,
    pub peak_grip_n: [f64; 2],
    /// Largest slip on the pads per held object (drone, battery 1, battery 2), m.
    pub max_slip_m: [f64; 3],
    /// Least friction margin (capacity over use) per held object while the pads alone hold it.
    pub min_grip_margin: [f64; 3],
    /// Largest following error per arm, rad.
    pub max_following_rad: [f64; 2],
    /// Joint of each arm's largest following error.
    pub following_joint: [usize; 2],
    /// Least manipulability per arm along the path it took.
    pub min_manipulability: [f64; 2],
    /// Button force when each latch let go, N.
    pub latch_release_n: [Option<f64>; 2],
    /// Largest button force while each tooth rode in under the lip, N.
    pub latch_engage_n: [Option<f64>; 2],
    /// Sim time each battery first drew charge, s.
    pub charge_start_s: [Option<f64>; 2],
    /// Largest charge current per battery, A.
    pub peak_charge_a: [f64; 2],
}

impl Metrics {
    fn new() -> Metrics {
        Metrics {
            min_grip_margin: [f64::INFINITY; 3],
            min_manipulability: [f64::INFINITY; 2],
            ..Metrics::default()
        }
    }
}

/// Severity of an event.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Level {
    Info,
    Warn,
    Error,
}

/// Something that happened, for the log and the dashboard.
#[derive(Clone, Debug, PartialEq)]
pub struct Note {
    pub t: f64,
    pub text: String,
    pub level: Level,
}

/// Limits the run stops at (the checker applies the same ones afterwards).
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub tracking_m: f64,
    pub following_rad: f64,
    pub button_n: f64,
    pub drone_contact_n: f64,
    pub release_gap_m: f64,
    pub lift_m: f64,
}

/// A check judged while the cell runs: its value so far and whether it holds.
#[derive(Clone, Debug)]
pub struct Check {
    pub name: &'static str,
    pub unit: &'static str,
    pub limit: f64,
    pub value: f64,
    pub ok: bool,
}

/// The whole cell and its sequence.
pub struct Swap {
    pub fidelity: Fidelity,
    pub world: World,
    pub arms: [ArmCtl; 2],
    pub grippers: [Gripper; 2],
    pub seq: Sequencer<Action>,
    pub latch: [Latch; 2],
    pub soc: [f64; 2],
    pub params: Params,
    pub faults: Vec<Fault>,
    pub metrics: Metrics,
    pub contacts: Contacts,
    pub drone_state: DroneState,
    pub flight: Option<Flight>,
    pub thrust: [f64; 4],
    pub limits: Limits,
    /// Pose of the TCP in the held object's frame, per arm.
    held: [Option<(Object, Isometry3<f64>)>; 2],
    action_start: f64,
    action_timer: f64,
    pad_z: f64,
    start_z: f64,
    pub t: f64,
    /// Control periods run.
    pub n: u64,
    pub notes: Vec<Note>,
    /// Checks already reported as failing.
    failed: Vec<&'static str>,
    /// Each button is pushed in (for its event).
    pressed: [bool; 2],
    /// Grip on what each arm holds (high fidelity).
    pub grip: [Watch; 2],
    /// Charger state of each battery (high fidelity).
    pub charge: [Charge; 2],
    /// Each battery should be latched in the drone now; watched every period.
    expect_latched: [bool; 2],
    /// Joint angles the velocity commands lead to, per arm.
    follow_ref: [[f64; JOINTS]; 2],
    /// How long the pressed button has pushed back over the guard, s.
    press_over_s: f64,
}

fn tuning(p: &Params) -> Tuning {
    Tuning {
        gain_per_s: p.tip_gain_per_s,
        damping: 0.02,
        accel_rad_s2: 4.0,
    }
}

/// Joint angles of each arm's home pose, close to which the IK starts.
pub const HOME_SEEDS: [[f64; JOINTS]; 2] = [
    [-0.215, -1.278, -1.593, 2.872, -1.786, 0.0],
    [-2.361, -1.432, -1.189, -2.091, 1.571, 0.78],
];

impl Swap {
    /// The cell at its start: arms home, drone on the arrival stand moved by the seed (up to 3 mm and 1 degree).
    pub fn new(models: &Path, seed: u64, params: Params, limits: Limits) -> Result<Swap, String> {
        let text = std::fs::read_to_string(models.join("robot.toml"))
            .map_err(|e| format!("robot.toml: {e}"))?;
        let fidelity = match params.fidelity {
            Some(f) => f,
            None => crate::fidelity::from_robot_toml(&text)?,
        };
        let mut world = World::load(&models.join(fidelity.model()))?;
        let robot = RobotToml::parse(&text)?;
        let mut draw = SeededRng::new(seed, Stream::Randomize);
        let shift = Vector3::new(
            draw.uniform([-0.003, 0.003]),
            draw.uniform([-0.003, 0.003]),
            0.0,
        );
        world.shift_drone(shift, draw.uniform([-1.0, 1.0]).to_radians());
        let mut qs = [[0.0; JOINTS]; 2];
        for (arm, home) in [(A, "home_a"), (B, "home_b")] {
            let kin = Kinematics::new(&robot.arm, world.base(arm));
            qs[arm] = kin
                .ik(&world.site(home)?, HOME_SEEDS[arm])
                .ok_or(format!("arm {arm}: no joint angles reach {home}"))?;
            world.set_arm(arm, &qs[arm], OPEN_M);
        }
        let dt = params
            .physics_dt_s
            .unwrap_or_else(|| robot.fidelity.physics_dt(fidelity, world.dt()));
        let steps = sim::devices::steps_per_period(PERIOD, dt)?;
        world.set_dt(dt);
        let arms = [A, B].map(|arm| {
            let kin = Kinematics::new(&robot.arm, world.base(arm));
            let sensors = Sensors::new(&robot, fidelity, seed, arm, steps);
            let tuning = tuning(&params);
            ArmCtl::new(kin, &robot, &qs[arm], world.holding(arm), tuning, sensors)
        });
        for (arm, ctl) in arms.iter().enumerate() {
            if ctl.sensors.modelled() {
                world.use_actuators(arm, ctl.link_damping());
            }
        }
        let (seq, events) = Sequencer::start(plan(), 0.0);
        let grip = Gripper {
            closing: false,
            force_n: params.grip_force_n,
        };
        let latch = match fidelity {
            Fidelity::Ideal => [Latch::engaged(), Latch::default()],
            Fidelity::High => [0, 1].map(|k| Latch {
                engaged: tooth_in_notch(&world.tooth_in_drone(k)),
                ..Latch::default()
            }),
        };
        let mut swap = Swap {
            fidelity,
            pad_z: world.site("pad_drone")?.translation.z,
            start_z: world.body(world.drone).translation.z,
            world,
            arms,
            grippers: [grip; 2],
            seq,
            latch,
            soc: SOC_START,
            params,
            faults: Vec::new(),
            metrics: Metrics::new(),
            contacts: Contacts::default(),
            drone_state: DroneState::Standing,
            flight: None,
            thrust: [0.0; 4],
            limits,
            held: [None; 2],
            action_start: 0.0,
            action_timer: 0.0,
            t: 0.0,
            n: 0,
            notes: Vec::new(),
            failed: Vec::new(),
            pressed: [false; 2],
            grip: [Watch::default(); 2],
            charge: [Charge::default(); 2],
            expect_latched: [true, false],
            follow_ref: qs,
            press_over_s: 0.0,
        };
        swap.sequence_events(events)?;
        Ok(swap)
    }

    fn note(&mut self, text: String, level: Level) {
        self.notes.push(Note {
            t: self.t,
            text,
            level,
        });
    }

    /// True when the sequence has finished or stopped.
    pub fn over(&self) -> bool {
        self.seq.phase != Phase::Running
    }

    /// Change a parameter now.
    pub fn set_params(&mut self, p: Params) {
        for arm in &mut self.arms {
            arm.tuning = tuning(&p);
        }
        for g in &mut self.grippers {
            g.force_n = p.grip_force_n;
        }
        self.params = p;
    }

    /// Switch a fault on or off.
    pub fn set_fault(&mut self, fault: Fault, on: bool) {
        self.faults.retain(|&f| f != fault);
        if on {
            self.faults.push(fault);
        }
        let (state, level) = if on {
            ("on", Level::Warn)
        } else {
            ("off", Level::Info)
        };
        self.note(
            format!("fault {} {state}: {}", fault.name(), fault.describe()),
            level,
        );
        match fault {
            Fault::StuckJointB => self.world.set_joint_locked(B, 2, on),
            Fault::LatchStuck if self.fidelity == Fidelity::High => {
                // A battery latched in the drone: its button jams 1.5 mm in, or where it is if pressed further.
                for (k, latched) in self.latched().into_iter().enumerate() {
                    let travel = JAM_TRAVEL.max(self.world.button_travel(k));
                    self.world.jam_button(k, (on && latched).then_some(travel));
                }
            }
            Fault::LatchStuck => self.latch.iter_mut().for_each(|l| l.stuck = on),
            Fault::GripSlipA => {
                self.world.set_pad_friction(A, if on { 0.05 } else { 1.0 });
                if on && self.world.active(self.world.grasp_a) {
                    self.world.unweld(self.world.grasp_a);
                }
            }
        }
    }

    fn speed(&self, s: Speed) -> f64 {
        let p = &self.params;
        match s {
            Speed::Fast => FAST_M_S * p.speed_scale,
            Speed::Slow => SLOW_M_S * p.speed_scale,
            Speed::Press => PRESS_M_S * p.speed_scale,
            Speed::Insert => p.insert_speed_mm_s / 1000.0,
        }
    }

    fn object_pose(&self, o: Object) -> Isometry3<f64> {
        match o {
            Object::Drone => self.world.body(self.world.drone),
            Object::Battery(k) => self.world.body(self.world.battery[k]),
        }
    }

    fn target(&self, arm: usize, to: Target) -> Result<Isometry3<f64>, String> {
        let goal = self.arms[arm].goal();
        let held = |site_pose: Isometry3<f64>| -> Result<Isometry3<f64>, String> {
            let (_, tcp) = self.held[arm].ok_or("nothing held to carry")?;
            Ok(site_pose * tcp)
        };
        Ok(match to {
            Target::Site(name, local) => {
                let s = self.world.site(name)?;
                s * Translation3::from(Vector3::from(local))
            }
            Target::Button(k) => {
                let s = self.world.site(&format!("bat{}_press", k + 1))?;
                // The press site presses 4 mm; the setting moves the TCP up or down from there.
                let up = (4.0 - self.params.press_depth_mm) / 1000.0;
                s * Translation3::new(0.0, 0.0, -up)
            }
            Target::Up(dz) => shifted(&goal, Vector3::z() * dz),
            Target::Back(d) => shifted(&goal, goal.rotation * Vector3::z() * -d),
            Target::OutOfBay(d) => {
                let axis = self.world.bay_seat().rotation * Vector3::x();
                shifted(&goal, axis * d)
            }
            Target::Carry(name, offset) => {
                held(shifted(&self.world.site(name)?, Vector3::from(offset)))?
            }
            Target::Seat(out, up) => {
                let seat = self.world.bay_seat();
                let along = seat.rotation * Vector3::x() * out;
                held(shifted(&seat, along + Vector3::z() * (up + 0.0003)))?
            }
        })
    }

    fn begin(&mut self, action: Action) -> Result<(), String> {
        self.action_start = self.t;
        self.action_timer = 0.0;
        match action {
            Action::Move(arm, to, speed) => {
                if let Target::Button(k) = to {
                    self.expect_latched[k] = false;
                }
                let goal = self.target(arm, to)?;
                let v = self.speed(speed);
                self.arms[arm].move_to(goal, self.t, v, TURN_RAD_S * self.params.speed_scale);
            }
            Action::Grasp(arm, _) => self.grippers[arm].closing = true,
            Action::Release(arm) => {
                if let Some((o, _)) = self.held[arm].take() {
                    let eq = self.grasp_eq(arm, o);
                    self.world.unweld(eq);
                    self.grip[arm].stop();
                    if o == Object::Drone {
                        self.drone_state = DroneState::Released;
                        let gap = self.world.body(self.world.drone).translation.z - self.pad_z;
                        self.metrics.release_gap_m = Some(gap);
                    }
                }
                self.grippers[arm].closing = false;
            }
            Action::Wait(..) => {}
            Action::Fly => {
                let (_, com) = self.world.drone_mass(self.latched());
                let x = self.world.body(self.world.drone).rotation * Vector3::x();
                self.flight = Some(Flight {
                    start: com,
                    yaw: x.y.atan2(x.x),
                    t0: self.t,
                    climb_m: self.params.hover_m,
                    climb_s: CLIMB_S,
                });
            }
        }
        Ok(())
    }

    fn grasp_eq(&self, arm: usize, o: Object) -> usize {
        match (arm, o) {
            (A, _) => self.world.grasp_a,
            (_, Object::Battery(k)) => self.world.grasp_b[k],
            _ => self.world.grasp_a,
        }
    }

    /// Which batteries are latched in the drone: by weld at ideal fidelity, by the tooth at high.
    pub fn latched(&self) -> [bool; 2] {
        match self.fidelity {
            Fidelity::Ideal => {
                let l = self.world.latch;
                [self.world.active(l[0]), self.world.active(l[1])]
            }
            Fidelity::High => [self.latch[0].engaged, self.latch[1].engaged],
        }
    }

    /// Whether arm B holds battery k: by weld at ideal fidelity, in its closed hand at high.
    pub fn holds_battery(&self, k: usize) -> bool {
        match self.fidelity {
            Fidelity::Ideal => self.world.active(self.world.grasp_b[k]),
            Fidelity::High => matches!(self.held[B], Some((Object::Battery(b), _)) if b == k),
        }
    }

    /// Grasps held now: arm A the drone, arm B battery 1, arm B battery 2.
    pub fn grasps(&self) -> [bool; 3] {
        match self.fidelity {
            Fidelity::Ideal => {
                let w = &self.world;
                [
                    w.active(w.grasp_a),
                    w.active(w.grasp_b[0]),
                    w.active(w.grasp_b[1]),
                ]
            }
            Fidelity::High => [
                self.held[A].is_some(),
                self.holds_battery(0),
                self.holds_battery(1),
            ],
        }
    }

    /// The button has pushed back harder than the press guard for long enough.
    fn pushed_back(&mut self, k: usize) -> bool {
        self.press_over_s = if self.contacts.button_n[k] > PRESS_GUARD_N {
            self.press_over_s + PERIOD
        } else {
            0.0
        };
        self.press_over_s >= PRESS_GUARD_S
    }

    /// Pose of an object in an arm's tool frame.
    fn in_tool(&self, arm: usize, o: Object) -> Isometry3<f64> {
        self.world.body(self.world.tool(arm)).inverse() * self.object_pose(o)
    }

    /// Whether the running action is done; an error stops the sequence.
    fn poll(&mut self, action: Action) -> Result<bool, String> {
        Ok(match action {
            Action::Move(arm, Target::Button(k), _)
                if self.fidelity == Fidelity::High
                    && self.pushed_back(k)
                    && !self.arms[arm].idle(self.t) =>
            {
                let q = self.world.q(arm);
                self.arms[arm].hold_here(&q);
                let f = self.contacts.button_n[k];
                self.note(
                    format!(
                        "arm {} stops pressing: battery {} button pushes back with {f:.0} N",
                        arm_name(arm),
                        k + 1
                    ),
                    Level::Warn,
                );
                true
            }
            Action::Move(arm, ..) => self.arms[arm].idle(self.t),
            Action::Grasp(arm, o) => {
                let want = match o {
                    Object::Drone => Cat::Drone,
                    Object::Battery(k) => Cat::Battery(k),
                };
                let still = self
                    .world
                    .finger_speeds(arm)
                    .iter()
                    .all(|v| v.abs() < 0.002);
                let both = self.contacts.pads[arm].iter().all(|&p| p == Some(want));
                let squeezed = self.fidelity == Fidelity::Ideal
                    || self.contacts.pad_normal_n[arm] > 1.6 * self.grippers[arm].force_n;
                self.action_timer = if both && still && squeezed {
                    self.action_timer + PERIOD
                } else {
                    0.0
                };
                if self.action_timer >= 0.04 {
                    let body = self.object_pose(o);
                    let tcp = self.arms[arm].kin.tcp(&self.world.q(arm));
                    self.held[arm] = Some((o, body.inverse() * tcp));
                    let (eq, b2) = match o {
                        Object::Drone => (self.world.grasp_a, self.world.drone),
                        Object::Battery(k) => (self.world.grasp_b[k], self.world.battery[k]),
                    };
                    let tool = self.world.tool(arm);
                    let text = match self.fidelity {
                        Fidelity::Ideal => {
                            if !(arm == A && self.faults.contains(&Fault::GripSlipA)) {
                                self.world.weld(eq, tool, b2);
                            }
                            format!("arm {} holds the {}", arm_name(arm), object_name(o))
                        }
                        Fidelity::High => {
                            self.grip[arm].start(self.in_tool(arm, o));
                            format!(
                                "arm {} holds the {} by friction, {:.0} N on its pads",
                                arm_name(arm),
                                object_name(o),
                                self.contacts.pad_normal_n[arm]
                            )
                        }
                    };
                    if o == Object::Drone {
                        self.drone_state = DroneState::Held;
                    }
                    self.note(text, Level::Info);
                    return Ok(true);
                }
                // Fingers close at grip force over their damping: a light grip takes longer to close.
                let closing_s = OPEN_M * FINGER_DAMPING / self.grippers[arm].force_n;
                if self.t - self.action_start > (1.0 + closing_s).max(3.0) {
                    return Err(format!(
                        "arm {} could not grasp the {}",
                        arm_name(arm),
                        object_name(o)
                    ));
                }
                false
            }
            Action::Release(arm) => self.world.fingers(arm).iter().all(|&q| q > OPEN_M - 0.003),
            Action::Wait(cond, timeout) => {
                let held = match cond {
                    Cond::LatchReleased(k) => !self.latch[k].engaged,
                    Cond::LatchEngaged(k) => self.latch[k].engaged,
                };
                if let (true, Cond::LatchEngaged(k)) = (held, cond) {
                    self.expect_latched[k] = true;
                }
                if !held && self.t - self.action_start > timeout {
                    return Err(match cond {
                        Cond::LatchReleased(k) => {
                            format!("battery {} latch did not release", k + 1)
                        }
                        Cond::LatchEngaged(k) => format!("battery {} latch did not engage", k + 1),
                    });
                }
                held
            }
            Action::Fly => {
                let f = self.flight.as_ref().expect("flying");
                self.t >= f.t0 + f.climb_s + HOVER_S
            }
        })
    }

    /// Whether step `i`'s success condition holds now.
    fn success(&mut self, i: usize) -> bool {
        let w = &self.world;
        let drone = w.body(w.drone);
        match i {
            0 => self.drone_state == DroneState::Held && drone.translation.z > self.start_z + 0.04,
            1 => {
                error(&w.site("swap_drone").unwrap(), &drone)
                    .fixed_rows::<3>(0)
                    .norm()
                    < 0.003
            }
            2 => !self.latch[0].engaged && self.held[B].is_some() && w.seat_error(0) > 0.13,
            3 => {
                let slot = w.site("slot_1").unwrap().translation.vector;
                let at = (w.body(w.battery[0]).translation.vector - slot).norm();
                self.held[B].is_none() && at < 0.003 && w.speed(w.battery[0]) < 0.01
            }
            4 => {
                let slot = w.site("slot_2").unwrap().translation.z;
                self.held[B].is_some() && w.body(w.battery[1]).translation.z > slot + 0.03
            }
            5 => {
                self.latch[1].engaged
                    && w.seat_error(1) < crate::latch::SEAT_TOLERANCE
                    && self.arms[B].idle(self.t)
            }
            6 => {
                self.drone_state == DroneState::Released
                    && self.contacts.drone_env_n > 10.0
                    && self.arms[A].idle(self.t)
            }
            _ => drone.translation.z - self.pad_z > self.params.hover_m - 0.05,
        }
    }

    fn sequence_events(&mut self, events: Vec<SeqEvent>) -> Result<(), String> {
        for e in events {
            match e {
                SeqEvent::StepStarted(i) => self.note(
                    format!("step {} {} started", i + 1, self.seq.steps[i].name),
                    Level::Info,
                ),
                SeqEvent::ActionStarted(s, a) => {
                    let action = self.seq.steps[s].actions[a];
                    self.begin(action)?;
                }
                SeqEvent::StepDone(i) => self.note(
                    format!("step {} {} done", i + 1, self.seq.steps[i].name),
                    Level::Info,
                ),
                SeqEvent::Finished => self.note("sequence done".into(), Level::Info),
                SeqEvent::Stopped(why) => self.stopped(&why),
            }
        }
        Ok(())
    }

    fn stopped(&mut self, why: &str) {
        for arm in [A, B] {
            let q = self.arms[arm].sensors.joints(&self.world.q(arm));
            self.arms[arm].hold_here(&q);
        }
        self.note(format!("safe stop: {why}"), Level::Error);
    }

    fn stop(&mut self, why: String) {
        if self.seq.phase == Phase::Running {
            self.seq.stop(&why);
            self.stopped(&why);
        }
    }

    /// One control period: controllers, four physics steps, latches, charge, checks and the sequence.
    pub fn period(&mut self) {
        for arm in [A, B] {
            let q = self.arms[arm].sensors.joints(&self.world.q(arm));
            self.arms[arm].update(self.t, &q, PERIOD);
        }
        if let Some(f) = &self.flight {
            let (mass, com) = self.world.drone_mass(self.latched());
            let drone = self.world.body(self.world.drone);
            let state = flight::State {
                com,
                velocity: self.world.drone_velocity(),
                attitude: drone.rotation,
                rate: self.world.drone_rate(),
                mass,
            };
            let offset = drone.inverse_transform_vector(&(com - drone.translation.vector));
            let rotors = self.world.rotors().map(|r| r - offset);
            self.thrust = f.thrusts(self.t, &state, &rotors);
        }
        let mut contacts = Contacts::default();
        let (dt, steps) = (self.world.dt(), self.arms[A].sensors.steps());
        for step in 0..steps {
            let mut input = Inputs {
                thrust: self.thrust,
                ..Inputs::default()
            };
            for arm in [A, B] {
                let (q, qd) = (self.world.q(arm), self.world.qd(arm));
                input.torque[arm] = self.arms[arm].torques(step, &q, &qd, dt);
                let q = self.world.fingers(arm);
                input.finger[arm] = q.map(|q| self.grippers[arm].force(q));
            }
            self.world.step(&input);
            let c = self.world.contacts();
            self.record(&c);
            contacts = merge(contacts, c);
        }
        self.contacts = contacts;
        for arm in [A, B] {
            if self.arms[arm].sensors.modelled() {
                let w = self.world.wrist_wrench(arm);
                let now_ns = (self.n + 1) * (PERIOD * 1e9).round() as u64;
                self.arms[arm].sensors.sense_wrench(now_ns, w);
            }
        }
        self.n += 1;
        self.t = self.n as f64 * PERIOD;
        self.after_period();
    }

    fn record(&mut self, c: &Contacts) {
        let m = &mut self.metrics;
        for k in 0..2 {
            m.peak_button_n[k] = m.peak_button_n[k].max(c.button_n[k]);
            m.peak_grip_n[k] = m.peak_grip_n[k].max(c.grip_n[k]);
        }
        m.peak_drone_contact_n = m.peak_drone_contact_n.max(c.drone_max_n);
        m.arm_contacts += c.arm_touch;
    }

    fn after_period(&mut self) {
        for k in 0..2 {
            let change = match self.fidelity {
                Fidelity::Ideal => {
                    self.latch[k].update(self.world.button_travel(k), self.world.seat_error(k))
                }
                Fidelity::High => self.latch_by_tooth(k),
            };
            let eq = self.world.latch[k];
            match change {
                Some(Change::Released) if self.fidelity == Fidelity::High => {
                    let f = self.contacts.button_n[k];
                    self.metrics.latch_release_n[k] = Some(f);
                    self.note(
                        format!(
                            "battery {} latch released (tooth below the lip, button {:.1} mm in, {f:.1} N)",
                            k + 1,
                            self.world.button_travel(k) * 1000.0
                        ),
                        Level::Info,
                    );
                }
                Some(Change::Engaged) if self.fidelity == Fidelity::High => self.note(
                    format!(
                        "battery {} latch engaged (tooth snapped into the notch, seated within {:.2} mm)",
                        k + 1,
                        self.world.seat_error(k) * 1000.0
                    ),
                    Level::Info,
                ),
                Some(Change::Released) => {
                    self.world.unweld(eq);
                    self.note(
                        format!("battery {} latch released (button pressed)", k + 1),
                        Level::Info,
                    );
                }
                Some(Change::Engaged) => {
                    let (d, b) = (self.world.drone, self.world.battery[k]);
                    self.world.weld(eq, d, b);
                    self.note(
                        format!(
                            "battery {} latch engaged (button ticked into the notch)",
                            k + 1
                        ),
                        Level::Info,
                    );
                }
                None => {}
            }
            let travel = self.world.button_travel(k);
            if !self.pressed[k] && travel > 0.001 {
                self.pressed[k] = true;
                self.note(format!("battery {} button pushed in", k + 1), Level::Info);
            } else if travel < 0.0003 {
                self.pressed[k] = false;
            }
            match self.fidelity {
                Fidelity::Ideal => {
                    if self.in_slot(k) {
                        self.soc[k] =
                            (self.soc[k] + self.params.charge_rate_pct_s * PERIOD).min(100.0);
                    }
                }
                Fidelity::High => self.charge_by_contact(k),
            }
        }
        self.watch();
        if self.drone_state == DroneState::Held && self.slipped() {
            self.drone_state = DroneState::Dropped;
        }
        if self.drone_state != DroneState::Released && self.world.drone_velocity().z < -0.5 {
            self.drone_state = DroneState::Dropped;
        }
        if self.drone_state == DroneState::Released {
            let lift = self.world.body(self.world.drone).translation.z - self.pad_z;
            self.metrics.lift_m = self.metrics.lift_m.max(lift);
        }
        for arm in [A, B] {
            let e = self.arms[arm].tracking_error(&self.world.q(arm));
            self.metrics.max_tracking_m[arm] = self.metrics.max_tracking_m[arm].max(e);
        }
        self.check_limits();
        if self.seq.phase == Phase::Running {
            if let Err(why) = self.advance() {
                self.stop(why);
            }
        }
    }

    /// Latch state from where the tooth is (high fidelity); the change, if any.
    fn latch_by_tooth(&mut self, k: usize) -> Option<Change> {
        let now = tooth_in_notch(&self.world.tooth_in_drone(k));
        let riding = !now && self.seq.step == 5 && self.world.seat_error(k) < crate::latch::IN_BAY;
        if riding {
            let m = &mut self.metrics.latch_engage_n[k];
            *m = Some(m.unwrap_or(0.0).max(self.contacts.button_n[k]));
        }
        let was = std::mem::replace(&mut self.latch[k].engaged, now);
        match (was, now) {
            (true, false) => Some(Change::Released),
            (false, true) => Some(Change::Engaged),
            _ => None,
        }
    }

    /// Charge through the rack's contacts on the CC-CV curve (high fidelity).
    fn charge_by_contact(&mut self, k: usize) {
        let touching = self.contacts.charger_n[k] >= charge::CONTACT_N;
        let speedup = charge::speedup(self.params.charge_rate_pct_s);
        self.soc[k] = self.charge[k].step(self.soc[k], touching, PERIOD, speedup);
        let i = self.charge[k].current_a;
        let m = &mut self.metrics;
        m.peak_charge_a[k] = m.peak_charge_a[k].max(i);
        if i > 0.0 && m.charge_start_s[k].is_none() && self.seq.step > 0 {
            m.charge_start_s[k] = Some(self.t);
            self.note(
                format!(
                    "battery {} charging: {:.1} N on the charger contacts, {i:.1} A",
                    k + 1,
                    self.contacts.charger_n[k]
                ),
                Level::Info,
            );
        }
    }

    /// Every period: grip slip and margin, latches that should hold, joint following errors and manipulability.
    fn watch(&mut self) {
        for arm in [A, B] {
            if let (Some((o, _)), Fidelity::High) = (self.held[arm], self.fidelity) {
                let rel = self.in_tool(arm, o);
                let c = &self.contacts;
                let (used, cap) = (c.pad_friction_n[arm], c.pad_capacity_n[arm]);
                self.grip[arm].update(&rel, used, cap);
                let i = match o {
                    Object::Drone => 0,
                    Object::Battery(k) => 1 + k,
                };
                // The margin counts while the pads alone hold the object, not while it also rests or slides on
                // something (stand, pad, rails, rack) or the other arm works on it.
                let free = match o {
                    Object::Drone => {
                        c.drone_env_n < 1e-6
                            && c.grip_n[B] < 1e-6
                            && c.button_n.iter().all(|&f| f < 1e-6)
                    }
                    Object::Battery(k) => c.battery_env_n[k] < 1e-6 && c.battery_drone_n[k] < 1e-6,
                };
                let m = &mut self.metrics;
                m.max_slip_m[i] = m.max_slip_m[i].max(self.grip[arm].slip_m);
                if free {
                    m.min_grip_margin[i] = m.min_grip_margin[i].min(self.grip[arm].margin);
                }
            }
            let q = self.world.q(arm);
            let m = self.arms[arm].kin.manipulability(&q);
            self.metrics.min_manipulability[arm] = self.metrics.min_manipulability[arm].min(m);
            let cmd = self.arms[arm].command;
            let mut worst = (0.0, 0);
            for j in 0..JOINTS {
                self.follow_ref[arm][j] += cmd[j] * PERIOD;
                let e = (self.follow_ref[arm][j] - q[j]).abs();
                if e > worst.0 {
                    worst = (e, j);
                }
            }
            if worst.0 > self.metrics.max_following_rad[arm] {
                self.metrics.max_following_rad[arm] = worst.0;
                self.metrics.following_joint[arm] = worst.1;
            }
        }
        for k in 0..2 {
            if self.expect_latched[k] && !self.latch[k].engaged && self.seq.phase == Phase::Running
            {
                let why = format!(
                    "battery {} latch opened without a press (button {:.1} mm in)",
                    k + 1,
                    self.world.button_travel(k) * 1000.0
                );
                self.note(why.clone(), Level::Error);
                self.stop(why);
            }
        }
    }

    /// The drone has moved more than 10 mm from where arm A's hand holds it.
    fn slipped(&self) -> bool {
        match self.held[A] {
            Some((Object::Drone, tcp_in_drone)) => {
                let at = self.arms[A].kin.tcp(&self.world.q(A)) * tcp_in_drone.inverse();
                let drone = self.world.body(self.world.drone).translation.vector;
                (at.translation.vector - drone).norm() > 0.01
            }
            _ => false,
        }
    }

    /// The battery arm B works on: the depleted one until it is in the rack, then the charged one.
    pub fn work_battery(&self) -> usize {
        usize::from(self.seq.step > 3)
    }

    /// The checks that can be judged while running, with their values so far.
    pub fn checks(&self) -> Vec<Check> {
        let (m, l) = (&self.metrics, &self.limits);
        let at_most = |name, unit, limit, value| Check {
            name,
            unit,
            limit,
            value,
            ok: value <= limit,
        };
        let lift_ok = self.seq.phase != Phase::Done || m.lift_m >= l.lift_m;
        vec![
            at_most(
                "peak_button_force_n",
                "N",
                l.button_n,
                m.peak_button_n[0].max(m.peak_button_n[1]),
            ),
            at_most(
                "peak_drone_contact_n",
                "N",
                l.drone_contact_n,
                m.peak_drone_contact_n,
            ),
            at_most(
                "max_tracking_error_mm",
                "mm",
                l.tracking_m * 1000.0,
                m.max_tracking_m[0].max(m.max_tracking_m[1]) * 1000.0,
            ),
            at_most(
                "max_following_error_mrad",
                "mrad",
                l.following_rad * 1000.0,
                m.max_following_rad[0].max(m.max_following_rad[1]) * 1000.0,
            ),
            at_most("arm_contacts", "contacts", 0.0, m.arm_contacts as f64),
            at_most("drone_drops", "drops", 0.0, m.drops as f64),
            at_most(
                "release_gap_mm",
                "mm",
                l.release_gap_m * 1000.0,
                m.release_gap_m.map_or(0.0, |g| g.abs() * 1000.0),
            ),
            Check {
                name: "lift_m",
                unit: "m",
                limit: l.lift_m,
                value: m.lift_m,
                ok: lift_ok,
            },
        ]
    }

    fn in_slot(&mut self, k: usize) -> bool {
        let held = self.world.active(self.world.grasp_b[k]);
        let at = self.world.body(self.world.battery[k]).translation.vector;
        let near = ["slot_1", "slot_2"]
            .iter()
            .any(|s| (self.world.site(s).unwrap().translation.vector - at).norm() < 0.005);
        near && !held
    }

    fn check_limits(&mut self) {
        let m = self.metrics.clone();
        let l = self.limits;
        if self.drone_state == DroneState::Dropped && m.drops == 0 {
            self.metrics.drops = 1;
        }
        for c in self.checks() {
            if !c.ok && !self.failed.contains(&c.name) {
                self.failed.push(c.name);
                let text = format!(
                    "check {} failed: {:.1} {} against a limit of {} {}",
                    c.name, c.value, c.unit, c.limit, c.unit
                );
                self.note(text, Level::Error);
            }
        }
        if self.drone_state == DroneState::Dropped {
            self.stop("the drone was dropped before the pad".into());
        }
        for arm in [A, B] {
            if m.max_tracking_m[arm] > l.tracking_m {
                self.stop(format!(
                    "arm {} tracking error {:.1} mm over {:.0} mm",
                    arm_name(arm),
                    m.max_tracking_m[arm] * 1000.0,
                    l.tracking_m * 1000.0
                ));
            }
        }
        for arm in [A, B] {
            if m.max_following_rad[arm] > l.following_rad {
                self.stop(format!(
                    "arm {} tracking error: {} joint {:.1} mrad behind its command, over {:.1} mrad",
                    arm_name(arm),
                    JOINT_NAMES[m.following_joint[arm]],
                    m.max_following_rad[arm] * 1000.0,
                    l.following_rad * 1000.0
                ));
            }
        }
        if m.arm_contacts > 0 {
            self.stop("arms A and B touched".into());
        }
        let button = m.peak_button_n[0].max(m.peak_button_n[1]);
        if button > l.button_n {
            self.stop(format!(
                "button force {button:.0} N over {:.0} N",
                l.button_n
            ));
        }
        if m.peak_drone_contact_n > l.drone_contact_n {
            self.stop(format!(
                "contact force on the drone {:.0} N over {:.0} N",
                m.peak_drone_contact_n, l.drone_contact_n
            ));
        }
    }

    fn advance(&mut self) -> Result<(), String> {
        // Slower arm moves get longer timeouts; faster ones keep theirs (grasps and waits do not speed up).
        self.seq.timeout_scale = (1.0 / self.params.speed_scale).max(1.0);
        let done = match self.seq.current().copied() {
            Some(a) => self.poll(a)?,
            None => false,
        };
        let ok = self.success(self.seq.step);
        let events = self.seq.update(self.t, done, ok);
        self.sequence_events(events)
    }
}

fn merge(a: Contacts, b: Contacts) -> Contacts {
    let mut pads = a.pads;
    for (arm, row) in b.pads.iter().enumerate() {
        for (p, v) in row.iter().enumerate() {
            pads[arm][p] = pads[arm][p].or(*v);
        }
    }
    Contacts {
        arm_touch: a.arm_touch + b.arm_touch,
        drone_max_n: a.drone_max_n.max(b.drone_max_n),
        drone_env_n: b.drone_env_n,
        button_n: [0, 1].map(|k| a.button_n[k].max(b.button_n[k])),
        pads,
        grip_n: b.grip_n,
        battery_env_n: b.battery_env_n,
        pad_normal_n: b.pad_normal_n,
        pad_friction_n: b.pad_friction_n,
        pad_capacity_n: b.pad_capacity_n,
        charger_n: b.charger_n,
        battery_drone_n: b.battery_drone_n,
    }
}

pub fn arm_name(arm: usize) -> &'static str {
    ["A", "B"][arm]
}

pub fn object_name(o: Object) -> String {
    match o {
        Object::Drone => "drone".into(),
        Object::Battery(k) => format!("battery {}", k + 1),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::run::{default_models, limits};

    fn swap() -> Swap {
        let models = default_models();
        Swap::new(&models, 1, Params::default(), limits(&models).unwrap()).unwrap()
    }

    #[test]
    fn rust_kinematics_match_the_model_tcp_sites() {
        let mut s = swap();
        for (arm, site) in [(A, "a_tcp"), (B, "b_tcp")] {
            let mut q = HOME_SEEDS[arm];
            for step in 0..3 {
                q[step] += 0.3;
                q[step + 3] -= 0.4;
                s.world.set_arm(arm, &q, OPEN_M);
                let e = error(&s.world.site(site).unwrap(), &s.arms[arm].kin.tcp(&q));
                assert!(e.norm() < 1e-6, "{site}: {e}");
            }
        }
    }

    /// Drive an arm's rate control through `moves` (pose, speed) on kinematics alone; the lowest manipulability met.
    fn walk(s: &mut Swap, arm: usize, moves: &[(Isometry3<f64>, f64)]) -> f64 {
        let mut q = s.world.q(arm);
        let (mut t, mut worst) = (0.0, f64::INFINITY);
        for (i, (to, v)) in moves.iter().enumerate() {
            s.arms[arm].move_to(*to, t, *v, TURN_RAD_S);
            while !s.arms[arm].idle(t) || error(to, &s.arms[arm].kin.tcp(&q)).norm() > 1e-4 {
                s.arms[arm].update(t, &q, PERIOD);
                for (qj, c) in q.iter_mut().zip(s.arms[arm].command) {
                    *qj += c * PERIOD;
                }
                t += PERIOD;
                worst = worst.min(s.arms[arm].kin.manipulability(&q));
                assert!(t < 200.0, "arm {} never reached move {i}", arm_name(arm));
            }
        }
        worst
    }

    #[test]
    fn every_station_pose_is_reachable_away_from_singularities() {
        // The ideal cell keeps its pad pose, where arm A's wrist is singular; the high cell turns the pad 45 degrees.
        let mut s = swap();
        assert_eq!(s.fidelity, Fidelity::High);
        let w = &s.world;
        let site = |n: &str| w.site(n).unwrap();
        let drone = w.body(w.drone);
        // A pose on the drone, with the drone moved to a station.
        let at = |station: &str, p: Isometry3<f64>| site(station) * drone.inverse() * p;
        let up = |p: Isometry3<f64>, dz: f64| shifted(&p, Vector3::z() * dz);
        let (fast, slow, press) = (FAST_M_S, SLOW_M_S, PRESS_M_S);
        let grip = site("drone_grip");
        let lifted = up(grip, 0.06);
        let pad = up(at("pad_drone", grip), 0.0005);
        let a = vec![
            (grip * Translation3::new(0.0, 0.0, -0.12), fast),
            (grip, slow),
            (lifted, slow),
            (at("swap_drone", lifted), fast),
            (up(at("pad_drone", lifted), 0.1), fast),
            (pad, slow),
            (shifted(&pad, pad.rotation * Vector3::z() * -0.15), slow),
            (site("home_a"), fast),
        ];
        let press_at = at("swap_drone", site("bat1_press"));
        let seat = at("swap_drone", w.bay_seat());
        let out = shifted(&press_at, seat.rotation * Vector3::x() * 0.15);
        // Arm B's TCP on battery 1 where it takes it, and the same on battery 2 in the bay.
        let tcp_on_battery = w.body(w.battery[0]).inverse() * site("bat1_press");
        let in_bay = seat * tcp_on_battery;
        let in_slot = site("slot_1") * tcp_on_battery;
        let b = vec![
            (press_at * Translation3::new(0.0, 0.0, -0.08), fast),
            (press_at, press),
            (out, press),
            (up(out, 0.08), slow),
            (up(in_slot, 0.23), fast),
            (up(in_slot, 0.001), slow),
            (up(in_slot, 0.08), slow),
            (
                site("bat2_carry") * Translation3::new(0.0, 0.0, -0.08),
                fast,
            ),
            (site("bat2_carry"), slow),
            (up(site("bat2_carry"), 0.25), fast),
            (
                up(shifted(&in_bay, seat.rotation * Vector3::x() * 0.15), 0.08),
                fast,
            ),
            (shifted(&in_bay, seat.rotation * Vector3::x() * 0.15), slow),
            (in_bay, press),
            (up(in_bay, 0.08), slow),
            (site("home_b"), fast),
        ];
        for (arm, moves) in [(A, a), (B, b)] {
            let m = walk(&mut s, arm, &moves);
            assert!(
                m > 0.02,
                "arm {}: manipulability {m:.4} on its path",
                arm_name(arm)
            );
        }
    }

    #[test]
    fn the_plan_has_eight_steps_with_timeouts() {
        let steps = plan();
        let names: Vec<&str> = steps.iter().map(|s| s.name).collect();
        assert_eq!(
            names,
            [
                "pick_drone",
                "carry_to_swap",
                "remove_battery",
                "place_depleted",
                "take_charged",
                "insert_battery",
                "move_to_pad",
                "takeoff"
            ]
        );
        assert!(steps
            .iter()
            .all(|s| s.timeout_s > 0.0 && !s.actions.is_empty()));
    }

    #[test]
    fn params_set_by_name_and_clamp() {
        let mut p = Params::default();
        assert_eq!(p.set("grip_force_n", 500.0), Some(80.0));
        assert_eq!(p.set("hover_m", 0.8), Some(0.8));
        assert_eq!(p.set("nope", 1.0), None);
        assert_eq!(p.set("hover_m", f64::NAN), None);
        assert_eq!(p.values()[2], 80.0);
        for (spec, v) in PARAM_SPECS.iter().zip(Params::default().values()) {
            assert!(spec.min <= v && v <= spec.max, "{}", spec.name);
            assert_eq!(Params::default().clone().set(spec.name, v), Some(v));
        }
        assert!(Fault::ALL
            .iter()
            .all(|f| Fault::from_name(f.name()) == Some(*f)));
    }

    /// Run control periods until the sequence ends or `t_max` s, switching `fault` on at its time.
    fn run_until(s: &mut Swap, fault: Option<(Fault, f64)>, t_max: f64) {
        let mut pending = fault;
        while !s.over() && s.t < t_max {
            if let Some((f, _)) = pending.filter(|(_, at)| s.t >= *at) {
                s.set_fault(f, true);
                pending = None;
            }
            s.period();
        }
    }

    #[test]
    fn a_latch_that_opens_unpressed_stops_the_run() {
        let mut s = swap();
        s.period();
        assert!(s.latched()[0] && !s.over());
        s.world.set_button_travel(0, 0.006);
        s.period();
        assert!(s.over(), "still running");
        assert!(
            s.seq
                .reason
                .contains("battery 1 latch opened without a press"),
            "{}",
            s.seq.reason
        );
    }

    #[test]
    fn a_slippery_hand_drops_the_drone_through_friction() {
        let mut s = swap();
        s.set_fault(Fault::GripSlipA, true);
        run_until(&mut s, None, 20.0);
        assert!(s.seq.reason.contains("dropped"), "{}", s.seq.reason);
        assert_eq!(s.metrics.drops, 1);
    }

    #[test]
    fn a_jammed_button_stops_the_press_under_the_force_limit() {
        let mut s = swap();
        s.set_fault(Fault::LatchStuck, true);
        run_until(&mut s, None, 40.0);
        assert!(
            s.seq.reason.contains("battery 1 latch did not release"),
            "{}",
            s.seq.reason
        );
        assert!(s.metrics.peak_button_n[0] < s.limits.button_n && s.latched()[0]);
    }

    #[test]
    fn a_stuck_elbow_stops_on_its_following_error_before_the_drone_force_limit() {
        // Ideal cell, arm B's elbow seized while the battery slides out: the welded grip pushes on the drone.
        let ideal = || {
            let models = default_models();
            let p = Params {
                fidelity: Some(Fidelity::Ideal),
                ..Params::default()
            };
            Swap::new(&models, 1, p, limits(&models).unwrap()).unwrap()
        };
        let mut before = ideal();
        before.limits.following_rad = f64::INFINITY;
        run_until(&mut before, Some((Fault::StuckJointB, 28.0)), 40.0);
        assert!(
            before.seq.reason.starts_with("contact force on the drone"),
            "{}",
            before.seq.reason
        );
        let mut after = ideal();
        run_until(&mut after, Some((Fault::StuckJointB, 28.0)), 40.0);
        assert!(
            after
                .seq
                .reason
                .starts_with("arm B tracking error: elbow joint"),
            "{}",
            after.seq.reason
        );
        assert!(after.metrics.peak_drone_contact_n < 60.0);
    }
}
