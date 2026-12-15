//! Kinematic fake of the cell: ideal velocity drives, a socket moving on sines, springs for contact.

use controller::kinematics::Arm;
use controller::{Config, Controller, Inputs, State};
use hal::{
    ControllerStatus, CycleInfo, DriveStatus, EncoderReading, MotorCommand, TargetReading,
    WrenchReading, JOINTS,
};
use nalgebra::{UnitQuaternion, Vector3};
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::time::Duration;

pub const DT: Duration = Duration::from_millis(2);
pub const START: [f64; JOINTS] = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
const TRACKER_PERIOD: Duration = Duration::from_millis(10);
const TRACKER_LATENCY: Duration = Duration::from_millis(10);

/// The fake cell and what it measured of the run.
pub struct Plant {
    pub config: Config,
    arm: Arm,
    pub q: [f64; JOINTS],
    pub now: Duration,
    seq: u64,
    /// Joint locked from the given time.
    pub stuck: Option<(usize, Duration)>,
    /// Axial force the plug needs once inside the socket, N, reached over the lead-in depth, m.
    pub friction_n: f64,
    pub lead_in_m: f64,
    /// The arm moved the plug deeper in the last period: friction acts only while it slides in.
    sliding_in: bool,
    /// Stubbed pin: from this depth (m) the force rises with this stiffness (N/m) without end.
    pub jam: Option<(f64, f64)>,
    socket_home: Vector3<f64>,
    socket_rotation: UnitQuaternion<f64>,
    tracker: VecDeque<TargetReading>,
    target: TargetReading,
    wrench: WrenchReading,
    rng: u64,
    pub peak_force_n: f64,
    pub max_lateral_m: f64,
}

impl Plant {
    /// Arm at the start pose, socket below and in front of the plug, tilted 10 degrees.
    pub fn new(config: &Config) -> Self {
        let arm = Arm::new(&config.arm, config.tool.as_ref().unwrap());
        let tip = arm.tip(&START);
        let axis = UnitQuaternion::from_euler_angles(0.0, 10f64.to_radians(), 0.0)
            * (tip.rotation * Vector3::z());
        let mut plant = Plant {
            config: config.clone(),
            q: START,
            now: Duration::ZERO,
            seq: 0,
            stuck: None,
            friction_n: 30.0,
            lead_in_m: 0.003,
            jam: None,
            sliding_in: false,
            socket_home: tip.translation.vector + Vector3::new(-0.15, 0.05, -0.12),
            socket_rotation: UnitQuaternion::rotation_between(&Vector3::z(), &axis).unwrap(),
            tracker: VecDeque::new(),
            target: TargetReading::default(),
            wrench: WrenchReading::default(),
            rng: 0x2545_f491_4f6c_dd1d,
            peak_force_n: 0.0,
            max_lateral_m: 0.0,
            arm,
        };
        plant.wrench = plant.sample_wrench();
        plant
    }

    /// Uniform noise in [-1, 1] from a fixed-seed xorshift.
    fn noise(&mut self) -> f64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        (self.rng % 2001) as f64 / 1000.0 - 1.0
    }

    /// Socket mouth now: breathing and heartbeat motion across the socket axis.
    pub fn mouth(&self) -> Vector3<f64> {
        let t = self.now.as_secs_f64();
        let offset = 0.002 * (TAU * 0.25 * t).sin() + 0.0005 * (TAU * 1.2 * t).sin();
        self.socket_home + Vector3::new(0.0, offset, 0.0)
    }

    pub fn axis(&self) -> Vector3<f64> {
        self.socket_rotation * Vector3::z()
    }

    /// Plug tip past the socket mouth along the axis, m.
    pub fn depth(&self) -> f64 {
        (self.arm.tip(&self.q).translation.vector - self.mouth()).dot(&self.axis())
    }

    /// Distance from the seat point to the plug tip, m.
    pub fn seat_error(&self) -> f64 {
        let seat = self.mouth() + self.axis() * self.config.socket.seat_depth_m;
        (self.arm.tip(&self.q).translation.vector - seat).norm()
    }

    /// Lateral distance from the plug tip to the socket axis, m.
    fn lateral(&self) -> f64 {
        let r = self.arm.tip(&self.q).translation.vector - self.mouth();
        (r - self.axis() * r.dot(&self.axis())).norm()
    }

    /// Contact force along the axis: friction rising over the lead-in while sliding in, then a stiff seat.
    pub fn axial_force(&self) -> f64 {
        let depth = self.depth();
        if depth <= 0.0 {
            return 0.0;
        }
        let seat = self.config.socket.seat_depth_m;
        let jam = self
            .jam
            .map_or(0.0, |(from, stiffness)| stiffness * (depth - from).max(0.0));
        let friction = if self.sliding_in {
            self.friction_n
        } else {
            0.0
        };
        friction * (depth / self.lead_in_m).min(1.0) + 5e4 * (depth - seat).max(0.0) + jam
    }

    /// Sensor reading: payload weight, contact push along the plug axis, a constant bias and noise, in the flange frame.
    fn sample_wrench(&mut self) -> WrenchReading {
        let rotation = self.arm.flange(&self.q).rotation;
        let mass = self.config.tool.as_ref().unwrap().payload_mass_kg;
        let plug_axis = self.arm.flange_to_tip().rotation * Vector3::z();
        let noise = Vector3::new(self.noise(), self.noise(), self.noise()) * 0.5;
        let force = rotation.inverse() * Vector3::new(0.0, 0.0, mass * 9.81)
            + plug_axis * self.axial_force()
            + Vector3::new(0.3, -0.2, 1.0)
            + noise;
        WrenchReading {
            force: force.into(),
            torque: [0.0; 3],
            stamp: self.now,
        }
    }

    /// Run one control period under `command` and return the frame the controller reads.
    pub fn cycle(&mut self, command: &MotorCommand, state: State) -> Inputs {
        let tip = self.arm.tip(&self.q).translation.vector;
        for i in 0..JOINTS {
            let locked = self
                .stuck
                .is_some_and(|(joint, from)| joint == i && self.now >= from);
            if command.enabled && !locked {
                self.q[i] += command.joint_velocity[i] * DT.as_secs_f64();
            }
        }
        self.now += DT;
        self.sliding_in = (self.arm.tip(&self.q).translation.vector - tip).dot(&self.axis()) > 0.0;
        self.peak_force_n = self.peak_force_n.max(self.axial_force());
        if matches!(state, State::Align | State::Insert) {
            self.max_lateral_m = self.max_lateral_m.max(self.lateral());
        }
        if self
            .now
            .as_nanos()
            .is_multiple_of(TRACKER_PERIOD.as_nanos())
        {
            let noise = Vector3::new(self.noise(), self.noise(), self.noise()) * 0.0002;
            let q = self.socket_rotation.into_inner();
            self.tracker.push_back(TargetReading {
                position: (self.mouth() + noise).into(),
                quat_wxyz: [q.w, q.i, q.j, q.k],
                stamp: self.now,
                valid: true,
            });
        }
        while self
            .tracker
            .front()
            .is_some_and(|r| r.stamp + TRACKER_LATENCY <= self.now)
        {
            self.target = self.tracker.pop_front().unwrap();
        }
        // The force sample of the previous period arrives now: one period of latency.
        let fresh = self.sample_wrench();
        let wrench = std::mem::replace(&mut self.wrench, fresh);
        let per_rad = self.config.encoders.counts_per_rev as f64 / TAU;
        let mut encoders = [EncoderReading::default(); JOINTS];
        for (reading, q) in encoders.iter_mut().zip(self.q) {
            let noise = self.noise().round() as i64;
            *reading = EncoderReading {
                counts: (q * per_rad).round() as i64 + noise,
                valid: true,
            };
        }
        let seq = self.seq;
        self.seq += 1;
        Inputs {
            cycle: CycleInfo {
                seq,
                applied_command_seq: seq,
            },
            frame_lost: false,
            encoders,
            drives: [DriveStatus {
                enabled: command.enabled,
                torque_limited: false,
                torque_nm: 0.0,
            }; JOINTS],
            wrench,
            target: self.target,
        }
    }
}

/// Last command and status of a run.
pub struct Outcome {
    pub command: MotorCommand,
    pub status: ControllerStatus,
    pub insert_s: f64,
}

/// Run the controller against the plant until it finishes or `seconds` pass; `inject` may alter each frame.
pub fn run(
    plant: &mut Plant,
    seconds: f64,
    mut inject: impl FnMut(&mut Inputs, Duration),
) -> Outcome {
    let mut controller = Controller::new(&plant.config);
    let (mut command, mut status) = controller.output();
    let mut insert_s = 0.0;
    while plant.now.as_secs_f64() < seconds && !controller.finished(plant.now) {
        let mut inputs = plant.cycle(&command, controller.state());
        inject(&mut inputs, plant.now);
        (command, status) = controller.step(plant.now, &inputs);
        if controller.state() == State::Insert {
            insert_s += DT.as_secs_f64();
        }
    }
    Outcome {
        command,
        status,
        insert_s,
    }
}
