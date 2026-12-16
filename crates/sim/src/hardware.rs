//! The simulated hardware: physics, devices and faults stepped in lockstep with the bus, logged to MCAP.

use crate::cell::{Cell, Sine};
use crate::devices::{
    ActuatorsConfig, Encoder, Fidelity, FidelityConfig, ForceTorque, JointDrive, Tracker,
};
use crate::faults::{Effects, FaultSchedule};
use crate::geometry::{mat_mul, norm, rpy_to_mat, Pose};
use crate::mujoco;
use crate::rng::{SeededRng, Stream};
use crate::scenario::Scenario;
use crate::telemetry::{Telemetry, Topic};
use proto::v1::{Command, Event, RunInfo, SensorFrame, Truth};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};
use std::time::Instant;

/// The parts of `models/robot.toml` the hardware models use.
#[derive(Debug, Deserialize)]
pub struct RobotConfig {
    pub encoders: EncodersConfig,
    pub drives: DrivesConfig,
    pub fidelity: FidelityConfig,
    pub actuators: ActuatorsConfig,
}

/// Encoder resolution.
#[derive(Debug, Deserialize)]
pub struct EncodersConfig {
    pub counts_per_rev: u64,
}

/// Drive ratings and velocity loop gains, per joint.
#[derive(Debug, Deserialize)]
pub struct DrivesConfig {
    pub rated_torque_nm: [f64; 6],
    pub velocity_kp: [f64; 6],
    pub velocity_ki: [f64; 6],
}

/// Everything a run is made from.
pub struct Setup {
    pub scenario: Scenario,
    /// Scenario file text, hashed into the run log.
    pub scenario_text: String,
    /// Folder with `cell.xml` and `robot.toml`.
    pub models: PathBuf,
    pub seed: u64,
    pub out: PathBuf,
    /// Overrides the scenario's and robot.toml's fidelity.
    pub fidelity: Option<Fidelity>,
}

/// Counts of a finished run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunStats {
    pub cycles: u64,
    pub physics_steps: u64,
    pub sim_time_ns: u64,
    /// Wall time from the first command to the end, s (not logged).
    pub wall_s: f64,
}

/// The hardware of one run.
pub struct Hardware {
    cell: Cell,
    fidelity: Fidelity,
    timing: FidelityConfig,
    drives: Vec<JointDrive>,
    encoders: Vec<Encoder>,
    ft: ForceTorque,
    tracker: Tracker,
    faults: FaultSchedule,
    rng_encoders: SeededRng,
    rng_ft: SeededRng,
    rng_tracker: SeededRng,
    rng_motor: SeededRng,
    rng_timing: SeededRng,
    log: Telemetry,
    period: u64,
    period_ns: u64,
    steps: u32,
    dt: f64,
    end_ns: u64,
    velocity: [f64; 6],
    /// Velocity the drives run on until this period's command takes effect.
    applied: [f64; 6],
    enabled: bool,
    applied_seq: u64,
    started: Option<Instant>,
}

fn ns(s: f64) -> u64 {
    (s * 1e9).round() as u64
}

impl Hardware {
    /// Build the cell for this scenario and seed, draw the randomized values and open the log.
    pub fn new(setup: Setup) -> Result<Hardware, String> {
        let s = &setup.scenario;
        let robot_text = std::fs::read_to_string(setup.models.join("robot.toml"))
            .map_err(|e| format!("robot.toml: {e}"))?;
        let robot: RobotConfig =
            toml::from_str(&robot_text).map_err(|e| format!("robot.toml: {e}"))?;
        let fidelity = setup.fidelity.or(s.fidelity).unwrap_or(robot.fidelity.mode);
        let dt = robot.fidelity.physics_dt(fidelity, s.physics_dt_s);
        let steps = crate::devices::steps_per_period(s.control_period_s, dt)?;
        let mut cell = Cell::load(&setup.models.join("cell.xml"), dt)?;
        if let Some(q) = s.start.joint_positions_rad {
            cell.set_arm(&q);
        }
        let mut draw = SeededRng::new(setup.seed, Stream::Randomize);
        if let Some(range) = s.randomize.rail_friction {
            cell.set_rail_friction(draw.uniform(range));
        }
        let mut offset = |range: Option<[f64; 2]>| range.map_or(0.0, |r| draw.uniform(r));
        let offset_mm: [f64; 3] = std::array::from_fn(|_| offset(s.randomize.socket_offset_mm));
        let yaw_deg = offset(s.randomize.socket_yaw_deg);
        let [roll, pitch, yaw] = s.socket.rpy_deg.map(f64::to_radians);
        let rest = Pose {
            position: std::array::from_fn(|i| s.socket.position_m[i] + offset_mm[i] / 1000.0),
            rotation: mat_mul(
                &rpy_to_mat(0.0, 0.0, yaw_deg.to_radians()),
                &rpy_to_mat(roll, pitch, yaw),
            ),
        };
        let motion = s
            .socket
            .motion
            .iter()
            .map(|m| Sine {
                axis: m.axis.map(|a| a / norm(m.axis)),
                amplitude_m: m.amplitude_mm / 1000.0,
                frequency_hz: m.frequency_hz,
                phase_rad: (m.phase_deg + offset(s.randomize.motion_phase_deg)).to_radians(),
            })
            .collect();
        cell.set_socket(rest, motion);
        cell.set_debris(s.socket.debris);
        let hold = cell.holding_torque();
        let q0 = cell.q();
        let drives: Vec<JointDrive> = (0..6)
            .map(|j| JointDrive::new(fidelity, j, &robot.drives, &robot.actuators, q0[j], hold[j]))
            .collect();
        if fidelity == Fidelity::High {
            cell.use_actuators(std::array::from_fn(|j| drives[j].link_damping()));
        }
        let period_ns = ns(s.control_period_s);
        let dev = &s.devices;
        let mut log = Telemetry::create(&setup.out)?;
        let info = RunInfo {
            scenario: s.name.clone(),
            scenario_sha256: format!("{:x}", Sha256::digest(setup.scenario_text.as_bytes())),
            seed: setup.seed,
            physics_dt_s: dt,
            control_period_s: s.control_period_s,
            sim_version: env!("CARGO_PKG_VERSION").into(),
            mujoco_version: mujoco::version(),
            seat_depth_m: cell.seat_depth(),
            fidelity: match fidelity {
                Fidelity::Ideal => proto::v1::Fidelity::Ideal,
                Fidelity::High => proto::v1::Fidelity::High,
            } as i32,
        };
        log.write(Topic::Run, 0, &info)?;
        Ok(Hardware {
            fidelity,
            timing: robot.fidelity,
            drives,
            encoders: (0..6)
                .map(|_| Encoder::new(robot.encoders.counts_per_rev, dev.encoder_noise_counts))
                .collect(),
            ft: ForceTorque::new(
                dev.ft_noise_n,
                u64::from(dev.ft_latency_periods) * period_ns,
            ),
            tracker: Tracker::new(
                dev.tracker_noise_mm / 1000.0,
                dev.tracker_rate_hz,
                u64::from(dev.tracker_latency_periods) * period_ns,
            ),
            faults: FaultSchedule::new(s.faults.clone(), period_ns),
            rng_encoders: SeededRng::new(setup.seed, Stream::Encoders),
            rng_ft: SeededRng::new(setup.seed, Stream::ForceTorque),
            rng_tracker: SeededRng::new(setup.seed, Stream::Tracker),
            rng_motor: SeededRng::new(setup.seed, Stream::MotorEncoders),
            rng_timing: SeededRng::new(setup.seed, Stream::Timing),
            log,
            period: 0,
            period_ns,
            steps: steps as u32,
            dt,
            end_ns: ns(s.duration_s),
            velocity: [0.0; 6],
            applied: [0.0; 6],
            enabled: true,
            applied_seq: 0,
            started: None,
            cell,
        })
    }

    /// Control period, ns.
    pub fn period_ns(&self) -> u64 {
        self.period_ns
    }

    /// Sim time at the start of the next period, ns.
    pub fn now_ns(&self) -> u64 {
        self.period * self.period_ns
    }

    /// True once the scenario duration is reached.
    pub fn done(&self) -> bool {
        self.now_ns() >= self.end_ns
    }

    /// One bus cycle: apply command k, run one control period, answer frame k.
    pub fn cycle(&mut self, cmd: &Command) -> Result<SensorFrame, String> {
        let t0 = self.now_ns();
        self.started.get_or_insert_with(Instant::now);
        let (fx, changes) = self.faults.period(self.period);
        for c in changes {
            let kind = if c.started {
                "fault_start"
            } else {
                "fault_end"
            };
            let event = Event {
                sim_time_ns: c.time_ns,
                kind: kind.into(),
                name: c.name.into(),
                detail: c.detail,
            };
            self.log.write(Topic::Events, c.time_ns, &event)?;
        }
        self.log.write(Topic::Command, t0, cmd)?;
        if !fx.command_lost {
            self.velocity =
                std::array::from_fn(|j| cmd.joint_velocity.get(j).copied().unwrap_or(0.0));
            self.enabled = cmd.drives_enabled;
            self.applied_seq = cmd.seq;
        }
        self.run_period(&fx);
        self.period += 1;
        let now = self.now_ns();
        self.ft
            .sample(now, self.cell.wrench(), fx.ft_bias_n, &mut self.rng_ft);
        self.tracker
            .sample(now, self.cell.socket(), &mut self.rng_tracker);
        let q = self.cell.q();
        let encoders = (0..6)
            .map(|j| self.encoders[j].read(q[j], fx.encoder_dropout[j], &mut self.rng_encoders))
            .collect();
        let frame = if fx.frame_lost {
            SensorFrame {
                seq: cmd.seq,
                sim_time_ns: now,
                frame_lost: true,
                ..Default::default()
            }
        } else {
            SensorFrame {
                seq: cmd.seq,
                sim_time_ns: now,
                frame_lost: false,
                applied_command_seq: self.applied_seq,
                encoders,
                drives: self.drives.iter().map(JointDrive::status).collect(),
                wrench: Some(self.ft.reading(now, fx.ft_delay_ns)),
                target: Some(self.tracker.reading(now, fx.tracker_delay_ns)),
            }
        };
        self.log.write(Topic::Sensors, now, &frame)?;
        let truth = self.truth(now, &fx);
        self.log.write(Topic::Truth, now, &truth)?;
        Ok(frame)
    }

    fn run_period(&mut self, fx: &Effects) {
        // A brake locks the link at ideal fidelity; at high fidelity it holds the motor and the link hangs on the gear.
        let link_braked = !self.enabled && self.fidelity == Fidelity::Ideal;
        for (j, drive) in self.drives.iter_mut().enumerate() {
            drive.start_period(self.enabled);
            self.cell
                .set_joint_locked(j, link_braked || fx.stuck_joint[j]);
        }
        // The command takes effect a seeded number of whole physics steps into the period (none at ideal fidelity).
        let delay = self.timing.draw_delay(
            self.fidelity,
            self.dt,
            self.steps as usize,
            &mut self.rng_timing,
        );
        for s in 0..self.steps {
            if s as usize == delay {
                self.applied = self.velocity;
            }
            let step = self.period * u64::from(self.steps) + u64::from(s);
            let (q, qd) = (self.cell.q(), self.cell.qd());
            let torque = std::array::from_fn(|j| {
                self.drives[j].torque(
                    self.applied[j],
                    q[j],
                    qd[j],
                    self.dt,
                    fx.torque_limit_nm[j],
                    &mut self.rng_motor,
                )
            });
            self.cell.step(step as f64 * self.dt, &torque);
        }
        self.cell.update_outputs();
    }

    fn truth(&self, now: u64, fx: &Effects) -> Truth {
        let pose = |p: Pose| p.position.iter().chain(&p.quat_wxyz()).copied().collect();
        let (axial, lateral) = self.cell.payload_force();
        Truth {
            sim_time_ns: now,
            q: self.cell.q().to_vec(),
            qd: self.cell.qd().to_vec(),
            tool_pose: pose(self.cell.tip()),
            socket_pose: pose(self.cell.socket()),
            insertion_depth_m: self.cell.insertion_depth(),
            axial_force_n: axial,
            lateral_force_n: lateral,
            active_faults: fx.active.iter().map(|n| n.to_string()).collect(),
        }
    }

    /// Log the end of the run and close the log.
    pub fn finish(mut self, reason: &str) -> Result<RunStats, String> {
        let now = self.now_ns();
        let event = Event {
            sim_time_ns: now,
            kind: "run_end".into(),
            name: String::new(),
            detail: reason.into(),
        };
        self.log.write(Topic::Events, now, &event)?;
        self.log.finish()?;
        Ok(RunStats {
            cycles: self.period,
            physics_steps: self.period * u64::from(self.steps),
            sim_time_ns: now,
            wall_s: self.started.map_or(0.0, |t| t.elapsed().as_secs_f64()),
        })
    }
}

/// Default models folder of this repository.
pub fn default_models() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::{Fault, FaultKind, LossDirection};

    fn hardware(edit: impl FnOnce(&mut Scenario), dir: &Path) -> Hardware {
        let text = include_str!("../../../scenarios/nominal.toml").to_string();
        let mut scenario = Scenario::parse(&text).unwrap();
        edit(&mut scenario);
        let setup = Setup {
            scenario,
            scenario_text: text,
            models: default_models(),
            seed: 1,
            out: dir.join("run.mcap"),
            fidelity: None,
        };
        Hardware::new(setup).unwrap()
    }

    fn command(seq: u64, joint_velocity: Vec<f64>) -> Command {
        Command {
            seq,
            joint_velocity,
            drives_enabled: true,
            status: None,
        }
    }

    fn loss(direction: LossDirection) -> Fault {
        Fault {
            kind: FaultKind::MessageLoss,
            start_s: 0.004,
            duration_s: None,
            joint: None,
            force_n: None,
            delay_ms: None,
            sensor: None,
            limit_nm: None,
            direction: Some(direction),
            count: Some(2),
        }
    }

    #[test]
    fn zero_velocity_holds_the_arm() {
        let dir = tempfile::tempdir().unwrap();
        let mut h = hardware(|_| {}, dir.path());
        let q0 = h.cell.q();
        for k in 0..250 {
            let f = h.cycle(&command(k, vec![0.0; 6])).unwrap();
            assert_eq!(
                (f.seq, f.applied_command_seq, f.sim_time_ns),
                (k, k, (k + 1) * 2_000_000)
            );
        }
        let drift = h
            .cell
            .q()
            .iter()
            .zip(q0)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(drift < 1e-3, "{drift}");
        assert!(h.tracker.reading(h.now_ns(), 0).valid);
    }

    #[test]
    fn commanded_velocity_moves_the_joint() {
        let dir = tempfile::tempdir().unwrap();
        let mut h = hardware(|_| {}, dir.path());
        let q0 = h.cell.q()[5];
        for k in 0..250 {
            h.cycle(&command(k, vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.2]))
                .unwrap();
        }
        let moved = h.cell.q()[5] - q0;
        assert!((moved - 0.1).abs() < 0.005, "{moved}");
    }

    #[test]
    fn lost_commands_keep_the_old_one() {
        let dir = tempfile::tempdir().unwrap();
        let mut h = hardware(
            |s| s.faults = vec![loss(LossDirection::Command)],
            dir.path(),
        );
        let applied: Vec<u64> = (0..6)
            .map(|k| {
                h.cycle(&command(k, vec![0.0; 6]))
                    .unwrap()
                    .applied_command_seq
            })
            .collect();
        assert_eq!(applied, [0, 1, 1, 1, 4, 5]);
    }

    #[test]
    fn lost_frames_carry_only_seq_and_time() {
        let dir = tempfile::tempdir().unwrap();
        let mut h = hardware(|s| s.faults = vec![loss(LossDirection::Sensor)], dir.path());
        let frames: Vec<SensorFrame> = (0..4)
            .map(|k| h.cycle(&command(k, vec![0.0; 6])).unwrap())
            .collect();
        assert!(!frames[1].frame_lost && frames[2].frame_lost);
        assert_eq!(
            frames[2],
            SensorFrame {
                seq: 2,
                sim_time_ns: 6_000_000,
                frame_lost: true,
                ..Default::default()
            }
        );
    }

    #[test]
    fn same_seed_same_randomization_other_seed_differs() {
        let dir = tempfile::tempdir().unwrap();
        let socket = |seed| {
            let text = include_str!("../../../scenarios/nominal.toml").to_string();
            let scenario = Scenario::parse(&text).unwrap();
            let out = dir.path().join(format!("{seed}.mcap"));
            Hardware::new(Setup {
                scenario,
                scenario_text: text,
                models: default_models(),
                seed,
                out,
                fidelity: None,
            })
            .unwrap()
            .cell
            .socket()
        };
        assert_eq!(socket(3), socket(3));
        assert_ne!(socket(3).position, socket(4).position);
    }
}
