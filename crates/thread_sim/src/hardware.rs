//! The simulated thread cell: stages, tissue, sensors and faults stepped in lockstep with the bus, logged to MCAP.

use crate::cell::Cell;
use crate::draws::Draws;
use crate::faults::{Change, Schedule};
use crate::motion::SurfaceMotion;
use crate::patch::{Patch, Vessel2};
use crate::rng::{Rng64, Stream};
use crate::scenario::{FaultKind, Scenario, Trigger};
use crate::sensors::{Camera, DepthSensor, LinearEncoder, LoadCell};
use crate::telemetry::{Telemetry, Topic};
use crate::tissue::{Attempt, Needle, NeedleEvent, TissueParams};
use proto::thread::v1::{
    Command, Drive as DriveMsg, Event, Insertion, RunInfo, SensorFrame, SurfaceMap, Truth,
};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use sim::devices::Drive;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// A vessel missed by the first map and found during an insertion: half its length and its radius, um.
const LATE_VESSEL_HALF_UM: f64 = 150.0;
const LATE_VESSEL_RADIUS_UM: f64 = 12.0;

/// The parts of `models/thread_robot.toml` the hardware models use.
#[derive(Debug, Deserialize)]
pub struct CellConfig {
    pub geometry: Geometry,
    pub encoders: Encoders,
    pub drives: Drives,
}

#[derive(Debug, Deserialize)]
pub struct Geometry {
    pub holder_release_um: f64,
}

#[derive(Debug, Deserialize)]
pub struct Encoders {
    pub resolution_nm: [f64; 5],
}

#[derive(Debug, Deserialize)]
pub struct Drives {
    pub rated_force_n: [f64; 5],
    pub velocity_kp: [f64; 5],
    pub velocity_ki: [f64; 5],
}

/// Everything a run is made from.
pub struct Setup {
    pub scenario: Scenario,
    pub scenario_text: String,
    /// Folder of the scenario file: a motion trace path is relative to it.
    pub scenario_dir: PathBuf,
    /// Folder with `thread_cell.xml` and `thread_robot.toml`.
    pub models: PathBuf,
    pub seed: u64,
    pub out: PathBuf,
}

/// Counts of a finished run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunStats {
    pub cycles: u64,
    pub sim_time_ns: u64,
    pub wall_s: f64,
}

struct Rngs {
    depth: Rng64,
    force: Rng64,
    camera: Rng64,
    encoders: Rng64,
    patch: Rng64,
}

/// The hardware of one run.
pub struct Hardware {
    cell: Cell,
    drives: Vec<Drive>,
    free_damping: [f64; 5],
    encoders: Vec<LinearEncoder>,
    depth: DepthSensor,
    load: LoadCell,
    camera: Camera,
    motion: SurfaceMotion,
    needle: Needle,
    patch: Patch,
    faults: Schedule,
    rng: Rngs,
    log: Telemetry,
    maps: Vec<SurfaceMap>,
    map_sent: u32,
    placed: Vec<i32>,
    attempt_targets: Vec<i32>,
    oct_offset_m: f64,
    um_per_px: f64,
    origin: [f64; 2],
    calibration: [f64; 2],
    map_noise_px: f64,
    threads: u32,
    holder_release_m: f64,
    surface: [f64; 3],
    period: u64,
    period_ns: u64,
    steps: u32,
    dt: f64,
    end_ns: u64,
    velocity: [f64; 5],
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
        let text = std::fs::read_to_string(setup.models.join("thread_robot.toml"))
            .map_err(|e| format!("thread_robot.toml: {e}"))?;
        let config: CellConfig =
            toml::from_str(&text).map_err(|e| format!("thread_robot.toml: {e}"))?;
        let mut cell = Cell::load(&setup.models.join("thread_cell.xml"), s.physics_dt_s)?;
        let mut draws = Draws::new(setup.seed);
        let motion = SurfaceMotion::new(
            &s.motion,
            &mut draws,
            setup.seed,
            s.duration_s + 2.0,
            &setup.scenario_dir,
        )?;
        let tissue = TissueParams::draw(&s.tissue, &mut draws);
        let patch = Patch::new(&s.patch, &mut draws, setup.seed);
        let dev = &s.devices;
        let calibration = [
            draws.take("camera_calibration_x_um", dev.camera_calibration_um),
            draws.take("camera_calibration_y_um", dev.camera_calibration_um),
        ];
        let surface = motion.displacement(0.0).map(|v| v * 1e-6);
        let hold = cell.holding_force();
        let free_damping: [f64; 5] = std::array::from_fn(|a| cell.damping(a));
        let d = &config.drives;
        let period_ns = ns(s.control_period_s);
        let origin = [-s.patch.size_um[0] / 2.0, -s.patch.size_um[1] / 2.0];
        let mut rng = Rngs {
            depth: Rng64::new(setup.seed, Stream::Depth),
            force: Rng64::new(setup.seed, Stream::Force),
            camera: Rng64::new(setup.seed, Stream::Camera),
            encoders: Rng64::new(setup.seed, Stream::Encoders),
            patch: Rng64::new(setup.seed, Stream::Patch),
        };
        let first_map = patch.camera_map(
            dev.camera_um_per_px,
            origin,
            calibration,
            dev.vessel_map_noise_px,
            s.threads,
            &mut rng.patch,
        );
        let (targets, vessels) = patch.truth();
        let mut log = Telemetry::create(&setup.out)?;
        let info = RunInfo {
            scenario: s.name.clone(),
            scenario_sha256: format!("{:x}", Sha256::digest(setup.scenario_text.as_bytes())),
            seed: setup.seed,
            physics_dt_s: s.physics_dt_s,
            control_period_s: s.control_period_s,
            sim_version: env!("CARGO_PKG_VERSION").into(),
            mujoco_version: sim::mujoco::version(),
            params: draws.params.into_iter().collect(),
            targets,
            vessels,
            threads: s.threads,
            motion_source: s.motion.trace.clone().unwrap_or_else(|| "model".into()),
        };
        log.write(Topic::Run, 0, &info)?;
        Ok(Hardware {
            drives: (0..5)
                .map(|a| {
                    Drive::new(
                        d.velocity_kp[a],
                        d.velocity_ki[a],
                        d.rated_force_n[a],
                        hold[a],
                    )
                })
                .collect(),
            free_damping,
            encoders: config
                .encoders
                .resolution_nm
                .iter()
                .map(|r| LinearEncoder::new(r * 1e-9, dev.encoder_noise_counts))
                .collect(),
            depth: DepthSensor::new(
                dev.oct_rate_hz,
                ns(dev.oct_latency_ms * 1e-3),
                dev.oct_noise_um,
                dev.oct_range_um,
            ),
            load: LoadCell::new(
                dev.force_noise_mn,
                u64::from(dev.force_latency_periods) * period_ns,
            ),
            camera: Camera::new(
                dev.camera_rate_hz,
                ns(dev.camera_latency_ms * 1e-3),
                dev.camera_noise_px,
            ),
            motion,
            needle: Needle::new(tissue),
            patch,
            faults: Schedule::new(&s.faults),
            rng,
            log,
            maps: vec![first_map],
            map_sent: 0,
            placed: Vec::new(),
            attempt_targets: Vec::new(),
            oct_offset_m: dev.oct_offset_um * 1e-6,
            um_per_px: dev.camera_um_per_px,
            origin,
            calibration,
            map_noise_px: dev.vessel_map_noise_px,
            threads: s.threads,
            holder_release_m: config.geometry.holder_release_um * 1e-6,
            surface,
            period: 0,
            period_ns,
            steps: s.steps_per_period(),
            dt: s.physics_dt_s,
            end_ns: ns(s.duration_s),
            velocity: [0.0; 5],
            enabled: true,
            applied_seq: 0,
            started: None,
            cell,
        })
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
        self.log.write(Topic::Command, t0, cmd)?;
        self.velocity = std::array::from_fn(|a| cmd.axis_velocity.get(a).copied().unwrap_or(0.0));
        self.enabled = cmd.drives_enabled;
        self.applied_seq = cmd.seq;
        self.run_period()?;
        self.period += 1;
        let now = self.now_ns();
        let active: Vec<FaultKind> = self.faults.active().map(|f| f.kind).collect();
        let delay_ns = self
            .faults
            .active()
            .filter(|f| f.kind == FaultKind::LatencySpike)
            .map(|f| ns(f.delay_ms.unwrap_or(0.0) * 1e-3))
            .max()
            .unwrap_or(0);
        let tip = self.cell.tip();
        let w = (-self.oct_offset_m / self.needle.params().dimple_extent).exp();
        let seen = self.surface[2] - w * self.needle.deflection();
        let gap_um = (tip[2] - seen) * 1e6;
        self.depth.sample(
            now,
            gap_um,
            active.contains(&FaultKind::DepthDropout),
            &mut self.rng.depth,
        );
        self.load
            .sample(now, self.needle.force() * 1e3, &mut self.rng.force);
        let shift = [
            self.surface[0] * 1e6 / self.um_per_px,
            self.surface[1] * 1e6 / self.um_per_px,
        ];
        let version = self.maps.len() as u32;
        self.camera
            .sample(now, shift, version, &self.placed, &mut self.rng.camera);
        let q = self.cell.q();
        let mut glitch = [0i64; 5];
        for f in self
            .faults
            .active()
            .filter(|f| f.kind == FaultKind::EncoderGlitch)
        {
            glitch[f.axis.unwrap_or(0)] += f.counts.unwrap_or(0);
        }
        let encoders = (0..5)
            .map(|a| self.encoders[a].read(q[a], glitch[a], &mut self.rng.encoders))
            .collect();
        let mut camera = self.camera.reading(now);
        if camera.valid && camera.map_version > self.map_sent {
            self.map_sent = camera.map_version;
            camera.map = Some(self.maps[camera.map_version as usize - 1].clone());
        }
        let frame = SensorFrame {
            seq: cmd.seq,
            sim_time_ns: now,
            frame_lost: false,
            applied_command_seq: self.applied_seq,
            encoders,
            drives: self
                .drives
                .iter()
                .map(|d| {
                    let s = d.status();
                    DriveMsg {
                        enabled: s.enabled,
                        force_limited: s.torque_limited,
                        force_n: s.torque_nm,
                    }
                })
                .collect(),
            depth: Some(self.depth.reading(now, delay_ns)),
            needle_force: Some(self.load.reading(now)),
            camera: Some(camera),
        };
        self.log.write(Topic::Sensors, now, &frame)?;
        let truth = self.truth(now, &active);
        self.log.write(Topic::Truth, now, &truth)?;
        Ok(frame)
    }

    fn run_period(&mut self) -> Result<(), String> {
        for (a, drive) in self.drives.iter_mut().enumerate() {
            drive.start_period(self.enabled);
            self.cell.set_braked(a, !self.enabled, self.free_damping[a]);
        }
        let dt_ns = ns(self.dt);
        for s in 0..self.steps {
            let step_ns = (self.period * u64::from(self.steps) + u64::from(s) + 1) * dt_ns;
            let t = step_ns as f64 * 1e-9;
            let changes = self.faults.update(step_ns);
            for c in changes {
                self.apply(c)?;
            }
            let qd = self.cell.qd();
            let force: [f64; 5] = std::array::from_fn(|a| {
                self.drives[a].update(self.velocity[a], qd[a], self.dt, None)
            });
            self.surface = self.motion.displacement(t).map(|v| v * 1e-6);
            self.cell.step(&force, self.needle.force(), self.surface);
            let holder_open = self.cell.q()[4] > self.holder_release_m;
            let events = self
                .needle
                .step(t, self.dt, self.surface, self.cell.tip(), holder_open);
            for e in events {
                self.needle_event(e, step_ns)?;
            }
        }
        self.cell.update_outputs();
        Ok(())
    }

    fn event(
        &mut self,
        time_ns: u64,
        kind: &str,
        name: &str,
        detail: String,
    ) -> Result<(), String> {
        let e = Event {
            sim_time_ns: time_ns,
            kind: kind.into(),
            name: name.into(),
            detail,
        };
        self.log.write(Topic::Events, time_ns, &e)
    }

    fn needle_event(&mut self, e: NeedleEvent, time_ns: u64) -> Result<(), String> {
        let (kind, n, trigger) = match &e {
            NeedleEvent::Contact(n) => ("contact", *n, Some(Trigger::Contact)),
            NeedleEvent::Puncture(n) => ("puncture", *n, Some(Trigger::Puncture)),
            NeedleEvent::Release(n) => ("release", *n, Some(Trigger::Release)),
            NeedleEvent::Freed(n) => ("needle_freed", *n, None),
            NeedleEvent::Dropped(n) => ("thread_dropped", *n, None),
            NeedleEvent::Ended(a) => ("needle_out", a.number, None),
        };
        if let NeedleEvent::Contact(_) = e {
            let p = self.surface_point();
            self.attempt_targets.push(self.patch.nearest(p));
        }
        if let Some(trigger) = trigger {
            self.faults.on_event(trigger, n, time_ns);
        }
        self.event(time_ns, kind, &format!("attempt {n}"), String::new())?;
        if let NeedleEvent::Ended(a) = e {
            let target = self
                .attempt_targets
                .get(a.number as usize - 1)
                .copied()
                .unwrap_or(-1);
            if a.released {
                self.placed.push(target);
            }
            self.log
                .write(Topic::Insertions, time_ns, &insertion(&a, target, time_ns))?;
        }
        Ok(())
    }

    /// Needle tip in the tissue frame, um.
    fn surface_point(&self) -> [f64; 2] {
        let tip = self.cell.tip();
        [
            (tip[0] - self.surface[0]) * 1e6,
            (tip[1] - self.surface[1]) * 1e6,
        ]
    }

    fn apply(&mut self, c: Change) -> Result<(), String> {
        let f = self.faults.fault(c.index).clone();
        let t = c.time_ns as f64 * 1e-9;
        let mut detail = String::new();
        if c.started {
            match c.kind {
                FaultKind::Arrhythmia => self.motion.add_beat(t, f.amplitude_um.unwrap_or(0.0)),
                FaultKind::MotionSurge => self.motion.add_bump(
                    t,
                    f.duration_s.unwrap_or(0.8),
                    f.amplitude_um.unwrap_or(0.0),
                ),
                FaultKind::NeedleStuck => self.needle.set_stuck(f.break_force_mn.map(|b| b * 1e-3)),
                FaultKind::ThreadNotReleased => self.needle.set_hold_thread(true),
                FaultKind::VesselTooClose => {
                    let p = self.surface_point();
                    let x = p[0] + f.offset_um.unwrap_or(30.0);
                    let (y0, y1) = (p[1] - LATE_VESSEL_HALF_UM, p[1] + LATE_VESSEL_HALF_UM);
                    self.patch.vessels.push(Vessel2 {
                        points: vec![[x, y0], [x, y1]],
                        radius: LATE_VESSEL_RADIUS_UM,
                    });
                    let map = self.patch.camera_map(
                        self.um_per_px,
                        self.origin,
                        self.calibration,
                        self.map_noise_px,
                        self.threads,
                        &mut self.rng.patch,
                    );
                    self.maps.push(map);
                    detail = format!(
                        "vessel from ({x:.1}, {y0:.1}) to ({x:.1}, {y1:.1}) um, radius {LATE_VESSEL_RADIUS_UM} um (tissue frame)"
                    );
                }
                FaultKind::DepthDropout | FaultKind::LatencySpike | FaultKind::EncoderGlitch => {}
            }
        } else {
            match c.kind {
                FaultKind::NeedleStuck => self.needle.set_stuck(None),
                FaultKind::ThreadNotReleased => self.needle.set_hold_thread(false),
                _ => {}
            }
        }
        let kind = if c.started {
            "fault_start"
        } else {
            "fault_end"
        };
        self.event(c.time_ns, kind, c.kind.name(), detail)
    }

    fn truth(&self, now: u64, active: &[FaultKind]) -> Truth {
        let um = |v: f64| v * 1e6;
        let tip = self.cell.tip();
        Truth {
            sim_time_ns: now,
            axis_um: self.cell.q().map(um).to_vec(),
            axis_um_s: self.cell.qd().map(um).to_vec(),
            surface_um: self.surface.map(um).to_vec(),
            tip_um: tip.map(um).to_vec(),
            dimple_um: um(self.needle.deflection()),
            tip_depth_um: um(self.needle.depth()),
            contact: self.needle.contact().name().into(),
            needle_force_mn: self.needle.force() * 1e3,
            lateral_drag_um: um(self.needle.lateral_drag()),
            thread_on_needle: self.needle.thread_on_needle(),
            active_faults: active.iter().map(|k| k.name().to_string()).collect(),
        }
    }

    /// Log the end of the run and close the log.
    pub fn finish(mut self, reason: &str) -> Result<RunStats, String> {
        let now = self.now_ns();
        self.event(now, "run_end", "", reason.into())?;
        self.log.finish()?;
        Ok(RunStats {
            cycles: self.period,
            sim_time_ns: now,
            wall_s: self.started.map_or(0.0, |t| t.elapsed().as_secs_f64()),
        })
    }
}

fn insertion(a: &Attempt, target: i32, time_ns: u64) -> Insertion {
    let um = |v: f64| v * 1e6;
    Insertion {
        sim_time_ns: time_ns,
        attempt: a.number as i32,
        target,
        punctured: a.punctured,
        released: a.released,
        entry_um: a.entry.map(um).to_vec(),
        anchor_um: a.anchor.map(um).to_vec(),
        contact_s: a.contact_s,
        puncture_s: a.puncture_s,
        release_s: a.release_s,
        out_s: a.out_s,
        peak_force_mn: a.peak_force * 1e3,
        puncture_force_mn: a.puncture_force * 1e3,
        dimple_at_puncture_um: um(a.dimple_at_puncture),
        rel_speed_at_puncture_um_s: um(a.rel_speed_at_puncture),
        surface_speed_at_puncture_um_s: um(a.surface_speed_at_puncture),
        max_lateral_drag_um: um(a.max_lateral_drag),
        max_depth_um: um(a.max_depth),
    }
}

/// Default models folder of this repository.
pub fn default_models() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models")
}
