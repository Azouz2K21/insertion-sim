//! Thread-insertion controller: a pure `step(time, inputs) -> (command, status)`; see docs/thread-insertion.md.

use crate::config::Config;
use crate::estimator::Estimator;
use crate::plan::{self, PlanTarget};
use hal::thread::{
    CameraReading, DepthReading, DriveStatus, EncoderReading, ForceReading, StageCommand,
    SurfaceMap, ThreadStatus, AXES, P, W, X, Y, Z,
};
use std::collections::VecDeque;
use std::time::Duration;

/// Everything the controller reads in one cycle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Inputs {
    pub encoders: [EncoderReading; AXES],
    pub drives: [DriveStatus; AXES],
    pub depth: DepthReading,
    pub force: ForceReading,
    pub camera: CameraReading,
    /// The newest surface map and its version.
    pub map: Option<(u32, SurfaceMap)>,
}

/// How the surface motion is compensated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Track the motion model evaluated ahead of the newest sample: latency compensated.
    Predict,
    /// Track the model at the time of the newest sample: latency not compensated.
    Delayed,
    /// No tracking and no gating: insert relative to the mean surface.
    None,
}

impl Mode {
    pub fn parse(s: &str) -> Option<Mode> {
        match s {
            "predict" => Some(Mode::Predict),
            "delayed" => Some(Mode::Delayed),
            "none" => Some(Mode::None),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Mode::Predict => "predict",
            Mode::Delayed => "delayed",
            Mode::None => "none",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Acquire,
    Move,
    Track,
    Insert,
    Release,
    Retract,
    Verify,
    Done,
    SafeRetract,
    SafeStop,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            State::Acquire => "Acquire",
            State::Move => "Move",
            State::Track => "Track",
            State::Insert => "Insert",
            State::Release => "Release",
            State::Retract => "Retract",
            State::Verify => "Verify",
            State::Done => "Done",
            State::SafeRetract => "SafeRetract",
            State::SafeStop => "SafeStop",
        }
    }
}

/// How SafeRetract takes the needle out.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Exit {
    /// Up along the needle in the stage frame by `distance` um from `from` um.
    Lift { from: f64, distance: f64 },
    /// Force-limited extraction of a gripped needle, relative to the predicted surface.
    Extract,
    /// Stage position not trusted: drive the insertion axis up open loop until `until` s.
    Blind { until: f64 },
}

/// One cycle record for looking up past tip heights and contact.
#[derive(Clone, Copy, Debug)]
struct Past {
    t: f64,
    tip_z: f64,
    contact: bool,
    bias: f64,
}

/// The controller.
pub struct Controller {
    cfg: Config,
    mode: Mode,
    period: f64,
    state: State,
    entered: f64,
    fault: String,
    est: Estimator,
    map_version: u32,
    map: Option<SurfaceMap>,
    plan: Vec<PlanTarget>,
    current: Option<PlanTarget>,
    finished_ids: Vec<i32>,
    skipped: Vec<String>,
    pos: [f64; AXES],
    counts: Option<[i64; AXES]>,
    vel: [f64; AXES],
    hold: [f64; AXES],
    history: VecDeque<Past>,
    depth_count: u64,
    newest_stamp: f64,
    last_valid: f64,
    invalid_since: Option<f64>,
    camera_count: u64,
    placed: Vec<i32>,
    force: f64,
    offset: f64,
    z_ref: f64,
    goal: [f64; 2],
    gap_ref: f64,
    xi_ref: f64,
    punctured: bool,
    peak_force: f64,
    dimple: Vec<[f64; 3]>,
    w_fit: [f64; 2],
    k: f64,
    /// Tissue damping from the dimple fit, mN s/mm.
    c_visc: f64,
    beta: f64,
    w: f64,
    xi_est: f64,
    u_est: f64,
    holder: f64,
    exit: Exit,
    resume: bool,
    drives_off: bool,
    gate_open: bool,
    surface_ref: (f64, f64),
    tip_ref: f64,
}

/// Prior of the depth sensor's share of the dimple, before the first dimple is seen.
const W_PRIOR: f64 = 0.4;
/// Tissue stiffness prior, N/m (mN/mm), before the first dimple is seen.
const K_PRIOR: f64 = 10.0;
/// References are evaluated this far ahead: one command period plus the drive velocity loop lag, s.
const LEAD_S: f64 = 0.0035;
/// Feedback speed is capped at sqrt(BRAKE a e) so each axis can stop within its error at its acceleration limit.
const BRAKE: f64 = 1.5;
/// Lateral speed below which a move has settled, um/s (the tissue's own lateral motion is a few hundred).
const SETTLED_UM_S: f64 = 1000.0;
/// Tissue relaxation time assumed before the first fit, and the range a fit may give, s.
const TAU_PRIOR_S: f64 = 0.01;
const TAU_RANGE_S: [f64; 2] = [0.004, 0.025];
/// Force above which the needle is taken to touch the tissue, mN.
const CONTACT_MN: f64 = 0.1;

impl Controller {
    pub fn new(cfg: &Config, mode: Mode, control_period_s: f64) -> Controller {
        Controller {
            cfg: cfg.clone(),
            mode,
            period: control_period_s,
            state: State::Acquire,
            entered: 0.0,
            fault: String::new(),
            est: Estimator::new(&cfg.estimator),
            map_version: 0,
            map: None,
            plan: Vec::new(),
            current: None,
            finished_ids: Vec::new(),
            skipped: Vec::new(),
            pos: [0.0; AXES],
            counts: None,
            vel: [0.0; AXES],
            hold: [0.0; AXES],
            history: VecDeque::new(),
            depth_count: 0,
            newest_stamp: 0.0,
            last_valid: 0.0,
            invalid_since: None,
            camera_count: 0,
            placed: Vec::new(),
            force: 0.0,
            offset: 0.0,
            z_ref: 0.0,
            goal: [0.0; 2],
            gap_ref: 0.0,
            xi_ref: 0.0,
            punctured: false,
            peak_force: 0.0,
            dimple: Vec::new(),
            w_fit: [0.0; 2],
            k: K_PRIOR,
            c_visc: K_PRIOR * TAU_PRIOR_S,
            beta: cfg.controller.stiffening_prior_per_mm,
            w: W_PRIOR,
            xi_est: 0.0,
            u_est: 0.0,
            holder: 0.0,
            exit: Exit::Lift {
                from: 0.0,
                distance: 0.0,
            },
            resume: false,
            drives_off: false,
            gate_open: false,
            surface_ref: (0.0, 0.0),
            tip_ref: 0.0,
        }
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// True once Done or SafeStop has been held long enough.
    pub fn finished(&self, now: Duration) -> bool {
        matches!(self.state, State::Done | State::SafeStop)
            && now.as_secs_f64() - self.entered >= self.cfg.faults.end_hold_s
    }

    fn tip_z(&self) -> f64 {
        self.cfg.geometry.tip_home_um[2] + self.pos[Z] + self.pos[W]
    }

    fn tip_xy(&self) -> [f64; 2] {
        [
            self.cfg.geometry.tip_home_um[0] + self.pos[X],
            self.cfg.geometry.tip_home_um[1] + self.pos[Y],
        ]
    }

    fn enter(&mut self, state: State, t: f64) {
        self.state = state;
        self.entered = t;
    }

    /// Name a fault and take the needle out; the first fault wins.
    fn fail(&mut self, t: f64, name: &str) {
        if matches!(self.state, State::SafeRetract | State::SafeStop) {
            return;
        }
        self.fault = name.to_string();
        self.resume = false;
        self.exit = match name {
            "needle_stuck" => {
                self.gap_ref = self.tip_z() - self.surface_at(t).0;
                Exit::Extract
            }
            "encoder_glitch" => Exit::Blind {
                until: t + self.cfg.faults.safe_lift_um / self.cfg.controller.retract_speed_um_s,
            },
            _ => self.lift(),
        };
        self.hold = self.pos;
        self.enter(State::SafeRetract, t);
    }

    fn lift(&self) -> Exit {
        let below = (self.offset - self.tip_z()).max(0.0) + self.xi_est.max(0.0);
        Exit::Lift {
            from: self.tip_z(),
            distance: self
                .cfg
                .faults
                .safe_lift_um
                .max(below + self.cfg.controller.standoff_um + 300.0),
        }
    }

    /// Surface height and velocity the controller works with at time `t`, per mode (um, um/s).
    fn surface_at(&self, t: f64) -> (f64, f64) {
        match self.mode {
            Mode::None => (self.offset, 0.0),
            Mode::Predict => {
                let e = self.est.eval(t);
                (e.value, e.velocity)
            }
            Mode::Delayed => {
                let e = self.est.eval(self.newest_stamp.min(t));
                (e.value, e.velocity)
            }
        }
    }

    /// Lateral tissue shift the controller compensates at time `t`, um.
    fn lateral_at(&self, t: f64) -> [f64; 2] {
        match self.mode {
            Mode::None => [0.0; 2],
            Mode::Predict => self.est.lateral(t),
            Mode::Delayed => self.est.last_camera(),
        }
    }

    fn past(&self, t: f64) -> Option<Past> {
        self.history.iter().rev().find(|p| p.t <= t + 1e-9).copied()
    }

    fn in_contact(&self) -> bool {
        match self.state {
            State::Insert => self.gap_ref < 30.0 || self.force > CONTACT_MN,
            State::Release => true,
            State::Retract => self.gap_ref < 30.0 || self.force.abs() > CONTACT_MN,
            State::SafeRetract | State::SafeStop => self.force.abs() > CONTACT_MN,
            _ => false,
        }
    }

    /// Kelvin-Voigt deflection observer: u relaxes toward the static deflection for the measured force.
    fn observe_deflection(&mut self, force_mn: f64) {
        let target = self.deflection(force_mn);
        let tau = self.c_visc / self.k;
        self.u_est = target + (self.u_est - target) * (-self.period / tau).exp();
    }

    /// Tissue deflection for a measured force, um (inverse of k u (1 + beta u), u in mm).
    fn deflection(&self, force_mn: f64) -> f64 {
        let (k, b) = (self.k, self.beta);
        if force_mn <= 0.0 || b <= 0.0 {
            return force_mn / k * 1e3;
        }
        (-1.0 + (1.0 + 4.0 * b * force_mn / k).sqrt()) / (2.0 * b) * 1e3
    }

    /// One control cycle.
    pub fn step(&mut self, now: Duration, inp: &Inputs) -> (StageCommand, ThreadStatus) {
        let t = now.as_secs_f64();
        self.read_encoders(t, inp);
        let a = 1.0 - (-self.period / self.cfg.controller.force_lowpass_s).exp();
        self.force += a * (inp.force.force_mn - self.force);
        self.read_map(t, inp);
        self.read_camera(inp);
        self.read_depth(t, inp);
        let contact = self.in_contact();
        let bias = self.w
            * if self.punctured {
                self.u_est
            } else {
                (self.surface_at(t).0 - self.tip_z()).max(0.0)
            };
        self.history.push_back(Past {
            t,
            tip_z: self.tip_z(),
            contact,
            bias,
        });
        while self.history.len() > 400 {
            self.history.pop_front();
        }
        let refs = self.run(t, inp.force);
        let cmd = self.servo(refs);
        let status = self.status();
        (cmd, status)
    }

    fn read_encoders(&mut self, t: f64, inp: &Inputs) {
        let res = self.cfg.encoders.resolution_nm;
        let counts: [i64; AXES] = std::array::from_fn(|a| inp.encoders[a].counts);
        let first = self.counts.is_none();
        if let Some(prev) = self.counts {
            for a in 0..AXES {
                let step = (counts[a] - prev[a]) as f64 * res[a] * 1e-3;
                let expected = self.vel[a] * 1e6 * self.period;
                if !inp.encoders[a].valid
                    || (step - expected).abs() > self.cfg.faults.encoder_jump_um[a]
                {
                    self.counts = Some(counts);
                    if !matches!(self.state, State::SafeRetract | State::SafeStop) {
                        self.fail(t, "encoder_glitch");
                    }
                    return;
                }
            }
        }
        self.counts = Some(counts);
        self.pos = std::array::from_fn(|a| counts[a] as f64 * res[a] * 1e-3);
        if first {
            self.hold = self.pos;
            self.z_ref = self.pos[Z];
            self.goal = self.tip_xy();
            self.holder = self.pos[P];
        }
    }

    fn read_map(&mut self, t: f64, inp: &Inputs) {
        let Some((version, map)) = &inp.map else {
            return;
        };
        if *version <= self.map_version {
            return;
        }
        self.map_version = *version;
        self.map = Some(map.clone());
        let threads = map.threads as usize;
        let mut exclude: Vec<i32> = self.finished_ids.clone();
        exclude.extend(
            self.skipped
                .iter()
                .filter_map(|s| s.split(':').next()?.parse::<i32>().ok()),
        );
        if let Some(cur) = self.current {
            let clear = plan::clearance(map, cur.xy);
            if clear < self.cfg.controller.min_clearance_um {
                self.skipped.push(format!("{}:vessel_too_close", cur.id));
                exclude.push(cur.id);
                self.current = None;
                match self.state {
                    State::Insert | State::Release => {
                        self.resume = true;
                        self.exit = self.lift();
                        self.hold = self.pos;
                        self.enter(State::SafeRetract, t);
                    }
                    State::Move | State::Track => self.enter(State::Move, t),
                    _ => {}
                }
            } else {
                exclude.push(cur.id);
            }
        }
        let left =
            threads.saturating_sub(self.finished_ids.len() + usize::from(self.current.is_some()));
        let from = self.current.map_or(self.goal, |c| c.xy);
        self.plan = plan::plan(
            map,
            from,
            left,
            self.cfg.controller.min_clearance_um,
            &exclude,
        );
    }

    fn read_camera(&mut self, inp: &Inputs) {
        let c = &inp.camera;
        if !c.valid || c.count == self.camera_count {
            return;
        }
        self.camera_count = c.count;
        self.placed.clone_from(&c.placed);
        let scale = self.map.as_ref().map_or(1.0, |m| m.um_per_px);
        self.est.camera(
            c.stamp.as_secs_f64(),
            [c.tissue_offset_px[0] * scale, c.tissue_offset_px[1] * scale],
        );
    }

    fn read_depth(&mut self, t: f64, inp: &Inputs) {
        let d = inp.depth;
        let f = self.cfg.faults.clone();
        let ready = self.est.ready();
        if d.count != 0 && d.count != self.depth_count {
            let stamp = d.stamp.as_secs_f64();
            if d.count < self.depth_count || stamp < self.newest_stamp {
                if ready {
                    self.fail(t, "latency_spike");
                }
                return;
            }
            self.depth_count = d.count;
            self.newest_stamp = stamp;
            if !d.valid {
                self.invalid_since.get_or_insert(stamp);
            } else {
                self.invalid_since = None;
                self.last_valid = t;
                if let Some(p) = self.past(stamp) {
                    let y = p.tip_z - d.gap_um;
                    if !ready {
                        self.est.collect(stamp, y);
                    } else {
                        let rel = if self.w_fit[1] > 0.0 { 0.6 } else { 0.8 };
                        let bias = p.contact.then_some((p.bias, rel * p.bias.abs()));
                        if bias.is_some() && !self.punctured && self.state == State::Insert {
                            let u = (self.est.eval(stamp).value - p.tip_z).max(0.0);
                            let r = self.est.eval(stamp).value - y;
                            if u > 30.0 {
                                self.w_fit[0] += r * u;
                                self.w_fit[1] += u * u;
                            }
                        }
                        if self.est.sample(stamp, y, bias, &f) {
                            self.fail(t, "motion_anomaly");
                        }
                    }
                }
            }
        }
        if !ready {
            return;
        }
        if t - self.newest_stamp > f.max_depth_age_s {
            self.fail(t, "latency_spike");
        } else if self
            .invalid_since
            .is_some_and(|s| self.newest_stamp - s >= f.depth_timeout_s)
            || t - self.last_valid > f.depth_timeout_s + f.max_depth_age_s
        {
            self.fail(t, "depth_dropout");
        }
    }

    /// References of this cycle: tip x, y (um) and their velocity, tip z and its velocity, holder position.
    fn run(&mut self, t: f64, raw: ForceReading) -> ([f64; 2], [f64; 2], f64, f64, f64) {
        let c = self.cfg.controller.clone();
        let lead = LEAD_S;
        let (s, sv) = self.surface_at(t + lead);
        self.surface_ref = (s, sv);
        let lat = self.lateral_at(t + lead);
        let lat_next = self.lateral_at(t + lead + 0.01);
        let lat_v = [(lat_next[0] - lat[0]) / 0.01, (lat_next[1] - lat[1]) / 0.01];
        let track_xy = |goal: [f64; 2]| ([goal[0] + lat[0], goal[1] + lat[1]], lat_v);
        let hold_z = self.cfg.geometry.tip_home_um[2] + self.hold[Z] + self.hold[W];
        self.gate_open = false;
        match self.state {
            State::Acquire => {
                if let Some(first) = self.plan.first() {
                    self.ramp_goal(first.xy, c.move_speed_um_s);
                }
                let raw = self.est.last_camera();
                let xy = [self.goal[0] + raw[0], self.goal[1] + raw[1]];
                if self.est.collected_s() >= c.acquire_s
                    && !self.plan.is_empty()
                    && self.est.start()
                {
                    if let Some(m) = self.est.model() {
                        let e = m.eval(m.t);
                        self.offset = e.value - e.cardiac - e.respiratory;
                    }
                    self.z_ref = self.offset + c.standoff_um - self.cfg.geometry.tip_home_um[2];
                    self.gap_ref = c.standoff_um;
                    self.next_target(t);
                }
                (xy, [0.0; 2], hold_z, 0.0, c.holder_closed_um)
            }
            State::Move | State::Track | State::Verify => {
                if self.state == State::Move {
                    if let Some(cur) = self.current {
                        self.ramp_goal(cur.xy, c.move_speed_um_s);
                    }
                }
                let (xy, xv) = track_xy(self.goal);
                self.gap_ref = c.standoff_um;
                match self.state {
                    State::Move => {
                        let err = (xy[0] - self.tip_xy()[0]).hypot(xy[1] - self.tip_xy()[1]);
                        let at_goal = self.current.is_some_and(|cur| cur.xy == self.goal);
                        let still = self.vel[X].hypot(self.vel[Y]) * 1e6 < SETTLED_UM_S;
                        if at_goal
                            && still
                            && err < c.settle_um
                            && (self.pos[Z] - self.z_ref).abs() < 5.0
                        {
                            self.enter(State::Track, t);
                        }
                    }
                    State::Track => {
                        let open = self.est.armed(t)
                            && (self.mode == Mode::None
                                || self.gate(t)
                                || t - self.entered > c.gate_timeout_s);
                        self.gate_open = open;
                        if open {
                            self.start_insert(t);
                        }
                    }
                    _ => self.verify(t),
                }
                (xy, xv, s + self.gap_ref, sv, c.holder_closed_um)
            }
            State::Insert => {
                let (xy, xv) = track_xy(self.goal);
                let target = self.current.map_or(500.0, |cur| cur.depth);
                if !self.punctured {
                    self.gap_ref -= c.insert_speed_um_s * self.period;
                    self.dimple_phase(&raw);
                    if self.punctured {
                        self.xi_ref = 0.0;
                    } else if -self.gap_ref > c.max_dimple_um {
                        self.fail(t, "no_puncture");
                    }
                    (
                        xy,
                        xv,
                        s + self.gap_ref,
                        sv - c.insert_speed_um_s,
                        c.holder_closed_um,
                    )
                } else {
                    self.observe_deflection(raw.force_mn);
                    self.xi_est = s - self.u_est - self.tip_z();
                    self.xi_ref = (self.xi_ref + c.insert_speed_um_s * self.period)
                        .max(self.xi_est)
                        .min(target);
                    if self.xi_ref >= target {
                        self.enter(State::Release, t);
                    }
                    (
                        xy,
                        xv,
                        s - self.xi_ref - self.u_est,
                        sv - c.insert_speed_um_s,
                        c.holder_closed_um,
                    )
                }
            }
            State::Release => {
                let (xy, xv) = track_xy(self.goal);
                let target = self.current.map_or(500.0, |cur| cur.depth);
                self.observe_deflection(raw.force_mn);
                self.xi_est = s - self.u_est - self.tip_z();
                let holder = if t - self.entered >= c.hold_s {
                    c.holder_open_um
                } else {
                    c.holder_closed_um
                };
                if holder == c.holder_open_um && self.pos[P] >= c.holder_open_um - 20.0 {
                    self.gap_ref = self.tip_z() - s;
                    self.enter(State::Retract, t);
                }
                (xy, xv, s - target - self.u_est, sv, holder)
            }
            State::Retract => {
                let (xy, xv) = track_xy(self.goal);
                self.observe_deflection(raw.force_mn);
                self.gap_ref += c.retract_speed_um_s * self.period;
                if self.gap_ref < 0.0 && self.force < -self.cfg.faults.stuck_pull_mn {
                    self.fail(t, "needle_stuck");
                }
                let holder = if self.gap_ref > 50.0 {
                    c.holder_closed_um
                } else {
                    c.holder_open_um
                };
                if self.gap_ref >= c.standoff_um {
                    self.gap_ref = c.standoff_um;
                    self.punctured = false;
                    self.xi_est = 0.0;
                    self.enter(State::Verify, t);
                }
                (xy, xv, s + self.gap_ref, sv + c.retract_speed_um_s, holder)
            }
            State::SafeRetract => self.safe_retract(t, s, sv, raw.force_mn),
            State::Done | State::SafeStop => {
                let xy = [
                    self.cfg.geometry.tip_home_um[0] + self.hold[X],
                    self.cfg.geometry.tip_home_um[1] + self.hold[Y],
                ];
                (xy, [0.0; 2], hold_z, 0.0, self.hold[P])
            }
        }
    }

    fn ramp_goal(&mut self, to: [f64; 2], speed: f64) {
        let d = [to[0] - self.goal[0], to[1] - self.goal[1]];
        let n = d[0].hypot(d[1]);
        let step = speed * self.period;
        if n <= step {
            self.goal = to;
        } else {
            self.goal = [
                self.goal[0] + d[0] / n * step,
                self.goal[1] + d[1] / n * step,
            ];
        }
    }

    fn next_target(&mut self, t: f64) {
        if self.plan.is_empty() {
            self.current = None;
            self.hold = self.pos;
            self.enter(State::Done, t);
        } else {
            self.current = Some(self.plan.remove(0));
            self.enter(State::Move, t);
        }
    }

    fn start_insert(&mut self, t: f64) {
        self.punctured = false;
        self.peak_force = 0.0;
        self.dimple.clear();
        self.xi_est = 0.0;
        self.enter(State::Insert, t);
    }

    /// Before puncture: collect force against dimple depth, detect the puncture as a force drop, fit the stiffness.
    fn dimple_phase(&mut self, raw: &ForceReading) {
        let stamp = raw.stamp.as_secs_f64();
        if let Some(p) = self.past(stamp) {
            let e = self.est.eval(stamp);
            let u = e.value - p.tip_z;
            if raw.force_mn > CONTACT_MN && u > 0.0 {
                let prev = self.past(stamp - self.period).map_or(p.tip_z, |q| q.tip_z);
                let udot = e.velocity - (p.tip_z - prev) / self.period;
                self.dimple.push([u, udot, raw.force_mn]);
            }
        }
        self.peak_force = self.peak_force.max(raw.force_mn);
        let c = &self.cfg.controller;
        if self.peak_force > c.min_puncture_force_mn
            && raw.force_mn < c.puncture_drop * self.peak_force
        {
            self.punctured = true;
            self.u_est = self.dimple.last().map_or(0.0, |r| r[0]);
            self.fit_stiffness();
            if self.w_fit[1] > 0.0 {
                self.w = (self.w_fit[0] / self.w_fit[1]).clamp(0.0, 1.0);
            }
        }
    }

    /// Least squares F = k u (1 + beta u) + c du/dt over the dimple samples, beta from the prior (mN, mm, mm/s).
    fn fit_stiffness(&mut self) {
        let Some(peak) =
            (0..self.dimple.len()).max_by(|&a, &b| self.dimple[a][2].total_cmp(&self.dimple[b][2]))
        else {
            return;
        };
        let top = self.dimple[peak][2];
        let rows: Vec<[f64; 3]> = self.dimple[..=peak]
            .iter()
            .filter(|r| r[2] > 0.2 * top)
            .copied()
            .collect();
        if rows.len() < 4 {
            return;
        }
        let mut ata = nalgebra::Matrix2::<f64>::zeros();
        let mut atb = nalgebra::Vector2::<f64>::zeros();
        for r in &rows {
            let u = r[0] * 1e-3;
            let a = nalgebra::Vector2::new(u * (1.0 + self.beta * u), r[1] * 1e-3);
            ata += a * a.transpose();
            atb += a * r[2];
        }
        if let Some(chol) = ata.cholesky() {
            let x = chol.solve(&atb);
            if x[0] > 1.0 && x[0] < 100.0 {
                self.k = x[0];
                self.c_visc = x[1].clamp(TAU_RANGE_S[0] * x[0], TAU_RANGE_S[1] * x[0]);
            }
        }
    }

    fn verify(&mut self, t: f64) {
        let Some(cur) = self.current else {
            self.next_target(t);
            return;
        };
        if self.camera_placed(cur.id) {
            self.finished_ids.push(cur.id);
            self.next_target(t);
        } else if t - self.entered > self.cfg.controller.verify_timeout_s {
            self.fail(t, "thread_not_released");
        }
    }

    fn camera_placed(&self, id: i32) -> bool {
        self.placed.contains(&id)
    }

    fn safe_retract(
        &mut self,
        t: f64,
        s: f64,
        sv: f64,
        force_mn: f64,
    ) -> ([f64; 2], [f64; 2], f64, f64, f64) {
        self.observe_deflection(force_mn);
        let xy = [
            self.cfg.geometry.tip_home_um[0] + self.hold[X],
            self.cfg.geometry.tip_home_um[1] + self.hold[Y],
        ];
        let c = self.cfg.controller.clone();
        match self.exit {
            Exit::Lift { from, distance } => {
                let risen = (c.retract_speed_um_s * (t - self.entered)).min(distance);
                if risen >= distance && (self.tip_z() - (from + distance)).abs() < 20.0 {
                    self.after_retract(t);
                }
                let v = if risen < distance {
                    c.retract_speed_um_s
                } else {
                    0.0
                };
                (xy, [0.0; 2], from + risen, v, self.hold[P])
            }
            Exit::Extract => {
                if self.force > -self.cfg.faults.extract_force_mn {
                    self.gap_ref += self.cfg.faults.extract_speed_um_s * self.period;
                }
                if self.gap_ref >= c.standoff_um {
                    self.after_retract(t);
                }
                (xy, [0.0; 2], s + self.gap_ref, sv, self.hold[P])
            }
            Exit::Blind { until } => {
                if t >= until {
                    self.drives_off = true;
                    self.after_retract(t);
                }
                (xy, [0.0; 2], f64::NAN, 0.0, self.hold[P])
            }
        }
    }

    fn after_retract(&mut self, t: f64) {
        self.hold = self.pos;
        self.punctured = false;
        self.xi_est = 0.0;
        if self.resume {
            self.resume = false;
            self.gap_ref = self.cfg.controller.standoff_um;
            if let Some(next) = (!self.plan.is_empty()).then(|| self.plan.remove(0)) {
                self.current = Some(next);
                self.enter(State::Move, t);
            } else {
                self.current = None;
                self.enter(State::Done, t);
            }
        } else {
            self.enter(State::SafeStop, t);
        }
    }

    /// Gate: predicted surface speed over the insertion window ahead within the chosen quantile of the coming cycle.
    fn gate(&self, t: f64) -> bool {
        let Some(m) = self.est.model() else {
            return false;
        };
        let c = &self.cfg.controller;
        let window_max = |tau: f64| -> f64 {
            let mut v: f64 = 0.0;
            let mut w = c.gate_window_s[0];
            while w <= c.gate_window_s[1] + 1e-9 {
                v = v.max(self.surface_at(t + tau + w).1.abs());
                w += 0.01;
            }
            v
        };
        let now = window_max(0.0);
        let cycle = 1.2 / m.frequencies_hz().0.max(0.5);
        let mut values: Vec<f64> = (1..)
            .map(|k| k as f64 * 0.02)
            .take_while(|&tau| tau <= cycle)
            .map(window_max)
            .collect();
        values.sort_by(|a, b| a.total_cmp(b));
        let q = values[((values.len() - 1) as f64 * c.gate_quantile).round() as usize];
        now <= q
    }

    /// Position loops: axis velocity from feed-forward plus gain times error, limited in speed and acceleration.
    fn servo(&mut self, refs: ([f64; 2], [f64; 2], f64, f64, f64)) -> StageCommand {
        let (xy, xyv, tip_z, tip_zv, holder) = refs;
        let home = self.cfg.geometry.tip_home_um;
        let l = &self.cfg.limits;
        let gain = self.cfg.controller.position_gain_per_s;
        let blind = matches!(self.exit, Exit::Blind { .. }) && self.state == State::SafeRetract;
        let w_ref = tip_z - home[2] - self.pos[Z];
        self.tip_ref = tip_z;
        let refs_um = [xy[0] - home[0], xy[1] - home[1], self.z_ref, w_ref, holder];
        let ff = [xyv[0], xyv[1], 0.0, tip_zv, 0.0];
        let mut v = [0.0; AXES];
        for a in 0..AXES {
            let mut want = if blind {
                if a == W {
                    self.cfg.controller.retract_speed_um_s * 1e-6
                } else {
                    0.0
                }
            } else {
                let coupled = if a == W { -v[Z] * 1e6 } else { 0.0 };
                let e = refs_um[a] - self.pos[a] - self.vel[a] * 1e6 * LEAD_S;
                let brake = (BRAKE * l.max_accel_m_s2[a] * 1e6 * e.abs()).sqrt();
                (ff[a] + coupled + (gain[a] * e).max(-brake).min(brake)) * 1e-6
            };
            if !want.is_finite() {
                want = 0.0;
            }
            let lo = l.travel_m[a][0] * 1e6;
            let hi = l.travel_m[a][1] * 1e6;
            if (self.pos[a] <= lo && want < 0.0) || (self.pos[a] >= hi && want > 0.0) {
                want = 0.0;
            }
            let vmax = l.max_speed_m_s[a];
            let dv = l.max_accel_m_s2[a] * self.period;
            v[a] = want
                .clamp(-vmax, vmax)
                .clamp(self.vel[a] - dv, self.vel[a] + dv);
        }
        if self.drives_off {
            v = [0.0; AXES];
        }
        self.vel = v;
        StageCommand {
            velocity: v,
            enabled: !self.drives_off,
        }
    }

    fn status(&self) -> ThreadStatus {
        let (fc, fr) = self.est.model().map_or((0.0, 0.0), |m| m.frequencies_hz());
        ThreadStatus {
            state: self.state.name().into(),
            fault: self.fault.clone(),
            target: self.current.map_or(-1, |c| c.id),
            mode: self.mode.name().into(),
            surface_ref_um: self.surface_ref.0,
            surface_vel_ref_um_s: self.surface_ref.1,
            tip_ref_um: if self.tip_ref.is_finite() {
                self.tip_ref
            } else {
                0.0
            },
            depth_est_um: self.xi_est,
            cardiac_hz: fc,
            respiratory_hz: fr,
            gate_open: self.gate_open,
            innovation_um: self.est.deviation,
            stiffness_est_n_m: self.k,
            skipped: self.skipped.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::test_config;

    fn still(w_counts: i64) -> Inputs {
        let mut encoders = [EncoderReading {
            counts: 0,
            valid: true,
        }; AXES];
        encoders[W].counts = w_counts;
        Inputs {
            encoders,
            ..Inputs::default()
        }
    }

    #[test]
    fn deflection_inverts_the_stiffening_spring() {
        let c = Controller::new(&test_config(), Mode::Predict, 0.002);
        for u_um in [10.0, 100.0, 400.0] {
            let u = u_um / 1000.0;
            let force = c.k * u * (1.0 + c.beta * u);
            assert!((c.deflection(force) - u_um).abs() < 1e-6, "{u_um}");
        }
    }

    #[test]
    fn the_deflection_observer_relaxes_with_the_tissue_time_constant() {
        let mut c = Controller::new(&test_config(), Mode::Predict, 0.002);
        c.u_est = 200.0;
        let tau = c.c_visc / c.k;
        let steps = (tau / 0.002).round() as usize;
        for _ in 0..steps {
            c.observe_deflection(0.0);
        }
        assert!(
            (c.u_est - 200.0 / std::f64::consts::E).abs() < 5.0,
            "{}",
            c.u_est
        );
    }

    #[test]
    fn an_encoder_jump_is_named_and_lifts_the_needle_blind() {
        let mut c = Controller::new(&test_config(), Mode::Predict, 0.002);
        for k in 1..=3 {
            let (_, status) = c.step(Duration::from_millis(2 * k), &still(0));
            assert_eq!(status.fault, "");
        }
        let (cmd, status) = c.step(Duration::from_millis(8), &still(3000));
        assert_eq!(
            (status.fault.as_str(), c.state()),
            ("encoder_glitch", State::SafeRetract)
        );
        assert!(cmd.velocity[W] > 0.0 && cmd.velocity[X] == 0.0);
    }

    #[test]
    fn compensation_modes_round_trip_their_names() {
        for mode in [Mode::Predict, Mode::Delayed, Mode::None] {
            assert_eq!(Mode::parse(mode.name()), Some(mode));
        }
        assert_eq!(Mode::parse("fast"), None);
    }
}
