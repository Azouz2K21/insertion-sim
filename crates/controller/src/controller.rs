//! The insertion state machine: Approach, Align, Insert, Done, and SafeStop from anywhere.

use crate::config::{Config, ControllerConfig};
use crate::faults::{Evidence, Fault, FaultDetector};
use crate::force::ContactForce;
use crate::hold::Hold;
use crate::kinematics::Arm;
use crate::motion::{
    across, aimed_pose, depth_speed, insert_speed, limit_accel, track, Aim, PLUG_AXIS,
};
use crate::socket::{Socket, SocketEstimator};
use crate::Inputs;
use hal::{ControllerStatus, MotorCommand, JOINTS};
use nalgebra::{Isometry3, Vector3};
use std::f64::consts::TAU;
use std::time::Duration;

/// Controller phase.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum State {
    /// Free motion to the pre-insertion point in front of the socket.
    Approach,
    /// Track the moving pre-insertion point until the plug is on the socket axis.
    Align,
    /// Advance along the socket axis while tracking.
    Insert,
    /// Seated: keep the plug at the seat of the moving socket.
    Done,
    /// Stopped for `fault`; in contact, the plug is pulled out (healthy arm), backed out from `from` (impaired arm) or rides the socket.
    SafeStop {
        fault: Fault,
        from: Vector3<f64>,
        in_contact: bool,
    },
}

impl State {
    /// Name used in the status.
    pub fn name(&self) -> &'static str {
        match self {
            State::Approach => "Approach",
            State::Align => "Align",
            State::Insert => "Insert",
            State::Done => "Done",
            State::SafeStop { .. } => "SafeStop",
        }
    }
}

/// What the controller makes of one frame.
struct Measured {
    q: [f64; JOINTS],
    tip: Isometry3<f64>,
    socket: Option<Socket>,
    /// Contact force in the sensor frame, `None` while taring.
    contact: Option<Vector3<f64>>,
    /// Contact force along the plug axis, push positive.
    axial: Option<f64>,
    /// Contact force the arm applies, base frame, `None` while taring.
    push: Option<Vector3<f64>>,
}

/// The controller: call `step` once per bus cycle.
#[derive(Clone, Debug)]
pub struct Controller {
    config: ControllerConfig,
    seat_depth_m: f64,
    arm: Arm,
    counts_per_rev: f64,
    socket: SocketEstimator,
    force: ContactForce,
    faults: FaultDetector,
    state: State,
    since: Duration,
    settled: Hold,
    last_now: Duration,
    command: MotorCommand,
    status: ControllerStatus,
}

impl Controller {
    /// Controller for the arm, tool and parameters in `config`; panics if `[tool]` is missing.
    pub fn new(config: &Config) -> Self {
        let tool = config.tool.as_ref().expect("[tool] in robot.toml");
        let c = config.controller.clone();
        Controller {
            arm: Arm::new(&config.arm, tool),
            counts_per_rev: config.encoders.counts_per_rev as f64,
            socket: SocketEstimator::new(c.tracker_alpha, c.tracker_beta),
            force: ContactForce::new(tool.payload_mass_kg, Duration::from_secs_f64(c.tare_s)),
            faults: FaultDetector::new(config.faults.clone(), config.drives.rated_torque_nm),
            state: State::Approach,
            since: Duration::ZERO,
            settled: Hold::default(),
            last_now: Duration::ZERO,
            command: MotorCommand {
                joint_velocity: [0.0; JOINTS],
                enabled: true,
            },
            status: ControllerStatus {
                state: State::Approach.name().into(),
                ..Default::default()
            },
            seat_depth_m: config.socket.seat_depth_m,
            config: c,
        }
    }

    /// Current phase.
    pub fn state(&self) -> State {
        self.state
    }

    /// Last output; before the first step: hold still with the drives on.
    pub fn output(&self) -> (MotorCommand, ControllerStatus) {
        (self.command, self.status.clone())
    }

    /// True once Done, or SafeStop after its back-out, has held for `end_hold_s`.
    pub fn finished(&self, now: Duration) -> bool {
        let end = matches!(self.state, State::Done | State::SafeStop { .. });
        end && (now - self.since).as_secs_f64() >= self.config.end_hold_s
    }

    /// One control cycle: inputs of the frame received at `now` in, command for the next cycle out.
    pub fn step(&mut self, now: Duration, inputs: &Inputs) -> (MotorCommand, ControllerStatus) {
        let lost = inputs.frame_lost || inputs.cycle.applied_command_seq < inputs.cycle.seq;
        let bus_fault = self.faults.bus(lost);
        if inputs.frame_lost && bus_fault.is_none() {
            // A lost frame carries no new readings: repeat the last command.
            return (self.command, self.status.clone());
        }
        let m = self.measure(now, inputs);
        if !matches!(self.state, State::SafeStop { .. }) {
            let device_fault = if inputs.frame_lost {
                None
            } else {
                self.device_fault(now, inputs, &m)
            };
            let in_contact = matches!(self.state, State::Insert | State::Done);
            let over_force = in_contact && m.axial.unwrap_or(0.0) > self.config.abort_force_n;
            let timed_out = self.state == State::Insert
                && (now - self.since).as_secs_f64() > self.config.insert_timeout_s;
            if let Some(fault) = bus_fault
                .or(device_fault)
                .or(over_force.then_some(Fault::ForceLimit))
                .or(timed_out.then_some(Fault::InsertTimeout))
            {
                self.enter(
                    State::SafeStop {
                        fault,
                        from: m.tip.translation.vector,
                        in_contact,
                    },
                    now,
                );
            }
        }
        let aim = self.aim(now, &m);
        if aim.is_some() && matches!(self.state, State::SafeStop { .. }) {
            // The end hold starts once the back-out is over.
            self.since = now;
        }
        let aim = aim.or_else(|| self.ride(&m));
        self.command = self.motor_command(now, &m, aim.as_ref());
        self.status = ControllerStatus {
            state: self.state.name().into(),
            fault: match self.state {
                State::SafeStop { fault, .. } => fault.name().into(),
                _ => String::new(),
            },
            tool_target: aim.map_or_else(|| pose(&m.tip), |aim| aimed_pose(&m.tip, &aim)),
        };
        (self.command, self.status.clone())
    }

    fn measure(&mut self, now: Duration, inputs: &Inputs) -> Measured {
        let q = inputs
            .encoders
            .map(|r| r.counts as f64 * TAU / self.counts_per_rev);
        let flange = self.arm.flange(&q);
        self.socket.update(&inputs.target);
        let contact = self.force.update(now, &inputs.wrench, &flange.rotation);
        let plug_axis = self.arm.flange_to_tip().rotation * PLUG_AXIS;
        Measured {
            q,
            tip: flange * self.arm.flange_to_tip(),
            socket: self.socket.predict(now),
            contact,
            axial: contact.map(|f| f.dot(&plug_axis)),
            push: contact.map(|f| flange.rotation * f),
        }
    }

    fn device_fault(&mut self, now: Duration, inputs: &Inputs, m: &Measured) -> Option<Fault> {
        let evidence = Evidence {
            now,
            inputs,
            q: &m.q,
            commanded: &self.command.joint_velocity,
            contact: m.contact,
            tip_to_socket_m: m.socket.map(|s| self.distance_to_bore(&m.tip, &s)),
            tracker_stamp: self.socket.stamp(),
        };
        self.faults.devices(&evidence)
    }

    /// Distance from the plug tip to the socket bore (the segment from the mouth to the seat).
    fn distance_to_bore(&self, tip: &Isometry3<f64>, socket: &Socket) -> f64 {
        let r = tip.translation.vector - socket.mouth;
        let along = r.dot(&socket.axis).clamp(0.0, self.seat_depth_m);
        (r - socket.axis * along).norm()
    }

    /// The phase's aim for this cycle (and its transitions); `None` means stand still.
    fn aim(&mut self, now: Duration, m: &Measured) -> Option<Aim> {
        match (self.state, m.socket, m.axial) {
            (
                State::SafeStop {
                    fault,
                    in_contact: true,
                    ..
                },
                Some(s),
                _,
            ) if fault.leaves_the_arm_healthy() => {
                self.retract(&m.tip, &s, m.push.unwrap_or_default())
            }
            (
                State::SafeStop {
                    fault,
                    from,
                    in_contact: true,
                },
                _,
                _,
            ) if fault.impairs_the_arm() => self.back_out(&m.tip, from, m.axial),
            (State::SafeStop { .. }, _, _) => None,
            // Wait for the first tracker sample and the force tare.
            (_, None, _) | (_, _, None) => None,
            (State::Approach, Some(s), _) => Some(self.approach(now, &m.tip, &s)),
            (State::Align, Some(s), _) => Some(self.align(now, &m.tip, &s)),
            (State::Insert, Some(s), Some(f)) => {
                Some(self.insert(now, &m.tip, &s, f, m.push.unwrap_or_default()))
            }
            (State::Done, Some(s), _) => Some(self.hold_seated(&s, m.push.unwrap_or_default())),
        }
    }

    fn motor_command(&mut self, now: Duration, m: &Measured, aim: Option<&Aim>) -> MotorCommand {
        let c = &self.config;
        let wanted = aim.map_or([0.0; JOINTS], |aim| {
            let twist = track(&m.tip, aim, c.gain_per_s, c.max_angular_speed_rad_s);
            self.arm.joint_velocities(&m.q, &twist, c.damping)
        });
        let dt = (now - self.last_now).as_secs_f64();
        self.last_now = now;
        match self.state {
            // Drives off and brakes on only when a joint cannot be measured.
            State::SafeStop {
                fault: Fault::EncoderDropout,
                ..
            } => MotorCommand::default(),
            // Safe stop takes its velocities at once; elsewhere joint accelerations are limited.
            State::SafeStop { .. } => MotorCommand {
                joint_velocity: wanted,
                enabled: true,
            },
            _ => {
                let max_step = c.joint_accel_rad_s2 * dt;
                MotorCommand {
                    joint_velocity: limit_accel(&self.command.joint_velocity, &wanted, max_step),
                    enabled: true,
                }
            }
        }
    }

    fn enter(&mut self, state: State, now: Duration) {
        self.state = state;
        self.since = now;
        self.settled = Hold::default();
    }

    fn approach(&mut self, now: Duration, tip: &Isometry3<f64>, socket: &Socket) -> Aim {
        let c = &self.config;
        let point = socket.mouth - socket.axis * c.standoff_m;
        let aim = Aim {
            point,
            axis: socket.axis,
            velocity: socket.velocity,
            max_speed: c.approach_speed_m_s,
        };
        if (point - tip.translation.vector).norm() < c.capture_m {
            self.enter(State::Align, now);
        }
        aim
    }

    fn align(&mut self, now: Duration, tip: &Isometry3<f64>, socket: &Socket) -> Aim {
        let c = &self.config;
        let point = socket.mouth - socket.axis * c.standoff_m;
        let angle = (tip.rotation * PLUG_AXIS).angle(&socket.axis).to_degrees();
        let on_axis = (point - tip.translation.vector).norm() < c.align_tolerance_m
            && angle < c.align_tolerance_deg;
        let settled = self.settled.update(on_axis, now) >= c.align_settle_s;
        let aim = Aim {
            point,
            axis: socket.axis,
            velocity: socket.velocity,
            max_speed: c.track_speed_m_s,
        };
        if settled {
            self.enter(State::Insert, now);
        }
        aim
    }

    fn insert(
        &mut self,
        now: Duration,
        tip: &Isometry3<f64>,
        socket: &Socket,
        axial: f64,
        push: Vector3<f64>,
    ) -> Aim {
        let c = &self.config;
        let depth = (tip.translation.vector - socket.mouth).dot(&socket.axis);
        let full = depth_speed(depth, self.seat_depth_m, c);
        let speed = insert_speed(axial, full, c.slowdown_from_n, c.push_setpoint_n);
        let aim = Aim {
            point: socket.mouth + socket.axis * depth,
            axis: socket.axis,
            velocity: self.carried(socket, push) + socket.axis * speed,
            max_speed: c.track_speed_m_s,
        };
        if self.seat_depth_m - depth <= c.seat_tolerance_m {
            self.enter(State::Done, now);
        }
        aim
    }

    /// Seated: hold the seat; giving way to the push along the axis too lets the connector settle unloaded.
    fn hold_seated(&self, socket: &Socket, push: Vector3<f64>) -> Aim {
        let along = socket.axis * push.dot(&socket.axis);
        Aim {
            point: socket.mouth + socket.axis * self.seat_depth_m,
            axis: socket.axis,
            velocity: self.carried(socket, push) - along * self.config.give_way_m_s_per_n,
            max_speed: self.config.track_speed_m_s,
        }
    }

    /// In the socket: follow its motion and give way to contact, both across the axis (along it the carrier only yields to us).
    fn carried(&self, socket: &Socket, push: Vector3<f64>) -> Vector3<f64> {
        across(socket.velocity, socket.axis)
            - across(push, socket.axis) * self.config.give_way_m_s_per_n
    }

    /// Healthy arm stopped in the socket: pull the plug out riding the socket; `None` once clear of the mouth.
    fn retract(&self, tip: &Isometry3<f64>, socket: &Socket, push: Vector3<f64>) -> Option<Aim> {
        let c = &self.config;
        let depth = (tip.translation.vector - socket.mouth).dot(&socket.axis);
        (depth > -c.standoff_m / 2.0).then(|| Aim {
            point: socket.mouth - socket.axis * c.standoff_m,
            axis: socket.axis,
            velocity: self.carried(socket, push),
            max_speed: c.mate_speed_m_s,
        })
    }

    /// Stopped inside the socket with a sound arm: ride the socket in place and give way to every contact force.
    fn ride(&self, m: &Measured) -> Option<Aim> {
        let (
            State::SafeStop {
                fault,
                in_contact: true,
                ..
            },
            Some(s),
        ) = (self.state, m.socket)
        else {
            return None;
        };
        let push = m.push.unwrap_or_default();
        let depth = (m.tip.translation.vector - s.mouth).dot(&s.axis);
        (depth > 0.0 && !fault.impairs_the_arm()).then(|| Aim {
            point: s.mouth + s.axis * depth,
            axis: s.axis,
            velocity: self.carried(&s, push)
                - s.axis * push.dot(&s.axis) * self.config.give_way_m_s_per_n,
            max_speed: self.config.backout_speed_m_s,
        })
    }

    /// Safe stop in contact: back out along the plug axis while the axial force is above the release bound.
    fn back_out(
        &self,
        tip: &Isometry3<f64>,
        from: Vector3<f64>,
        axial: Option<f64>,
    ) -> Option<Aim> {
        let c = &self.config;
        let pressed = axial.unwrap_or(0.0) > c.release_force_n;
        let room = (tip.translation.vector - from).norm() < c.backout_max_m;
        let axis = tip.rotation * PLUG_AXIS;
        let aim = Aim {
            point: tip.translation.vector,
            axis,
            velocity: -axis * c.backout_speed_m_s,
            max_speed: 0.0,
        };
        (pressed && room).then_some(aim)
    }
}

fn pose(tip: &Isometry3<f64>) -> [f64; 7] {
    let (p, q) = (tip.translation.vector, tip.rotation.into_inner());
    [p.x, p.y, p.z, q.w, q.i, q.j, q.k]
}
