//! Fault detection: one check per fault in the architecture table, run every cycle.

use crate::config::FaultConfig;
use crate::hold::Hold;
use crate::Inputs;
use hal::JOINTS;
use nalgebra::Vector3;
use std::collections::VecDeque;
use std::time::Duration;

/// A detected fault; `name` is what `ControllerStatus.fault` reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    EncoderDropout,
    StuckJoint,
    FtBias,
    LatencySpike,
    TorqueLimit,
    MessageLoss,
    /// Insertion force above the abort limit.
    ForceLimit,
    /// Not seated within the insertion time limit.
    InsertTimeout,
}

impl Fault {
    /// A stuck or torque-limited joint makes commanded motion untrustworthy: the arm only holds still.
    pub fn impairs_the_arm(self) -> bool {
        matches!(self, Fault::StuckJoint | Fault::TorqueLimit)
    }

    /// Insertion faults (force limit, timeout) leave the arm and its sensors healthy: it may pull the plug out.
    pub fn leaves_the_arm_healthy(self) -> bool {
        matches!(self, Fault::ForceLimit | Fault::InsertTimeout)
    }

    /// Name used in the status and the scenario files.
    pub fn name(self) -> &'static str {
        match self {
            Fault::EncoderDropout => "encoder_dropout",
            Fault::StuckJoint => "stuck_joint",
            Fault::FtBias => "ft_bias",
            Fault::LatencySpike => "latency_spike",
            Fault::TorqueLimit => "torque_limit",
            Fault::MessageLoss => "message_loss",
            Fault::ForceLimit => "force_limit",
            Fault::InsertTimeout => "insert_timeout",
        }
    }
}

/// What the device checks look at in one received frame.
pub struct Evidence<'a> {
    pub now: Duration,
    pub inputs: &'a Inputs,
    /// Measured joint angles, rad.
    pub q: &'a [f64; JOINTS],
    /// Joint velocities commanded for this cycle, rad/s.
    pub commanded: &'a [f64; JOINTS],
    /// Contact force in the sensor frame, `None` while taring.
    pub contact: Option<Vector3<f64>>,
    /// Distance from the plug tip to the socket bore, `None` before the first tracker sample.
    pub tip_to_socket_m: Option<f64>,
    /// Stamp of the last valid tracker sample.
    pub tracker_stamp: Option<Duration>,
}

/// Readings of the previous frame.
#[derive(Clone, Copy, Debug)]
struct Previous {
    now: Duration,
    counts: [i64; JOINTS],
    q: [f64; JOINTS],
}

/// State of all fault checks.
#[derive(Clone, Debug)]
pub struct FaultDetector {
    config: FaultConfig,
    losses: VecDeque<bool>,
    previous: Option<Previous>,
    frozen: [Hold; JOINTS],
    lag: [f64; JOINTS],
    free_force: Hold,
    saturated: [Hold; JOINTS],
    rated_nm: [f64; JOINTS],
}

/// A drive saturated at this share of its rated torque or more is taken as blocked, not limited.
const BLOCKED_SHARE: f64 = 0.95;

impl FaultDetector {
    /// Checks with the given thresholds, for drives of these rated torques.
    pub fn new(config: FaultConfig, rated_nm: [f64; JOINTS]) -> Self {
        FaultDetector {
            config,
            losses: VecDeque::new(),
            previous: None,
            frozen: [Hold::default(); JOINTS],
            lag: [0.0; JOINTS],
            free_force: Hold::default(),
            saturated: [Hold::default(); JOINTS],
            rated_nm,
        }
    }

    /// message_loss: lost frames and dropped commands counted over a window of cycles.
    pub fn bus(&mut self, lost: bool) -> Option<Fault> {
        self.losses.push_back(lost);
        if self.losses.len() > self.config.loss_window {
            self.losses.pop_front();
        }
        let count = self.losses.iter().filter(|lost| **lost).count();
        (count > self.config.loss_tolerated).then_some(Fault::MessageLoss)
    }

    /// Device checks on a received frame; all run every cycle and the first in table order wins.
    pub fn devices(&mut self, e: &Evidence) -> Option<Fault> {
        let found = [
            self.encoder_dropout(e),
            self.stuck_joint(e),
            self.ft_bias(e),
            self.latency_spike(e),
            self.torque_limit(e),
        ];
        self.previous = Some(Previous {
            now: e.now,
            counts: e.inputs.encoders.map(|r| r.counts),
            q: *e.q,
        });
        found.into_iter().flatten().next()
    }

    fn unchanged(&self, e: &Evidence, joint: usize) -> bool {
        self.previous
            .is_some_and(|p| p.counts[joint] == e.inputs.encoders[joint].counts)
    }

    fn encoder_dropout(&mut self, e: &Evidence) -> Option<Fault> {
        let mut found = e.inputs.encoders.iter().any(|r| !r.valid);
        for i in 0..JOINTS {
            // A working encoder's counts change every cycle while the joint moves (noise alone changes them often).
            let frozen = self.unchanged(e, i) && e.commanded[i].abs() > self.config.moving_rad_s;
            found |= self.frozen[i].update(frozen, e.now) >= self.config.frozen_hold_s;
        }
        found.then_some(Fault::EncoderDropout)
    }

    fn stuck_joint(&mut self, e: &Evidence) -> Option<Fault> {
        let p = self.previous?;
        let dt = (e.now - p.now).as_secs_f64();
        let mut found = false;
        for i in 0..JOINTS {
            if e.commanded[i].abs() <= self.config.moving_rad_s {
                self.lag[i] = 0.0;
                continue;
            }
            // Unchanged counts are left to the encoder check: a frozen encoder must not read as a stuck joint.
            if self.unchanged(e, i) {
                continue;
            }
            // Leaky following error: commanded minus measured motion; the leak forgets slow load offsets.
            self.lag[i] += e.commanded[i] * dt
                - (e.q[i] - p.q[i])
                - self.lag[i] * dt / self.config.stuck_leak_s;
            found |= self.lag[i] * e.commanded[i].signum() > self.config.stuck_lag_rad;
        }
        found.then_some(Fault::StuckJoint)
    }

    fn ft_bias(&mut self, e: &Evidence) -> Option<Fault> {
        let force = e.contact?.norm();
        let far = e
            .tip_to_socket_m
            .is_none_or(|d| d > self.config.contact_clearance_m);
        let unexpected = far && force > self.config.ft_free_limit_n;
        let held = self.free_force.update(unexpected, e.now) >= self.config.ft_hold_s;
        (force > self.config.ft_plausible_n || (unexpected && held)).then_some(Fault::FtBias)
    }

    fn latency_spike(&self, e: &Evidence) -> Option<Fault> {
        let age = |stamp: Duration| e.now.saturating_sub(stamp).as_secs_f64();
        let ft_late = age(e.inputs.wrench.stamp) > self.config.ft_max_age_s;
        let tracker_late = age(e.tracker_stamp.unwrap_or_default()) > self.config.tracker_max_age_s;
        (ft_late || tracker_late).then_some(Fault::LatencySpike)
    }

    fn torque_limit(&mut self, e: &Evidence) -> Option<Fault> {
        let mut found = false;
        for ((hold, drive), rated) in self
            .saturated
            .iter_mut()
            .zip(&e.inputs.drives)
            .zip(self.rated_nm)
        {
            // Saturated below its rating: the drive cannot deliver. At its rating: something blocks the joint, which the following-error check names.
            let blocked = drive.torque_nm.abs() >= BLOCKED_SHARE * rated;
            let limit = if blocked {
                self.config.blocked_hold_s
            } else {
                self.config.torque_hold_s
            };
            found |= hold.update(drive.torque_limited, e.now) >= limit;
        }
        found.then_some(Fault::TorqueLimit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::test_config;

    #[test]
    fn message_loss_tolerates_a_few_per_window() {
        let config = test_config().faults;
        let mut faults = FaultDetector::new(config.clone(), test_config().drives.rated_torque_nm);
        for k in 0..10 * config.loss_window {
            let lost = k % config.loss_window < config.loss_tolerated;
            assert_eq!(faults.bus(lost), None, "cycle {k}");
        }
        for _ in 0..config.loss_tolerated {
            assert_eq!(faults.bus(true), None);
        }
        assert_eq!(faults.bus(true), Some(Fault::MessageLoss));
    }

    #[test]
    fn quiet_inputs_raise_nothing() {
        let config = test_config();
        let mut faults = FaultDetector::new(config.faults, config.drives.rated_torque_nm);
        let mut inputs = Inputs::default();
        inputs.encoders.iter_mut().for_each(|r| r.valid = true);
        for k in 0..100u64 {
            let now = Duration::from_millis(2 * k);
            inputs.wrench.stamp = now.saturating_sub(Duration::from_millis(2));
            let e = Evidence {
                now,
                inputs: &inputs,
                q: &[0.0; JOINTS],
                commanded: &[0.0; JOINTS],
                contact: Some(Vector3::new(0.5, -0.5, 0.5)),
                tip_to_socket_m: Some(0.3),
                tracker_stamp: Some(now.saturating_sub(Duration::from_millis(20))),
            };
            assert_eq!(faults.devices(&e), None);
        }
    }

    #[test]
    fn saturation_at_the_rating_waits_for_the_following_error_check() {
        let config = test_config();
        let (torque_hold, blocked_hold) =
            (config.faults.torque_hold_s, config.faults.blocked_hold_s);
        let rated = config.drives.rated_torque_nm[2];
        let first = |torque_nm: f64| {
            let mut faults =
                FaultDetector::new(config.faults.clone(), config.drives.rated_torque_nm);
            let mut inputs = Inputs::default();
            inputs.drives[2] = hal::DriveStatus {
                enabled: true,
                torque_limited: true,
                torque_nm,
            };
            (0..1000u64)
                .map(|k| Duration::from_millis(2 * k))
                .find(|&now| {
                    faults.torque_limit(&Evidence {
                        now,
                        inputs: &inputs,
                        q: &[0.0; JOINTS],
                        commanded: &[0.0; JOINTS],
                        contact: None,
                        tip_to_socket_m: None,
                        tracker_stamp: None,
                    }) == Some(Fault::TorqueLimit)
                })
                .unwrap()
                .as_secs_f64()
        };
        assert!((first(0.5 * rated) - torque_hold).abs() < 0.003);
        assert!((first(-rated) - blocked_hold).abs() < 0.003);
    }
}
