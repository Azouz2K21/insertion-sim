//! Fault injection: which faults act during each control period and what they do to the devices and the bus.

use crate::scenario::{Fault, FaultKind, LossDirection, SpikeSensor};

/// What the active faults do during one control period.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Effects {
    pub encoder_dropout: [bool; 6],
    pub stuck_joint: [bool; 6],
    pub torque_limit_nm: [Option<f64>; 6],
    pub ft_bias_n: [f64; 3],
    pub ft_delay_ns: u64,
    pub tracker_delay_ns: u64,
    /// The command of this period is dropped before the drives.
    pub command_lost: bool,
    /// The inputs of this period's frame are dropped.
    pub frame_lost: bool,
    /// Names of the active faults.
    pub active: Vec<&'static str>,
}

/// A fault that started or ended at a period.
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    /// Sim time the change takes effect, ns.
    pub time_ns: u64,
    pub started: bool,
    pub name: &'static str,
    pub detail: String,
}

/// The scenario's faults on the control period grid.
pub struct FaultSchedule {
    faults: Vec<Fault>,
    period_ns: u64,
    was_active: Vec<bool>,
}

impl FaultSchedule {
    /// Schedule for these faults with the given control period.
    pub fn new(faults: Vec<Fault>, period_ns: u64) -> FaultSchedule {
        let was_active = vec![false; faults.len()];
        FaultSchedule {
            faults,
            period_ns,
            was_active,
        }
    }

    /// Effects of period `k` (from k periods to k + 1), and the faults that started or ended with it.
    pub fn period(&mut self, k: u64) -> (Effects, Vec<Change>) {
        let mut e = Effects::default();
        let mut changes = Vec::new();
        for (i, f) in self.faults.iter().enumerate() {
            let on = is_active(f, k, self.period_ns);
            if on != self.was_active[i] {
                changes.push(Change {
                    time_ns: effect_time(f, k, self.period_ns),
                    started: on,
                    name: f.kind.name(),
                    detail: detail(f),
                });
                self.was_active[i] = on;
            }
            if on {
                apply(f, &mut e);
            }
        }
        (e, changes)
    }
}

fn ns(s: f64) -> u64 {
    (s * 1e9).round() as u64
}

/// Message loss acts on the cycle start, device faults on the frame time at the period end.
fn effect_time(f: &Fault, k: u64, period_ns: u64) -> u64 {
    match f.kind {
        FaultKind::MessageLoss => k * period_ns,
        _ => (k + 1) * period_ns,
    }
}

fn is_active(f: &Fault, k: u64, period_ns: u64) -> bool {
    let start = ns(f.start_s);
    if f.kind == FaultKind::MessageLoss {
        let first = start.div_ceil(period_ns);
        return k >= first && k < first + u64::from(f.count.unwrap_or(1));
    }
    let t = effect_time(f, k, period_ns);
    t >= start && f.duration_s.is_none_or(|d| t < start + ns(d))
}

fn apply(f: &Fault, e: &mut Effects) {
    let joint = f.joint.unwrap_or(0);
    match f.kind {
        FaultKind::EncoderDropout => e.encoder_dropout[joint] = true,
        FaultKind::StuckJoint => e.stuck_joint[joint] = true,
        FaultKind::TorqueLimit => e.torque_limit_nm[joint] = f.limit_nm,
        FaultKind::FtBias => {
            for (b, f) in e.ft_bias_n.iter_mut().zip(f.force_n.unwrap_or_default()) {
                *b += f;
            }
        }
        FaultKind::LatencySpike => {
            let delay = ns(f.delay_ms.unwrap_or(0.0) / 1000.0);
            let sensor = f.sensor.unwrap_or(SpikeSensor::All);
            if sensor != SpikeSensor::Tracker {
                e.ft_delay_ns = e.ft_delay_ns.max(delay);
            }
            if sensor != SpikeSensor::Ft {
                e.tracker_delay_ns = e.tracker_delay_ns.max(delay);
            }
        }
        FaultKind::MessageLoss => match f.direction {
            Some(LossDirection::Sensor) => e.frame_lost = true,
            _ => e.command_lost = true,
        },
    }
    e.active.push(f.kind.name());
}

fn detail(f: &Fault) -> String {
    match f.kind {
        FaultKind::EncoderDropout | FaultKind::StuckJoint => {
            format!("joint {}", f.joint.unwrap_or(0))
        }
        FaultKind::TorqueLimit => {
            format!(
                "joint {} limit {} N m",
                f.joint.unwrap_or(0),
                f.limit_nm.unwrap_or(0.0)
            )
        }
        FaultKind::FtBias => format!("force {:?} N", f.force_n.unwrap_or_default()),
        FaultKind::LatencySpike => {
            format!(
                "{:?} delayed {} ms",
                f.sensor.unwrap_or(SpikeSensor::All),
                f.delay_ms.unwrap_or(0.0)
            )
        }
        FaultKind::MessageLoss => {
            format!(
                "{:?} x{}",
                f.direction.unwrap_or(LossDirection::Command),
                f.count.unwrap_or(1)
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERIOD: u64 = 2_000_000;

    fn fault(kind: FaultKind, start_s: f64, duration_s: Option<f64>) -> Fault {
        Fault {
            kind,
            start_s,
            duration_s,
            joint: Some(2),
            force_n: Some([0.0, 0.0, 25.0]),
            delay_ms: Some(60.0),
            sensor: Some(SpikeSensor::Ft),
            limit_nm: Some(20.0),
            direction: Some(LossDirection::Command),
            count: Some(3),
        }
    }

    #[test]
    fn timed_fault_starts_and_ends_on_the_grid() {
        let mut s = FaultSchedule::new(
            vec![fault(FaultKind::EncoderDropout, 0.004, Some(0.004))],
            PERIOD,
        );
        let on: Vec<bool> = (0..6).map(|k| s.period(k).0.encoder_dropout[2]).collect();
        assert_eq!(on, [false, true, true, false, false, false]);
    }

    #[test]
    fn changes_are_reported_once() {
        let mut s = FaultSchedule::new(
            vec![fault(FaultKind::StuckJoint, 0.004, Some(0.002))],
            PERIOD,
        );
        assert!(s.period(0).1.is_empty());
        let start = s.period(1).1;
        assert_eq!(
            start,
            vec![Change {
                time_ns: 4_000_000,
                started: true,
                name: "stuck_joint",
                detail: "joint 2".into()
            }]
        );
        let end = &s.period(2).1[0];
        assert!(!end.started && end.time_ns == 6_000_000);
        assert!(s.period(3).1.is_empty());
    }

    #[test]
    fn fault_without_duration_lasts_to_the_end() {
        let mut s = FaultSchedule::new(vec![fault(FaultKind::FtBias, 0.0, None)], PERIOD);
        let (e, _) = s.period(1_000_000);
        assert_eq!(e.ft_bias_n, [0.0, 0.0, 25.0]);
        assert_eq!(e.active, vec!["ft_bias"]);
    }

    #[test]
    fn message_loss_counts_messages() {
        let mut s = FaultSchedule::new(
            vec![fault(FaultKind::MessageLoss, 0.003, Some(9.0))],
            PERIOD,
        );
        let lost: Vec<bool> = (0..7).map(|k| s.period(k).0.command_lost).collect();
        assert_eq!(lost, [false, false, true, true, true, false, false]);
    }

    #[test]
    fn sensor_loss_drops_frames_not_commands() {
        let mut f = fault(FaultKind::MessageLoss, 0.0, None);
        f.direction = Some(LossDirection::Sensor);
        let (e, _) = FaultSchedule::new(vec![f], PERIOD).period(0);
        assert!(e.frame_lost && !e.command_lost);
    }

    #[test]
    fn latency_spike_delays_the_named_sensor() {
        let (e, _) =
            FaultSchedule::new(vec![fault(FaultKind::LatencySpike, 0.0, None)], PERIOD).period(0);
        assert_eq!((e.ft_delay_ns, e.tracker_delay_ns), (60_000_000, 0));
    }

    #[test]
    fn torque_limit_names_its_joint() {
        let (e, _) =
            FaultSchedule::new(vec![fault(FaultKind::TorqueLimit, 0.0, None)], PERIOD).period(0);
        assert_eq!(
            e.torque_limit_nm,
            [None, None, Some(20.0), None, None, None]
        );
    }
}
