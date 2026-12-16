//! Fault schedule: each fault starts at a time or on the n-th contact, puncture or release, and lasts its duration.

use crate::scenario::{Fault, FaultKind, Trigger};

/// A fault starting or ending.
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    pub index: usize,
    pub kind: FaultKind,
    pub started: bool,
    pub time_ns: u64,
}

struct State {
    fault: Fault,
    start_ns: Option<u64>,
    started: bool,
    ended: bool,
}

/// The faults of one run.
pub struct Schedule {
    states: Vec<State>,
}

fn ns(s: f64) -> u64 {
    (s * 1e9).round() as u64
}

impl Schedule {
    pub fn new(faults: &[Fault]) -> Schedule {
        Schedule {
            states: faults
                .iter()
                .map(|f| State {
                    fault: f.clone(),
                    start_ns: f.at_s.map(|t| ns(t + f.delay_s)),
                    started: false,
                    ended: false,
                })
                .collect(),
        }
    }

    /// A physics event happened at `time_ns`: arm the faults that wait for it.
    pub fn on_event(&mut self, trigger: Trigger, attempt: u32, time_ns: u64) {
        for s in self.states.iter_mut() {
            if s.start_ns.is_none()
                && s.fault.on == Some(trigger)
                && s.fault.attempt == Some(attempt)
            {
                s.start_ns = Some(time_ns + ns(s.fault.delay_s));
            }
        }
    }

    /// Starts and ends due by `now_ns`, in fault order.
    pub fn update(&mut self, now_ns: u64) -> Vec<Change> {
        let mut changes = Vec::new();
        for (index, s) in self.states.iter_mut().enumerate() {
            let Some(start) = s.start_ns else { continue };
            if !s.started && now_ns >= start {
                s.started = true;
                changes.push(Change {
                    index,
                    kind: s.fault.kind,
                    started: true,
                    time_ns: now_ns,
                });
            }
            let end = s.fault.duration_s.map(|d| start + ns(d));
            if s.started && !s.ended && end.is_some_and(|e| now_ns >= e) {
                s.ended = true;
                changes.push(Change {
                    index,
                    kind: s.fault.kind,
                    started: false,
                    time_ns: now_ns,
                });
            }
        }
        changes
    }

    /// The fault behind a change.
    pub fn fault(&self, index: usize) -> &Fault {
        &self.states[index].fault
    }

    /// Faults active now.
    pub fn active(&self) -> impl Iterator<Item = &Fault> {
        self.states
            .iter()
            .filter(|s| s.started && !s.ended)
            .map(|s| &s.fault)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fault(kind: FaultKind, at_s: Option<f64>, on: Option<Trigger>) -> Fault {
        Fault {
            kind,
            at_s,
            on,
            attempt: on.map(|_| 2),
            delay_s: 0.01,
            duration_s: Some(0.1),
            delay_ms: None,
            axis: None,
            counts: None,
            amplitude_um: None,
            break_force_mn: None,
            offset_um: None,
        }
    }

    #[test]
    fn timed_fault_starts_and_ends() {
        let mut s = Schedule::new(&[fault(FaultKind::DepthDropout, Some(1.0), None)]);
        assert!(s.update(1_009_000_000).is_empty());
        assert!(s.update(1_010_000_000)[0].started);
        assert_eq!(s.active().count(), 1);
        assert!(!s.update(1_110_000_000)[0].started);
        assert_eq!(s.active().count(), 0);
    }

    #[test]
    fn triggered_fault_waits_for_its_attempt() {
        let mut s = Schedule::new(&[fault(FaultKind::NeedleStuck, None, Some(Trigger::Release))]);
        s.on_event(Trigger::Release, 1, 1_000);
        s.on_event(Trigger::Puncture, 2, 2_000);
        assert!(s.update(u64::MAX / 2).is_empty());
        s.on_event(Trigger::Release, 2, 5_000_000_000);
        assert!(s.update(5_005_000_000).is_empty());
        assert_eq!(s.update(5_010_000_000)[0].time_ns, 5_010_000_000);
    }
}
