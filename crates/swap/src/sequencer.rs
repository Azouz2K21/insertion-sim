//! Step sequencer: each step runs its actions in order, then waits for its success condition, within a timeout.

/// One step: a name, a timeout from its start, and its actions.
#[derive(Clone, Debug)]
pub struct Step<A> {
    pub name: &'static str,
    pub timeout_s: f64,
    pub actions: Vec<A>,
}

/// Start and end of a step, s.
#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    pub start_s: f64,
    pub end_s: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    Running,
    Done,
    Stopped,
}

/// What happened in one update.
#[derive(Clone, Debug, PartialEq)]
pub enum Event {
    StepStarted(usize),
    ActionStarted(usize, usize),
    StepDone(usize),
    Finished,
    Stopped(String),
}

/// Runs the steps in order; stops at the first timeout or when told to.
pub struct Sequencer<A> {
    pub steps: Vec<Step<A>>,
    pub step: usize,
    pub action: usize,
    pub phase: Phase,
    pub records: Vec<Record>,
    pub reason: String,
    /// Every timeout is multiplied by this (slower arm moves take longer).
    pub timeout_scale: f64,
}

impl<A> Sequencer<A> {
    /// Sequencer at the first action of the first step; returns the start events.
    pub fn start(steps: Vec<Step<A>>, t: f64) -> (Sequencer<A>, Vec<Event>) {
        let s = Sequencer {
            steps,
            step: 0,
            action: 0,
            phase: Phase::Running,
            records: vec![Record {
                start_s: t,
                end_s: None,
            }],
            reason: String::new(),
            timeout_scale: 1.0,
        };
        (s, vec![Event::StepStarted(0), Event::ActionStarted(0, 0)])
    }

    /// The running action, if any.
    pub fn current(&self) -> Option<&A> {
        match self.phase {
            Phase::Running => self.steps[self.step].actions.get(self.action),
            _ => None,
        }
    }

    /// Name of the running (or last) step.
    pub fn step_name(&self) -> &'static str {
        self.steps[self.step.min(self.steps.len() - 1)].name
    }

    /// Advance with this period's facts: whether the running action finished and whether the step's condition holds.
    pub fn update(&mut self, t: f64, action_done: bool, success: bool) -> Vec<Event> {
        let mut events = Vec::new();
        if self.phase != Phase::Running {
            return events;
        }
        let n = self.steps[self.step].actions.len();
        if action_done && self.action < n {
            self.action += 1;
            if self.action < n {
                events.push(Event::ActionStarted(self.step, self.action));
            }
        }
        let started = self.records[self.step].start_s;
        if self.action == n && success {
            self.records[self.step].end_s = Some(t);
            events.push(Event::StepDone(self.step));
            if self.step + 1 == self.steps.len() {
                self.phase = Phase::Done;
                events.push(Event::Finished);
            } else {
                self.step += 1;
                self.action = 0;
                self.records.push(Record {
                    start_s: t,
                    end_s: None,
                });
                events.push(Event::StepStarted(self.step));
                events.push(Event::ActionStarted(self.step, 0));
            }
        } else if t - started > self.timeout(self.step) {
            let why = format!(
                "step {} timed out after {:.0} s",
                self.steps[self.step].name,
                self.timeout(self.step)
            );
            events.push(self.stop(&why));
        }
        events
    }

    /// Timeout of step `i` now, s.
    pub fn timeout(&self, i: usize) -> f64 {
        self.steps[i].timeout_s * self.timeout_scale
    }

    /// Stop the sequence for a reason (a failed check, a fault); returns the event.
    pub fn stop(&mut self, reason: &str) -> Event {
        self.phase = Phase::Stopped;
        self.reason = reason.to_string();
        Event::Stopped(self.reason.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steps() -> Vec<Step<&'static str>> {
        vec![
            Step {
                name: "one",
                timeout_s: 5.0,
                actions: vec!["a", "b"],
            },
            Step {
                name: "two",
                timeout_s: 5.0,
                actions: vec!["c"],
            },
        ]
    }

    #[test]
    fn actions_run_in_order_then_the_step_waits_for_success() {
        let (mut s, ev) = Sequencer::start(steps(), 0.0);
        assert_eq!(ev, vec![Event::StepStarted(0), Event::ActionStarted(0, 0)]);
        assert_eq!(s.current(), Some(&"a"));
        assert!(s.update(0.1, false, true).is_empty());
        assert_eq!(s.update(0.2, true, false), vec![Event::ActionStarted(0, 1)]);
        assert_eq!(s.current(), Some(&"b"));
        // Last action done but the condition is not met yet: keep waiting.
        assert!(s.update(0.3, true, false).is_empty());
        assert_eq!(s.current(), None);
        assert_eq!(
            s.update(0.4, false, true),
            vec![
                Event::StepDone(0),
                Event::StepStarted(1),
                Event::ActionStarted(1, 0)
            ]
        );
        assert_eq!(s.records[0].end_s, Some(0.4));
        assert_eq!(
            s.update(0.5, true, true),
            vec![Event::StepDone(1), Event::Finished]
        );
        assert_eq!(s.phase, Phase::Done);
        assert!(s.update(0.6, true, true).is_empty());
    }

    #[test]
    fn success_before_the_actions_finish_does_not_end_the_step() {
        let (mut s, _) = Sequencer::start(steps(), 0.0);
        assert!(s.update(0.1, false, true).is_empty());
        assert_eq!(s.step, 0);
    }

    #[test]
    fn a_timeout_stops_the_sequence_with_the_step_named() {
        let (mut s, _) = Sequencer::start(steps(), 1.0);
        assert!(s.update(6.0, false, false).is_empty());
        let ev = s.update(6.01, false, false);
        assert_eq!(
            ev,
            vec![Event::Stopped("step one timed out after 5 s".into())]
        );
        assert_eq!(s.phase, Phase::Stopped);
        assert_eq!(s.current(), None);
        assert!(s.update(7.0, true, true).is_empty());
    }

    #[test]
    fn timeouts_scale() {
        let (mut s, _) = Sequencer::start(steps(), 0.0);
        s.timeout_scale = 2.0;
        assert!(s.update(9.9, false, false).is_empty());
        assert_eq!(
            s.update(10.1, false, false),
            vec![Event::Stopped("step one timed out after 10 s".into())]
        );
    }

    #[test]
    fn a_stop_from_outside_ends_the_run() {
        let (mut s, _) = Sequencer::start(steps(), 0.0);
        assert_eq!(
            s.stop("arm A tracking error"),
            Event::Stopped("arm A tracking error".into())
        );
        assert_eq!(s.phase, Phase::Stopped);
        assert_eq!(s.step_name(), "one");
    }
}
