//! Wall-clock pacing of the bus cycle and its timing statistics; none of it enters the run log.

use std::time::{Duration, Instant};

/// When frames may go out: frame k no earlier than (k + 1) wall periods after command 0 arrived.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Schedule {
    /// Multiple of real time: 1 holds the control period to the wall clock, 0.5 runs at half speed.
    pub pace: f64,
    wall_period_ns: f64,
}

impl Schedule {
    /// Schedule for a control period at `pace` times real time; None for pace 0 (as fast as possible).
    pub fn new(period_ns: u64, pace: f64) -> Result<Option<Schedule>, String> {
        if !(pace.is_finite() && pace >= 0.0) {
            return Err(format!(
                "pace {pace}: must be 0 (as fast as possible) or more"
            ));
        }
        Ok((pace > 0.0).then(|| Schedule {
            pace,
            wall_period_ns: period_ns as f64 / pace,
        }))
    }

    /// Scheduled send time of frame k, ns after command 0 arrived.
    pub fn send_ns(&self, k: u64) -> u64 {
        ((k + 1) as f64 * self.wall_period_ns).round() as u64
    }
}

/// Per-cycle wall-clock samples of a paced run, ns; index k is cycle k.
#[derive(Clone, Debug, PartialEq)]
pub struct Timing {
    pub schedule: Schedule,
    /// Command k in to frame k ready.
    pub step_ns: Vec<u64>,
    /// Frame k sent this long after its scheduled time.
    pub send_late_ns: Vec<u64>,
    /// Frame k sent to command k + 1 in.
    pub response_ns: Vec<u64>,
    /// Command k + 1 came after frame k + 1's scheduled send time: a deadline miss.
    pub missed: Vec<bool>,
    last_sent_ns: Option<u64>,
}

impl Timing {
    pub fn new(schedule: Schedule) -> Timing {
        Timing {
            schedule,
            step_ns: Vec::new(),
            send_late_ns: Vec::new(),
            response_ns: Vec::new(),
            missed: Vec::new(),
            last_sent_ns: None,
        }
    }

    /// Command k came in `at_ns` after command 0; it answers frame k - 1.
    pub fn command(&mut self, k: u64, at_ns: u64) {
        if let Some(sent) = self.last_sent_ns.take() {
            self.response_ns.push(at_ns.saturating_sub(sent));
            self.missed.push(at_ns > self.schedule.send_ns(k));
        }
    }

    /// Cycle k took `ns` from its command to its frame.
    pub fn stepped(&mut self, ns: u64) {
        self.step_ns.push(ns);
    }

    /// Frame k went out `at_ns` after command 0.
    pub fn sent(&mut self, k: u64, at_ns: u64) {
        self.send_late_ns
            .push(at_ns.saturating_sub(self.schedule.send_ns(k)));
        self.last_sent_ns = Some(at_ns);
    }

    pub fn misses(&self) -> u64 {
        self.missed.iter().filter(|&&m| m).count() as u64
    }

    pub fn report(&self) -> Report {
        Report {
            pace: self.schedule.pace,
            cycles: self.step_ns.len() as u64,
            deadline_misses: self.misses(),
            response_us: Spread::of(&self.response_ns),
            step_us: Spread::of(&self.step_ns),
            send_late_us: Spread::of(&self.send_late_ns),
        }
    }

    /// One row per cycle: cycle, step_us, send_late_us, response_us, missed (the last frame has no response).
    pub fn csv(&self) -> String {
        let us = |v: Option<&u64>| v.map_or(String::new(), |&ns| format!("{:.1}", ns as f64 / 1e3));
        let mut out = String::from("cycle,step_us,send_late_us,response_us,missed\n");
        for k in 0..self.step_ns.len() {
            let missed = self
                .missed
                .get(k)
                .map_or(String::new(), |&m| u8::from(m).to_string());
            out += &format!(
                "{k},{},{},{},{missed}\n",
                us(self.step_ns.get(k)),
                us(self.send_late_ns.get(k)),
                us(self.response_ns.get(k))
            );
        }
        out
    }
}

/// p50, p99 and max of one timing, us.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spread {
    pub p50: f64,
    pub p99: f64,
    pub max: f64,
}

impl Spread {
    fn of(ns: &[u64]) -> Spread {
        let mut sorted = ns.to_vec();
        sorted.sort_unstable();
        let us = |p| percentile(&sorted, p) as f64 / 1e3;
        Spread {
            p50: us(50.0),
            p99: us(99.0),
            max: us(100.0),
        }
    }

    fn json(&self) -> String {
        format!(
            "{{\"p50\": {:.1}, \"p99\": {:.1}, \"max\": {:.1}}}",
            self.p50, self.p99, self.max
        )
    }
}

/// Nearest-rank percentile of sorted samples; 0 when there are none.
pub fn percentile(sorted: &[u64], p: f64) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    let rank = (p / 100.0 * sorted.len() as f64).ceil() as usize;
    sorted[rank.clamp(1, sorted.len()) - 1]
}

/// What a paced run reports: misses and the spread of each timing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    pub pace: f64,
    pub cycles: u64,
    pub deadline_misses: u64,
    pub response_us: Spread,
    pub step_us: Spread,
    pub send_late_us: Spread,
}

impl Report {
    pub fn json(&self) -> String {
        format!(
            "{{\"pace\": {}, \"cycles\": {}, \"deadline_misses\": {}, \"response_us\": {}, \"step_us\": {}, \"send_late_us\": {}}}",
            self.pace,
            self.cycles,
            self.deadline_misses,
            self.response_us.json(),
            self.step_us.json(),
            self.send_late_us.json()
        )
    }
}

/// Holds each frame to its wall deadline and records the timing of every cycle.
pub struct Pacer {
    pub timing: Timing,
    start: Option<Instant>,
    arrived: Option<Instant>,
    k: u64,
}

fn ns(d: Duration) -> u64 {
    d.as_nanos() as u64
}

impl Pacer {
    pub fn new(schedule: Schedule) -> Pacer {
        Pacer {
            timing: Timing::new(schedule),
            start: None,
            arrived: None,
            k: 0,
        }
    }

    /// A command just came in; the first one starts the clock.
    pub fn command(&mut self) {
        let now = Instant::now();
        let start = *self.start.get_or_insert(now);
        self.timing.command(self.k, ns(now - start));
        self.arrived = Some(now);
    }

    /// The frame is ready: wait for its send time, then count it as sent.
    pub fn hold(&mut self) {
        let (Some(start), Some(arrived)) = (self.start, self.arrived.take()) else {
            return;
        };
        self.timing.stepped(ns(arrived.elapsed()));
        wait_until(start + Duration::from_nanos(self.timing.schedule.send_ns(self.k)));
        self.timing.sent(self.k, ns(start.elapsed()));
        self.k += 1;
    }
}

/// Sleep to about 1 ms before the deadline, then spin: an OS sleep can overshoot by a timer tick.
pub fn wait_until(deadline: Instant) {
    const SPIN: Duration = Duration::from_millis(1);
    let now = Instant::now();
    if deadline > now + SPIN {
        std::thread::sleep(deadline - now - SPIN);
    }
    while Instant::now() < deadline {
        std::hint::spin_loop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn schedule(pace: f64) -> Schedule {
        Schedule::new(2_000_000, pace).unwrap().unwrap()
    }

    #[test]
    fn frame_k_is_due_k_plus_one_wall_periods_after_the_first_command() {
        assert_eq!(schedule(1.0).send_ns(0), 2_000_000);
        assert_eq!(schedule(1.0).send_ns(9), 20_000_000);
        assert_eq!(schedule(0.5).send_ns(0), 4_000_000);
        assert_eq!(schedule(2.0).send_ns(3), 4_000_000);
        assert_eq!(Schedule::new(2_000_000, 0.0), Ok(None));
        assert!(Schedule::new(2_000_000, -1.0).is_err());
        assert!(Schedule::new(2_000_000, f64::NAN).is_err());
    }

    #[test]
    fn a_command_after_the_next_send_time_is_a_miss() {
        let mut t = Timing::new(schedule(1.0));
        // Cycle 0: command at 0, frame due and sent at 2.0 ms.
        t.command(0, 0);
        t.stepped(300_000);
        t.sent(0, 2_000_060);
        // Command 1 at 2.4 ms: 0.4 ms response, before frame 1's 4 ms deadline.
        t.command(1, 2_400_060);
        t.stepped(250_000);
        t.sent(1, 4_000_000);
        // Command 2 at 6.1 ms: after frame 2's 6 ms deadline, a miss; frame 2 goes out late.
        t.command(2, 6_100_000);
        t.stepped(400_000);
        t.sent(2, 6_500_000);
        assert_eq!(t.response_ns, [400_000, 2_100_000]);
        assert_eq!(t.missed, [false, true]);
        assert_eq!(t.send_late_ns, [60, 0, 500_000]);
        assert_eq!(t.misses(), 1);
        let r = t.report();
        assert_eq!((r.pace, r.cycles, r.deadline_misses), (1.0, 3, 1));
        assert_eq!(
            r.response_us,
            Spread {
                p50: 400.0,
                p99: 2100.0,
                max: 2100.0
            }
        );
        assert_eq!(r.step_us.p50, 300.0);
        assert_eq!(r.send_late_us.max, 500.0);
        assert_eq!(
            t.csv(),
            "cycle,step_us,send_late_us,response_us,missed\n\
             0,300.0,0.1,400.0,0\n\
             1,250.0,0.0,2100.0,1\n\
             2,400.0,500.0,,\n"
        );
    }

    #[test]
    fn a_frame_sent_early_counts_as_on_time() {
        let mut t = Timing::new(schedule(1.0));
        t.command(0, 0);
        t.sent(0, 1_000_000);
        assert_eq!(t.send_late_ns, [0]);
    }

    #[test]
    fn nearest_rank_percentiles() {
        let v: Vec<u64> = (1..=100).collect();
        assert_eq!(
            (
                percentile(&v, 50.0),
                percentile(&v, 99.0),
                percentile(&v, 100.0)
            ),
            (50, 99, 100)
        );
        assert_eq!(percentile(&[7], 50.0), 7);
        assert_eq!(percentile(&[1, 2, 3], 0.0), 1);
        assert_eq!(percentile(&[], 50.0), 0);
        assert_eq!(percentile(&[10, 20, 30, 40], 50.0), 20);
        assert_eq!(percentile(&[10, 20, 30, 40], 99.0), 40);
    }

    #[test]
    fn report_is_one_json_object() {
        let mut t = Timing::new(schedule(0.5));
        t.command(0, 0);
        t.stepped(1_500);
        t.sent(0, 4_000_000);
        assert_eq!(
            t.report().json(),
            "{\"pace\": 0.5, \"cycles\": 1, \"deadline_misses\": 0, \"response_us\": {\"p50\": 0.0, \"p99\": 0.0, \"max\": 0.0}, \
             \"step_us\": {\"p50\": 1.5, \"p99\": 1.5, \"max\": 1.5}, \"send_late_us\": {\"p50\": 0.0, \"p99\": 0.0, \"max\": 0.0}}"
        );
    }
}
