//! Samples kept with the time they were taken, read back after a latency.

use std::collections::VecDeque;

/// A bounded history of time-stamped samples.
pub struct DelayLine<T> {
    samples: VecDeque<(u64, T)>,
    capacity: usize,
}

impl<T: Clone> DelayLine<T> {
    /// Keep at most `capacity` samples.
    pub fn new(capacity: usize) -> DelayLine<T> {
        DelayLine {
            samples: VecDeque::with_capacity(capacity),
            capacity,
        }
    }

    /// Add a sample taken at `stamp_ns`; stamps must not decrease.
    pub fn push(&mut self, stamp_ns: u64, sample: T) {
        if self.samples.len() == self.capacity {
            self.samples.pop_front();
        }
        self.samples.push_back((stamp_ns, sample));
    }

    /// The newest sample taken at or before `cutoff_ns`.
    pub fn at(&self, cutoff_ns: u64) -> Option<(u64, T)> {
        self.samples
            .iter()
            .rev()
            .find(|(stamp, _)| *stamp <= cutoff_ns)
            .cloned()
    }

    /// The oldest sample kept.
    pub fn oldest(&self) -> Option<(u64, T)> {
        self.samples.front().cloned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn returns_the_newest_sample_old_enough() {
        let mut d = DelayLine::new(8);
        for k in 0..5u64 {
            d.push(k * 10, k);
        }
        assert_eq!(d.at(25), Some((20, 2)));
        assert_eq!(d.at(40), Some((40, 4)));
        assert_eq!(d.at(1000), Some((40, 4)));
    }

    #[test]
    fn drops_the_oldest_beyond_capacity() {
        let mut d = DelayLine::new(3);
        for k in 0..5u64 {
            d.push(k, k);
        }
        assert_eq!(d.oldest(), Some((2, 2)));
        assert_eq!(d.at(1), None);
    }
}
