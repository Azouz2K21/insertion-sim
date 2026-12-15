//! How long a condition has held.

use std::time::Duration;

/// Timer that runs while a condition is true and resets when it is false.
#[derive(Clone, Copy, Debug, Default)]
pub struct Hold(Option<Duration>);

impl Hold {
    /// Report the condition at `now`; returns seconds since it became true (0 when false).
    pub fn update(&mut self, condition: bool, now: Duration) -> f64 {
        if !condition {
            self.0 = None;
            return 0.0;
        }
        (now - *self.0.get_or_insert(now)).as_secs_f64()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_while_true_and_resets() {
        let mut hold = Hold::default();
        let ms = Duration::from_millis;
        assert_eq!(hold.update(true, ms(10)), 0.0);
        assert_eq!(hold.update(true, ms(30)), 0.02);
        assert_eq!(hold.update(false, ms(32)), 0.0);
        assert_eq!(hold.update(true, ms(34)), 0.0);
    }
}
