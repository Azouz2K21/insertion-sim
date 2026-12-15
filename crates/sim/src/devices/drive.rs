//! Joint drive: PI velocity loop to torque, saturated at the rated torque or a lower fault limit.

use proto::v1::Drive as DriveMsg;

/// One joint drive.
pub struct Drive {
    kp: f64,
    ki: f64,
    rated_nm: f64,
    integral: f64,
    torque: f64,
    limited: bool,
    enabled: bool,
}

impl Drive {
    /// Drive with PI gains, rated torque and the integral preset to the torque that holds the joint.
    pub fn new(kp: f64, ki: f64, rated_nm: f64, holding_nm: f64) -> Drive {
        let integral = holding_nm.clamp(-rated_nm, rated_nm);
        Drive {
            kp,
            ki,
            rated_nm,
            integral,
            torque: 0.0,
            limited: false,
            enabled: true,
        }
    }

    /// Start a control period: enable state from the command, saturation flag cleared.
    pub fn start_period(&mut self, enabled: bool) {
        self.enabled = enabled;
        self.limited = false;
    }

    /// One loop update at the physics step `dt` (s); returns the torque (N m) to apply.
    pub fn update(
        &mut self,
        command: f64,
        velocity: f64,
        dt: f64,
        fault_limit_nm: Option<f64>,
    ) -> f64 {
        if !self.enabled {
            self.torque = 0.0;
            return 0.0;
        }
        let limit = fault_limit_nm.map_or(self.rated_nm, |l| l.min(self.rated_nm));
        let error = command - velocity;
        self.integral = (self.integral + self.ki * error * dt).clamp(-limit, limit);
        let wanted = self.kp * error + self.integral;
        self.torque = wanted.clamp(-limit, limit);
        self.limited |= wanted.abs() > limit;
        self.torque
    }

    /// Status of the period so far.
    pub fn status(&self) -> DriveMsg {
        DriveMsg {
            enabled: self.enabled,
            torque_limited: self.limited,
            torque_nm: self.torque,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holds_with_the_preset_integral() {
        let mut d = Drive::new(400.0, 4000.0, 330.0, 90.0);
        assert_eq!(d.update(0.0, 0.0, 0.0005, None), 90.0);
    }

    #[test]
    fn tracks_a_velocity_on_an_inertia() {
        let (inertia, dt) = (2.0, 0.0005);
        let mut d = Drive::new(400.0, 4000.0, 330.0, 0.0);
        let mut v = 0.0;
        for _ in 0..2000 {
            v += d.update(0.5, v, dt, None) / inertia * dt;
        }
        assert!((v - 0.5).abs() < 1e-3, "{v}");
        assert!(!d.status().torque_limited);
    }

    #[test]
    fn saturates_at_the_rated_or_fault_limit() {
        let mut d = Drive::new(400.0, 4000.0, 56.0, 0.0);
        assert_eq!(d.update(10.0, 0.0, 0.0005, None), 56.0);
        assert!(d.status().torque_limited);
        d.start_period(true);
        assert!(!d.status().torque_limited);
        assert_eq!(d.update(-10.0, 0.0, 0.0005, Some(20.0)), -20.0);
        assert_eq!(d.update(-10.0, 0.0, 0.0005, Some(80.0)), -56.0);
    }

    #[test]
    fn disabled_drive_gives_no_torque() {
        let mut d = Drive::new(400.0, 4000.0, 330.0, 90.0);
        d.start_period(false);
        assert_eq!(d.update(1.0, 0.0, 0.0005, None), 0.0);
        let s = d.status();
        assert!(!s.enabled && s.torque_nm == 0.0);
        d.start_period(true);
        assert!(d.update(0.0, 0.0, 0.0005, None) > 89.0);
    }
}
