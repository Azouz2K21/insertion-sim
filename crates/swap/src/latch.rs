//! Battery latch: the button's tooth holds the battery behind the bay's lip; pressing it past the lip frees it.
//!
//! Contacts move the button (the lip's chamfer presses it on the way in, the arm presses it to take the battery out).
//! At ideal fidelity this logic turns the button travel and the battery's seat error into the latch state, which a
//! weld then enforces. At high fidelity the tooth alone holds the battery, and `tooth_in_notch` reads the state from
//! where the tooth is.

/// Button travel past which the tooth is below the lip and the latch lets go, m (the tooth stands 2.5 mm proud).
pub const RELEASE_TRAVEL: f64 = 0.003;
/// Button travel that means the tooth is riding under the lip on the way in, m.
pub const RIDE_TRAVEL: f64 = 0.002;
/// Button travel under which the tooth has snapped up into the notch, m.
pub const SNAP_TRAVEL: f64 = 0.0005;
/// Seat error under which the battery is home against the bay stop, m.
pub const SEAT_TOLERANCE: f64 = 0.0015;
/// Seat error beyond which the battery is out of the bay and a ride no longer counts, m.
pub const IN_BAY: f64 = 0.03;

/// Underside of the bay's lip and notch plates, drone frame, m.
pub const LIP_Z: f64 = 0.021;
/// The notch, along the bay axis in the drone frame, m: open above the tooth, closed outwards by the lip.
pub const NOTCH_X: [f64; 2] = [0.013, 0.025];
/// Half width of the notch, m.
pub const NOTCH_HALF_Y: f64 = 0.012;
/// Radius of the tooth (a capsule across the bay), m.
pub const TOOTH_R: f64 = 0.003;
/// The tooth must stand this far above the lip's underside to count as in the notch, m.
pub const TOOTH_HOLD: f64 = 0.0002;
/// The tooth's centre may stand this far past the lip's inner edge less its radius (it rests against the lip), m.
pub const TOOTH_PAST: f64 = 0.0005;
/// Button travel past which the tooth's top is below the lip and the battery can slide out, m.
pub const CLEAR_TRAVEL: f64 = 0.0025;

/// Whether the tooth (centre in the drone frame, m) sits in the notch: above the lip's underside, inside the notch's
/// opening, so the lip blocks the battery's way out.
pub fn tooth_in_notch(tooth: &nalgebra::Vector3<f64>) -> bool {
    tooth.z + TOOTH_R > LIP_Z + TOOTH_HOLD
        && tooth.x > NOTCH_X[0]
        && tooth.x < NOTCH_X[1] - TOOTH_R + TOOTH_PAST
        && tooth.y.abs() < NOTCH_HALF_Y
}

/// What changed in one update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Change {
    Released,
    /// The button rode in over the lip and snapped into the notch at full seat.
    Engaged,
}

/// Latch of one battery in the drone's bay.
#[derive(Clone, Debug, Default)]
pub struct Latch {
    pub engaged: bool,
    /// The button has ridden under the lip during this insertion.
    pub ridden: bool,
    /// Fault: the latch does not let go when the button is pressed.
    pub stuck: bool,
}

impl Latch {
    /// Latch already holding a seated battery.
    pub fn engaged() -> Latch {
        Latch {
            engaged: true,
            ..Latch::default()
        }
    }

    /// Update from the button travel (m, positive pressed in) and the battery's distance from its seat (m).
    pub fn update(&mut self, travel: f64, seat_error: f64) -> Option<Change> {
        if self.engaged {
            if travel > RELEASE_TRAVEL && !self.stuck {
                self.engaged = false;
                self.ridden = false;
                return Some(Change::Released);
            }
            return None;
        }
        if seat_error > IN_BAY {
            self.ridden = false;
        } else if travel > RIDE_TRAVEL {
            self.ridden = true;
        } else if self.ridden && travel < SNAP_TRAVEL && seat_error < SEAT_TOLERANCE {
            self.engaged = true;
            self.ridden = false;
            return Some(Change::Engaged);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tooth_is_in_the_notch_only_above_the_lip_and_inside_the_opening() {
        use nalgebra::Vector3;
        // Seated with the button up: the tooth stands 2.5 mm into the notch.
        assert!(tooth_in_notch(&Vector3::new(0.021, 0.0, 0.0205)));
        // Pressed 2.5 mm: its top is level with the lip, free.
        assert!(!tooth_in_notch(&Vector3::new(
            0.021,
            0.0,
            0.0205 - CLEAR_TRAVEL
        )));
        // Up, but out past the lip or out of the bay.
        assert!(!tooth_in_notch(&Vector3::new(0.026, 0.0, 0.0205)));
        // Resting against the lip (1 mm out) counts; half under the lip does not.
        assert!(tooth_in_notch(&Vector3::new(0.022, 0.0, 0.0205)));
        assert!(!tooth_in_notch(&Vector3::new(0.024, 0.0, 0.0205)));
        assert!(!tooth_in_notch(&Vector3::new(0.021, 0.02, 0.0205)));
    }

    #[test]
    fn pressing_past_the_release_travel_frees_the_battery() {
        let mut l = Latch::engaged();
        assert_eq!(l.update(0.0025, 0.0), None);
        assert!(l.engaged);
        assert_eq!(l.update(0.0035, 0.0), Some(Change::Released));
        assert!(!l.engaged);
    }

    #[test]
    fn a_stuck_latch_holds_however_hard_the_button_is_pressed() {
        let mut l = Latch {
            stuck: true,
            ..Latch::engaged()
        };
        assert_eq!(l.update(0.006, 0.0), None);
        assert!(l.engaged);
    }

    #[test]
    fn insertion_ticks_only_after_riding_the_lip_and_snapping_at_the_seat() {
        let mut l = Latch::default();
        // Sliding in, button free: nothing.
        assert_eq!(l.update(0.0, 0.02), None);
        // At the seat without having ridden the lip: no tick (the button was never pressed by the lip).
        assert_eq!(l.update(0.0, 0.0005), None);
        let mut l = Latch::default();
        assert_eq!(l.update(0.0028, 0.012), None);
        assert!(l.ridden);
        // Snapped out but still 5 mm from the seat: not yet.
        assert_eq!(l.update(0.0001, 0.005), None);
        assert_eq!(l.update(0.0001, 0.001), Some(Change::Engaged));
        assert!(l.engaged && !l.ridden);
    }

    #[test]
    fn a_ride_is_forgotten_once_the_battery_leaves_the_bay() {
        let mut l = Latch::default();
        l.update(0.003, 0.01);
        l.update(0.0, 0.05);
        assert!(!l.ridden);
        assert_eq!(l.update(0.0, 0.0), None);
    }

    #[test]
    fn releasing_by_hand_then_letting_go_at_the_seat_relatches() {
        let mut l = Latch::engaged();
        l.update(0.004, 0.0);
        assert_eq!(l.update(0.004, 0.0), None);
        assert_eq!(l.update(0.0, 0.0), Some(Change::Engaged));
    }
}
