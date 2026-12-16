//! Battery charging in the rack at high fidelity: a 4S lithium-ion pack on a CC-CV charger, through its contacts.
//!
//! The pack is a voltage source (open-circuit voltage from the state of charge) behind a series resistance. The charger
//! pushes a constant current (CC) until the terminal voltage reaches 4.2 V per cell, then holds that voltage (CV) while the
//! current tapers, and stops below C/20. Time is compressed so a charge fits in the run.

/// Pack capacity, A h (4S, 14.8 V nominal, 74 W h).
pub const CAPACITY_AH: f64 = 5.0;
/// Cells in series.
pub const CELLS: f64 = 4.0;
/// Constant-current phase, in multiples of the capacity (1C = 5 A).
pub const C_RATE: f64 = 1.0;
/// Charge voltage per cell in the CV phase, V.
pub const CV_CELL_V: f64 = 4.2;
/// Series resistance of the pack and its contacts, ohm.
pub const RESISTANCE_OHM: f64 = 0.12;
/// The charge ends when the CV current falls below this fraction of the capacity (C/20).
pub const CUTOFF_C: f64 = 0.05;
/// Least normal force between a battery's contacts and the charger's for current to flow, N.
pub const CONTACT_N: f64 = 1.0;

/// Open-circuit voltage of one cell against the state of charge (%), a typical lithium-ion curve.
const OCV: [(f64, f64); 8] = [
    (0.0, 3.30),
    (10.0, 3.55),
    (20.0, 3.65),
    (40.0, 3.75),
    (60.0, 3.87),
    (80.0, 4.00),
    (90.0, 4.08),
    (100.0, 4.20),
];

/// Open-circuit voltage of the pack at a state of charge (%), V.
pub fn ocv(soc: f64) -> f64 {
    let s = soc.clamp(0.0, 100.0);
    let i = OCV
        .iter()
        .position(|&(x, _)| x >= s)
        .unwrap_or(OCV.len() - 1)
        .max(1);
    let ((x0, v0), (x1, v1)) = (OCV[i - 1], OCV[i]);
    CELLS * (v0 + (v1 - v0) * (s - x0) / (x1 - x0))
}

/// Charger state of one battery.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Charge {
    /// Current into the pack, A.
    pub current_a: f64,
    /// Terminal voltage while charging, V (0 when off the charger).
    pub voltage_v: f64,
    /// In the constant-voltage phase.
    pub cv: bool,
    /// Charged to the cut-off; the charger has stopped.
    pub full: bool,
}

impl Charge {
    /// Current the charger drives into a pack at this state of charge, A, and whether it is in the CV phase.
    pub fn current(soc: f64) -> (f64, bool) {
        let cc = C_RATE * CAPACITY_AH;
        let headroom = CELLS * CV_CELL_V - ocv(soc);
        let cv = headroom / RESISTANCE_OHM;
        if cv < cc {
            (cv.max(0.0), true)
        } else {
            (cc, false)
        }
    }

    /// One step of `dt` sim seconds on the charger (`touching`: its contacts press hard enough), time-compressed by
    /// `speedup`; returns the new state of charge (%).
    pub fn step(&mut self, soc: f64, touching: bool, dt: f64, speedup: f64) -> f64 {
        if !touching {
            *self = Charge {
                full: self.full,
                ..Charge::default()
            };
            return soc;
        }
        let (i, cv) = Charge::current(soc);
        if self.full || (cv && i < CUTOFF_C * CAPACITY_AH) {
            *self = Charge {
                voltage_v: ocv(soc),
                full: true,
                ..Charge::default()
            };
            return soc;
        }
        *self = Charge {
            current_a: i,
            voltage_v: ocv(soc) + i * RESISTANCE_OHM,
            cv,
            full: false,
        };
        (soc + 100.0 * i * dt * speedup / (3600.0 * CAPACITY_AH)).min(100.0)
    }
}

/// Time compression that gives this state-of-charge rate (%/s of sim time) in the CC phase.
pub fn speedup(cc_rate_pct_s: f64) -> f64 {
    cc_rate_pct_s / (100.0 * C_RATE / 3600.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ocv_rises_from_empty_to_full() {
        assert!((ocv(0.0) - 13.2).abs() < 1e-9 && (ocv(100.0) - 16.8).abs() < 1e-9);
        assert!((ocv(50.0) - 4.0 * 3.81).abs() < 1e-9);
        let mut last = 0.0;
        for s in 0..=100 {
            let v = ocv(s as f64);
            assert!(v > last);
            last = v;
        }
    }

    #[test]
    fn a_full_charge_is_cc_then_cv_and_stops_at_c_over_20() {
        let (mut c, mut soc, dt) = (Charge::default(), 18.0, 0.01);
        let (mut t, mut cv_at, mut done_at) = (0.0, None, None);
        while t < 4.0 * 3600.0 && done_at.is_none() {
            soc = c.step(soc, true, dt * 100.0, 1.0);
            t += dt * 100.0;
            if c.cv && cv_at.is_none() {
                cv_at = Some((t, soc));
            }
            if !c.cv && !c.full {
                assert!((c.current_a - 5.0).abs() < 1e-12);
            }
            if c.full {
                done_at = Some((t, soc));
            }
        }
        let (t_cv, soc_cv) = cv_at.unwrap();
        let (t_end, soc_end) = done_at.unwrap();
        // CC to about 86 % in under an hour, then a CV taper of about half an hour to above 99 %.
        assert!(
            soc_cv > 80.0 && soc_cv < 90.0 && t_cv < 3600.0,
            "{t_cv} {soc_cv}"
        );
        assert!(soc_end > 99.0 && t_end > t_cv + 600.0, "{t_end} {soc_end}");
        assert_eq!(c.current_a, 0.0);
    }

    #[test]
    fn no_contact_no_current_and_the_compression_scales_time() {
        let mut c = Charge::default();
        assert_eq!(c.step(50.0, false, 1.0, 36.0), 50.0);
        assert_eq!(c.current_a, 0.0);
        assert!((speedup(1.0) - 36.0).abs() < 1e-9);
        let soc = c.step(50.0, true, 1.0, speedup(1.0));
        assert!((soc - 51.0).abs() < 1e-9, "{soc}");
        assert_eq!(c.current_a, 5.0);
    }
}
