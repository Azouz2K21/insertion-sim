//! Needle-tissue interaction along the needle axis (z), with the thread and the lateral bookkeeping.
//!
//! Before puncture the needle dimples the membrane: the local tissue deflection u equals how far the tip is below
//! the undeformed surface, and the tissue pushes back with F = k u (1 + beta u) + c du/dt (Kelvin-Voigt, c = k tau).
//! The membrane fails when the elastic part reaches the puncture force. After puncture the needle slides in the
//! tissue: cutting force at the leading edge plus Coulomb and viscous friction along the inserted length; the same
//! force deflects the tissue through k and c, so the dimple relaxes after puncture and the tip advances into the
//! material. The tip depth in the material is xi = s - u - h (s surface, h tip height). SI units inside.

use crate::draws::Draws;
use crate::scenario::Tissue;

/// Tissue parameters of one run.
#[derive(Clone, Copy, Debug)]
pub struct TissueParams {
    /// Deflection stiffness, N/m.
    pub k: f64,
    /// Stiffening of the deflection, 1/m.
    pub beta: f64,
    /// Relaxation time c / k, s.
    pub tau: f64,
    pub f_puncture: f64,
    pub f_cut: f64,
    /// Coulomb friction per inserted length, N/m.
    pub friction: f64,
    /// Viscous friction per inserted length and speed, N s/m^2.
    pub viscous: f64,
    /// Lateral extent of the dimple, m: the depth sensor beside the needle sees exp(-offset / extent) of it.
    pub dimple_extent: f64,
}

/// Speed over which friction and cutting build up (smooth Coulomb), m/s.
pub const V_SMOOTH: f64 = 20e-6;

impl TissueParams {
    /// Draw the parameters of one run.
    pub fn draw(t: &Tissue, d: &mut Draws) -> TissueParams {
        TissueParams {
            k: d.take("stiffness_n_m", t.stiffness_n_m),
            beta: d.take("stiffening_per_mm", t.stiffening_per_mm) * 1e3,
            tau: d.take("relaxation_s", t.relaxation_s),
            f_puncture: d.take("puncture_force_mn", t.puncture_force_mn) * 1e-3,
            f_cut: d.take("cutting_force_mn", t.cutting_force_mn) * 1e-3,
            friction: d.take("friction_mn_per_mm", t.friction_mn_per_mm),
            viscous: d.take("viscous_mn_s_per_mm2", t.viscous_mn_s_per_mm2) * 1e3,
            dimple_extent: d.take("dimple_extent_um", t.dimple_extent_um) * 1e-6,
        }
    }

    /// Elastic force of a deflection u, N.
    pub fn elastic(&self, u: f64) -> f64 {
        self.k * u * (1.0 + self.beta * u.max(0.0))
    }
}

/// Where the needle is with respect to the tissue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Contact {
    Free,
    Dimpling,
    Penetrated,
}

impl Contact {
    pub fn name(self) -> &'static str {
        match self {
            Contact::Free => "free",
            Contact::Dimpling => "dimpling",
            Contact::Penetrated => "penetrated",
        }
    }
}

/// One insertion attempt as the physics saw it (times in s, lengths in m, forces in N, tissue frame).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Attempt {
    pub number: u32,
    pub contact_point: [f64; 2],
    pub punctured: bool,
    pub released: bool,
    pub entry: [f64; 2],
    pub anchor: [f64; 3],
    pub contact_s: f64,
    pub puncture_s: f64,
    pub release_s: f64,
    pub out_s: f64,
    pub peak_force: f64,
    pub puncture_force: f64,
    pub dimple_at_puncture: f64,
    pub rel_speed_at_puncture: f64,
    pub surface_speed_at_puncture: f64,
    pub max_lateral_drag: f64,
    pub max_depth: f64,
}

/// Things that happened in a step.
#[derive(Clone, Debug, PartialEq)]
pub enum NeedleEvent {
    Contact(u32),
    Puncture(u32),
    Release(u32),
    Freed(u32),
    Dropped(u32),
    /// The needle left the tissue (or lifted off the membrane) and the attempt is over.
    Ended(Attempt),
}

/// The needle in the tissue.
pub struct Needle {
    p: TissueParams,
    contact: Contact,
    u: f64,
    xi: f64,
    xi_max: f64,
    force: f64,
    drag: f64,
    thread_on_needle: bool,
    attempts: u32,
    attempt: Option<Attempt>,
    previous: Option<(f64, f64)>,
    stuck_break: Option<f64>,
    hold_thread: bool,
}

impl Needle {
    pub fn new(p: TissueParams) -> Needle {
        Needle {
            p,
            contact: Contact::Free,
            u: 0.0,
            xi: 0.0,
            xi_max: 0.0,
            force: 0.0,
            drag: 0.0,
            thread_on_needle: true,
            attempts: 0,
            attempt: None,
            previous: None,
            stuck_break: None,
            hold_thread: false,
        }
    }

    pub fn params(&self) -> &TissueParams {
        &self.p
    }
    pub fn contact(&self) -> Contact {
        self.contact
    }
    /// Local tissue deflection, m (down positive).
    pub fn deflection(&self) -> f64 {
        self.u
    }
    /// Tip depth in the tissue material, m.
    pub fn depth(&self) -> f64 {
        self.xi
    }
    /// Tissue force on the needle, N, resisting insertion positive.
    pub fn force(&self) -> f64 {
        self.force
    }
    /// Lateral tip offset from the entry point in the tissue frame, m.
    pub fn lateral_drag(&self) -> f64 {
        self.drag
    }
    pub fn thread_on_needle(&self) -> bool {
        self.thread_on_needle
    }
    pub fn attempts(&self) -> u32 {
        self.attempts
    }

    /// The tissue grips the needle until the pull or push on it exceeds `break_n` (None: no grip).
    pub fn set_stuck(&mut self, break_n: Option<f64>) {
        self.stuck_break = break_n;
    }

    /// The thread snags on the needle: opening the holder does not release it.
    pub fn set_hold_thread(&mut self, hold: bool) {
        self.hold_thread = hold;
    }

    /// Advance to time `t` over `dt` with the undeformed surface at `surface` and the tip at `tip` (m).
    pub fn step(
        &mut self,
        t: f64,
        dt: f64,
        surface: [f64; 3],
        tip: [f64; 3],
        holder_open: bool,
    ) -> Vec<NeedleEvent> {
        let mut events = Vec::new();
        let (s, h) = (surface[2], tip[2]);
        let (vs, vh) = match self.previous {
            Some((s0, h0)) => ((s - s0) / dt, (h - h0) / dt),
            None => (0.0, 0.0),
        };
        self.previous = Some((s, h));
        let lateral = [tip[0] - surface[0], tip[1] - surface[1]];
        let c = self.p.k * self.p.tau;
        if self.contact == Contact::Free {
            self.u *= (-dt / self.p.tau).exp();
            self.force = 0.0;
            if h < s - self.u {
                self.contact = Contact::Dimpling;
                self.attempts += 1;
                self.attempt = Some(Attempt {
                    number: self.attempts,
                    contact_point: lateral,
                    contact_s: t,
                    ..Default::default()
                });
                events.push(NeedleEvent::Contact(self.attempts));
            }
        }
        match self.contact {
            Contact::Free => {}
            Contact::Dimpling => {
                let u = s - h;
                if u <= 0.0 {
                    self.contact = Contact::Free;
                    self.u = 0.0;
                    self.force = 0.0;
                    events.extend(self.end(t));
                } else {
                    let elastic = self.p.elastic(u);
                    self.force = (elastic + c * (u - self.u) / dt).max(0.0);
                    self.u = u;
                    let a = self.attempt.as_mut().expect("an attempt while in contact");
                    a.peak_force = a.peak_force.max(self.force);
                    if elastic >= self.p.f_puncture {
                        self.contact = Contact::Penetrated;
                        self.xi = 0.0;
                        self.xi_max = 0.0;
                        self.drag = 0.0;
                        a.punctured = true;
                        a.entry = lateral;
                        a.puncture_s = t;
                        a.puncture_force = self.force;
                        a.dimple_at_puncture = u;
                        a.rel_speed_at_puncture = vs - vh;
                        a.surface_speed_at_puncture = vs;
                        events.push(NeedleEvent::Puncture(a.number));
                    }
                }
            }
            Contact::Penetrated => self.slide(t, dt, s, h, lateral, &mut events),
        }
        if self.thread_on_needle && holder_open && !self.hold_thread {
            self.thread_on_needle = false;
            let n = self.attempts;
            match (self.contact, self.attempt.as_mut()) {
                (Contact::Penetrated, Some(a)) => {
                    a.released = true;
                    a.release_s = t;
                    a.anchor = [lateral[0], lateral[1], self.xi];
                    events.push(NeedleEvent::Release(n));
                }
                _ => events.push(NeedleEvent::Dropped(n)),
            }
        }
        if !self.thread_on_needle && !holder_open && self.contact == Contact::Free {
            self.thread_on_needle = true;
        }
        events
    }

    fn slide(
        &mut self,
        t: f64,
        dt: f64,
        s: f64,
        h: f64,
        lateral: [f64; 2],
        events: &mut Vec<NeedleEvent>,
    ) {
        let p = self.p;
        let c = p.k * p.tau;
        let (u0, xi0) = (self.u, self.xi);
        let mut solved = false;
        if let Some(limit) = self.stuck_break.filter(|_| xi0 > 0.0) {
            let u = s - h - xi0;
            let f = p.elastic(u) + c * (u - u0) / dt;
            if f.abs() <= limit {
                self.u = u;
                self.force = f;
                solved = true;
            } else {
                self.stuck_break = None;
                events.push(NeedleEvent::Freed(self.attempts));
            }
        }
        if !solved {
            let xi_max = self.xi_max;
            let needle = |u: f64| -> (f64, f64) {
                let xi = s - u - h;
                let v = (xi - xi0) / dt;
                let sigma = (v / V_SMOOTH).tanh();
                let cut = if xi >= xi_max {
                    p.f_cut * sigma.max(0.0)
                } else {
                    0.0
                };
                (xi, cut + (p.friction * sigma + p.viscous * v) * xi.max(0.0))
            };
            let residual = |u: f64| p.elastic(u) + c * (u - u0) / dt - needle(u).1;
            let (mut lo, mut hi, mut width) = (u0 - 1e-6, u0 + 1e-6, 1e-6);
            while residual(lo) > 0.0 && width < 1.0 {
                width *= 2.0;
                lo = u0 - width;
            }
            width = 1e-6;
            while residual(hi) < 0.0 && width < 1.0 {
                width *= 2.0;
                hi = u0 + width;
            }
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if residual(mid) > 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            let u = 0.5 * (lo + hi);
            self.u = u;
            self.force = needle(u).1;
        }
        self.xi = s - self.u - h;
        self.xi_max = self.xi_max.max(self.xi);
        let a = self
            .attempt
            .as_mut()
            .expect("an attempt while in the tissue");
        a.peak_force = a.peak_force.max(self.force);
        a.max_depth = a.max_depth.max(self.xi);
        self.drag = ((lateral[0] - a.entry[0]).powi(2) + (lateral[1] - a.entry[1]).powi(2)).sqrt();
        a.max_lateral_drag = a.max_lateral_drag.max(self.drag);
        if self.xi <= 0.0 {
            self.contact = Contact::Free;
            self.xi = 0.0;
            self.force = 0.0;
            self.drag = 0.0;
            self.stuck_break = None;
            events.extend(self.end(t));
        }
    }

    fn end(&mut self, t: f64) -> Option<NeedleEvent> {
        self.attempt.take().map(|mut a| {
            a.out_s = t;
            NeedleEvent::Ended(a)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> TissueParams {
        TissueParams {
            k: 10.0,
            beta: 1000.0,
            tau: 0.04,
            f_puncture: 2e-3,
            f_cut: 0.4e-3,
            friction: 1.5,
            viscous: 100.0,
            dimple_extent: 150e-6,
        }
    }

    /// Drive the tip down at `speed` from 100 um above a still surface to `bottom`, hold, then back up.
    fn insert(n: &mut Needle, speed: f64, bottom: f64, open_at_bottom: bool) -> Vec<NeedleEvent> {
        let dt = 0.0005;
        let mut h = 100e-6;
        let mut t = 0.0;
        let mut events = Vec::new();
        while h > bottom {
            h -= speed * dt;
            t += dt;
            events.extend(n.step(t, dt, [0.0; 3], [0.0, 0.0, h], false));
        }
        for _ in 0..200 {
            t += dt;
            events.extend(n.step(t, dt, [0.0; 3], [0.0, 0.0, h], open_at_bottom));
        }
        while h < 200e-6 {
            h += speed * dt;
            t += dt;
            events.extend(n.step(t, dt, [0.0; 3], [0.0, 0.0, h], open_at_bottom));
        }
        events
    }

    #[test]
    fn dimples_punctures_then_drops_the_force() {
        let mut n = Needle::new(params());
        let events = insert(&mut n, 4e-3, -900e-6, true);
        let ended: Vec<&Attempt> = events
            .iter()
            .filter_map(|e| match e {
                NeedleEvent::Ended(a) => Some(a),
                _ => None,
            })
            .collect();
        assert_eq!(ended.len(), 1);
        let a = ended[0];
        assert!(a.punctured && a.released);
        let u = a.dimple_at_puncture;
        assert!((params().elastic(u) - 2e-3).abs() < 1e-4, "dimple {u}");
        assert!(u > 120e-6 && u < 200e-6, "dimple {u}");
        assert!(a.puncture_force >= 2e-3 && a.peak_force < 4e-3, "{a:?}");
        // The dimple relaxes after puncture: the anchor ends deeper than the stage travel past the dimple.
        assert!(
            a.anchor[2] > 650e-6 && a.anchor[2] < 900e-6,
            "anchor {}",
            a.anchor[2]
        );
        assert!(!n.thread_on_needle() || n.contact() == Contact::Free);
    }

    #[test]
    fn retraction_pulls_and_lets_go() {
        let mut n = Needle::new(params());
        let dt = 0.0005;
        let mut h = 100e-6;
        let mut t = 0.0;
        while h > -700e-6 {
            h -= 4e-3 * dt;
            t += dt;
            n.step(t, dt, [0.0; 3], [0.0, 0.0, h], false);
        }
        assert!(n.force() > 0.0);
        let mut pulled: f64 = 0.0;
        while n.contact() != Contact::Free {
            h += 4e-3 * dt;
            t += dt;
            n.step(t, dt, [0.0; 3], [0.0, 0.0, h], false);
            pulled = pulled.min(n.force());
        }
        assert!(pulled < -0.2e-3 && pulled > -2e-3, "{pulled}");
        assert!(n.thread_on_needle());
    }

    #[test]
    fn a_stuck_needle_holds_until_the_break_force() {
        let mut n = Needle::new(params());
        let dt = 0.0005;
        let mut h = 100e-6;
        let mut t = 0.0;
        while h > -700e-6 {
            h -= 4e-3 * dt;
            t += dt;
            n.step(t, dt, [0.0; 3], [0.0, 0.0, h], false);
        }
        n.set_stuck(Some(6e-3));
        let depth = n.depth();
        let mut freed = false;
        for _ in 0..2000 {
            h += 2e-3 * dt;
            t += dt;
            for e in n.step(t, dt, [0.0; 3], [0.0, 0.0, h], false) {
                freed |= matches!(e, NeedleEvent::Freed(_));
            }
            if freed {
                break;
            }
            assert_eq!(n.depth(), depth);
        }
        assert!(freed);
    }

    #[test]
    fn a_snagged_thread_comes_out_with_the_needle() {
        let mut n = Needle::new(params());
        n.set_hold_thread(true);
        let events = insert(&mut n, 4e-3, -900e-6, true);
        assert!(events.iter().all(|e| !matches!(e, NeedleEvent::Release(_))));
        assert!(n.thread_on_needle());
    }

    #[test]
    fn a_moving_surface_dimples_a_still_needle() {
        let mut n = Needle::new(params());
        let dt = 0.0005;
        let mut events = Vec::new();
        for k in 0..400 {
            let s = 20e-6 * k as f64 * dt / 0.01;
            events.extend(n.step(k as f64 * dt, dt, [0.0, 0.0, s], [0.0, 0.0, 50e-6], false));
        }
        assert_eq!(events[0], NeedleEvent::Contact(1));
        assert!(n.deflection() > 0.0 && n.contact() != Contact::Free);
    }
}
