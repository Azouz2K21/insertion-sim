//! Surface motion estimator. The first seconds of depth samples give the cardiac and respiratory frequencies
//! (least-squares harmonic fits over a frequency grid); from then on an extended Kalman filter tracks the offset,
//! both frequencies and the phasor of each harmonic, and the model is evaluated ahead of the newest sample to cancel
//! the sensor latency. A consistency check against the model of a quarter second ago flags motion it cannot explain.
//! Lateral motion comes from the camera, regressed on the cardiac and respiratory components. Units: um and s.

use crate::config::EstimatorConfig;
use nalgebra::{DMatrix, DVector, SMatrix, SVector};
use std::collections::VecDeque;
use std::f64::consts::TAU;

const N: usize = 13;
type V = SVector<f64, N>;
type M = SMatrix<f64, N, N>;
const OFF: usize = 0;
const WC: usize = 1;
const WR: usize = 2;
/// Harmonic phasors: index of the cosine part, harmonic number, cardiac (else respiratory).
const PAIRS: [(usize, f64, bool); 5] = [
    (3, 1.0, true),
    (5, 2.0, true),
    (7, 3.0, true),
    (9, 1.0, false),
    (11, 2.0, false),
];
/// Age of the model the consistency check compares each sample with, s.
const CHECK_AGE_S: f64 = 0.25;
/// In contact the dimple correction is uncertain by this fraction of itself.
const CONTACT_BIAS_REL: f64 = 0.25;
const SNAPSHOT_S: f64 = 0.05;

/// The model at one time: offset, frequencies (rad/s) and rotating phasors.
#[derive(Clone, Debug, PartialEq)]
pub struct Harmonic {
    pub t: f64,
    x: V,
}

/// Value of the model at a time: total, velocity, and the cardiac and respiratory parts (no offset).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Eval {
    pub value: f64,
    pub velocity: f64,
    pub cardiac: f64,
    pub respiratory: f64,
}

impl Harmonic {
    fn omega(&self, cardiac: bool) -> f64 {
        self.x[if cardiac { WC } else { WR }]
    }

    /// The model at time `t`, with the state rotated forward (or back) from its own time.
    pub fn eval(&self, t: f64) -> Eval {
        let dt = t - self.t;
        let mut e = Eval {
            value: self.x[OFF],
            ..Default::default()
        };
        for &(i, h, cardiac) in &PAIRS {
            let w = h * self.omega(cardiac);
            let (s, c) = (w * dt).sin_cos();
            let (x, y) = (self.x[i], self.x[i + 1]);
            let xr = c * x - s * y;
            let yr = s * x + c * y;
            e.value += xr;
            e.velocity -= w * yr;
            if cardiac {
                e.cardiac += xr;
            } else {
                e.respiratory += xr;
            }
        }
        e
    }

    /// State and its Jacobian after `dt`.
    fn propagate(&self, dt: f64) -> (V, M) {
        let mut x = self.x;
        let mut f = M::identity();
        for &(i, h, cardiac) in &PAIRS {
            let wi = if cardiac { WC } else { WR };
            let w = h * self.x[wi];
            let (s, c) = (w * dt).sin_cos();
            let (px, py) = (self.x[i], self.x[i + 1]);
            let xr = c * px - s * py;
            let yr = s * px + c * py;
            x[i] = xr;
            x[i + 1] = yr;
            f[(i, i)] = c;
            f[(i, i + 1)] = -s;
            f[(i + 1, i)] = s;
            f[(i + 1, i + 1)] = c;
            f[(i, wi)] = -h * dt * yr;
            f[(i + 1, wi)] = h * dt * xr;
        }
        (x, f)
    }

    pub fn frequencies_hz(&self) -> (f64, f64) {
        (self.x[WC] / TAU, self.x[WR] / TAU)
    }
}

/// Least-squares fit of an offset plus harmonics of the given (frequency Hz, harmonics) to (t, y).
fn fit(ts: &[f64], ys: &[f64], bands: &[(f64, usize)]) -> Option<(f64, DVector<f64>)> {
    let cols = 1 + bands.iter().map(|b| 2 * b.1).sum::<usize>();
    let mut ata = DMatrix::<f64>::zeros(cols, cols);
    let mut aty = DVector::<f64>::zeros(cols);
    let mut row = vec![0.0; cols];
    for (&t, &y) in ts.iter().zip(ys) {
        row[0] = 1.0;
        let mut k = 1;
        for &(f, n) in bands {
            for h in 1..=n {
                let (s, c) = (TAU * f * h as f64 * t).sin_cos();
                row[k] = c;
                row[k + 1] = s;
                k += 2;
            }
        }
        for a in 0..cols {
            aty[a] += row[a] * y;
            for b in a..cols {
                ata[(a, b)] += row[a] * row[b];
            }
        }
    }
    for a in 0..cols {
        for b in 0..a {
            ata[(a, b)] = ata[(b, a)];
        }
    }
    let coef = ata.clone().cholesky()?.solve(&aty);
    let yy: f64 = ys.iter().map(|y| y * y).sum();
    let rss = yy - coef.dot(&aty);
    Some((rss, coef))
}

/// Frequency in [lo, hi] (Hz) with the smallest residual: grid of `step`, then golden-section refinement.
fn search(ts: &[f64], ys: &[f64], lo: f64, hi: f64, step: f64, harmonics: usize) -> f64 {
    let rss = |f: f64| fit(ts, ys, &[(f, harmonics)]).map_or(f64::INFINITY, |r| r.0);
    let mut best = (f64::INFINITY, lo);
    let mut f = lo;
    while f <= hi {
        let r = rss(f);
        if r < best.0 {
            best = (r, f);
        }
        f += step;
    }
    let (mut a, mut b) = ((best.1 - step).max(lo), (best.1 + step).min(hi));
    let g = 0.5 * (5f64.sqrt() - 1.0);
    for _ in 0..24 {
        let (c, d) = (b - g * (b - a), a + g * (b - a));
        if rss(c) < rss(d) {
            b = d;
        } else {
            a = c;
        }
    }
    0.5 * (a + b)
}

/// Fit the model to the acquisition samples; returns it at the time of the last sample.
pub fn acquire(samples: &[(f64, f64)], cfg: &EstimatorConfig) -> Option<Harmonic> {
    if samples.len() < 50 {
        return None;
    }
    let t0 = samples[0].0;
    let ts: Vec<f64> = samples.iter().map(|s| s.0 - t0).collect();
    let ys: Vec<f64> = samples.iter().map(|s| s.1).collect();
    let (n, span) = (ts.len(), ts[ts.len() - 1]);
    // High-pass: subtract a centred one-second moving average, edges left out.
    let mut prefix = vec![0.0; n + 1];
    for i in 0..n {
        prefix[i + 1] = prefix[i] + ys[i];
    }
    let (mut lo, mut hi) = (0, 0);
    let (mut hts, mut hys) = (Vec::new(), Vec::new());
    for i in 0..n {
        while ts[lo] < ts[i] - 0.5 {
            lo += 1;
        }
        while hi < n && ts[hi] <= ts[i] + 0.5 {
            hi += 1;
        }
        if ts[i] >= 0.5 && ts[i] <= span - 0.5 {
            hts.push(ts[i]);
            hys.push(ys[i] - (prefix[hi] - prefix[lo]) / (hi - lo) as f64);
        }
    }
    let fc = search(&hts, &hys, cfg.cardiac_hz[0], cfg.cardiac_hz[1], 0.005, 3);
    let (_, cc) = fit(&hts, &hys, &[(fc, 3)])?;
    let rest: Vec<f64> = ts
        .iter()
        .zip(&ys)
        .map(|(&t, &y)| {
            let mut v = y;
            for h in 1..=3 {
                let (s, c) = (TAU * fc * h as f64 * t).sin_cos();
                v -= cc[2 * h - 1] * c + cc[2 * h] * s;
            }
            v
        })
        .collect();
    let fr = search(
        &ts,
        &rest,
        cfg.respiratory_hz[0],
        cfg.respiratory_hz[1],
        0.002,
        2,
    );
    let (_, coef) = fit(&ts, &ys, &[(fc, 3), (fr, 2)])?;
    let mut x = V::zeros();
    x[OFF] = coef[0];
    x[WC] = TAU * fc;
    x[WR] = TAU * fr;
    for (k, &(i, h, cardiac)) in PAIRS.iter().enumerate() {
        let (a, b) = (coef[1 + 2 * k], coef[2 + 2 * k]);
        let f = if cardiac { fc } else { fr };
        let (s, c) = (TAU * f * h * span).sin_cos();
        x[i] = a * c + b * s;
        x[i + 1] = a * s - b * c;
    }
    Some(Harmonic {
        t: samples[n - 1].0,
        x,
    })
}

/// Recursive least squares with forgetting, three parameters.
#[derive(Clone, Debug)]
struct Rls {
    theta: SVector<f64, 3>,
    p: SMatrix<f64, 3, 3>,
}

impl Rls {
    fn new() -> Rls {
        Rls {
            theta: SVector::zeros(),
            p: SMatrix::from_diagonal(&SVector::<f64, 3>::new(1.0, 1.0, 1e4)),
        }
    }

    fn update(&mut self, phi: SVector<f64, 3>, y: f64, lambda: f64) {
        let pphi = self.p * phi;
        let k = pphi / (lambda + phi.dot(&pphi));
        self.theta += k * (y - phi.dot(&self.theta));
        self.p = (self.p - k * pphi.transpose()) / lambda;
    }
}

/// The estimator of the surface motion seen by the depth sensor and the camera.
pub struct Estimator {
    cfg: EstimatorConfig,
    acquisition: Vec<(f64, f64)>,
    camera_backlog: Vec<(f64, [f64; 2])>,
    model: Option<Harmonic>,
    p: M,
    snapshots: VecDeque<Harmonic>,
    deviation_ms: f64,
    armed_at: f64,
    over: u32,
    /// Last innovation (sample minus prior), um.
    pub innovation: f64,
    /// Last deviation from the model of CHECK_AGE_S ago, um.
    pub deviation: f64,
    lateral: [Rls; 2],
    camera_samples: u32,
    last_camera: [f64; 2],
}

impl Estimator {
    pub fn new(cfg: &EstimatorConfig) -> Estimator {
        Estimator {
            cfg: cfg.clone(),
            acquisition: Vec::new(),
            camera_backlog: Vec::new(),
            model: None,
            p: M::zeros(),
            snapshots: VecDeque::new(),
            deviation_ms: 0.0,
            armed_at: f64::INFINITY,
            over: 0,
            innovation: 0.0,
            deviation: 0.0,
            lateral: [Rls::new(), Rls::new()],
            camera_samples: 0,
            last_camera: [0.0; 2],
        }
    }

    /// Collect a sample for the frequency fit.
    pub fn collect(&mut self, t: f64, y: f64) {
        self.acquisition.push((t, y));
    }

    /// Seconds of samples collected.
    pub fn collected_s(&self) -> f64 {
        match (self.acquisition.first(), self.acquisition.last()) {
            (Some(a), Some(b)) => b.0 - a.0,
            _ => 0.0,
        }
    }

    /// Mean of the collected samples (the surface offset before the fit).
    pub fn collected_mean(&self) -> Option<f64> {
        let n = self.acquisition.len();
        (n > 0).then(|| self.acquisition.iter().map(|s| s.1).sum::<f64>() / n as f64)
    }

    /// Fit the model to the collected samples and start the filter; false if the fit failed.
    pub fn start(&mut self) -> bool {
        let Some(model) = acquire(&self.acquisition, &self.cfg) else {
            return false;
        };
        let (fc, fr) = model.frequencies_hz();
        let mut p0 = V::from_element(9.0);
        p0[OFF] = 4.0;
        p0[WC] = (TAU * 0.02 * fc).powi(2);
        p0[WR] = (TAU * 0.03 * fr).powi(2);
        self.p = M::from_diagonal(&p0);
        self.snapshots.push_back(model.clone());
        self.model = Some(model);
        self.armed_at = self.acquisition.last().map_or(0.0, |s| s.0) + self.cfg.arm_s;
        for (t, xy) in std::mem::take(&mut self.camera_backlog) {
            self.camera(t, xy);
        }
        true
    }

    /// The filter has settled and the anomaly check is on.
    pub fn armed(&self, t: f64) -> bool {
        t >= self.armed_at
    }

    pub fn ready(&self) -> bool {
        self.model.is_some()
    }

    pub fn model(&self) -> Option<&Harmonic> {
        self.model.as_ref()
    }

    /// Model value at time `t` (zero before the fit).
    pub fn eval(&self, t: f64) -> Eval {
        self.model
            .as_ref()
            .map_or_else(Eval::default, |m| m.eval(t))
    }

    fn time_update(&mut self, t: f64) {
        let Some(m) = self.model.as_mut() else { return };
        let dt = t - m.t;
        if dt <= 0.0 {
            return;
        }
        let (x, f) = m.propagate(dt);
        let c = &self.cfg;
        let mut q = V::from_element(0.0);
        q[OFF] = c.offset_walk_um2_s;
        q[WC] = c.frequency_walk_rad2_s3;
        q[WR] = c.frequency_walk_rad2_s3 * 0.25;
        for &(i, _, cardiac) in &PAIRS {
            let walk = if cardiac {
                c.cardiac_walk_um2_s
            } else {
                c.respiratory_walk_um2_s
            };
            q[i] = walk;
            q[i + 1] = walk;
        }
        self.p = f * self.p * f.transpose() + M::from_diagonal(&(q * dt));
        m.x = x;
        m.t = t;
    }

    /// A depth-sensor surface sample at `t`. `bias` is how far the dimple lowers what the sensor sees while the
    /// needle is in contact: then the model coasts and the sample is only checked. Returns true on an anomaly.
    pub fn sample(
        &mut self,
        t: f64,
        y: f64,
        contact_bias: Option<f64>,
        cfg: &crate::config::FaultConfig,
    ) -> bool {
        if self.model.is_none() {
            return false;
        }
        self.time_update(t);
        let corrected = y + contact_bias.unwrap_or(0.0);
        let prior = self.eval(t).value;
        self.innovation = corrected - prior;
        {
            let r = self.cfg.noise_um.powi(2)
                + (CONTACT_BIAS_REL * contact_bias.unwrap_or(0.0)).powi(2);
            let mut h = V::zeros();
            h[OFF] = 1.0;
            for &(i, _, _) in &PAIRS {
                h[i] = 1.0;
            }
            let ph = self.p * h;
            let s = h.dot(&ph) + r;
            let k = ph / s;
            let m = self.model.as_mut().expect("model");
            m.x += k * self.innovation;
            let ikh = M::identity() - k * h.transpose();
            self.p = ikh * self.p * ikh.transpose() + k * k.transpose() * r;
        }
        let m = self.model.as_ref().expect("model").clone();
        if self.snapshots.back().is_none_or(|s| t - s.t >= SNAPSHOT_S) {
            self.snapshots.push_back(m);
        }
        while self.snapshots.len() > 2 && t - self.snapshots[1].t >= CHECK_AGE_S {
            self.snapshots.pop_front();
        }
        let old = &self.snapshots[0];
        if t - old.t < CHECK_AGE_S * 0.8 {
            return false;
        }
        let uncertainty = 0.3 * contact_bias.unwrap_or(0.0).abs();
        self.deviation = corrected - old.eval(t).value;
        let a = 1.0 - (-0.004f64 / 3.0).exp();
        if !self.armed(t) {
            self.deviation_ms += a * (self.deviation.powi(2) - self.deviation_ms);
            return false;
        }
        let limit = cfg
            .anomaly_um
            .max(cfg.anomaly_sigma * self.deviation_ms.sqrt())
            + uncertainty;
        if self.deviation.abs() > limit {
            self.over += 1;
        } else {
            self.over = 0;
            if contact_bias.is_none() {
                self.deviation_ms += a * (self.deviation.powi(2) - self.deviation_ms);
            }
        }
        self.over >= cfg.anomaly_count
    }

    /// A camera sample of the lateral tissue shift (um) taken at `t`.
    pub fn camera(&mut self, t: f64, shift: [f64; 2]) {
        self.last_camera = shift;
        let Some(m) = self.model.as_ref() else {
            self.camera_backlog.push((t, shift));
            return;
        };
        let e = m.eval(t);
        let phi = SVector::<f64, 3>::new(e.cardiac, e.respiratory, 1.0);
        let lambda = (-1.0 / (30.0 * self.cfg.lateral_forgetting_s)).exp();
        for (k, rls) in self.lateral.iter_mut().enumerate() {
            rls.update(phi, shift[k], lambda);
        }
        self.camera_samples += 1;
    }

    /// Lateral tissue shift at `t` (um): from the model once trained, else the newest camera sample.
    pub fn lateral(&self, t: f64) -> [f64; 2] {
        match &self.model {
            Some(m) if self.camera_samples >= 20 => {
                let e = m.eval(t);
                let phi = SVector::<f64, 3>::new(e.cardiac, e.respiratory, 1.0);
                [
                    phi.dot(&self.lateral[0].theta),
                    phi.dot(&self.lateral[1].theta),
                ]
            }
            _ => self.last_camera,
        }
    }

    /// Newest camera sample of the lateral shift, um.
    pub fn last_camera(&self) -> [f64; 2] {
        self.last_camera
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::test_config;

    fn surface(t: f64) -> f64 {
        let (fc, fr) = (1.23, 0.27);
        30.0 * (TAU * fc * t).sin()
            + 12.0 * (2.0 * TAU * fc * t + 0.7).sin()
            + 5.0 * (3.0 * TAU * fc * t + 1.4).sin()
            + 90.0 * (TAU * fr * t + 0.3).sin()
            + 20.0 * (2.0 * TAU * fr * t + 0.9).sin()
            + 15.0
    }

    #[test]
    fn acquisition_finds_both_frequencies() {
        let cfg = test_config();
        let samples: Vec<(f64, f64)> = (0..1500)
            .map(|i| (i as f64 * 0.004, surface(i as f64 * 0.004)))
            .collect();
        let m = acquire(&samples, &cfg.estimator).unwrap();
        let (fc, fr) = m.frequencies_hz();
        assert!((fc - 1.23).abs() < 0.002, "{fc}");
        assert!((fr - 0.27).abs() < 0.003, "{fr}");
        for t in [6.0, 6.05, 6.2] {
            let e = m.eval(t);
            assert!(
                (e.value - surface(t)).abs() < 1.0,
                "{t}: {} vs {}",
                e.value,
                surface(t)
            );
        }
    }

    #[test]
    fn filter_predicts_ahead_of_its_samples() {
        let cfg = test_config();
        let mut est = Estimator::new(&cfg.estimator);
        for i in 0..1500 {
            est.collect(i as f64 * 0.004, surface(i as f64 * 0.004));
        }
        assert!(est.start());
        let mut worst: f64 = 0.0;
        for i in 1500..3000 {
            let t = i as f64 * 0.004;
            assert!(!est.sample(t, surface(t), None, &cfg.faults));
            let ahead = t + 0.015;
            worst = worst.max((est.eval(ahead).value - surface(ahead)).abs());
        }
        assert!(worst < 1.0, "{worst}");
    }

    #[test]
    fn a_surge_is_an_anomaly() {
        let cfg = test_config();
        let mut est = Estimator::new(&cfg.estimator);
        for i in 0..1500 {
            est.collect(i as f64 * 0.004, surface(i as f64 * 0.004));
        }
        est.start();
        let mut flagged = None;
        for i in 1500..3000 {
            let t = i as f64 * 0.004;
            let surge = if t > 9.0 {
                400.0 * (std::f64::consts::PI * (t - 9.0) / 0.8).sin().powi(2)
            } else {
                0.0
            };
            if est.sample(t, surface(t) + surge, None, &cfg.faults) && flagged.is_none() {
                flagged = Some(t);
            }
        }
        let at = flagged.expect("surge flagged");
        assert!(at > 9.0 && at < 9.2, "{at}");
    }

    #[test]
    fn lateral_motion_follows_the_components() {
        let cfg = test_config();
        let mut est = Estimator::new(&cfg.estimator);
        for i in 0..1500 {
            est.collect(i as f64 * 0.004, surface(i as f64 * 0.004));
        }
        est.start();
        for i in 0..200 {
            let t = 6.0 + i as f64 / 30.0;
            let e = est.eval(t);
            est.camera(t, [0.1 * e.cardiac - 0.05 * e.respiratory + 2.0, 0.0]);
        }
        let t = 13.0;
        let e = est.eval(t);
        let want = 0.1 * e.cardiac - 0.05 * e.respiratory + 2.0;
        assert!(
            (est.lateral(t)[0] - want).abs() < 0.05,
            "{} {want}",
            est.lateral(t)[0]
        );
    }
}
