//! Surface motion of the tissue patch: cardiac and respiratory cycles with cycle-to-cycle variability,
//! injected events (an ectopic beat, a motion surge), or a recorded displacement trace. Units: um and s.

use crate::draws::Draws;
use crate::rng::{Rng64, Stream};
use crate::scenario::Motion;
use std::f64::consts::{PI, TAU};
use std::path::Path;

/// One cycle's shape: a sum of harmonics, shifted to start at zero and scaled to unit peak-to-peak.
#[derive(Clone, Debug)]
pub struct Wave {
    harmonics: Vec<(f64, f64)>,
    offset: f64,
    scale: f64,
}

impl Wave {
    /// Relative harmonic amplitudes and phases (deg) of harmonics 1, 2, ...
    pub fn new(amps: &[f64], phases_deg: &[f64]) -> Wave {
        let harmonics: Vec<(f64, f64)> = amps
            .iter()
            .zip(phases_deg)
            .map(|(&a, &p)| (a, p.to_radians()))
            .collect();
        let raw = |x: f64| -> f64 {
            harmonics
                .iter()
                .enumerate()
                .map(|(h, (a, p))| a * (TAU * (h + 1) as f64 * x + p).sin())
                .sum()
        };
        let samples: Vec<f64> = (0..2000).map(|i| raw(i as f64 / 2000.0)).collect();
        let lo = samples.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = samples.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        Wave {
            offset: raw(0.0),
            scale: if hi > lo { 1.0 / (hi - lo) } else { 0.0 },
            harmonics,
        }
    }

    /// Value at cycle phase `x` in [0, 1]: zero at both ends.
    pub fn eval(&self, x: f64) -> f64 {
        let raw: f64 = self
            .harmonics
            .iter()
            .enumerate()
            .map(|(h, (a, p))| a * (TAU * (h + 1) as f64 * x + p).sin())
            .sum();
        (raw - self.offset) * self.scale
    }
}

/// A train of cycles with their own period and peak-to-peak amplitude.
#[derive(Clone, Debug)]
pub struct Cycles {
    starts: Vec<f64>,
    periods: Vec<f64>,
    amps: Vec<f64>,
    wave: Wave,
}

impl Cycles {
    /// Cycles covering [0, until]: mean period and amplitude, relative variability of each, first-cycle phase.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        period: f64,
        pp: f64,
        period_var: f64,
        amp_var: f64,
        wave: Wave,
        phase: f64,
        until: f64,
        rng: &mut Rng64,
    ) -> Cycles {
        let (mut starts, mut periods, mut amps) = (Vec::new(), Vec::new(), Vec::new());
        let mut t = -phase * period;
        while t <= until + period {
            let p = period * (1.0 + period_var * rng.gaussian()).clamp(0.6, 1.4);
            starts.push(t);
            periods.push(p);
            amps.push(pp * (1.0 + amp_var * rng.gaussian()).clamp(0.3, 2.0));
            t += p;
        }
        amps.push(pp);
        Cycles {
            starts,
            periods,
            amps,
            wave,
        }
    }

    /// Displacement at time `t`, um; the amplitude blends from one cycle to the next.
    pub fn eval(&self, t: f64) -> f64 {
        let k = self.starts.partition_point(|&s| s <= t).saturating_sub(1);
        let x = ((t - self.starts[k]) / self.periods[k]).clamp(0.0, 1.0);
        let a = self.amps[k] + (self.amps[k + 1] - self.amps[k]) * x;
        a * self.wave.eval(x)
    }
}

/// An injected disturbance on top of the regular motion.
#[derive(Clone, Debug)]
enum Event {
    /// An extra (ectopic) beat of this peak-to-peak amplitude and duration.
    Beat { start: f64, duration: f64, pp: f64 },
    /// A smooth sin^2 bump of the surface (a surge), signed amplitude.
    Bump {
        start: f64,
        duration: f64,
        amplitude: f64,
    },
}

/// A recorded displacement trace, linearly interpolated, held at its ends.
#[derive(Clone, Debug)]
pub struct Trace {
    t: Vec<f64>,
    xyz: Vec<[f64; 3]>,
    lateral: bool,
}

impl Trace {
    /// Read a CSV with a header and columns t_s, z_um and optionally x_um, y_um.
    pub fn load(path: &Path) -> Result<Trace, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Trace::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn parse(text: &str) -> Result<Trace, String> {
        let mut lines = text.lines().filter(|l| !l.trim().is_empty());
        let header: Vec<String> = lines
            .next()
            .ok_or("empty trace")?
            .split(',')
            .map(|h| h.trim().to_string())
            .collect();
        let col = |name: &str| header.iter().position(|h| h == name);
        let (tc, zc) = (col("t_s").ok_or("no t_s")?, col("z_um").ok_or("no z_um")?);
        let (xc, yc) = (col("x_um"), col("y_um"));
        let (mut t, mut xyz) = (Vec::new(), Vec::new());
        for line in lines {
            let v: Vec<f64> = line
                .split(',')
                .map(|s| s.trim().parse::<f64>().map_err(|e| e.to_string()))
                .collect::<Result<_, _>>()?;
            let get = |c: Option<usize>| c.map_or(0.0, |c| v[c]);
            t.push(v[tc]);
            xyz.push([get(xc), get(yc), v[zc]]);
        }
        if t.len() < 2 || t.windows(2).any(|w| w[1] <= w[0]) {
            return Err("a trace needs two or more rows with increasing t_s".into());
        }
        Ok(Trace {
            t,
            xyz,
            lateral: xc.is_some() && yc.is_some(),
        })
    }

    fn eval(&self, t: f64) -> [f64; 3] {
        let k = self.t.partition_point(|&s| s <= t);
        if k == 0 {
            return self.xyz[0];
        }
        if k == self.t.len() {
            return self.xyz[k - 1];
        }
        let w = (t - self.t[k - 1]) / (self.t[k] - self.t[k - 1]);
        std::array::from_fn(|i| self.xyz[k - 1][i] + w * (self.xyz[k][i] - self.xyz[k - 1][i]))
    }
}

enum Source {
    Model {
        cardiac: Cycles,
        respiratory: Cycles,
    },
    Trace(Trace),
}

/// The patch surface displacement from its rest position.
pub struct SurfaceMotion {
    source: Source,
    /// Lateral gain per normal displacement: [x from cardiac, x from respiratory, y from cardiac, y from respiratory].
    gain: [f64; 4],
    beat_wave: Wave,
    mean_rr: f64,
    events: Vec<Event>,
}

impl SurfaceMotion {
    /// Build the motion of one run from the scenario, drawing its values; `dir` resolves a relative trace path.
    pub fn new(
        m: &Motion,
        draws: &mut Draws,
        seed: u64,
        until: f64,
        dir: &Path,
    ) -> Result<SurfaceMotion, String> {
        let mut rng = Rng64::new(seed, Stream::Motion);
        let hr = draws.take("heart_rate_bpm", m.heart_rate_bpm);
        let cpp = draws.take("cardiac_pp_um", m.cardiac_pp_um);
        let rr = draws.take("respiratory_rate_bpm", m.respiratory_rate_bpm);
        let rpp = draws.take("respiratory_pp_um", m.respiratory_pp_um);
        let names = [
            "lateral_x_cardiac",
            "lateral_x_respiratory",
            "lateral_y_cardiac",
            "lateral_y_respiratory",
        ];
        let gain = names.map(|n| draws.take(n, m.lateral_gain));
        let cardiac_phase = rng.uniform(0.0, 1.0);
        let respiratory_phase = rng.uniform(0.0, 1.0);
        draws.set("cardiac_start_phase", cardiac_phase);
        draws.set("respiratory_start_phase", respiratory_phase);
        let beat_wave = Wave::new(&m.cardiac_harmonics, &m.cardiac_phases_deg);
        let source = match &m.trace {
            Some(file) => Source::Trace(Trace::load(&dir.join(file))?),
            None => Source::Model {
                cardiac: Cycles::new(
                    60.0 / hr,
                    cpp,
                    m.rr_variability,
                    m.cardiac_amplitude_variability,
                    beat_wave.clone(),
                    cardiac_phase,
                    until,
                    &mut rng,
                ),
                respiratory: Cycles::new(
                    60.0 / rr,
                    rpp,
                    m.breath_variability,
                    m.breath_variability,
                    Wave::new(&m.respiratory_harmonics, &m.respiratory_phases_deg),
                    respiratory_phase,
                    until,
                    &mut rng,
                ),
            },
        };
        Ok(SurfaceMotion {
            source,
            gain,
            beat_wave,
            mean_rr: 60.0 / hr,
            events: Vec::new(),
        })
    }

    /// An ectopic beat of `pp` um starting at `start`, lasting 0.6 of a mean beat.
    pub fn add_beat(&mut self, start: f64, pp: f64) {
        self.events.push(Event::Beat {
            start,
            duration: 0.6 * self.mean_rr,
            pp,
        });
    }

    /// A surge of signed `amplitude` um over `duration` s.
    pub fn add_bump(&mut self, start: f64, duration: f64, amplitude: f64) {
        self.events.push(Event::Bump {
            start,
            duration,
            amplitude,
        });
    }

    /// Surface displacement (x, y, z) at time `t`, um.
    pub fn displacement(&self, t: f64) -> [f64; 3] {
        let mut d = match &self.source {
            Source::Model {
                cardiac,
                respiratory,
            } => {
                let (c, r) = (cardiac.eval(t), respiratory.eval(t));
                let g = &self.gain;
                [g[0] * c + g[1] * r, g[2] * c + g[3] * r, c + r]
            }
            Source::Trace(trace) => {
                let p = trace.eval(t);
                if trace.lateral {
                    p
                } else {
                    [self.gain[0] * p[2], self.gain[2] * p[2], p[2]]
                }
            }
        };
        let mut extra = 0.0;
        for e in &self.events {
            extra += match *e {
                Event::Beat {
                    start,
                    duration,
                    pp,
                } if t >= start && t < start + duration => {
                    pp * self.beat_wave.eval((t - start) / duration)
                }
                Event::Bump {
                    start,
                    duration,
                    amplitude,
                } if t >= start && t < start + duration => {
                    amplitude * (PI * (t - start) / duration).sin().powi(2)
                }
                _ => 0.0,
            };
        }
        d[2] += extra;
        d[0] += self.gain[0] * extra;
        d[1] += self.gain[2] * extra;
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wave_starts_at_zero_with_unit_swing() {
        let w = Wave::new(&[1.0, 0.45, 0.2], &[0.0, 40.0, 80.0]);
        assert!(w.eval(0.0).abs() < 1e-12 && w.eval(1.0).abs() < 1e-9);
        let xs: Vec<f64> = (0..1000).map(|i| w.eval(i as f64 / 1000.0)).collect();
        let swing = xs.iter().copied().fold(f64::MIN, f64::max)
            - xs.iter().copied().fold(f64::MAX, f64::min);
        assert!((swing - 1.0).abs() < 1e-3, "{swing}");
    }

    #[test]
    fn cycles_are_continuous_and_keep_their_rate() {
        let mut rng = Rng64::new(1, Stream::Motion);
        let c = Cycles::new(
            0.8,
            100.0,
            0.03,
            0.08,
            Wave::new(&[1.0, 0.4], &[0.0, 30.0]),
            0.3,
            30.0,
            &mut rng,
        );
        let dt = 1e-4;
        let mut worst: f64 = 0.0;
        let mut t = 0.0;
        while t < 30.0 {
            worst = worst.max((c.eval(t + dt) - c.eval(t)).abs());
            t += dt;
        }
        assert!(worst < 0.2, "{worst} um per 0.1 ms");
        let beats = c
            .starts
            .iter()
            .filter(|&&s| (0.0..30.0).contains(&s))
            .count();
        assert!((35..=40).contains(&beats), "{beats}");
    }

    #[test]
    fn trace_interpolates_and_holds_its_ends() {
        let t = Trace::parse("t_s,z_um\n0,0\n1,10\n2,-10\n").unwrap();
        assert_eq!(t.eval(0.5)[2], 5.0);
        assert_eq!(t.eval(1.5)[2], 0.0);
        assert_eq!(t.eval(9.0)[2], -10.0);
        assert!(Trace::parse("t_s,z_um\n0,0\n0,1\n").is_err());
    }

    #[test]
    fn bump_adds_a_smooth_surge() {
        let m = Motion {
            heart_rate_bpm: crate::scenario::Draw::Value(60.0),
            cardiac_pp_um: crate::scenario::Draw::Value(0.0),
            cardiac_harmonics: vec![1.0],
            cardiac_phases_deg: vec![0.0],
            rr_variability: 0.0,
            cardiac_amplitude_variability: 0.0,
            respiratory_rate_bpm: crate::scenario::Draw::Value(15.0),
            respiratory_pp_um: crate::scenario::Draw::Value(0.0),
            respiratory_harmonics: vec![1.0],
            respiratory_phases_deg: vec![0.0],
            breath_variability: 0.0,
            lateral_gain: crate::scenario::Draw::Value(0.0),
            trace: None,
        };
        let mut s = SurfaceMotion::new(&m, &mut Draws::new(1), 1, 10.0, Path::new(".")).unwrap();
        s.add_bump(2.0, 1.0, 400.0);
        assert_eq!(s.displacement(1.9)[2], 0.0);
        assert!((s.displacement(2.5)[2] - 400.0).abs() < 1e-9);
    }
}
