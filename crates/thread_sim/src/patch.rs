//! The tissue patch surface: planned targets on a jittered grid and surface vessels, in the tissue frame (um).

use crate::draws::Draws;
use crate::rng::{Rng64, Stream};
use crate::scenario::Patch as PatchSpec;
use proto::thread::v1::{SurfaceMap, Target, Vessel};

/// A vessel: centreline points (x, y) and radius, um.
#[derive(Clone, Debug, PartialEq)]
pub struct Vessel2 {
    pub points: Vec<[f64; 2]>,
    pub radius: f64,
}

impl Vessel2 {
    /// Distance from a point to the vessel wall, um (negative inside the vessel).
    pub fn clearance(&self, p: [f64; 2]) -> f64 {
        let mut best = f64::INFINITY;
        for w in self.points.windows(2) {
            let (a, b) = (w[0], w[1]);
            let ab = [b[0] - a[0], b[1] - a[1]];
            let ap = [p[0] - a[0], p[1] - a[1]];
            let len2 = ab[0] * ab[0] + ab[1] * ab[1];
            let t = if len2 > 0.0 {
                ((ap[0] * ab[0] + ap[1] * ab[1]) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = [ap[0] - t * ab[0], ap[1] - t * ab[1]];
            best = best.min((d[0] * d[0] + d[1] * d[1]).sqrt());
        }
        best - self.radius
    }
}

/// Planned target: id, position (um, tissue frame) and depth (um).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Site {
    pub id: i32,
    pub xy: [f64; 2],
    pub depth: f64,
}

/// The true surface of one run.
pub struct Patch {
    pub sites: Vec<Site>,
    pub vessels: Vec<Vessel2>,
    pub size: [f64; 2],
}

impl Patch {
    /// Draw the targets and vessels of one run.
    pub fn new(spec: &PatchSpec, draws: &mut Draws, seed: u64) -> Patch {
        let mut rng = Rng64::new(seed, Stream::Patch);
        let [gx, gy] = spec.grid;
        let mut sites = Vec::new();
        for j in 0..gy {
            for i in 0..gx {
                let x = (i as f64 - (gx - 1) as f64 / 2.0) * spec.pitch_um
                    + rng.uniform(-spec.jitter_um, spec.jitter_um);
                let y = (j as f64 - (gy - 1) as f64 / 2.0) * spec.pitch_um
                    + rng.uniform(-spec.jitter_um, spec.jitter_um);
                let depth = match spec.depth_um {
                    crate::scenario::Draw::Value(v) => v,
                    crate::scenario::Draw::Range([lo, hi]) => rng.uniform(lo, hi),
                };
                sites.push(Site {
                    id: (j * gx + i) as i32,
                    xy: [x, y],
                    depth,
                });
            }
        }
        let [w, h] = spec.size_um;
        let mut vessels = Vec::new();
        for n in 0..spec.vessels {
            let edge = |r: &mut Rng64, side: u32| -> [f64; 2] {
                let a = r.uniform(-0.5, 0.5);
                match side % 4 {
                    0 => [-w / 2.0, a * h],
                    1 => [w / 2.0, a * h],
                    2 => [a * w, -h / 2.0],
                    _ => [a * w, h / 2.0],
                }
            };
            let first = (rng.uniform(0.0, 4.0) as u32).min(3);
            let a = edge(&mut rng, first);
            let b = edge(&mut rng, first ^ 1);
            let c = [
                rng.uniform(-w / 3.0, w / 3.0),
                rng.uniform(-h / 3.0, h / 3.0),
            ];
            let points = (0..=40)
                .map(|k| {
                    let t = k as f64 / 40.0;
                    let m = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t];
                    [
                        m[0] * a[0] + m[1] * c[0] + m[2] * b[0],
                        m[0] * a[1] + m[1] * c[1] + m[2] * b[1],
                    ]
                })
                .collect();
            let radius = draws.take(&format!("vessel_{n}_radius_um"), spec.vessel_radius_um);
            vessels.push(Vessel2 { points, radius });
        }
        Patch {
            sites,
            vessels,
            size: spec.size_um,
        }
    }

    /// Clearance of a point to the nearest vessel wall, um.
    pub fn clearance(&self, p: [f64; 2]) -> f64 {
        self.vessels
            .iter()
            .map(|v| v.clearance(p))
            .fold(f64::INFINITY, f64::min)
    }

    /// The target nearest a point.
    pub fn nearest(&self, p: [f64; 2]) -> i32 {
        self.sites
            .iter()
            .min_by(|a, b| {
                let d = |s: &Site| (s.xy[0] - p[0]).powi(2) + (s.xy[1] - p[1]).powi(2);
                d(a).total_cmp(&d(b))
            })
            .map_or(-1, |s| s.id)
    }

    /// The map as the camera reports it: pixels from `origin` at `um_per_px`, with the camera-to-stage offset
    /// error `calibration` and vessel tracing noise.
    pub fn camera_map(
        &self,
        um_per_px: f64,
        origin: [f64; 2],
        calibration: [f64; 2],
        noise_px: f64,
        threads: u32,
        rng: &mut Rng64,
    ) -> SurfaceMap {
        let px = |p: [f64; 2], k: usize| (p[k] + calibration[k] - origin[k]) / um_per_px;
        SurfaceMap {
            um_per_px,
            origin_um: origin.to_vec(),
            targets: self
                .sites
                .iter()
                .map(|s| Target {
                    id: s.id,
                    u_px: px(s.xy, 0),
                    v_px: px(s.xy, 1),
                    depth_um: s.depth,
                })
                .collect(),
            vessels: self
                .vessels
                .iter()
                .map(|v| Vessel {
                    u_px: v
                        .points
                        .iter()
                        .map(|p| px(*p, 0) + noise_px * rng.gaussian())
                        .collect(),
                    v_px: v
                        .points
                        .iter()
                        .map(|p| px(*p, 1) + noise_px * rng.gaussian())
                        .collect(),
                    radius_px: (v.radius / um_per_px + noise_px * rng.gaussian()).max(0.5),
                })
                .collect(),
            threads,
        }
    }

    /// The true targets and vessels for the run log (positions in um in the pixel fields).
    pub fn truth(&self) -> (Vec<Target>, Vec<Vessel>) {
        let targets = self
            .sites
            .iter()
            .map(|s| Target {
                id: s.id,
                u_px: s.xy[0],
                v_px: s.xy[1],
                depth_um: s.depth,
            })
            .collect();
        let vessels = self
            .vessels
            .iter()
            .map(|v| Vessel {
                u_px: v.points.iter().map(|p| p[0]).collect(),
                v_px: v.points.iter().map(|p| p[1]).collect(),
                radius_px: v.radius,
            })
            .collect();
        (targets, vessels)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clearance_of_a_straight_vessel() {
        let v = Vessel2 {
            points: vec![[0.0, -100.0], [0.0, 100.0]],
            radius: 10.0,
        };
        assert_eq!(v.clearance([30.0, 0.0]), 20.0);
        assert_eq!(v.clearance([5.0, 50.0]), -5.0);
        assert!((v.clearance([0.0, 130.0]) - 20.0).abs() < 1e-12);
    }
}
