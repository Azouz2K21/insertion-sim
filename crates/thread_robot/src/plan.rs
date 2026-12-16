//! Target selection: targets clear of the mapped vessels, visited nearest first.

use hal::thread::SurfaceMap;

/// A target in the tissue frame (um) with its measured vessel clearance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanTarget {
    pub id: i32,
    pub xy: [f64; 2],
    pub depth: f64,
    pub clearance: f64,
}

/// Distance from a point to the nearest mapped vessel wall, um.
pub fn clearance(map: &SurfaceMap, p: [f64; 2]) -> f64 {
    let s = map.um_per_px;
    let mut best = f64::INFINITY;
    for v in &map.vessels {
        let pts: Vec<[f64; 2]> = v
            .u_px
            .iter()
            .zip(&v.v_px)
            .map(|(u, w)| [map.origin_um[0] + u * s, map.origin_um[1] + w * s])
            .collect();
        let mut d = f64::INFINITY;
        for seg in pts.windows(2) {
            let (a, b) = (seg[0], seg[1]);
            let ab = [b[0] - a[0], b[1] - a[1]];
            let ap = [p[0] - a[0], p[1] - a[1]];
            let len2 = ab[0] * ab[0] + ab[1] * ab[1];
            let t = if len2 > 0.0 {
                ((ap[0] * ab[0] + ap[1] * ab[1]) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            d = d.min(((ap[0] - t * ab[0]).powi(2) + (ap[1] - t * ab[1]).powi(2)).sqrt());
        }
        best = best.min(d - v.radius_px * s);
    }
    best
}

/// Every target of the map in the tissue frame with its clearance.
pub fn targets(map: &SurfaceMap) -> Vec<PlanTarget> {
    map.targets
        .iter()
        .map(|t| {
            let xy = [
                map.origin_um[0] + t.u_px * map.um_per_px,
                map.origin_um[1] + t.v_px * map.um_per_px,
            ];
            PlanTarget {
                id: t.id,
                xy,
                depth: t.depth_um,
                clearance: clearance(map, xy),
            }
        })
        .collect()
}

/// Up to `count` targets with at least `min_clearance`, not in `exclude`, nearest first from `from`.
pub fn plan(
    map: &SurfaceMap,
    from: [f64; 2],
    count: usize,
    min_clearance: f64,
    exclude: &[i32],
) -> Vec<PlanTarget> {
    let mut pool: Vec<PlanTarget> = targets(map)
        .into_iter()
        .filter(|t| t.clearance >= min_clearance && !exclude.contains(&t.id))
        .collect();
    let mut out = Vec::new();
    let mut at = from;
    while out.len() < count && !pool.is_empty() {
        let d = |t: &PlanTarget| (t.xy[0] - at[0]).powi(2) + (t.xy[1] - at[1]).powi(2);
        let k = (0..pool.len())
            .min_by(|&a, &b| {
                d(&pool[a])
                    .total_cmp(&d(&pool[b]))
                    .then(pool[a].id.cmp(&pool[b].id))
            })
            .expect("pool is not empty");
        let t = pool.remove(k);
        at = t.xy;
        out.push(t);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use hal::thread::{Target, Vessel};

    fn map() -> SurfaceMap {
        SurfaceMap {
            um_per_px: 2.0,
            origin_um: [-100.0, -100.0],
            targets: vec![
                Target {
                    id: 0,
                    u_px: 0.0,
                    v_px: 0.0,
                    depth_um: 500.0,
                },
                Target {
                    id: 1,
                    u_px: 100.0,
                    v_px: 0.0,
                    depth_um: 500.0,
                },
                Target {
                    id: 2,
                    u_px: 50.0,
                    v_px: 50.0,
                    depth_um: 500.0,
                },
            ],
            vessels: vec![Vessel {
                u_px: vec![100.0, 100.0],
                v_px: vec![-50.0, 20.0],
                radius_px: 5.0,
            }],
            threads: 2,
        }
    }

    #[test]
    fn skips_targets_near_vessels_and_goes_nearest_first() {
        let m = map();
        let all = targets(&m);
        assert_eq!(all[1].xy, [100.0, -100.0]);
        assert!(all[1].clearance < 0.0);
        assert!((all[0].clearance - 190.0).abs() < 1e-9);
        let p = plan(&m, [0.0, 0.0], 3, 60.0, &[]);
        assert_eq!(p.iter().map(|t| t.id).collect::<Vec<_>>(), vec![2, 0]);
        assert_eq!(plan(&m, [0.0, 0.0], 3, 60.0, &[2]).len(), 1);
    }
}
