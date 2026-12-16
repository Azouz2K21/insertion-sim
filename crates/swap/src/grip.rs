//! Grip watch: how far a held object slips on the finger pads, and how much of the pads' friction the hold uses.

use nalgebra::{Isometry3, Point3};

/// Corners of a pad's face in the tool frame (across the fingers, along the tool axis), m.
const PAD_CORNERS: [[f64; 2]; 4] = [
    [-0.017, 0.07],
    [0.017, 0.07],
    [-0.017, 0.124],
    [0.017, 0.124],
];

/// Slip of a held object on the pads, m: the largest move, in the pads' plane, of the object's points that sat at a pad
/// corner when the grip closed. `grasped` and `now` are the object's pose in the tool frame; tool x is the closing axis.
pub fn slip(grasped: &Isometry3<f64>, now: &Isometry3<f64>) -> f64 {
    let moved = now * grasped.inverse();
    PAD_CORNERS
        .iter()
        .map(|&[y, z]| {
            let p = Point3::new(0.0, y, z);
            let d = moved * p - p;
            d.y.hypot(d.z)
        })
        .fold(0.0, f64::max)
}

/// One arm's grip on what it holds.
#[derive(Clone, Copy, Debug, Default)]
pub struct Watch {
    /// Object pose in the tool frame when the grip closed.
    pub grasped: Option<Isometry3<f64>>,
    /// Slip now, m.
    pub slip_m: f64,
    /// Friction capacity over friction used now (infinite when the pads carry nothing).
    pub margin: f64,
}

impl Watch {
    pub fn start(&mut self, object_in_tool: Isometry3<f64>) {
        *self = Watch {
            grasped: Some(object_in_tool),
            slip_m: 0.0,
            margin: f64::INFINITY,
        };
    }

    pub fn stop(&mut self) {
        *self = Watch::default();
    }

    /// Update with the object's pose in the tool frame and the pads' friction use and capacity (N).
    pub fn update(&mut self, object_in_tool: &Isometry3<f64>, used_n: f64, capacity_n: f64) {
        if let Some(g) = &self.grasped {
            self.slip_m = slip(g, object_in_tool);
            self.margin = if used_n > 1e-6 {
                capacity_n / used_n
            } else {
                f64::INFINITY
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion, Vector3};

    #[test]
    fn slip_counts_moves_in_the_pad_plane_and_turns_about_the_pad_normal() {
        let g = Isometry3::translation(0.0, 0.0, 0.1);
        assert_eq!(slip(&g, &g), 0.0);
        // Along the closing axis the fingers follow: no slip.
        let across = Translation3::new(0.003, 0.0, 0.0) * g;
        assert!(slip(&g, &across) < 1e-12);
        let down = Translation3::new(0.0, 0.002, 0.0) * g;
        assert!((slip(&g, &down) - 0.002).abs() < 1e-12);
        // A small turn about the pad normal moves the far corner by about angle times its distance.
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.01);
        let turned = Isometry3::from_parts(Translation3::identity(), turn) * g;
        let far = 0.017f64.hypot(0.124);
        assert!(
            (slip(&g, &turned) - 0.01 * far).abs() < 1e-4,
            "{}",
            slip(&g, &turned)
        );
    }

    #[test]
    fn margin_is_capacity_over_use() {
        let mut w = Watch::default();
        w.update(&Isometry3::identity(), 1.0, 2.0);
        assert!(w.grasped.is_none() && w.margin == 0.0);
        w.start(Isometry3::identity());
        w.update(&Isometry3::identity(), 10.0, 48.0);
        assert!((w.margin - 4.8).abs() < 1e-12);
        w.update(&Isometry3::identity(), 0.0, 48.0);
        assert!(w.margin.is_infinite());
    }
}
