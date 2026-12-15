//! Small rigid-body helpers: rotation matrices are row-major `[f64; 9]`, quaternions `w, x, y, z`.

/// A position and orientation in the robot base frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub position: [f64; 3],
    pub rotation: [f64; 9],
}

impl Pose {
    /// Column `i` of the rotation: axis `i` of the frame in base coordinates.
    pub fn axis(&self, i: usize) -> [f64; 3] {
        [self.rotation[i], self.rotation[3 + i], self.rotation[6 + i]]
    }

    /// Orientation as a unit quaternion with w >= 0.
    pub fn quat_wxyz(&self) -> [f64; 4] {
        mat_to_quat(&self.rotation)
    }
}

/// Rotation from roll, pitch, yaw (rad) about fixed x, y, z: R = Rz(yaw) Ry(pitch) Rx(roll).
pub fn rpy_to_mat(roll: f64, pitch: f64, yaw: f64) -> [f64; 9] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        cy * cp,
        cy * sp * sr - sy * cr,
        cy * sp * cr + sy * sr,
        sy * cp,
        sy * sp * sr + cy * cr,
        sy * sp * cr - cy * sr,
        -sp,
        cp * sr,
        cp * cr,
    ]
}

/// Product of two rotation matrices.
pub fn mat_mul(a: &[f64; 9], b: &[f64; 9]) -> [f64; 9] {
    std::array::from_fn(|k| (0..3).map(|j| a[3 * (k / 3) + j] * b[3 * j + k % 3]).sum())
}

/// Unit quaternion of a rotation matrix (Shepperd's method), with w >= 0.
pub fn mat_to_quat(m: &[f64; 9]) -> [f64; 4] {
    let trace = m[0] + m[4] + m[8];
    let q = if trace > 0.0 {
        let s = 2.0 * (trace + 1.0).sqrt();
        [
            0.25 * s,
            (m[7] - m[5]) / s,
            (m[2] - m[6]) / s,
            (m[3] - m[1]) / s,
        ]
    } else if m[0] > m[4] && m[0] > m[8] {
        let s = 2.0 * (1.0 + m[0] - m[4] - m[8]).sqrt();
        [
            (m[7] - m[5]) / s,
            0.25 * s,
            (m[1] + m[3]) / s,
            (m[2] + m[6]) / s,
        ]
    } else if m[4] > m[8] {
        let s = 2.0 * (1.0 + m[4] - m[0] - m[8]).sqrt();
        [
            (m[2] - m[6]) / s,
            (m[1] + m[3]) / s,
            0.25 * s,
            (m[5] + m[7]) / s,
        ]
    } else {
        let s = 2.0 * (1.0 + m[8] - m[0] - m[4]).sqrt();
        [
            (m[3] - m[1]) / s,
            (m[2] + m[6]) / s,
            (m[5] + m[7]) / s,
            0.25 * s,
        ]
    };
    let sign = if q[0] < 0.0 { -1.0 } else { 1.0 };
    q.map(|c| sign * c)
}

/// Dot product.
pub fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// a - b.
pub fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// a + s * b.
pub fn add_scaled(a: [f64; 3], s: f64, b: [f64; 3]) -> [f64; 3] {
    [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]]
}

/// Euclidean length.
pub fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn close(a: &[f64], b: &[f64]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn rpy_of_the_nominal_socket() {
        let r = rpy_to_mat(-FRAC_PI_2, 0.0, FRAC_PI_2);
        assert!(close(&r, &[0.0, 0.0, -1.0, 1.0, 0.0, 0.0, 0.0, -1.0, 0.0]));
        assert!(close(&mat_to_quat(&r), &[0.5, -0.5, -0.5, 0.5]));
    }

    #[test]
    fn quaternion_round_trip_on_every_branch() {
        for (r, p, y) in [
            (0.1, 0.2, 0.3),
            (3.0, 0.1, 0.0),
            (0.0, 3.0, 0.1),
            (0.1, 0.0, 3.0),
        ] {
            let m = rpy_to_mat(r, p, y);
            let [w, x, yq, z] = mat_to_quat(&m);
            let back = [
                1.0 - 2.0 * (yq * yq + z * z),
                2.0 * (x * yq - w * z),
                2.0 * (x * z + w * yq),
                2.0 * (x * yq + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (yq * z - w * x),
                2.0 * (x * z - w * yq),
                2.0 * (yq * z + w * x),
                1.0 - 2.0 * (x * x + yq * yq),
            ];
            assert!(close(&m, &back), "{r} {p} {y}");
        }
    }

    #[test]
    fn product_composes_rotations() {
        let a = rpy_to_mat(0.0, 0.0, 0.3);
        let b = rpy_to_mat(0.0, 0.0, 0.4);
        assert!(close(&mat_mul(&a, &b), &rpy_to_mat(0.0, 0.0, 0.7)));
    }

    #[test]
    fn vector_helpers() {
        assert_eq!(dot([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]), 32.0);
        assert_eq!(sub([1.0, 2.0, 3.0], [1.0, 1.0, 1.0]), [0.0, 1.0, 2.0]);
        assert_eq!(
            add_scaled([1.0, 0.0, 0.0], 2.0, [0.0, 1.0, 0.0]),
            [1.0, 2.0, 0.0]
        );
        assert_eq!(norm([3.0, 4.0, 0.0]), 5.0);
    }
}
