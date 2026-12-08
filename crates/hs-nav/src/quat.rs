//! Quaternions of docs/nav.md sections 1 and 3.2: scalar first `(w, x, y,
//! z)`, Hamilton product, rotating body vectors into the world frame. Every
//! expression is evaluated as written there, left to right.

use crate::linalg::{norm3, Mat3, Vec3};

/// A quaternion `(w, x, y, z)`.
pub type Quat = [f64; 4];

/// Below this angle [rad] the exponential map uses its first-order form.
pub const EXP_SMALL_ANGLE_RAD: f64 = 1e-6;

/// The Hamilton product `a ⊗ b`, each line evaluated left to right.
pub fn mul(a: &Quat, b: &Quat) -> Quat {
    let [aw, ax, ay, az] = *a;
    let [bw, bx, by, bz] = *b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

/// `q / ‖q‖` with `n = √(((w·w + x·x) + y·y) + z·z)`: four divisions, not a
/// multiplication by `1 / n`.
pub fn normalize(q: &Quat) -> Quat {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

/// The exponential map of a rotation vector `φ` (docs/nav.md section 3.2).
pub fn exp(phi: &Vec3) -> Quat {
    let t = norm3(phi);
    if t < EXP_SMALL_ANGLE_RAD {
        return normalize(&[1.0, 0.5 * phi[0], 0.5 * phi[1], 0.5 * phi[2]]);
    }
    let s = (0.5 * t).sin() / t;
    [(0.5 * t).cos(), s * phi[0], s * phi[1], s * phi[2]]
}

/// `R(q)`, body to world, each element as written in docs/nav.md section 1.
pub fn rot(q: &Quat) -> Mat3 {
    let [w, x, y, z] = *q;
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::linalg::{matvec, mul as matmul, transpose};

    #[test]
    fn exp_branches_agree_with_the_closed_form() {
        for t in [0.5e-6, 0.999_999e-6, 1e-6, 2e-6, 0.3] {
            let phi = [t * 0.6, -t * 0.8, 0.0];
            let q = exp(&phi);
            let exact = [
                (0.5 * t).cos(),
                (0.5 * t).sin() * 0.6,
                -(0.5 * t).sin() * 0.8,
                0.0,
            ];
            for (a, b) in q.iter().zip(exact) {
                assert!((a - b).abs() <= 1e-15, "{t}: {q:?} vs {exact:?}");
            }
        }
    }

    #[test]
    fn rotation_matrix_is_orthonormal_and_composes() {
        let a = normalize(&[0.9, 0.1, -0.2, 0.3]);
        let b = exp(&[0.2, -0.1, 0.4]);
        let ra = rot(&a);
        let rrt = matmul(&ra, &transpose(&ra));
        for (i, row) in rrt.iter().enumerate() {
            for (j, v) in row.iter().enumerate() {
                let e = if i == j { 1.0 } else { 0.0 };
                assert!((v - e).abs() < 1e-15);
            }
        }
        let rab = rot(&mul(&a, &b));
        let prod = matmul(&ra, &rot(&b));
        for i in 0..3 {
            for j in 0..3 {
                assert!((rab[i][j] - prod[i][j]).abs() < 1e-15);
            }
        }
        // A quarter turn about z takes body x to world y.
        let qz = exp(&[0.0, 0.0, std::f64::consts::FRAC_PI_2]);
        let v = matvec(&rot(&qz), &[1.0, 0.0, 0.0]);
        assert!(v[0].abs() < 1e-15 && (v[1] - 1.0).abs() < 1e-15 && v[2] == 0.0);
    }
}
