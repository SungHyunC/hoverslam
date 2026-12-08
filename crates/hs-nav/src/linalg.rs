//! Small fixed-size dense linear algebra with the arithmetic of docs/nav.md
//! section 8.1.
//!
//! Every sum over an index starts at 0.0 and adds its terms in ascending
//! index order, one at a time, without compensation or reordering. Nothing
//! here calls `mul_add`, and Rust never contracts `a * b + c` into a fused
//! multiply-add, so every product and every addition is rounded on its own.
//! Matrices are row-major arrays (`m[row][column]`) on the stack; nothing
//! allocates.

// Index loops mirror the subscripts of docs/nav.md.
#![allow(clippy::needless_range_loop)]

/// A 3-vector.
pub type Vec3 = [f64; 3];
/// An `R` × `C` matrix, row-major.
pub type Mat<const R: usize, const C: usize> = [[f64; C]; R];
/// A 3 × 3 matrix.
pub type Mat3 = Mat<3, 3>;

/// `Σ_k a_k b_k`, from 0.0 in ascending `k`.
pub fn dot<const K: usize>(a: &[f64; K], b: &[f64; K]) -> f64 {
    let mut s = 0.0;
    for k in 0..K {
        s += a[k] * b[k];
    }
    s
}

/// `‖a‖ = √(Σ_k a_k a_k)`, the sum as in [`dot`].
pub fn norm3(a: &Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// `a × b`, each component evaluated as written in docs/nav.md section 1.
pub fn cross(a: &Vec3, b: &Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `[a]×`, so that `[a]× b = a × b`.
pub fn skew(a: &Vec3) -> Mat3 {
    [[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]]
}

/// The identity.
pub fn identity<const N: usize>() -> Mat<N, N> {
    let mut m = [[0.0; N]; N];
    for i in 0..N {
        m[i][i] = 1.0;
    }
    m
}

/// `Mᵀ` (a copy; exact).
pub fn transpose<const R: usize, const C: usize>(m: &Mat<R, C>) -> Mat<C, R> {
    let mut t = [[0.0; R]; C];
    for i in 0..R {
        for j in 0..C {
            t[j][i] = m[i][j];
        }
    }
    t
}

/// `X Y`: `(XY)_ij = Σ_k X_ik Y_kj`, each sum from 0.0 in ascending `k`.
///
/// The loops run `i`, `k`, `j`, so every output element still receives its
/// terms one at a time in ascending `k`; only independent elements are
/// interleaved.
pub fn mul<const R: usize, const K: usize, const C: usize>(
    x: &Mat<R, K>,
    y: &Mat<K, C>,
) -> Mat<R, C> {
    let mut out = [[0.0; C]; R];
    for i in 0..R {
        let row = &mut out[i];
        for k in 0..K {
            let xik = x[i][k];
            let yk = &y[k];
            for j in 0..C {
                row[j] += xik * yk[j];
            }
        }
    }
    out
}

/// `X Yᵀ`: `Σ_k X_ik Y_jk` in ascending `k`. A product with a transpose
/// reads the other matrix's elements; the order of the sum is that of
/// [`mul`] (docs/nav.md section 8.1).
pub fn mul_t<const R: usize, const K: usize, const C: usize>(
    x: &Mat<R, K>,
    y: &Mat<C, K>,
) -> Mat<R, C> {
    mul(x, &transpose(y))
}

/// `M v`: `Σ_k M_ik v_k` per row, as in [`dot`].
pub fn matvec<const R: usize, const C: usize>(m: &Mat<R, C>, v: &[f64; C]) -> [f64; R] {
    let mut out = [0.0; R];
    for i in 0..R {
        out[i] = dot(&m[i], v);
    }
    out
}

/// `sym(M)`: a **new** matrix with `0.5 · (M_ij + M_ji)`, every element read
/// from `M` (docs/nav.md section 8.1).
pub fn sym<const N: usize>(m: &Mat<N, N>) -> Mat<N, N> {
    let mut out = [[0.0; N]; N];
    for i in 0..N {
        for j in 0..N {
            out[i][j] = 0.5 * (m[i][j] + m[j][i]);
        }
    }
    out
}

/// Cholesky factor `L` with `S = L Lᵀ` (docs/nav.md section 8.2), or `None`
/// if a pivot is not positive (NaN included).
// `!(d > 0.0)` is the specification's test: it must also fail for NaN.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn cholesky<const M: usize>(s: &Mat<M, M>) -> Option<Mat<M, M>> {
    let mut l = [[0.0; M]; M];
    for j in 0..M {
        let mut d = s[j][j];
        for k in 0..j {
            d -= l[j][k] * l[j][k];
        }
        if !(d > 0.0) {
            return None;
        }
        l[j][j] = d.sqrt();
        for i in j + 1..M {
            let mut t = s[i][j];
            for k in 0..j {
                t -= l[i][k] * l[j][k];
            }
            l[i][j] = t / l[j][j];
        }
    }
    Some(l)
}

/// Solves `L w = b` by forward substitution (docs/nav.md section 8.2).
pub fn forward<const M: usize>(l: &Mat<M, M>, b: &[f64; M]) -> [f64; M] {
    let mut w = [0.0; M];
    for i in 0..M {
        let mut t = b[i];
        for k in 0..i {
            t -= l[i][k] * w[k];
        }
        w[i] = t / l[i][i];
    }
    w
}

/// Solves `Lᵀ x = w` by backward substitution (docs/nav.md section 8.2).
pub fn backward<const M: usize>(l: &Mat<M, M>, w: &[f64; M]) -> [f64; M] {
    let mut x = [0.0; M];
    for i in (0..M).rev() {
        let mut t = w[i];
        for k in i + 1..M {
            t -= l[k][i] * x[k];
        }
        x[i] = t / l[i][i];
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sums_start_at_zero_and_run_in_ascending_order() {
        // Left to right, (1 + 1e17) - 1e17 = 0 (the 1 is below half an ulp
        // of 1e17); right to left, 1 + (1e17 - 1e17) = 1. The order is
        // observable, and every sum here must be the ascending one.
        let a = [1.0, 1e17, -1e17];
        let ones = [1.0; 3];
        assert_eq!(1.0 + (a[1] + a[2]), 1.0);
        assert_eq!(dot(&a, &ones), 0.0);
        // mul(), mul_t() and matvec() accumulate each element in the same order.
        let x = [a];
        let y = [[1.0], [1.0], [1.0]];
        assert_eq!(mul(&x, &y)[0][0], 0.0);
        assert_eq!(mul_t(&x, &[ones])[0][0], 0.0);
        assert_eq!(matvec(&x, &ones)[0], 0.0);
        // A sum from 0.0 never yields -0.0 (0.0 + -0.0 = 0.0).
        assert!(dot(&[-0.0], &[1.0]).is_sign_positive());
    }

    #[test]
    fn products_match_the_textbook_definition() {
        let x = [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]];
        let y = [[7.0, 8.0], [9.0, 10.0], [11.0, 12.0]];
        assert_eq!(mul(&x, &y), [[58.0, 64.0], [139.0, 154.0]]);
        assert_eq!(mul_t(&x, &transpose(&y)), mul(&x, &y));
        let a = [1.0, -2.0, 0.5];
        let b = [0.25, 3.0, -4.0];
        assert_eq!(matvec(&skew(&a), &b), cross(&a, &b));
        assert_eq!(norm3(&[3.0, 4.0, 12.0]), 13.0);
    }

    #[test]
    fn sym_reads_every_element_from_the_input() {
        let m = [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]];
        // In place, (0, 1) would be updated to 3 first and (1, 0) would then
        // read 3 instead of 2: 0.5 (4 + 3) = 3.5 instead of 3.
        let s = sym(&m);
        assert_eq!(s, [[1.0, 3.0, 5.0], [3.0, 5.0, 7.0], [5.0, 7.0, 9.0]]);
    }

    #[test]
    fn cholesky_and_solves() {
        let s = [[4.0, 2.0, 0.4], [2.0, 5.0, 1.0], [0.4, 1.0, 3.0]];
        let l = cholesky(&s).expect("positive definite");
        let llt = mul_t(&l, &l);
        for i in 0..3 {
            for j in 0..3 {
                assert!((llt[i][j] - s[i][j]).abs() < 1e-15, "{i} {j}");
            }
        }
        let b = [1.0, -2.0, 3.0];
        let w = forward(&l, &b);
        let lw = matvec(&l, &w);
        for i in 0..3 {
            assert!((lw[i] - b[i]).abs() < 1e-15);
        }
        let x = backward(&l, &w);
        let sx = matvec(&s, &x);
        for i in 0..3 {
            assert!((sx[i] - b[i]).abs() < 1e-14);
        }
        assert!(cholesky(&[[0.0]]).is_none());
        assert!(cholesky(&[[-1.0]]).is_none());
        assert!(cholesky(&[[f64::NAN]]).is_none());
        assert!(cholesky(&[[1.0, 2.0], [2.0, 1.0]]).is_none());
    }
}
