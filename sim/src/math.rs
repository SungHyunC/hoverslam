//! Small fixed-size linear algebra: 3-vectors and Hamilton quaternions.
//!
//! The simulator needs only a handful of operations, so it carries its own
//! `Copy` types instead of a general linear-algebra dependency. Everything is
//! plain `f64` arithmetic in a fixed order, which keeps runs bit-reproducible.

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Euclidean norm of (x, y): `sqrt(x² + y²)`, instead of `f64::hypot`.
///
/// Why: IEEE 754 requires `sqrt`, `+` and `*` to be correctly rounded, so this result is the
/// same bits on every host. `hypot` is a libm function with no such requirement, and its last
/// bit changed between glibc 2.39 and 2.43, which made the same flight differ between the
/// development host and CI (docs/sil.md, Determinism). fsw has the same helper
/// (`fsw/include/hoverslam/linalg.hpp`).
///
/// What is given up: `hypot` scales its arguments, so it neither overflows when x² does
/// (|x| above about 1e154) nor loses precision when x² underflows (|x| below about 1e-154).
/// Every use here is a physical distance, speed or force of a vehicle on a pad: at most about
/// 1e6, at least zero, and a value near 1e-154 is zero for any purpose here, so the sum of
/// squares neither overflows nor matters when it underflows.
pub fn hypot2(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}

/// Euclidean norm of (x, y, z): `sqrt(x² + y² + z²)`; see [`hypot2`].
pub fn hypot3(x: f64, y: f64, z: f64) -> f64 {
    (x * x + y * y + z * z).sqrt()
}

/// A 3-vector of `f64`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    /// x component.
    pub x: f64,
    /// y component.
    pub y: f64,
    /// z component.
    pub z: f64,
}

impl Vec3 {
    /// The zero vector.
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    /// Unit vector along +x.
    pub const X: Self = Self::new(1.0, 0.0, 0.0);
    /// Unit vector along +y.
    pub const Y: Self = Self::new(0.0, 1.0, 0.0);
    /// Unit vector along +z.
    pub const Z: Self = Self::new(0.0, 0.0, 1.0);

    /// Builds a vector from components.
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Builds a vector from an array.
    pub const fn from_array(a: [f64; 3]) -> Self {
        Self::new(a[0], a[1], a[2])
    }

    /// Returns the components as an array.
    pub const fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    /// Dot product.
    pub fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Cross product `self × o`.
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    /// Euclidean norm.
    pub fn norm(self) -> f64 {
        hypot3(self.x, self.y, self.z)
    }

    /// Component-wise product.
    pub fn hadamard(self, o: Self) -> Self {
        Self::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }

    /// Horizontal (x, y) norm.
    pub fn horizontal_norm(self) -> f64 {
        hypot2(self.x, self.y)
    }

    /// True if every component is finite.
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl SubAssign for Vec3 {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;
    fn mul(self, v: Vec3) -> Vec3 {
        v * self
    }
}

impl Div<f64> for Vec3 {
    type Output = Self;
    fn div(self, s: f64) -> Self {
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

/// Hamilton quaternion, scalar first: `q = w + x i + y j + z k`.
///
/// Attitude quaternions rotate body-frame vectors into the world frame:
/// `v_world = q ⊗ v_body ⊗ q*` (docs/icd.md, section 1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quat {
    /// Scalar part.
    pub w: f64,
    /// i component.
    pub x: f64,
    /// j component.
    pub y: f64,
    /// k component.
    pub z: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Quat {
    /// The identity rotation.
    pub const IDENTITY: Self = Self::new(1.0, 0.0, 0.0, 0.0);

    /// Builds a quaternion from components.
    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { w, x, y, z }
    }

    /// Rotation by `angle` (rad) about the unit vector `axis`.
    pub fn from_axis_angle(axis: Vec3, angle: f64) -> Self {
        let n = axis.norm();
        if n == 0.0 {
            return Self::IDENTITY;
        }
        let a = axis / n;
        let (s, c) = (0.5 * angle).sin_cos();
        Self::new(c, a.x * s, a.y * s, a.z * s)
    }

    /// Rotation vector `phi` (axis times angle) to quaternion (exponential map).
    pub fn from_rotation_vector(phi: Vec3) -> Self {
        let angle = phi.norm();
        if angle < 1e-12 {
            // Second-order series; exact to rounding at this size.
            let h = phi * 0.5;
            return Self::new(1.0 - 0.5 * h.dot(h), h.x, h.y, h.z).normalized();
        }
        Self::from_axis_angle(phi, angle)
    }

    /// Returns the components as `[w, x, y, z]`.
    pub const fn to_array(self) -> [f64; 4] {
        [self.w, self.x, self.y, self.z]
    }

    /// Vector part.
    pub const fn vec(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    /// Conjugate (inverse for unit quaternions).
    pub fn conj(self) -> Self {
        Self::new(self.w, -self.x, -self.y, -self.z)
    }

    /// Euclidean norm.
    pub fn norm(self) -> f64 {
        (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    /// Unit quaternion with the same direction; the identity if the norm is 0.
    pub fn normalized(self) -> Self {
        let n = self.norm();
        if n == 0.0 || !n.is_finite() {
            return Self::IDENTITY;
        }
        Self::new(self.w / n, self.x / n, self.y / n, self.z / n)
    }

    /// Hamilton product `self ⊗ o` (also available as `self * o`).
    pub fn compose(self, o: Self) -> Self {
        Self::new(
            self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        )
    }

    /// Rotates a body vector into the world frame (`q ⊗ v ⊗ q*`).
    pub fn rotate(self, v: Vec3) -> Vec3 {
        // v' = v + 2 u × (u × v + w v), u = vector part; valid for unit q.
        let u = self.vec();
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }

    /// Rotates a world vector into the body frame (`q* ⊗ v ⊗ q`).
    pub fn rotate_inv(self, v: Vec3) -> Vec3 {
        self.conj().rotate(v)
    }

    /// Time derivative for body angular rate `omega` (body axes):
    /// `q̇ = ½ q ⊗ (0, ω)`.
    pub fn derivative(self, omega: Vec3) -> Self {
        let p = self.compose(Self::new(0.0, omega.x, omega.y, omega.z));
        Self::new(0.5 * p.w, 0.5 * p.x, 0.5 * p.y, 0.5 * p.z)
    }

    /// `self + o * s`, component-wise (used by the integrator).
    pub fn add_scaled(self, o: Self, s: f64) -> Self {
        Self::new(
            self.w + o.w * s,
            self.x + o.x * s,
            self.y + o.y * s,
            self.z + o.z * s,
        )
    }

    /// Angle between body +z and world +z (tilt from vertical), in rad.
    pub fn tilt(self) -> f64 {
        // Third component of R e_z = 1 - 2 (x^2 + y^2).
        let c = 1.0 - 2.0 * (self.x * self.x + self.y * self.y);
        c.clamp(-1.0, 1.0).acos()
    }

    /// Rotation angle of `self` relative to `o`, in rad (0 for equal attitudes).
    pub fn angle_to(self, o: Self) -> f64 {
        let d = self.conj().compose(o);
        2.0 * d.vec().norm().atan2(d.w.abs())
    }

    /// True if every component is finite.
    pub fn is_finite(self) -> bool {
        self.w.is_finite() && self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

impl Mul for Quat {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        self.compose(o)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        (a - b).norm() < tol
    }

    #[test]
    fn cross_is_right_handed() {
        assert_eq!(Vec3::X.cross(Vec3::Y), Vec3::Z);
        assert_eq!(Vec3::Y.cross(Vec3::Z), Vec3::X);
    }

    #[test]
    fn rotation_about_z_maps_x_to_y() {
        let q = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        assert!(close(q.rotate(Vec3::X), Vec3::Y, 1e-15));
        assert!(close(q.rotate_inv(Vec3::Y), Vec3::X, 1e-15));
    }

    #[test]
    fn rotate_matches_sandwich_product() {
        let q = Quat::new(0.9, 0.1, -0.3, 0.2).normalized();
        let v = Vec3::new(0.3, -1.2, 2.5);
        let p = q.compose(Quat::new(0.0, v.x, v.y, v.z)).compose(q.conj());
        assert!(close(q.rotate(v), p.vec(), 1e-14));
    }

    #[test]
    fn tilt_of_rotation_about_x() {
        let q = Quat::from_axis_angle(Vec3::X, 0.3);
        assert!((q.tilt() - 0.3).abs() < 1e-12);
    }

    #[test]
    fn rotation_vector_round_trip() {
        let phi = Vec3::new(0.1, 0.2, -0.3);
        let q = Quat::from_rotation_vector(phi);
        assert!((q.angle_to(Quat::IDENTITY) - phi.norm()).abs() < 1e-12);
        assert!((Quat::from_rotation_vector(Vec3::ZERO).norm() - 1.0).abs() < 1e-15);
    }
}
