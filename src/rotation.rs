use std::ops::Mul;

use bevy::{math::Rot2, prelude::*};
use serde::{Deserialize, Serialize};

/// 2D orientation stored as unit-circle `(cos θ, sin θ)` (a 2D rotor / unit complex number).
///
/// Storing `cos` and `sin` directly avoids repeated trigonometric calls during narrowphase
/// collision checks and coordinate frame transforms, and never suffers from `2π` angle wrapping.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}

impl Default for Rot {
    fn default() -> Self {
        Self::ZERO
    }
}

impl Rot {
    /// Zero rotation (`θ = 0`, `cos = 1`, `sin = 0`).
    pub const ZERO: Self = Self { cos: 1.0, sin: 0.0 };

    /// Multiplicative identity (`θ = 0`).
    pub const IDENTITY: Self = Self::ZERO;

    /// Construct a rotation from counter-clockwise angle in radians.
    #[inline]
    pub fn from_angle(radians: f32) -> Self {
        let (sin, cos) = radians.sin_cos();
        Self { cos, sin }
    }

    /// Alias for [`Rot::from_angle`].
    #[inline]
    pub fn from_radians(radians: f32) -> Self {
        Self::from_angle(radians)
    }

    /// Construct a rotation from counter-clockwise angle in degrees.
    #[inline]
    pub fn from_degrees(degrees: f32) -> Self {
        Self::from_angle(degrees.to_radians())
    }

    /// Convert back to signed angle in radians `(-π, π]`.
    #[inline]
    pub fn as_angle(self) -> f32 {
        self.sin.atan2(self.cos)
    }

    /// Alias for [`Rot::as_angle`].
    #[inline]
    pub fn as_radians(self) -> f32 {
        self.as_angle()
    }

    /// Convert to degrees `(-180, 180]`.
    #[inline]
    pub fn as_degrees(self) -> f32 {
        self.as_angle().to_degrees()
    }

    /// Return `cos θ`.
    #[inline]
    pub fn cos(self) -> f32 {
        self.cos
    }

    /// Return `sin θ`.
    #[inline]
    pub fn sin(self) -> f32 {
        self.sin
    }

    /// Compose two rotations (`θ_self + θ_rhs`).
    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            cos: self.cos * rhs.cos - self.sin * rhs.sin,
            sin: self.sin * rhs.cos + self.cos * rhs.sin,
        }
    }

    /// Inverse rotation (`-θ`).
    #[inline]
    pub fn inv(self) -> Self {
        Self {
            cos: self.cos,
            sin: -self.sin,
        }
    }

    /// Rotate a 2D vector counter-clockwise by `θ`.
    #[inline]
    pub fn rotate_vec(self, vec: Vec2) -> Vec2 {
        Vec2::new(
            vec.x * self.cos - vec.y * self.sin,
            vec.x * self.sin + vec.y * self.cos,
        )
    }

    /// Alias for [`Rot::rotate_vec`].
    #[inline]
    pub fn rotate(self, vec: Vec2) -> Vec2 {
        self.rotate_vec(vec)
    }

    /// Renormalize onto the unit circle to prevent floating-point drift across substeps.
    #[inline]
    pub fn normalize(self) -> Self {
        let len_sq = self.cos * self.cos + self.sin * self.sin;
        if len_sq > 1e-12 {
            let inv_len = len_sq.sqrt().recip();
            Self {
                cos: self.cos * inv_len,
                sin: self.sin * inv_len,
            }
        } else {
            Self::ZERO
        }
    }
}

impl Mul<Rot> for Rot {
    type Output = Rot;

    #[inline]
    fn mul(self, rhs: Rot) -> Self::Output {
        Self::mul(self, rhs)
    }
}

impl From<Rot> for Quat {
    /// Algebraic half-angle conversion from `(cos θ, sin θ)` to a Z-axis unit quaternion
    /// without calling `atan2` or `sin_cos`.
    #[inline]
    fn from(rot: Rot) -> Self {
        let rot = rot.normalize();
        if rot.cos >= 0.0 {
            let t = 1.0 + rot.cos;
            let d = (t * 2.0).sqrt().recip();
            let z = rot.sin * d;
            let w = t * d;
            Quat::from_xyzw(0.0, 0.0, z, w)
        } else {
            let t = 1.0 - rot.cos;
            let d = (t * 2.0).sqrt().recip();
            let z = t * d;
            let w = rot.sin * d;
            Quat::from_xyzw(0.0, 0.0, z, w)
        }
    }
}

impl From<Rot> for Rot2 {
    #[inline]
    fn from(rot: Rot) -> Self {
        Rot2::radians(rot.as_angle())
    }
}

/// Orientation at the start of the current XPBD substep, used to derive [`crate::AngVel`].
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevRot(pub Rot);
