use std::ops::Mul;

use bevy::{math::Rot2, prelude::*};
use serde::{Deserialize, Serialize};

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
    pub const ZERO: Self = Self { cos: 1.0, sin: 0.0 };
    pub const IDENTITY: Self = Self::ZERO;

    #[inline]
    pub fn from_angle(radians: f32) -> Self {
        let (sin, cos) = radians.sin_cos();
        Self { cos, sin }
    }

    #[inline]
    pub fn from_radians(radians: f32) -> Self {
        Self::from_angle(radians)
    }

    #[inline]
    pub fn from_degrees(degrees: f32) -> Self {
        Self::from_angle(degrees.to_radians())
    }

    #[inline]
    pub fn as_angle(self) -> f32 {
        self.sin.atan2(self.cos)
    }

    #[inline]
    pub fn as_radians(self) -> f32 {
        self.as_angle()
    }

    #[inline]
    pub fn as_degrees(self) -> f32 {
        self.as_angle().to_degrees()
    }

    #[inline]
    pub fn cos(self) -> f32 {
        self.cos
    }

    #[inline]
    pub fn sin(self) -> f32 {
        self.sin
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            cos: self.cos * rhs.cos - self.sin * rhs.sin,
            sin: self.sin * rhs.cos + self.cos * rhs.sin,
        }
    }

    #[inline]
    pub fn inv(self) -> Self {
        Self {
            cos: self.cos,
            sin: -self.sin,
        }
    }

    #[inline]
    pub fn rotate_vec(self, vec: Vec2) -> Vec2 {
        Vec2::new(
            vec.x * self.cos - vec.y * self.sin,
            vec.x * self.sin + vec.y * self.cos,
        )
    }

    #[inline]
    pub fn rotate(self, vec: Vec2) -> Vec2 {
        self.rotate_vec(vec)
    }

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
    #[inline]
    fn from(rot: Rot) -> Self {
        let rot = rot.normalize();
        if rot.cos >= 0.0 {
            let t = 1.0 + rot.cos;
            let d = (t * 2.0).sqrt().recip();
            Quat::from_xyzw(0.0, 0.0, rot.sin * d, t * d)
        } else {
            let t = 1.0 - rot.cos;
            let d = (t * 2.0).sqrt().recip();
            Quat::from_xyzw(0.0, 0.0, t * d, rot.sin * d)
        }
    }
}

impl From<Rot> for Rot2 {
    #[inline]
    fn from(rot: Rot) -> Self {
        Rot2::radians(rot.as_angle())
    }
}

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevRot(pub Rot);
