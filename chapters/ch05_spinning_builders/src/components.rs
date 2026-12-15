use bevy::prelude::*;

use crate::{
    DEFAULT_SUBSTEPS, DELTA_TIME,
    rotation::{PrevRot, Rot},
};

pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct Pos(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PrevPos(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct Vel(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PreSolveVel(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct AngVel(pub f32);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PreSolveAngVel(pub f32);

#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct Mass(pub f32);

impl Mass {
    pub const STATIC: Self = Self(0.0);

    #[inline]
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}

impl Default for Mass {
    fn default() -> Self {
        Self(1.0)
    }
}

#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct MomentOfInertia(pub f32);

impl MomentOfInertia {
    pub const LOCKED: Self = Self(0.0);

    #[inline]
    pub fn for_circle(mass: f32, radius: f32) -> Self {
        if mass > 0.0 && mass.is_finite() && radius > 0.0 {
            Self(0.5 * mass * radius * radius)
        } else {
            Self::LOCKED
        }
    }

    #[inline]
    pub fn for_box(mass: f32, size: Vec2) -> Self {
        if mass > 0.0 && mass.is_finite() && size.x > 0.0 && size.y > 0.0 {
            Self((1.0 / 12.0) * mass * size.length_squared())
        } else {
            Self::LOCKED
        }
    }

    #[inline]
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}

impl Default for MomentOfInertia {
    fn default() -> Self {
        Self(1.0)
    }
}

#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct Restitution(pub f32);

impl Restitution {
    pub const ZERO: Self = Self(0.0);
    pub const PERFECT: Self = Self(1.0);

    #[inline]
    pub fn combine(a: Self, b: Self) -> f32 {
        0.5 * (a.0 + b.0)
    }
}

impl Default for Restitution {
    fn default() -> Self {
        Self(0.3)
    }
}

#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct CircleCollider {
    pub radius: f32,
}

impl CircleCollider {
    #[inline]
    pub const fn new(radius: f32) -> Self {
        Self { radius }
    }
}

impl Default for CircleCollider {
    fn default() -> Self {
        Self { radius: 0.5 }
    }
}

#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct BoxCollider {
    pub size: Vec2,
}

impl BoxCollider {
    #[inline]
    pub const fn new(width: f32, height: f32) -> Self {
        Self {
            size: Vec2::new(width, height),
        }
    }

    #[inline]
    pub const fn from_size(size: Vec2) -> Self {
        Self { size }
    }

    #[inline]
    pub fn half_extents(self) -> Vec2 {
        self.size * 0.5
    }
}

impl Default for BoxCollider {
    fn default() -> Self {
        Self { size: Vec2::ONE }
    }
}

#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub enum Collider {
    Circle { radius: f32 },
    Box { size: Vec2 },
}

impl Collider {
    #[inline]
    pub const fn circle(radius: f32) -> Self {
        Self::Circle { radius }
    }

    #[inline]
    pub const fn rectangle(width: f32, height: f32) -> Self {
        Self::Box {
            size: Vec2::new(width, height),
        }
    }

    #[inline]
    pub fn resolve(
        col: Option<&Collider>,
        circle: Option<&CircleCollider>,
        rbox: Option<&BoxCollider>,
    ) -> Option<Collider> {
        if let Some(c) = col {
            Some(*c)
        } else if let Some(c) = circle {
            Some(Collider::Circle { radius: c.radius })
        } else {
            rbox.map(|b| Collider::Box { size: b.size })
        }
    }
}

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: Vec2,
    pub max: Vec2,
}

impl Aabb {
    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        self.max.x >= other.min.x
            && self.max.y >= other.min.y
            && self.min.x <= other.max.x
            && self.min.y <= other.max.y
    }
}

#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[require(
    Transform,
    Visibility,
    Pos,
    PrevPos,
    Rot,
    PrevRot,
    Vel,
    PreSolveVel,
    AngVel,
    PreSolveAngVel,
    Mass,
    MomentOfInertia,
    Restitution,
    Aabb
)]
pub struct DynamicBody;

#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Aabb)]
pub struct StaticBody;

#[derive(Resource, Debug, Clone, Copy, PartialEq)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubstepCount(pub u32);

impl Default for SubstepCount {
    fn default() -> Self {
        Self(DEFAULT_SUBSTEPS)
    }
}

impl SubstepCount {
    #[inline]
    pub fn count(self) -> u32 {
        self.0.max(1)
    }

    #[inline]
    pub fn sub_dt(self, dt: f32) -> f32 {
        dt / (self.count() as f32)
    }
}

#[derive(Resource, Debug, Clone, Copy, PartialEq)]
pub struct SubstepDt(pub f32);

impl Default for SubstepDt {
    fn default() -> Self {
        Self(DEFAULT_SUB_DT)
    }
}
