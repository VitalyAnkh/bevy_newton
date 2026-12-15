use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{
    DEFAULT_SUBSTEPS, DELTA_TIME,
    rotation::{PrevRot, Rot},
};

pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Pos(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevPos(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Vel(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PreSolveVel(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct AngVel(pub f32);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PreSolveAngVel(pub f32);

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Friction {
    pub static_coeff: f32,
    pub dynamic_coeff: f32,
}

impl Friction {
    pub const ZERO: Self = Self {
        static_coeff: 0.0,
        dynamic_coeff: 0.0,
    };

    #[inline]
    pub const fn new(static_coeff: f32, dynamic_coeff: f32) -> Self {
        Self {
            static_coeff,
            dynamic_coeff,
        }
    }

    #[inline]
    pub const fn coefficient(mu: f32) -> Self {
        Self {
            static_coeff: mu,
            dynamic_coeff: mu,
        }
    }

    #[inline]
    pub fn combine(a: Self, b: Self) -> Self {
        Self {
            static_coeff: (0.5 * (a.static_coeff + b.static_coeff)).max(0.0),
            dynamic_coeff: (0.5 * (a.dynamic_coeff + b.dynamic_coeff)).max(0.0),
        }
    }
}

impl Default for Friction {
    fn default() -> Self {
        Self {
            static_coeff: 0.5,
            dynamic_coeff: 0.4,
        }
    }
}

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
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

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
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
    Friction,
    Compliance,
    Aabb
)]
pub struct DynamicBody;

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Compliance, Aabb)]
pub struct StaticBody;

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Compliance(pub f32);

impl Compliance {
    pub const RIGID: Self = Self(0.0);

    #[inline]
    pub fn from_stiffness(stiffness: f32) -> Self {
        if stiffness > 0.0 && stiffness.is_finite() {
            Self(1.0 / stiffness)
        } else {
            Self(0.0)
        }
    }
}

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Compliance)]
pub struct DistanceJoint {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
}

impl DistanceJoint {
    #[inline]
    pub fn new(entity_a: Entity, entity_b: Entity, rest_length: f32) -> Self {
        Self {
            entity_a,
            entity_b,
            local_anchor_a: Vec2::ZERO,
            local_anchor_b: Vec2::ZERO,
            rest_length: rest_length.max(0.0),
            damping: 0.0,
            lambda: 0.0,
        }
    }

    #[inline]
    pub fn with_anchors(mut self, anchor_a: Vec2, anchor_b: Vec2) -> Self {
        self.local_anchor_a = anchor_a;
        self.local_anchor_b = anchor_b;
        self
    }

    #[inline]
    pub fn with_damping(mut self, damping: f32) -> Self {
        self.damping = damping.max(0.0);
        self
    }
}

#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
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

#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct SubstepDt(pub f32);

impl Default for SubstepDt {
    fn default() -> Self {
        Self(DEFAULT_SUB_DT)
    }
}

#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsPaused(pub bool);

impl PhysicsPaused {
    #[inline]
    pub fn is_paused(self) -> bool {
        self.0
    }

    #[inline]
    pub fn pause(&mut self) {
        self.0 = true;
    }

    #[inline]
    pub fn resume(&mut self) {
        self.0 = false;
    }

    #[inline]
    pub fn toggle(&mut self) {
        self.0 = !self.0;
    }
}

#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

impl PhysicsStepOnce {
    #[inline]
    pub fn request(&mut self) {
        self.0 = true;
    }
}
