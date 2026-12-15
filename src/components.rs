use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::rotation::{PrevRot, Rot};

/// World-space 2D center-of-mass position (in meters).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Pos(pub Vec2);

impl From<Vec2> for Pos {
    fn from(v: Vec2) -> Self {
        Self(v)
    }
}

/// Position at the start of the current XPBD substep, used to derive [`Vel`] and tangential slip.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevPos(pub Vec2);

impl From<Vec2> for PrevPos {
    fn from(v: Vec2) -> Self {
        Self(v)
    }
}

/// Linear 2D velocity (in `m/s`).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Vel(pub Vec2);

impl From<Vec2> for Vel {
    fn from(v: Vec2) -> Self {
        Self(v)
    }
}

/// Predicted linear velocity captured immediately before `solve_positions`, used by restitution.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PreSolveVel(pub Vec2);

/// Angular velocity in `rad/s` (positive = counter-clockwise).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct AngVel(pub f32);

impl From<f32> for AngVel {
    fn from(v: f32) -> Self {
        Self(v)
    }
}

/// Predicted angular velocity captured immediately before `solve_positions`.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PreSolveAngVel(pub f32);

/// Mass in kilograms (`kg`). Non-positive or non-finite values represent infinite mass (`w = 0`).
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Mass(pub f32);

impl Mass {
    /// Infinite effective mass (`inv() == 0.0`) for immovable bodies.
    pub const STATIC: Self = Self(0.0);

    /// Inverse mass `w = 1 / m`, returning `0.0` when static/infinite.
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

impl From<f32> for Mass {
    fn from(m: f32) -> Self {
        Self(m)
    }
}

/// Rotational moment of inertia `I` in `kg·m²`.
///
/// - Solid disk of radius `r`: `I = ½ m r²`
/// - Solid rectangle of size `(w, h)`: `I = (1/12) m (w² + h²)`
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct MomentOfInertia(pub f32);

impl MomentOfInertia {
    /// Locked rotation (`I⁻¹ = 0.0`).
    pub const LOCKED: Self = Self(0.0);

    /// Moment of inertia of a uniform solid disk: `I = ½ m r²`.
    #[inline]
    pub fn for_circle(mass: f32, radius: f32) -> Self {
        if mass > 0.0 && mass.is_finite() && radius > 0.0 {
            Self(0.5 * mass * radius * radius)
        } else {
            Self::LOCKED
        }
    }

    /// Moment of inertia of a uniform solid rectangle: `I = (1/12) m (w² + h²)`.
    #[inline]
    pub fn for_box(mass: f32, size: Vec2) -> Self {
        if mass > 0.0 && mass.is_finite() && size.x > 0.0 && size.y > 0.0 {
            Self((1.0 / 12.0) * mass * size.length_squared())
        } else {
            Self::LOCKED
        }
    }

    /// Inverse moment of inertia `I⁻¹`, returning `0.0` when rotation is locked or static.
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

impl From<f32> for MomentOfInertia {
    fn from(i: f32) -> Self {
        Self(i)
    }
}

/// Coefficient of restitution `e ∈ [0, 1]` (`0.0` = perfectly inelastic, `1.0` = perfectly elastic).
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

impl From<f32> for Restitution {
    fn from(e: f32) -> Self {
        Self(e)
    }
}

/// Static (`μ_s`) and dynamic/kinetic (`μ_d`) Coulomb friction coefficients.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Friction {
    pub static_coeff: f32,
    pub dynamic_coeff: f32,
}

impl Friction {
    /// Frictionless surface (`μ_s = 0`, `μ_d = 0`).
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

    /// Set equal static and dynamic friction coefficients (`μ_s = μ_d = mu`).
    #[inline]
    pub const fn coefficient(mu: f32) -> Self {
        Self {
            static_coeff: mu,
            dynamic_coeff: mu,
        }
    }

    /// Combine two surfaces' friction coefficients by arithmetic averaging.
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

/// Circular collider of given `radius` (in meters).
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

impl From<f32> for CircleCollider {
    fn from(radius: f32) -> Self {
        Self { radius }
    }
}

/// Rectangular box collider of full width `size.x` and full height `size.y` (in meters).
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

impl From<Vec2> for BoxCollider {
    fn from(size: Vec2) -> Self {
        Self { size }
    }
}

/// Unified collider enum supporting both circles and oriented boxes.
///
/// Entities may attach [`CircleCollider`], [`BoxCollider`], or [`Collider`] interchangeably.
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

/// World-space Axis-Aligned Bounding Box used by the broadphase collision pair collector.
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

/// Marker component for dynamic rigid bodies, using Bevy 0.20 Required Components to
/// automatically populate all XPBD kinematic, dynamic, and broadphase components.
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

/// Marker component for immovable static bodies (`w = 0`, `I⁻¹ = 0`).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(
    Transform,
    Visibility,
    Pos,
    Rot,
    Restitution,
    Friction,
    Compliance,
    Aabb
)]
pub struct StaticBody;

/// Optional body-kind enum alias (`Dynamic` vs `Static`).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
pub enum RigidBody {
    #[default]
    Dynamic,
    Static,
}

/// XPBD constraint compliance `α` (inverse stiffness `1 / k`, in `m/N`).
///
/// - `α = 0.0`: infinitely rigid hard constraint
/// - `α > 0.0`: physically calibrated soft spring (`α̃ = α / Δt_sub²`) independent of substep count
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Compliance(pub f32);

impl Compliance {
    pub const RIGID: Self = Self(0.0);

    /// Convert Hookean spring stiffness `k` (in `N/m`) to compliance `α = 1 / k`.
    #[inline]
    pub fn from_stiffness(stiffness: f32) -> Self {
        if stiffness > 0.0 && stiffness.is_finite() {
            Self(1.0 / stiffness)
        } else {
            Self(0.0)
        }
    }
}

/// Two-body distance / spring joint constraint solved with XPBD compliance (`α̃ = α / Δt_sub²`).
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Compliance)]
pub struct DistanceJoint {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    /// Relative velocity damping coefficient along the joint axis (`0.0` = undamped).
    pub damping: f32,
    /// Accumulated XPBD Lagrange multiplier for the current substep.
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

/// Global gravitational acceleration resource (defaults to Earth gravity `(0.0, -9.81) m/s²`).
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

/// Number of XPBD substeps executed per fixed timestep tick (defaults to `12`).
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct SubstepCount(pub u32);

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

impl Default for SubstepCount {
    fn default() -> Self {
        Self(crate::DEFAULT_SUBSTEPS)
    }
}

/// Current substep duration `Δt_sub = Δt / N` updated automatically before `PhysicsSubstepSchedule`.
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct SubstepDt(pub f32);

impl Default for SubstepDt {
    fn default() -> Self {
        Self(crate::DELTA_TIME / (crate::DEFAULT_SUBSTEPS as f32))
    }
}

/// Controls whether the `FixedUpdate` physics solver is paused.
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

/// When `true` while [`PhysicsPaused`] is active, advances the physics world by exactly one fixed step.
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

impl PhysicsStepOnce {
    #[inline]
    pub fn request(&mut self) {
        self.0 = true;
    }
}
