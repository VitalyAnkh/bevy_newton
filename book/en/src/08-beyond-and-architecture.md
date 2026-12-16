# XPBD Compliance & Engine Architecture Evolution

<!-- toc -->

With our three-ramp friction lab running at the end of Chapter 7, our hand-typed engine already handles rigid collisions, tall stacks, oriented SAT clipping, 2D rotors, single-step snapshots, and Coulomb friction. Yet one big mystery has been hanging since Chapter 0: **we call our engine XPBD—Extended Position-Based Dynamics—yet every collision constraint we coded across Chapters 1 through 7 pushed penetration straight to zero. Where is the "X" in our code?**

The "X" lives in one physical quantity: **Compliance ($\alpha$)**. Adding timestep-scaled compliance $\tilde{\alpha} = \alpha / \Delta t_{\text{sub}}^2$ to the denominator of our position solver lets the exact same constraint code simulate both inextensible iron chains ($\alpha = 0$) and physically calibrated Hookean springs ($\alpha = 1/k$, measured in meters per Newton)—curing classic Position-Based Dynamics (PBD) of springs that mysteriously stiffen whenever frame rate or substep count changes.

### Chapter Build Roadmap & Directory Layout

Putting core XPBD physics first and snapshot/gizmo plumbing second, we will complete our `my_xpbd` engine and zoom out to production engine architecture in four steps:
1. **Step 1 — Deriving $\tilde{\alpha}$, Hand-Coding `Compliance` + `DistanceJoint` & Per-Substep `lambda` Reset**: Derive the unified XPBD update equation from Hooke's law (side-by-side with our Chapter 1/5 hard projection), add `Compliance` and `DistanceJoint` to `src/components.rs`, and reset `joint.lambda = 0.0` every substep in `src/integrator.rs`.
2. **Step 2 — Joint Position Solve, Iterating Damping (`v1` -> `v2`) & Paying Off Chapter 6's Snapshot Clue**: Hand-code `solve_distance_joints` in `src/solver.rs`, watch naive damping `v1` drag our pendulum and blow up our bridge via the **slender-plank `4×` rotational overshoot**, refactor into rotational axial damping `v2`, check frame-rate invariance by hand, and wire `JointSnapshot` `usize` index remapping + gold joint `Gizmos`.
3. **Step 3 — Building the Chain Pendulum & 7-Plank Suspension Bridge (`examples/part8_joints_compliance.rs`)**: Run a rigid three-link pendulum ($\alpha = 0$) beside a $450\,\text{N/m}$ compliant bridge flexing under falling cargo spheres!
4. **Step 4 — Scaling to 10,000 Bodies & Navigating the Physics Engine Ecosystem**: Explore Spatial Hash / Dynamic BVH broadphases, Island Sleeping & SIMD, Swept CCD, `(Hz, ζ)` harmonic-oscillator tuning, Featherstone multibodies, and a practical 7-engine selection guide.

By the end of this chapter, your complete `my_xpbd/` workspace tree will look like this:

```text
my_xpbd/
├── Cargo.toml                        # (unchanged from Chapters 6–7)
├── src/
│   ├── lib.rs                        # [MODIFIED] Register joint/compliance reflection & chain solver
│   ├── components.rs                 # [MODIFIED] Add Compliance & DistanceJoint components
│   ├── rotation.rs                   # (unchanged from Chapters 6–7)
│   ├── collision.rs                  # (unchanged from Chapters 6–7)
│   ├── integrator.rs                 # [MODIFIED] Reset joint.lambda = 0.0 every substep
│   ├── friction.rs                   # (unchanged from Chapter 7)
│   ├── solver.rs                     # [MODIFIED] Soft contacts, solve_distance_joints & axial damping
│   ├── builders.rs                   # [MODIFIED] Add .compliance(alpha) builder methods
│   └── debug.rs                      # [MODIFIED] JointSnapshot usize remapping & gold joint Gizmos
└── examples/
    ├── ball.rs .. part7_friction.rs
    └── part8_joints_compliance.rs    # [NEW] 3-link rigid pendulum & 7-plank Hookean bridge demo
```

![XPBD compliant suspension bridge, rigid chain pendulum, and broadphase architecture](images/ch08-avian-evolution.png)

---

## Step 1: Putting the "X" in Code — Deriving $\tilde{\alpha}$ & Hand-Coding `Compliance` + `DistanceJoint`

### 1. Why Classic PBD Could Never Author Frame-Rate-Invariant Springs

In [classic 2007 PBD](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf), turning a rigid distance constraint $C(\mathbf{p}_a, \mathbf{p}_b) = \|\mathbf{p}_b - \mathbf{p}_a\| - L_0 = 0$ into a soft spring meant multiplying each positional pullback by a dimensionless factor $s \in (0, 1]$ (say $s = 0.2$, removing $20\%$ of stretch per pass):
- At **1 substep per frame**, residual stretch stays at $(1 - 0.2)^1 = 80\%$—a soft elastic cord.
- Raise `SubstepCount` to `12` to stabilize a nearby box tower, and that multiplier compounds twelve times per frame: $(1 - 0.2)^{12} \approx 6.87\%$! Your soft rope bridge abruptly stiffens into a steel beam! Switching from 60 Hz to 120 Hz breaks every spring in the game all over again.

In 2016, [Macklin and Müller](https://mmacklin.com/xpbd.pdf) solved this starting from Hooke's elastic potential energy $U(\mathbf{x}) = \frac{1}{2} k C(\mathbf{x})^2$. Because storing infinite stiffness $k \to \infty$ for a rigid rod overflows IEEE-754 floats into `f32::INFINITY` and `NaN`, XPBD stores inverse stiffness—**compliance** $\alpha = \frac{1}{k}$ (in $\text{m/N}$): a rigid iron link is simply $\alpha = 0.0$, while a $k = 500\,\text{N/m}$ spring is $\alpha = 0.002\,\text{m/N}$.

Equating physical restoring force $\mathbf{F}_c = -\nabla U^T = -\frac{1}{\alpha} C(\mathbf{x}) \nabla C^T$ with implicit position-integration force $\mathbf{F}_c = \frac{\lambda}{h^2} \nabla C^T$ (over substep $h = \Delta t_{\text{sub}}$) gives $C(\mathbf{x}) + \tilde{\alpha} \lambda = 0$, where **timestep-scaled compliance** is:
$$\tilde{\alpha} = \frac{\alpha}{\Delta t_{\text{sub}}^2} \qquad (\text{units: }\text{kg}^{-1}\text{, identical to inverse mass } w\text{!})$$

Linearizing $C(\mathbf{x} + \Delta \mathbf{x}) + \tilde{\alpha}(\lambda + \Delta \lambda) = 0$ via $\nabla C \, \Delta \mathbf{x} = (w_a + w_b) \Delta \lambda$ yields the **core XPBD update equation**:
$$\Delta \lambda = \frac{-C(\mathbf{x}) - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}, \qquad \lambda \leftarrow \lambda + \Delta \lambda$$

Place that line directly below the hard constraint projection we have been writing from Chapter 1 through Chapter 7 and watch the whole book snap into focus:

<!-- @step ignore -->
```rust
// Chapters 1–7 hard PBD projection (infinitely stiff, α = 0):
let delta_lambda = -c / (w_a + w_b);

// Chapter 8 unified XPBD update (adds ONLY timestep-scaled compliance α̃ = α / h²!):
let delta_lambda = (-c - alpha_tilde * joint.lambda) / (w_a + w_b + alpha_tilde);
```

- At $\alpha = 0$, $\tilde{\alpha} = 0$, collapsing the second line verbatim back into our Chapters 1–7 hard projection $\Delta \lambda = \frac{-C}{w_a + w_b}$;
- At $\alpha > 0$, halving substep size ($h \to h/2$) automatically quadruples $\tilde{\alpha} = \alpha / h^2$, scaling down each substep's nudge so physical force $F = \lambda / h^2$ stays locked onto $-k C$ (you can even add that exact same `alpha_tilde` term to contact normal denominators in `solve_positions` to turn rigid floors into soft trampolines)!

![Naive PBD stiffness trap vs. XPBD compliance frame-rate invariance and DistanceJoint geometry](images/svg/ch08-pbd-vs-xpbd-invariance.svg)

### 2. Hand-Code `Compliance` & `DistanceJoint` in `src/components.rs`

Open `src/components.rs`, add `Compliance` to the `#[require(...)]` attributes on `DynamicBody` and `StaticBody`, and insert `Compliance` and our two-body `DistanceJoint` right below `StaticBody`:

**📄 File: `my_xpbd/src/components.rs` (update `pub struct DynamicBody` to require `Compliance`)**
<!-- @step file="src/components.rs" action="replace_item" item="struct DynamicBody" -->
```rust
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
```

**📄 File: `my_xpbd/src/components.rs` (update `pub struct StaticBody` to require `Compliance`)**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Compliance, Aabb)]
pub struct StaticBody;
```

**📄 File: `my_xpbd/src/components.rs` (insert `Compliance` and `DistanceJoint` immediately below `pub struct StaticBody`)**
<!-- @step file="src/components.rs" action="insert_after_item" item="struct StaticBody" -->
```rust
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
```

Thanks to [Bevy 0.20](https://bevyengine.org/)'s `#[require(Compliance)]`, spawning `DistanceJoint::new(a, b, 1.45)` alone defaults to `Compliance(0.0)` (an unyielding chain link); adding `Compliance::from_stiffness(450.0)` turns it into a calibrated $450\,\text{N/m}$ spring!

### 3. Reset `joint.lambda = 0.0` Every Substep in `src/integrator.rs`

Look at `pub lambda: f32` on `DistanceJoint`. Open `src/integrator.rs`, add `mut joints: Query<&mut DistanceJoint>`, and zero out each joint's per-substep `lambda` (unchanged body integration loops are collapsed—click `👁️` to expand the full file):

**📄 File: `my_xpbd/src/integrator.rs` (import `DistanceJoint` and reset `joint.lambda = 0.0` per substep)**
<!-- @step file="src/integrator.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;

use crate::{
    components::{
        AngVel, DistanceJoint, Gravity, Mass, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        StaticBody, SubstepDt,
        Vel,
    },
    rotation::{PrevRot, Rot},
};

# #[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    // ... (Body pose/velocity query tuple unchanged from Chapter 5; click 👁️ to expand) ...
#     mut bodies: Query<
#         (
#             &mut Pos,
#             &mut PrevPos,
#             &mut Vel,
#             Option<&mut PreSolveVel>,
#             Option<(&mut Rot, &mut PrevRot, &mut AngVel, Option<&mut PreSolveAngVel>)>,
#             &Mass,
#         ),
#         Without<StaticBody>,
#     >,
    mut joints: Query<&mut DistanceJoint>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }

    // ... (Gravity prediction & rotor integration unchanged; click 👁️ to expand) ...
#     for (mut pos, mut prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
#         if mass.inv() == 0.0 {
#             continue;
#         }
#
#         prev_pos.0 = pos.0;
#         vel.0 += gravity.0 * h;
#         pos.0 += vel.0 * h;
#         if let Some(mut pre_vel) = pre_solve_vel {
#             pre_vel.0 = vel.0;
#         }
#
#         if let Some((mut rot, mut prev_rot, ang_vel, pre_solve_ang)) = rot_bundle {
#             prev_rot.0 = *rot;
#             if ang_vel.0 != 0.0 {
#                 *rot = rot.mul(Rot::from_angle(ang_vel.0 * h)).normalize();
#             }
#             if let Some(mut pre_ang) = pre_solve_ang {
#                 pre_ang.0 = ang_vel.0;
#             }
#         }
#     }
}

# #[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
#     mut bodies: Query<
#         (
#             &Pos,
#             &PrevPos,
#             &mut Vel,
#             Option<&PreSolveVel>,
#             Option<(&Rot, &PrevRot, &mut AngVel, Option<&PreSolveAngVel>)>,
#             &Mass,
#         ),
#         Without<StaticBody>,
#     >,
    mut joints: Query<&mut DistanceJoint>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }
    // ... (Velocity derivation & sync_transforms unchanged; click 👁️ to expand) ...
#     let inv_h = 1.0 / h;
#
#     for (pos, prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
#         if mass.inv() == 0.0 {
#             continue;
#         }
#
#         if let Some(pre_v) = pre_solve_vel
#             && pos.0 == prev_pos.0 + pre_v.0 * h
#         {
#             vel.0 = pre_v.0;
#         } else {
#             vel.0 = (pos.0 - prev_pos.0) * inv_h;
#         }
#
#         if let Some((rot, prev_rot, mut ang_vel, pre_ang)) = rot_bundle {
#             if let Some(pre_w) = pre_ang
#                 && (pre_w.0 == 0.0 && *rot == prev_rot.0)
#             {
#                 ang_vel.0 = 0.0;
#             } else {
#                 let delta_rot = prev_rot.0.inv().mul(*rot);
#                 ang_vel.0 = delta_rot.as_angle() * inv_h;
#             }
#         }
#     }
# }
#
# pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
#     for (mut transform, pos, rot) in &mut query {
#         transform.translation.x = pos.0.x;
#         transform.translation.y = pos.0.y;
#         if let Some(r) = rot {
#             transform.rotation = Quat::from(*r);
#         }
#     }
# }
```

```admonish warning title="Never Forget to Reset joint.lambda = 0.0 Every Substep!"
In $\Delta \lambda = \frac{-C - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}$, $\lambda$ accumulates across multiple solver iterations **within the current substep**—never across separate timesteps! Forgetting to zero `joint.lambda` feeds stale $\lambda$ back through $-\tilde{\alpha}\lambda$ on future substeps, pumping violent self-excited oscillations into every spring.
```

---

## Step 2: Hand-Coding `solve_distance_joints`, Rotational Axial Damping & Snapshot Remapping

With `Compliance`, `DistanceJoint`, and per-substep `lambda` resets compiling cleanly, let's put the unified XPBD compliance formula to work inside `src/solver.rs`.

### 1. Hand-Code `solve_distance_joints` & Check Every Sign

Open `src/solver.rs`, import `Compliance` and `DistanceJoint` at the top, add `alpha_tilde` into `solve_positions` so contact manifolds also honor soft `Compliance` (unchanged narrowphase and friction lines are collapsed), and insert `solve_distance_joints` right below `solve_positions`:

**📄 File: `my_xpbd/src/solver.rs` (import `Compliance` and `DistanceJoint` in `use crate::{ ... };`)**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Compliance, DistanceJoint, Friction,
        Gravity, Mass, MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel,
        PreSolveVel, PrevPos, Restitution, StaticBody, SubstepCount, SubstepDt, Vel,
    },
    friction::{
        FrictionBodyPos, FrictionBodyVel, contact_velocity, cross_2d, generalized_inverse_mass,
        solve_dynamic_friction, solve_static_friction,
    },
    rotation::{PrevRot, Rot},
};
```

**📄 File: `my_xpbd/src/solver.rs` (update `pub fn solve_positions` to honor `Compliance` on contacts)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_positions(
    sub_dt: Res<SubstepDt>,
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        // ... (Body query adds Option<&Compliance>; click 👁️ to expand) ...
#         &mut Pos,
#         Option<&PrevPos>,
#         Option<&mut Rot>,
#         Option<&PrevRot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Friction>,
#         Option<&Compliance>,
#         Option<&StaticBody>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
#     )>,
) {
    contacts.0.clear();
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for &(entity_a, entity_b) in &pairs.0 {
        // ... (Narrowphase collision & inverse-mass checks unchanged; click 👁️ to expand) ...
#         if entity_a == entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
#             continue;
#         };
#         let Some(shape_a) = Collider::resolve(a.9, a.10, a.11) else {
#             continue;
#         };
#         let Some(shape_b) = Collider::resolve(b.9, b.10, b.11) else {
#             continue;
#         };
#
#         let rot_a_val = a.2.as_deref().copied().unwrap_or(Rot::ZERO);
#         let rot_b_val = b.2.as_deref().copied().unwrap_or(Rot::ZERO);
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.8, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.8, b.4, b.5, b.2.is_some());
#         if inv_mass_a + inv_mass_b <= 0.0 {
#             continue;
#         }
#
#         let Some(manifold) =
#             collide_shapes(a.0.0, rot_a_val, shape_a, b.0.0, rot_b_val, shape_b)
#         else {
#             continue;
#         };
#
        let normal = manifold.normal;
        let alpha = a.7.map_or(0.0, |c| c.0.max(0.0)) + b.7.map_or(0.0, |c| c.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;
        let combined_friction = Friction::combine(
#             a.6.copied().unwrap_or_default(),
#             b.6.copied().unwrap_or_default(),
#         );
#
#         let pt_count = manifold.points.len();
#         let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
#         for cp in &manifold.points {
#             let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
#             let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
#             local_anchors.push((
#                 rot_a_val.inv().rotate_vec(surface_ra),
#                 rot_b_val.inv().rotate_vec(surface_rb),
#                 cp.penetration,
#             ));
#         }
#
#         let mut f_body_a = FrictionBodyPos {
#             pos: a.0.0,
#             prev_pos: a.1.map_or(a.0.0, |p| p.0),
#             rot: rot_a_val,
#             prev_rot: a.3.map_or(rot_a_val, |r| r.0),
#             inv_mass: inv_mass_a,
#             inv_inertia: inv_inertia_a,
#         };
#         let mut f_body_b = FrictionBodyPos {
#             pos: b.0.0,
#             prev_pos: b.1.map_or(b.0.0, |p| p.0),
#             rot: rot_b_val,
#             prev_rot: b.3.map_or(rot_b_val, |r| r.0),
#             inv_mass: inv_mass_b,
#             inv_inertia: inv_inertia_b,
#         };
#
#         let mut point_normal_lambdas = vec![0.0f32; pt_count];
#         let mut point_tangent_lambdas = vec![0.0f32; pt_count];
#         let mut total_normal_lambda = 0.0f32;
#         let mut total_tangent_lambda = 0.0f32;
#
#         let micro_passes = if combined_friction.static_coeff > 0.0 || pt_count > 1 {
#             4
#         } else {
#             1
#         };
#
#         for _ in 0..micro_passes {
#             if pt_count == 2 {
#                 let (lra0, lrb0, _) = local_anchors[0];
#                 let (lra1, lrb1, _) = local_anchors[1];
#                 let ra0 = f_body_a.rot.rotate_vec(lra0);
#                 let rb0 = f_body_b.rot.rotate_vec(lrb0);
#                 let ra1 = f_body_a.rot.rotate_vec(lra1);
#                 let rb1 = f_body_b.rot.rotate_vec(lrb1);
#
                let d0 = ((f_body_a.pos + ra0) - (f_body_b.pos + rb0)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[0];
                let d1 = ((f_body_a.pos + ra1) - (f_body_b.pos + rb1)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[1];

#                 let rn_a0 = cross_2d(ra0, normal);
#                 let rn_b0 = cross_2d(rb0, normal);
#                 let rn_a1 = cross_2d(ra1, normal);
#                 let rn_b1 = cross_2d(rb1, normal);
#
                let k00 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a0 * rn_a0
                    + inv_inertia_b * rn_b0 * rn_b0
                    + alpha_tilde;
                let k11 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a1 * rn_a1
                    + inv_inertia_b * rn_b1 * rn_b1
                    + alpha_tilde;
                // ... (2-point block solve & writeback unchanged; 1-point branch adds identical α̃ terms) ...
#                 let k01 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a0 * rn_a1
#                     + inv_inertia_b * rn_b0 * rn_b1;
#
#                 let det = k00 * k11 - k01 * k01;
#                 let mut dl0 = 0.0f32;
#                 let mut dl1 = 0.0f32;
#                 let mut solved_block = false;
#
#                 if d0 > 0.0 && d1 > 0.0 && det > 1e-10 {
#                     let cand0 = (k11 * d0 - k01 * d1) / det;
#                     let cand1 = (k00 * d1 - k01 * d0) / det;
#                     if cand0 >= 0.0 && cand1 >= 0.0 {
#                         dl0 = cand0;
#                         dl1 = cand1;
#                         solved_block = true;
#                     }
#                 }
#                 if !solved_block {
#                     if d0 >= d1 && d0 > 0.0 && k00 > 1e-12 {
#                         dl0 = d0 / k00;
#                     } else if d1 > 0.0 && k11 > 1e-12 {
#                         dl1 = d1 / k11;
#                     }
#                 }
#
#                 let dl_sum = dl0 + dl1;
#                 if dl_sum > 0.0 {
#                     let imp0 = dl0 * normal;
#                     let imp1 = dl1 * normal;
#                     let imp_total = imp0 + imp1;
#
#                     f_body_a.pos -= inv_mass_a * imp_total;
#                     f_body_b.pos += inv_mass_b * imp_total;
#
#                     if inv_inertia_a > 0.0 {
#                         let dtheta_a =
#                             -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                         f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
#                     }
#                     if inv_inertia_b > 0.0 {
#                         let dtheta_b =
#                             inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#                         f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
#                     }
#
#                     point_normal_lambdas[0] += dl0;
#                     point_normal_lambdas[1] += dl1;
#                     total_normal_lambda += dl_sum;
#                 }
            } else if pt_count == 1 {
#                 let (local_ra, local_rb, _) = local_anchors[0];
#                 let curr_ra = f_body_a.rot.rotate_vec(local_ra);
#                 let curr_rb = f_body_b.rot.rotate_vec(local_rb);
                let depth = ((f_body_a.pos + curr_ra) - (f_body_b.pos + curr_rb)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[0];
                if depth > 0.0 {
                    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
                    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
                    let denom = w_a + w_b + alpha_tilde;
                    if denom > 1e-12 {
                    // ... (Impulse application, Ch 07 static friction & SolvedContact export unchanged; click 👁️ to expand) ...
#                         let dl = depth / denom;
#                         let impulse = dl * normal;
#                         f_body_a.pos -= inv_mass_a * impulse;
#                         f_body_b.pos += inv_mass_b * impulse;
#                         if inv_inertia_a > 0.0 {
#                             let dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);
#                             f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
#                         }
#                         if inv_inertia_b > 0.0 {
#                             let dtheta_b = inv_inertia_b * cross_2d(curr_rb, impulse);
#                             f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
#                         }
#                         point_normal_lambdas[0] += dl;
#                         total_normal_lambda += dl;
#                     }
#                 }
#             }
#
#             if combined_friction.static_coeff > 0.0 && total_normal_lambda > 0.0 {
#                 let remaining_cone = (combined_friction.static_coeff * total_normal_lambda
#                     - total_tangent_lambda)
#                     .max(0.0);
#                 if remaining_cone > 0.0 {
#                     let mut weighted_lra = Vec2::ZERO;
#                     let mut weighted_lrb = Vec2::ZERO;
#                     for (idx, &(lra, lrb, _)) in local_anchors.iter().enumerate() {
#                         let w = point_normal_lambdas[idx] / total_normal_lambda;
#                         weighted_lra += lra * w;
#                         weighted_lrb += lrb * w;
#                     }
#                     let r_a_now = f_body_a.rot.rotate_vec(weighted_lra);
#                     let r_b_now = f_body_b.rot.rotate_vec(weighted_lrb);
#                     let applied = solve_static_friction(
#                         &mut f_body_a,
#                         &mut f_body_b,
#                         r_a_now,
#                         r_b_now,
#                         normal,
#                         remaining_cone,
#                     );
#                     if applied > 0.0 {
#                         for (idx, ln) in point_normal_lambdas.iter().copied().enumerate() {
#                             point_tangent_lambdas[idx] += applied * (ln / total_normal_lambda);
#                         }
#                         total_tangent_lambda += applied;
#                     }
#                 }
#             }
#         }
#
#         if total_normal_lambda <= 0.0 {
#             continue;
#         }
#
#         for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
#             if point_normal_lambdas[idx] <= 0.0 {
#                 continue;
#             }
#             let r_a_final = f_body_a.rot.rotate_vec(local_ra);
#             let r_b_final = f_body_b.rot.rotate_vec(local_rb);
#             let world_pt = 0.5 * ((f_body_a.pos + r_a_final) + (f_body_b.pos + r_b_final));
#
#             contacts.0.push(SolvedContact {
#                 entity_a,
#                 entity_b,
#                 point: world_pt,
#                 r_a: r_a_final,
#                 r_b: r_b_final,
#                 normal,
#                 penetration: init_depth,
#                 normal_lambda: point_normal_lambdas[idx],
#                 tangent_lambda: point_tangent_lambdas[idx],
#             });
#         }
#
#         a.0.0 = f_body_a.pos;
#         b.0.0 = f_body_b.pos;
#         if let Some(ref mut rot_a_comp) = a.2 {
#             **rot_a_comp = f_body_a.rot;
#         }
#         if let Some(ref mut rot_b_comp) = b.2 {
#             **rot_b_comp = f_body_b.rot;
#         }
#     }
}
```

**📄 File: `my_xpbd/src/solver.rs` (insert `pub fn solve_distance_joints` immediately below `pub fn solve_positions`)**
<!-- @step file="src/solver.rs" action="insert_after_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        // ... (Query body Pos / Rot / Mass / MomentOfInertia / StaticBody; click 👁️ to expand) ...
#         &mut Pos,
#         Option<&mut Rot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&StaticBody>,
#     )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for (mut joint, compliance) in &mut joints {
#         if joint.entity_a == joint.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
#             continue;
#         };
#
#         let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
#         let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);
#
        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());
        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let world_a = a.0.0 + r_a;
        let world_b = b.0.0 + r_b;

        let diff = world_b - world_a;
        let len = diff.length();
        let dir = if len > 1e-8 { diff / len } else { Vec2::Y };

        let c = len - joint.rest_length;
        let alpha = compliance.map_or(0.0, |comp| comp.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;

        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let denom = w_a + w_b + alpha_tilde;
        if denom <= 1e-12 {
            continue;
        }

        let delta_lambda = (-c - alpha_tilde * joint.lambda) / denom;
        joint.lambda += delta_lambda;

        let impulse = delta_lambda * dir;
        a.0.0 -= inv_mass_a * impulse;
        b.0.0 += inv_mass_b * impulse;

        if inv_inertia_a > 0.0 {
            let dtheta_a = -inv_inertia_a * cross_2d(r_a, impulse);
            rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
            if let Some(ref mut rot_comp) = a.1 {
                **rot_comp = rot_a;
            }
        }
        if inv_inertia_b > 0.0 {
            let dtheta_b = inv_inertia_b * cross_2d(r_b, impulse);
            rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
            if let Some(ref mut rot_comp) = b.1 {
                **rot_comp = rot_b;
            }
        }
    }
}
```

Now open `src/lib.rs` to register `Compliance` and `DistanceJoint` reflection and chain `(solve_positions, solve_distance_joints).chain()` inside `SubstepSet::SolvePositions` (unchanged lines collapsed):

**📄 File: `my_xpbd/src/lib.rs` (replace `impl Plugin for NewtonPlugin` to schedule `solve_distance_joints`)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<Pos>()
            // ... (Chapters 6–7 component reflection registrations collapsed; click 👁️ to expand) ...
#             .register_type::<PrevPos>()
#             .register_type::<Rot>()
#             .register_type::<PrevRot>()
#             .register_type::<Vel>()
#             .register_type::<PreSolveVel>()
#             .register_type::<AngVel>()
#             .register_type::<PreSolveAngVel>()
#             .register_type::<Mass>()
#             .register_type::<MomentOfInertia>()
#             .register_type::<Restitution>()
#             .register_type::<Friction>()
#             .register_type::<CircleCollider>()
#             .register_type::<BoxCollider>()
#             .register_type::<Collider>()
#             .register_type::<Aabb>()
#             .register_type::<DynamicBody>()
#             .register_type::<StaticBody>()
            .register_type::<Compliance>()
            .register_type::<DistanceJoint>()
#             .register_type::<Gravity>()
#             .register_type::<SubstepCount>()
#             .register_type::<SubstepDt>()
#             .register_type::<PhysicsPaused>()
#             .register_type::<PhysicsStepOnce>();
#
#         app.init_resource::<Gravity>()
#             .init_resource::<SubstepCount>()
#             .init_resource::<SubstepDt>()
#             .init_resource::<PhysicsPaused>()
#             .init_resource::<PhysicsStepOnce>()
#             .init_resource::<CollisionPairs>()
#             .init_resource::<Contacts>()
#             .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));
#
        let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
        substep_schedule.set_build_settings(ScheduleBuildSettings::default());
#         substep_schedule.configure_sets(
#             (
#                 SubstepSet::Integrate,
#                 SubstepSet::SolvePositions,
#                 SubstepSet::UpdateVelocities,
#                 SubstepSet::SolveVelocities,
#             )
#                 .chain(),
#         );
        substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
        substep_schedule.add_systems(
            (solve_positions, solve_distance_joints)
                .chain()
                .in_set(SubstepSet::SolvePositions),
        );
        substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
        substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
        app.add_schedule(substep_schedule);

        // ... (FixedUpdate Broadphase -> Substeps -> SyncTransforms pipeline unchanged; click 👁️ to expand) ...
#         app.configure_sets(
#             FixedUpdate,
#             (
#                 PhysicsSet::Broadphase,
#                 PhysicsSet::Substeps,
#                 PhysicsSet::SyncTransforms,
#             )
#                 .chain()
#                 .run_if(physics_should_run),
#         );
#         app.add_systems(
#             FixedUpdate,
#             (update_aabbs, collect_collision_pairs)
#                 .chain()
#                 .in_set(PhysicsSet::Broadphase),
#         );
#         app.add_systems(
#             FixedUpdate,
#             run_substep_schedule.in_set(PhysicsSet::Substeps),
#         );
#         app.add_systems(
#             FixedUpdate,
#             (sync_transforms, consume_step_once)
#                 .chain()
#                 .in_set(PhysicsSet::SyncTransforms),
#         );
    }
}
```

Verify the signs inside `solve_distance_joints` on a stretched spring:
- `diff = world_b - world_a` points `dir` from **$A$ toward $B$**.
- When stretched (`len > rest_length`), $c > 0 \implies \Delta\lambda < 0$, so `impulse = delta_lambda * dir` points along $-\text{dir}$.
- Subtracting a negative impulse on Body $A$ (`a.0.0 -= ...`) pulls $A$ along $+\text{dir}$ toward $B$, while `b.0.0 += ...` pulls $B$ along $-\text{dir}$ toward $A$! Compressed springs ($c < 0$) push both anchors apart automatically.

### 2. Iterating Joint Damping: From Bridge-Exploding `v1` to Rotational Axial `v2`

Pure Hookean springs conserve energy forever, leaving a struck suspension bridge oscillating endlessly. At the tail of `solve_velocities` (`src/solver.rs`), we need velocity damping for joints with `damping > 0.0`.

Almost everyone writing joint damping for the first time types the intuitive 4-line **naive draft (`v1`)** below—damping full relative anchor velocity `v_rel` divided by `inv_mass_a + inv_mass_b`:

<!-- @step ignore -->
```rust
        // First attempt (v1): damp the full 2D relative velocity vector using linear inverse masses
        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_rel * factor) / (inv_mass_a + inv_mass_b); // <-- TWO physics landmines on one line!
```

Run `v1` on our chain pendulum and 7-plank suspension bridge, and **two dramatic bugs immediately ruin the scene**:

1. **Bug 1 on Screen (Pendulum Swings Through Thick Honey)**: On the left, our rigid three-link pendulum (`Compliance::RIGID`, rod stretch = `0`) with mild `damping = 0.2` acts as if submerged underwater and grinds to a halt after two swings!
   - **Root cause**: As a pendulum bob swings along a circular arc around its pivot, its velocity is **perpendicular** to the rod axis `dir` (true axial stretch speed is `0`)! Damping full 2D `v_rel` kills free tangential swing alongside axial vibration.
2. **Bug 2 on Screen (Slender Bridge Planks Violently Explode!)**: On the right, the moment you raise damping (or lower substeps so `factor > 0.25`) and drop a cargo ball onto our 7-plank bridge, **the slender planks shudder violently and blast apart off screen in under a second**!
   - **Check the math to see why**: Take a slender plank of width $W$ and negligible thickness ($I \approx \frac{1}{12} m W^2$), pinned at its right tip $r_x = W/2$ and vibrating vertically along $\mathbf{d} = (0, 1)$ ($r_a \times \mathbf{d} = W/2$). Plug it into full rotational `generalized_inverse_mass`:
     $$w_a = \frac{1}{m} + \frac{1}{I}\left(\frac{W}{2}\right)^2 = \frac{1}{m} + \frac{12}{m W^2}\cdot\frac{W^2}{4} = \frac{1}{m} + \frac{3}{m} = \mathbf{\frac{4}{m}}$$
     **Tilting the tip of a slender plank is 4 times easier than translating its center of mass ($w_a = 4 m^{-1}$)!** Dividing by linear `1 / m` in `v1` instead of `4 / m` delivers **4× the impulse needed to stop the tip**! Whenever `factor > 0.25`, that 4× kick overshoots zero velocity, flips the plank's spin backward at up to **$3\times$ speed**, and pumps explosive kinetic energy into the bridge every substep!

Once you see both root causes, refactoring `v1` into **Rotational Axial Damping (`v2`)** takes two targeted fixes (`let v_axial = v_rel.dot(dir);` and dividing by rotational `generalized_inverse_mass`). Update `solve_velocities` in `src/solver.rs` to append the `v2` axial damping loop at the bottom (unchanged Chapter 5/7 contact friction and restitution lines are collapsed):

**📄 File: `my_xpbd/src/solver.rs` (replace `pub fn solve_velocities` to append `v2` rotational axial joint damping)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_velocities" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    joints: Query<&DistanceJoint>,
    mut bodies: Query<(
        // ... (Body query adds Option<&Rot> & Option<&Pos> for joint lever arms; click 👁️ to expand) ...
#         Option<&mut Vel>,
#         Option<&PreSolveVel>,
#         Option<&mut AngVel>,
#         Option<&PreSolveAngVel>,
#         Option<&Rot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Restitution>,
#         Option<&Friction>,
#         Option<&StaticBody>,
#         Option<&Pos>,
#     )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    // ... (Chapter 7 contact dynamic friction & Chapter 5 restitution loop unchanged; click 👁️ to expand) ...
#     let bounce_threshold = 2.0 * gravity.0.length() * h;
#
#     let mut ci = 0usize;
#     while ci < contacts.0.len() {
#         let first = contacts.0[ci];
#         let second = contacts.0.get(ci + 1).copied().filter(|c2| {
#             c2.entity_a == first.entity_a
#                 && c2.entity_b == first.entity_b
#                 && (c2.normal - first.normal).length_squared() < 1e-6
#         });
#         ci += if second.is_some() { 2 } else { 1 };
#
#         if first.entity_a == first.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([first.entity_a, first.entity_b]) else {
#             continue;
#         };
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.9, a.5, a.6, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.9, b.5, b.6, b.2.is_some());
#         if inv_mass_a + inv_inertia_a + inv_mass_b + inv_inertia_b <= 0.0 {
#             continue;
#         }
#
#         let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
#         let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);
#
#         let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
#         let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
#         let pre_ang_a = a.3.map_or(ang_vel_a, |w| w.0);
#         let pre_ang_b = b.3.map_or(ang_vel_b, |w| w.0);
#
#         let n = first.normal;
#
#         let (total_ln, centroid_ra, centroid_rb) = if let Some(c2) = second {
#             let sum_ln = (first.normal_lambda + c2.normal_lambda).max(1e-12);
#             let w1 = first.normal_lambda / sum_ln;
#             let w2 = c2.normal_lambda / sum_ln;
#             (
#                 first.normal_lambda + c2.normal_lambda,
#                 first.r_a * w1 + c2.r_a * w2,
#                 first.r_b * w1 + c2.r_b * w2,
#             )
#         } else {
#             (first.normal_lambda, first.r_a, first.r_b)
#         };
#
#         let combined_friction = Friction::combine(
#             a.8.copied().unwrap_or_default(),
#             b.8.copied().unwrap_or_default(),
#         );
#         if combined_friction.dynamic_coeff > 0.0 {
#             let mut f_a = FrictionBodyVel {
#                 vel: vel_a,
#                 ang_vel: ang_vel_a,
#                 inv_mass: inv_mass_a,
#                 inv_inertia: inv_inertia_a,
#             };
#             let mut f_b = FrictionBodyVel {
#                 vel: vel_b,
#                 ang_vel: ang_vel_b,
#                 inv_mass: inv_mass_b,
#                 inv_inertia: inv_inertia_b,
#             };
#             solve_dynamic_friction(
#                 &mut f_a,
#                 &mut f_b,
#                 centroid_ra,
#                 centroid_rb,
#                 n,
#                 combined_friction.dynamic_coeff,
#                 total_ln,
#                 h,
#             );
#             vel_a = f_a.vel;
#             ang_vel_a = f_a.ang_vel;
#             vel_b = f_b.vel;
#             ang_vel_b = f_b.ang_vel;
#         }
#
#         let base_e = Restitution::combine(
#             a.7.copied().unwrap_or_default(),
#             b.7.copied().unwrap_or_default(),
#         );
#
#         let compute_target_dvn =
#             |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
#                 let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
#                 let pre_vn = (contact_velocity(pre_vel_a, pre_ang_a, ra)
#                     - contact_velocity(pre_vel_b, pre_ang_b, rb))
#                 .dot(n);
#                 let e = if pre_vn.abs() <= bounce_threshold {
#                     0.0
#                 } else {
#                     base_e
#                 };
#                 let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
#                 (target_vn - vn).min(0.0)
#             };
#
#         if let Some(c2) = second {
#             let (ra0, rb0, ra1, rb1) = (first.r_a, first.r_b, c2.r_a, c2.r_b);
#             let dvn0 = compute_target_dvn(ra0, rb0, vel_a, ang_vel_a, vel_b, ang_vel_b);
#             let dvn1 = compute_target_dvn(ra1, rb1, vel_a, ang_vel_a, vel_b, ang_vel_b);
#
#             let (rn_a0, rn_b0) = (cross_2d(ra0, n), cross_2d(rb0, n));
#             let (rn_a1, rn_b1) = (cross_2d(ra1, n), cross_2d(rb1, n));
#
#             let k00 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a0 * rn_a0
#                 + inv_inertia_b * rn_b0 * rn_b0;
#             let k11 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a1 * rn_a1
#                 + inv_inertia_b * rn_b1 * rn_b1;
#             let k01 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a0 * rn_a1
#                 + inv_inertia_b * rn_b0 * rn_b1;
#
#             let det = k00 * k11 - k01 * k01;
#             let (mut j0, mut j1, mut solved_block) = (0.0f32, 0.0f32, false);
#
#             if dvn0 < 0.0 && dvn1 < 0.0 && det > 1e-10 {
#                 let cand0 = (k11 * dvn0 - k01 * dvn1) / det;
#                 let cand1 = (k00 * dvn1 - k01 * dvn0) / det;
#                 if cand0 <= 0.0 && cand1 <= 0.0 {
#                     j0 = cand0;
#                     j1 = cand1;
#                     solved_block = true;
#                 }
#             }
#             if !solved_block {
#                 if dvn0 <= dvn1 && dvn0 < 0.0 && k00 > 1e-12 {
#                     j0 = dvn0 / k00;
#                 } else if dvn1 < 0.0 && k11 > 1e-12 {
#                     j1 = dvn1 / k11;
#                 }
#             }
#
#             if j0 < 0.0 || j1 < 0.0 {
#                 let (imp0, imp1) = (j0 * n, j1 * n);
#                 let imp_total = imp0 + imp1;
#                 vel_a += inv_mass_a * imp_total;
#                 vel_b -= inv_mass_b * imp_total;
#                 ang_vel_a += inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                 ang_vel_b -= inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#             }
#         } else {
#             let (r_a, r_b) = (first.r_a, first.r_b);
#             let delta_vn = compute_target_dvn(r_a, r_b, vel_a, ang_vel_a, vel_b, ang_vel_b);
#             if delta_vn < 0.0 {
#                 let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, n);
#                 let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, n);
#                 let w_sum = w_a + w_b;
#                 if w_sum > 1e-12 {
#                     let vel_impulse = (delta_vn / w_sum) * n;
#                     vel_a += inv_mass_a * vel_impulse;
#                     vel_b -= inv_mass_b * vel_impulse;
#                     ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);
#                     ang_vel_b -= inv_inertia_b * cross_2d(r_b, vel_impulse);
#                 }
#             }
#         }
#
#         if let Some(ref mut v_a) = a.0 {
#             v_a.0 = vel_a;
#         }
#         if let Some(ref mut v_b) = b.0 {
#             v_b.0 = vel_b;
#         }
#         if let Some(ref mut w_a) = a.2 {
#             w_a.0 = ang_vel_a;
#         }
#         if let Some(ref mut w_b) = b.2 {
#             w_b.0 = ang_vel_b;
#         }
#     }
#
    for joint in &joints {
        if joint.damping <= 0.0 || joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };

#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.9, a.5, a.6, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.9, b.5, b.6, b.2.is_some());
#         if inv_mass_a + inv_mass_b <= 0.0 {
#             continue;
#         }
#
#         let (Some(pos_a), Some(pos_b)) = (a.10.map(|p| p.0), b.10.map(|p| p.0)) else {
#             continue;
#         };

        let rot_a = a.4.copied().unwrap_or(Rot::ZERO);
        let rot_b = b.4.copied().unwrap_or(Rot::ZERO);
        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);

        let diff = (pos_b + r_b) - (pos_a + r_a);
        let len = diff.length();
        if len <= 1e-8 {
            continue;
        }
        let dir = diff / len;

        let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
        let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);

        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        let v_axial = v_rel.dot(dir);
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let w_sum = w_a + w_b;
        if w_sum <= 1e-12 {
            continue;
        }

        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_axial * factor / w_sum) * dir;

        vel_a += inv_mass_a * impulse;
        vel_b -= inv_mass_b * impulse;
        ang_vel_a += inv_inertia_a * cross_2d(r_a, impulse);
        ang_vel_b -= inv_inertia_b * cross_2d(r_b, impulse);

#         if let Some(ref mut v_a) = a.0 {
#             v_a.0 = vel_a;
#         }
#         if let Some(ref mut v_b) = b.0 {
#             v_b.0 = vel_b;
#         }
#         if let Some(ref mut w_a) = a.2 {
#             w_a.0 = ang_vel_a;
#         }
#         if let Some(ref mut w_b) = b.2 {
#             w_b.0 = ang_vel_b;
#         }
    }
}
```

With `v2` in place, the pendulum swings freely along its arc while our 7-plank suspension bridge damps heavy impacts smoothly at every plank aspect ratio!

### Worked Numerical Check: $k = 500\,\text{N/m}$ Spring Invariance Across Tick Rates & Substeps

Plug a $k = 500\,\text{N/m}$ spring ($\alpha = 0.002\,\text{m/N}$), fixed top anchor ($w_a = 0$), $m = 2.0\,\text{kg}$ bob ($w_b = 0.5\,\text{kg}^{-1}$), and stretch $C = +0.10\,\text{m}$ (exact Hooke's law $F_{\text{exact}} = -500 \times 0.10 = \mathbf{-50.0\,\text{N}}$) into `solve_distance_joints` across three schedules ($\lambda = 0$):

1. **60 Hz × 12 substeps (`my_xpbd` default, $h = 1/720\,\text{s}$)**:
   $\tilde{\alpha} = 0.002 \times 720^2 = 1036.80\,\text{kg}^{-1}$, $\Delta \lambda = \frac{-0.10}{0.5 + 1036.80} \approx -9.64041 \times 10^{-5}\,\text{kg}\cdot\text{m}$, giving physical restoring force $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9759\,\text{N}}$ (within $0.05\%$!).
2. **120 Hz × 12 substeps ($h = 1/1440\,\text{s}$)**:
   $\tilde{\alpha}$ quadruples automatically to $4147.20\,\text{kg}^{-1}$, $\Delta \lambda \approx -2.41097 \times 10^{-5}\,\text{kg}\cdot\text{m}$, giving $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9940\,\text{N}}$!
3. **60 Hz × 1 single substep (12× coarser $h = 1/60\,\text{s}$)**:
   $\tilde{\alpha} = 7.20\,\text{kg}^{-1}$, giving $F_{\text{eff}} = \mathbf{-46.7532\,\text{N}}$—holding steady around $-47\,\text{N}$ instead of collapsing $12\times$ like naive PBD! And at rest under Earth gravity ($g = 9.81\,\text{m/s}^2$), **all three schedules converge to the exact same equilibrium sag $\Delta y_{\text{eq}} = \frac{mg}{k} = \frac{2 \times 9.81}{500} = 3.924\,\text{cm}$**!

### 3. Paying Off Chapter 6's Clue: Joint Snapshot Index Remapping & Gold `Gizmos` (`src/debug.rs` & `src/builders.rs`)

Right before we launch our visual bridge demo, let's pay off our **Chapter 6 Step 3 forward clue**! Look at `entity_a: Entity` and `entity_b: Entity` inside `DistanceJoint`: because pressing `L` to restore a snapshot despawns old entities and spawns fresh ones with incremented `(index, generation)` counters, serializing raw `Entity` IDs into JSON would leave every restored joint pointing at dead generations.

Open `src/debug.rs` and insert `JointSnapshot` right below `BodySnapshot`—remapping raw `Entity` handles into `0..bodies.len()` array indices:

**📄 File: `my_xpbd/src/debug.rs` (insert `JointSnapshot` immediately below `pub struct BodySnapshot`)**
<!-- @step file="src/debug.rs" action="insert_after_item" item="struct BodySnapshot" -->
```rust
/// Serializable state of a `DistanceJoint` referencing body indices in `PhysicsSnapshot::bodies`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointSnapshot {
    pub body_a: usize, // <-- Ch 06 clue payoff: store sorted `bodies` index, NEVER raw Entity!
    pub body_b: usize,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
    pub compliance: f32,
}
```

During `capture`, `entity_list.iter().position(|(e, _)| *e == joint.entity_a)` translates each handle into a deterministic `usize`; during `restore`, `spawned_entities.get(j.body_a)` reconnects every plank across unlimited `K` / `L` reloads and process restarts! Sync `.compliance(alpha)`, joint snapshot remapping, and gold joint wireframes (`show_joints`) into `src/builders.rs` and `src/debug.rs`:

````admonish note title="Syncing Compliance, JointSnapshot Remapping & Gold Joint Gizmos Into src/builders.rs and src/debug.rs (Boilerplate Collapsed)"
First open `src/builders.rs` and add `compliance: Compliance` plus `.compliance(alpha)` builder methods (`DynamicBoxBuilder` shown below as the representative pattern—click `👁️` to expand the full file):

**📄 File: `my_xpbd/src/builders.rs` (add `.compliance(alpha)` builder methods)**
<!-- @step file="src/builders.rs" action="write" -->
```rust
use std::f32::consts::PI;

use bevy::prelude::*;

use crate::{
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Compliance, DEFAULT_SUB_DT, DynamicBody,
        Friction, Mass,
        MomentOfInertia, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution, StaticBody, Vel,
    },
    rotation::{PrevRot, Rot},
};

// ... (Bundles & DynamicCircleBuilder get identical compliance field/method; click 👁️ to expand) ...
# #[derive(Bundle, Debug, Clone)]
# pub struct ParticleBundle {
#     pub marker: DynamicBody,
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub rot: Rot,
#     pub prev_rot: PrevRot,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub ang_vel: AngVel,
#     pub pre_solve_ang_vel: PreSolveAngVel,
#     pub mass: Mass,
#     pub inertia: MomentOfInertia,
#     pub collider: CircleCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub compliance: Compliance,
#     pub aabb: Aabb,
# }
#
# impl Default for ParticleBundle {
#     fn default() -> Self {
#         let radius = 0.5;
#         let mass = 1.0;
#         Self {
#             marker: DynamicBody,
#             pos: Pos::default(),
#             prev_pos: PrevPos::default(),
#             rot: Rot::ZERO,
#             prev_rot: PrevRot(Rot::ZERO),
#             vel: Vel::default(),
#             pre_solve_vel: PreSolveVel::default(),
#             ang_vel: AngVel::default(),
#             pre_solve_ang_vel: PreSolveAngVel::default(),
#             mass: Mass(mass),
#             inertia: MomentOfInertia::for_circle(mass, radius),
#             collider: CircleCollider::new(radius),
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# impl ParticleBundle {
#     pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
#         Self {
#             pos: Pos(pos),
#             prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
#             vel: Vel(vel),
#             pre_solve_vel: PreSolveVel(vel),
#             ..Default::default()
#         }
#     }
# }
#
# #[derive(Bundle, Debug, Clone)]
# pub struct DynamicBoxBundle {
#     pub marker: DynamicBody,
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub rot: Rot,
#     pub prev_rot: PrevRot,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub ang_vel: AngVel,
#     pub pre_solve_ang_vel: PreSolveAngVel,
#     pub mass: Mass,
#     pub inertia: MomentOfInertia,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub compliance: Compliance,
#     pub aabb: Aabb,
# }
#
# impl Default for DynamicBoxBundle {
#     fn default() -> Self {
#         let size = Vec2::ONE;
#         let mass = 1.0;
#         Self {
#             marker: DynamicBody,
#             pos: Pos::default(),
#             prev_pos: PrevPos::default(),
#             rot: Rot::ZERO,
#             prev_rot: PrevRot(Rot::ZERO),
#             vel: Vel::default(),
#             pre_solve_vel: PreSolveVel::default(),
#             ang_vel: AngVel::default(),
#             pre_solve_ang_vel: PreSolveAngVel::default(),
#             mass: Mass(mass),
#             inertia: MomentOfInertia::for_box(mass, size),
#             collider: BoxCollider::from_size(size),
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# impl DynamicBoxBundle {
#     pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
#         Self {
#             pos: Pos(pos),
#             prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
#             vel: Vel(vel),
#             pre_solve_vel: PreSolveVel(vel),
#             ..Default::default()
#         }
#     }
# }
#
# #[derive(Bundle, Debug, Default, Clone)]
# pub struct StaticBoxBundle {
#     pub marker: StaticBody,
#     pub pos: Pos,
#     pub rot: Rot,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub compliance: Compliance,
#     pub aabb: Aabb,
# }
#
# #[derive(Debug, Clone)]
# pub struct DynamicCircleBuilder {
#     radius: f32,
#     pos: Vec2,
#     rot: Rot,
#     vel: Vec2,
#     ang_vel: f32,
#     density: f32,
#     explicit_mass: Option<f32>,
#     explicit_inertia: Option<MomentOfInertia>,
#     restitution: Restitution,
#     friction: Friction,
#     compliance: Compliance,
# }
#
# impl Default for DynamicCircleBuilder {
#     fn default() -> Self {
#         Self::new(0.5)
#     }
# }
#
# impl DynamicCircleBuilder {
#     pub fn new(radius: f32) -> Self {
#         Self {
#             radius: radius.max(1e-4),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             vel: Vec2::ZERO,
#             ang_vel: 0.0,
#             density: 1.0,
#             explicit_mass: None,
#             explicit_inertia: None,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#         }
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn vel(mut self, vel: Vec2) -> Self {
#         self.vel = vel;
#         self
#     }
#
#     pub fn ang_vel(mut self, ang_vel: f32) -> Self {
#         self.ang_vel = ang_vel;
#         self
#     }
#
#     pub fn density(mut self, density: f32) -> Self {
#         self.density = density.max(1e-4);
#         self
#     }
#
#     pub fn mass(mut self, mass: f32) -> Self {
#         self.explicit_mass = Some(mass);
#         self
#     }
#
#     pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
#         self.explicit_inertia = Some(inertia);
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
#     pub fn compliance(mut self, alpha: f32) -> Self {
#         self.compliance = Compliance(alpha);
#         self
#     }
#
#     pub fn build(self) -> ParticleBundle {
#         let mass_val = self
#             .explicit_mass
#             .unwrap_or(PI * self.radius * self.radius * self.density);
#         let inertia = self
#             .explicit_inertia
#             .unwrap_or_else(|| MomentOfInertia::for_circle(mass_val, self.radius));
#         let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
#         let prev_rot = self
#             .rot
#             .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
#             .normalize();
#
#         ParticleBundle {
#             marker: DynamicBody,
#             pos: Pos(self.pos),
#             prev_pos: PrevPos(prev_pos),
#             rot: self.rot,
#             prev_rot: PrevRot(prev_rot),
#             vel: Vel(self.vel),
#             pre_solve_vel: PreSolveVel(self.vel),
#             ang_vel: AngVel(self.ang_vel),
#             pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
#             mass: Mass(mass_val),
#             inertia,
#             collider: CircleCollider::new(self.radius),
#             restitution: self.restitution,
#             friction: self.friction,
#             compliance: self.compliance,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# #[derive(Debug, Clone)]
pub struct DynamicBoxBuilder {
#     size: Vec2,
#     pos: Vec2,
#     rot: Rot,
#     vel: Vec2,
#     ang_vel: f32,
#     density: f32,
#     explicit_mass: Option<f32>,
#     explicit_inertia: Option<MomentOfInertia>,
#     restitution: Restitution,
#     friction: Friction,
    compliance: Compliance,
}
#
# impl Default for DynamicBoxBuilder {
#     fn default() -> Self {
#         Self::new(Vec2::ONE)
#     }
# }
#
# impl DynamicBoxBuilder {
#     pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             vel: Vec2::ZERO,
#             ang_vel: 0.0,
#             density: 1.0,
#             explicit_mass: None,
#             explicit_inertia: None,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#         }
#     }
#
#     pub fn from_wh(width: f32, height: f32) -> Self {
#         Self::new(Vec2::new(width, height))
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn vel(mut self, vel: Vec2) -> Self {
#         self.vel = vel;
#         self
#     }
#
#     pub fn ang_vel(mut self, ang_vel: f32) -> Self {
#         self.ang_vel = ang_vel;
#         self
#     }
#
#     pub fn density(mut self, density: f32) -> Self {
#         self.density = density.max(1e-4);
#         self
#     }
#
#     pub fn mass(mut self, mass: f32) -> Self {
#         self.explicit_mass = Some(mass);
#         self
#     }
#
#     pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
#         self.explicit_inertia = Some(inertia);
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
    pub fn compliance(mut self, alpha: f32) -> Self {
        self.compliance = Compliance(alpha);
        self
    }

    pub fn build(self) -> DynamicBoxBundle {
#         let mass_val = self
#             .explicit_mass
#             .unwrap_or(self.size.x * self.size.y * self.density);
#         let inertia = self
#             .explicit_inertia
#             .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
#         let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
#         let prev_rot = self
#             .rot
#             .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
#             .normalize();
#
#         DynamicBoxBundle {
#             marker: DynamicBody,
#             pos: Pos(self.pos),
#             prev_pos: PrevPos(prev_pos),
#             rot: self.rot,
#             prev_rot: PrevRot(prev_rot),
#             vel: Vel(self.vel),
#             pre_solve_vel: PreSolveVel(self.vel),
#             ang_vel: AngVel(self.ang_vel),
#             pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
#             mass: Mass(mass_val),
#             inertia,
#             collider: BoxCollider::from_size(self.size),
#             restitution: self.restitution,
#             friction: self.friction,
            compliance: self.compliance,
            aabb: Aabb::default(),
        }
    }
}
#
# #[derive(Debug, Clone)]
# pub struct StaticBoxBuilder {
#     size: Vec2,
#     pos: Vec2,
#     rot: Rot,
#     restitution: Restitution,
#     friction: Friction,
# }
#
# impl StaticBoxBuilder {
#     pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#         }
#     }
#
#     pub fn from_wh(width: f32, height: f32) -> Self {
#         Self::new(Vec2::new(width, height))
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
#
#     pub fn build(self) -> StaticBoxBundle {
#         StaticBoxBundle {
#             marker: StaticBody,
#             pos: Pos(self.pos),
#             rot: self.rot,
#             collider: BoxCollider::from_size(self.size),
#             restitution: self.restitution,
#             friction: self.friction,
#             compliance: Compliance::RIGID,
#             aabb: Aabb::default(),
#         }
#     }
# }
```

Next open `src/debug.rs` to add the 16th `BodySnapshot` field (`compliance`), capture/restore `joints: Vec<JointSnapshot>` via `usize` indices, and draw gold joint anchor lines (`show_joints`) inside `draw_physics_gizmos`:

**📄 File: `my_xpbd/src/debug.rs` (import `Compliance` and `DistanceJoint` in `use crate::{ ... };`)**
<!-- @step file="src/debug.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    builders::{DynamicBoxBuilder, DynamicCircleBuilder},
    collision::update_aabbs,
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Collider, Compliance, DistanceJoint,
        DynamicBody, Friction, Gravity, Mass,
        MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        Restitution, StaticBody, SubstepCount, Vel,
    },
    integrator::sync_transforms,
    rotation::{PrevRot, Rot},
    solver::Contacts,
};
```

**📄 File: `my_xpbd/src/debug.rs` (add `pub show_joints: bool` to `DebugGizmoConfig`)**
<!-- @step file="src/debug.rs" action="replace_item" item="struct DebugGizmoConfig" -->
```rust
#[derive(Resource, Debug, Clone)]
pub struct DebugGizmoConfig {
    pub show_colliders: bool,
    pub show_velocities: bool,
    pub show_contacts: bool,
    pub show_com_axes: bool,
    pub show_aabbs: bool,
    pub show_joints: bool,
    pub velocity_scale: f32,
    pub normal_scale: f32,
    pub enable_controls: bool,
    pub enable_mouse_spawn: bool,
    pub enable_hud: bool,
    pub snapshot_path: PathBuf,
}
```

**📄 File: `my_xpbd/src/debug.rs` (update `impl Default for DebugGizmoConfig`)**
<!-- @step file="src/debug.rs" action="replace_item" item="impl Default for DebugGizmoConfig" -->
```rust
impl Default for DebugGizmoConfig {
    fn default() -> Self {
        Self {
            show_colliders: true,
            show_velocities: true,
            show_contacts: true,
            show_com_axes: true,
            show_aabbs: false,
            show_joints: true,
            velocity_scale: 0.18,
            normal_scale: 0.45,
            enable_controls: true,
            enable_mouse_spawn: true,
            enable_hud: true,
            snapshot_path: PathBuf::from("/tmp/bevy_newton_snapshot.json"),
        }
    }
}
```

**📄 File: `my_xpbd/src/debug.rs` (upgrade to the complete 16-field `BodySnapshot`)**
<!-- @step file="src/debug.rs" action="replace_item" item="struct BodySnapshot" -->
```rust
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodySnapshot {
    pub is_static: bool,
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub vel: Vec2,
    pub pre_solve_vel: Vec2,
    pub ang_vel: f32,
    pub pre_solve_ang_vel: f32,
    pub mass: f32,
    pub inertia: f32,
    pub restitution: f32,
    pub friction: Friction,
    pub compliance: f32,
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}
```

**📄 File: `my_xpbd/src/debug.rs` (add `pub joints: Vec<JointSnapshot>` to `PhysicsSnapshot`)**
<!-- @step file="src/debug.rs" action="replace_item" item="struct PhysicsSnapshot" -->
```rust
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
    pub joints: Vec<JointSnapshot>,
}
```

**📄 File: `my_xpbd/src/debug.rs` (update `impl PhysicsSnapshot` with `usize` joint index remapping)**
<!-- @step file="src/debug.rs" action="replace_item" item="impl PhysicsSnapshot" -->
```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
        // ... (Chapters 6–7 body capture unchanged; read compliance & sort by e.to_bits()) ...
#         let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
#         let substeps = world
#             .get_resource::<SubstepCount>()
#             .copied()
#             .unwrap_or_default()
#             .0;
#
#         let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
#         let raw_entities: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, With<Pos>>();
#             q.iter(world).collect()
#         };
#
#         for entity in raw_entities {
#             let col = world.get::<Collider>(entity);
#             let circle = world.get::<CircleCollider>(entity);
#             let rbox = world.get::<BoxCollider>(entity);
#             let Some(collider) = Collider::resolve(col, circle, rbox) else {
#                 continue;
#             };
#
#             let pos = world.get::<Pos>(entity).copied().unwrap_or_default().0;
#             let prev_pos = world.get::<PrevPos>(entity).map_or(pos, |p| p.0);
#             let rot = world.get::<Rot>(entity).copied().unwrap_or(Rot::ZERO);
#             let prev_rot = world.get::<PrevRot>(entity).map_or(rot, |r| r.0);
#             let vel = world.get::<Vel>(entity).map_or(Vec2::ZERO, |v| v.0);
#             let pre_solve_vel = world.get::<PreSolveVel>(entity).map_or(vel, |v| v.0);
#             let ang_vel = world.get::<AngVel>(entity).map_or(0.0, |w| w.0);
#             let pre_solve_ang_vel = world.get::<PreSolveAngVel>(entity).map_or(ang_vel, |w| w.0);
#             let mass_opt = world.get::<Mass>(entity).copied();
#             let is_static =
#                 world.get::<StaticBody>(entity).is_some() || mass_opt.is_none_or(|m| m.inv() == 0.0);
#             let mass = mass_opt.map_or(0.0, |m| m.0);
#             let inertia = world.get::<MomentOfInertia>(entity).map_or(0.0, |i| i.0);
#             let restitution = world
#                 .get::<Restitution>(entity)
#                 .copied()
#                 .unwrap_or_default()
#                 .0;
#             let friction = world
#                 .get::<Friction>(entity)
#                 .copied()
#                 .unwrap_or_default();
#             let compliance = world
#                 .get::<Compliance>(entity)
#                 .copied()
#                 .unwrap_or_default()
#                 .0;
#
#             let color_rgba = world
#                 .get::<MeshMaterial2d<ColorMaterial>>(entity)
#                 .and_then(|mat_handle| {
#                     world
#                         .get_resource::<Assets<ColorMaterial>>()
#                         .and_then(|assets| assets.get(&mat_handle.0))
#                         .map(|mat| mat.color.to_srgba().to_f32_array())
#                 });
#
#             entity_list.push((
#                 entity,
#                 BodySnapshot {
#                     is_static,
#                     pos,
#                     prev_pos,
#                     rot,
#                     prev_rot,
#                     vel,
#                     pre_solve_vel,
#                     ang_vel,
#                     pre_solve_ang_vel,
#                     mass,
#                     inertia,
#                     restitution,
#                     friction,
#                     compliance,
#                     collider,
#                     color_rgba,
#                 },
#             ));
#         }
#
        entity_list.sort_by_key(|(e, _)| e.to_bits());

        let mut joints = Vec::new();
        {
            let mut j_query = world.query::<(&DistanceJoint, Option<&Compliance>)>();
            for (joint, comp) in j_query.iter(world) {
                let idx_a = entity_list.iter().position(|(e, _)| *e == joint.entity_a);
                let idx_b = entity_list.iter().position(|(e, _)| *e == joint.entity_b);
                if let (Some(body_a), Some(body_b)) = (idx_a, idx_b) {
                    joints.push(JointSnapshot {
                        body_a,
                        body_b,
                        local_anchor_a: joint.local_anchor_a,
                        local_anchor_b: joint.local_anchor_b,
                        rest_length: joint.rest_length,
                        damping: joint.damping,
                        lambda: joint.lambda,
                        compliance: comp.map_or(0.0, |c| c.0),
                    });
                }
            }
        }

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
            joints,
        }
    }

    pub fn restore(&self, world: &mut World) {
        // ... (Despawn old bodies & DistanceJoints; build spawned_entities table) ...
#         world.insert_resource(Gravity(self.gravity));
#         world.insert_resource(SubstepCount(self.substeps.max(1)));
#         if let Some(mut contacts) = world.get_resource_mut::<Contacts>() {
#             contacts.0.clear();
#         }
#
#         let to_despawn: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, Or<(
#                 With<Pos>,
#                 With<DistanceJoint>,
#                 With<CircleCollider>,
#                 With<BoxCollider>,
#                 With<Collider>,
#             )>>();
#             q.iter(world).collect()
#         };
#         for entity in to_despawn {
#             let _ = world.despawn(entity);
#         }
#
#         let has_render_assets = world.contains_resource::<Assets<Mesh>>()
#             && world.contains_resource::<Assets<ColorMaterial>>();
#
        let mut spawned_entities = Vec::with_capacity(self.bodies.len());

        for b in &self.bodies {
#             let mut entity_mut = if b.is_static {
#                 world.spawn((
#                     StaticBody,
#                     Pos(b.pos),
#                     b.rot,
#                     Restitution(b.restitution),
#                     b.friction,
#                     Compliance(b.compliance),
#                     Aabb::default(),
#                     Transform {
#                         translation: b.pos.extend(0.0),
#                         rotation: Quat::from(b.rot),
#                         ..default()
#                     },
#                 ))
#             } else {
#                 world.spawn((
#                     (
#                         DynamicBody,
#                         Pos(b.pos),
#                         PrevPos(b.prev_pos),
#                         b.rot,
#                         PrevRot(b.prev_rot),
#                         Vel(b.vel),
#                         PreSolveVel(b.pre_solve_vel),
#                     ),
#                     (
#                         AngVel(b.ang_vel),
#                         PreSolveAngVel(b.pre_solve_ang_vel),
#                         Mass(b.mass),
#                         MomentOfInertia(b.inertia),
#                         Restitution(b.restitution),
#                         b.friction,
#                         Compliance(b.compliance),
#                         Aabb::default(),
#                         Transform {
#                             translation: b.pos.extend(0.0),
#                             rotation: Quat::from(b.rot),
#                             ..default()
#                         },
#                     ),
#                 ))
#             };
#
#             match b.collider {
#                 Collider::Circle { radius } => {
#                     entity_mut.insert(CircleCollider::new(radius));
#                 }
#                 Collider::Box { size } => {
#                     entity_mut.insert(BoxCollider::from_size(size));
#                 }
#             }
#
            let entity = entity_mut.id();
            spawned_entities.push(entity);

#             if has_render_assets {
#                 let rgba = b.color_rgba.unwrap_or(if b.is_static {
#                     [0.28, 0.33, 0.42, 1.0]
#                 } else {
#                     [0.22, 0.74, 0.97, 1.0]
#                 });
#                 let mesh_handle = {
#                     let mut meshes = world.resource_mut::<Assets<Mesh>>();
#                     match b.collider {
#                         Collider::Circle { radius } => meshes.add(Circle::new(radius)),
#                         Collider::Box { size } => meshes.add(Rectangle::new(size.x, size.y)),
#                     }
#                 };
#                 let mat_handle = {
#                     let mut mats = world.resource_mut::<Assets<ColorMaterial>>();
#                     mats.add(Color::srgba(rgba[0], rgba[1], rgba[2], rgba[3]))
#                 };
#                 world
#                     .entity_mut(entity)
#                     .insert((Mesh2d(mesh_handle), MeshMaterial2d(mat_handle)));
#             }
#         }

        for j in &self.joints {
            if let (Some(&entity_a), Some(&entity_b)) = (
                spawned_entities.get(j.body_a),
                spawned_entities.get(j.body_b),
            ) {
                world.spawn((
                    DistanceJoint {
                        entity_a,
                        entity_b,
                        local_anchor_a: j.local_anchor_a,
                        local_anchor_b: j.local_anchor_b,
                        rest_length: j.rest_length,
                        damping: j.damping,
                        lambda: j.lambda,
                    },
                    Compliance(j.compliance),
                ));
            }
        }
#
#         let _ = world.run_system_cached(update_aabbs);
#         let _ = world.run_system_cached(sync_transforms);
#     }
#
#     pub fn to_json(&self) -> Result<String, serde_json::Error> {
#         serde_json::to_string_pretty(self)
#     }
#
#     pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
#         serde_json::from_str(json)
#     }
#
#     pub fn save_to_file(&self, path: impl AsRef<Path>) -> std::io::Result<()> {
#         let json = self
#             .to_json()
#             .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
#         std::fs::write(path, json)
#     }
#
#     pub fn load_from_file(path: impl AsRef<Path>) -> std::io::Result<Self> {
#         let json = std::fs::read_to_string(path)?;
#         Self::from_json(&json)
#             .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))
#     }
}
```

**📄 File: `my_xpbd/src/debug.rs` (update `fn draw_physics_gizmos` to render gold joint lines and anchor rings)**
<!-- @step file="src/debug.rs" action="replace_item" item="fn draw_physics_gizmos" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    // ... (Body query unchanged; add joints & positions queries; click 👁️ to expand) ...
#     bodies: Query<(
#         &Pos,
#         Option<&Rot>,
#         Option<&Vel>,
#         Option<&Aabb>,
#         Option<&StaticBody>,
#         Option<&Mass>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
#     )>,
    joints: Query<&DistanceJoint>,
    positions: Query<(&Pos, Option<&Rot>)>,
) {
    // ... (Chapter 6 collider, velocity & AABB gizmos unchanged; click 👁️ to expand) ...
#     for (pos, rot, vel, aabb, static_marker, mass, col, circle, rbox) in &bodies {
#         let Some(shape) = Collider::resolve(col, circle, rbox) else {
#             continue;
#         };
#         let r = rot.copied().unwrap_or(Rot::ZERO);
#         let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);
#
#         let outline_color: Color = if is_static {
#             SLATE_GRAY.into()
#         } else {
#             LIME.into()
#         };
#         let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));
#
#         if config.show_colliders {
#             match shape {
#                 Collider::Circle { radius } => {
#                     gizmos.circle_2d(iso, radius, outline_color);
#                     let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);
#                     gizmos.line_2d(pos.0, spoke, outline_color);
#                 }
#                 Collider::Box { size } => {
#                     gizmos.rect_2d(iso, size, outline_color);
#                 }
#             }
#         }
#
#         if config.show_com_axes && !is_static {
#             let axis_len = 0.22;
#             gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::X * axis_len), ORANGE_RED);
#             gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
#         }
#
#         if config.show_velocities
#             && !is_static
#             && let Some(v) = vel
#             && v.0.length_squared() > 1e-4
#         {
#             gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
#         }
#
#         if config.show_aabbs
#             && let Some(box_aabb) = aabb
#         {
#             let center = 0.5 * (box_aabb.min + box_aabb.max);
#             let size = box_aabb.max - box_aabb.min;
#             gizmos.rect_2d(
#                 Isometry2d::from_translation(center),
#                 size,
#                 Color::srgba(1.0, 0.85, 0.2, 0.35),
#             );
#         }
#     }
#
    if config.show_joints {
        for joint in &joints {
            if let (Ok((pa, ra)), Ok((pb, rb))) =
                (positions.get(joint.entity_a), positions.get(joint.entity_b))
            {
                let wa = pa.0 + ra.copied().unwrap_or(Rot::ZERO).rotate_vec(joint.local_anchor_a);
                let wb = pb.0 + rb.copied().unwrap_or(Rot::ZERO).rotate_vec(joint.local_anchor_b);
                gizmos.line_2d(wa, wb, GOLD);
                gizmos.circle_2d(Isometry2d::from_translation(wa), 0.06, GOLD);
                gizmos.circle_2d(Isometry2d::from_translation(wb), 0.06, GOLD);
            }
        }
    }

#     if config.show_contacts {
#         for c in &contacts.0 {
#             gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
#             gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
#         }
#     }
#
#     if let Some(cursor) = slingshot.cursor_world {
#         if let Some(start) = slingshot.left_drag_start {
#             gizmos.circle_2d(Isometry2d::from_translation(start), 0.35, AQUA);
#             gizmos.arrow_2d(start, start + (start - cursor), WHITE);
#         }
#         if let Some(start) = slingshot.right_drag_start {
#             gizmos.rect_2d(
#                 Isometry2d::from_translation(start),
#                 Vec2::new(0.75, 0.55),
#                 GOLD,
#             );
#             gizmos.arrow_2d(start, start + (start - cursor), GOLD);
#         }
#     }
}
```
````

---

## Step 3: Hand-Coding the Chain Pendulum & 7-Plank Suspension Bridge (`examples/part8_joints_compliance.rs`)

Create `examples/part8_joints_compliance.rs` to build a three-link `Compliance::RIGID` ($\alpha = 0$) chaotic pendulum on the left alongside a seven-plank `Compliance::from_stiffness(450.0)` suspension bridge spanning two static piers on the right, dropping two $2.4\,\text{kg}$ cargo spheres onto the deck (camera, material, and static pier setup lines are collapsed—click `👁️` to expand the full example):

**📄 File: `my_xpbd/examples/part8_joints_compliance.rs` (create chain-pendulum and 7-plank suspension-bridge capstone demo)**
<!-- @step file="examples/part8_joints_compliance.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
#         .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
#         .insert_resource(DebugGizmoConfig {
#             show_colliders: false,
#             show_velocities: false,
#             show_contacts: true,
#             show_com_axes: false,
#             show_aabbs: false,
#             show_joints: true,
#             ..default()
#         })
        .add_systems(Startup, setup)
        .run();
}

fn setup(
#     mut commands: Commands,
#     mut meshes: ResMut<Assets<Mesh>>,
#     mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // ... (Spawn 2D camera & anchor/pendulum/plank/weight color materials; click 👁️ to expand) ...
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.022,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
#     let anchor_mat = materials.add(Color::srgb(0.42, 0.48, 0.60));
#     let pendulum_mat = materials.add(Color::srgb(0.22, 0.80, 0.96));
#     let plank_mat = materials.add(Color::srgb(0.96, 0.66, 0.24));
#     let weight_mat = materials.add(Color::srgb(0.96, 0.38, 0.46));
#
#     let pivot_pos = Vec2::new(-6.2, 4.2);
#     let mut prev_entity = commands
#         .spawn((
#             StaticBody,
#             Pos(pivot_pos),
#             CircleCollider::new(0.22),
#             Mesh2d(meshes.add(Circle::new(0.22))),
#             MeshMaterial2d(anchor_mat.clone()),
#             Transform::from_translation(pivot_pos.extend(0.0)),
#         ))
#         .id();
#
    let link_len = 1.45;
#     let bob_mesh = meshes.add(Circle::new(0.28));
    for i in 1..=3 {
        let bob_pos = pivot_pos + Vec2::new(link_len * (i as f32), 0.0);
        let bob = commands
            .spawn((
#                 Mesh2d(bob_mesh.clone()),
#                 MeshMaterial2d(pendulum_mat.clone()),
                DynamicCircleBuilder::new(0.28)
#                     .pos(bob_pos)
#                     .mass(1.2)
#                     .restitution(0.4)
                    .build(),
            ))
            .id();

        commands.spawn((
            DistanceJoint::new(prev_entity, bob, link_len).with_damping(0.2),
            Compliance::RIGID,
        ));
        prev_entity = bob;
    }

#     let left_post_pos = Vec2::new(-1.8, 0.5);
#     let plank_count = 7usize;
#     let plank_size = Vec2::new(1.05, 0.28);
#     let gap = 0.18;
#     let step_x = plank_size.x + gap;
#     let right_post_pos = left_post_pos + Vec2::new((plank_count as f32 + 1.0) * step_x, 0.0);
#
    // ... (Spawn static left_post & right_post stone piers; click 👁️ to expand) ...
#     let post_mesh = meshes.add(Rectangle::new(0.5, 0.5));
#     let left_post = commands
#         .spawn((
#             Mesh2d(post_mesh.clone()),
#             MeshMaterial2d(anchor_mat.clone()),
#             StaticBoxBuilder::from_wh(0.5, 0.5)
#                 .pos(left_post_pos)
#                 .build(),
#         ))
#         .id();
#     let right_post = commands
#         .spawn((
#             Mesh2d(post_mesh),
#             MeshMaterial2d(anchor_mat),
#             StaticBoxBuilder::from_wh(0.5, 0.5)
#                 .pos(right_post_pos)
#                 .build(),
#         ))
#         .id();
#
#     let plank_mesh = meshes.add(Rectangle::new(plank_size.x, plank_size.y));
#     let half_w = plank_size.x * 0.5;
    let spring_compliance = Compliance::from_stiffness(450.0);

#     let mut prev_node = left_post;
#     let mut prev_right_anchor = Vec2::new(0.25, 0.0);
#
    for i in 0..plank_count {
        let p_pos = left_post_pos + Vec2::new(((i + 1) as f32) * step_x, 0.0);
        let plank = commands
            .spawn((
#                 Mesh2d(plank_mesh.clone()),
#                 MeshMaterial2d(plank_mat.clone()),
                DynamicBoxBuilder::new(plank_size)
#                     .pos(p_pos)
#                     .mass(0.9)
#                     .restitution(0.15)
#                     .friction_coeff(0.7)
                    .build(),
            ))
            .id();

        commands.spawn((
            DistanceJoint::new(prev_node, plank, gap)
                .with_anchors(prev_right_anchor, Vec2::new(-half_w, 0.0))
                .with_damping(2.5),
            spring_compliance,
        ));

        prev_node = plank;
        prev_right_anchor = Vec2::new(half_w, 0.0);
    }

    commands.spawn((
        DistanceJoint::new(prev_node, right_post, gap)
            .with_anchors(prev_right_anchor, Vec2::new(-0.25, 0.0))
            .with_damping(2.5),
        spring_compliance,
    ));

    // ... (Drop two 2.4 kg cargo spheres onto the bridge deck; click 👁️ to expand) ...
#     for (x, y, r) in [(2.2, 4.0, 0.42), (4.4, 5.4, 0.50)] {
#         commands.spawn((
#             Mesh2d(meshes.add(Circle::new(r))),
#             MeshMaterial2d(weight_mat.clone()),
#             DynamicCircleBuilder::new(r)
#                 .pos(Vec2::new(x, y))
#                 .mass(2.4)
#                 .restitution(0.25)
#                 .friction_coeff(0.6)
#                 .build(),
#         ));
#     }
}
```

Run our capstone demo:

```bash
cargo run --example part8_joints_compliance
```

Watch the three-link chain whip around inextensibly on the left while two $2.4\,\text{kg}$ cargo spheres drop onto the seven-plank suspension bridge—flexing the planks smoothly along a catenary curve, damping out bounce, and settling into equilibrium. Congratulations: you have hand-built a complete 2D XPBD rigid-body engine from `cargo new` all the way to compliant suspension bridges!

```admonish note title="Complete Chapter Code & Verification"
Typing through Steps 1–3 produces the exact standalone Chapter 8 capstone crate in the repository:
- **Standalone Chapter 8 Crate**: [**`chapters/ch08_compliance_joints`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch08_compliance_joints) (run `cargo run --example part8_joints_compliance` directly inside that folder)
- **Direct Source Links**: [`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch08_compliance_joints/src/solver.rs) · [`src/debug.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch08_compliance_joints/src/debug.rs) · [`examples/part8_joints_compliance.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch08_compliance_joints/examples/part8_joints_compliance.rs)
- **End-to-End Automated Book Replay & Headless Physics Verifier**: Run `python3 book/scripts/verify_chapters.py` from the repository root to replay every single code block from Chapter 0 through Chapter 8 across both `zh` and `en` and verify all headless physics invariants!
```

---

## Step 4: How Production Engines Do It — Soft Constraints, Multibodies, 10,000-Body Scaling & Ecosystem Guide

Now that every gear of our 1,500-line engine works in your own hands, let's see how industrial engines scale this exact foundation up to AAA worlds and robotics labs.

### 1. Soft Constraints Across Engines: XPBD $\alpha$ vs. Harmonic Oscillators `(Hz, ζ)`

Raw stiffness $k = 500\,\text{N/m}$ has one level-design catch: a $500\,\text{N/m}$ suspension tuned for a $10\,\text{kg}$ kart bottoms out $39.2\,\text{m}$ underground ($\Delta y = mg/k$) when pasted onto a $2{,}000\,\text{kg}$ truck! [Erin Catto](https://box2d.org/publications/)'s [**Box2D v2/v3**](https://box2d.org/) (`TGS Soft`), [**Rapier**](https://rapier.rs/) (`SpringParameters`), and [**Avian**](https://github.com/Jondolf/avian) expose two **mass-independent** harmonic-oscillator knobs instead: **Natural Frequency $f_{\text{Hz}}$** (`2 Hz` plush sedan, `10 Hz` taut sports car) and **Damping Ratio $\zeta$** ($\zeta = 1.0$ critical damping settles fastest with zero overshoot). With effective mass $m_{\text{eff}} = (w_a + w_b)^{-1}$ and $\omega_n = 2\pi f_{\text{Hz}}$, converting `(f_Hz, ζ)` into XPBD compliance $\alpha$ takes one line:
$$k = m_{\text{eff}} \omega_n^2 = \frac{(2\pi f_{\text{Hz}})^2}{w_a + w_b} \quad \Longrightarrow \quad \alpha = \frac{1}{k} = \frac{w_a + w_b}{(2\pi f_{\text{Hz}})^2}, \qquad c_{\text{damp}} = 2 \zeta m_{\text{eff}} \omega_n$$
For our $2\,\text{kg}, 500\,\text{N/m}$ worked example, $f_{\text{Hz}} = \frac{\sqrt{250}}{2\pi} \approx 2.516\,\text{Hz}$!

![Oscillation response curves comparing plain PBD stiffness drift against XPBD substep invariance](images/svg/xpbd-spring-response-curves.svg)

### 2. The Joint Zoo & Featherstone Reduced-Coordinate Multibodies

Every joint class in a commercial engine simply removes **Degrees of Freedom (DoF)** from a free 2D rigid body (3 DoF: $x, y, \theta$; 6 DoF in 3D):
- **Distance Joint (`DistanceJoint`)**: removes 1 DoF (fixes anchor distance $L_0$);
- **Revolute / Hinge Joint (wheels, ragdoll knees)**: pins two anchors together ($\mathbf{c}_b - \mathbf{c}_a = \mathbf{0}$), removing 2 DoF in 2D and leaving 1 rotational DoF (often paired with **Angle Limits** and **Motors**);
- **Prismatic / Slider Joint (pistons, elevators)**: locks relative angle and sideways drift, leaving 1 linear rail DoF;
- **Fixed / Weld Joint (breakable armor)**: locks all 3 DoF until $|\lambda| / h^2$ exceeds a break threshold.

Standard game solvers ([`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton), `Box2D`, `Jolt`, `Avian`) use **Maximal Coordinates**—storing full $(x, y, \theta)$ per link and pulling drifted hinges together iteratively—which handles closed loops (like our two-pier bridge!) naturally, though a $0.5\,\text{kg}$ robot wrist lifting a $500\,\text{kg}$ boulder can visibly stretch apart. Robotics and articulation solvers—[**MuJoCo**](https://mujoco.org/), [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX) (`PxArticulationReducedCoordinate`), [**Bullet**](https://github.com/bulletphysics/bullet3) (`btMultiBody`), and [**Rapier**](https://rapier.rs/) (`MultibodyJoint`)—use [**Roy Featherstone's Articulated-Body Algorithm (ABA)**](https://link.springer.com/book/10.1007/978-1-4899-7560-7) in **Reduced Coordinates**, storing *only* the **7 hinge angles $(q_1, \dots, q_7)$** of a 7-DOF arm in $O(N_{\text{links}})$ time so joint separation is mathematically zero at any mass ratio!

### 3. Scaling from 100 Bodies to 10,000 Bodies: Three Production Pillars

In `src/collision.rs`, `collect_collision_pairs` checks $\frac{N(N-1)}{2}$ pairs of **AABBs** (*Axis-Aligned Bounding Boxes*—non-rotated `[min, max]` rectangles): $4{,}950$ checks at $N = 100$, exploding to **$49{,}995{,}000$ checks per tick** at $N = 10{,}000$! Scaling to 10,000 bodies rests on three upgrades:

![XPBD compliance springs alongside a spatial hash broadphase grid](images/svg/xpbd-compliance-broadphase.svg)

1. **Spatial Broadphase (Spatial Hash & Dynamic BVH / SAP)**: Either bucket uniform bodies into a **Spatial Hash Grid**, or build a **Dynamic BVH** (*Bounding Volume Hierarchy*—a binary tree of nested fat bounding boxes pruning entire subtrees in $O(N \log N)$ and accelerating raycasts) or **SAP** (*Sweep and Prune*—sorted axis interval lists).
2. **Simulation Islands (`Sleeping`) & Graph-Colored SIMD**: Partition the contact/joint graph into connected **Islands**; tag islands resting for $0.5\,\text{s}$ as `Sleeping` to drop their solver cost to **zero** until touched. Solve separate awake islands across CPU cores, and partition large piles via **Graph Coloring** so independent contacts run 4–8 wide in **SIMD** (*Single Instruction, Multiple Data*) hardware vector registers without data races.
3. **Swept CCD (*Continuous Collision Detection* & TOI)**: Sweep fast $800\,\text{m/s}$ bullets along continuous segments $[\mathbf{p}_{\text{prev}}, \mathbf{p}]$ to find exact **Time of Impact ($\text{TOI} \in [0, 1]$)** or inject speculative contacts so thin walls never tunnel.

![World-space padded AABB envelopes around rotated shapes and two-stage Broadphase-to-Narrowphase pruning](images/svg/aabb-broadphase-pruning.svg)

```mermaid
flowchart TB
    subgraph Core["my_xpbd Core Pipeline (FixedUpdate + 12-Substep XPBD Loop)"]
        direction LR
        BP["Padded AABB<br/>collect_pairs"] --> INT["12× integrate<br/>Gravity & PrevPos"] --> POS["solve_pos + joints<br/>SAT / α̃ / Static Cone"] --> VVEL["update + solve_vel<br/>Kinetic μ_d + Bounce"] --> SYNC["sync_transforms<br/>Gizmos / Snapshots"]
    end
    subgraph Scale["10,000-Body Production Architecture (The Avian Path)"]
        direction LR
        S1["Broadphase O(N log N):<br/>Dynamic BVH / Grid"] --> S2["Solver Scale & Parallelism:<br/>Island Sleeping + SIMD"] --> S3["High-Speed Safety:<br/>Swept CCD & Raycasts"]
    end
    Core -. "Scaling from 100 to 10,000+ bodies" .-> Scale
```

### 4. From Johan Helsing to Avian & Choosing a Physics Engine in Practice

In early 2022, [**Johan Helsing**](https://johanhelsing.studio/) published his [`johanhelsing/bevy_xpbd`](https://johanhelsing.studio/posts/bevy-xpbd/) blog prototype; [**Joona Aalto**](https://joonaa.dev/) (`Jondolf`) grew that spark into a full 2D/3D Bevy ECS physics engine, blended in Box2D v3's **TGS Soft** (*Temporal Gauss-Seidel* substepped soft impulses), and rebranded the project into [**Avian**](https://github.com/Jondolf/avian) (`avian2d` / `avian3d`).

When picking an engine for your next project, use this field guide:

| Physics Engine | Language & Ecosystem | Core Solver Architecture | Standout Strengths | Best Project Fit |
| :--- | :--- | :--- | :--- | :--- |
| [**`Avian`**](https://github.com/Jondolf/avian) (`avian2d` / `avian3d`) | Pure Rust (Native [Bevy](https://bevyengine.org/) ECS) | Substepped TGS Soft / XPBD + [`Parry`](https://parry.rs/) geometry | Native Bevy components & schedules, spatial queries, sleeping islands & `Gizmos` | **Default top pick for 2D & 3D games built in Bevy** |
| [**`Rapier`**](https://rapier.rs/) (`rapier2d` / `rapier3d`) | Pure Rust (Bevy, Rust & WASM) | Sequential Impulse / TGS + Featherstone `MultibodyJoint` | `enhanced-determinism` delivers **bit-exact cross-platform** (`x86`/ARM/WASM) determinism | Cross-platform rollback multiplayer, browser physics games, reduced-coordinate Rust robotics |
| [**`Box2D v3`**](https://box2d.org/) | C17 (bindings everywhere) | Multi-core graph-colored SIMD + `TGS Soft` | 20-year 2D gold standard; handles thousands of stacked 2D bodies at blistering speed | Custom C/C++ 2D engines & commercial 2D games needing peak pile density |
| [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics) | C++17 ([Godot 4](https://godotengine.org/) default 3D) | Lock-free multi-core job graph + deterministic mode | Built for *Horizon Forbidden West*; scales across 16+ cores + [`JoltViewer`](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md) `.jor` telemetry | Large 3D open worlds, cross-play multiplayer action games, Godot 4 3D |
| [**`NVIDIA PhysX 5`**](https://github.com/NVIDIA-Omniverse/PhysX) | C++ / CUDA ([Unity](https://unity.com/) & [Unreal](https://www.unrealengine.com/)) | `TGS` rigid + Featherstone + **GPU XPBD** cloth/fluids | AAA feature breadth; GPU-accelerated cloth, soft bodies & million-particle fluids | Unreal / Unity 3D productions, heavy destruction & rigid-soft-fluid coupling |
| [**`MuJoCo`**](https://mujoco.org/) | C / Python (DeepMind) | Generalized Coordinates + convex 5D/6D friction cones | Zero joint stretch at any mass ratio, smooth differentiable contacts + rolling friction | **Robotics control, reinforcement learning (RL), biomechanics & manipulation** |
| **Custom XPBD** ([`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)) | Any language (~1,500 LOC) | Position projection + $\tilde{\alpha} = \alpha / h^2$ + substeps | Zero black boxes; trivial to hack custom gravity, portals, ropes & bespoke game rules | Mechanics-driven indie games, soft-body puzzlers, education & solver R&D |

```admonish info title="Where to Go Next"
1. **The Essential XPBD Papers & Tutorials**: [Macklin et al. (2016) *XPBD*](https://mmacklin.com/xpbd.pdf) ($\tilde{\alpha}$ derivation), [Macklin et al. (2019) *Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf) (why substepping beats single-step iterations), [Müller et al. (2020) *Detailed Rigid Body Simulation with XPBD*](https://matthias-research.github.io/pages/publications/PBDBodies.pdf) (rigid-body friction & joints), and [Matthias Müller's *Ten Minute Physics*](https://matthias-research.github.io/pages/tenMinutePhysics/).
2. **[Erin Catto's *Solver2D*](https://box2d.org/posts/2024/02/solver2d/) (Box2D v3 Notes)**: How modern substepped impulse solvers (`TGS Soft`) and XPBD converge on harmonic-oscillator soft constraints.
3. **Read [`avian2d`](https://github.com/Jondolf/avian) Source Code**: `Position`, `Rotation(cos, sin)`, `PreviousPosition`, and `SubstepSchedule` are the direct production descendants of what you typed with your own hands!
```

---

## Capstone Hands-On Challenges

1. **Test Substep Stiffness Invariance Live**:
   Compare `SubstepCount(4)` vs. `SubstepCount(24)` (a $6\times$ substep ratio!) in `examples/part8_joints_compliance.rs`, pressing `K` once the cargo balls settle to verify center-plank `pos.y` matches within millimeters—then delete `* inv_h2` from `alpha_tilde` in `solve_distance_joints` to witness classic PBD's substep stiffening firsthand!
2. **Code Breakable Suspension-Bridge Cables**:
   Read physical cable tension $F = |\text{joint.lambda}| / h^2$ (in Newtons!) inside `SubstepSet::SolvePositions` right after `solve_distance_joints` (before `UpdateVelocities` resets `lambda`) and despawn any joint exceeding `180.0 N`. Fling a heavy ball into mid-span with left-click drag and watch the bridge snap and swing from both stone piers!
3. **Upgrade `collect_collision_pairs` with a 50-Line Spatial Hash Grid**:
   Bucket each body's `Aabb` into a `HashMap<(i32, i32), Vec<usize>>` with `cell_size = 2.0` inside `src/collision.rs`, deduplicating pairs before `aabb_a.intersects(&aabb_b)`, and pour 2,000 marbles into Chapter 2's basin to measure the FPS jump!
