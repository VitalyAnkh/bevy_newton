# Static & Dynamic Coulomb Friction

<!-- toc -->

Open the `part6_debugging` sandbox we just built in Chapter 6, left-click fling a ball diagonally across the floor—or drop a crate onto the `-16°` angled wedge—and watch the lime-green `Gizmos` wireframes for two seconds. Something immediately feels off: the entire world behaves as if it were coated in industrial grease! Crates glide all the way down gentle slopes like curling stones, slightly off-center stacks drift sideways until they topple, and the **orientation spoke** inside every circle stays frozen horizontally—balls skid flat across the floor without ever picking up spin!

Why? Up through Chapter 6, our contact solver only pushes and bounces along the surface normal $\mathbf{n}$. Nothing resists sliding along the surface tangent $\mathbf{t}$. Without tangential friction, ramps cannot hold resting blocks still, and floors cannot tug on the bottom rim of a ball to apply rotational torque.

In [Part 7](https://johanhelsing.studio/posts/physics-07-friction) of [Johan Helsing](https://johanhelsing.studio/)'s [original 2022 tutorial series](https://johanhelsing.studio/posts/bevy-xpbd/), he began sketching an "infinite friction" model—unconditionally zeroing out tangential contact slip—before the draft ended midway. Infinite friction takes five lines of code, yet glues crates motionless even onto an $89^\circ$ cliff face. Following [Matthias Müller et al.'s 2020 rigid-body XPBD paper](https://matthias-research.github.io/pages/publications/PBDBodies.pdf), let's hand-code true **position-level static friction** and **velocity-level dynamic Coulomb friction** step by step.

### Chapter Build Roadmap & Directory Layout

Putting core physics first and builder/snapshot plumbing second, we will weave Coulomb friction into `my_xpbd` in four progressive steps:
1. **Step 1 — The Coulomb Friction Cone & `Friction` Component**: Build intuition for static breakaway vs. kinetic sliding, hand-code `Friction` + `Friction::combine` in `src/components.rs`, and require it on our rigid bodies.
2. **Step 2 — Position-Level Static Friction: Iterating from Infinite "Velcro" (`v1`) to Coulomb's Cone (`v2`)**: Create `src/friction.rs`, test an unconditional slip-zeroing `v1` prototype (watching it glue crates onto an $85^\circ$ cliff), then recover Chapter 1 & 5's discarded normal impulse `dl` to build zero-creep `solve_static_friction` (`v2`).
3. **Step 3 — Velocity-Level Dynamic Friction (`solve_dynamic_friction`, `v3`), Solver Wiring & Worked Check**: Fix the half-finished `v2` gap where broken-free blocks slide as fast as ice, wire both passes into `src/solver.rs`, sync `builders.rs` and `debug.rs`, and verify the numbers by hand on a $30^\circ$ ramp.
4. **Step 4 — Building the 3-Ramp Comparison Lab (`examples/part7_friction.rs`)**: Run icy ($\mu = 0.0$), brushed-metal ($\mu = 0.25$), and rubberized ($\mu = 0.80$ two-box angled stack) ramps side by side—and plant our final clue for Chapter 8's soft constraints!

By the end of this chapter, your `my_xpbd/` workspace tree will look like this:

```text
my_xpbd/
├── Cargo.toml                  # (unchanged from Chapter 6)
├── src/
│   ├── lib.rs                  # [MODIFIED] Export friction module & register Friction reflection
│   ├── components.rs           # [MODIFIED] Add Friction component & require it on rigid bodies
│   ├── rotation.rs             # (unchanged from Chapter 6)
│   ├── collision.rs            # (unchanged from Chapter 6)
│   ├── integrator.rs           # (unchanged from Chapter 6)
│   ├── friction.rs             # [NEW] Material-point rewind static & velocity dynamic friction
│   ├── solver.rs               # [MODIFIED] Add λ_n/λ_t on SolvedContact & wire two-stage friction
│   ├── builders.rs             # [MODIFIED] Add .friction() & .friction_coeff() builder methods
│   └── debug.rs                # [MODIFIED] Persist Friction in BodySnapshot & slingshot spawner
└── examples/
    ├── ball.rs .. part6_debugging.rs
    └── part7_friction.rs       # [NEW] Side-by-side Icy / Brushed-Metal / Rubber 3-ramp lab
```

![Coulomb friction comparison across icy, brushed-metal, and high-grip rubber ramps](images/ch07-coulomb-friction.png)

---

## Step 1: From Coulomb's Cone to Hand-Coding `Friction` (`src/components.rs`)

Put a magnifying glass up to the seam between two wooden planks and dry friction makes immediate physical sense: even sanded lumber is covered in microscopic jagged ridges. At rest, upper ridges settle deep into lower valleys and interlock; push hard enough to lift or snap past those peaks and the upper plank starts "surfing" across the ridge tips, dropping resistance from the static breakaway peak down to a lower kinetic sliding plateau.

Pressed together by normal force $F_n \ge 0$, two dry surfaces obey Coulomb's two bounds:
1. **Static regime (zero relative slip)**: Tangential resistance matches external shear up to $|F_t| \le \mu_s F_n$;
2. **Dynamic / kinetic regime (active sliding)**: Interlocking breaks, producing an opposing force $|F_t| = \mu_d F_n$ opposite to relative sliding velocity (typically $\mu_s \ge \mu_d$).

Plotting total contact reaction $\mathbf{F} = F_n \mathbf{n} + F_t \mathbf{t}$ forms a cone of half-angle $\arctan \mu_s$ around the contact normal—the **Coulomb Friction Cone**. XPBD gives us two natural advantages here: pinning static contacts directly in **position space** eliminates the slow downhill "creep" that plagues pure velocity-damping solvers, and our normal solver's Lagrange multiplier $\lambda_n$ already measures normal contact force for free!

![Coulomb friction cone and static vs. dynamic clamping geometry](images/svg/coulomb-friction-cone.svg)

Open `src/components.rs` and insert the `Friction` component and `Friction::combine` right below `impl Default for Restitution`:

**📄 File: `my_xpbd/src/components.rs` (insert `Friction` immediately below `impl Default for Restitution`)**
<!-- @step file="src/components.rs" action="insert_after_item" item="impl Default for Restitution" -->
```rust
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
```

Next, add `Friction` to the `#[require(...)]` attributes on `DynamicBody` and `StaticBody` further down in `src/components.rs` so every body defaults to $\mu_s = 0.5, \mu_d = 0.4$:

**📄 File: `my_xpbd/src/components.rs` (update `pub struct DynamicBody` to require `Friction`)**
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
    Aabb
)]
pub struct DynamicBody;
```

**📄 File: `my_xpbd/src/components.rs` (update `pub struct StaticBody` to require `Friction`)**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Aabb)]
pub struct StaticBody;
```

Friction belongs to a pair of touching surfaces, so `Friction::combine(a, b)` starts with a clean arithmetic average (we will compare ice-vs-rubber combine modes across commercial engines right after our demo runs). Thanks to [Bevy 0.20](https://bevyengine.org/)'s `#[require(Friction)]` auto-insertion, we can jump straight into the friction solver math without touching a single line of builder boilerplate yet!

---

## Step 2: Hand-Coding Position-Level Static Friction (`solve_static_friction` in `src/friction.rs`)

Static friction runs right inside `solve_positions` immediately after normal non-penetration: **measure how far the two touching material points slipped tangentially during this substep; if pulling them completely back together fits inside the static cone, undo that tangential slip right on the spot.**

### 1. Geometry Derivation: Rewinding Rotating Material Points to Find $\Delta \mathbf{p}_t$

For non-rotating particles, substep movement is just $(\mathbf{p}_a - \mathbf{p}_{a,\text{prev}}) - (\mathbf{p}_b - \mathbf{p}_{b,\text{prev}})$. For rotating rigid bodies, **zero center-of-mass motion does not mean zero contact slip**! Drop a rapidly spinning wheel straight onto asphalt: its center $\mathbf{p}_a = \mathbf{p}_{a,\text{prev}}$ has zero horizontal motion, yet its bottom rubber rim scrapes fiercely across the road.

How do we find where that exact speck of rubber sat at the beginning of the substep? Rewind in two quick steps:
1. Given current world lever arm $\mathbf{r}_a$ (from Body $A$'s center to the contact point) and current orientation $\mathbf{q}_a$ (`Rot`), un-rotate $\mathbf{r}_a$ back into Body $A$'s local frame via $\mathbf{q}_a^{-1}$:
   $$\mathbf{r}_{a,\text{local}} = \mathbf{q}_a^{-1} \mathbf{r}_a$$
2. Because a rigid body never deforms, that speck sat at the exact same local coordinates $\mathbf{r}_{a,\text{local}}$ at the start of the substep! Rotate it by pre-substep orientation $\mathbf{q}_{a,\text{prev}}$ (`PrevRot`) and add pre-substep center $\mathbf{p}_{a,\text{prev}}$ (`PrevPos`):
   $$\mathbf{c}_{a,\text{prev}} = \mathbf{p}_{a,\text{prev}} + \mathbf{q}_{a,\text{prev}} \mathbf{r}_{a,\text{local}}, \qquad \mathbf{c}_a = \mathbf{p}_a + \mathbf{r}_a$$

Rewinding Body $B$ the exact same way gives true relative contact displacement and tangential slip $\Delta \mathbf{p}_t$:
$$\Delta \mathbf{p} = (\mathbf{c}_a - \mathbf{c}_{a,\text{prev}}) - (\mathbf{c}_b - \mathbf{c}_{b,\text{prev}}), \qquad \Delta \mathbf{p}_t = \Delta \mathbf{p} - (\Delta \mathbf{p} \cdot \mathbf{n})\,\mathbf{n}$$

![Reconstructing material-point pre-substep positions and decomposing tangential slip](images/svg/ch07-material-point-slip.svg)

Whenever slip length $s = \|\Delta \mathbf{p}_t\| > 10^{-8}\,\text{m}$, define unit slip direction $\mathbf{t} = \Delta \mathbf{p}_t / s$. Pulling off-center anchors along $\mathbf{t}$ twists both bodies, giving generalized tangential inverse masses:
$$w_{a,t} = m_a^{-1} + I_a^{-1} (\mathbf{r}_a \times \mathbf{t})^2, \qquad w_{b,t} = m_b^{-1} + I_b^{-1} (\mathbf{r}_b \times \mathbf{t})^2$$

Zeroing out $s$ completely requires tangential multiplier $\Delta \lambda_t = \frac{s}{w_{a,t} + w_{b,t}}$.

### 2. First Attempt (`v1`): Unconditional Slip Pullback ("Infinite Velcro Friction")

Instead of jumping straight to the final formula, let's build intuition by writing the simplest prototype first—just like Johan Helsing's Part 7 draft. Create `src/friction.rs` with our three shared 2D rigid-body contact helpers (`cross_2d`, `contact_velocity`, `generalized_inverse_mass`) and the positional state slice `FrictionBodyPos`:

**📄 File: `my_xpbd/src/friction.rs` (create new file with 2D contact helpers and `FrictionBodyPos`)**
<!-- @step file="src/friction.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::rotation::Rot;

/// 2D scalar cross product `a × b = a_x b_y - a_y b_x`.
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// Velocity of a rigid body at contact lever arm `r = c - p`: `v_c = v + ω r⊥`.
#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

/// Generalized inverse mass of a 2D rigid body along unit direction `dir`:
/// `w_eff = m⁻¹ + I⁻¹ (r × dir)²`.
#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}

/// State slice of one body passed into static/dynamic friction helpers.
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyPos {
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}
```

Right below `FrictionBodyPos`, append **`solve_infinite_friction_v1`**, which unconditionally pulls every tangential slip back to zero:

**📄 File: `my_xpbd/src/friction.rs` (append first-attempt `solve_infinite_friction_v1` at the end of the file)**
<!-- @step file="src/friction.rs" action="append" -->
```rust
/// First attempt (v1): unconditionally zero out tangential slip (Johan's Part 7 "infinite friction" draft).
pub fn solve_infinite_friction_v1(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
) {
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);
    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);

    let delta_p = ((body_a.pos + r_a) - prev_contact_a) - ((body_b.pos + r_b) - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return;
    }

    let tangent = delta_p_tangent / slip_len;
    let w_sum = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent)
        + generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    if w_sum <= 1e-12 {
        return;
    }

    // Flaw: applies full pullback regardless of how tiny the normal contact pressure is!
    let impulse = (slip_len / w_sum) * tangent;
    body_a.pos -= body_a.inv_mass * impulse;
    body_b.pos += body_b.inv_mass * impulse;
    if body_a.inv_inertia > 0.0 {
        body_a.rot = body_a.rot.mul(Rot::from_angle(-body_a.inv_inertia * cross_2d(r_a, impulse))).normalize();
    }
    if body_b.inv_inertia > 0.0 {
        body_b.rot = body_b.rot.mul(Rot::from_angle(body_b.inv_inertia * cross_2d(r_b, impulse))).normalize();
    }
}
```

Open `src/lib.rs` to export `pub mod friction; pub use friction::*;` and register `.register_type::<Friction>()` inside `NewtonPlugin::build` (unchanged Chapter 6 reflection and schedule lines are collapsed; `v1` compiles cleanly right here with `cargo check`):

**📄 File: `my_xpbd/src/lib.rs` (export `friction` module and register `Friction` reflection)**
<!-- @step file="src/lib.rs" action="write" check="compile" -->
```rust
# use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};
#
# pub mod builders;
# pub mod collision;
# pub mod components;
pub mod debug;
pub mod friction;
# pub mod integrator;
# pub mod rotation;
# pub mod solver;
#
# pub use builders::*;
# pub use collision::*;
# pub use components::*;
pub use debug::*;
pub use friction::*;
# pub use integrator::*;
# pub use rotation::*;
# pub use solver::*;
#
# pub const DELTA_TIME: f32 = 1.0 / 60.0;
# pub const DEFAULT_SUBSTEPS: u32 = 12;
#
# #[derive(Debug, Default)]
# pub struct NewtonPlugin;
#
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        // ... (Chapter 6 reflection & schedule unchanged; register Friction; click 👁️ to expand) ...
#         app.register_type::<Pos>()
#             .register_type::<PrevPos>()
#             .register_type::<Rot>()
#             .register_type::<PrevRot>()
#             .register_type::<Vel>()
#             .register_type::<PreSolveVel>()
#             .register_type::<AngVel>()
#             .register_type::<PreSolveAngVel>()
#             .register_type::<Mass>()
#             .register_type::<MomentOfInertia>()
            .register_type::<Restitution>()
            .register_type::<Friction>()
#             .register_type::<CircleCollider>()
#             .register_type::<BoxCollider>()
#             .register_type::<Collider>()
#             .register_type::<Aabb>()
#             .register_type::<DynamicBody>()
#             .register_type::<StaticBody>()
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
#         let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
#         substep_schedule.set_build_settings(ScheduleBuildSettings::default());
#         substep_schedule.configure_sets(
#             (
#                 SubstepSet::Integrate,
#                 SubstepSet::SolvePositions,
#                 SubstepSet::UpdateVelocities,
#                 SubstepSet::SolveVelocities,
#             )
#                 .chain(),
#         );
#         substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
#         substep_schedule.add_systems(solve_positions.in_set(SubstepSet::SolvePositions));
#         substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
#         substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
#         app.add_schedule(substep_schedule);
#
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

Hook `solve_infinite_friction_v1` into `solve_positions` and test it: the good news is that crates finally stop sliding off our $-16^\circ$ wedge and rolling balls spin their green orientation spokes! **The bad news**: tilt that wedge to a nearly vertical **$-85^\circ$ cliff** and right-click drop a crate grazing the wall. As long as the crate touches the cliff with even $0.001\,\text{N}$ of normal contact, `v1` **glues the crate motionless in mid-air against an $85^\circ$ cliff face like industrial Velcro!**

### 3. Cross-Chapter Payoff & Refactor (`v2`): Recovering Discarded `dl` for Coulomb's Cone

Why did `v1` turn into Velcro? Because real static friction is bounded by normal pressure: $|F_t| \le \mu_s F_n$. Where do we get $F_n$ without running collision detection a second time?

**Look back at `solve_positions` from Chapters 1 and 5**—the answer has been sitting right under our fingers the entire time, thrown away at the end of every loop! Whenever we pushed two overlapping bodies apart along `normal`, we computed:

<!-- @step ignore -->
```rust
let dl = depth / (w_a + w_b);
let impulse = dl * normal;
```

Up through Chapter 6, we applied `dl * normal` and discarded `dl`. Yet in XPBD, that accumulated positional Lagrange multiplier $\lambda_n = \sum \text{dl}$ (units $\text{kg}\cdot\text{m} = \text{N}\cdot\text{s}^2$) relates to physical normal force via $F_n = \lambda_n / \Delta t_{\text{sub}}^2$! Multiply $|F_t| \le \mu_s F_n$ on both sides by $\Delta t_{\text{sub}}^2$ and timestep squared cancels out completely:
$$\Delta \lambda_t \le \mu_s \lambda_n$$

Zero extra collision math required! Refactor `solve_infinite_friction_v1` inside `src/friction.rs` into **`solve_static_friction` (`v2`)**—notice that the only structural change is accepting `max_static_impulse` ($\mu_s \lambda_n$) and gating the pullback behind **one `if` check**:

**📄 File: `my_xpbd/src/friction.rs` (replace `fn solve_infinite_friction_v1` with `pub fn solve_static_friction`)**
<!-- @step file="src/friction.rs" action="replace_item" item="fn solve_infinite_friction_v1" check="compile" -->
```rust
/// Apply XPBD position-level static friction for one contact point within a manifold's
/// remaining static friction budget `remaining_cone = μ_s * Λ_n - |Λ_t|` (Müller et al. 2020).
///
/// Returns the signed tangential Lagrange multiplier magnitude `Δλ_t` applied (`0.0` if kinetic
/// slip exceeded the static friction cone, in which case velocity-level dynamic friction takes over).
#[inline]
pub fn solve_static_friction(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    max_static_impulse: f32,
) -> f32 {
    if max_static_impulse <= 0.0 {
        return 0.0;
    }

    // Reconstruct where the current material contact points were at the start of the substep.
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);

    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let curr_contact_a = body_a.pos + r_a;

    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);
    let curr_contact_b = body_b.pos + r_b;

    let delta_p = (curr_contact_a - prev_contact_a) - (curr_contact_b - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return 0.0;
    }

    let tangent = delta_p_tangent / slip_len;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return 0.0;
    }

    let delta_lambda_t = slip_len / w_sum;

    // Coulomb static friction cone check: only lock position when within static threshold!
    if delta_lambda_t <= max_static_impulse {
        let impulse = delta_lambda_t * tangent;
        body_a.pos -= body_a.inv_mass * impulse;
        body_b.pos += body_b.inv_mass * impulse;

        if body_a.inv_inertia > 0.0 {
            let dtheta_a = -body_a.inv_inertia * cross_2d(r_a, impulse);
            body_a.rot = body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
        }
        if body_b.inv_inertia > 0.0 {
            let dtheta_b = body_b.inv_inertia * cross_2d(r_b, impulse);
            body_b.rot = body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
        }
        delta_lambda_t
    } else {
        0.0
    }
}
```

### Line-by-Line Walkthrough: Four Subtle Lines Inside `solve_static_friction`

Pause and trace the four trickiest lines in `solve_static_friction` so nothing stays opaque:

1. **`body_a.rot.inv().rotate_vec(r_a)` followed by `body_a.prev_rot.rotate_vec(local_ra)`**:
   Suppose a ball of radius $0.5\,\text{m}$ finishes the substep at $30^\circ$, touching the floor at world lever arm `r_a = (0, -0.5)`. Using `prev_pos + r_a` directly would pretend the ball did not rotate during the substep! Un-rotating by `rot.inv()` ($-30^\circ$) finds the body-fixed speck `local_ra`, and rotating by `prev_rot` (say $28^\circ$) converts that $2^\circ$ spin delta directly into horizontal rim arc-length $0.5 \times \Delta\theta$!
2. **Why `delta_p - delta_p.dot(normal) * normal` instead of `normal.perp()`?**
   Using `.perp()` forces you to track left-handed versus right-handed $90^\circ$ sign conventions; Gram-Schmidt vector subtraction **automatically points `delta_p_tangent` along Body $A$'s exact slip direction relative to Body $B$**, and generalizes verbatim to 3D!
3. **Why `-=` on `body_a` and `+=` on `body_b`?**
   Because `delta_p = move_a - move_b`, unit vector `tangent` points in the direction **$A$ slipped away from $B$**. Pulling $A$ back requires `-impulse` (and opposing angular twist `-cross_2d(r_a, impulse)`), while Newton's third law applies `+impulse` to $B$. Calling `.normalize()` inside both angular-update branches prevents floating-point drift off the unit circle over thousands of substeps.
4. **The critical `else { 0.0 }` — why not clamp to `max_static_impulse` in position space?**

```admonish warning title="Why Return 0.0 Instead of Clamping in Position Space When Static Friction Breaks?"
A tempting mistake is writing `let clamped = delta_lambda_t.min(max_static_impulse)` in `solve_positions` *and* also running dynamic friction in `solve_velocities`.

Trace what happens if you do both: right after `solve_positions`, `update_velocities` computes $\mathbf{v} = (\mathbf{p} - \mathbf{p}_{\text{prev}}) / h$. A partial position pullback of $\mu_s \lambda_n$ already deducts $\mu_s \lambda_n / h$ of velocity impulse! When `solve_velocities` then subtracts *another* $\mu_d \lambda_n / h$, the sliding crate suffers a double-counted friction coefficient of $\mu_s + \mu_d$!

Keeping position-level static lock all-or-nothing ([Müller et al. 2020](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)) keeps responsibilities clean: locked contacts get 100% zero-creep position pinning, while sliding contacts return `0.0` here and get decelerated purely by $\mu_d$ in Step 3.
```

Run `v2` by itself before moving on and watch what happens on screen: on the $85^\circ$ cliff, the Velcro bug is completely gone—the crate breaks free immediately! Yet on a moderately slick metal ramp ($25^\circ$ incline with $\mu_s = 0.25 < \tan 25^\circ \approx 0.466$), **once the crate breaks out of the static cone (`else { 0.0 }`), it races downhill at the exact same acceleration as a $\mu = 0.0$ frictionless ice block!**

That visual gap tells us exactly what is still missing: once static interlocking breaks, velocity-space kinetic friction has to take over. Let's add `v3` in Step 3!

---

## Step 3: Completing the Puzzle (`v3`) — Dynamic Friction (`solve_dynamic_friction`) & Wiring `src/solver.rs`

Whenever static friction breaks—or a fast box skids across a floor—the substep runs `update_velocities` and enters `solve_velocities`, where kinetic friction $\mu_d$ opposes tangential sliding speed.

### 1. Derive & Hand-Code `solve_dynamic_friction`

Evaluate relative tangential velocity at the contact anchors:
$$\mathbf{v}_{\text{rel}} = (\mathbf{v}_a + \omega_a \mathbf{r}_a^\perp) - (\mathbf{v}_b + \omega_b \mathbf{r}_b^\perp), \qquad \mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \mathbf{n})\,\mathbf{n}$$

Watch the unit conversion: our positional multiplier $\lambda_n = F_n h^2$ has units $\text{N}\cdot\text{s}^2$, whereas a velocity impulse $j_n = F_n h$ has units $\text{N}\cdot\text{s}$—so **normal velocity impulse is $j_n = \frac{\lambda_n}{h}$**! Coulomb caps kinetic impulse at $\mu_d \frac{\lambda_n}{h}$, while stopping tangential slip completely takes $\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}$. Taking `.min(...)` ensures friction never overshoots zero and flings a sliding box backward:
$$j_t = \min\!\left(\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}, \; \mu_d \frac{\lambda_n}{h}\right)$$

Append `FrictionBodyVel` and `solve_dynamic_friction` to the bottom of `src/friction.rs`:

**📄 File: `my_xpbd/src/friction.rs` (append `FrictionBodyVel` and `solve_dynamic_friction` at the end of the file)**
<!-- @step file="src/friction.rs" action="append" check="compile" -->
```rust
/// Velocity state slice of one body passed into dynamic friction helpers.
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyVel {
    pub vel: Vec2,
    pub ang_vel: f32,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

/// Apply XPBD velocity-level Coulomb dynamic friction bounded by `μ_d * (λ_n / sub_dt)`
/// and clamped so it never reverses tangential velocity or injects energy.
#[inline]
#[allow(clippy::too_many_arguments)]
pub fn solve_dynamic_friction(
    body_a: &mut FrictionBodyVel,
    body_b: &mut FrictionBodyVel,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    dynamic_coeff: f32,
    normal_lambda: f32,
    sub_dt: f32,
) {
    if dynamic_coeff <= 0.0 || normal_lambda <= 0.0 || sub_dt <= 0.0 {
        return;
    }

    let v_rel = contact_velocity(body_a.vel, body_a.ang_vel, r_a)
        - contact_velocity(body_b.vel, body_b.ang_vel, r_b);
    let v_tangent = v_rel - v_rel.dot(normal) * normal;
    let vt_speed = v_tangent.length();
    if vt_speed <= 1e-7 {
        return;
    }

    let tangent = v_tangent / vt_speed;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return;
    }

    let normal_vel_impulse = normal_lambda / sub_dt;
    let max_friction_impulse = dynamic_coeff * normal_vel_impulse;
    let stop_impulse = vt_speed / w_sum;
    let jt = stop_impulse.min(max_friction_impulse);

    let impulse = jt * tangent;
    body_a.vel -= body_a.inv_mass * impulse;
    body_b.vel += body_b.inv_mass * impulse;
    body_a.ang_vel -= body_a.inv_inertia * cross_2d(r_a, impulse);
    body_b.ang_vel += body_b.inv_inertia * cross_2d(r_b, impulse);
}
```

Trace the last two `ang_vel` lines on an unspun ball ($\omega_a = 0$) skidding rightward across a floor: `r_a = (0, -r)` and `tangent = (1, 0)` give `cross_2d(r_a, impulse) = r * jt > 0`, so `body_a.ang_vel -= ...` immediately spins the ball clockwise! Forward skid slows while spin accelerates until rim velocity matches center velocity (`vt_speed == 0`)—transitioning cleanly into pure rolling.

### 2. Upgrade `SolvedContact` & Wire Both Stages Into `src/solver.rs`

Open `src/solver.rs` to wire both friction passes into our substep pipeline:
1. Import `serde::{Deserialize, Serialize}` and `crate::friction::{ ... }` at the top of `src/solver.rs`, deleting the three moved helpers (`cross_2d`, `contact_velocity`, `generalized_inverse_mass`);
2. Upgrade Chapter 6's `SolvedContact` with `normal_lambda` and `tangent_lambda` so `solve_positions` passes normal contact load directly to `solve_velocities`;
3. Inside `solve_positions`, compute the normal-load-weighted contact centroid `weighted_lra` / `weighted_lrb` (so a symmetrically stacked flat crate receives static friction right through its center without asymmetric twist!) and call `solve_static_friction`;
4. Inside `solve_velocities`, pass total normal load `total_ln` and the load-weighted centroid into `solve_dynamic_friction` before running normal `Restitution` bounce.

Apply these updates in `src/solver.rs` (unchanged Chapter 5 normal projection and restitution lines are collapsed—click `👁️` to expand each full function):

**📄 File: `my_xpbd/src/solver.rs` (add `serde` import below `use bevy::...`)**
<!-- @step file="src/solver.rs" action="insert_after" anchor="use bevy::" -->
```rust
use serde::{Deserialize, Serialize};
```

**📄 File: `my_xpbd/src/solver.rs` (replace `use crate::{ ... };` at the top to import `crate::friction`)**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Friction, Gravity, Mass, MomentOfInertia,
        PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution,
        StaticBody, SubstepCount, SubstepDt, Vel,
    },
    friction::{
        FrictionBodyPos, FrictionBodyVel, contact_velocity, cross_2d, generalized_inverse_mass,
        solve_dynamic_friction, solve_static_friction,
    },
    rotation::{PrevRot, Rot},
};
```

Now delete the three old inline helper definitions (`cross_2d`, `contact_velocity`, and `generalized_inverse_mass`) from the top of `my_xpbd/src/solver.rs` since they now live in `src/friction.rs`:
<!-- @step file="src/solver.rs" action="delete_item" item="fn cross_2d" -->
<!-- @step file="src/solver.rs" action="delete_item" item="fn contact_velocity" -->
<!-- @step file="src/solver.rs" action="delete_item" item="fn generalized_inverse_mass" -->

**📄 File: `my_xpbd/src/solver.rs` (upgrade `pub struct SolvedContact` with `normal_lambda` and `tangent_lambda`)**
<!-- @step file="src/solver.rs" action="replace_item" item="struct SolvedContact" -->
```rust
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub point: Vec2,
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub normal: Vec2,
    pub penetration: f32,
    pub normal_lambda: f32,   // <-- Ch 07 NEW: save the normal multiplier we used to discard!
    pub tangent_lambda: f32,  // <-- Ch 07 NEW: track consumed static friction budget
}
```

**📄 File: `my_xpbd/src/solver.rs` (replace `pub fn solve_positions` with load-weighted centroid static friction)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        // ... (Query adds Option<&PrevPos>, Option<&PrevRot>, Option<&Friction>; click 👁️ to expand) ...
#         &mut Pos,
#         Option<&PrevPos>,
#         Option<&mut Rot>,
#         Option<&PrevRot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Friction>,
#         Option<&StaticBody>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        // ... (Narrowphase collision & inverse-mass checks unchanged; click 👁️ to expand) ...
#         if entity_a == entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
#             continue;
#         };
#         let Some(shape_a) = Collider::resolve(a.8, a.9, a.10) else {
#             continue;
#         };
#         let Some(shape_b) = Collider::resolve(b.8, b.9, b.10) else {
#             continue;
#         };
#
#         let rot_a_val = a.2.as_deref().copied().unwrap_or(Rot::ZERO);
#         let rot_b_val = b.2.as_deref().copied().unwrap_or(Rot::ZERO);
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.7, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.7, b.4, b.5, b.2.is_some());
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
        let combined_friction = Friction::combine(
            a.6.copied().unwrap_or_default(),
            b.6.copied().unwrap_or_default(),
        );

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
        for _ in 0..micro_passes {
            // ... (Chapter 5 Catto 1/2-point normal solve unchanged, accumulating point_normal_lambdas & total_normal_lambda) ...
#             if pt_count == 2 {
#                 let (lra0, lrb0, _) = local_anchors[0];
#                 let (lra1, lrb1, _) = local_anchors[1];
#                 let ra0 = f_body_a.rot.rotate_vec(lra0);
#                 let rb0 = f_body_b.rot.rotate_vec(lrb0);
#                 let ra1 = f_body_a.rot.rotate_vec(lra1);
#                 let rb1 = f_body_b.rot.rotate_vec(lrb1);
#
#                 let d0 = ((f_body_a.pos + ra0) - (f_body_b.pos + rb0)).dot(normal);
#                 let d1 = ((f_body_a.pos + ra1) - (f_body_b.pos + rb1)).dot(normal);
#
#                 let rn_a0 = cross_2d(ra0, normal);
#                 let rn_b0 = cross_2d(rb0, normal);
#                 let rn_a1 = cross_2d(ra1, normal);
#                 let rn_b1 = cross_2d(rb1, normal);
#
#                 let k00 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a0 * rn_a0
#                     + inv_inertia_b * rn_b0 * rn_b0;
#                 let k11 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a1 * rn_a1
#                     + inv_inertia_b * rn_b1 * rn_b1;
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
#             } else if pt_count == 1 {
#                 let (local_ra, local_rb, _) = local_anchors[0];
#                 let curr_ra = f_body_a.rot.rotate_vec(local_ra);
#                 let curr_rb = f_body_b.rot.rotate_vec(local_rb);
#                 let depth = ((f_body_a.pos + curr_ra) - (f_body_b.pos + curr_rb)).dot(normal);
#                 if depth > 0.0 {
#                     let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
#                     let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
#                     let denom = w_a + w_b;
#                     if denom > 1e-12 {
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

            if combined_friction.static_coeff > 0.0 && total_normal_lambda > 0.0 {
                let remaining_cone = (combined_friction.static_coeff * total_normal_lambda
                    - total_tangent_lambda)
                    .max(0.0);
                if remaining_cone > 0.0 {
                    let mut weighted_lra = Vec2::ZERO;
                    let mut weighted_lrb = Vec2::ZERO;
                    for (idx, &(lra, lrb, _)) in local_anchors.iter().enumerate() {
                        let w = point_normal_lambdas[idx] / total_normal_lambda;
                        weighted_lra += lra * w;
                        weighted_lrb += lrb * w;
                    }
                    let r_a_now = f_body_a.rot.rotate_vec(weighted_lra);
                    let r_b_now = f_body_b.rot.rotate_vec(weighted_lrb);
                    let applied = solve_static_friction(
                        &mut f_body_a,
                        &mut f_body_b,
                        r_a_now,
                        r_b_now,
                        normal,
                        remaining_cone,
                    );
#                     if applied > 0.0 {
#                         for (idx, ln) in point_normal_lambdas.iter().copied().enumerate() {
#                             point_tangent_lambdas[idx] += applied * (ln / total_normal_lambda);
#                         }
#                         total_tangent_lambda += applied;
#                     }
                }
            }
        }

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

            contacts.0.push(SolvedContact {
                entity_a,
                entity_b,
                point: world_pt,
                r_a: r_a_final,
                r_b: r_b_final,
                normal,
                penetration: init_depth,
                normal_lambda: point_normal_lambdas[idx],
                tangent_lambda: point_tangent_lambdas[idx],
            });
        }
#
#         a.0.0 = f_body_a.pos;
#         b.0.0 = f_body_b.pos;
#         if let Some(ref mut rot_a_comp) = a.2 {
#             **rot_a_comp = f_body_a.rot;
#         }
#         if let Some(ref mut rot_b_comp) = b.2 {
#             **rot_b_comp = f_body_b.rot;
#         }
    }
}
```

**📄 File: `my_xpbd/src/solver.rs` (replace `pub fn solve_velocities` to apply dynamic friction before restitution)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_velocities" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    mut bodies: Query<(
        // ... (Body velocity query adds Option<&Friction>; click 👁️ to expand) ...
#         Option<&mut Vel>,
#         Option<&PreSolveVel>,
#         Option<&mut AngVel>,
#         Option<&PreSolveAngVel>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Restitution>,
#         Option<&Friction>,
#         Option<&StaticBody>,
    )>,
) {
    // ... (Contact-pair grouping & velocity unwraps unchanged; click 👁️ to expand) ...
#     let h = sub_dt.0;
#     if h <= 0.0 {
#         return;
#     }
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
#             effective_inv_mass_inertia(a.8, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.8, b.4, b.5, b.2.is_some());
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

        let (total_ln, centroid_ra, centroid_rb) = if let Some(c2) = second {
            let sum_ln = (first.normal_lambda + c2.normal_lambda).max(1e-12);
            let w1 = first.normal_lambda / sum_ln;
            let w2 = c2.normal_lambda / sum_ln;
            (
                first.normal_lambda + c2.normal_lambda,
                first.r_a * w1 + c2.r_a * w2,
                first.r_b * w1 + c2.r_b * w2,
            )
        } else {
            (first.normal_lambda, first.r_a, first.r_b)
        };

        let combined_friction = Friction::combine(
            a.7.copied().unwrap_or_default(),
            b.7.copied().unwrap_or_default(),
        );
        if combined_friction.dynamic_coeff > 0.0 {
            let mut f_a = FrictionBodyVel {
                vel: vel_a,
                ang_vel: ang_vel_a,
                inv_mass: inv_mass_a,
                inv_inertia: inv_inertia_a,
            };
            let mut f_b = FrictionBodyVel {
                vel: vel_b,
                ang_vel: ang_vel_b,
                inv_mass: inv_mass_b,
                inv_inertia: inv_inertia_b,
            };
            solve_dynamic_friction(
                &mut f_a,
                &mut f_b,
                centroid_ra,
                centroid_rb,
                n,
                combined_friction.dynamic_coeff,
                total_ln,
                h,
            );
            vel_a = f_a.vel;
            ang_vel_a = f_a.ang_vel;
            vel_b = f_b.vel;
            ang_vel_b = f_b.ang_vel;
        }

        // ... (Followed by Chapter 5's normal Restitution bounce & velocity writeback; click 👁️ to expand) ...
#         let base_e = Restitution::combine(
#             a.6.copied().unwrap_or_default(),
#             b.6.copied().unwrap_or_default(),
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
}
```

### 3. Sync Builders & Snapshot Persistence (`src/builders.rs` & `src/debug.rs`)

Our two-stage friction solver already compiles cleanly! So our 3-ramp lab can chain `.friction_coeff(mu)` directly on builders—and `K` / `L` JSON snapshots preserve per-body friction—sync `Friction` into `src/builders.rs` and `src/debug.rs`:

````admonish note title="Syncing Friction Into src/builders.rs and src/debug.rs (Repetitive Boilerplate Collapsed)"
Open `src/builders.rs` and add `friction: Friction` plus `.friction(...)` and `.friction_coeff(mu)` methods across our bundles and builders (`StaticBoxBuilder` shown below as the representative pattern—click `👁️` to expand the full file):

**📄 File: `my_xpbd/src/builders.rs` (add `Friction` fields and `.friction_coeff(mu)` builder methods)**
<!-- @step file="src/builders.rs" action="write" -->
```rust
use std::f32::consts::PI;

use bevy::prelude::*;

use crate::{
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, DEFAULT_SUB_DT, DynamicBody, Friction, Mass,
        MomentOfInertia, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution, StaticBody, Vel,
    },
    rotation::{PrevRot, Rot},
};

// ... (ParticleBundle, DynamicBoxBundle, StaticBoxBundle & dynamic builders get identical friction fields/methods; click 👁️ to expand) ...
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
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# #[derive(Debug, Clone)]
# pub struct DynamicBoxBuilder {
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
# }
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
#     pub fn build(self) -> DynamicBoxBundle {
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
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# #[derive(Debug, Clone)]
pub struct StaticBoxBuilder {
    size: Vec2,
    pos: Vec2,
    rot: Rot,
    restitution: Restitution,
    friction: Friction,
}

impl StaticBoxBuilder {
    pub fn new(size: Vec2) -> Self {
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
    pub fn friction(mut self, friction: Friction) -> Self {
        self.friction = friction;
        self
    }

    pub fn friction_coeff(mut self, mu: f32) -> Self {
        self.friction = Friction::coefficient(mu);
        self
    }

    pub fn build(self) -> StaticBoxBundle {
        StaticBoxBundle {
            marker: StaticBody,
            pos: Pos(self.pos),
            rot: self.rot,
            collider: BoxCollider::from_size(self.size),
            restitution: self.restitution,
            friction: self.friction,
            aabb: Aabb::default(),
        }
    }
}
```

Next open Chapter 6's `src/debug.rs`, import `Friction`, and persist `friction` inside `BodySnapshot`, `PhysicsSnapshot`, and `debug_mouse_slingshot`:

**📄 File: `my_xpbd/src/debug.rs` (add `Friction` to `use crate::{ ... };`)**
<!-- @step file="src/debug.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    builders::{DynamicBoxBuilder, DynamicCircleBuilder},
    collision::update_aabbs,
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Collider, DynamicBody, Friction, Gravity, Mass,
        MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        Restitution, StaticBody, SubstepCount, Vel,
    },
    integrator::sync_transforms,
    rotation::{PrevRot, Rot},
    solver::Contacts,
};
```

**📄 File: `my_xpbd/src/debug.rs` (update `pub struct BodySnapshot` with 15th field `pub friction: Friction`)**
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
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}
```

**📄 File: `my_xpbd/src/debug.rs` (update `impl PhysicsSnapshot` to capture and restore `friction`)**
<!-- @step file="src/debug.rs" action="replace_item" item="impl PhysicsSnapshot" -->
```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
        // ... (Chapter 6 body pose/velocity/mass getters unchanged; click 👁️ to expand) ...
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
            let friction = world
                .get::<Friction>(entity)
                .copied()
                .unwrap_or_default();

#             let color_rgba = world
#                 .get::<MeshMaterial2d<ColorMaterial>>(entity)
#                 .and_then(|mat_handle| {
#                     world
#                         .get_resource::<Assets<ColorMaterial>>()
#                         .and_then(|assets| assets.get(&mat_handle.0))
#                         .map(|mat| mat.color.to_srgba().to_f32_array())
#                 });
#
            entity_list.push((
                entity,
                BodySnapshot {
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
                    friction,
#                     collider,
#                     color_rgba,
#                 },
#             ));
#         }
#
#         entity_list.sort_by_key(|(e, _)| e.to_bits());
#
#         Self {
#             gravity,
#             substeps,
#             bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
#         }
    }

    pub fn restore(&self, world: &mut World) {
        // ... (After despawning old bodies, re-insert b.friction on respawn; click 👁️ to expand) ...
#         world.insert_resource(Gravity(self.gravity));
#         world.insert_resource(SubstepCount(self.substeps.max(1)));
#         if let Some(mut contacts) = world.get_resource_mut::<Contacts>() {
#             contacts.0.clear();
#         }
#
#         let to_despawn: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, Or<(
#                 With<Pos>,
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
#         for b in &self.bodies {
#             let mut entity_mut = if b.is_static {
                world.spawn((
                    StaticBody,
                    Pos(b.pos),
                    b.rot,
                    Restitution(b.restitution),
                    b.friction,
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
                        AngVel(b.ang_vel),
                        PreSolveAngVel(b.pre_solve_ang_vel),
                        Mass(b.mass),
                        MomentOfInertia(b.inertia),
                        Restitution(b.restitution),
                        b.friction,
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
#             let entity = entity_mut.id();
#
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

**📄 File: `my_xpbd/src/debug.rs` (update `fn debug_mouse_slingshot` to set friction on spawned projectiles)**
<!-- @step file="src/debug.rs" action="replace_item" item="fn debug_mouse_slingshot" check="compile" -->
```rust
# #[allow(clippy::too_many_arguments)]
fn debug_mouse_slingshot(
    // ... (Cursor-to-world conversion unchanged; attach default friction to spawned projectiles; click 👁️ to expand) ...
#     mut commands: Commands,
#     config: Res<DebugGizmoConfig>,
#     mouse: Option<Res<ButtonInput<MouseButton>>>,
#     windows: Query<&Window>,
#     cameras: Query<(&Camera, &GlobalTransform)>,
#     mut meshes: Option<ResMut<Assets<Mesh>>>,
#     mut materials: Option<ResMut<Assets<ColorMaterial>>>,
#     mut slingshot: ResMut<SlingshotState>,
# ) {
#     if !config.enable_mouse_spawn {
#         return;
#     }
#     let (Some(mouse), Some(meshes), Some(materials)) = (mouse, meshes.as_mut(), materials.as_mut())
#     else {
#         return;
#     };
#     let (Ok(window), Ok((camera, cam_transform))) = (windows.single(), cameras.single()) else {
#         return;
#     };
#
#     let world_pos = window
#         .cursor_position()
#         .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
#     slingshot.cursor_world = world_pos;
#
#     let Some(pos) = world_pos else {
#         return;
#     };
#
#     if mouse.just_pressed(MouseButton::Left) {
#         slingshot.left_drag_start = Some(pos);
#     }
#     if mouse.just_released(MouseButton::Left)
#         && let Some(start) = slingshot.left_drag_start.take()
#     {
#         let launch_vel = (start - pos) * 3.5;
#         let radius = 0.35;
#         commands.spawn((
#             Mesh2d(meshes.add(Circle::new(radius))),
#             MeshMaterial2d(materials.add(Color::srgb(0.25, 0.82, 0.96))),
#             Transform::from_translation(start.extend(0.0)),
            DynamicCircleBuilder::new(radius)
                .pos(start)
                .vel(launch_vel)
                .restitution(0.55)
                .friction_coeff(0.45)
                .build(),
        ));
    }
#
#     if mouse.just_pressed(MouseButton::Right) {
#         slingshot.right_drag_start = Some(pos);
#     }
#     if mouse.just_released(MouseButton::Right)
#         && let Some(start) = slingshot.right_drag_start.take()
#     {
#         let launch_vel = (start - pos) * 3.5;
#         let size = Vec2::new(0.75, 0.55);
#         commands.spawn((
#             Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
#             MeshMaterial2d(materials.add(Color::srgb(0.98, 0.62, 0.24))),
#             Transform::from_translation(start.extend(0.0)),
            DynamicBoxBuilder::new(size)
                .pos(start)
                .rot(Rot::from_degrees(18.0))
                .vel(launch_vel)
                .ang_vel(1.5)
                .restitution(0.35)
                .friction_coeff(0.5)
                .build(),
        ));
    }
}
```
````

Here is how both stages cooperate across every substep:

```mermaid
flowchart TB
    subgraph PosStage["① Position-Space Pass (integrate -> solve_positions)"]
        direction LR
        A["integrate<br/>PrevPos / PrevRot"] --> B["Normal solve<br/>λ_n & r_a, r_b"]
        B --> D["Anchor slip<br/>Tangent Δp_t"]
        D --> E{"Δλ_t <= μ_s λ_n?"}
        E -- "Yes" --> F["Pull back Pos/Rot<br/>(zero-creep lock)"]
        E -- "No" --> G["Return 0.0<br/>(no double-count)"]
    end
    subgraph VelStage["② Velocity-Space Pass (update_velocities -> solve_velocities)"]
        direction LR
        H["update_velocities<br/>Derive Vel/AngVel"] --> I["Tangential<br/>speed v_t"]
        I --> J["Clamped kinetic j_t<br/>min(|v_t|/w_t, μ_d λ_n/h)"]
        J --> K["Restitution<br/>bounce"]
    end
    PosStage --> VelStage
```

---

### Worked Numerical Trace: $2\,\text{kg}$ Block vs. $2\,\text{kg}$ Ball on a $30^\circ$ Ramp

Trace one single substep ($h = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}$, $h^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$) through our new functions by hand:

![30° inclined ramp comparison: flat block static cone vs. rolling ball torque](images/svg/ch07-inclined-ramp-block-vs-ball.svg)

On a static $30^\circ$ ramp ($\sin 30^\circ = 0.5, \cos 30^\circ \approx 0.866025, \tan 30^\circ \approx 0.577350$) with outward normal $\mathbf{n} = (-0.5, 0.866025)$, downhill tangent $\mathbf{t}_{\text{down}} = (-0.866025, -0.5)$, and $\mathbf{g} = (0, -9.81)\,\text{m/s}^2$:

1. **$2\,\text{kg}$ Flat Block ($w = 0.5\,\text{kg}^{-1}$, released from rest)**:
   - `integrate` drops the block by $\Delta \mathbf{p}_{\text{grav}} = (0, -9.81 h^2) = (0, -1.89236 \times 10^{-5})\,\text{m}$;
   - Normal overlap $d = 9.81 \cos 30^\circ h^2 \approx 1.63883 \times 10^{-5}\,\text{m}$ gives normal multiplier $\lambda_n = \frac{d}{0.5} \approx 3.27767 \times 10^{-5}\,\text{kg}\cdot\text{m}$;
   - Downhill slip $s = 9.81 \sin 30^\circ h^2 \approx 9.46181 \times 10^{-6}\,\text{m}$ demands full-stick multiplier $\Delta \lambda_t = \frac{s}{0.5} \approx 1.89236 \times 10^{-5}\,\text{kg}\cdot\text{m}$. Their ratio is $\frac{\Delta \lambda_t}{\lambda_n} = 0.577350 = \tan 30^\circ$!
   - **Rubber ramp ($\mu_s = 0.7 > \tan 30^\circ$)**: Budget $\mu_s \lambda_n \approx 2.29437 \times 10^{-5} \ge \Delta \lambda_t$; `solve_static_friction` pulls the block completely back to start, yielding `0.000000 m/s`!
   - **Metal ramp ($\mu_s = \mu_d = 0.3 < \tan 30^\circ$)**: Static cone breaks and returns `0.0`; `update_velocities` derives $v_t = s / h = 6.81250 \times 10^{-3}\,\text{m/s}$; `solve_dynamic_friction` computes $j_n = \lambda_n / h \approx 2.35992 \times 10^{-2}\,\text{N}\cdot\text{s}$ and clamps $j_t = 0.3 j_n \approx 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$, reducing speed to $v_{t,\text{after}} = 3.27262 \times 10^{-3}\,\text{m/s}$ $\implies$ $a_{\text{eff}} = v_{t,\text{after}} / h = \mathbf{2.3563\,\text{m/s}^2}$, matching $g(\sin 30^\circ - 0.3\cos 30^\circ) = 2.3563\,\text{m/s}^2$ to four decimal places!
2. **Swap in a $2\,\text{kg}$, $r = 0.5\,\text{m}$ Solid Ball on that same $\mu_s = 0.3$ Metal Ramp**:
   - Disk inertia $I = \frac{1}{2} m r^2 = 0.25\,\text{kg}\cdot\text{m}^2$ ($I^{-1} = 4.0$) with $|\mathbf{r}_1 \times \mathbf{t}_{\text{down}}| = 0.5\,\text{m}$ triples tangential generalized inverse mass: $w_t = m^{-1} + I^{-1} r^2 = 0.5 + 4.0 \times 0.25 = \mathbf{1.5\,\text{kg}^{-1}}$!
   - Pure-rolling static demand drops by a factor of three to $\Delta \lambda_{t,\text{roll}} = \frac{s}{1.5} \approx 6.30787 \times 10^{-6}\,\text{kg}\cdot\text{m}$, whose ratio against $\lambda_n$ is $\frac{1}{3}\tan 30^\circ \approx \mathbf{0.19245} < 0.3$! While the flat block slides, the ball locks its bottom contact point inside the static cone and rolls cleanly downhill at $\frac{2}{3} g \sin 30^\circ = 3.2700\,\text{m/s}^2$!

---

## Step 4: Building the 3-Ramp Friction Lab (`examples/part7_friction.rs`)

Create `examples/part7_friction.rs` to spawn three parallel $-25^\circ$ ramps ($\tan 25^\circ \approx 0.466$) with $\mu = 0.0$ (ice), $0.25$ (metal), and $0.80$ (rubber with a two-box angled stack) (camera, mesh, and legend UI boilerplate are collapsed—click `👁️` to expand the full example):

**📄 File: `my_xpbd/examples/part7_friction.rs` (create side-by-side 3-ramp friction comparison lab)**
<!-- @step file="examples/part7_friction.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // ... (Spawn 2D orthographic camera; click 👁️ to expand) ...
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.022,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
    let slope_deg = -25.0f32;
    let rot = Rot::from_degrees(slope_deg);
#     let ramp_size = Vec2::new(11.0, 0.5);
#     let ramp_mesh = meshes.add(Rectangle::new(ramp_size.x, ramp_size.y));
#
    let lanes = [
#         (
#             3.6f32,
#             0.0f32,
#             Color::srgb(0.32, 0.68, 0.95),
#             Color::srgb(0.72, 0.90, 1.0),
#         ),
#         (
#             0.0f32,
#             0.25f32,
#             Color::srgb(0.45, 0.52, 0.62),
#             Color::srgb(0.98, 0.72, 0.24),
#         ),
#         (
#             -3.6f32,
#             0.80f32,
#             Color::srgb(0.28, 0.58, 0.42),
#             Color::srgb(0.96, 0.44, 0.36),
#         ),
#     ];

#     let normal = rot.rotate_vec(Vec2::Y);
#     let tangent = rot.rotate_vec(Vec2::X);
#     let block_size = Vec2::new(0.95, 0.55);
#     let block_mesh = meshes.add(Rectangle::new(block_size.x, block_size.y));
#
    for (center_y, mu, ramp_color, body_color) in lanes {
        let ramp_center = Vec2::new(-0.5, center_y);
        commands.spawn((
#             Mesh2d(ramp_mesh.clone()),
#             MeshMaterial2d(materials.add(ramp_color)),
#             Transform {
#                 translation: ramp_center.extend(0.0),
#                 rotation: Quat::from(rot),
#                 ..default()
#             },
            StaticBoxBuilder::new(ramp_size)
                .pos(ramp_center)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        ));

#         let block_pos =
#             ramp_center - tangent * 3.2 + normal * (ramp_size.y * 0.5 + block_size.y * 0.5);
#         let body_mat = materials.add(body_color);
        commands.spawn((
#             Mesh2d(block_mesh.clone()),
#             MeshMaterial2d(body_mat.clone()),
#             Transform {
#                 translation: block_pos.extend(0.0),
#                 rotation: Quat::from(rot),
#                 ..default()
#             },
            DynamicBoxBuilder::new(block_size)
                .pos(block_pos)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        ));

        if mu >= 0.7 {
#             let top_block_pos = block_pos + normal * block_size.y;
            commands.spawn((
#                 Mesh2d(block_mesh.clone()),
#                 MeshMaterial2d(body_mat),
#                 Transform {
#                     translation: top_block_pos.extend(0.0),
#                     rotation: Quat::from(rot),
#                     ..default()
#                 },
                DynamicBoxBuilder::new(block_size)
                    .pos(top_block_pos)
                    .rot(rot)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            ));
        } else {
#             let r = 0.3;
#             let ball_pos = ramp_center - tangent * 1.4 + normal * (ramp_size.y * 0.5 + r);
#             commands.spawn((
#                 Mesh2d(meshes.add(Circle::new(r))),
#                 MeshMaterial2d(body_mat),
#                 Transform::from_translation(ball_pos.extend(0.0)),
                DynamicCircleBuilder::new(r)
                    .pos(ball_pos)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            ));
        }
    }

    // ... (Top-left 3-ramp legend UI Text node collapsed; click 👁️ to expand) ...
#     commands.spawn((
#         Text::new(
#             "25 deg Inclined Ramps (tan 25 deg = 0.466)
#              Top:    mu = 0.00 (Icy — fast slide, zero ball spin)
#              Middle: mu = 0.25 (Metal — damped kinetic slide + rolling ball)
#              Bottom: mu = 0.80 (Rubber — static friction locks 2-box angled stack!)",
#         ),
#         TextFont {
#             font_size: FontSize::Px(15.0),
#             ..default()
#         },
#         Node {
#             position_type: PositionType::Absolute,
#             top: px(12),
#             left: px(12),
#             ..default()
#         },
#     ));
}
```

Run the lab:

```bash
cargo run --example part7_friction
```

All three regimes appear side by side on screen:
- **Top icy ramp ($\mu = 0.0$)**: Crate and ball zip down at $g \sin 25^\circ$; add `NewtonDebugPlugin` to `.add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))` and watch the ball's green spoke stay dead horizontal!
- **Middle metal ramp ($\mu = 0.25 < \tan 25^\circ$)**: The crate slides down under kinetic braking while rim torque spins the ball into brisk rolling.
- **Bottom rubber ramp ($\mu = 0.80 > \tan 25^\circ$)**: Static friction holds a **two-story angled crate stack** completely motionless with zero creep!

### Clue for Chapter 8: Why Is Everything Infinitely Rigid—and Where Is the "X" in XPBD?

Step back and look at what we have built across Chapters 1 through 7: broadphase AABBs, rotated polygon SAT manifolds, an interactive time-travel debugger, and full static + dynamic Coulomb friction. Yet notice a surprising secret: **we have been calling our engine XPBD for seven chapters, when in fact every single solver equation we have written so far is classic PBD (Position-Based Dynamics)—the "X" (eXtended) hasn't even entered the code yet!**

Every collision and contact in our world is still **infinitely stiff** ($\alpha = 0$). What if you want a wooden suspension bridge that sags realistically under a falling boulder, or a vehicle suspension spring calibrated to $k = 500\,\text{N/m}$? If you try the old PBD hack—"just multiply the positional correction by `0.1`"—switching a player's monitor or substep count from `12` to `24` magically makes your spring **twice as stiff**!

In Chapter 8, adding **one single physical compliance term $\tilde{\alpha} = \alpha / h^2$** to our Chapter 1/5 Lagrange multiplier formula will unify rigid links and calibrated Hookean springs into frame-rate-invariant **XPBD**!

```admonish note title="Complete Chapter Code & Verification"
Typing through Steps 1–4 produces the exact standalone Chapter 7 reference crate in the repository:
- **Standalone Chapter 7 Crate**: [**`chapters/ch07_friction`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch07_friction) (run `cargo run --example part7_friction` directly inside that folder)
- **Direct Source Links**: [`src/friction.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch07_friction/src/friction.rs) · [`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch07_friction/src/solver.rs) · [`examples/part7_friction.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch07_friction/examples/part7_friction.rs)
- **Full 8-Chapter Integrated Crate**: Top-level [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) crate.
```

---

## How Production Engines Do It: 3D Cones, Combine Rules, Warm-Started Anchors & Rolling Resistance

With our 2D Coulomb solver working, let's see how [**`Box2D`**](https://box2d.org/), [**`Rapier`**](https://rapier.rs/), [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics), [**`PhysX`**](https://github.com/NVIDIA-Omniverse/PhysX), and [**`MuJoCo`**](https://mujoco.org/) handle four real-world friction subtleties.

### 1. 3D Circular Cones vs. 4-Sided Friction Pyramids (`Bullet` & Early `PhysX`)
In 2D, tangent motion lies on a single line ($[-\mu F_n, +\mu F_n]$). On a 3D warehouse floor, a crate can slide in $360^\circ$ of horizontal directions, turning Coulomb's limit into a true circular cone $\sqrt{F_{t,1}^2 + F_{t,2}^2} \le \mu F_n$. Classic 3D engines ([**Bullet**](https://github.com/bulletphysics/bullet3) and early [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)) fed contacts into **Linear Complementarity Problem (LCP)** solvers—algebraic solvers restricted to flat linear inequalities that cannot express curved square-root circles. They approximated the cone with a **4-Sided Friction Pyramid** ($|F_{t,1}| \le \mu F_n$ and $|F_{t,2}| \le \mu F_n$ independently). Along a $45^\circ$ diagonal, the square's corner reaches $\sqrt{2}\,\mu F_n \approx 1.414\,\mu F_n$—giving drifting cars **$41\%$ extra diagonal grip** (**anisotropy**)! Modern iterative solvers ([**Jolt**](https://github.com/jrouwe/JoltPhysics), [**Rapier**](https://rapier.rs/), [**Avian3D**](https://github.com/Jondolf/avian)) use radial vector clamping ($\|\mathbf{j}_t\| \le \mu j_n$) just like our `solve_dynamic_friction`, keeping 3D sliding isotropic.

### 2. Wet Ice on Racing Rubber: Material Combine Rules
Drop wet ice ($\mu = 0.02$) onto sticky tire rubber ($\mu = 0.98$): arithmetic averaging `(0.02 + 0.98) / 2 = 0.50` makes wet ice stick to a $26^\circ$ slope! Because meltwater lubricates the whole boundary, commercial engines use two smarter strategies:
- **[Box2D](https://box2d.org/)'s geometric mean ($\mu = \sqrt{\mu_a \mu_b}$)**: preserves identical pairs ($\sqrt{0.6 \times 0.6} = 0.6$) while any zero-friction ice surface ($\mu_a = 0$) automatically drives $\sqrt{0 \times 0.98} = 0$!
- **Four-mode priority enums in [PhysX](https://github.com/NVIDIA-Omniverse/PhysX), [Unity](https://unity.com/), [Rapier](https://rapier.rs/), [Jolt](https://github.com/jrouwe/JoltPhysics) & [Avian](https://github.com/Jondolf/avian)**: colliders select `Average`, `Min` (essential for ice/oil), `Multiply`, or `Max` (sticky slime/Velcro), resolving mixed pairs via `Max > Multiply > Min > Average`.

### 3. How Velocity-Impulse Solvers (`Box2D`, `Rapier`, `Jolt`) Fight Slope Creep
How do velocity-only impulse solvers keep crates parked on hills without position-space static friction? [Erin Catto](https://box2d.org/publications/)'s **Persistent Contact Anchors + Warm-Started Tangential Impulses**: tagging contacts with geometric **Contact Feature IDs**, remembering initial touch anchors across frames, and warm-starting Frame $k$ with Frame $k-1$'s cached tangent impulse $\lambda_t$ while clamping the *running total* $|\lambda_t + \Delta j_t| \le \mu j_n$—acting like a stiff micro-spring tethered to the initial anchor. That trades cross-frame Feature-ID cache complexity for 1-step resting stability, whereas XPBD locks slopes statelessly from `(Pos, PrevPos)`.

### 4. Why an Ideal Rigid Sphere Rolls Forever on Flat Ground: Rolling Resistance
Roll a bowling ball across an **infinite horizontal rubber floor** ($\mu_s = 1.0$): once forward speed slows to match spin ($v = \omega r$ at $\frac{5}{7} v_0$), **bottom contact slip velocity hits exact zero ($v_t = 0$)**! With zero tangential gravity on level ground, Coulomb friction drops to $F_t = 0$ and every pure rigid-body engine (`Box2D`, `Rapier`, `PhysX`, [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)) rolls the ball forever! Real balls stop because slight contact-patch compression shifts normal pressure $F_n$ ahead of center by $e_{\text{roll}}$, creating opposing **rolling resistance torque** $\tau_{\text{roll}} = -e_{\text{roll}} F_n$. Engines model this either cheaply via global **`AngularDamping`** ($\omega \leftarrow \frac{\omega}{1 + c h}$, braking forward roll via static coupling) or accurately via normal-load-gated contact rolling torque in [**`MuJoCo`**](https://mujoco.org/) and [**`Bullet`**](https://github.com/bulletphysics/bullet3) (`m_rollingFriction`) (applied only when $\lambda_n > 0$ so mid-air frisbees keep spinning).

---

## Hands-On Experiments

1. **Measure the Critical Angle of Repose**:
   Attach `NewtonDebugPlugin` in `examples/part7_friction.rs` and set `mu = 0.57735` ($\approx \tan 30^\circ$) on one lane. Compare `slope_deg = -29.8` vs. `-30.2` while single-stepping with `Space` + `S` to watch the exact static-to-kinetic breakaway!
2. **Galileo's Ramp Race — Frictionless Block vs. Rolling Sphere**:
   Race a crate on a frictionless $25^\circ$ ramp ($\mu = 0$) against a solid ball on a grippy $25^\circ$ ramp ($\mu = 0.5$). Verify why the sliding block wins using $g \sin 25^\circ$ versus $\frac{2}{3} g \sin 25^\circ$.
3. **Lateral Nudge Tower Test**:
   Stack 8 boxes on a flat floor (with `NewtonDebugPlugin` attached) and flick a small ball sideways into box #4 using **left-click drag**. Contrast `Friction::ZERO` against `Friction::new(0.7, 0.5)` to see Coulomb shear carry upper boxes together instead of slipping apart.
