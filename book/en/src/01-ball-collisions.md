# Ball Collisions & the Core XPBD Loop

<!-- toc -->

![Strobe View of Elastic Two-Ball Collision](images/ch01-elastic-balls.png)

Picture two billiard balls rolling head-on across a frictionless table: a heavy $2\,\text{kg}$ ball from the left and a lighter $1\,\text{kg}$ ball from the right. No walls, no spin, and no surface friction yet. Getting just those two circles to collide cleanly inside a 60 Hz discrete loop forces us to answer three concrete engineering questions right away:

1. If positions—not forces—are our primary simulation state, how do we give a body initial velocity and accelerate it under gravity?
2. When a predicted step leaves two balls overlapping by $0.3\,\text{m}$, how much of that overlap should the $2\,\text{kg}$ ball yield versus the $1\,\text{kg}$ ball—and what happens if two balls spawn on the exact same pixel with zero distance between their centers?
3. Once we push overlapping balls back to tangency, they stop passing through each other—yet they stick like wet clay instead of bouncing. Why must elastic restitution run in a separate velocity pass, and why does it break unless we snapshot velocity into `PreSolveVel` *before* touching positions?

Answering those three questions gives us the complete four-stage XPBD substep pipeline: **`integrate` $\to$ `solve_positions` $\to$ `update_velocities` $\to$ `solve_velocities`**.

---

## Particles, Degrees of Freedom & Fixing Your Timestep

Before writing a single Rust struct, let's build clear intuition for two universal concepts shared by every physics engine ever written: **Degrees of Freedom** and the **Fixed-Timestep Accumulator**.

### 1. Point Masses vs. Rigid Bodies: Counting Degrees of Freedom (DoF)

Physics textbooks distinguish between a **point mass (particle)** and a **rigid body**. Under the hood, the difference comes down to **Degrees of Freedom (DoF)**—*how many independent numbers do you need to completely pin down an object's pose in space?*

- **2D Point Mass / Particle (2 DoF)**: cares only about where its center sits on the plane—two numbers $(x, y)$. Even when we give our ball a nonzero radius $r = 0.5\,\text{m}$ so circles bump into one another, as long as surfaces are frictionless (like smooth billiard balls with no spin transfer), rotating a circle changes nothing about its silhouette or collisions. Dynamically, it behaves purely as a **2-DoF** translational particle!
- **2D Rigid Body (3 DoF)**: once a body has flat edges and corners (crates in Chapter 04) or surface grip that spins it up (rolling balls in Chapter 07), tracking $(x, y)$ is no longer enough—we add orientation angle $\theta$, giving **3 DoF** $(x, y, \theta)$.
- **3D Rigid Body (6 DoF)**: in 3D engines (`Jolt`, `PhysX`, `Rapier3D`, `Avian3D`), bodies move along three axes $(x, y, z)$ and rotate around three axes (roll, pitch, yaw), totaling **6 DoF**.

Starting with 2-DoF circular particles is a classic engine-building trick: we get time integration, mass-weighted overlap pushout, and momentum reflection completely right first, and when Chapter 05 adds the 3rd rotational DoF ($\theta$), every formula extends cleanly rather than needing a rewrite.

### 2. Why Physics Must Never Use Variable Render `delta_time` (*Fix Your Timestep!*)

Almost every programmer writing their first game loop writes `vel.y -= 9.81 * dt; pos += vel * dt;` inside the per-frame render callback using variable frame duration `dt = time.delta_secs()`.

It looks harmless—and quietly breaks games in three ways made famous by Glenn Fiedler's landmark article *Fix Your Timestep!*:

1. **Framerate-dependent jump heights**: discrete Euler integration approximates continuous gravity curves with stair-steps. A player on a 144 Hz monitor ($\Delta t \approx 6.94\,\text{ms}$) takes fine steps; a player on a laptop dipping to 30 FPS ($\Delta t \approx 33.3\,\text{ms}$) takes coarse steps. Pressing the exact same jump button produces measurably different peak heights and landing spots—a ledge reachable at 144 FPS can become impossible at 30 FPS!
2. **Window-drag & hitch explosions**: if the player drags the window title bar or an asset load stalls rendering for `0.5 seconds`, the next render frame hands physics `dt = 0.5`. A ball moving at $10\,\text{m/s}$ teleports $5\,\text{m}$ in a single step—straight through walls—while stiff springs and joints detonate instantly.
3. **Broken determinism & replays**: render durations fluctuate every frame (`16.41 ms`, `16.89 ms`, `15.97 ms`). Feeding fluctuating floats into a contact solver guarantees that playing back the exact same inputs twice produces diverging outcomes.

Every serious engine solves this with the **Fixed-Timestep Accumulator** pattern: treat the renderer as a *producer* of elapsed real time and the physics solver as a *consumer* that only drinks time in identical fixed-size cups (`FIXED_DT`, say $\frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$):

- Each render frame pours real elapsed time into a bucket: `accumulator += frame_dt` (clamping `frame_dt` to a ceiling such as `250 ms` so a severe lag spike never triggers an endless catch-up loop—the dreaded **"Spiral of Death"**).
- While `accumulator >= FIXED_DT`, drain one exact cup (`accumulator -= FIXED_DT`) and step the physics world forward by `FIXED_DT`. A slow `35 ms` frame runs 2 physics ticks; a fast `6.9 ms` frame on a 144 Hz display runs 0 physics ticks and renders immediately.
- Whatever fractional remainder stays in the bucket ($\alpha = \text{accumulator} / \text{FIXED\_DT} \in [0, 1)$) can optionally blend $\operatorname{lerp}(\mathbf{x}_{\text{prev}}, \mathbf{x}_{\text{curr}}, \alpha)$ for silky visual motion at any monitor refresh rate.

Look across commercial engines and you will find this exact accumulator everywhere:

- **Unity**: variable `Update()` vs. fixed **`FixedUpdate()`** (`Time.fixedDeltaTime`, default `0.02 s` / 50 Hz);
- **Godot**: variable `_process(delta)` vs. fixed **`_physics_process(delta)`** (default 60 Hz);
- **Unreal Engine (Chaos)**: **Physics Sub-stepping** and dedicated **Async Physics Tick** fixed-rate simulation;
- **Bevy `0.20`**: variable `Update` vs. built-in **`FixedUpdate`** backed by `Time<Fixed>`—Bevy's core manages the accumulator, spiral-of-death cap, and `overstep_fraction()` ($\alpha$) automatically, and `NewtonPlugin` configures it to 60 Hz with `.insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))`.

![Variable-Framerate Trajectory Drift vs. the Universal Fixed-Timestep Accumulator](images/svg/ch01-fixed-vs-variable-timestep.svg)

---

## Representing a Particle with Flat ECS Components

Before writing solver systems, we need clean components for a circular particle.

A tempting shortcut in Bevy is to skip custom position components altogether and mutate `Transform.translation` directly. In `bevy_newton`, we deliberately keep physics positions in a dedicated 2D newtype `Pos(pub Vec2)` and copy them out to `Transform` once at the end of each fixed tick. Two practical reasons drive this split:

- **Cache density and 2D type safety**: Bevy's `Transform` stores a 3D `Vec3` translation, a `Quat` rotation, and a `Vec3` scale—40 bytes per entity. A 2D particle center needs 8 bytes. Keeping inner substep queries on `Vec2` avoids hauling unused Z coordinates and 3D quaternions through CPU caches twelve times per frame, and makes accidental Z-axis drift impossible.
- **Decoupling physics rate from monitor refresh rate**: physics demands a fixed timestep (`60 Hz`) for deterministic behavior, whereas rendering might run at `144 Hz` or uncapped. Keeping `Pos` and `PrevPos` independent of `Transform` lets rendering systems interpolate display transforms smoothly without corrupting solver state.

Here are the core particle components and resources from `src/components.rs`:

```rust
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

/// World-space 2D center-of-mass position (in meters).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Pos(pub Vec2);

/// Position at the start of the current XPBD substep, used to derive [`Vel`] and tangential slip.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevPos(pub Vec2);

/// Linear 2D velocity (in `m/s`).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Vel(pub Vec2);

/// Predicted linear velocity captured immediately before `solve_positions`, used by restitution.
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PreSolveVel(pub Vec2);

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

/// Global gravity acceleration resource (defaults to Earth gravity `-9.81 m/s²`).
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}
```

Notice two small design choices that pay off immediately:

First, `Mass::inv(self)` exposes **inverse mass** $w = 1 / m$ directly and maps non-positive or non-finite mass to `0.0`. Constraint solvers almost never multiply by mass; they weight corrections by inverse mass. Defining immovable bodies via $w = 0$ avoids `1.0 / f32::INFINITY` edge cases and eliminates division from inner loops.

Second, physics offers no universal closed-form law for combining two arbitrary materials' restitution values—open-source engines typically pick arithmetic mean, `min`, or `max`. `Restitution::combine` uses the arithmetic average $e = \frac{1}{2}(e_a + e_b)$, matching Johan Helsing's original formulation and making it easy to pair a bouncy ball with a deadened floor.

To keep entity spawning concise, `bevy_newton` pairs Bevy `0.20` **Required Components** (`#[require(Transform, Visibility, Pos, PrevPos, Vel, PreSolveVel, Mass, Restitution, ...)]` on `DynamicBody`) with `DynamicCircleBuilder` and `ParticleBundle::new_with_pos_and_vel(pos, vel)`.

---

## Semi-Implicit Euler Prediction & Implicit Velocity Derivation

Now let's put particles in motion over a step duration $h$ (stored in `Res<SubstepDt>`; with 1 substep $h = \Delta t = \frac{1}{60}\,\text{s}$, and with the default 12 substeps $h = \frac{1}{720}\,\text{s}$—writing the math in terms of $h$ means zero throwaway code when Chapter 03 cranks up substepping).

![Position Prediction and Implicit Velocity Update](images/svg/verlet-position-update.svg)

In empty space with external gravity $\mathbf{g}$, semi-implicit Euler first advances velocity by $\mathbf{g} h$, then uses that new velocity to predict a tentative position $\tilde{\mathbf{x}}$:

$$
\begin{aligned}
\mathbf{x}_{\text{prev}} &\leftarrow \mathbf{x} \\
\mathbf{v}_{\text{pred}} &\leftarrow \mathbf{v} + \mathbf{g} h \\
\tilde{\mathbf{x}} &\leftarrow \mathbf{x}_{\text{prev}} + \mathbf{v}_{\text{pred}} h
\end{aligned}
$$

Why record $\mathbf{x}_{\text{prev}}$ (`PrevPos`) before advancing $\mathbf{x}$?

Because $\tilde{\mathbf{x}}$ is an **unconstrained prediction**—it pretends no other objects exist in the world. Moments later, `solve_positions` inspects every contact constraint and shifts any overlapping body by a positional correction $\Delta \mathbf{x}$, landing it at $\mathbf{x}_{\text{solved}} = \tilde{\mathbf{x}} + \Delta \mathbf{x}$.

The instant a constraint shifts $\mathbf{x}$, $\mathbf{v}_{\text{pred}}$ is stale—the body did not actually travel along $\mathbf{v}_{\text{pred}}$! XPBD reconciles velocity with reality in one line during `update_velocities`, dividing the net displacement actually traveled during step $h$ by $h$:

$$
\mathbf{v} = \frac{\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}}{h} = \frac{(\mathbf{x}_{\text{prev}} + \mathbf{v}_{\text{pred}} h + \Delta \mathbf{x}) - \mathbf{x}_{\text{prev}}}{h} = \mathbf{v}_{\text{pred}} + \frac{\Delta \mathbf{x}}{h}
$$

Look at what $\mathbf{v}_{\text{pred}} + \frac{\Delta \mathbf{x}}{h}$ gives us automatically:

- In freefall with zero collisions ($\Delta \mathbf{x} = \mathbf{0}$), $\mathbf{v}$ equals $\mathbf{v}_{\text{pred}}$ bit-for-bit, reproducing standard semi-implicit Euler trajectories.
- When a floor pushes a falling ball upward by $\Delta y = +0.01\,\text{m}$, $\frac{\Delta y}{h}$ injects the exact upward velocity impulse needed to arrest the downward penetration—without ever computing a contact spring force!

In `src/integrator.rs`, `integrate`, `update_velocities`, and `sync_transforms` map straight onto Bevy queries (shown here focused on linear motion; Chapter 05 activates the optional rotational tuple):

```rust
/// Substep Step 1 (`SubstepSet::Integrate`):
/// Saves `PrevPos`, integrates external gravity over `sub_dt`, predicts `Pos`, and caches `PreSolveVel`.
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    mut bodies: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, Option<&mut PreSolveVel>, &Mass),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for (mut pos, mut prev_pos, mut vel, pre_solve_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;

        if let Some(mut pre_vel) = pre_solve_vel {
            pre_vel.0 = vel.0;
        }
    }
}

/// Substep Step 3 (`SubstepSet::UpdateVelocities`):
/// Derives implicit velocity from constraint-projected positions: `v = (p - p_prev) / sub_dt`.
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<(&Pos, &PrevPos, &mut Vel, &Mass), Without<StaticBody>>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h = 1.0 / h;

    for (pos, prev_pos, mut vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) * inv_h;
    }
}

/// Post-substep transform synchronization (`PhysicsSet::SyncTransforms`):
/// Copies 2D physics `Pos` and `Rot` onto Bevy's 3D `Transform` while preserving `translation.z`.
pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
    for (mut transform, pos, rot) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
        if let Some(r) = rot {
            transform.rotation = Quat::from(*r);
        }
    }
}
```

### Explicit Velocity (`Box2D` / `Rapier`) vs. Implicit Position-Difference Velocity (`Verlet` / `XPBD`)

Pause on `vel.0 = (pos.0 - prev_pos.0) * inv_h;`—that single line captures the practical trade-off between impulse engines and position-based engines:

- **Velocity-first engines (`Box2D`, `Rapier`, `Jolt`)**: `Vel` is the primary source of truth. Each tick integrates forces into `Vel`, runs ~8–10 impulse solver passes mutating `Vel`, and **only at the very end advances `pos += vel * dt`**. Gameplay code giving a character a dash jump simply writes `body.vel.y = 8.0`; the downside is that any leftover velocity error drifts positions into floors over time.
- **Position-first engines (Verlet / XPBD in `Avian` & `bevy_newton`)**: constraints move `Pos` directly first, and `update_velocities` **overwrites** `Vel` with `(Pos - PrevPos) / h`. That wipes out positional drift by construction, while asking two things of the engine author:
  1. **Snapshot `PreSolveVel` before projecting positions**: because position projection overwrites `Vel`, elastic bounce would lose the true incoming impact speed unless we cache `PreSolveVel` at the end of `integrate`.
  2. **Keep `Vel` ergonomic for gameplay code**: pure textbook Verlet omits `Vel` altogether, forcing gameplay scripts to awkwardly edit `prev_pos = pos - new_vel * h` whenever they want to launch a projectile. Because `bevy_newton`'s `integrate` starts each substep from explicit `Vel` (`prev_pos = pos; vel += g * h; pos += vel * h`) and our builders/bundles (`DynamicCircleBuilder`, `ParticleBundle::new_with_pos_and_vel`) initialize `Vel`, `PreSolveVel`, and `PrevPos` together, gameplay systems running between frames can read and write `Vel` directly—just like in `Box2D` or `Rapier`!

---

## Deriving the Circle-Circle Non-Penetration Constraint

Now for `solve_positions`: given Circle $A$ (center $\mathbf{p}_a$, radius $r_a$, mass $m_a$) and Circle $B$ (center $\mathbf{p}_b$, radius $r_b$, mass $m_b$), how do we detect overlap and project both centers back to legal positions?

![Circle-Circle Penetration Depth, Normal, and Inverse-Mass Corrections](images/svg/circle-circle-penetration.svg)

### 1. Penetration Depth, Normal Sign Convention, and Coincident Centers

Define the center-to-center vector from $A$ to $B$:

$$
\mathbf{ab} = \mathbf{p}_b - \mathbf{p}_a
$$

Two circles touch externally when $\|\mathbf{ab}\| = r_a + r_b$. Whenever $\|\mathbf{ab}\| < r_a + r_b$, they overlap by a positive **penetration depth**:

$$
d = (r_a + r_b) - \|\mathbf{ab}\| > 0
$$

In code, always test squared lengths first: `ab.length_squared() >= combined_radius * combined_radius`. Most candidate pairs in a scene are separated; rejecting them before calling `.sqrt()` avoids unnecessary square roots and lets us reuse the single `dist = dist_sq.sqrt()` both for `depth` and for the **unit contact normal**:

$$
\mathbf{n} = \frac{\mathbf{ab}}{\|\mathbf{ab}\|} = \frac{\mathbf{p}_b - \mathbf{p}_a}{\|\mathbf{p}_b - \mathbf{p}_a\|}
$$

Throughout `bevy_newton` and every chapter of this book, we enforce one strict sign convention: **contact normal $\mathbf{n}$ always points from Body $A$ toward Body $B$**. Resolving penetration therefore always shifts Body $A$ along $-\mathbf{n}$ and Body $B$ along $+\mathbf{n}$.

```admonish warning title="Edge Case Trap: Coincident Centers (dist_sq == 0)"
What happens if gameplay code spawns two balls at the exact same `(0.0, 0.0)` coordinate? Then `ab = (0.0, 0.0)` and `dist = 0.0`. Dividing `ab / dist` or calling unguarded normalization yields `(NaN, NaN)`. Worse yet, floating-point `NaN` never panics in Rust—it silently poisons `Pos`, `Vel`, and Bevy's `Transform`, causing both sprites to vanish from the screen forever!

In `src/collision.rs`, `collide_circle_circle` guards against `dist_sq <= 1e-12` and falls back to a deterministic `+Y` separating axis (`Vec2::Y` with depth `r_a + r_b`), separating stacked spawns cleanly without a single `NaN`.
```

![Standard Circle-Circle Normal vs. Coincident-Center (dist_sq == 0) Deterministic Fallback](images/svg/ch01-coincident-center-guard.svg)

Here is the exact narrowphase function in `src/collision.rs`:

```rust
/// Narrowphase Circle A vs. Circle B collision test.
///
/// Safely handles coincident centers (`pos_a == pos_b`) without division-by-zero or `NaN`.
pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<ContactManifold> {
    let ab = pos_b - pos_a;
    let combined_radius = radius_a + radius_b;
    let dist_sq = ab.length_squared();
    if dist_sq >= combined_radius * combined_radius {
        return None;
    }

    let (normal, penetration, point) = if dist_sq > 1e-12 {
        let dist = dist_sq.sqrt();
        let n = ab / dist;
        let depth = combined_radius - dist;
        let pt = pos_a + n * (radius_a - 0.5 * depth);
        (n, depth, pt)
    } else {
        // Coincident centers: pick deterministic +Y separating axis.
        (Vec2::Y, combined_radius, pos_a)
    };

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - pos_a,
            r_b: point - pos_b,
            penetration,
        }],
    })
}
```

### 2. Weighting Position Corrections by Inverse Mass

Pushing each circle back by half the overlap ($\pm 0.5 d \mathbf{n}$) works when both balls weigh the same, and looks comical the moment a $100\,\text{kg}$ cannonball strikes a $0.1\,\text{kg}$ ping-pong ball.

By conservation of momentum under equal and opposite internal contact forces, positional shifts over the same step must scale inversely with mass—that is, proportionally to each body's **inverse mass** $w_i = 1 / m_i$:

$$
m_a \Delta \mathbf{p}_a + m_b \Delta \mathbf{p}_b = \mathbf{0} \implies \Delta \mathbf{p}_a = -w_a \Delta \lambda_n \mathbf{n}, \quad \Delta \mathbf{p}_b = +w_b \Delta \lambda_n \mathbf{n}
$$

Requiring the net separation $(\Delta \mathbf{p}_b - \Delta \mathbf{p}_a) \cdot \mathbf{n}$ to equal the full overlap $d$ determines the scalar Lagrange multiplier $\Delta \lambda_n$:

$$
(w_a + w_b) \Delta \lambda_n = d \implies \Delta \lambda_n = \frac{d}{w_a + w_b}
$$

Substituting $\Delta \lambda_n$ back yields the foundational XPBD hard-contact projection equations:

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

Check the limits: equal masses give $\frac{1}{2}$ each; an immovable wall in Chapter 02 ($w_b = 0$) gives $\frac{w_a}{w_a + 0} = 1$ and $\frac{0}{w_a + 0} = 0$, shifting the ball by the entire depth $d$ while leaving the wall untouched.

In Bevy `0.20`, mutating two entities from the same query requires zero `unsafe` blocks thanks to `get_many_mut`:

```rust
let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
    continue;
};
// For rigid particle contacts (alpha = 0, no rotation: w_a = inv_mass_a, w_b = inv_mass_b)
let delta_lambda_n = depth / (inv_mass_a + inv_mass_b);
let impulse = delta_lambda_n * normal;

// In solver.rs's query tuple, `a.0` and `b.0` are each entity's `&mut Pos`
a.0.0 -= inv_mass_a * impulse;
b.0.0 += inv_mass_b * impulse;
```

---

## Separating `solve_positions` from `solve_velocities`: Restitution & `PreSolveVel`

If you stop coding right after `solve_positions` and `update_velocities`, colliding balls stop overlapping—and immediately thud together like lumps of wet dough instead of bouncing apart.

Why? Because `solve_positions` only knows geometry: it pushes overlapping circles until they touch tangentially, knowing nothing about whether those circles are steel bearings ($e = 0.9$) or putty ($e = 0.0$). Elastic bounce belongs in **`solve_velocities`**, executed right after `update_velocities`.

Implementing `solve_velocities` exposes two subtle traps that trip up almost every first-time XPBD implementation:

1. **Trap 1: You cannot re-run collision detection inside `solve_velocities`.**
   `solve_positions` *just* pushed every colliding pair out of overlap so that $\|\mathbf{p}_b - \mathbf{p}_a\| = r_a + r_b$. Running `collide_circle_circle` again in `solve_velocities` sees `dist_sq == combined_radius * combined_radius`, returns `None`, and skips every collision! `solve_positions` must record every resolved contact (`SolvedContact`, storing `entity_a`, `entity_b`, `normal`, and contact offsets) into `ResMut<Contacts>` for `solve_velocities` to iterate over.
2. **Trap 2: `update_velocities` overwrites the incoming impact velocity.**
   Newton's law of restitution defines post-collision separation speed as $e$ times the **pre-collision** closing speed. By the time `solve_velocities` runs, `Vel` holds the post-projection velocity $(\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}) / h$, not the true incoming speed! That is why `integrate` snapshots `PreSolveVel` right before `solve_positions` modifies `Pos`.

![Why Restitution Requires Caching PreSolveVel Before Position Projection](images/svg/restitution-presolve-vel.svg)

```mermaid
flowchart LR
    Int["① integrate<br/>Predict Pos<br/>save PreSolveVel"] --> SPos["② solve_positions<br/>Project overlap<br/>push Contacts"]
    SPos --> UVel["③ update_velocities<br/>(Pos - PrevPos) / h"]
    Int -. "Pre-impact Vel" .-> SVel
    SPos -. "Contacts & normal n" .-> SVel
    UVel --> SVel["④ solve_velocities<br/>Restitution impulse<br/>from PreSolveVel"]
```

### Deriving the Restitution Velocity Impulse

Let's derive the exact velocity update in `src/solver.rs`.

With $\mathbf{n}$ pointing $A \to B$, define relative velocity $\mathbf{v}_{\text{rel}} = \mathbf{v}_a - \mathbf{v}_b$ and project onto $\mathbf{n}$:

- **Pre-solve normal closing speed**: $v_{n,\text{pre}} = (\mathbf{v}_{a,\text{pre}} - \mathbf{v}_{b,\text{pre}}) \cdot \mathbf{n}$. Here $v_{n,\text{pre}} > 0$ means $A$ and $B$ were approaching before contact projection; $v_{n,\text{pre}} \le 0$ means they were already separating.
- **Current post-projection normal speed**: $v_n = (\mathbf{v}_a - \mathbf{v}_b) \cdot \mathbf{n}$.

For combined restitution $e = \frac{1}{2}(e_a + e_b)$, approaching bodies ($v_{n,\text{pre}} > 0$) should leave the collision separating along $-\mathbf{n}$ at speed $e \, v_{n,\text{pre}}$:

$$
v_{n,\text{target}} = \begin{cases}
-e \, v_{n,\text{pre}}, & \text{if } v_{n,\text{pre}} > 0 \\
0, & \text{otherwise}
\end{cases}
$$

The required normal velocity change is clamped to be non-positive so a contact never exerts an attractive "glue" pull if de-penetration already separated the pair faster than $v_{n,\text{target}}$:

$$
\Delta v_n = \min\big(v_{n,\text{target}} - v_n,\; 0\big)
$$

Weighting the velocity impulse $\mathbf{J}_v = \frac{\Delta v_n}{w_a + w_b}\mathbf{n}$ by inverse mass updates both velocities while conserving linear momentum:

$$
\mathbf{v}_a' = \mathbf{v}_a + w_a \mathbf{J}_v = \mathbf{v}_a + \frac{w_a}{w_a + w_b} \Delta v_n \mathbf{n}
$$

$$
\mathbf{v}_b' = \mathbf{v}_b - w_b \mathbf{J}_v = \mathbf{v}_b - \frac{w_b}{w_a + w_b} \Delta v_n \mathbf{n}
$$

Verify momentum conservation directly:

$$
m_a (\mathbf{v}_a' - \mathbf{v}_a) + m_b (\mathbf{v}_b' - \mathbf{v}_b) = m_a w_a \mathbf{J}_v - m_b w_b \mathbf{J}_v = \mathbf{J}_v - \mathbf{J}_v = \mathbf{0}
$$

### How Real Engines Stop Forever-Vibrating Balls: Resting Bounce Thresholds

Drop a bouncy rubber ball ($e = 0.8$) onto a floor in the real world: each bounce shrinks until the ball settles to a dead stop. Drop that same ball into a naive physics engine with no velocity cutoff, and **it never stops vibrating—jittering microscopically on the floor forever!**

Look at why: even when a ball is already resting flush on the floor, `integrate` kicks off the very next step by adding one step's worth of downward gravity velocity $\Delta v = |\mathbf{g}| h$ ($\approx 0.1635\,\text{m/s}$ at a raw 60 Hz step). If `solve_velocities` treats that tiny gravity nudge as a real impact and reflects it upward at $0.8 \times 0.1635 \approx +0.13\,\text{m/s}$, the ball buzzes up and down forever and can never enter a sleeping state.

Every production engine suppresses micro-jitter with a **Resting Bounce Threshold**: whenever pre-impact closing speed falls below a cutoff, the solver forces $e = 0$ so the contact settles cleanly. Compare the two ways real engines pick that cutoff:

- **Fixed world-speed cutoff (`Box2D` / `Rapier` / `PhysX`)**: **`Box2D`** sets `b2_velocityThreshold = 1.0 m/s` by default (**`Rapier`** likewise defaults `restitution_velocity_threshold` to `1.0 m/s`, and **NVIDIA `PhysX`** sets `bounceThresholdVelocity = 2.0 m/s`). Those generous `1–2 m/s` cutoffs keep 60 Hz stacks calm, with one notable quirk: a billiard ball rolling gently into a cushion at `0.5 m/s` gets clamped to $e = 0$ and sticks dead unless you lower the engine threshold manually!
- **Gravity- and substep-scaled cutoff (`Müller et al. 2020` / `bevy_newton`)**: with 12 substeps ($h = \frac{1}{720}\,\text{s}$), a single substep of Earth gravity adds only $9.81 / 720 \approx 0.0136\,\text{m/s}$. Following Müller et al. (2020, Eq. 30), `src/solver.rs` scales the threshold directly to twice one substep's gravity increment:

```admonish tip title="Adaptive Resting Micro-Bounce Cutoff: bounce_threshold = 2.0 * |g| * h"
In `src/solver.rs`, `let bounce_threshold = 2.0 * gravity.0.length() * h;` zeroes out `e` whenever `|pre_normal_vel| <= bounce_threshold`. This adaptive rule gives us two wins at once:
1. Under Earth gravity at 12 substeps, the threshold is just $\approx 0.027\,\text{m/s}$—nearly 40× finer than a fixed `1.0 m/s` cutoff, so gentle `0.15 m/s` settling bounces still look crisp before locking dead still;
2. In zero-gravity space or top-down billiards (`Gravity(Vec2::ZERO)`), `bounce_threshold` automatically drops to `0.0`, preserving exact elastic reflections even at tiny creeping speeds with zero manual tuning!
```

---

## Worked Numerical Example: Tracing Two Unequal Balls Through Every Stage

Let's trace real numbers through all four stages by hand so nothing remains abstract.

Consider a zero-gravity table ($\mathbf{g} = \mathbf{0}$) where two balls of radius $r_1 = r_2 = 0.5\,\text{m}$ travel head-on along the $x$-axis ($y = 0$):

- **Ball 1 (Heavy, Left)**: $m_1 = 2.0\,\text{kg}$, $r_1 = 0.5\,\text{m}$; starts the step at $x_{1,\text{prev}} = -0.4\,\text{m}$ moving right at $u_1 = +4.0\,\text{m/s}$.
- **Ball 2 (Light, Right)**: $m_2 = 1.0\,\text{kg}$, $r_2 = 0.5\,\text{m}$; starts the step at $x_{2,\text{prev}} = +0.9\,\text{m}$ moving left at $u_2 = -2.0\,\text{m/s}$.

Before the step starts, their centers sit $0.9 - (-0.4) = 1.3\,\text{m}$ apart—leaving a $0.3\,\text{m}$ air gap between their $0.5\,\text{m}$ radii. Take an illustrative step duration $h = 0.1\,\text{s}$ so every intermediate fraction stays exact. Before impact, total momentum and kinetic energy are:

$$
p_{\text{before}} = m_1 u_1 + m_2 u_2 = 2.0(4.0) + 1.0(-2.0) = +6.0\,\text{kg}\cdot\text{m/s}
$$

$$
E_{k,\text{before}} = \frac{1}{2}(2.0)(4.0)^2 + \frac{1}{2}(1.0)(-2.0)^2 = 16.0 + 2.0 = 18.0\,\text{J}
$$

Now step through the solver one stage at a time:

### Stage 1: `integrate` (Prediction & Snapshot)

`PrevPos` stores $(-0.4, +0.9)$, `PreSolveVel` caches $u_1 = +4.0\,\text{m/s}$ and $u_2 = -2.0\,\text{m/s}$, and `Pos` advances by $u_i h$:

$$
x_1 = -0.4 + 4.0 \times 0.1 = 0.0\,\text{m}
$$

$$
x_2 = +0.9 + (-2.0) \times 0.1 = +0.7\,\text{m}
$$

Ball 1 sits at $x_1 = 0\,\text{m}$ and Ball 2 sits at $x_2 = 0.7\,\text{m}$.

### Stage 2: `solve_positions` (Inverse-Mass Overlap Projection)

1. **Overlap geometry**: $ab = x_2 - x_1 = 0.7\,\text{m} < r_1 + r_2 = 1.0\,\text{m}$. Penetration depth and unit normal ($1 \to 2$) are:

$$
d = 1.0 - 0.7 = 0.3\,\text{m}, \qquad n = +1.0
$$

2. **Inverse-mass weights**:

$$
w_1 = \frac{1}{2.0} = 0.5\,\text{kg}^{-1}, \qquad w_2 = \frac{1}{1.0} = 1.0\,\text{kg}^{-1}, \qquad w_1 + w_2 = 1.5\,\text{kg}^{-1}
$$

   The heavy $2\,\text{kg}$ ball absorbs $\frac{0.5}{1.5} = \frac{1}{3}$ of the shift; the lighter $1\,\text{kg}$ ball absorbs $\frac{1.0}{1.5} = \frac{2}{3}$—twice as much displacement!

3. **Projected positions**:

$$
\Delta x_1 = -\frac{1}{3} \times 0.3 = -0.1\,\text{m} \implies x_{1,\text{solved}} = 0.0 - 0.1 = -0.1\,\text{m}
$$

$$
\Delta x_2 = +\frac{2}{3} \times 0.3 = +0.2\,\text{m} \implies x_{2,\text{solved}} = 0.7 + 0.2 = +0.9\,\text{m}
$$

   Check separation: $0.9 - (-0.1) = 1.0\,\text{m} = r_1 + r_2$. Exact tangency! We push `(Ball 1, Ball 2, n = +1)` into `Contacts`.

### Stage 3: `update_velocities` (Implicit Velocity from Moved Positions)

Dividing net displacement $(x_{\text{solved}} - x_{\text{prev}})$ by $h = 0.1\,\text{s}$:

$$
v_1 = \frac{-0.1 - (-0.4)}{0.1} = \frac{+0.3}{0.1} = +3.0\,\text{m/s}
$$

$$
v_2 = \frac{+0.9 - (+0.9)}{0.1} = \frac{0.0}{0.1} = 0.0\,\text{m/s}
$$

Pause and look at those two numbers! Even after `solve_positions` pushed the balls apart, Ball 1 is still moving right at $+3.0\,\text{m/s}$ against stationary Ball 2 ($v_n = 3.0 - 0.0 = +3.0\,\text{m/s} > 0$, still converging!). Why? Because the $0.3\,\text{m}$ air gap closed *halfway* through the $0.1\,\text{s}$ step ($t = 0.05\,\text{s}$), so position projection only undid the second half of the step's motion. Without `solve_velocities`, even an inelastic collision hasn't finished equalizing velocities yet!

### Stage 4: `solve_velocities` (Restitution Reflection)

From `PreSolveVel`, the pre-impact closing speed is:

$$
v_{n,\text{pre}} = u_1 - u_2 = 4.0 - (-2.0) = +6.0\,\text{m/s}
$$

and current post-projection relative speed is $v_n = 3.0 - 0.0 = +3.0\,\text{m/s}$. Compare three restitution settings:

- **Case A: Perfectly Elastic ($e = 1.0$)**
  - $v_{n,\text{target}} = -1.0 \times 6.0 = -6.0\,\text{m/s}$
  - $\Delta v_n = \min(-6.0 - 3.0,\; 0) = -9.0\,\text{m/s}$
  - Impulse scalar $J_v = \frac{-9.0}{1.5} = -6.0\,\text{kg}\cdot\text{m/s}$
  - Final velocities:
    $$v_{1,\text{final}} = 3.0 + 0.5(-6.0) = 0.0\,\text{m/s}$$
    $$v_{2,\text{final}} = 0.0 - 1.0(-6.0) = +6.0\,\text{m/s}$$
  - **Conservation check**: final momentum $p = 2.0(0.0) + 1.0(6.0) = +6.0\,\text{kg}\cdot\text{m/s}$ (exact!); final kinetic energy $E_k = \frac{1}{2}(2.0)(0)^2 + \frac{1}{2}(1.0)(6.0)^2 = 18.0\,\text{J}$ (100% conserved—the $2\,\text{kg}$ ball stops dead and launches the $1\,\text{kg}$ ball right at $+6.0\,\text{m/s}$!).

- **Case B: Partially Elastic ($e = 0.5$)**
  - $v_{n,\text{target}} = -3.0\,\text{m/s}$, $\Delta v_n = -6.0\,\text{m/s}$, $J_v = \frac{-6.0}{1.5} = -4.0\,\text{kg}\cdot\text{m/s}$
  - Final velocities: $v_{1,\text{final}} = +1.0\,\text{m/s}$, $v_{2,\text{final}} = +4.0\,\text{m/s}$ (separating at $4.0 - 1.0 = 3.0\,\text{m/s} = 0.5 \times 6.0\,\text{m/s}$, with momentum $2(1) + 1(4) = +6.0\,\text{kg}\cdot\text{m/s}$).

- **Case C: Perfectly Inelastic ($e = 0.0$)**
  - $v_{n,\text{target}} = 0.0\,\text{m/s}$, $\Delta v_n = -3.0\,\text{m/s}$, $J_v = \frac{-3.0}{1.5} = -2.0\,\text{kg}\cdot\text{m/s}$
  - Final velocities: $v_{1,\text{final}} = +2.0\,\text{m/s}$, $v_{2,\text{final}} = +2.0\,\text{m/s}$—both balls stick together and coast right at their center-of-mass velocity $\frac{6.0}{2.0 + 1.0} = +2.0\,\text{m/s}$.

![Three-Stage Velocity Timeline for 2 kg vs. 1 kg Head-On Impact (e = 1.0 vs. e = 0.0)](images/svg/ch01-restitution-velocity-pass.svg)

---

## Running `part1_ball_collisions` & Hands-On Experiments

Launch the Chapter 01 showcase example to see elastic, inelastic, and unequal-mass collisions side by side:

```bash
cargo run --example part1_ball_collisions
```

Inside `examples/part1_ball_collisions.rs`, gravity is disabled via `Gravity(Vec2::ZERO)` and three horizontal lanes run in parallel—equal-mass elastic velocity swap (`y = +3.0`), unequal-mass `3 kg` vs. `1 kg` momentum transfer (`y = 0.0`), and perfectly inelastic zero-bounce coasting (`y = -3.0`):

```rust
// Lane 1 (y = +3.0): Equal mass (1 kg vs 1 kg), perfectly elastic (e = 1.0)
commands.spawn((
    Mesh2d(ball_small.clone()),
    MeshMaterial2d(cyan.clone()),
    ParticleBundle {
        restitution: Restitution::PERFECT,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 3.0), Vec2::new(2.5, 0.0))
    },
));
commands.spawn((
    Mesh2d(ball_small.clone()),
    MeshMaterial2d(amber.clone()),
    ParticleBundle {
        restitution: Restitution::PERFECT,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 3.0), Vec2::new(-2.5, 0.0))
    },
));

// Lane 2 (y = 0.0): Unequal mass (3 kg vs 1 kg), perfectly elastic (e = 1.0)
commands.spawn((
    Mesh2d(ball_heavy),
    MeshMaterial2d(coral),
    ParticleBundle {
        mass: Mass(3.0),
        collider: CircleCollider::new(0.75),
        restitution: Restitution::PERFECT,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 0.0), Vec2::new(2.2, 0.0))
    },
));

// Lane 3 (y = -3.0): Perfectly inelastic (e = 0.0) — zero bounce
commands.spawn((
    Mesh2d(ball_small.clone()),
    MeshMaterial2d(mint.clone()),
    ParticleBundle {
        restitution: Restitution::ZERO,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, -3.0), Vec2::new(2.5, 0.0))
    },
));
```

### Hands-On Experiments

1. **Billiard Stop Shot**: in `examples/part1_ball_collisions.rs`, set two balls to equal mass ($m_1 = m_2 = 1.0\,\text{kg}$) and `restitution = 1.0`, leave the right ball at rest ($u_2 = 0$), and fire the left ball dead-on at $u_1 = +5.0\,\text{m/s}$. Verify that the cue ball freezes in place while the target ball takes off at $+5.0\,\text{m/s}$.
2. **Off-Center $90^\circ$ Scattering**: keep equal masses, $e = 1.0$, and `Friction::ZERO`, and offset the incoming ball's $y$-position by half a radius (e.g., `y = 0.4`). Classical mechanics predicts that two frictionless, equal-mass elastic spheres colliding off-center with one initially stationary always scatter at a $90^\circ$ angle to each other. Check whether the two trajectories form a right angle on screen!
3. **Coincident Spawn Stress Test**: spawn two stationary balls at the exact same `Vec2::ZERO` position and watch the `+Y` fallback separate them smoothly without `NaN` disappearance. Then imagine turning gravity back on (`Gravity(Vec2::new(0.0, -9.81))`) with fifty balls—without walls or a floor, every ball plummets off the bottom of the window in under a second.

In Chapter 02, we will build immovable floors, walls, and stepped shelves with zero inverse mass ($w = 0$) and pour a continuous stream of marbles down them.
