# Stacking Stability & Substepping

<!-- toc -->

At the end of Chapter 02, our hand-typed engine could bounce dynamic circles (`CircleCollider`) down angled static shelves (`StaticBody` + `BoxCollider`) inside a 60 Hz `FixedUpdate` loop ($\Delta t = \frac{1}{60}\,\text{s}$). Now try the oldest stress test in game physics: replace the angled shelves with vertical guide rails, stack **10 balls** straight up on a rigid floor, and hit run. What appears on screen looks nothing like solid glass or steel—the bottom ball sinks visibly into the floor, middle layers squish together like half-baked marshmallows, and the whole column shivers up and down like an accordion. Stack 15 layers and the tower usually explodes within a second.

![Tower stacking contrast: single large-step compression collapse vs rock-solid substepped tower](images/ch03-tower-stacking.png)

### Chapter Build Roadmap & Project Layout

To turn that wobbly column into a rock-solid tower—without letting Chapter 02's single-file `src/lib.rs` bloat into an unreadable monolith—we will split `my_xpbd` into four focused modules and upgrade the engine in four stages:

1. **Step 1: Reproduce & Diagnose the 60 Hz Collapse** — Trace why a single Gauss-Seidel pass at $\Delta t = \frac{1}{60}\,\text{s}$ attenuates floor support upward by half at every layer and amplifies residual sag into spurious downward velocity via `(pos - prev_pos) / dt`.
2. **Step 2: Modularize `my_xpbd` & Hand-Code [Bevy `0.20`](https://bevyengine.org/)'s Nested `PhysicsSubstepSchedule`** — Split out `src/components.rs`, `src/solver.rs`, and `src/integrator.rs`, add `SubstepCount(12)` and `SubstepDt`, write `run_substep_schedule(world: &mut World)` line by line, and subdivide every $\frac{1}{60}\,\text{s}$ tick into twelve $\frac{1}{720}\,\text{s}$ physics substeps.
3. **Step 3: Hand-Code Velocity-Padded Broadphase (`Aabb` + `CollisionPairs`), Safe `get_many_mut` & `part3_stacking`** — Create `src/collision.rs` to gather candidate pairs once per frame with a `2.0 * dt * speed` safety margin, solve pairs inside the 720 Hz loop with zero `unsafe` code, and wire up `src/lib.rs` and `examples/part3_stacking.rs`.
4. **Step 4: Hand-Verify a 3-Ball Stack & Compare Production Engines** — Walk through exact millimeter numbers across $N = 1$, $10$, and $12$ substeps, and see how [`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/), [`Jolt`](https://github.com/jrouwe/JoltPhysics), [`PhysX 5`](https://github.com/NVIDIA-Omniverse/PhysX), and [`MuJoCo`](https://mujoco.org/) solve stacking and extreme mass ratios.

When we finish this chapter, your `my_xpbd/` workspace will move from a single file to a clean multi-module layout:

```text
my_xpbd/
├── Cargo.toml                  # (Unchanged from Ch 02: depends only on bevy = "0.20")
├── src/
│   ├── lib.rs                  # [Rewritten] Module exports, timestep constants & dual-schedule NewtonPlugin
│   ├── components.rs           # [New] Migrated Ch 02 components + SubstepCount, SubstepDt & Aabb
│   ├── integrator.rs           # [New] SubstepDt-driven integrate, update_velocities & sync_transforms
│   ├── collision.rs            # [New] Velocity-padded update_aabbs / collect_collision_pairs & narrowphase
│   └── solver.rs               # [New] Outer/inner SystemSets, run_substep_schedule & zero-unsafe solvers
└── examples/
    ├── ball.rs .. marble_pour.rs
    └── part3_stacking.rs       # [New] Four 10-ball guided columns + live [Up]/[Down] SubstepCount HUD
```

---

## Step 1: Stack 10 Balls — Why Does a Single 60 Hz Step Collapse?

Picture dropping a quick 10-line loop into Chapter 02's single-step `Startup` scene to stack ten $r = 0.5\,\text{m}$ spheres vertically above a static floor at $y = 0$ (centers at $y = 0.5, 1.5, \dots, 9.5$; we will build the full interactive `examples/part3_stacking.rs` demo at the end of Step 3):

<!-- @step ignore -->
```rust
// Illustrative stress test: stack 10 touching spheres in Chapter 02's single-step 60 Hz engine
for row in 0..10 {
    let y = 0.5 + row as f32 * 1.0;
    commands.spawn((
        Mesh2d(ball_mesh.clone()),
        MeshMaterial2d(ball_mat.clone()),
        Transform::from_xyz(0.0, y, 0.0),
        ParticleBundle::new_with_pos_and_vel(Vec2::new(0.0, y), Vec2::ZERO),
    ));
}
```

The bottom spheres visibly squash into the floor while the column shudders up and down. Slow that failure down to individual numbers and two culprits stand out: **finite wave propagation in sequential Gauss-Seidel relaxation**, and **quadratic gravity drop ($g\Delta t^2$) amplified into spurious velocity**.

### 1. In-Place Pairwise Fighting: Floor Support Climbs One Layer at a Time

Look at how our position solver resolves overlaps: it visits one pair at a time and **writes the updated positions back to `Pos` immediately**, so the next pair reads the freshly moved position. Numerical analysts call this in-place loop **Gauss-Seidel relaxation**.

On an isolated two-ball collision, in-place updates work great. Across a vertical chain (`Floor — Ball 1 — Ball 2 — Ball 3`), sequential pair updates fight each other:

1. **After `integrate` (gravity prediction)**: Suppose three identical balls begin at rest in zero-overlap contact on a flat floor. Gravity $g = -9.81\,\text{m/s}^2$ shifts Ball 1, Ball 2, and Ball 3 downward by the exact same $\Delta y_{\text{grav}} = g\Delta t^2$.
   Notice an easy-to-miss detail: **right after gravity integration, the spacing between Ball 1 and Ball 2—and between Ball 2 and Ball 3—has not shrunk at all! Only Ball 1 penetrates the floor.**
2. **If upper pairs run before the floor pair**: `(Ball 2, Ball 3)` sees zero overlap and skips; `(Ball 1, Ball 2)` sees zero overlap and skips; finally `(Floor, Ball 1)` pushes Ball 1 out of the floor—driving Ball 1 straight into Ball 2 after the pass is already over!
3. **Even in the ideal bottom-up order**:
   - `(Floor, Ball 1)` runs first: $w_{\text{floor}} = 0$, so Ball 1 moves $100\%$ back up to the floor surface, creating overlap between Ball 1 and Ball 2.
   - `(Ball 1, Ball 2)` runs second: equal masses ($w_1 = w_2$) split the push $50\% / 50\%$—Ball 2 moves halfway up, while **Ball 1 gets shoved halfway back down into the solid floor**!
   - `(Ball 2, Ball 3)` runs third: Ball 3 shoves Ball 2 halfway back down again.

![Gauss-Seidel sequential in-place pair order and upward support wave attenuation](images/svg/gauss-seidel-wave-order.svg)

In a single sweep, the floor's immovable support attenuates by half across every equal-mass interface while pushing lower layers back into penetration.

### 2. Quadratic Gravity Sag & Spurious Implicit Velocity

Leftover overlap is only half the damage. Immediately after `solve_positions`, XPBD computes velocity from net displacement:

$$
\mathbf{v} = \frac{\mathbf{p}_{\text{solved}} - \mathbf{p}_{\text{prev}}}{\Delta t}
$$

At $\Delta t = \frac{1}{60}\,\text{s}$, freefall drops every body by $|g|\Delta t^2 = 2.725\,\text{mm}$ (`-0.1635 m/s`). Leaving just $1.36\,\text{mm}$ of downward sag on Ball 1 and dividing by $\frac{1}{60}\,\text{s}$ hands a supposedly resting bottom ball $-0.082\,\text{m/s}$ of downward velocity—and leaves upper balls falling at $-0.123\,\text{m/s}$ into frame 2, where fresh gravity digs an even deeper hole until the floor violently rebounds and sets off accordion jitter.

### Why Substepping Crushes Running 12 Solver Iterations

Why not simply wrap `solve_positions` in `for _ in 0..12` inside the same $\Delta t = \frac{1}{60}\,\text{s}$ step, as early PBD ([Müller et al. 2007](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf)) did? In 2019, Miles Macklin and colleagues proved in [*Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf) that **for the exact same compute budget (12 constraint sweeps per 60 Hz frame), splitting the frame into $N = 12$ substeps of $h = \Delta t / 12 = \frac{1}{720}\,\text{s}$ with 1 solver sweep each dramatically outperforms 1 big step with 12 solver iterations**:

1. **Per-step gravity drop shrinks quadratically as $1 / N^2$**:
   $$
   |\Delta y_{\text{grav}}| = |g| h^2 = |g| \left(\frac{\Delta t}{N}\right)^2 = \frac{1}{N^2} |g|\Delta t^2
   $$
   At $N = 12$, gravity nudges bodies downward by just $\frac{2.725\,\text{mm}}{144} \approx \mathbf{0.0189\,\text{mm}}$ per substep—**144 times smaller**!
2. **Velocities and damping refresh every $1.389\,\text{ms}$**: Every substep runs the full `integrate -> solve_positions -> update_velocities -> solve_velocities` loop, quenching tiny drift velocities twelve times per frame before they can accumulate.

![Single large step residual squish vs N substeps bottom-to-top support convergence](images/svg/substep-convergence.svg)

```admonish note title="Equal-Budget Benchmark: 1 Step × 12 Iterations vs. 12 Substeps × 1 Iteration"
Simulate a 10-ball vertical column ($m = 1\,\text{kg}, r = 0.5\,\text{m}, e = 0$) for one 60 Hz frame using **exactly 12 constraint sweeps** in both setups:
- **Classic PBD (1 full step $\times$ 12 solver iterations)**: peak residual overlap is **$0.439\,\text{mm}$**, with end-of-frame drift speed **$0.134\,\text{m/s}$**.
- **Substepped XPBD (12 substeps $\times$ 1 solver pass)**: peak residual overlap drops to **$0.195\,\text{mm}$**, and drift speed drops to **$0.069\,\text{m/s}$** on frame 1—while steady-state compression across frames shrinks by $1 / N^2$ ($144\times$).
```

---

## Step 2: Modularize `my_xpbd` & Hand-Code Bevy `0.20`'s Nested `PhysicsSubstepSchedule`

Open your editor—let's split Chapter 02's 350-line `src/lib.rs` into four clean submodules (`components`, `solver`, `integrator`, and `collision`) while upgrading our schedule to run $N = 12$ substeps per 60 Hz `FixedUpdate` tick!

### 1. Create `src/components.rs` with `SubstepCount` and `SubstepDt`

Create `my_xpbd/src/components.rs`. Move Chapter 02's components and bundles into it, switch `ParticleBundle::new_with_pos_and_vel` to step `PrevPos` back by one substep `DEFAULT_SUB_DT`, and append two resources—`SubstepCount` (so scenes or hotkeys can tune $N$ at runtime) and `SubstepDt` (storing the active substep duration $h = \Delta t / N$ for inner systems). Unchanged Chapter 02 structs are collapsed by default—click the **`👁️` eye icon** (or **`📋` copy**) in the top-right corner of the code card to view or copy the full file:

**📄 File: `my_xpbd/src/components.rs` (new file: migrate Chapter 02 components and add `DEFAULT_SUB_DT`, `SubstepCount`, and `SubstepDt`)**
<!-- @step file="src/components.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::{DEFAULT_SUBSTEPS, DELTA_TIME};

/// Default duration of a single physics substep: `(1 / 60) / 12 = 1 / 720 s`.
pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct Pos(pub Vec2);
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct PrevPos(pub Vec2);
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct Vel(pub Vec2);
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct PreSolveVel(pub Vec2);
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct Mass(pub f32);
#
# impl Mass {
#     pub const STATIC: Self = Self(0.0);
#
#     #[inline]
#     pub fn inv(self) -> f32 {
#         if self.0 > 0.0 && self.0.is_finite() {
#             1.0 / self.0
#         } else {
#             0.0
#         }
#     }
# }
#
# impl Default for Mass {
#     fn default() -> Self {
#         Self(1.0)
#     }
# }
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct Restitution(pub f32);
#
# impl Restitution {
#     pub const ZERO: Self = Self(0.0);
#     pub const PERFECT: Self = Self(1.0);
#
#     #[inline]
#     pub fn combine(a: Self, b: Self) -> f32 {
#         0.5 * (a.0 + b.0)
#     }
# }
#
# impl Default for Restitution {
#     fn default() -> Self {
#         Self(0.3)
#     }
# }
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct CircleCollider {
#     pub radius: f32,
# }
#
# impl CircleCollider {
#     #[inline]
#     pub const fn new(radius: f32) -> Self {
#         Self { radius }
#     }
# }
#
# impl Default for CircleCollider {
#     fn default() -> Self {
#         Self { radius: 0.5 }
#     }
# }
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct BoxCollider {
#     pub size: Vec2,
# }
#
# impl BoxCollider {
#     #[inline]
#     pub const fn new(width: f32, height: f32) -> Self {
#         Self {
#             size: Vec2::new(width, height),
#         }
#     }
#
#     #[inline]
#     pub const fn from_size(size: Vec2) -> Self {
#         Self { size }
#     }
#
#     #[inline]
#     pub fn half_extents(self) -> Vec2 {
#         self.size * 0.5
#     }
# }
#
# impl Default for BoxCollider {
#     fn default() -> Self {
#         Self { size: Vec2::ONE }
#     }
# }
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
# pub struct StaticBody;
#
# #[derive(Bundle, Debug, Default, Clone)]
# pub struct ParticleBundle {
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub mass: Mass,
#     pub collider: CircleCollider,
#     pub restitution: Restitution,
# }
#
// (Unchanged Ch 02 Pos, Vel, Mass, Restitution, CircleCollider, BoxCollider collapsed — click 👁️ to expand)
impl ParticleBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT), // <-- Key update: step back by one substep!
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..Default::default()
        }
    }
}

# #[derive(Bundle, Debug, Default, Clone)]
# pub struct StaticBoxBundle {
#     pub marker: StaticBody,
#     pub pos: Pos,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
# }
#
# #[derive(Resource, Debug, Clone, Copy, PartialEq)]
# pub struct Gravity(pub Vec2);
#
# impl Default for Gravity {
#     fn default() -> Self {
#         Self(Vec2::new(0.0, -9.81))
#     }
# }
#
/// Number of XPBD substeps executed per fixed timestep tick (defaults to 12).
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

/// Current substep duration `h = dt / N` updated automatically before each substep loop.
#[derive(Resource, Debug, Clone, Copy, PartialEq)]
pub struct SubstepDt(pub f32);

impl Default for SubstepDt {
    fn default() -> Self {
        Self(DEFAULT_SUB_DT)
    }
}
```

Notice `self.0.max(1)` inside `SubstepCount::count`: even if gameplay code accidentally sets `SubstepCount(0)`, `sub_dt` will never divide by zero and poison your world with `NaN`.

### 2. Create `src/solver.rs`: `PhysicsSubstepSchedule` & Exclusive Driver `run_substep_schedule`

Back in Bevy 0.6/0.7, [Johan Helsing](https://johanhelsing.studio/posts/physics-03-substepping) had to bolt together `ShouldRun::YesAndCheckAgain` state machines to repeat a stage. In modern **Bevy `0.20`**, we declare an independent custom schedule label with `#[derive(ScheduleLabel)]` and drive it inside a plain `for _ in 0..n` loop from an **exclusive system**.

Create `my_xpbd/src/solver.rs` with our module imports (including `crate::collision`, which we will create in Step 3), schedule sets, `Contacts` resource, and `run_substep_schedule`:

**📄 File: `my_xpbd/src/solver.rs` (new file: define outer/inner schedule sets, `Contacts`, and `run_substep_schedule`)**
<!-- @step file="src/solver.rs" action="write" -->
```rust
use bevy::{ecs::schedule::ScheduleLabel, prelude::*};

use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_circle_aabb, collide_circle_circle},
    components::{
        BoxCollider, CircleCollider, Gravity, Mass, Pos, PreSolveVel, Restitution, StaticBody,
        SubstepCount, SubstepDt, Vel,
    },
};

/// Outer `FixedUpdate` stages (each runs once per 60 Hz tick).
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum PhysicsSet {
    Broadphase,
    Substeps,
    SyncTransforms,
}

/// Inner `PhysicsSubstepSchedule` stages (each runs N times per 60 Hz tick).
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum SubstepSet {
    Integrate,
    SolvePositions,
    UpdateVelocities,
    SolveVelocities,
}

/// Dedicated Bevy sub-schedule label for the inner XPBD loop.
#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PhysicsSubstepSchedule;

/// Active contact normals `(entity_a, entity_b, normal_a_to_b)` solved in the current substep.
#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);

/// Exclusive system that refreshes `SubstepDt` and runs `PhysicsSubstepSchedule` N times.
pub fn run_substep_schedule(world: &mut World) {
    let dt = world
        .get_resource::<Time<Fixed>>()
        .map(|t| {
            let d = t.delta_secs();
            if d > 0.0 {
                d
            } else {
                t.timestep().as_secs_f32()
            }
        })
        .filter(|&d| d > 0.0)
        .unwrap_or(DELTA_TIME);
    let substeps = world
        .get_resource::<SubstepCount>()
        .copied()
        .unwrap_or_default();
    let n = substeps.count();
    let sub_dt = substeps.sub_dt(dt);

    world.insert_resource(SubstepDt(sub_dt));

    for _ in 0..n {
        world.run_schedule(PhysicsSubstepSchedule);
    }
}
```

Let's unpack the three non-obvious Bevy `0.20` mechanics in those lines:

1. **Why does `run_substep_schedule` take `world: &mut World` instead of `Res<...>` and `Query<...>`?**
   Ordinary Bevy systems declare narrow borrows (`Query<&mut Pos>`), letting Bevy's executor run disjoint systems in parallel. Calling `world.run_schedule(PhysicsSubstepSchedule)` from *inside* a system, however, needs permission to mutate *any* component or resource touched by the inner schedule! Taking `world: &mut World` tells Bevy this function is an **Exclusive System**: Bevy waits for prior systems to finish, hands exclusive world ownership to `run_substep_schedule`, and inside each `world.run_schedule(...)` call the inner schedule still runs with Bevy's full scheduler.
2. **Why fall back from `t.delta_secs()` to `t.timestep().as_secs_f32()` when `d == 0.0`?**
   During normal windowed gameplay, `Time<Fixed>::delta_secs()` returns `0.0166667`. In headless unit tests where you step manually via `app.world_mut().run_schedule(FixedUpdate)`, the virtual clock hasn't ticked yet so `delta_secs()` is `0.0`! Falling back to the configured `timestep()` ensures custom `Time::<Fixed>::from_seconds(...)` rates work identically in tests and live apps.
3. **Does Bevy ever run `PhysicsSubstepSchedule` behind our back?**
   **No.** Bevy's main loop only auto-triggers its own built-in schedules (`Startup`, `Update`, `FixedUpdate`, `PostUpdate`). A custom `ScheduleLabel` added via `app.add_schedule(...)` sits completely idle until our `for _ in 0..n` loop calls `world.run_schedule(PhysicsSubstepSchedule)`.

### 3. Create `src/integrator.rs` & Switch Inner Systems to `Res<SubstepDt>`

Create `my_xpbd/src/integrator.rs` for `integrate`, `update_velocities` (renamed from Chapter 02's `update_vel`), and `sync_transforms`, switching every inner timestep read from `DELTA_TIME` to `sub_dt: Res<SubstepDt>`:

**📄 File: `my_xpbd/src/integrator.rs` (new file: `SubstepDt`-driven `integrate`, `update_velocities`, and `sync_transforms`)**
<!-- @step file="src/integrator.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::components::{Gravity, Mass, Pos, PreSolveVel, PrevPos, StaticBody, SubstepDt, Vel};

#[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>, // <-- NEW: replace hardcoded DELTA_TIME with dynamic SubstepDt
    gravity: Res<Gravity>,
    mut bodies: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0; // <-- NEW: advance by dt / N per substep
    if h <= 0.0 {
        return;
    }
    for (mut pos, mut prev_pos, mut vel, mut pre_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;
        pre_vel.0 = vel.0;
    }
}

/// Renamed from Chapter 02's `update_vel` and switched to `Res<SubstepDt>`.
#[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<(&Pos, &PrevPos, &mut Vel, Option<&PreSolveVel>, &Mass), Without<StaticBody>>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h = 1.0 / h;
    for (pos, prev_pos, mut vel, pre_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        // Keep exact `pv.0` when `solve_positions` left `pos` untouched, preventing 720 Hz float round-off drift
        if let Some(pv) = pre_vel
            && pos.0 == prev_pos.0 + pv.0 * h
        {
            vel.0 = pv.0;
        } else {
            vel.0 = (pos.0 - prev_pos.0) * inv_h;
        }
    }
}

pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos)>) {
    for (mut transform, pos) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
    }
}
```

Notice the Rust 2024 `if let ... && ...` guard inside `update_velocities`: when a free-flying body experiences zero positional shift during `solve_positions` (`pos.0 == prev_pos.0 + pv.0 * h`), keeping `pv.0` directly avoids accumulating 720 divisions per second of `f32` round-off drift.

Now append `solve_velocities` (renamed from Chapter 02's `solve_vel`) to the bottom of `src/solver.rs`, scaling the resting micro-bounce cutoff by `sub_dt.0`:

**📄 File: `my_xpbd/src/solver.rs` (append substep-scaled `solve_velocities` at the end of the file)**
<!-- @step file="src/solver.rs" action="append" -->
```rust
/// Renamed from Chapter 02's `solve_vel`: scales resting bounce cutoff by `sub_dt.0`.
#[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>, // <-- NEW: read single substep duration
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
    mut query: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&Mass>,
        Option<&Restitution>,
        Has<StaticBody>,
    )>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * sub_dt.0; // <-- NEW: per-substep cutoff

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([mut a, mut b]) = query.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

#         let w_a = if a.4 { 0.0 } else { a.2.map_or(0.0, |m| m.inv()) };
#         let w_b = if b.4 { 0.0 } else { b.2.map_or(0.0, |m| m.inv()) };
#         let w_sum = w_a + w_b;
#         if w_sum <= 0.0 {
#             continue;
#         }
#
#         let vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
#         let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
#
#         let pre_normal_vel = (pre_vel_a - pre_vel_b).dot(n);
#         let normal_vel = (vel_a - vel_b).dot(n);
#
        // (Inverse-mass & normal-speed extraction identical to Ch 02 — click 👁️ to expand)
        let mut e = Restitution::combine(
            a.3.copied().unwrap_or_default(),
            b.3.copied().unwrap_or_default(),
        );
        if pre_normal_vel.abs() <= bounce_threshold {
            e = 0.0;
        }

        let target_normal_vel = if pre_normal_vel > 0.0 {
            -e * pre_normal_vel
        } else {
            0.0
        };

        let delta_vn = (target_normal_vel - normal_vel).min(0.0);
        if delta_vn < 0.0 {
            let impulse = (delta_vn / w_sum) * n;
            if let Some(ref mut v_a) = a.0 {
                v_a.0 += w_a * impulse;
            }
            if let Some(ref mut v_b) = b.0 {
                v_b.0 -= w_b * impulse;
            }
        }
    }
}
```

Notice `bounce_threshold` inside `solve_velocities` (`2.0 * gravity.0.length() * sub_dt.0`): at $h = \frac{1}{720}\,\text{s}$ it shrinks $12\times$ down to $0.027\,\text{m/s}$.

````admonish warning title="Build-Along Pitfall: Step PrevPos Back by DEFAULT_SUB_DT, Never DELTA_TIME!"
Double-check the line we updated inside `ParticleBundle::new_with_pos_and_vel` in `src/components.rs`. Before substepping we wrote `pos - vel * DELTA_TIME`; now it **must** use one substep's duration `DEFAULT_SUB_DT`:

<!-- @step ignore -->
```rust
// Already included in src/components.rs above — always step back by DEFAULT_SUB_DT!
pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
    Self {
        pos: Pos(pos),
        prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
        vel: Vel(vel),
        pre_solve_vel: PreSolveVel(vel),
        ..Default::default()
    }
}
```

Leaving `DELTA_TIME` in `PrevPos` makes `(pos - prev_pos) / sub_dt` overestimate initial speed by **$12\times$**! Always remember: **`PrevPos` is the position one substep ago, not one render frame ago.**
````

Run a single 10-ball column right now and the stack already stands crisp and rigid! Spawn 20 columns of 15 balls (**300 balls**), however, and your debug frame rate drops off a cliff. Let's fix that next.

---

## Step 3: Fix the 300-Ball Frame-Rate Cliff — Velocity-Padded Broadphase & `get_many_mut`

Why did 300 balls bog down? With $M = 300$ balls, all-pairs iteration checks $\frac{300 \times 299}{2} = 44{,}850$ pairs. Running that inside 12 substeps performs **$44{,}850 \times 12 = 538{,}200$** narrowphase tests every 60 Hz frame (over 32 million per second!).

Since bodies move only a tiny distance during $\frac{1}{60}\,\text{s}$, we don't need to search the whole world 12 times per frame:
- **Broadphase (once per `FixedUpdate` tick, 60 Hz)**: Wrap every collider in a world-space Axis-Aligned Bounding Box (`Aabb { min, max }`), collect overlapping pairs into `Res<CollisionPairs>`, and skip static-vs-static pairs upfront.
- **Inner Narrowphase & Solver ($N = 12$ times per tick, 720 Hz)**: `solve_positions` visits *only* the nearby pairs cached in `CollisionPairs`!

### 1. Hand-Code `Aabb` & Velocity-Padded `update_aabbs`

Watch out for a subtle bug when moving pair collection outside the substep loop: **what if two fast-moving balls sit $2\,\text{mm}$ apart before Substep 1, miss each other in `collect_collision_pairs`, and smash into each other on Substep 7?** Because they aren't in `CollisionPairs`, Substeps 7–12 ignore them completely, letting them tunnel deep inside each other until the next frame violently pops them apart!

![Tight broadphase AABBs missing a mid-frame substep impact vs velocity-expanded AABBs capturing the full frame trajectory](images/svg/ch03-broadphase-safety-margin.svg)

The fix recommended by [the 2020 XPBD rigid-body paper (Müller et al.)](https://matthias-research.github.io/pages/publications/PBDBodies.pdf) is to pad every dynamic body's `Aabb` by a **velocity-proportional safety margin**:

$$
\text{margin} = 2.0 \cdot \Delta t \cdot \|\mathbf{v}\|
$$

Here $\|\mathbf{v}\| \cdot \Delta t$ is the distance traveled across the full 60 Hz frame, and the factor `2.0` leaves headroom for mid-frame acceleration from gravity or neighboring hits. Resting balls in a tower have $\|\mathbf{v}\| \approx 0$, adding zero extra pairs!

First, open `src/components.rs` to insert `Aabb` and attach `pub aabb: Aabb` onto `ParticleBundle` and `StaticBoxBundle`:

**📄 File: `my_xpbd/src/components.rs` (insert broadphase `Aabb` right below `impl Default for BoxCollider`)**
<!-- @step file="src/components.rs" action="insert_after_item" item="impl Default for BoxCollider" -->
```rust
#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: Vec2,
    pub max: Vec2,
}

impl Aabb {
    /// Two 2D AABBs intersect iff their X and Y intervals both overlap.
    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        self.max.x >= other.min.x
            && self.max.y >= other.min.y
            && self.min.x <= other.max.x
            && self.min.y <= other.max.y
    }
}
```

**📄 File: `my_xpbd/src/components.rs` (replace `ParticleBundle` to include `pub aabb: Aabb`)**
<!-- @step file="src/components.rs" action="replace_item" item="struct ParticleBundle" -->
```rust
#[derive(Bundle, Debug, Default, Clone)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub mass: Mass,
    pub collider: CircleCollider,
    pub restitution: Restitution,
    pub aabb: Aabb, // <-- NEW: broadphase bounding-box component
}
```

**📄 File: `my_xpbd/src/components.rs` (replace `StaticBoxBundle` to include `pub aabb: Aabb`)**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBoxBundle" -->
```rust
#[derive(Bundle, Debug, Default, Clone)]
pub struct StaticBoxBundle {
    pub marker: StaticBody,
    pub pos: Pos,
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub aabb: Aabb, // <-- NEW: broadphase bounding-box component
}
```

Next, create `my_xpbd/src/collision.rs` with `CollisionPairs`, `update_aabbs`, and `collect_collision_pairs`:

**📄 File: `my_xpbd/src/collision.rs` (new file: `CollisionPairs`, velocity-padded `update_aabbs`, and `collect_collision_pairs`)**
<!-- @step file="src/collision.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::{
    DELTA_TIME,
    components::{Aabb, BoxCollider, CircleCollider, Mass, Pos, StaticBody, Vel},
};

/// Velocity safety margin multiplier (`k = 2`) so fast pairs cannot miss across substeps.
const AABB_VEL_MARGIN_FACTOR: f32 = 2.0;

/// Candidate colliding entity pairs gathered once per `FixedUpdate` tick.
#[derive(Resource, Debug, Default, Clone)]
pub struct CollisionPairs(pub Vec<(Entity, Entity)>);

#[allow(clippy::type_complexity)]
pub fn update_aabbs(
    time: Option<Res<Time<Fixed>>>,
    mut query: Query<(
        &mut Aabb,
        &Pos,
        Option<&Vel>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
#     let dt = time
#         .map(|t| {
#             let d = t.delta_secs();
#             if d > 0.0 {
#                 d
#             } else {
#                 t.timestep().as_secs_f32()
#             }
#         })
#         .filter(|&d| d > 0.0)
#         .unwrap_or(DELTA_TIME);
#
    for (mut aabb, pos, vel, circle, rbox) in &mut query {
        let speed = vel.map_or(0.0, |v| v.0.length());
        let margin = AABB_VEL_MARGIN_FACTOR * dt * speed;

        let half_extents = if let Some(c) = circle {
            Vec2::splat(c.radius + margin)
        } else if let Some(b) = rbox {
            b.size * 0.5 + Vec2::splat(margin)
        } else {
            continue;
        };

        aabb.min = pos.0 - half_extents;
        aabb.max = pos.0 + half_extents;
    }
}

#[allow(clippy::type_complexity)]
pub fn collect_collision_pairs(
    query: Query<(
        Entity,
        &Aabb,
        Option<&StaticBody>,
        Option<&Mass>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    mut pairs: ResMut<CollisionPairs>,
) {
    pairs.0.clear();

    let bodies: Vec<(Entity, Aabb, bool)> = query
        .iter()
        .filter_map(|(entity, aabb, static_marker, mass, circle, rbox)| {
            if circle.is_none() && rbox.is_none() {
                return None;
            }
            let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);
            Some((entity, *aabb, is_static))
        })
        .collect();

    for i in 0..bodies.len() {
        let (ent_a, aabb_a, static_a) = bodies[i];
        for &(ent_b, aabb_b, static_b) in &bodies[(i + 1)..] {
            if static_a && static_b {
                continue;
            }
            if aabb_a.intersects(&aabb_b) {
                pairs.0.push((ent_a, ent_b));
            }
        }
    }
}
```

Check two clean details in `collect_collision_pairs`:
- **`&bodies[(i + 1)..]`** iterates strictly over $j > i$, guaranteeing `ent_a != ent_b` and never pushing both `(A, B)` and `(B, A)`.
- **`if static_a && static_b { continue; }`** prunes every wall-vs-floor intersection once at 60 Hz so the 720 Hz inner solver never touches static-static pairs.

### 2. Rewrite `solve_positions` with Safe `bodies.get_many_mut([entity_a, entity_b])`

Extract Chapter 01/02's inline circle-vs-circle overlap check into a standalone `collide_circle_circle` helper, and replace Chapter 02's three separate systems (`clear_contacts`, `solve_pos_balls`, `solve_pos_static_boxes`) with one unified `solve_positions` loop over `pairs: Res<CollisionPairs>`. Given two `Entity` IDs, calling `bodies.get_mut(entity_a)` and `bodies.get_mut(entity_b)` back-to-back won't compile in Rust because the borrow checker cannot prove `entity_a != entity_b` at compile time. Where Bevy 0.6 tutorials reached for `unsafe { query.get_unchecked(...) }`, **Bevy `0.20`** gives us `bodies.get_many_mut([entity_a, entity_b])`—verifying distinctness safely and returning `[mut a, mut b]` with **zero `unsafe` blocks**:

First, insert both narrowphase geometry helpers—`collide_circle_circle` and Chapter 02's `collide_circle_aabb`—into `src/collision.rs` right below `CollisionPairs`, then insert `solve_positions` into `src/solver.rs` right below `run_substep_schedule`:

**📄 File: `my_xpbd/src/collision.rs` (insert `collide_circle_circle` and `collide_circle_aabb` right below `CollisionPairs`)**
<!-- @step file="src/collision.rs" action="insert_after_item" item="struct CollisionPairs" -->
```rust
/// Extracted from Chapter 01/02's `solve_pos_balls`: returns `(normal_a_to_b, depth)`.
pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<(Vec2, f32)> {
    let ab = pos_b - pos_a;
    let combined_radius = radius_a + radius_b;
    let dist_sq = ab.length_squared();
    if dist_sq >= combined_radius * combined_radius {
        return None;
    }
    if dist_sq > 1e-12 {
        let dist = dist_sq.sqrt();
        Some((ab / dist, combined_radius - dist))
    } else {
        Some((Vec2::Y, combined_radius))
    }
}

/// Migrated verbatim from Chapter 02 (body collapsed — click 👁️ to expand).
pub fn collide_circle_aabb(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_size: Vec2,
) -> Option<(Vec2, f32)> {
#     let half = box_size * 0.5;
#     let local_c = circle_pos - box_pos;
#     let clamped = local_c.clamp(-half, half);
#     let delta = local_c - clamped;
#     let dist_sq = delta.length_squared();
#
#     if dist_sq > 1e-12 {
#         if dist_sq >= circle_radius * circle_radius {
#             return None;
#         }
#         let dist = dist_sq.sqrt();
#         Some((-delta / dist, circle_radius - dist))
#     } else {
#         let dx = half.x - local_c.x.abs();
#         let dy = half.y - local_c.y.abs();
#         if dx < dy {
#             let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
#             Some((Vec2::new(-out_x, 0.0), circle_radius + dx))
#         } else {
#             let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
#             Some((Vec2::new(0.0, -out_y), circle_radius + dy))
#         }
#     }
}
```

**📄 File: `my_xpbd/src/solver.rs` (insert zero-`unsafe` `solve_positions` right below `run_substep_schedule`)**
<!-- @step file="src/solver.rs" action="insert_after_item" item="fn run_substep_schedule" -->
```rust
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>, // <-- NEW: iterate broadphase neighbor pairs instead of iter_combinations_mut
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&Mass>,
        Option<&StaticBody>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        // <-- NEW: Bevy 0.20 zero-unsafe mutable borrow of two distinct entities
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        let w_a = if a.2.is_some() {
            0.0
        } else {
            a.1.map_or(0.0, |m| m.inv())
        };
        let w_b = if b.2.is_some() {
            0.0
        } else {
            b.1.map_or(0.0, |m| m.inv())
        };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        // Invariant: returned `normal` always points strictly from `entity_a` toward `entity_b`!
        let hit = match (a.3, a.4, b.3, b.4) {
            (Some(ca), _, Some(cb), _) => {
                collide_circle_circle(a.0.0, ca.radius, b.0.0, cb.radius)
            }
            (Some(ca), _, None, Some(bb)) => {
                collide_circle_aabb(a.0.0, ca.radius, b.0.0, bb.size)
            }
            (None, Some(ba), Some(cb), _) => {
                // Passing (Circle B, Box A) returns a B -> A normal; negate `-n` to restore A -> B!
                collide_circle_aabb(b.0.0, cb.radius, a.0.0, ba.size).map(|(n, depth)| (-n, depth))
            }
            _ => None, // Box-vs-Box arrives in Chapter 04 with 4-axis SAT!
        };

        if let Some((normal, depth)) = hit {
            let impulse = (depth / w_sum) * normal;
            a.0.0 -= w_a * impulse;
            b.0.0 += w_b * impulse;
            contacts.0.push((entity_a, entity_b, normal));
        }
    }
}
```

### 3. Wire Both Schedules Together in `NewtonPlugin::build`

Connect the outer 60 Hz `FixedUpdate` sets and the inner 720 Hz `PhysicsSubstepSchedule` inside `NewtonPlugin` (remembering to attach `Aabb::default()` when spawning colliders!):

```mermaid
flowchart TD
    subgraph Outer["FixedUpdate Outer Pipeline (Δt = 1/60 s, once per frame)"]
        direction LR
        U["① update_aabbs<br/>2·Δt·|v| margin"] --> C["② collect_collision_pairs<br/>Res&lt;CollisionPairs&gt;"]
        C --> Sub["③ run_substep_schedule<br/>Run sub-schedule N×"]
        Sub --> Sync["④ sync_transforms<br/>Copy Pos to Transform"]
    end
    subgraph SubLoop["PhysicsSubstepSchedule Inner Loop (k = 1..=N, SubstepDt = Δt / N)"]
        direction LR
        S1["① Integrate<br/>Gravity & PreSolveVel"] --> S2["② SolvePositions<br/>Project CollisionPairs"]
        S2 --> S3["③ UpdateVelocities<br/>(p - p_prev) / sub_dt"]
        S3 --> S4["④ SolveVelocities<br/>Restitution & damping"]
        S4 -->|"k < N"| S1
    end
    Outer --> SubLoop
```

**📄 File: `my_xpbd/src/lib.rs` (replace crate root: export the four modules and wire both schedules inside `NewtonPlugin`)**
<!-- @step file="src/lib.rs" action="write" check="compile" -->
```rust
use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};

pub mod collision;
pub mod components;
pub mod integrator;
pub mod solver;

pub use collision::*;
pub use components::*;
pub use integrator::*;
pub use solver::*;

pub const DELTA_TIME: f32 = 1.0 / 60.0;
pub const DEFAULT_SUBSTEPS: u32 = 12;

#[derive(Debug, Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<SubstepCount>()
            .init_resource::<SubstepDt>()
            .init_resource::<CollisionPairs>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));

        // 1. Register the dedicated inner substep schedule (driven N times by run_substep_schedule)
        let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
        substep_schedule.set_build_settings(ScheduleBuildSettings::default());
        substep_schedule.configure_sets(
            (
                SubstepSet::Integrate,
                SubstepSet::SolvePositions,
                SubstepSet::UpdateVelocities,
                SubstepSet::SolveVelocities,
            )
                .chain(),
        );
        substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
        substep_schedule.add_systems(solve_positions.in_set(SubstepSet::SolvePositions));
        substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
        substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
        app.add_schedule(substep_schedule);

        // 2. Register the outer FixedUpdate pipeline (Broadphase 1× -> Substeps N× -> Sync 1×)
        app.configure_sets(
            FixedUpdate,
            (
                PhysicsSet::Broadphase,
                PhysicsSet::Substeps,
                PhysicsSet::SyncTransforms,
            )
                .chain(),
        );
        app.add_systems(
            FixedUpdate,
            (update_aabbs, collect_collision_pairs)
                .chain()
                .in_set(PhysicsSet::Broadphase),
        );
        app.add_systems(
            FixedUpdate,
            run_substep_schedule.in_set(PhysicsSet::Substeps),
        );
        app.add_systems(
            FixedUpdate,
            sync_transforms.in_set(PhysicsSet::SyncTransforms),
        );
    }
}
```

Save and run `cargo check --examples`—all four modules compile cleanly, and your Chapter 01–02 examples (`ball.rs`, `balls.rs`, `marble_pour.rs`) keep working automatically via `pub use ...::*;` on top of our new 720 Hz substepped core!

### 4. Build the Interactive Tower Demo (`examples/part3_stacking.rs`)

Now create `my_xpbd/examples/part3_stacking.rs` to test live substep counts: four vertical guide-rail chutes holding 10 zero-restitution stacked balls apiece (40 stacked balls total), paired with a top-left HUD that adjusts `SubstepCount` on **`[Up]`** / **`[Down]`**:

**📄 File: `my_xpbd/examples/part3_stacking.rs` (new file: four 10-ball guided columns with live `[Up]` / `[Down]` `SubstepCount` HUD)**
<!-- @step file="examples/part3_stacking.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

#[derive(Component)]
struct SubstepBanner;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(SubstepCount(12))
        .add_systems(Startup, setup)
        .add_systems(Update, control_substeps)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.02,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
#     let floor_size = Vec2::new(16.0, 1.0);
#     let floor_pos = Vec2::new(0.0, -5.0);
#     commands.spawn((
#         Mesh2d(meshes.add(Rectangle::new(floor_size.x, floor_size.y))),
#         MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
#         Transform::from_translation(floor_pos.extend(0.0)),
#         StaticBoxBundle {
#             pos: Pos(floor_pos),
#             collider: BoxCollider::from_size(floor_size),
#             restitution: Restitution::ZERO,
#             ..default()
#         },
#     ));
#
    // (Camera, floor slab, guide rails & UI node boilerplate collapsed — click 👁️ to expand)
    // 4 vertical guide chutes, each stacking 10 zero-restitution spheres flush on top of each other
    let radius = 0.28;
    let ball_mesh = meshes.add(Circle::new(radius));
#     let rail_mat = materials.add(Color::srgb(0.20, 0.25, 0.33));
#     let rail_mesh = meshes.add(Rectangle::new(0.14, 6.2));

    for col in 0..4 {
        let cx = -3.0 + (col as f32) * 2.0;
#         for side in [-1.0f32, 1.0] {
#             let rail_pos = Vec2::new(cx + side * (radius + 0.08), -1.4);
#             commands.spawn((
#                 Mesh2d(rail_mesh.clone()),
#                 MeshMaterial2d(rail_mat.clone()),
#                 Transform::from_translation(rail_pos.extend(0.0)),
#                 StaticBoxBundle {
#                     pos: Pos(rail_pos),
#                     collider: BoxCollider::new(0.14, 6.2),
#                     restitution: Restitution::ZERO,
#                     ..default()
#                 },
#             ));
#         }

        for row in 0..10 {
            let y = -4.5 + radius + (row as f32) * (2.0 * radius);
            let t = row as f32 / 9.0;
            let color = Color::srgb(0.98, 0.45 + 0.45 * t, 0.25);
            let pos = Vec2::new(cx, y);
            commands.spawn((
                Mesh2d(ball_mesh.clone()),
                MeshMaterial2d(materials.add(color)),
                Transform::from_translation(pos.extend(0.0)),
                ParticleBundle {
                    collider: CircleCollider::new(radius),
                    restitution: Restitution::ZERO,
                    ..ParticleBundle::new_with_pos_and_vel(pos, Vec2::ZERO)
                },
            ));
        }
    }

#     commands.spawn((
#         SubstepBanner,
#         Text::new("Substeps: 12  (Press [Up] / [Down] to change SubstepCount)"),
#         TextFont {
#             font_size: FontSize::Px(16.0),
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

fn control_substeps(
    keys: Res<ButtonInput<KeyCode>>,
    mut substeps: ResMut<SubstepCount>,
    mut label: Query<&mut Text, With<SubstepBanner>>,
) {
    let mut changed = false;
    if keys.just_pressed(KeyCode::ArrowUp) {
        substeps.0 = (substeps.0 + 1).min(32);
        changed = true;
    }
    if keys.just_pressed(KeyCode::ArrowDown) {
        substeps.0 = substeps.0.saturating_sub(1).max(1);
        changed = true;
    }
    if changed
        && let Ok(mut text) = label.single_mut()
    {
        **text = format!(
            "Substeps: {}  (sub_dt = {:.5} s) — Press [Up] / [Down] to compare!",
            substeps.count(),
            substeps.sub_dt(DELTA_TIME)
        );
    }
}
```

Run `cargo run --example part3_stacking` (or crank `col` and `row` up to 300 stacked balls): buttery-smooth frame rate, zero accordion bounce, rock-solid columns!

```admonish note title="Complete Chapter Code & Verification"
Typing through Steps 1–3 produces the exact standalone Chapter 03 reference crate in the repository:
- **Standalone Chapter 03 Crate**: [**`chapters/ch03_stacking_substepping`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch03_stacking_substepping) (run `cargo run --example part3_stacking` directly inside that folder)
- **Direct Source Links**: [`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch03_stacking_substepping/src/solver.rs) · [`src/collision.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch03_stacking_substepping/src/collision.rs) · [`examples/part3_stacking.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch03_stacking_substepping/examples/part3_stacking.rs)
- **Full 8-Chapter Integrated Crate**: Top-level [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) builds further on this foundation across Chapters 04–08 with rotating dynamic boxes, snapshot debugging, Coulomb friction, and compliant joints (where the top-level `examples/part3_stacking.rs` also displays crate towers alongside the ball chutes). This chapter corresponds to Part 3 of [Johan Helsing](https://johanhelsing.studio/)'s original series, [Physics engine - Part 3: Stacking and substepping](https://johanhelsing.studio/posts/physics-03-substepping).
```

---

## Step 4: Worked Numerical Trace — 3 Stacked `1 kg` Balls at `dt` vs. `dt / 10` & `dt / 12`

Let's verify our new loop on scratch paper across one $\frac{1}{60}\,\text{s}$ physics frame to see every hundredth of a millimeter of overlap decay.

### Setup

- **Static rigid floor**: top surface at $y = 0.0\,\text{m}$, $w_{\text{floor}} = 0$.
- **3 identical balls**: $m_1 = m_2 = m_3 = 1.0\,\text{kg}$ ($w_i = 1.0\,\text{kg}^{-1}$), radius $r = 0.5\,\text{m}$ (resting spacing $2r = 1.0\,\text{m}$), restitution $e = 0.0$.
- **Initial resting centers at $t = 0$**: $y_1^{(0)} = 0.5000000\,\text{m},\; y_2^{(0)} = 1.5000000\,\text{m},\; y_3^{(0)} = 2.5000000\,\text{m}$, all $v_i^{(0)} = 0$.
- **Gravity**: $g = -9.81\,\text{m/s}^2$ over $\Delta t = \frac{1}{60}\,\text{s}$, resolved in favorable bottom-up order `(Floor, Ball 1) -> (Ball 1, Ball 2) -> (Ball 2, Ball 3)`.

### Case A: 1 Full Step ($N = 1,\; h = \frac{1}{60}\,\text{s}$)

1. **`integrate`**:
   $$v_{\text{pred}} = -9.81 \times \frac{1}{60} = -0.163500\,\text{m/s}, \qquad \Delta y_{\text{grav}} = -9.81 \times \frac{1}{3600} = -0.0027250\,\text{m} = -2.7250\,\text{mm}$$
   Predicted positions: $y_1 = 0.4972750\,\text{m},\; y_2 = 1.4972750\,\text{m},\; y_3 = 2.4972750\,\text{m}$.
2. **`solve_positions` (1 bottom-up sweep)**:
   - **`(Floor, Ball 1)`**: $d_{f1} = 0.0027250\,\text{m}$, $w_{\text{floor}} = 0 \implies$ Ball 1 moves all the way back to $y_1 = 0.5000000\,\text{m}$.
   - **`(Ball 1, Ball 2)`**: $d_{12} = 1.0 - (1.4972750 - 0.5000000) = 0.0027250\,\text{m}$, split $50/50$ ($\pm 0.0013625\,\text{m}$) $\implies$ Ball 1 is shoved back down to **$y_1 = 0.4986375\,\text{m}$ ($1.3625\,\text{mm}$ inside the floor!)**, Ball 2 rises to $1.4986375\,\text{m}$.
   - **`(Ball 2, Ball 3)`**: $d_{23} = 0.0013625\,\text{m}$, split $50/50$ ($\pm 0.00068125\,\text{m}$) $\implies$ Ball 2 drops to **$y_2 = 1.49795625\,\text{m}$ (re-opening $0.68125\,\text{mm}$ overlap with Ball 1!)**, Ball 3 rises to $2.49795625\,\text{m}$.
3. **`update_velocities` & `solve_velocities`**:
   Dividing by $\frac{1}{60}\,\text{s}$ gives $v_1 = -0.081750\,\text{m/s}$ and $v_2 = v_3 = -0.122625\,\text{m/s}$. In `solve_velocities` ($e = 0$), `(Floor, 1)` zeroes $v_1 \to 0$; `(1, 2)` averages $(0, -0.122625)$ to $-0.0613125\,\text{m/s}$; `(2, 3)` averages $(-0.0613125, -0.122625)$ to **$-0.091969\,\text{m/s}$**. Our "resting" stack ends frame 1 embedded in concrete and falling at $9.2\,\text{cm/s}$!

### Case B: 10 Substeps ($h = \frac{1}{600}\,\text{s}$) & 12 Substeps ($h = \frac{1}{720}\,\text{s}$)

Across the exact same $\frac{1}{60}\,\text{s}$ frame, subdividing into $N = 10$ or $N = 12$ shrinks each substep's gravity drop by $100\times$–$144\times$ and gives floor support 10–12 waves upward:

| Metric at $t = \frac{1}{60}\,\text{s}$ | 1 Full Step ($N = 1,\; h = \frac{1}{60}\,\text{s}$) | 10 Substeps ($N = 10,\; h = \frac{1}{600}\,\text{s}$) | Default 12 Substeps ($N = 12,\; h = \frac{1}{720}\,\text{s}$) |
| :--- | :---: | :---: | :---: |
| Per-substep gravity drop $|g|h^2$ | $2.72500\,\text{mm}$ | $0.02725\,\text{mm}$ (**$100\times$ smaller**) | $0.01892\,\text{mm}$ (**$144\times$ smaller**) |
| Ball 1 center $y_1$ | $0.4986375\,\text{m}$ | $0.4999477\,\text{m}$ | $0.4999649\,\text{m}$ |
| **Floor–Ball 1 overlap** | **$1.36250\,\text{mm}$** | **$0.05233\,\text{mm}$** (**$26.0\times$ smaller**) | **$0.03510\,\text{mm}$** (**$38.8\times$ smaller**) |
| **Ball 1–Ball 2 overlap** | **$0.68125\,\text{mm}$** | **$0.02616\,\text{mm}$** (**$26.0\times$ smaller**) | **$0.01755\,\text{mm}$** (**$38.8\times$ smaller**) |
| Peak spurious speed $\max |v_i|$ | **$0.091969\,\text{m/s}$** | **$0.002510\,\text{m/s}$** (**$36.6\times$ smaller**) | **$0.000173\,\text{m/s}$** (**$531\times$ smaller**) |

At $N = 12$, floor overlap drops to $35\,\mu\text{m}$ and drift velocity drops **$531\times$** to $0.17\,\text{mm/s}$.

---

## How Production Engines Do It: MLCP, Jacobi vs. Gauss-Seidel, Warm Starting & TGS

Now that our substepped solver is up and running, let's zoom out and see how commercial game engines and robotics simulators tackle this exact stacking problem.

### 1. Complementarity (`MLCP`) Explained Without Jargon

Picture ten heavy encyclopedias stacked on a soft tablecloth where Book 1 has pressed $2\,\text{mm}$ into the cloth. Slide a thin shim under Book 1 to lift it $2\,\text{mm}$ and Book 1 pushes into Book 2, Book 2 into Book 3, all the way to Book 10. Worse, contacts act like **one-way switches** rather than bolted linear equations ($A\mathbf{x} = \mathbf{b}$):
1. **No overlap**: gap $C \ge 0$;
2. **Push only, never pull**: dry wood isn't glue, so normal impulse $\lambda \ge 0$;
3. **Either-or switching (complementarity)**: either two bodies touch ($C = 0$) with push $\lambda \ge 0$, *or* a gap opens ($C > 0$) and the push drops strictly to $\lambda = 0$ ($C \cdot \lambda = 0$).

That trio of rules is all the academic term **Mixed Linear Complementarity Problem (MLCP)** means: *solve a web of coupled pushes that prevents overlap without ever acting like glue.*

### 2. Four Solver Families Across Industry Engines

![Four stacking solver strategies across engines: Jacobi parallel snapshot, Gauss-Seidel sequential wave, Warm Starting cached impulses, and TGS/XPBD substepping](images/svg/ch03-jacobi-vs-gs-vs-warmstart.svg)

- **Global Matrix Solvers (`MuJoCo`)**: Robotics simulators like **`MuJoCo`** assemble the coupled contact matrix across the mechanism and factorize it globally (via Newton / Cholesky methods), keeping robot grippers rock-solid even under heavy loads. Because dense factorization scales up to $O(n^3)$, an action game blasting 3,000 crates apart in a $2\,\text{ms}$ budget turns instead to iterative relaxation.
- **Jacobi Parallel Snapshot vs. Gauss-Seidel Sequential Wave + Graph Coloring**:
  Imagine ten people in a line spacing themselves out. In **Jacobi iteration**, everyone reads a **frozen snapshot from 1 second ago** and moves simultaneously—zero read/write conflicts for GPU compute shaders (**`PhysX` GPU** cloth/particles), though ~2× slower convergence and needing mass-splitting under-relaxation. In **Gauss-Seidel iteration** (what we just coded), each pair updates in place so the next pair sees fresh positions immediately (~2× faster on CPU). To parallelize Gauss-Seidel across CPU threads and SIMD lanes, **`Jolt Physics`, `Rapier`, [`Box2D v3`](https://box2d.org/posts/2024/02/solver2d/), and [`Avian`](https://github.com/Jondolf/avian)** use **Graph Coloring**: coloring non-touching contacts like red/black squares on a chessboard so all red contacts run Jacobi-parallel, then all black contacts read the fresh red updates!
- **[Erin Catto](https://box2d.org/publications/)'s Warm Starting (`Box2D v2` / `Rapier` / `Jolt` / [`Bullet`](https://github.com/bulletphysics/bullet3))**:
  How did *Angry Birds* (**`Box2D v2`**) hold 15-story towers steady at 60 Hz with 8 velocity iterations and *no* substepping? **In a resting tower, Frame 101's support forces are $99\%$ identical to Frame 100's!** `Box2D`, `Rapier`, and `Jolt` label each contact point with a geometric **Contact Feature ID**, cache yesterday's converged impulse $\lambda$, and **re-apply it before Iteration 1 of the new frame**—starting every frame $95\%$ pre-solved!
- **Modern Convergence on Substepping — TGS & XPBD (`PhysX 5` / `Box2D v3` / `Avian`)**:
  When explosions or fast-swinging chains break and reform contacts across a big $16.67\,\text{ms}$ step, stale warm-started impulses can push along outdated directions. Over the past five years the industry converged on small steps: NVIDIA rebuilt **`PhysX 5`** around **TGS (Temporal Gauss-Seidel)** substeps, and in 2024 Erin Catto redesigned **`Box2D v3`** around **substepping** (defaulting to 4 substeps with soft constraints and light warm starting), converging right alongside **XPBD (`Avian`, `bevy_newton`)**.

```admonish warning title="The Universal Iterative Boss Fight: Mass-Ratio Collapse (1,000 kg Tank on a 1 kg Crate)"
Resting a $1\,\text{kg}$ crate *atop* a $1000\,\text{kg}$ tank is easy; dropping a **$1000\,\text{kg}$ tank onto a $1\,\text{kg}$ cardboard crate** crushes iterative solvers in almost every game engine!
Check the inverse-mass split: $w_{\text{crate}} = 1.0,\; w_{\text{tank}} = 0.001$. Resolving `(Crate, Tank)` shoves the crate $\frac{1.0}{1.001} \approx \mathbf{99.9\%}$ into the floor while lifting the tank only **$\frac{0.001}{1.001} \approx 0.1\%$**—requiring ~1,000 Gauss-Seidel sweeps to transmit floor support upward!
**Production remedies**: (1) keep gameplay dynamic mass ratios within **$10:1$**; (2) raise `SubstepCount` (`20 – 32`) for heavy chains; or (3) use `MuJoCo` / [Featherstone](https://link.springer.com/book/10.1007/978-1-4899-7560-7) reduced-coordinate articulations (Chapter 08) when true $1000:1$ leverage is required.
```

---

## Hands-On Experiments

1. **Drop live from 12 substeps down to 1 (`part3_stacking`)**:
   Run `cargo run --example part3_stacking` and press **`[Down]`** until the top-left HUD reads `Substeps: 1`. Watch the four 10-ball columns visibly compress into the floor and shudder; press **`[Up]`** back to `12` and watch the solver pump every column back to full height.
2. **Stress-test a 25-story ball column & top-heavy mass ratio**:
   In `examples/part3_stacking.rs`, extend the rail height to `15.0`, set camera `scale: 0.035`, and change `for row in 0..10` to `0..25` to find the minimum stable `SubstepCount`; then set `mass: Mass(30.0)` on the top ball (`row == 24`) to feel mass-ratio stress first-hand.
3. **Trigger the missing-margin broadphase bug**:
   Temporarily set `AABB_VEL_MARGIN_FACTOR` to `0.0` in `src/collision.rs` and fire a ball from $y = 8.0\,\text{m}$ at `Vec2::new(0.0, -25.0)` into the stack to witness mid-frame substep tunneling and next-frame popping—then restore `2.0`.

Look back at that placeholder arm we left at the bottom of `solve_positions`: `_ => None // Box-vs-Box arrives in Chapter 04`. Next, let's fill it in by hand-coding **unified collider dispatch, 4-axis Separating Axis Theorem (SAT), and Sutherland-Hodgman edge clipping**!
