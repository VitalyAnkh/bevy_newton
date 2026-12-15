# Introduction: Why Build a Physics Engine from Scratch?

<!-- toc -->

![bevy_newton XPBD Physics Sandbox](images/hero-xpbd-engine.png)

Drop twenty rigid balls onto a flat floor at 60 frames per second and ask them to bounce, collide, and settle into a neat pile. On paper, high-school mechanics says $\mathbf{F} = m\mathbf{a}$ is all you need. In actual code, trouble shows up by frame three: either the balls tunnel straight through the floor, or they rocket off the screen at ten times their impact speed as if they stepped on a landmine. Even after you tame a single bouncing ball, stack five crates on top of one another and watch the bottom crate twitch, compress, and detonate the entire stack within seconds.

The Rust ecosystem already has capable 2D physics engines such as `rapier2d` and `avian2d`. For many games, adding a dependency and attaching two components is the right call. Yet the moment your gameplay leans heavily on custom physics—rock-solid block towers, calibrated spring joints, zero-creep static friction on ramps, or tight coupling between rigid bodies, ropes, and soft bodies—treating the solver as an opaque black box gets painful fast. Without knowing what happens inside a solver substep, tuning mass ratios, solver iterations, and stiffness feels like turning unlabeled dials in the dark.

This book takes a direct route: **we will build `bevy_newton`, a complete, readable 2D Extended Position-Based Dynamics (XPBD) rigid-body physics engine in pure safe Rust on top of Bevy `0.20`.**

Our curriculum draws inspiration from Johan Helsing's classic 2022 blog series *Making a physics engine with Bevy*—the series that sparked `bevy_xpbd` and eventually evolved into the community flagship **Avian** physics engine. Four years is an eternity in Bevy's lifecycle: schedules, component requirements, safe multi-entity queries, and 2D mesh rendering have all changed from the ground up. We keep Johan's step-by-step physical intuition while rebuilding the entire architecture cleanly for **Bevy `0.20` (Rust 2024 Edition)**, expanding it with complete box-box SAT clipping, compliant distance joints, and a native Gizmo/snapshot debugger. The entire core crate fits in roughly 1,500 lines of code with zero `unsafe` blocks, small enough to hold every dot product and impulse projection in your head.

---

## Three Generations of Real-Time Game Physics

Before writing a single component, we need to understand why position-based solvers work so well—and why the most obvious force-based approach blows up at standard game framerates.

### 1. Force-Based Penalty Springs

Real-world solids are never infinitely rigid; when two billiard balls collide, microscopic elastic deformation creates a repulsive contact force. The penalty method mimics this directly: allow colliding bodies to overlap slightly by a penetration depth $d > 0$, apply a Hookean restoring spring force

$$
F = k \cdot d
$$

with stiffness $k$ (in $\text{N/m}$), divide by mass to get acceleration $a = F / m$, and integrate velocity and position over $\Delta t$.

That sounds clean until you plug in real 60 Hz numbers.

#### Worked Numerical Example: Why a Stiff Penalty Floor Explodes at 60 Hz

Suppose a $m = 1.0\,\text{kg}$ ball falls vertically at $v_{\text{in}} = -2.0\,\text{m/s}$ toward a rigid floor at $y = 0$. Our simulation runs at 60 Hz, giving a fixed timestep of $\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$.

To keep resting objects from visibly sinking into the floor, we need a stiff spring. Pick a typical stiff contact constant $k = 54{,}000\,\text{N/m}$ (under $9.81\,\text{N}$ of gravity, static sag is about $0.18\,\text{mm}$—visually solid).

Now suppose between two discrete frames the falling ball steps $d = 0.02\,\text{m}$ ($2\,\text{cm}$) below $y = 0$. Follow the arithmetic for the very next tick:

1. **Penalty restoring force**:

$$
F = k \cdot d = 54{,}000 \times 0.02 = 1080\,\text{N}
$$

2. **Upward contact acceleration** (setting aside the tiny $-9.81\,\text{m/s}^2$ gravity term for clarity):

$$
a = \frac{F}{m} = \frac{1080}{1.0} = 1080\,\text{m/s}^2
$$

3. **Single-step semi-implicit Euler velocity update**:

$$
v_{\text{out}} = v_{\text{in}} + a \cdot \Delta t = -2.0 + 1080 \times \frac{1}{60} = -2.0 + 18.0 = +16.0\,\text{m/s}
$$

Look at what just happened. The ball struck the floor at $2.0\,\text{m/s}$ (initial kinetic energy $E_k = \frac{1}{2}(1.0)(-2.0)^2 = 2.0\,\text{J}$). Because discrete sampling caught it $2\,\text{cm}$ inside the floor, the solver pushed upward with the full $1080\,\text{N}$ across the entire $16.67\,\text{ms}$ tick, launching the ball skyward at **$+16.0\,\text{m/s}$** ($E_k = 128.0\,\text{J}$)—**a 64× kinetic energy explosion in a single frame!**

Numerical analysis tells us why. A harmonic oscillator with natural angular frequency $\omega = \sqrt{k / m} = \sqrt{54{,}000} \approx 232.38\,\text{rad/s}$ integrated with explicit or semi-implicit Euler diverges unless the timestep obeys the stability limit:

$$
\Delta t_{\text{crit}} = \frac{2}{\omega} \approx 8.61\,\text{ms}
$$

At $16.67\,\text{ms}$ per frame, we are nearly twice past the stability boundary. Lowering $k$ by 10× stops the explosion, at the cost of turning concrete floors into trampolines and marshmallows. That fundamental Catch-22 is why serious rigid-body engines abandoned pure penalty forces decades ago.

![60 Hz Penalty-Spring Overshoot Blowup vs. XPBD Direct Position Projection](images/svg/ch00-penalty-spring-overshoot.svg)

### 2. Impulse-Based Velocity Solvers (Box2D, Bullet, Rapier)

Classical rigid-body engines bypass contact force integration altogether. Instead of integrating $F = kd$ over $\Delta t$, an impulse solver treats collisions as instantaneous velocity jumps $\Delta \mathbf{v} = \frac{j}{m}\mathbf{n}$. Non-penetration constraints are differentiated into velocity space ($v_n \ge 0$ at contact points), and an iterative Projected Gauss-Seidel (PGS) loop adjusts velocities across all contacts before advancing positions.

Impulse solvers conquered 2D and 3D games for good reason: they don't explode on stiff contacts. Their weak spot is **positional drift**. Because constraints are enforced on *velocities* rather than *positions*, small numerical errors accumulate frame after frame, causing stacked boxes to slowly sink into one another. Fixing drift requires Baumgarte stabilization (which feeds positional error back into velocity and can inject phantom bounce) or split pseudo-velocity passes. Extending a rigid impulse solver to interact tightly with soft bodies, cloth, or compliant joints also multiplies Jacobian and solver complexity rapidly.

### 3. Position-Based Dynamics (PBD) and XPBD

Introduced by Matthias Müller and colleagues in 2006, **Position-Based Dynamics (PBD)** turns the classical pipeline upside down:

- **Positions come first**: integrate external forces (like gravity) to predict a tentative position $\tilde{\mathbf{x}}$. If two bodies overlap by $0.02\,\text{m}$, skip forces and velocity impulses—**project their positions apart immediately in proportion to their inverse masses so the overlap vanishes on the spot.**
- **Velocities are derived from moved positions**: once every positional constraint is satisfied, compute the new velocity directly from where the body actually moved during the step:

$$
\mathbf{v} = \frac{\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}}{\Delta t}
$$

Operating directly on positions wipes out positional drift by construction and prevents the overshoot instability of explicit penalty springs, giving the simulation implicit-like stability even under violent impacts.

Classic PBD originally suffered from two drawbacks: constraint stiffness depended awkwardly on iteration count and framerate (cranking iterations or FPS made springs stiffer), and pure position projection offered no clean way to model exact coefficients of restitution or kinetic friction.

Between 2016 and 2020, Miles Macklin and Matthias Müller solved both issues with **XPBD (Extended Position-Based Dynamics)** and **substepped rigid-body simulation**:

1. **Physical Compliance $\alpha = 1 / k$**: by scaling inverse stiffness with $\tilde{\alpha} = \alpha / \Delta t^2$ inside the Lagrange multiplier update, infinitely rigid contacts ($\alpha = 0$) and physically calibrated Hookean springs ($\alpha > 0$) share one unified formula whose effective stiffness stays invariant across framerates and substep counts.
2. **Two-Pass Position + Velocity Solve**: `solve_positions` eliminates geometric overlap, locks static friction contacts, and projects joints; immediately after `update_velocities`, a dedicated `solve_velocities` pass compares post-projection velocities against cached pre-solve velocities (`PreSolveVel`) to apply exact elastic restitution and dynamic Coulomb friction.

| Dimension | Penalty Springs | Impulse Solvers (Box2D / Rapier) | XPBD (`bevy_newton`) |
| :--- | :--- | :--- | :--- |
| **Primary State** | Forces $\mathbf{F} \to$ accelerations $\mathbf{a}$ | Velocities $\mathbf{v}$ & impulses $j$ | Positions $\mathbf{x}$, orientations $\theta$ & multipliers $\lambda$ |
| **Overlap Removal** | Pushed back next frame by spring force | Baumgarte velocity bias or split impulse | Projected directly out of overlap this step |
| **Large-Step Stability** | Poor (high stiffness overshoots & explodes) | Good (aggressive Baumgarte can add jitter) | Excellent (implicit velocity derivation damps blowups) |
| **Physical Stiffness** | Direct Hooke constant $k$ | Soft constraints need CFM/ERP conversion | Compliance $\alpha = 1/k$, timestep-independent |
| **Implementation Complexity** | Tiny, but unusable for stiff solids | Heavy (Jacobians, warm-starting, split impulses) | Direct (geometric projection + momentum reflection) |

```admonish note title="The Two Foundational XPBD Papers"
If you want to read the academic papers alongside our Rust implementation, two readable papers cover almost everything we build in this book:
1. Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), *XPBD: Position-Based Simulation of Compliant Constrained Dynamics* — introduces $\tilde{\alpha} = \alpha / \Delta t^2$ for timestep-independent constraint compliance.
2. Matthias Müller et al. (2020), *Detailed Rigid Body Simulation with Extended Position Based Dynamics* — lays out the substepped rigid-body loop pairing `solve_positions` and `solve_velocities`, which `bevy_newton` implements in 2D.
```

---

## Why XPBD Maps Naturally onto Bevy's ECS

Traditional object-oriented physics engines often pack everything into a monolithic `RigidBody` class: transform, linear and angular velocity, collider pointer, material properties, sleep state, and contact linked lists all sitting behind heap pointers. Iterating over thousands of bodies chases pointers across memory.

XPBD splits simulation into narrow, sequential data passes—one pass touches only positions and gravity, another resolves contact geometry, another derives velocities from `Pos` and `PrevPos`. That flat pipeline aligns directly with Bevy's **Entity-Component-System (ECS)** architecture:

- **Entities** are lightweight integer IDs.
- **Components** are small, flat data structs—`Pos(Vec2)`, `PrevPos(Vec2)`, `Rot`, `Vel(Vec2)`, `Mass(f32)`, `Restitution(f32)`—packed contiguously inside Bevy archetype tables.
- **Systems** are plain Rust functions scheduled in deterministic order, querying only the exact component slices each stage needs.

![ECS and XPBD FixedUpdate Pipeline](images/svg/ecs-xpbd-pipeline.svg)

In `bevy_newton`, the entire simulation runs inside Bevy's **`FixedUpdate`** schedule at `DELTA_TIME = 1.0 / 60.0` seconds. Once per fixed tick, a broadphase pass collects candidate pairs, and `run_substep_schedule` drives a dedicated custom sub-schedule (`PhysicsSubstepSchedule`) `N` times (`DEFAULT_SUBSTEPS = 12`, giving $\Delta t_{\text{sub}} = \frac{1}{720}\,\text{s}$):

```mermaid
flowchart TD
    Start(["FixedUpdate Tick (dt = 1/60 s)"]) --> Gate{"physics_should_run?<br/>(Unpaused or StepOnce)"}
    Gate -- "No" --> End(["Skip physics tick"])
    Gate -- "Yes" --> Broad["Broadphase Pair Collection (PhysicsSet::Broadphase)<br/>update_aabbs -> collect_collision_pairs"]
    Broad --> SubLoop["Enter run_substep_schedule<br/>Loop N times (sub_dt = dt / N)"]

    subgraph Substep["PhysicsSubstepSchedule (Single Substep)"]
        direction TB
        S1["① integrate<br/>Save PrevPos/PrevRot, integrate gravity, cache PreSolveVel"] --> S2["② solve_positions<br/>Narrowphase contacts, inverse-mass position pushout + static friction"]
        S2 --> S3["③ solve_distance_joints<br/>Project compliant distance joints (alpha / sub_dt^2)"]
        S3 --> S4["④ update_velocities<br/>Derive implicit Vel & AngVel from (Pos - PrevPos) / sub_dt"]
        S4 --> S5["⑤ solve_velocities<br/>Reflect restitution using PreSolveVel + clamp dynamic friction"]
    end

    SubLoop --> Substep
    Substep --> NextSub{"Completed N substeps?"}
    NextSub -- "No" --> Substep
    NextSub -- "Yes" --> Sync["Render Sync (PhysicsSet::SyncTransforms)<br/>sync_transforms (Pos/Rot -> Transform) & consume_step_once"]
    Sync --> End
```

Two architectural choices in this pipeline pay dividends throughout the book:

1. **Decoupling 2D physics state from Bevy's 3D `Transform`**: Bevy's `Transform` carries a `Vec3` translation, a 3D `Quat` rotation, and a `Vec3` scale. Touching all 40 bytes twelve times per frame for pure 2D math wastes bandwidth and invites accidental Z-axis bugs. Instead, all twelve substeps operate exclusively on compact 2D `Pos(Vec2)` and `Rot { cos, sin }` components, and `sync_transforms` copies the final state out to `Transform` once at the end of the fixed tick. Keeping `Pos` separate also makes visual frame interpolation trivial if you ever render on a 144 Hz monitor.
2. **Frame-level broadphase, substep-level narrowphase**: `update_aabbs` and `collect_collision_pairs` build the candidate pair list once per 60 Hz tick using slightly expanded bounding boxes, while the inner substep loop focuses purely on fast arithmetic over those candidate pairs.

---

## What Changed from Bevy 0.6/0.7 (2022) to Bevy 0.20 (Today)

If you ever tried compiling Johan Helsing's 2022 code snippets against a recent Bevy release, `rustc` probably greeted you with dozens of missing trait and bundle errors before line 20. `bevy_newton` targets **Bevy `0.20` on Rust 2024 Edition**, taking full advantage of modern ECS features that did not exist four years ago:

| Subsystem | 2022 Tutorial (Bevy 0.6 / 0.7) | `bevy_newton` (Bevy 0.20) | Why It Matters |
| :--- | :--- | :--- | :--- |
| **Fixed Timestep & Substeps** | Manual `SystemStage::parallel()` + `FixedTimestep` run criteria | Built-in `FixedUpdate` + `Time::<Fixed>` + custom `#[derive(ScheduleLabel)] PhysicsSubstepSchedule` | Engine-managed time accumulator; substeps run as a clean first-class Bevy schedule |
| **Spawning & Component Defaults** | `.spawn_bundle(PbrBundle { .. }).insert_bundle(ParticleBundle { .. })` | Tuple spawning `commands.spawn((..))` + **Required Components** `#[require(Pos, PrevPos, Mass, ..)]` | Spawning `DynamicBody` automatically attaches every required physics state component |
| **Mutable Pair Access** | `unsafe { query.get_unchecked(a) }` with manual assertions | 100% safe `query.get_many_mut([entity_a, entity_b])` | Checked disjoint mutable borrows—**zero `unsafe` blocks anywhere in `bevy_newton`** |
| **2D Shape Rendering** | 3D `PbrBundle` + `Icosphere` + unlit `StandardMaterial` workaround | Native 2D `Camera2d` + `Mesh2d(meshes.add(Circle::new(r)))` + `MeshMaterial2d` | True 2D orthographic pipeline without 3D tangent/normal overhead |
| **Debugging & Inspection** | External `bevy_editor_pls` (frequently broken across Bevy upgrades) | Native Bevy `Gizmos` wireframes/arrows + `serde_json` deterministic world snapshots (`NewtonDebugPlugin`) | Zero fragile UI dependencies; pause (`Space`), single-step (`S`), and save/load (`K`/`L`) out of the box |

```admonish tip title="Required Components, Builders, and Bundles All Work Together"
Bevy `0.20`'s Required Components (`#[require(...)]`) eliminate silent "forgot to attach `PreSolveVel`" bugs: inserting `DynamicBody` alongside `CircleCollider::new(0.5)` automatically populates `Pos`, `PrevPos`, `Vel`, `Mass`, `Restitution`, `Friction`, and more with sensible defaults. When you also want initial velocity automatically encoded into `PrevPos`, or moment of inertia computed from collider dimensions, `bevy_newton` provides ergonomic builders (`DynamicCircleBuilder`, `DynamicBoxBuilder`) as well as classic bundles (`ParticleBundle`). We will see both styles in Chapters 01 and 05.
```

![Bevy 0.20 Flat ECS Archetype Storage and Required Components Expansion](images/svg/ecs-component-storage.svg)

---

## Roadmap: An 8-Chapter Progression Driven by Real Failure Modes

Rather than dumping the final 1,500-line engine on page one, each chapter introduces only what we need, exposes a concrete physical failure mode at the end, and derives the exact math needed to fix it in the next chapter. Every chapter pairs directly with a runnable example in `examples/`:

1. **Chapter 01 — Ball Collisions & the Core XPBD Loop** (`part1_ball_collisions`)
   Start from freefall particles with `Pos` and `PrevPos`, split the XPBD pipeline into `integrate -> solve_positions -> update_velocities -> solve_velocities`, derive inverse-mass weighted circle pushout, and see why `PreSolveVel` is essential for momentum-conserving elastic bounce.
2. **Chapter 02 — Static Boxes, AABBs & the Marble Pour** (`part2_static_boxes`)
   Represent immovable walls cleanly with zero inverse mass ($w = 0$, `StaticBody`), derive circle-vs-AABB clamping for exterior hits *plus* shallowest-face pushout when fast balls tunnel inside a box, and build the classic continuous Marble Pour demo.
3. **Chapter 03 — Stacking Stability & Substepping** (`part3_stacking`)
   Stack ten balls vertically at 60 Hz and watch the bottom layers squash and jitter. Analyze why sequential Gauss-Seidel passes propagate floor support too slowly at $\Delta t = 1/60\,\text{s}$, and introduce `PhysicsSubstepSchedule` ($N = 12$) to make tall towers rock-solid.
4. **Chapter 04 — Dynamic Boxes & the Separating Axis Theorem (SAT)** (`part4_dynamic_boxes`)
   Graduate from static AABBs to moving boxes colliding with balls and other boxes using 4-axis SAT minimum penetration tests and Sutherland-Hodgman contact manifold clipping.
5. **Chapter 05 — 2D Rotational Dynamics & Body Builders** (`part5_spinning`)
   Cure "ice-hockey bricks" that refuse to spin on corner hits. Introduce unit-circle rotors `Rot { cos, sin }`, moments of inertia $I$, lever-arm cross products $\mathbf{r} \times \mathbf{n}$, and generalized inverse mass.
6. **Chapter 06 — Physics Debugging, Single-Stepping & Snapshots** (`part6_debugging`)
   Stop guessing at 60 FPS bugs. Build `NewtonDebugPlugin` with Bevy `Gizmos` for live collider outlines, velocity vectors, and contact normals, plus frame-by-frame stepping, mouse click-drag flinging, and deterministic JSON state save/restore.
7. **Chapter 07 — Static & Dynamic Coulomb Friction** (`part7_friction`)
   Stop blocks from sliding down gentle ramps like greased ice. Enforce tangential position locks inside the Coulomb friction cone $|\Delta \lambda_t| \le \mu_s \lambda_n$ during `solve_positions` and damp kinetic slip during `solve_velocities`.
8. **Chapter 08 — XPBD Compliance & Engine Architecture Evolution** (`part8_joints_compliance`)
   Put the **X** in XPBD with compliant distance joints ($\tilde{\alpha} = \alpha / \Delta t^2$) for suspension bridges and pendulums, then survey spatial-hash broadphases, island sleeping, continuous collision detection (CCD), and how these ideas scale up in **Avian**.

---

## Quickstart & Warm-Up Experiments

Before moving on to Chapter 01, verify that your local toolchain compiles the test suite and opens the minimal quickstart window:

```bash
# Run headless physics integration tests (freefall, elastic momentum, stacking, SAT, rotation, friction)
cargo test

# Launch the minimal 30-line quickstart window
cargo run --example simple
```

Peek inside `examples/simple.rs` to see how clean a complete `bevy_newton` scene looks on Bevy `0.20`:

```rust
use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    commands.spawn((
        Camera2d,
        Projection::Orthographic(OrthographicProjection {
            scale: 0.02,
            ..OrthographicProjection::default_2d()
        }),
    ));

    // Static floor (w = 0)
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(14.0, 0.8))),
        MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
        StaticBoxBuilder::from_wh(14.0, 0.8)
            .pos(Vec2::new(0.0, -3.5))
            .build(),
    ));

    // Bouncing ball
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.5))),
        MeshMaterial2d(materials.add(Color::srgb(0.22, 0.78, 0.96))),
        DynamicCircleBuilder::new(0.5)
            .pos(Vec2::new(-1.5, 3.0))
            .vel(Vec2::new(1.2, 0.0))
            .restitution(0.75)
            .build(),
    ));
}
```

```admonish warning title="Use Optimization Flags for Multi-Body Demos"
Physics solvers and 2D mesh rendering run tight floating-point loops every frame. If high-entity scenes like the Marble Pour or tall block stacks feel sluggish in an unoptimized debug build, run with `--release` (for instance `cargo run --release --example part2_static_boxes`) or set `[profile.dev.package."*"] opt-level = 3` in `Cargo.toml`.
```

### Exercises to Try Before Chapter 01

1. **Compute the maximum safe penalty stiffness**: revisit our 60 Hz penalty-spring calculation ($\Delta t = \frac{1}{60}\,\text{s}$, $m = 1.0\,\text{kg}$). What is the largest spring constant $k$ (in $\text{N/m}$) that satisfies Euler's stability condition $\Delta t < \frac{2}{\sqrt{k/m}}$? At that maximum safe stiffness, how many millimeters would a $10\,\text{kg}$ ball sink into the floor just sitting at rest under $g = 9.81\,\text{m/s}^2$?
2. **Observe fixed timestep decoupling**: open `examples/simple.rs` and add `.insert_resource(Time::<Fixed>::from_seconds(1.0 / 10.0))` right after `.add_plugins((DefaultPlugins, NewtonPlugin))` (overriding `NewtonPlugin`'s internal `1.0 / 60.0` clock so physics runs at 10 Hz while rendering continues at 60+ FPS). Watch the ball step visibly across the screen. Now think carefully: under default `SubstepCount(12)`, `PrevPos` only records the start of the *12th substep* rather than the start of the `FixedUpdate` tick—so besides testing at `SubstepCount(1)`, what extra tick-level snapshot component (e.g., `FramePrevPos` captured right before `run_substep_schedule`) would `sync_transforms` need to interpolate smoothly using `Time::<Fixed>::overstep_fraction()`?

With the big picture in place, turn to Chapter 01—it is time to put two balls on a collision course and solve our first XPBD constraint.
