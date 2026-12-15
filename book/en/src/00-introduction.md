# Introduction: Why Build a Physics Engine from Scratch?

<!-- toc -->

![bevy_newton XPBD Physics Sandbox](images/hero-xpbd-engine.png)

Drop twenty rigid balls onto a flat floor at 60 frames per second and ask them to bounce, collide, and settle into a neat pile. On paper, high-school mechanics says $\mathbf{F} = m\mathbf{a}$ is all you need. In actual code, trouble shows up by frame three: either the balls tunnel straight through the floor, or they rocket off the screen at ten times their impact speed as if they stepped on a landmine. Even after you tame a single bouncing ball, stack five crates on top of one another and watch the bottom crate twitch, compress, and detonate the entire stack within seconds.

You can always add [`rapier2d`](https://rapier.rs/) or [`avian2d`](https://github.com/Jondolf/avian) to `Cargo.toml` and get moving fast—yet as long as a physics engine remains a black box, debugging why high mass ratios stretch joints or why smaller substeps beat extra solver iterations feels like turning unlabeled dials in the dark.

This book follows one unbroken thread: **starting from an empty `cargo new` directory, we will hand-type a complete, zero-`unsafe` 2D Extended Position-Based Dynamics (XPBD) rigid-body physics engine step by step on [Bevy](https://bevyengine.org/) `0.20`—and right after getting each feature running on screen, we will open the hood on [`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/), [`Jolt Physics`](https://github.com/jrouwe/JoltPhysics), [`PhysX 5`](https://github.com/NVIDIA-Omniverse/PhysX), and [`Avian`](https://github.com/Jondolf/avian) so you understand how the entire game-physics industry works from first principles.**

### Chapter Build Roadmap

1. **Step 1 (Launch Our First Falling Ball)**: Create a fresh library crate (`cargo new --lib my_xpbd`), hand-type a ~45-line minimal Verlet/PBD core (`Pos`, `PrevPos`, `Mass`, `Gravity`, and `NewtonPlugin` in `FixedUpdate`) plus `examples/ball.rs`, run our first parabolic trajectory on screen, and unpack every single line of Bevy `0.20` and position-difference math.
2. **Step 2 (Universal Engine Anatomy & Numerical Integrators)**: See where those 45 lines sit inside the universal 4-stage `16.67 ms` loop of every physics engine, and compare Explicit Euler, Implicit Euler, Symplectic Euler, Verlet/XPBD, and why rigid-body collisions break 4th-order `RK4`.
3. **Step 3 (Three Generations of Contact Solvers)**: Work through the exact numbers of a 60 Hz penalty-spring `64×` energy blowup, then compare Erin Catto's Sequential Impulses (`Box2D`/`Rapier`/`Jolt`) against XPBD and modern `TGS` substepping (`PhysX 5` / `Box2D v3`).
4. **Step 4 (Bevy 0.20 ECS Architecture & the 8-Chapter Blueprint)**: Preview how our 45-line seed grows across Chapters 01–08, review key Bevy `0.6 -> 0.20` modernizations, and verify the companion `bevy_newton` repository.

After typing Step 1 of this chapter, your `my_xpbd/` workspace layout looks like this:

```text
my_xpbd/
├── Cargo.toml        # <-- NEW: crate manifest & Bevy 0.20 dependency
├── src/
│   └── lib.rs        # <-- NEW: 45-line minimal physics core (Pos, PrevPos, Mass, Gravity, NewtonPlugin)
└── examples/
    └── ball.rs       # <-- NEW: our first parabolic falling-ball window demo
```

---

## Step 1: Hand-Coding Our First Parabolic Ball from `cargo new`

Before surveying theory, let's put real physical motion on screen. Open a terminal and create a brand-new Rust library crate called `my_xpbd` (if you also cloned the finished companion repository [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton), a note at the end of the chapter maps every step directly onto its modules):

```bash
cargo new --lib my_xpbd
cd my_xpbd
```

Open `Cargo.toml`, target Rust `2024` Edition, add [`bevy = "0.20"`](https://crates.io/crates/bevy), include a dev profile override so Bevy's renderer runs at full speed while local code builds fast, and append an empty `[workspace]` table so `my_xpbd` compiles cleanly as a standalone crate anywhere on disk:

**📄 File: `my_xpbd/Cargo.toml` (replace the generated `Cargo.toml` with the following)**
<!-- @step file="Cargo.toml" action="write" -->
```toml
[package]
name = "my_xpbd"
version = "0.1.0"
edition = "2024"

[dependencies]
bevy = "0.20"

# Optimize third-party dependencies (like Bevy) while keeping local builds fast
[profile.dev.package."*"]
opt-level = 3

[workspace]
```

### 1. Typing the 45-Line Minimal Physics Core (`src/lib.rs`)

Delete the starter test in `src/lib.rs` and type in this complete minimal engine:

**📄 File: `my_xpbd/src/lib.rs` (replace the starter template with our minimal physics core)**
<!-- @step file="src/lib.rs" action="write" -->
```rust
use bevy::prelude::*;

/// Fixed physics timestep: 60 ticks per second (~16.67 ms)
pub const DELTA_TIME: f32 = 1.0 / 60.0;

/// World-space 2D position (in meters)
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Pos(pub Vec2);

/// Position on the previous physics step, used to derive velocity from displacement
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PrevPos(pub Vec2);

/// Body mass (in kilograms), defaulting to 1.0 kg
#[derive(Component, Debug, Clone, Copy)]
pub struct Mass(pub f32);

impl Default for Mass {
    fn default() -> Self {
        Self(1.0)
    }
}

/// Global gravitational acceleration resource (defaults to Earth's -9.81 m/s²)
#[derive(Resource, Debug, Clone, Copy)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

/// Physics Stage 1: infer velocity from (pos - prev_pos) / dt, add gravity, and advance pos
fn integrate(mut query: Query<(&mut Pos, &mut PrevPos, &Mass)>, gravity: Res<Gravity>) {
    for (mut pos, mut prev_pos, mass) in &mut query {
        let grav_force = mass.0 * gravity.0;
        let external_forces = grav_force;
        let velocity =
            (pos.0 - prev_pos.0) / DELTA_TIME + DELTA_TIME * (external_forces / mass.0);

        prev_pos.0 = pos.0;
        pos.0 += velocity * DELTA_TIME;
    }
}

/// Physics Stage 2: copy 2D physics positions out to Bevy's rendering Transform
fn sync_transforms(mut query: Query<(&mut Transform, &Pos)>) {
    for (mut transform, pos) in &mut query {
        transform.translation = pos.0.extend(0.0);
    }
}

/// Encapsulated physics plugin
#[derive(Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(FixedUpdate, (integrate, sync_transforms).chain());
    }
}
```

Four architectural decisions live inside those 45 lines—let's unpack every single one line by line:

1. **Why define `Pos(pub Vec2)` instead of mutating Bevy's `Transform` directly?**
   Bevy's `Transform` is a 40-byte 3D struct (`Vec3` translation + `Quat` rotation + `Vec3` scale). A 2D point center needs just 8 bytes (`Vec2`). Keeping physics math on `Pos` packs more bodies into CPU cache lines, makes accidental Z-axis drift impossible, and lets rendering systems interpolate display transforms smoothly on high-refresh monitors without touching solver state. Inside `sync_transforms`, `pos.0.extend(0.0)` appends `z = 0.0` to hand Bevy the `Vec3` it expects.
2. **How does `integrate` move the ball without a `Vel` component?**
   Look at `(pos.0 - prev_pos.0) / DELTA_TIME`. In Position-Based Dynamics (and Verlet integration), **velocity is not primary—it is derived from where the object is now minus where it was one step ago, divided by $\Delta t$**. We take that inertial velocity and add the velocity change from external forces over one step: `DELTA_TIME * (external_forces / mass.0)`.
   Yes, in `grav_force = mass.0 * gravity.0` followed by `external_forces / mass.0`, `mass.0` multiplies and immediately cancels out (Galileo's leaning-tower result: all masses fall at the same rate in vacuum). We write `external_forces / mass.0` explicitly so you see exactly where rocket thrust, wind, or spring forces add in!
3. **Why must `prev_pos.0 = pos.0;` come *before* `pos.0 += velocity * DELTA_TIME;`?**
   `PrevPos` must remember where the body stood *at the start* of this step. Reversing those two lines sets `prev_pos` equal to the new `pos`, making `pos - prev_pos == 0` on the next tick and freezing the ball in mid-air!
4. **Why `FixedUpdate`, `Time::<Fixed>`, and `.chain()`?**
   Scheduling `integrate` in Bevy's render `Update` would run 60 physics steps per second on a 60 Hz laptop and 240 steps per second on a 240 Hz gaming monitor—turning your game into 4× fast-forward! `FixedUpdate` paired with `Time::<Fixed>::from_seconds(DELTA_TIME as f64)` locks physics strictly to 60 ticks per second regardless of framerate. Chaining `(integrate, sync_transforms).chain()` guarantees `sync_transforms` always copies the freshly updated `Pos` rather than running before `integrate`.

### 2. Spawning a Visible Ball (`examples/ball.rs`)

Create an `examples/` folder and add `examples/ball.rs` to set up a 2D orthographic camera and toss a cyan ball upward and to the right:

**📄 File: `my_xpbd/examples/ball.rs` (create new example file spawning an orthographic camera and parabolic ball)**
<!-- @step file="examples/ball.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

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
    // 1. 2D orthographic camera: scale = 0.02 means 1 pixel = 0.02 m (50 pixels = 1 meter)
    commands.spawn((
        Camera2d,
        Projection::Orthographic(OrthographicProjection {
            scale: 0.02,
            ..OrthographicProjection::default_2d()
        }),
    ));

    // 2. Spawn at (-3 m, 2 m) with initial velocity (+3.5 m/s right, +4.0 m/s up)
    let start_pos = Vec2::new(-3.0, 2.0);
    let initial_vel = Vec2::new(3.5, 4.0);

    // 3. Attach a 0.5 m radius 2D circle mesh alongside our physics components
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.5))),
        MeshMaterial2d(materials.add(Color::srgb(0.22, 0.78, 0.96))),
        Transform::from_translation(start_pos.extend(0.0)),
        Pos(start_pos),
        PrevPos(start_pos - initial_vel * DELTA_TIME),
        Mass(1.0),
    ));
}
```

Check two subtle lines that often puzzle newcomers:

- **Why set `scale: 0.02` on `OrthographicProjection`?** By default, Bevy's `Camera2d` maps `1.0` world unit to `1` screen pixel. Our physics equations use SI meters and seconds (`radius = 0.5 m`, `g = -9.81 m/s²`)—at `1 pixel per meter`, a 1-meter ball would be a single pixel speck! Setting `scale: 0.02` (`0.02 meters per pixel`, i.e., `50 pixels = 1 meter`) makes a `1280 × 720` window frame a comfortable `25.6 m × 14.4 m` physics stage.
- **How does `PrevPos(start_pos - initial_vel * DELTA_TIME)` set initial velocity?** Because `integrate` infers velocity from `(pos - prev_pos) / DELTA_TIME`, rearranging $\mathbf{v}_0 = (\mathbf{x}_0 - \mathbf{x}_{\text{prev}}) / \Delta t$ gives $\mathbf{x}_{\text{prev}} = \mathbf{x}_0 - \mathbf{v}_0 \Delta t$. Pretending the ball stood one step backward along $-\mathbf{v}_0$ makes frame one compute $(\mathbf{x}_0 - (\mathbf{x}_0 - \mathbf{v}_0 \Delta t)) / \Delta t = \mathbf{v}_0$ automatically!

Run your first physics simulation now:

```bash
cargo run --example ball
```

A dark window opens and a cyan ball arcs gracefully upward to the right, crests its parabola under `-9.81 m/s²` gravity, and plummets off the bottom edge!

Before we jump to Chapter 01 and give that ball a partner to collide against, let's take ten minutes to zoom out—seeing where those 45 lines fit inside every commercial physics engine on the market, and why we chose **XPBD** for the chapters ahead.

---

## Step 2: Opening the Black Box — Universal Engine Anatomy & Numerical Integrators

Even if you have only ever called physics through [Unity](https://unity.com/), [Unreal Engine](https://www.unrealengine.com/), or [Godot](https://godotengine.org/), strip away the API wrapper on *any* rigid-body engine—[**`Box2D`**](https://box2d.org/) (*Angry Birds*, *Hollow Knight*), [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics) (*Horizon Forbidden West*), [**NVIDIA `PhysX`**](https://github.com/NVIDIA-Omniverse/PhysX), [**`Bullet`**](https://github.com/bulletphysics/bullet3), [**`Rapier`**](https://rapier.rs/), [**`Avian`**](https://github.com/Jondolf/avian), or the crate we just started—and every single one runs the **exact same four-stage assembly line** sixty times per second (every $16.67\,\text{ms}$):

1. **World State & Numerical Integrator**
   Store plain numbers describing every body (position $\mathbf{x}$, orientation $\theta$, linear velocity $\mathbf{v}$, angular velocity $\omega$, mass $m$, moment of inertia $I$). At the start of each tick, apply external forces like gravity and step forward tentatively as if no obstacles existed—**the `integrate` function we just typed!**
2. **Collision Detection: Broadphase + Narrowphase**
   Blindly stepping forward leaves colliding shapes overlapping. With $1{,}000$ crates on screen, testing all $\frac{1000 \times 999}{2} = 499{,}500$ pairs with exact polygon geometry would stall the CPU. Every engine splits detection into two stages:
   - **Broadphase**: wrap each shape in a cheap **AABB** (*Axis-Aligned Bounding Box*, edges parallel to world $X/Y$ axes) to discard $99\%$ of distant pairs instantly (we will code this in Chapter 03).
   - **Narrowphase**: run exact geometry tests on nearby candidate pairs to find *where* they touched, *which unit direction* separates them shortest (contact normal $\mathbf{n}$), and *how deep* they overlapped (penetration depth $d$) (Chapters 01, 02, and 04).
3. **Constraint & Contact Solver**
   The beating heart of the engine. Given active contacts and joints (hinges, ropes, springs), compute impulses or positional projections so solids don't tunnel through floors, balls bounce, towers stand firm, and friction grips ramps.
4. **Scene Queries & Render Synchronization**
   Physics never draws pixels itself. Once the tick finishes, copy final poses out to rendering `Transform`s (**the `sync_transforms` function we just typed!**) and answer gameplay raycasts or overlap queries.

### Why Can't Computers Just Use High-School Calculus Formulas? (5 Integrators Compared)

High-school mechanics gives a closed-form parabola $y(t) = y_0 + v_0 t + \frac{1}{2} g t^2$. Why didn't our `integrate` function just plug elapsed clock time $t$ into that formula?

Because closed-form equations only exist when forces stay constant and nothing interrupts the trajectory. In an interactive game, forces change every millisecond: at $t = 1.02\,\text{s}$ the player fires a thruster, at $t = 1.15\,\text{s}$ wind gusts, at $t = 1.18\,\text{s}$ a spring pulls back while the player grazes a wall. With dynamically changing $\mathbf{a}(t) = \mathbf{F}(t) / m$, a computer must slice time into tiny steps $\Delta t$ and advance $\frac{d\mathbf{x}}{dt} = \mathbf{v}, \frac{d\mathbf{v}}{dt} = \mathbf{a}$ step by step using a **Numerical Integrator**.

Test five famous integrators on a ball orbiting on a spring, and watch how differently they behave:

- **Explicit (Forward) Euler — The Runaway Energy Printer**: advances position using *old* velocity ($\mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_n \Delta t$) and velocity using old acceleration ($\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n)\Delta t$). Stepping straight along a circle's old tangent always lands slightly *outside* the circle—spiraling outward and pumping phantom energy into springs until they explode. **Never used in production physics engines.**
- **Implicit (Backward) Euler — Unconditionally Stable, Heavy, and Damped**: evaluates acceleration at the unknown *end-of-step* state $\mathbf{x}_{n+1}$. Never explodes under any stiffness, yet spirals slightly *inward* (draining energy as artificial damping) and requires solving large coupled nonlinear matrix systems every frame—common in offline film cloth/FEM, too heavy for 60 FPS rigid-body games.
- **Symplectic (Semi-Implicit) Euler — The Rigid-Body Workhorse**: swaps the order of Explicit Euler's two lines—compute **new velocity first** ($\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n)\Delta t$), then immediately advance position with that **new velocity** ($\mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1}\Delta t$). That single swap preserves phase-space area (symplecticity), keeping orbits bounded with zero long-term energy drift at two-multiply cost! **Powers `Box2D`, `Rapier`, `Bullet`, and `Jolt Physics`.**
- **Verlet & PBD / XPBD Position-Difference**: what we just typed in `integrate`! Tracking `Pos` and `PrevPos` matches Symplectic Euler identically in free flight while gaining implicit-like stability as soon as constraints project `Pos` directly.
- **4th-Order Runge-Kutta (RK4) — Why Game Physics Rarely Uses It**: numerical analysis courses praise RK4's $O(\Delta t^4)$ accuracy, achieved by averaging forces across **four trial midpoints** per step. That proof assumes $\mathbf{F}(\mathbf{x})$ is **smooth and four-times differentiable**. Rigid collisions are discontinuous cliffs ($0.1\,\text{mm}$ above a steel floor force is zero; $0.1\,\text{mm}$ below a wall hits back instantaneously)! Across a contact discontinuity, RK4's four samples average across mismatched regimes—dropping accuracy back to first order while costing **4× as many collision checks**. Spending that same budget on **4 small Symplectic or XPBD substeps** wins decisively.

![Phase-Space Energy Comparison: Explicit Euler vs. Implicit Euler vs. Symplectic Euler & XPBD](images/svg/ch00-euler-energy-drift.svg)

---

## Step 3: Three Generations of Contact Solvers — Why Choose XPBD?

Our ball fell off the screen because nothing caught it. Once we add a floor and narrowphase reports "the ball stepped $2\,\text{cm}$ inside the floor," how do engines resolve that overlap?

### 1. Force-Based Penalty Springs

The most obvious idea mimics real microscopic elasticity: allow penetration depth $d > 0$ and push back with a Hookean spring force $F = k \cdot d$ (stiffness $k$ in $\text{N/m}$). Plug in real 60 Hz numbers to see why it detonates.

#### Worked Numerical Example: Why a Stiff Penalty Floor Explodes at 60 Hz

Drop a $m = 1.0\,\text{kg}$ ball vertically at $v_{\text{in}} = -2.0\,\text{m/s}$ onto a floor at $y = 0$ with $\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$. Pick a stiff contact constant $k = 54{,}000\,\text{N/m}$ so resting sag under $9.81\,\text{N}$ gravity is $\approx 0.18\,\text{mm}$ (visually solid).

Suppose between two frames the falling ball steps $d = 0.02\,\text{m}$ ($2\,\text{cm}$) below $y = 0$:

1. **Penalty restoring force**: $F = k \cdot d = 54{,}000 \times 0.02 = 1080\,\text{N}$
2. **Upward acceleration**: $a = F / m = 1080 / 1.0 = 1080\,\text{m/s}^2$
3. **Single-step Symplectic Euler velocity update**:

$$
v_{\text{out}} = v_{\text{in}} + a \cdot \Delta t = -2.0 + 1080 \times \frac{1}{60} = -2.0 + 18.0 = +16.0\,\text{m/s}
$$

The ball arrived at $2.0\,\text{m/s}$ ($E_k = 2.0\,\text{J}$) and rocketed upward at **$+16.0\,\text{m/s}$** ($E_k = 128.0\,\text{J}$)—**a 64× kinetic energy explosion in one tick!** A harmonic oscillator with $\omega = \sqrt{k / m} \approx 232.38\,\text{rad/s}$ diverges under Euler integration unless

$$
\Delta t_{\text{crit}} = \frac{2}{\omega} \approx 8.61\,\text{ms}
$$

At $16.67\,\text{ms}$ per frame we are nearly twice past the stability ceiling; cutting $k$ by $10\times$ stops the explosion at the price of turning floors into marshmallows.

![60 Hz Penalty-Spring Overshoot Blowup vs. XPBD Direct Position Projection](images/svg/ch00-penalty-spring-overshoot.svg)

### 2. Impulse-Based Velocity Solvers (`Box2D`, `Rapier`, `Bullet`, `Jolt Physics`)

Around 2005, [**Erin Catto**](https://box2d.org/publications/) popularized **Sequential Impulses (SI)** in [**`Box2D`**](https://box2d.org/) (adopted across [**`Bullet`**](https://github.com/bulletphysics/bullet3), [**`Rapier`**](https://rapier.rs/), and [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics)): skip spring forces and apply instantaneous velocity jumps (**impulses**, $\Delta \mathbf{v} = \frac{j}{m}\mathbf{n}$) across ~8–10 **Projected Gauss-Seidel (PGS)** passes until contact points stop approaching ($v_n \ge 0$), then advance positions at the end.

Velocity solvers cured spring explosions, leaving behind **positional drift**: if a car's bumper has already clipped $2\,\text{cm}$ into a garage wall and an officer merely enforces a speed rule ($v_n = 0$), the car stops going deeper **while the bumper stays stuck $2\,\text{cm}$ inside the wall!** Pushing overlaps back out requires [**Baumgarte Stabilization**](https://doi.org/10.1016/0045-7825%2872%2990018-7) (injecting a velocity bias $\frac{\beta}{\Delta t} d$ that can add jittery bounce) or **Split Impulse** pseudo-velocities (`Bullet`, `PhysX`, `Rapier`, doubling solver bookkeeping).

### 3. Extended Position-Based Dynamics (XPBD) & Modern `TGS` Convergence

[Matthias Müller](https://matthias-research.github.io/pages/tenMinutePhysics/) and Miles Macklin's [**PBD**](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf) / **XPBD** resolves geometry directly in **position space**:

- **Direct position projection**: if two bodies overlap by $2\,\text{cm}$, shift their positions apart immediately in proportion to inverse mass so overlap vanishes on the spot, then derive implicit velocity via $\mathbf{v} = (\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}) / h$—zero positional drift, zero spring overshoot.
- **Physical compliance $\alpha = 1 / k$ & two-pass solve**: $\tilde{\alpha} = \alpha / h^2$ unifies rigid contacts ($\alpha = 0$) and SI-calibrated springs ($\alpha > 0$) independent of framerate; `solve_positions` removes overlap and locks static friction, while `solve_velocities` uses pre-impact `PreSolveVel` snapshots for exact elastic restitution and dynamic friction (powering Bevy's [**`Avian`**](https://github.com/Jondolf/avian), formerly [`bevy_xpbd`](https://github.com/Jondolf/avian), and our engine).
- **2020s industry convergence**: [**NVIDIA `PhysX 5`**](https://github.com/NVIDIA-Omniverse/PhysX) and Erin Catto's 2024 rewrite [**`Box2D v3`**](https://box2d.org/posts/2024/02/solver2d/) transitioned from big-step PGS to **TGS (*Temporal Gauss-Seidel*)**—slicing frames into small substeps and relaxing soft constraints progressively per substep. Building our substepped XPBD engine gives you direct intuition for `Avian`, `Box2D v3`, and `PhysX 5` alike.

| Dimension | Penalty Springs | Sequential Impulses ([`Box2D v2`](https://box2d.org/) / [`Rapier`](https://rapier.rs/) / [`Jolt`](https://github.com/jrouwe/JoltPhysics)) | Substepped XPBD ([`Avian`](https://github.com/Jondolf/avian) / Our Engine) |
| :--- | :--- | :--- | :--- |
| **Primary State** | Forces $\mathbf{F} \to$ accelerations $\mathbf{a}$ | Velocities $\mathbf{v}$ & accumulated impulses $j$ | Positions $\mathbf{x}$, orientations $\theta$ & multipliers $\lambda$ |
| **Overlap Removal** | Pushed back next frame by spring force | Baumgarte velocity bias or Split Impulse pass | Projected directly out of overlap this step |
| **Large-Step Stability** | Poor (high stiffness overshoots & explodes) | Good (aggressive Baumgarte can add jitter) | Excellent (implicit velocity derivation damps blowups) |
| **Physical Stiffness** | Direct Hooke constant $k$ | Soft constraints tuned via frequency $\text{Hz}$ & damping | Compliance $\alpha = 1/k$ ($\tilde{\alpha} = \alpha / h^2$), timestep-independent |
| **Implementation Complexity** | Tiny, but unusable for stiff solids | Heavy (Jacobians, warm-start caches, split impulses) | Direct (geometric projection + momentum reflection) |

```admonish note title="The Two Foundational XPBD Papers"
Two readable papers cover the academic foundation behind our entire codebase:
1. Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), [*XPBD: Position-Based Simulation of Compliant Constrained Dynamics*](https://mmacklin.com/xpbd.pdf) — introduces $\tilde{\alpha} = \alpha / \Delta t^2$ for timestep-independent compliance.
2. Matthias Müller et al. (2020), [*Detailed Rigid Body Simulation with Extended Position Based Dynamics*](https://matthias-research.github.io/pages/publications/PBDBodies.pdf) — lays out the substepped rigid-body loop pairing `solve_positions` and `solve_velocities`.
```

---

## Step 4: Growing Our 45-Line Seed into a Full Bevy 0.20 Engine

Right now our `NewtonPlugin` runs just `(integrate, sync_transforms)`. Across Chapters 01–08, that Bevy **ECS (Entity-Component-System)** seed will grow organically into this full substepped pipeline (once Chapter 03 introduces `PhysicsSubstepSchedule`, each 60 Hz tick runs broadphase once and loops `N = 12` substeps):

![ECS and XPBD FixedUpdate Pipeline](images/svg/ecs-xpbd-pipeline.svg)

```mermaid
flowchart TD
    subgraph Frame["FixedUpdate Tick Pipeline (dt = 1/60 s, gated by physics_should_run)"]
        direction LR
        Broad["PhysicsSet::Broadphase<br/>update_aabbs →<br/>collect_collision_pairs"] --> SubLoop["PhysicsSet::Substeps<br/>run_substep_schedule<br/>(loop N times)"] --> Sync["PhysicsSet::SyncTransforms<br/>sync_transforms &<br/>consume_step_once"]
    end

    subgraph Substep["PhysicsSubstepSchedule (Single Substep sub_dt = dt / N)"]
        direction LR
        S1["① integrate<br/>Predict Pos<br/>save PreSolveVel"] --> S2["② solve_positions →<br/>solve_distance_joints<br/>Pushout + friction + joints"] --> S3["③ update_velocities<br/>(Pos - PrevPos) / sub_dt<br/>Implicit velocity"] --> S4["④ solve_velocities<br/>Restitution bounce<br/>+ dynamic friction"]
    end

    Frame -. "Executes N substeps per tick" .-> Substep
```

If you ever came across [Johan Helsing](https://johanhelsing.studio/)'s 2022 Bevy `0.6 / 0.7` series [*Making a physics engine with Bevy*](https://johanhelsing.studio/posts/bevy-xpbd/), here is how modern [**Bevy `0.20`**](https://bevyengine.org/) cleans up every subsystem we will hand-type:

| Subsystem | 2022 Tutorial (Bevy 0.6 / 0.7) | Our Build (Bevy 0.20) | Practical Win |
| :--- | :--- | :--- | :--- |
| **Fixed Timestep & Substeps** | Manual `SystemStage::parallel()` + `FixedTimestep` | Built-in `FixedUpdate` + `Time::<Fixed>` + custom `PhysicsSubstepSchedule` | Engine-managed clock accumulator; substeps run as a clean Bevy schedule |
| **Spawning & Component Defaults** | `.spawn_bundle(PbrBundle { .. }).insert_bundle(..)` | Tuple spawning `commands.spawn((..))` + **Required Components** `#[require(..)]` | Spawning `DynamicBody` auto-attaches every required state component |
| **Mutable Pair Access** | `unsafe { query.get_unchecked(a) }` | Safe `iter_combinations_mut()` & `query.get_many_mut([a, b])` | Checked disjoint borrows—**zero `unsafe` blocks anywhere** |
| **2D Shape Rendering** | 3D `PbrBundle` + `Icosphere` workaround | Native 2D `Camera2d` + `Mesh2d(Circle / Rectangle)` + `MeshMaterial2d` | True 2D orthographic rendering without 3D mesh overhead |
| **Debugging & Inspection** | External [`bevy_editor_pls`](https://github.com/jakobhellermann/bevy_editor_pls) (often broken on upgrades) | Native Bevy `Gizmos` + [`serde_json`](https://docs.rs/serde_json) deterministic snapshots | Zero fragile UI dependencies; pause (`Space`), step (`S`), save/load (`K`/`L`) |

![Bevy 0.20 Flat ECS Archetype Storage and Required Components Expansion](images/svg/ecs-component-storage.svg)

### Our 8-Chapter Build-Along Progression

Every chapter grows directly out of the code you typed in the chapter before—**exposing a real failure mode on screen, deriving the math fix, and typing the upgrade**:

1. **Chapter 01 — Ball Collisions & the Core XPBD Loop**: spawn two balls that ghost right through each other, project overlaps safely with `iter_combinations_mut()`, then add `Vel`, `PreSolveVel`, and `solve_vel` for momentum-conserving billiard bounce (companion example: `part1_ball_collisions`).
2. **Chapter 02 — Static Boxes, AABBs & the Marble Pour**: build immovable floors and walls with zero inverse mass ($w = 0$, `StaticBody`) and `BoxCollider`, unpack circle-vs-box exterior clamping and interior tunneling rescue line by line, and pour 200 colorful marbles down stepped shelves (`part2_static_boxes`).
3. **Chapter 03 — Stacking Stability & Substepping**: stack 10 balls vertically at 60 Hz and watch the bottom balls squash and boil, then code `PhysicsSubstepSchedule` ($N = 12$) and padded `Aabb` broadphase collection (`part3_stacking`).
4. **Chapter 04 — Dynamic Boxes & the Separating Axis Theorem (SAT)**: make boxes dynamic! Code 4-axis SAT overlap detection and the 20-line Sutherland-Hodgman segment clipper `clip_segment_to_line` step by step (`part4_dynamic_boxes`).
5. **Chapter 05 — 2D Rotational Dynamics & Body Builders**: cure "ice-hockey bricks" that refuse to spin on corner impacts by coding `Rot { cos, sin }`, moments of inertia $I$, lever-arm cross products, the $2\times 2$ simultaneous block solver, and Bevy `0.20` `#[require(...)]` builders (`part5_spinning`).
6. **Chapter 06 — Physics Debugging, Single-Stepping & Snapshots**: build `NewtonDebugPlugin` with `Gizmos` wireframes/normals, `Space` pause, `S` single-stepping, mouse slingshot spawning, and JSON snapshot save/restore (`part6_debugging`).
7. **Chapter 07 — Static & Dynamic Coulomb Friction**: stop blocks from sliding down gentle ramps like greased ice by coding material-point slip rewind, static friction cones, and dynamic friction clamping (`part7_friction`).
8. **Chapter 08 — XPBD Compliance & Engine Architecture Evolution**: code compliant `DistanceJoint`s ($\tilde{\alpha} = \alpha / h^2$) for pendulums and a 7-plank suspension bridge (`part8_joints_compliance`), then map out spatial broadphases, sleeping islands, CCD, and how to pick among 7 industry engines.

````admonish note title="Complete Chapter Code & Verification"
- **Finished standalone crate for this chapter**: [**`chapters/ch00_minimal_fall`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch00_minimal_fall) (containing the exact [`Cargo.toml`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch00_minimal_fall/Cargo.toml), [`src/lib.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch00_minimal_fall/src/lib.rs), and [`examples/ball.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch00_minimal_fall/examples/ball.rs) you just typed).
- **Automated build-along replay & headless runtime check**: from the companion [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) repository root, replay every step of this chapter from an empty folder and run its headless freefall assertions (or run the full multi-module test suite and showcase demo):

```bash
python3 book/scripts/verify_chapters.py --from 0 --upto 0
cargo test
cargo run --example simple
```
````

---

## Warm-Up Experiments

1. **Fire two balls head-on in zero gravity (spot the Chapter 01 ghosting bug!)**: open the `examples/ball.rs` you just typed, add `.insert_resource(Gravity(Vec2::ZERO))` right after `.add_plugins((DefaultPlugins, NewtonPlugin))`, set the first ball's initial velocity to `Vec2::new(3.5, 0.0)`, and duplicate `commands.spawn((...))` to launch a second ball from `Vec2::new(3.0, 2.0)` moving left at `Vec2::new(-3.5, 0.0)`. Run `cargo run --example ball` and watch both balls meet dead-center—**and pass straight through each other like ghosts!**
2. **Compute the maximum safe penalty stiffness**: revisit Step 3's 60 Hz penalty-spring calculation ($\Delta t = \frac{1}{60}\,\text{s}$, $m = 1.0\,\text{kg}$). What is the largest spring constant $k$ (in $\text{N/m}$) satisfying Euler's stability condition $\Delta t < \frac{2}{\sqrt{k/m}}$? At that maximum safe stiffness, how many millimeters would a $10\,\text{kg}$ ball sink into the floor sitting at rest under $g = 9.81\,\text{m/s}^2$?
3. **Observe fixed timestep decoupling**: in `examples/ball.rs`, add `.insert_resource(Time::<Fixed>::from_seconds(1.0 / 10.0))` after `.add_plugins(...)` so physics ticks at 10 Hz while rendering stays at 60+ FPS. Watch the visible stair-stepping, and think about how `Time::<Fixed>::overstep_fraction()` could linearly blend `PrevPos` and `Pos` inside `sync_transforms` (storing one tick-start position snapshot once we split each tick into multiple substeps in Chapter 03).

Keep your 45-line `my_xpbd` crate open—in Chapter 01 we will stop those two balls from ghosting through each other!
