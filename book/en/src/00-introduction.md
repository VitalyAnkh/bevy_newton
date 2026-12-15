# Introduction: Why Build a Physics Engine from Scratch?

<!-- toc -->

![bevy_newton XPBD Physics Sandbox](images/hero-xpbd-engine.png)

Drop twenty rigid balls onto a flat floor at 60 frames per second and ask them to bounce, collide, and settle into a neat pile. On paper, high-school mechanics says $\mathbf{F} = m\mathbf{a}$ is all you need. In actual code, trouble shows up by frame three: either the balls tunnel straight through the floor, or they rocket off the screen at ten times their impact speed as if they stepped on a landmine. Even after you tame a single bouncing ball, stack five crates on top of one another and watch the bottom crate twitch, compress, and detonate the entire stack within seconds.

The Rust ecosystem already has capable 2D physics engines such as `rapier2d` and `avian2d`. For many games, adding a dependency and attaching two components is the right call. Yet the moment your gameplay leans heavily on custom physics—rock-solid block towers, calibrated spring joints, zero-creep static friction on ramps, or tight coupling between rigid bodies, ropes, and soft bodies—treating the solver as an opaque black box gets painful fast. Without knowing what happens inside a solver substep, tuning mass ratios, solver iterations, and stiffness feels like turning unlabeled dials in the dark.

This book has a dual mission: **first, assuming zero prior physics-engine background, we will demystify how real-world game physics engines—from `Box2D`, `Rapier`, and `Bullet` to `Jolt Physics`, `PhysX 5`, and `Avian`—actually work under the hood and why they make different engineering trade-offs; second, we will build `bevy_newton`, a complete ~1,500-line 2D Extended Position-Based Dynamics (XPBD) rigid-body engine in pure safe Rust on Bevy `0.20`, using it as our hands-on physics laboratory.**

Our practical build started from the spirit of Johan Helsing's classic 2022 blog series *Making a physics engine with Bevy*—the series that sparked `bevy_xpbd` and eventually grew into **Avian**. In the years since, both Bevy's ECS architecture and industry physics solvers (such as substepped solvers in `PhysX 5` and `Box2D v3`) have evolved substantially. While every line of Rust we write compiles and runs inside `bevy_newton` on **Bevy `0.20` (Rust 2024 Edition)**, we will never treat `bevy_newton` as an isolated island: at every stage, we will compare our choices directly against how mainstream commercial engines solve the exact same physical problem.

---

## Opening the Black Box: What Happens Inside Any Physics Engine Every 16.67 ms?

If you have only ever used a physics engine from the outside—attaching a `RigidBody` and `BoxCollider` in Unity, Unreal, Godot, or `Rapier` and clicking Play—a physics engine can feel like dark magic.

Strip away the API wrapper on *any* rigid-body physics engine—whether it is **`Box2D`** (behind *Angry Birds* and *Hollow Knight*), **`Jolt Physics`** (behind *Horizon Forbidden West*), **NVIDIA `PhysX`**, **`Bullet`**, **`Rapier`**, **`Avian`**, or our own **`bevy_newton`**—and every single one executes the **exact same four-stage assembly line** sixty times per second (once every $16.67\,\text{ms}$):

1. **World State & Numerical Integrator**
   First, the engine stores plain numbers describing every object: where it sits (position $\mathbf{x}$), which way it faces (orientation $\theta$), how fast it moves and spins (linear velocity $\mathbf{v}$, angular velocity $\omega$), and how strongly it resists acceleration (mass $m$ and moment of inertia $I$). At the start of each tick, the **integrator** applies external forces like gravity or rocket thrust and steps time forward by $\Delta t$ as if the world were completely empty, producing a tentative new pose for every body.
2. **Collision Detection: Broadphase + Narrowphase**
   Stepping forward blindly causes colliding objects to overlap geometrically. With $1{,}000$ crates in a level, testing all $\frac{1000 \times 999}{2} = 499{,}500$ pairs with exact polygon math would bring any CPU to its knees. Every engine therefore splits collision detection into a two-stage funnel:
   - **Broadphase**: wrap each object in a cheap, slightly padded **AABB** (*Axis-Aligned Bounding Box*—a rectangle whose edges stay parallel to the world $X$ and $Y$ axes). Fast interval checks or spatial trees discard $99\%$ of distant pairs instantly, emitting a short list of nearby candidate pairs.
   - **Narrowphase**: run exact geometric math (circle-circle, circle-box, convex polygon tests) only on those surviving pairs to answer three questions: *where* did they touch (contact point), *which unit direction* separates them shortest (contact normal $\mathbf{n}$), and *how far* did they overlap (penetration depth $d$)?
3. **Constraint & Contact Solver**
   This is the engine's beating heart—and where major engines diverge in philosophy. Armed with hundreds of active contacts plus joints (hinges, ropes, vehicle suspensions), the **solver** computes impulses or positional shifts so solid bodies stop tunneling through floors, billiard balls bounce, crates stack into towers, and friction holds blocks still on ramps.
4. **Scene Queries & Render Synchronization**
   A physics engine never draws a single pixel itself. Once the tick settles, it copies updated positions and rotations out to the renderer's `Transform` components so meshes appear in the right place on screen, and answers gameplay queries such as raycasts (*"what did the sniper shot hit first?"*) or shape casts.

Keep those four stages in mind: whether an engine is 1,500 lines of Rust or 300,000 lines of SIMD C++, every file in its repository lives inside one of those four boxes. Let's start at Box 1 with a question almost every newcomer asks.

---

## Foundation 1: Why Can't Computers Just Use High-School Calculus Formulas? (Numerical Integration)

In high-school physics, a falling ball follows a neat closed-form equation: $y(t) = y_0 + v_0 t + \frac{1}{2} g t^2$. Programmers new to simulation naturally ask: **why don't games just plug the current clock time $t = 3.5\,\text{s}$ into that formula instead of summing tiny steps every frame?**

Because closed-form formulas only exist when forces stay constant and nothing interrupts the flight. In a live game, forces change unpredictably every millisecond: at $t = 1.02\,\text{s}$ the player fires a jetpack, at $t = 1.15\,\text{s}$ wind gusts sideways, at $t = 1.18\,\text{s}$ a stretched bungee cord pulls back while the character grazes a wall. When acceleration $\mathbf{a}(t) = \mathbf{F}(t) / m$ depends dynamically on player input and collisions, no closed-form formula exists.

A computer has only one way forward: slice continuous time into tiny discrete steps $\Delta t$ (such as $\frac{1}{60}\,\text{s}$), assume acceleration is roughly constant across that tiny slice, and march state forward step by step:

$$
\frac{d\mathbf{x}}{dt} = \mathbf{v}, \qquad \frac{d\mathbf{v}}{dt} = \mathbf{a}(\mathbf{x}, \mathbf{v}, t)
$$

That marching rule is a **Numerical Integrator**. Changing the order of two lines inside an integrator is the difference between a rock-steady orbit and a game that explodes inside three seconds. Picture a ball swinging on a spring or orbiting in a circle, and compare the five integrators you will meet across physics engine literature:

### 1. Explicit (Forward) Euler — The Runaway Energy Printer

The textbook calculus definition updates both position and velocity using **old start-of-step values**:

$$
\mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_n \Delta t, \qquad \mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n) \Delta t
$$

On a circular orbit, stepping straight along the old tangent $\mathbf{v}_n$ always lands slightly **outside** the circle! Next frame the radius is slightly larger, then larger again—tracing an outward spiral that pumps phantom energy into every spring and pendulum until the simulation detonates. **Production physics engines never use Explicit Euler.**

### 2. Implicit (Backward) Euler — Unconditionally Stable, Heavy, and Damped

What if we evaluate velocity and acceleration at the **unknown end-of-step state** $\mathbf{x}_{n+1}$ instead?

$$
\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_{n+1}) \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t
$$

Implicit Euler never explodes, no matter how large $\Delta t$ or how stiff the spring! Its geometric bias points **inward**, spiraling slightly inside the orbit and bleeding off energy as artificial numerical damping. The catch is computational cost: because $\mathbf{x}_{n+1}$ sits on both sides of the equation, advancing coupled bodies requires assembling and solving large nonlinear matrix systems every tick—standard in offline film cloth and finite-element (FEM) solvers, far too expensive for 60 FPS rigid-body games.

### 3. Symplectic (Semi-Implicit) Euler — The Rigid-Body Workhorse

Look closely at the next two equations—they differ from catastrophic Explicit Euler by **swapping the order of two lines**:

$$
\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n) \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t
$$

Compute the **new velocity $\mathbf{v}_{n+1}$ first**, then immediately use that fresh velocity to advance position $\mathbf{x}_{n+1}$!

That single one-line swap makes the integrator **symplectic** (area-preserving in phase space). Instead of spiraling outward to infinity or collapsing inward to zero, an orbiting ball stays bounded on a closed ellipse whose total energy oscillates gently around the exact analytical value forever—at the exact same two-multiply cost as Explicit Euler! **`Box2D`, `Rapier`, `Bullet`, and `Jolt Physics` all use Symplectic Euler as their core integrator.**

### 4. Verlet & PBD / XPBD Position-Difference Integration

A close cousin of Symplectic Euler tracks **current position $\mathbf{x}_n$** and **previous position $\mathbf{x}_{n-1}$** instead of treating velocity as an independent authority. Modern XPBD (used in `bevy_newton`) predicts a tentative $\tilde{\mathbf{x}}_{n+1}$ using Symplectic Euler, projects constraints directly in position space to obtain $\mathbf{x}_{n+1}$, and derives $\mathbf{v}_{n+1} = (\mathbf{x}_{n+1} - \mathbf{x}_n) / \Delta t$. In free flight it is identical to Symplectic Euler; during stiff impacts it inherits the blowup-proof stability of implicit projection.

### 5. Why Don't Game Physics Engines Use 4th-Order Runge-Kutta (RK4)?

Anyone who has taken a college numerical methods class asks this sooner or later: **"Textbooks praise RK4 for $O(\Delta t^4)$ fourth-order accuracy—why do commercial game engines stick to first-order Symplectic Euler instead of RK4?"**

Because RK4's fourth-order magic relies on sampling forces at **four trial midpoints** per step and blending them under the assumption that the force field $\mathbf{F}(\mathbf{x})$ is **smooth and four-times continuously differentiable** (like planetary gravity or smooth aerodynamics).

Rigid-body collisions are the exact opposite of smooth: $0.0001\,\text{m}$ above a concrete floor, contact force is zero; $0.0001\,\text{m}$ below, a solid wall pushes back instantaneously. Across a discontinuous collision cliff, RK4's four mid-step samples average across nonsensically mismatched regimes, dropping accuracy right back to first order while costing **4× as many collision detections per tick**! In game physics, spending that exact same CPU budget on **4 small Symplectic Euler or XPBD substeps** beats 1 RK4 step decisively in both stability and contact accuracy.

![Phase-Space Energy Comparison: Explicit Euler vs. Implicit Euler vs. Symplectic Euler & XPBD](images/svg/ch00-euler-energy-drift.svg)

---

## Three Generations of Contact Solvers & the Industry Engine Landscape

With free-flight integration clear, let's tackle Stage 3: **when narrowphase reports that two solid objects overlap by $d$ meters, how do real engines resolve the collision?** Across thirty years of game development, three major solver paradigms emerged.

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

### 2. Impulse-Based Velocity Solvers (`Box2D`, `Rapier`, `Bullet`, `Jolt Physics`)

Since integrating stiff spring forces over a $16.67\,\text{ms}$ frame blows up, classical rigid-body engines skip contact forces entirely. Around 2005, **Erin Catto** popularized **Sequential Impulses (SI)** at GDC with **`Box2D`**, showing that applying instantaneous velocity jumps (**impulses**, $\Delta \mathbf{v} = \frac{j}{m}\mathbf{n}$) one contact pair at a time in a loop is mathematically equivalent to **Projected Gauss-Seidel (PGS)** matrix relaxation—without ever assembling giant matrices. That breakthrough became the backbone of **`Box2D`**, **`Bullet`**, **`Rapier`**, and **`Jolt Physics`**.

In a velocity solver, "solid bodies must not overlap" is differentiated into a **velocity rule**: *"at every contact point, relative normal velocity must stop approaching ($v_n \ge 0$)."* The solver loops over all contacts ~8–10 times to adjust velocities, and only at the end advances positions via $\mathbf{x} \mathrel{+}= \mathbf{v} \Delta t$.

Velocity solvers eliminated penalty-spring explosions and powered decades of shipped games. Their inherent Achilles' heel is **positional drift**. Picture a car whose front bumper has already clipped $2\,\text{cm}$ into a garage wall. If a traffic officer only enforces a **speed** rule—setting the car's forward velocity to $0\,\text{m/s}$—the car stops going deeper, **yet the bumper remains embedded $2\,\text{cm}$ inside the wall!** Frame after frame, tiny floating-point and iteration residuals pile up until stacked crates visibly sink into each other.

To push embedded bumpers back out, velocity engines had to invent positional band-aids:

- **Baumgarte Stabilization**: sneak a velocity bias $v_{\text{bias}} = \frac{\beta}{\Delta t} d$ (typically $\beta \approx 0.1\text{–}0.2$) proportional to current overlap $d$ into the target separation velocity so the velocity solver nudges overlapping bodies apart. Simple and fast—except that bias becomes real kinetic momentum, so tuning $\beta$ walks a tightrope between spongy sinking stacks ($\beta$ too low) and phantom jittery bounce ($\beta$ too high).
- **Split Impulse / Pseudo-Velocities (`Bullet`, `PhysX`, `Rapier`)**: maintain a second "shadow velocity" vector purely for position pushout so overlap recovery does not pollute real momentum—effective, at the cost of doubling solver state and Jacobian bookkeeping.

### 3. Position-Based Dynamics (PBD / XPBD) & Modern Industry Convergence (`TGS`)

Introduced by Matthias Müller and colleagues in 2006, **Position-Based Dynamics (PBD)** flips the impulse paradigm upside down:

- **Positions come first**: integrate gravity to predict a tentative position $\tilde{\mathbf{x}}$. If a bumper clips $2\,\text{cm}$ into a wall, don't compute a spring force and don't bias velocity—**move the positions apart immediately in proportion to inverse mass so the overlap hits zero right now.**
- **Velocities follow from moved positions**: once every overlap and joint is projected onto legal geometry, derive the implicit velocity directly from the net displacement traveled during the step:

$$
\mathbf{v} = \frac{\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}}{\Delta t}
$$

Projecting positions directly kills positional drift by construction and gives simulations implicit-grade stability, which is why PBD conquered particles, cloth, and deformable solids in **NVIDIA `PhysX`** and SideFX **Houdini Vellum**.

First-generation PBD had two real limitations: spring stiffness varied awkwardly with framerate and iteration count (a rope tuned at 60 FPS turned rigid at 144 FPS), and pure position shifts couldn't express exact elastic restitution or kinetic friction. Between 2016 and 2020, Miles Macklin and Matthias Müller solved both with **XPBD** and **substepped rigid-body dynamics**:

1. **Physical Compliance $\alpha = 1 / k$**: introducing the timestep-scaled inverse stiffness $\tilde{\alpha} = \alpha / \Delta t^2$ unifies infinitely rigid contacts ($\alpha = 0$) and calibrated Hookean springs ($\alpha > 0$, in inverse $\text{N/m}$) in one equation whose stiffness stays invariant across framerates and substep counts.
2. **Two-Pass Position + Velocity Solve**: `solve_positions` removes overlap and locks static friction; right after `update_velocities`, `solve_velocities` compares post-projection velocities against pre-impact `PreSolveVel` snapshots to apply momentum-conserving elastic bounce and dynamic Coulomb friction. Both Bevy's community flagship **`Avian`** (`avian2d` / `avian3d`) and our **`bevy_newton`** run this modern substepped XPBD architecture.

Even better, look at where mainstream engines landed in the 2020s and you see **impulse solvers and XPBD converging toward the middle**: NVIDIA's **`PhysX 5`** and Erin Catto's ground-up 2024 rewrite **`Box2D v3`** (documented in his *Solver2D* benchmarks) transitioned from classic big-step PGS to **TGS (*Temporal Gauss-Seidel*)**—slicing each frame into smaller substeps and relaxing soft constraints progressively across substeps rather than hammering one $\frac{1}{60}\,\text{s}$ step ten times. Master the substepped XPBD solver we build in this book, and the internals of `Avian`, `Box2D v3`, and `PhysX 5` will all feel immediately familiar.

| Dimension | Penalty Springs | Sequential Impulses (`Box2D v2` / `Rapier` / `Jolt`) | Substepped XPBD (`Avian` / `bevy_newton`) |
| :--- | :--- | :--- | :--- |
| **Primary State** | Forces $\mathbf{F} \to$ accelerations $\mathbf{a}$ | Velocities $\mathbf{v}$ & accumulated impulses $j$ | Positions $\mathbf{x}$, orientations $\theta$ & multipliers $\lambda$ |
| **Overlap Removal** | Pushed back next frame by spring force | Baumgarte velocity bias or Split Impulse pass | Projected directly out of overlap this step |
| **Large-Step Stability** | Poor (high stiffness overshoots & explodes) | Good (aggressive Baumgarte can add jitter) | Excellent (implicit velocity derivation damps blowups) |
| **Physical Stiffness** | Direct Hooke constant $k$ | Soft constraints tuned via frequency $\text{Hz}$ & damping | Compliance $\alpha = 1/k$ ($\tilde{\alpha} = \alpha / h^2$), timestep-independent |
| **Implementation Complexity** | Tiny, but unusable for stiff solids | Heavy (Jacobians, warm-start caches, split impulses) | Direct (geometric projection + momentum reflection) |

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
