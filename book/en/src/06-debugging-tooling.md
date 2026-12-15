# Physics Debugging, Single-Stepping & Snapshots

<!-- toc -->

The worst bugs in physics programming rarely fail with a clean panic or compiler error. Instead, your simulation hums along smoothly for two seconds—everything looks fine on Frame 142—and on Frame 143 a crate simply vanishes from the screen. Query its coordinates and you find it buried at `y = -7.31` meters underground, hurtling downward at `-710 m/s` (past Mach 2).

Why is catching a physics bug at 60 FPS with `println!` practically impossible? Do the math on a single bad normal sign.

Suppose a dynamic crate $A$ of half-height $0.50\,\text{m}$ drops at $v_y = -0.50\,\text{m/s}$ onto a static platform $B$ whose top face sits at $y = 0.50\,\text{m}$ (contact threshold $y = 1.00\,\text{m}$). At the end of Frame 142, the crate's center reaches $y = 0.995\,\text{m}$—a harmless $5\,\text{mm}$ overlap that looks completely normal on screen. Under `bevy_newton`'s **A -> B** normal convention, the correct contact normal is $\mathbf{n} = (0, -1)$ (pointing downward from Crate $A$ toward Platform $B$), so `a.pos -= inv_mass_a * (d * n)` pushes the crate **upward** along $-\mathbf{n} = (0, +1)$. Now suppose a sign bug in your SAT solver flips $\mathbf{n}$ to `(0, +1)` so that $-\mathbf{n} = (0, -1)$ shoves the crate *downward* into the floor instead. Watch what unfolds inside **one single 60 Hz frame** ($\Delta t = 1/60\,\text{s}$, running 12 internal substeps of $h = 1/720\,\text{s}$):

| Substep | Predicted $y_{\text{pred}}$ ($\text{m}$) | Overlap $d$ ($\text{m}$) | Flipped-Normal $y_{\text{solved}}$ ($\text{m}$) | Derived Velocity $v_y$ ($\text{m/s}$) |
| :---: | :---: | :---: | :---: | :---: |
| 1 | `0.994287` | `0.005713` | `0.988573` | `-4.627` |
| 2 | `0.982128` | `0.017872` | `0.964255` | `-17.509` |
| 3 | `0.939918` | `0.060082` | `0.879836` | `-60.781` |
| 4 | `0.795399` | `0.204601` | `0.590798` | `-208.108` |
| 5 | `0.301740` | `0.698260` | `-0.396520` | `-710.869` |
| 12 | `-7.308277` | (exited bottom face) | `-7.308277` | `-710.964` |

XPBD's implicit velocity derivation turns any wrong-way positional shove into an exponential feedback loop: pushing the box $5.7\,\text{mm}$ deeper on Substep 1 gets divided by $h = 1/720\,\text{s}$ inside `update_velocities`, manufacturing $-4.63\,\text{m/s}$ of downward speed out of thin air. Substep 2 integrates that speed deeper into the floor, generating $-17.51\,\text{m/s}$. By Substep 5—less than seven milliseconds of simulated time—the crate hits $-710.87\,\text{m/s}$ and blasts clean out the bottom of the platform! By the time the renderer draws Frame 143, the crime scene is already seven meters below the floor. Dumping `println!` inside the substep loop across 100 bodies spews $100 \times 12 \times 60 = 72{,}000$ lines per second to your terminal, burying the first bad substep under an unreadable wall of numbers.

To tame transient physics bugs, an engine needs a microscope and a time machine built right into its runtime: **non-blocking pause and single-step controls, live vector `Gizmos` drawn directly over contacts and velocities, and deterministic JSON snapshots capable of freezing and replaying Frame 142 on demand**.

![Physics debug inspector showing collider wireframes, velocity vectors, contact normals, and frame controls](images/ch06-debug-inspector.png)

---

## How Commercial Studios Debug Physics Engines: From Wireframes to Telemetry Black Boxes

Programmers building their first physics engine often ask a fair question: *"We already render 3D models and 2D sprites on screen—why build a separate wireframe renderer and snapshot recorder just for physics?"*

Because **in real games, rendered graphics lie to you constantly**:
- Visual character meshes use skeletal animation blending, procedural foot IK, and visual frame interpolation that intentionally decouple where a sprite *draws* from where its underlying collision box *actually sits*. Invisible trigger volumes, broadphase bounding boxes, and joint anchors have no rendered mesh at all.
- Worse yet are rare "one-in-ten-thousand-frame" explosions. Picture an open-world game like *Horizon Forbidden West* or *Tears of the Kingdom*: a QA tester drives a cart up a rocky slope two hours into a playtest, and on Frame `48,219` the cart suddenly launches into the stratosphere. No C++ or Rust debugger is attached to the tester's console, and by the time they hit the screenshot button, the bad contact manifold is long gone.

Commercial studios rely on a two-tier diagnostic stack to catch these ghosts—and our `NewtonDebugPlugin` builds clean miniature versions of both tiers:

1. **Renderer-Agnostic Immediate-Mode Overlays (`b2DebugDraw`, `RapierDebugRenderPlugin`, `Avian`)**:
   A physics engine core should never depend on Vulkan, DirectX, Metal, or OpenGL. When Erin Catto created **Box2D**, he established a pattern copied across the entire industry: the physics library defines a tiny abstract drawing interface—`b2DebugDraw` (later `b2Draw`, exposing primitives like `DrawPolygon`, `DrawSolidCircle`, `DrawSegment`, and `DrawTransform`)—and lets the host game engine draw lines however it likes. In Bevy's ECS world, **Rapier** (`RapierDebugRenderPlugin`), **Avian** (`PhysicsDebugPlugin`), and our `NewtonDebugPlugin` drop the object-oriented callback ceremony altogether: an ordinary ECS system in `Update` queries live collider components and `Contacts`, feeding them straight into Bevy's built-in `Gizmos` line renderer.
2. **Out-of-Process Telemetry "Flight Black Boxes" (NVIDIA `PhysX Visual Debugger` & `JoltViewer`)**:
   For large 3D games, single-frame snapshots evolve into continuous frame-stream recorders. Two famous industrial examples are **NVIDIA PhysX Visual Debugger (PVD, now integrated into Omniverse PVD)** and Jorrit Rouwe's **`JoltViewer`** for **Jolt Physics**. While the game runs, the physics solver streams compact binary telemetry frames over a TCP socket or onto disk (`.pxd2` in PhysX, `.jor` in Jolt)—capturing every collider pose, broadphase bounding-volume tree, sleeping-island color, and contact impulse while stripping away gigabytes of textures, shaders, and audio. When a QA tester triggers a rare launch bug, they attach a 15 MB `.jor` recording to the bug report. A physics engineer opens that `.jor` file in standalone `JoltViewer`, scrubs a timeline slider backward to Frame `48,218`, zooms right into the offending contact normal in 3D, and exports that exact frame into an automated regression test. Our JSON `PhysicsSnapshot` teaches that exact industrial workflow in two hundred lines of Rust.

---

## From 2022 to Modern Bevy 0.20: Moving Beyond `bevy_editor_pls`

In Part 6 of Johan Helsing's 2022 tutorial series (written on Bevy 0.6), he wired up two third-party Git repositories to inspect his physics world:
- `bevy_editor_pls` for runtime component tree inspection and `Ctrl + Click` entity picking;
- `bevy_snap`, a helper crate he wrote to snapshot and roll back reflected components;
- A custom `XpbdLoop` accumulator returning `ShouldRun::YesAndCheckAgain`, working around a notorious early-Bevy scheduler quirk where `SystemSet::with_run_criteria` silently overwrote `AppState::Paused` checks.

Anyone who has maintained a Bevy codebase across major releases knows the catch with heavy third-party editor crates: `bevy_editor_pls` hooked deeply into internal UI and render APIs, often lagging months behind fresh Bevy releases. In **Bevy 0.20**, three first-class built-in features let us build our own zero-UI-dependency `NewtonDebugPlugin` in pure, idiomatic Bevy:

1. **Decoupled `FixedUpdate` vs. `Update` Schedules + `.run_if(...)` Conditions**: Gating the `FixedUpdate` solver chain with `physics_should_run` freezes physics cleanly while leaving camera controls, keyboard shortcuts, HUD readouts, mouse slingshot spawning, and `Gizmos` rendering completely live inside `Update`.
2. **Native Immediate-Mode `Gizmos`**: Drawing rotated collider wireframes, orientation spokes, center-of-mass local axes, velocity vectors, and contact manifolds takes single lines like `gizmos.rect_2d`, `gizmos.circle_2d`, and `gizmos.arrow_2d`—zero temporary `Mesh` allocations or debug entities required.
3. **`Reflect` + Deterministic `serde_json` Snapshots**: With `#[derive(Reflect, Serialize, Deserialize)]` on our physics types, two hundred lines of safe Rust capture and restore the entire physics world—including XPBD history components and remapped joint entity handles—both in memory and as human-readable JSON on disk.

![Debug frame loop, pause/step state machine, and snapshot dataflow](images/svg/debug-gizmo-frame-loop.svg)

---

## Pillar 1: Pause & Frame-by-Frame Single-Stepping (`PhysicsPaused` & `PhysicsStepOnce`)

There is one golden rule when pausing a game physics engine: **freeze the physics schedule, never the render or input loop.** Pausing `Time<Virtual>` globally or blocking the main thread kills your debug overlays and input polling right when you need them most.

In `src/components.rs`, we expose two tiny control resources:

```rust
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
```

Next, `src/solver.rs` defines the schedule gate `physics_should_run` and a cleanup system `consume_step_once`:

```rust
/// Run condition gating `FixedUpdate` physics systems when [`PhysicsPaused`] is active.
pub fn physics_should_run(paused: Res<PhysicsPaused>, step_once: Res<PhysicsStepOnce>) -> bool {
    !paused.0 || step_once.0
}

/// Clears [`PhysicsStepOnce`] at the end of a stepped physics tick so execution re-pauses cleanly.
pub fn consume_step_once(mut step_once: ResMut<PhysicsStepOnce>) {
    if step_once.0 {
        step_once.0 = false;
    }
}
```

Inside `NewtonPlugin::build` (`src/lib.rs`), we attach `.run_if(physics_should_run)` to the entire chained `PhysicsSet` pipeline in `FixedUpdate`, placing `consume_step_once` at the tail end of `PhysicsSet::SyncTransforms`:

```rust
        // Configure top-level `FixedUpdate` pipeline gated by `physics_should_run`.
        app.configure_sets(
            FixedUpdate,
            (
                PhysicsSet::Broadphase,
                PhysicsSet::Substeps,
                PhysicsSet::SyncTransforms,
            )
                .chain()
                .run_if(physics_should_run),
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
            (sync_transforms, consume_step_once)
                .chain()
                .in_set(PhysicsSet::SyncTransforms),
        );
```

![Timeline of Render Update, fixed-timestep accumulator, and 12-substep PhysicsSubstepSchedule](images/svg/fixedupdate-substep-timeline.svg)

Here is the state machine governing `Space` (pause/resume), `S` / `->` (single-step one fixed tick), and `K` / `L` (save/restore snapshot):

```mermaid
stateDiagram-v2
    [*] --> Running: App startup
    Running --> Paused: Press Space (PhysicsPaused = true)
    Paused --> Running: Press Space (PhysicsPaused = false)
    Paused --> StepOnce: Press S or Right Arrow (PhysicsStepOnce = true)
    Running --> StepOnce: Press S or Right Arrow (sets PhysicsPaused = true)
    StepOnce --> Paused: 1 FixedUpdate tick (12 substeps) finishes & consume_step_once clears flag
    Paused --> Paused: Press K to save JSON snapshot / Press L to restore & refresh Gizmos
```

```admonish warning title="Why Must consume_step_once Live Inside FixedUpdate Rather Than Update?"
Suppose your monitor runs at 144 Hz (`Update` ticks every `6.94 ms`) while physics runs at 60 Hz (`FixedUpdate` ticks every `16.67 ms`).

If you cleared `PhysicsStepOnce(false)` at the end of `Update`, pressing `S` on a render frame where `Time<Fixed>` had not yet accumulated `16.67 ms` would clear the flag *before* `FixedUpdate` ever ran—swallowing your keypress! Conversely, during a frame hitch where Bevy runs two `FixedUpdate` ticks back-to-back inside one render frame, clearing the flag inside `PhysicsSet::SyncTransforms` guarantees **exactly one** `1/60 s` physics tick (12 substeps) executes per `S` press before immediately re-locking into `Paused`.
```

---

## Pillar 2: X-Ray Vision with Bevy `Gizmos`

Rendered `Mesh2d` sprites only show where visual `Transform`s landed at the end of the frame. When diagnosing solver math, we need X-ray vision into the physics state itself: exact collider boundaries, circle rotation angles, center-of-mass local axes, linear velocity vectors, broadphase AABBs, joint anchors, and—most important of all—**live contact points and contact normal vectors**.

During `solve_positions` (`src/solver.rs`), we record every resolved contact from the most recent substep into the `Contacts` resource:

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
    /// Normal positional Lagrange multiplier `λ_n` (in `kg·m`), where `F_n = λ_n / sub_dt²`.
    pub normal_lambda: f32,
    /// Tangential static-friction Lagrange multiplier `λ_t` applied during `solve_positions`.
    pub tangent_lambda: f32,
}

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);
```

Then `draw_physics_gizmos` (`src/debug.rs`) runs every render frame in `Update`—even while `FixedUpdate` is paused!—constructing a 2D rigid transform `Isometry2d::new(pos.0, Rot2::radians(r.as_angle()))` for each body and drawing color-coded overlays:

```rust
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    bodies: Query<(
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Aabb>,
        Option<&StaticBody>,
        Option<&RigidBody>,
        Option<&Mass>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    joints: Query<&DistanceJoint>,
    positions: Query<(&Pos, Option<&Rot>)>,
) {
    for (pos, rot, vel, aabb, static_marker, rb, mass, col, circle, rbox) in &bodies {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let r = rot.copied().unwrap_or(Rot::ZERO);
        let is_static = static_marker.is_some()
            || matches!(rb, Some(RigidBody::Static))
            || mass.is_none_or(|m| m.inv() == 0.0);

        let outline_color: Color = if is_static {
            SLATE_GRAY.into()
        } else {
            LIME.into()
        };
        let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));

        if config.show_colliders {
            match shape {
                Collider::Circle { radius } => {
                    gizmos.circle_2d(iso, radius, outline_color);
                    let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);
                    gizmos.line_2d(pos.0, spoke, outline_color);
                }
                Collider::Box { size } => {
                    gizmos.rect_2d(iso, size, outline_color);
                }
            }
        }

        if config.show_com_axes && !is_static {
            let axis_len = 0.22;
            gizmos.line_2d(
                pos.0,
                pos.0 + r.rotate_vec(Vec2::X * axis_len),
                ORANGE_RED,
            );
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
        }

        if config.show_velocities
            && !is_static
            && let Some(v) = vel
            && v.0.length_squared() > 1e-4
        {
            gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
        }
        // ... (AABB & DistanceJoint gizmo layers)
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }
    // ...
}
```

Each color tells you something specific at a glance:
- **Lime (`LIME`) vs. Slate Gray (`SLATE_GRAY`) outlines**: distinguish dynamic bodies from static obstacles. Every circle also draws an internal **orientation spoke** from its center to its local $+X$ rim (`pos.0 + r.rotate_vec(Vec2::X * radius)`), making spin versus skidding unmistakable.
- **Orange-Red / Lime crosshairs (`show_com_axes`)**: mark each dynamic body's center of mass and local orthonormal frame.
- **Aqua arrows (`AQUA`)**: show linear velocity $\mathbf{v}$ scaled by `velocity_scale` (`0.18`).
- **Coral dots (`CORAL`) + Magenta arrows (`MAGENTA`)**: pinpoint every active contact anchor `c.point` and its unit normal `c.normal` pointing from Body A toward Body B. Number keys `1` through `4` toggle colliders, velocities, contacts, and broadphase yellow AABBs independently at any time.

![Gizmo vector overlay anatomy and flipped-normal 12-substep blow-up](images/svg/ch06-flipped-normal-gizmo-anatomy.svg)

Alongside passive overlays, `debug_mouse_slingshot` converts cursor coordinates into world space via `camera.viewport_to_world_2d(cam_transform, cursor)`: left-click dragging flings new dynamic balls into the arena, and right-click dragging flings spinning dynamic boxes—even while paused, letting you line up custom test shots and step through impact one frame at a time!

---

## Pillar 3: Deterministic World Snapshots (`PhysicsSnapshot`)

Single-stepping lets you walk forward slowly, but what happens when you tap `S` one frame too far past Frame 142? Restarting the binary and trying to reproduce the exact mouse fling by hand is misery. That is why we pair single-stepping with **deterministic world snapshots**.

Serializing an ECS XPBD world faithfully requires getting three subtle engineering details right:

1. **Capture XPBD history components alongside `Pos` and `Vel`**:
   `BodySnapshot` records `pos`, `prev_pos`, `rot`, `prev_rot`, `vel`, `pre_solve_vel`, `ang_vel`, and `pre_solve_ang_vel` along with mass, inertia, restitution, friction, compliance, collider shape, and mesh RGBA color. Omitting `prev_pos` or `pre_solve_vel` would corrupt implicit velocity derivation or restitution on the very first substep after loading!
2. **Sort entities deterministically before saving**:
   ECS query iteration order can depend on archetype table layout and despawn history—and Gauss-Seidel pair solving is order-dependent! Inside `PhysicsSnapshot::capture`, we sort explicitly by `Entity::to_bits()`:
   ```rust
   // Sort deterministically by Entity bits so snapshots are reproducible.
   entity_list.sort_by_key(|(e, _)| e.to_bits());
   ```
3. **Remap `Entity` handles inside joints to dense array indices**:
   When restoring a snapshot, we despawn existing physics entities and spawn fresh ones. Freshly spawned Bevy `Entity` IDs carry incremented generation counters, so raw serialized `Entity` bits inside a `DistanceJoint` would dangle! Instead, `JointSnapshot` stores `body_a: usize` and `body_b: usize` indexing into `PhysicsSnapshot::bodies`, rebinding to `spawned_entities[j.body_a]` upon `restore`:

```rust
/// Serializable state of a [`DistanceJoint`] referencing body indices in [`PhysicsSnapshot::bodies`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointSnapshot {
    pub body_a: usize,
    pub body_b: usize,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
    pub compliance: f32,
}

/// Complete deterministic snapshot of the physics world (bodies, joints, gravity, substeps).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
    pub joints: Vec<JointSnapshot>,
}
```

Right at the bottom of `PhysicsSnapshot::restore`, we run two cached systems immediately on `&mut World`:

```rust
        // Refresh AABBs and Transforms right after restoring.
        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
```

Because those two systems execute immediately on restore, pressing `L` (or `F9`) while `PAUSED` snaps every visual mesh and `Gizmos` wireframe back to its exact saved coordinates without waiting for a `FixedUpdate` tick. Furthermore, pressing `K` writes both to the in-memory `SavedSnapshot` resource *and* to `/tmp/bevy_newton_snapshot.json` on disk—so you can close the window, fix a bug in Rust, recompile with `cargo run`, hit `L`, and drop straight back into your saved repro scene!

---

## Determinism & Multiplayer Rollback Netcode

Earlier in `PhysicsSnapshot::capture`, we explicitly sorted entities with `entity_list.sort_by_key(|(e, _)| e.to_bits())` in the name of **determinism**. If you are new to physics or multiplayer engineering, it helps to pin down what that word actually demands—and why a mismatch in the seventh decimal place can ruin an online match.

A physics engine is **deterministic** if, given the exact same starting snapshot and the exact same sequence of player inputs on every tick, re-running the simulation produces **bit-for-bit identical floating-point coordinates** five thousand frames later.

Beyond local bug reproduction, determinism is the lifeblood of **Rollback Netcode**—the networking architecture behind modern fighting games (GGPO / *Street Fighter*), high-speed physics sports games (*Rocket League*), and lockstep real-time strategy games (*StarCraft*, where streaming transforms for 2,000 units every frame would saturate player bandwidth). Rollback works like a high-speed time machine:
- Clients send only tiny controller input packets (`"Player 2 pressed Jump on Tick 100"`) across the internet;
- Instead of freezing the screen while waiting for remote packets, your local client *predicts* that remote players held their previous input and keeps simulating immediately (giving instant, zero-latency controls!);
- Suppose on Tick 104 a delayed packet arrives revealing that Player 2 actually jumped back on **Tick 100**: your engine instantly restores its cached **Tick 100 snapshot** from a ring buffer, inserts the true input, and **re-simulates Ticks 100 → 101 → 102 → 103 → 104 in under a millisecond** before rendering Tick 104!

Here is the catch: if two players' machines compute even a $0.000001\,\text{m}$ difference during a collision on Tick 100, chaotic multi-body bounces amplify that one-part-in-a-million gap within seconds until one player sees the ball ricochet into the goal and the other sees it bounce wide—a catastrophic multiplayer **Desync**.

In real-world engine engineering, determinism comes in two distinct tiers of difficulty:

### 1. Same-Machine Determinism
Replaying a snapshot on the *same* CPU and compiled binary always lands on identical bits. Even reaching this baseline requires plugging four classic leaks:
- **Never feed variable render frame delta into physics**: always run inside a fixed-step accumulator like `FixedUpdate`;
- **Eliminate randomized container order**: Rust's standard `HashMap` seeds itself with random per-process SipHash keys (iterating in a different order on every launch!), and ECS query order shifts as archetypes split. Every pair or body list entering a sequential Gauss-Seidel solver must be sorted by a stable key (`Entity::to_bits()` or deterministic `BodyId`);
- **Serialize or clear every hidden history state**: forgetting `PrevPos`, `PreSolveVel`, or `joint.lambda` injects phantom impulses on the restored tick;
- **Sort multi-threaded outputs before solving**: if worker threads detect narrowphase contacts in parallel, merge and sort those manifolds deterministically rather than consuming them in thread-completion race order.

### 2. Cross-Platform Determinism (`x86_64` vs. `aarch64` ARM vs. WebAssembly)
Now pit a Windows PC (Intel/AMD `x86_64`) against an Apple Silicon Mac or Nintendo Switch (`aarch64` ARM) and a browser tab (`wasm32`). Even running the *exact same Rust source code*, standard `f32` math will diverge in its lowest bit (`1 ULP`—Unit in the Last Place) for three hardware reasons:
1. **Floating-point addition is not associative**: in 32-bit IEEE-754 arithmetic, `(a + b) + c` does not equal `a + (b + c)` because each intermediate sum rounds to a 24-bit mantissa. Different compiler instruction reordering alters rounding bits.
2. **FMA (`Fused Multiply-Add`) instruction differences**: ARM chips and AVX2-enabled x86 builds often fuse `a * b + c` into a single hardware `fma` instruction that rounds **once**, whereas builds without FMA multiply `a * b` (rounding once) and then add `c` (rounding a second time)—producing a `1 ULP` discrepancy!
3. **OS math library differences**: `f32::sin`, `cos`, and `atan2` delegate to the host OS C math library (Windows MSVC, Linux `glibc`, macOS `libSystem`), whose polynomial approximations differ slightly on boundary inputs.

Here is how production physics engines tackle determinism across the spectrum:

| Engine / Approach | Determinism Tier | Key Engineering Techniques | Best Fit |
| :--- | :--- | :--- | :--- |
| **`bevy_newton`** | Same-machine deterministic | Fixed `FixedUpdate` step + `Entity::to_bits()` sorting + full-history JSON `PhysicsSnapshot` | Local bug replay, headless regression tests, single-platform rollback prototypes |
| **`Rapier` (`enhanced-determinism` feature)** | Strict cross-platform (single-threaded) | Pure-Rust software IEEE-754 transcendentals (`libm`), zero hardware FMA contraction, deterministic island & contact ordering | Rust / Bevy / WebAssembly cross-platform multiplayer & rollback netcode |
| **`Jolt Physics` (`CROSS_PLATFORM_DETERMINISTIC`)** | Strict cross-platform (even multi-core!) | Enforces `-ffp-contract=off` (no FMA), custom bit-identical `Sin`/`ATan2` polynomials, deterministic `BodyID` sorting after parallel broadphase/narrowphase batches | Large-scale 3D cross-play action & sports games across PC and consoles |
| **Fixed-Point Physics (classic fighting/RTS engines)** | Naturally bit-exact everywhere | Replaces `f32` entirely with `i32` / `i64` fixed-point integers (e.g. `65,536 units = 1 meter`); integer arithmetic never varies across CPUs | Frame-strict 2D/2.5D fighting games & lockstep RTS engines with thousands of units |

Notice how our Chapter 5 decision to store orientation as `Rot { cos, sin }` pays an unexpected dividend here too: rotating collider vertices with pure multiplies and adds avoids calling `sin_cos` or `atan2` inside hot narrowphase loops!

---

## Worked Diagnostic Scenario: Catching the Frame 142 Flipped-Normal Bug

Let's walk through how `NewtonDebugPlugin` turns the "crate vanishes at 60 FPS on Frame 143" mystery from our opening table into a three-minute fix:

### Step 1: Snapshot Right Before Impact (`K` / `F5`)
Run the scene until the falling crate is roughly two frames above the platform (Frame 140). Hit `Space` to freeze time and press `K`. The top-left HUD confirms:
`Saved 10 bodies to /tmp/bevy_newton_snapshot.json`.

### Step 2: Single-Step Into First Contact & Check the Magenta Normal (`S` + `Gizmos`)
Tap `S` twice to step forward to Frame 142, where the bottom edge of the crate first overlaps the platform by $5\,\text{mm}$. Stop and inspect the contact gizmo:
- **Expected convention**: With Body A as the upper crate and Body B as the lower platform, `ContactManifold` defines `normal` pointing **A -> B** (straight downward `(0, -1)`), so `a.pos -= inv_mass_a * impulse` pushes Body A **upward** out of the floor.
- **What the gizmo reveals**: The magenta arrow on the coral contact dot points straight **upward** `(0, +1)` into the crate's belly! Inside `collide_box_box`, the minimum-penetration SAT axis forgot to orient itself along `center_b - center_a` (`if dir.dot(best_axis) < 0.0 { best_axis = -best_axis; }`), causing the normal sign to flip whenever a crate landed slightly left of center.
- Tap `S` one more time to Frame 143 to confirm: the aqua velocity arrow shoots off the bottom of the window as the crate gets sucked underground.

### Step 3: Verify in JSON, Fix the Sign, and Reload (`L` / `F9`)
Open `/tmp/bevy_newton_snapshot.json` in any editor to inspect the exact pre-crash numbers:

```json
{
  "gravity": [0.0, -9.81],
  "substeps": 12,
  "bodies": [
    {
      "is_static": false,
      "pos": [3.5, -1.245],
      "prev_pos": [3.5, -1.2443],
      "rot": { "cos": 1.0, "sin": 0.0 },
      "prev_rot": { "cos": 1.0, "sin": 0.0 },
      "vel": [0.0, -0.5],
      "pre_solve_vel": [0.0, -0.5],
      "ang_vel": 0.0,
      "pre_solve_ang_vel": 0.0,
      "mass": 1.0,
      "inertia": 0.11854167,
      "restitution": 0.15,
      "friction": { "static_coeff": 0.65, "dynamic_coeff": 0.65 },
      "compliance": 0.0,
      "collider": { "Box": { "size": [1.0, 0.65] } },
      "color_rgba": [0.22, 0.45, 0.78, 1.0]
    }
  ],
  "joints": []
}
```

Add the missing dot-product normal alignment check in narrowphase collision, recompile, press `Space` then `L` to reload `/tmp/bevy_newton_snapshot.json` directly from disk, and tap `S` through Frames 142, 143, and 144. The magenta normal points cleanly A -> B, and the crate settles right onto the platform. Better yet, you can paste that exact JSON snippet into `tests/physics_tests.rs` as a permanent headless regression test!

```admonish tip title="Telling a Flipped Normal Apart from Fast-Bullet Tunneling"
Single-stepping also makes **high-speed tunneling** obvious in seconds. Left-click near the left wall, drag all the way across the window, and release to fire a $40\,\text{m/s}$ ball toward the $0.4\,\text{m}$-thick angled wedge.

At our default 12 substeps ($h = 1/720\,\text{s}$), the ball travels only $40 / 720 \approx 0.055\,\text{m}$ per substep—well under $0.4\,\text{m}$—so it bounces cleanly! Now lower `SubstepCount` to `1` ($40 / 60 \approx 0.67\,\text{m}$ per step) and tap `S`: on one frame the ball sits in front of the wedge, and on the very next frame it sits behind the wedge **without a coral contact dot ever appearing**. Zero contact dots means tunneling (step size larger than obstacle thickness); a contact dot that sucks bodies inward means an inverted normal!
```

---

## Running the Interactive Debugger Sandbox: `part6_debugging`

Fire up the Chapter 6 sandbox:

```bash
cargo run --example part6_debugging
```

Enabling the full debugger in any Bevy app takes nothing more than adding `NewtonDebugPlugin` next to `NewtonPlugin`:

```rust
fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
}
```

As soon as the window opens, a heavy $2.5\,\text{kg}$ wrecker ball arcs from the left toward a five-story crate tower on the right. Try every tool in the HUD:

| Key / Mouse Input | Debugger Action |
| :--- | :--- |
| `Space` | Pause / Resume `FixedUpdate` solver while keeping camera & `Gizmos` live |
| `S` or `→` (Right Arrow) | Enter paused mode and advance **1 fixed physics frame (12 substeps)** |
| `K` or `F5` | Save deterministic world snapshot to memory & `/tmp/bevy_newton_snapshot.json` |
| `L` or `F9` | Restore world snapshot instantly (replay the tower impact as many times as you like!) |
| `1` / `2` / `3` / `4` | Toggle collider wireframes / aqua velocity arrows / contacts & normals / yellow AABBs |
| Left-Click Drag & Release | Slingshot-fling a new dynamic circle along your drag vector |
| Right-Click Drag & Release | Slingshot-fling a spinning dynamic box into the scene |

---

## Hands-On Experiments

1. **Slow-Motion Wrecking-Ball Forensics**:
   Run `part6_debugging`, hit `Space` and `K` right before the red wrecker ball strikes the five-box tower, and press `4` to turn on broadphase yellow AABBs. Tap `S` frame by frame through the crash: count how many coral contact points light up simultaneously as shockwaves travel down the stack. Press `L` to rewind, right-click fling an extra counterweight crate onto the roof of the tower while paused, and step forward again to compare the collapse!
2. **JSON Snapshot Surgery**:
   Press `K` to write `/tmp/bevy_newton_snapshot.json`, open that JSON file in your text editor, and change the wrecker ball's `"mass"` from `2.5` to `250.0` (or set `"gravity"` to `[0.0, 2.0]` for low reverse gravity). Restart `cargo run --example part6_debugging` (so the empty in-memory slot falls back to loading `/tmp/bevy_newton_snapshot.json` from disk) and press `L` to watch your edited universe play out!
3. **Build a 5-Second Rollback Ring Buffer**:
   Modeled after `SavedSnapshot`, add a `SnapshotHistory(VecDeque<PhysicsSnapshot>)` resource that pushes `PhysicsSnapshot::capture(world)` at the end of every `FixedUpdate` tick (capping length at `300` frames = 5 seconds). Bind `KeyCode::ArrowLeft` while paused to pop the latest snapshot and call `snap.restore(world)`—giving your engine true **frame-by-frame time rewind**, the exact foundation behind rollback netcode in fighting and multiplayer physics games!
