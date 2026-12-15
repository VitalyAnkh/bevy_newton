# Physics Debugging, Single-Stepping & Snapshots

<!-- toc -->

At the end of Chapter 5, our hand-typed engine could already collide and spin dynamic boxes and balls at 60 FPS (`examples/part5_spinning.rs`). Try modifying a few lines of narrowphase collision math, however, and you will quickly hit the most maddening moment in physics programming: everything runs smoothly up through Frame 142, and on Frame 143 a crate vanishes off the screen—buried at `y = -7.31 m` underground and screaming downward at `-710 m/s` (past Mach 2).

Why is catching a transient physics bug at 60 FPS with `println!` practically impossible? Check the numbers on a single flipped normal sign. Suppose dynamic crate $A$ (half-height $0.50\,\text{m}$) drops at $v_y = -0.50\,\text{m/s}$ onto static platform $B$ whose top face sits at $y = 0.50\,\text{m}$ (contact threshold $y = 1.00\,\text{m}$). At the end of Frame 142, the crate sits at $y = 0.995\,\text{m}$—a tiny $5\,\text{mm}$ overlap. Under our **A -> B** convention, the true normal points downward from Crate $A$ toward Platform $B$, $\mathbf{n} = (0, -1)$, pushing Crate $A$ **upward** along $-\mathbf{n} = (0, +1)$. If an SAT sign mistake flips $\mathbf{n}$ to `(0, +1)` so $-\mathbf{n} = (0, -1)$ shoves the crate *downward* into the floor, watch what happens inside **one single 60 Hz frame** ($\Delta t = 1/60\,\text{s}$, executing 12 substeps of $h = 1/720\,\text{s}$):

| Substep | Predicted $y_{\text{pred}}$ ($\text{m}$) | Overlap $d$ ($\text{m}$) | Flipped-Normal $y_{\text{solved}}$ ($\text{m}$) | Derived Velocity $v_y$ ($\text{m/s}$) |
| :---: | :---: | :---: | :---: | :---: |
| 1 | `0.994287` | `0.005713` | `0.988573` | `-4.627` |
| 2 | `0.982128` | `0.017872` | `0.964255` | `-17.509` |
| 3 | `0.939918` | `0.060082` | `0.879836` | `-60.781` |
| 4 | `0.795399` | `0.204601` | `0.590798` | `-208.108` |
| 5 | `0.301740` | `0.698260` | `-0.396520` | `-710.869` |
| 12 | `-7.308277` | (exited bottom face) | `-7.308277` | `-710.964` |

Within 5 substeps (under 7 milliseconds), `update_velocities` amplifies that wrong-way positional shove past Mach 2 and blasts the crate clean through the platform before Frame 143 ever renders a pixel! Meanwhile, printing every substep contact across 100 bodies floods your terminal with $100 \times 12 \times 60 = 72{,}000$ lines per second. Before we code Coulomb friction in Chapter 7, let's build a microscope and a time machine directly into our engine: `NewtonDebugPlugin`.

### Chapter Build Roadmap

We will hand-code our zero-UI-dependency interactive debugger in four progressive steps:
1. **Step 1 — Freezing Time & Frame-by-Frame Stepping**: Add `PhysicsPaused`, `PhysicsStepOnce`, `physics_should_run`, and `consume_step_once` across `src/components.rs`, `src/solver.rs`, and `src/lib.rs` to pause with `Space` and advance one exact physics tick with `S`.
2. **Step 2 — X-Ray `Gizmos` & Mouse Slingshot**: Export `Contacts` from `solve_positions`, then create `src/debug.rs` and hand-code `draw_physics_gizmos` (collider wireframes, circle rotation spokes, velocity arrows, and magenta contact normals) plus `debug_mouse_slingshot`.
3. **Step 3 — Deterministic JSON World Snapshots**: Add `serde` and `serde_json`, then hand-code `PhysicsSnapshot::capture` and `restore`—solving deterministic `Entity` ordering and `(index, generation)` respawn pitfalls so `K` and `L` save and rewind the entire world cleanly.
4. **Step 4 — Assembling `NewtonDebugPlugin` & Hunting Frame 142 Live**: Wire up `examples/part6_debugging.rs`, catch our flipped-normal bug in three minutes flat, and spot the "greased-ice skidding" clue with our new slingshot and orientation spoke.

![Physics debug inspector showing collider wireframes, velocity vectors, contact normals, and frame controls](images/ch06-debug-inspector.png)

---

## Step 1: Hand-Coding Pause & Frame-by-Frame Single-Stepping (`PhysicsPaused` & `PhysicsStepOnce`)

In [Part 6](https://johanhelsing.studio/posts/physics-06-debugging) of [Johan Helsing](https://johanhelsing.studio/)'s 2022 tutorial (written on Bevy 0.6), he pulled in two external Git crates—[`bevy_editor_pls`](https://github.com/jakobhellermann/bevy_editor_pls) and [`bevy_snap`](https://github.com/johanhelsing/bevy_snap)—and wrote a custom `ShouldRun::YesAndCheckAgain` loop accumulator. Heavy third-party UI editor crates frequently break for months across major Bevy upgrades; in modern [**Bevy 0.20**](https://bevyengine.org/), built-in `FixedUpdate` `.run_if(...)` gates, immediate-mode `Gizmos`, and [`serde_json`](https://docs.rs/serde_json) let us write a cleaner, zero-external-UI debugger in two hundred lines of pure Bevy Rust.

There is one golden rule when pausing a physics engine: **freeze the `FixedUpdate` physics solver, never the `Update` render and input loop.**

![Debug frame loop, pause/step state machine, and snapshot dataflow](images/svg/debug-gizmo-frame-loop.svg)

### 1. Add the Pause & Single-Step Resources

Open `src/components.rs` and append two tiny control resources at the bottom:

```rust
/// Controls whether the `FixedUpdate` physics solver is paused.
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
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
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

impl PhysicsStepOnce {
    #[inline]
    pub fn request(&mut self) {
        self.0 = true;
    }
}
```

### 2. Gate `FixedUpdate` & Consume Single-Step Requests

Open `src/solver.rs` and add two compact scheduling functions:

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

Now open `src/lib.rs` inside `NewtonPlugin::build`, initialize both resources, attach `.run_if(physics_should_run)` to the chained `FixedUpdate` pipeline, and schedule `consume_step_once` right after `sync_transforms`:

```rust
        app.init_resource::<PhysicsPaused>()
            .init_resource::<PhysicsStepOnce>();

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

### Line-by-Line Walkthrough: Why Must `consume_step_once` Live Inside `FixedUpdate`?

Those scheduling lines hide a classic dual-clock pitfall that trips up almost everyone the first time they build a single-stepper. Walk through both lines carefully:

1. **The condition `!paused.0 || step_once.0`**:
   - During normal play, `paused.0 == false`, so `FixedUpdate` runs every `16.67 ms`;
   - Hit `Space` and `paused.0` flips to `true` while `step_once.0` is `false`—the condition returns `false`, skipping `Broadphase -> Substeps -> SyncTransforms` completely while `Update` keeps rendering at full monitor refresh rate;
   - Hit `S` and our keyboard system sets `paused.0 = true` *and* `step_once.0 = true`, temporarily opening the `physics_should_run` gate.
2. **Why schedule `consume_step_once` at the tail of `FixedUpdate` rather than at the end of `Update`?**
   Trace the timeline on a **144 Hz monitor**: `Update` runs every `6.94 ms`, whereas `Time<Fixed>` only fires `FixedUpdate` once its accumulator reaches `16.67 ms`.
   - If you cleared `step_once.0 = false` at the end of `Update`: suppose you press `S` on a render frame when `Time<Fixed>` has only accumulated `6.94 ms`. `FixedUpdate` does not run on that render frame at all—yet the end of `Update` immediately wipes `step_once.0` back to `false`, swallowing your keypress! You would have to mash `S` two or three times before anything moved.
   - Conversely, suppose a frame lag spike (`35 ms`) causes Bevy to run **two** `FixedUpdate` ticks back-to-back during a single render frame. Because `consume_step_once` runs inside `FixedUpdate` right after `sync_transforms`, the first `FixedUpdate` tick completes its 12 substeps, syncs `Transform`, and immediately flips `step_once.0 = false`—blocking the second `FixedUpdate` tick before it starts! Whether your screen runs at 30 Hz or 240 Hz, **one `S` press always equals one exact 12-substep physics tick**.

![Timeline of Render Update, fixed-timestep accumulator, and 12-substep PhysicsSubstepSchedule](images/svg/fixedupdate-substep-timeline.svg)

Combined with our `K` / `L` snapshot keys in Step 3, the debugger state machine transitions cleanly:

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

---

## Step 2: Hand-Coding X-Ray `Gizmos` & the Mouse Slingshot (`src/debug.rs`)

Time freezes on command now, yet colored `Mesh2d` quads still hide what our solver is thinking: we cannot see circle spin, velocity vectors, or contact normal directions. Let's draw them directly onto the screen.

### 1. Upgrade `SolvedContact` to Export Contact Points & Penetration Depth

In Chapter 5, `solve_positions` only recorded the entity pair, lever arms `r_a` / `r_b`, and `normal` so `solve_velocities` could apply rotational restitution. To draw exact contact locations on screen, open `src/solver.rs` and expand `SolvedContact` with world-space `point` and `penetration` (making sure `.init_resource::<Contacts>()` is registered in `NewtonPlugin::build`):

```rust
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub point: Vec2,       // <-- Ch 06 NEW: world-space contact point (for coral dot gizmo)
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub normal: Vec2,
    pub penetration: f32,  // <-- Ch 06 NEW: overlap depth
}

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);
```

Clear `contacts.0.clear()` at the top of `solve_positions` and push a `SolvedContact` using the anchor midpoint `world_pt = 0.5 * ((pos_a + r_a) + (pos_b + r_b))` for each resolved contact. Because `solve_positions` does not run while paused, `Contacts` retains the exact contact manifold from the last stepped tick so `Update` can keep drawing it while frozen!

### 2. Create `src/debug.rs` & Hand-Code `draw_physics_gizmos`

Create `src/debug.rs` (exposing `pub mod debug; pub use debug::*;` in `src/lib.rs`). First define `DebugGizmoConfig` to hold layer toggles and vector display scales:

```rust
#[derive(Resource, Debug, Clone)]
pub struct DebugGizmoConfig {
    pub show_colliders: bool,
    pub show_velocities: bool,
    pub show_contacts: bool,
    pub show_com_axes: bool,
    pub show_aabbs: bool,
    pub velocity_scale: f32,
    pub normal_scale: f32,
    pub enable_controls: bool,
    pub enable_mouse_spawn: bool,
    pub enable_hud: bool,
    pub snapshot_path: PathBuf,
}
```

Next, hand-code `draw_physics_gizmos`:

```rust
#[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    bodies: Query<(
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Aabb>,
        Option<&StaticBody>,
        Option<&Mass>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    for (pos, rot, vel, aabb, static_marker, mass, col, circle, rbox) in &bodies {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let r = rot.copied().unwrap_or(Rot::ZERO);
        let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);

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
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::X * axis_len), ORANGE_RED);
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
        }

        if config.show_velocities
            && !is_static
            && let Some(v) = vel
            && v.0.length_squared() > 1e-4
        {
            gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
        }

        if config.show_aabbs
            && let Some(box_aabb) = aabb
        {
            let center = 0.5 * (box_aabb.min + box_aabb.max);
            let size = box_aabb.max - box_aabb.min;
            gizmos.rect_2d(
                Isometry2d::from_translation(center),
                size,
                Color::srgba(1.0, 0.85, 0.2, 0.35),
            );
        }
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }
}
```

### Unpacking the Geometry Lines Inside `draw_physics_gizmos`

- **`let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));`**: Bevy 0.20's 2D `Gizmos` primitives accept an `Isometry2d` (combining 2D translation `Vec2` + rotation `Rot2`). Passing `iso` into `gizmos.rect_2d(iso, size, ...)` draws an exact oriented box wireframe without manually rotating all four corners!
- **`let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);`**: A plain circle outline looks identical at $0^\circ$ and $180^\circ$. Rotating the local $+X$ radius vector `(radius, 0)` by `r` and drawing a radial **orientation spoke** makes ball spin versus flat skidding jump out immediately in Chapter 7.
- **`gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);`**: Draws a `0.45 m` magenta normal arrow rooted at each coral contact dot `c.point`. An inverted **A -> B** normal is visible in half a second.

![Gizmo vector overlay anatomy and flipped-normal 12-substep blow-up](images/svg/ch06-flipped-normal-gizmo-anatomy.svg)

### 3. Hand-Coding the Mouse Slingshot Spawner (`debug_mouse_slingshot`)

Passive wireframes are great; being able to fire custom test projectiles at any angle is even better. Add `SlingshotState` and `debug_mouse_slingshot` to `src/debug.rs`:

```rust
#[derive(Resource, Default)]
struct SlingshotState {
    left_drag_start: Option<Vec2>,
    right_drag_start: Option<Vec2>,
    cursor_world: Option<Vec2>,
}

fn debug_mouse_slingshot(
    mut commands: Commands,
    config: Res<DebugGizmoConfig>,
    mouse: Option<Res<ButtonInput<MouseButton>>>,
    windows: Query<&Window>,
    cameras: Query<(&Camera, &GlobalTransform)>,
    mut meshes: Option<ResMut<Assets<Mesh>>>,
    mut materials: Option<ResMut<Assets<ColorMaterial>>>,
    mut slingshot: ResMut<SlingshotState>,
) {
    if !config.enable_mouse_spawn {
        return;
    }
    let (Some(mouse), Some(meshes), Some(materials)) = (mouse, meshes.as_mut(), materials.as_mut())
    else {
        return;
    };
    let (Ok(window), Ok((camera, cam_transform))) = (windows.single(), cameras.single()) else {
        return;
    };

    // Convert window pixel coordinates into 2D physics world meters
    let world_pos = window
        .cursor_position()
        .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
    slingshot.cursor_world = world_pos;
    let Some(pos) = world_pos else { return };

    if mouse.just_pressed(MouseButton::Left) {
        slingshot.left_drag_start = Some(pos);
    }
    if mouse.just_released(MouseButton::Left)
        && let Some(start) = slingshot.left_drag_start.take()
    {
        let launch_vel = (start - pos) * 3.5;
        let radius = 0.35;
        commands.spawn((
            Mesh2d(meshes.add(Circle::new(radius))),
            MeshMaterial2d(materials.add(Color::srgb(0.25, 0.82, 0.96))),
            Transform::from_translation(start.extend(0.0)),
            DynamicCircleBuilder::new(radius)
                .pos(start)
                .vel(launch_vel)
                .restitution(0.55)
                .build(),
        ));
    }
    // (Right-click MouseButton::Right similarly spawns a spinning DynamicBoxBuilder)
}
```

Check out two handy details in that code:
1. **`camera.viewport_to_world_2d(cam_transform, cursor)`**: Raw cursor pixels (measured from the top-left window corner, like `(640, 360)`) cannot be fed into physics meters directly. Bevy 0.20's `viewport_to_world_2d` inverts the camera's `OrthographicProjection { scale: 0.02, .. }` and camera transform in one call, returning exact world meters `pos`.
2. **`let launch_vel = (start - pos) * 3.5;`**: Subtracting release position `pos` from click anchor `start` creates an intuitive slingshot—pulling down-left launches the ball up-right! Because this system lives in `Update`, you can even pause with `Space`, queue up three projectiles aimed at a stack, and tap `S` to watch the multi-way impact frame by frame!

---

## Step 3: Hand-Coding Deterministic JSON Snapshots (`PhysicsSnapshot`)

Single-stepping walks forward cleanly, but what if you tap `S` one frame too far past Frame 142? Now is the right moment to bring in [`serde`](https://serde.rs/) and [`serde_json`](https://docs.rs/serde_json) and build `PhysicsSnapshot` inside `src/debug.rs` so `K` saves the entire physics world to readable JSON and `L` rewinds time instantaneously.

### 1. Add `serde` & Define the Body Snapshot Structs

Add `serde` and `serde_json` to `[dependencies]` in `Cargo.toml` (enabling the `serde` feature on `glam`/`bevy_math` for `Vec2`, and adding `#[derive(Serialize, Deserialize)]` onto `Collider` and `Rot` from Chapters 4 and 5):

```toml
serde = { version = "1", features = ["derive"] }
serde_json = "1"
```

Next, pack every physical and visual property our bodies carry so far (Chapters 1–5) into `BodySnapshot` and `PhysicsSnapshot` in `src/debug.rs`:

```rust
/// Complete serializable state of a single physics body.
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
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}

/// Deterministic snapshot of the physics world (gravity, substeps, and all body histories).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
}
```

### 2. Hand-Code `capture` & `restore` — Unpacking Three Subtle ECS Details

Writing `PhysicsSnapshot::capture(world: &mut World)` and `restore(&self, world: &mut World)` requires getting **three non-obvious ECS details** right so restored worlds replay identically bit-for-bit:

```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
        let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
        let substeps = world.get_resource::<SubstepCount>().copied().unwrap_or_default().0;

        let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
        // 1. Collect every collider entity's full state + XPBD history (pos, prev_pos, rot, prev_rot...)
        // ... (read components per entity and push into entity_list)

        // 2. Detail A: Sort deterministically by raw 64-bit Entity bits!
        entity_list.sort_by_key(|(e, _)| e.to_bits());

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
        }
    }
}
```

Inside `restore(&self, world: &mut World)`, we despawn all existing physics bodies, respawn `self.bodies` in order while recording the newly allocated `spawned_entities: Vec<Entity>`, and finish with two immediate cached system calls:

```rust
        // Detail C: Refresh AABBs and visual Transforms immediately on restore!
        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
```

Why does each of those three details matter—and what forward clue does Detail B plant for Chapter 8?
1. **Why store `prev_pos`, `prev_rot`, and `pre_solve_vel` alongside `pos` and `vel`?**
   XPBD's velocity derivation and restitution bounce read previous-substep history components. Omitting them leaves stale or zeroed history on the first substep after loading, fabricating a sudden velocity spike.
2. **Details A & B: Why sort by `e.to_bits()`, and why must we NEVER serialize raw `Entity` IDs into JSON?**
   - ECS query iteration order depends on archetype table history, and sequential Gauss-Seidel pair solving produces slightly different floating-point rounding if pair order changes. Sorting by `Entity::to_bits()` locks down body save and respawn order.
   - Even more important (**Detail B — planting a key clue for Chapter 8**): every Bevy `Entity` packs `(index, generation)`. When `restore` despawns old bodies and calls `world.spawn(...)`, Bevy increments the `generation` counter on recycled slots! Right now each rigid body stands alone; when Chapter 8 adds two-body `DistanceJoint`s, storing raw `Entity` handles in JSON would point every restored joint at a dead generation. Because `bodies` is already a sorted `0..bodies.len()` array, Chapter 8 will simply serialize `usize` array indices and reconnect via `spawned_entities[idx]` across unlimited reloads!
3. **Detail C: Why call `world.run_system_cached(sync_transforms)` at the end of `restore`?**
   You almost always press `L` while **paused** (`PhysicsPaused(true)`), when `FixedUpdate` is gated off! Without running `update_aabbs` and `sync_transforms` right away on `&mut World`, `Pos` would rewind while rendered `Mesh2d` sprites stayed frozen at their post-crash positions until you unpaused. Running both cached systems snaps visuals back on the exact frame you hit `L`.

---

## Step 4: Assembling `NewtonDebugPlugin` & Catching the Frame 142 Bug Live

Wire keyboard controls `debug_keyboard_controls` (`Space` pause/resume, `S`/`ArrowRight` single-step, `K`/`F5` save to `SavedSnapshot` + `/tmp/bevy_newton_snapshot.json`, `L`/`F9` restore, `1..4` layer toggles) and HUD text `update_debug_hud` into `NewtonDebugPlugin`:

```rust
#[derive(Debug, Default)]
pub struct NewtonDebugPlugin;

impl Plugin for NewtonDebugPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DebugGizmoConfig>()
            .init_resource::<SavedSnapshot>()
            .init_resource::<SlingshotState>()
            .add_systems(Startup, setup_debug_hud)
            .add_systems(
                Update,
                (
                    debug_keyboard_controls,
                    debug_mouse_slingshot,
                    draw_physics_gizmos,
                    update_debug_hud,
                ),
            );
    }
}
```

In `examples/part6_debugging.rs`, attaching the full inspector takes a single tuple entry beside `NewtonPlugin`:

```rust
fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
}
```

Launch the interactive sandbox:

```bash
cargo run --example part6_debugging
```

A $2.5\,\text{kg}$ red wrecker ball arcs toward a five-layer crate tower with every hotkey live:

| Key / Mouse Input | Debugger Action |
| :--- | :--- |
| `Space` | Pause / Resume `FixedUpdate` solver while keeping camera & `Gizmos` live |
| `S` or `→` (Right Arrow) | Enter paused mode and advance **1 fixed physics frame (12 substeps)** |
| `K` or `F5` | Save deterministic world snapshot to memory & `/tmp/bevy_newton_snapshot.json` |
| `L` or `F9` | Restore world snapshot instantly (replay impacts as many times as you like!) |
| `1` / `2` / `3` / `4` | Toggle collider wireframes / aqua velocity arrows / contacts & normals / yellow AABBs |
| Left-Click Drag & Release | Slingshot-fling a new dynamic circle along your drag vector |
| Right-Click Drag & Release | Slingshot-fling a spinning dynamic box into the scene |

### Worked Diagnostic Walkthrough: Catching the Frame 142 Flipped Normal in 3 Steps

Now watch how our newly coded debugger turns the opening "crate vanishes on Frame 143" nightmare into a three-minute fix:

1. **Snapshot before impact (`Space` + `K`)**: Freeze roughly two frames before the falling crate touches the platform (Frame 140) and press `K` (`Saved 10 bodies to /tmp/bevy_newton_snapshot.json`).
2. **Single-step into first contact (`S`)**: Tap `S` twice to land on Frame 142 ($5\,\text{mm}$ overlap). Look at the magenta normal arrow on the coral contact dot: with upper Crate $A$ and lower Platform $B$, **A -> B** must point downward `(0, -1)`—yet the gizmo arrow points straight **upward** `(0, +1)` into the crate! You immediately spot the missing `if d.dot(normal) < 0.0 { normal = -normal; }` alignment check in `collide_box_box`.
3. **Inspect the JSON, fix the sign, and reload (`L`)**: Open `/tmp/bevy_newton_snapshot.json` to inspect every body's pose, history, and inertia:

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
      "collider": { "Box": { "size": [1.0, 0.65] } },
      "color_rgba": [0.22, 0.45, 0.78, 1.0]
    }
  ]
}
```

Fix the sign check in Rust, re-run `cargo run`, hit `Space` + `L` to load the exact JSON scene back from disk without re-staging anything by hand, and tap `S` across Frames 142–144: the magenta normal points downward and the crate settles cleanly onto the platform! You can also commit captured snapshot files into your test suite and load them via `PhysicsSnapshot::from_json(...)` as permanent automated regression tests.

```admonish tip title="Telling a Flipped Normal Apart from Fast-Bullet Tunneling"
Left-click drag across the entire window to fire a $40\,\text{m/s}$ ball at the $0.4\,\text{m}$-thick angled wedge. At 12 substeps ($0.055\,\text{m}$ travel per substep), it bounces cleanly. Lower `SubstepCount` to `1` ($0.67\,\text{m}$ per step) and tap `S`: the ball jumps from in front of the wedge to behind it **without a coral contact dot ever appearing**. Zero contact dots means discrete tunneling; a contact dot that sucks bodies inward means an inverted normal!
```

### Clue for Chapter 7: Why Do Crates Slide Forever and Balls Glide Without Spinning?

While your new debugger is running, try two quick slingshot tests in your Chapter 6 build (note: if you run the pre-built `examples/part6_debugging.rs` directly from the companion repo, it already links Chapter 7's friction solver—temporarily replace `.friction_coeff(...)` with `.friction(Friction::ZERO)` in `setup_sandbox` to see our frictionless Chapter 6 world):

1. **Right-click** just above the `-16°` tilted wedge on the left to drop a crate with near-zero initial speed: even though $16^\circ$ is a gentle incline ($\tan 16^\circ \approx 0.287$), the crate refuses to rest for a single frame, sliding straight off the edge like wet soap on greased glass.
2. **Left-click drag** low across the arena floor to send a ball skimming horizontally, and watch the **lime-green orientation spoke** we just drew inside `draw_physics_gizmos`: as the ball travels from the left wall all the way to the right wall, its green spoke stays dead horizontal—**pure ice-skating translation with zero rolling spin**!

Why? Because up through Chapter 6, `solve_positions` and `solve_velocities` only push along the magenta contact normal $\mathbf{n}$, ignoring **tangential contact slip** completely. Armed with our orientation spoke, coral contact dots, and single-stepper, we now have the exact instruments needed to code **static and dynamic Coulomb friction** in Chapter 7—locking crates onto gentle slopes and spinning rolling balls to life!

```admonish note title="Mapping to Companion Repo Files"
Every type and system we hand-coded in this chapter lives in:
- Pause & single-step controls: `src/components.rs` (`PhysicsPaused`, `PhysicsStepOnce`) & `src/solver.rs` (`physics_should_run`, `consume_step_once`)
- Gizmos, slingshot & JSON snapshots: `src/debug.rs` (`NewtonDebugPlugin`, `DebugGizmoConfig`, `PhysicsSnapshot`)
- Interactive sandbox demo: `examples/part6_debugging.rs` (`cargo run --example part6_debugging`)

Note: `src/debug.rs` in the [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) companion repo is the final 8-chapter integrated version—it extends `BodySnapshot` with Chapter 7's `"friction": { "static_coeff": 0.65, "dynamic_coeff": 0.65 }` and Chapter 8's `"compliance": 0.0` (16 body fields total), and adds Chapter 8's `"joints": []` (`Vec<JointSnapshot>`) plus `DebugGizmoConfig::show_joints`. Include those three extra fields when calling `PhysicsSnapshot::from_json(...)` against the full 8-chapter crate.
```

---

## How Production Engines Do It: Telemetry Black Boxes & Rollback Determinism

With our own debugger up and running, let's see how commercial AAA engines and multiplayer netcode teams scale these exact same ideas.

### 1. From `b2DebugDraw` to Out-of-Process Flight Recorders (PhysX PVD & JoltViewer)

In production games, **rendered graphics lie constantly**: character meshes apply animation blending and procedural foot offsets that diverge from underlying collision capsules, while trigger volumes (`Sensor`s) have no mesh at all. And when a QA tester playing *Horizon Forbidden West* (powered by [**Jolt Physics**](https://github.com/jrouwe/JoltPhysics)) or an [Unreal](https://www.unrealengine.com/) / [Unity](https://unity.com/) title (powered by [**NVIDIA PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)) hits a 1-in-50,000-frame vehicle launch two hours into a playtest, no debugger is attached to their console. Studios rely on two tiers matching what we just built:

- **Renderer-Agnostic Immediate-Mode Wireframes (`Box2D` `b2DebugDraw`, `RapierDebugRenderPlugin`, `Avian`)**:
  Physics libraries stay free of Vulkan/DirectX code by exposing abstract line-drawing primitives ([Erin Catto](https://box2d.org/publications/)'s [**Box2D**](https://box2d.org/) `b2Draw` callbacks) or—in Bevy ECS plugins like [**Rapier**](https://rapier.rs/), [**Avian**](https://github.com/Jondolf/avian), and our `NewtonDebugPlugin`—querying collider components directly into `Gizmos`.
- **Standalone Telemetry Recorders (NVIDIA [`PhysX Visual Debugger / Omniverse PVD`](https://developer.nvidia.com/omniverse/physx-visual-debugger) & [`JoltViewer`](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md))**:
  Instead of single-frame JSON files, AAA engines stream continuous binary frame recordings over TCP or to disk (PVD `.pxd2`, Jolt `.jor`)—logging every collider pose, broadphase tree node, sleeping-island color, and contact impulse in ~15 MB while stripping out gigabytes of textures and audio. When a bug happens, QA attaches the `.jor` file to the ticket; a physics engineer opens it in standalone [**`JoltViewer`**](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md), scrubs a timeline slider back to Frame `48,218`, inspects the bad 3D contact normal, and slices that frame directly into a unit test.

### 2. Same-Machine vs. Cross-Platform Determinism in Rollback Netcode

In Step 3, `FixedUpdate` + `Entity::to_bits()` sorting gave us **Same-Machine Determinism**. Multiplayer games built on **Rollback Netcode**—fighting games ([GGPO](https://www.ggpo.net/) / *Street Fighter*), physics sports games (*Rocket League*), and lockstep RTS titles with 2,000 units—demand even more. Clients transmit only tiny button-input packets and predict locally; whenever a packet from Tick 100 arrives late on Tick 104, the engine **restores its cached Tick 100 snapshot and re-simulates Ticks 100 → 104 in under a millisecond**! A single $10^{-6}\,\text{m}$ discrepancy snowballs across chaotic bounces within seconds into a match-breaking **Desync**.

When an Intel/AMD PC (`x86_64`), an Apple Silicon Mac or Switch (`aarch64` ARM), and a browser tab (`wasm32`) play together, identical Rust source code can still diverge by `1 ULP` (Unit in the Last Place) in standard `f32` math for three hardware reasons:
1. **Non-associative float addition**: `(a + b) + c != a + (b + c)` because each addition rounds the 24-bit mantissa; compiler instruction reordering alters rounding bits;
2. **Hardware FMA (`Fused Multiply-Add`) differences**: ARM and AVX2 builds fuse `a * b + c` into a single `fma` instruction that rounds **once**, whereas non-FMA builds multiply (rounding once) and add (rounding twice);
3. **OS math libraries**: `sin`, `cos`, and `atan2` call platform C libraries (MSVC, `glibc`, `libSystem`) whose polynomial approximations differ slightly on edge inputs.

Here is how real-world engines solve determinism across platforms:

| Engine / Approach | Determinism Tier | Key Engineering Techniques | Best Fit |
| :--- | :--- | :--- | :--- |
| [**`bevy_newton`**](https://github.com/VitalyAnkh/bevy_newton) | Same-machine deterministic | Fixed `FixedUpdate` + `Entity::to_bits()` sort + full XPBD-history JSON `PhysicsSnapshot` | Local bug replay, headless regression tests, single-platform rollback prototypes |
| [**`Rapier`**](https://rapier.rs/) (`enhanced-determinism` feature) | Strict cross-platform (single-threaded) | Pure-Rust software IEEE-754 transcendentals (`libm`), zero hardware FMA contraction, deterministic island & contact sorting | Rust / Bevy / WebAssembly cross-platform multiplayer & rollback netcode |
| [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics) (`CROSS_PLATFORM_DETERMINISTIC`) | Strict cross-platform (even multi-core!) | Compiler `-ffp-contract=off` (no FMA), custom bit-exact `Sin`/`ATan2` polynomials, deterministic `BodyID` sorting after parallel batches | Large-scale 3D cross-play action & sports games across PC and consoles |
| **Fixed-Point Physics (classic fighting/RTS)** | Naturally bit-exact everywhere | Replaces `f32` with `i32`/`i64` fixed-point integers (`65,536 units = 1 meter`); integer ops never vary across CPUs | Frame-strict 2D/2.5D fighting games & lockstep RTS engines |

---

## Hands-On Experiments

1. **Slow-Motion Wrecking-Ball Forensics**:
   Run `part6_debugging`, hit `Space` and `K` right before the red wrecker ball hits the five-box tower, and press `4` to show broadphase yellow AABBs. Tap `S` frame by frame through impact to count simultaneous coral contact points; press `L` to rewind, right-click fling an extra counterweight box onto the roof while paused, and compare the collapse!
2. **JSON Snapshot Surgery**:
   Press `K` to write `/tmp/bevy_newton_snapshot.json`, edit `"mass"` on the wrecker ball from `2.5` to `250.0` (or set `"gravity"` to `[0.0, 2.0]`), restart `cargo run --example part6_debugging` so `L` loads your edited file from disk, and watch a 250 kg boulder smash through the stack!
3. **Code a 5-Second Rollback Ring Buffer**:
   Add a `SnapshotHistory(VecDeque<PhysicsSnapshot>)` resource pushing `PhysicsSnapshot::capture(world)` at the end of every `FixedUpdate` (capped at 300 frames = 5 seconds), and bind `KeyCode::ArrowLeft` while paused to pop and `restore`—giving your engine true frame-by-frame time rewind!
