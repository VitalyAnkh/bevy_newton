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

### Chapter Build Roadmap & Directory Layout

We will hand-code our zero-UI-dependency interactive debugger inside `my_xpbd` in four progressive steps:
1. **Step 1 — Freezing Time & Frame-by-Frame Stepping**: Add `PhysicsPaused`, `PhysicsStepOnce`, `physics_should_run`, and `consume_step_once` across `src/components.rs`, `src/solver.rs`, and `src/lib.rs` to pause with `Space` and advance one exact physics tick with `S`.
2. **Step 2 — X-Ray `Gizmos` & Mouse Slingshot**: Upgrade `SolvedContact` in `src/solver.rs` to export contact points and overlap depth, then create `src/debug.rs` step by step with `DebugGizmoConfig`, `draw_physics_gizmos` (collider wireframes, circle rotation spokes, velocity arrows, yellow AABBs, and magenta contact normals), and `debug_mouse_slingshot`.
3. **Step 3 — Deterministic JSON World Snapshots**: Add `serde` and `serde_json` to `Cargo.toml`, then hand-code `PhysicsSnapshot::capture` and `restore`—solving deterministic `Entity` ordering and `(index, generation)` respawn pitfalls.
4. **Step 4 — Assembling `NewtonDebugPlugin` & Hunting Frame 142 Live**: Wire our exclusive-world hotkey controller `debug_keyboard_controls` and live HUD into `examples/part6_debugging.rs`, catch our flipped-normal bug in three minutes flat, and spot the "greased-ice skidding" clue with our new slingshot and orientation spoke.

By the end of this chapter, your `my_xpbd/` workspace tree will look like this:

```text
my_xpbd/
├── Cargo.toml                  # [MODIFIED] Add serde & serde_json dependencies
├── src/
│   ├── lib.rs                  # [MODIFIED] Register reflected types, pause gate & debug module
│   ├── components.rs           # [MODIFIED] Add PhysicsPaused/StepOnce + Reflect/Serialize derives
│   ├── rotation.rs             # [MODIFIED] Add Reflect/Serialize derives to Rot & PrevRot
│   ├── collision.rs            # [MODIFIED] Add Serialize/Deserialize to ContactPoint/Manifold
│   ├── integrator.rs           # (unchanged from Chapter 5)
│   ├── solver.rs               # [MODIFIED] Add pause gates & export point/penetration on SolvedContact
│   ├── builders.rs             # (unchanged from Chapter 5)
│   └── debug.rs                # [NEW] Gizmos overlays, mouse slingshot, JSON snapshots & HUD
└── examples/
    ├── ball.rs .. part5_spinning.rs
    └── part6_debugging.rs      # [NEW] Interactive physics debug inspector & wrecker-ball sandbox
```

![Physics debug inspector showing collider wireframes, velocity vectors, contact normals, and frame controls](images/ch06-debug-inspector.png)

---

## Step 1: Hand-Coding Pause & Frame-by-Frame Single-Stepping (`PhysicsPaused` & `PhysicsStepOnce`)

In [Part 6](https://johanhelsing.studio/posts/physics-06-debugging) of [Johan Helsing](https://johanhelsing.studio/)'s 2022 tutorial (written on Bevy 0.6), he pulled in two external Git crates—[`bevy_editor_pls`](https://github.com/jakobhellermann/bevy_editor_pls) and [`bevy_snap`](https://github.com/johanhelsing/bevy_snap)—and wrote a custom `ShouldRun::YesAndCheckAgain` loop accumulator. Heavy third-party UI editor crates frequently break for months across major Bevy upgrades; in modern [**Bevy 0.20**](https://bevyengine.org/), built-in `FixedUpdate` `.run_if(...)` gates, immediate-mode `Gizmos`, and [`serde_json`](https://docs.rs/serde_json) let us write a cleaner, zero-external-UI debugger in two hundred lines of pure Bevy Rust.

There is one golden rule when pausing a physics engine: **freeze the `FixedUpdate` physics solver, never the `Update` render and input loop.**

![Debug frame loop, pause/step state machine, and snapshot dataflow](images/svg/debug-gizmo-frame-loop.svg)

### 1. Add the Pause & Single-Step Resources

Open `src/components.rs` and append two tiny control resources at the bottom of the file:

**📄 File: `my_xpbd/src/components.rs` (append `PhysicsPaused` and `PhysicsStepOnce` at the end of the file)**
<!-- @step file="src/components.rs" action="append" -->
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

Open `src/solver.rs`, first adding `PhysicsPaused` and `PhysicsStepOnce` to the `use crate::{ ... };` import list at the top of the file:

**📄 File: `my_xpbd/src/solver.rs` (update `use crate::{ ... };` at the top to import `PhysicsPaused` and `PhysicsStepOnce`)**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Gravity, Mass, MomentOfInertia,
        PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, Restitution,
        StaticBody, SubstepCount, SubstepDt, Vel,
    },
    rotation::Rot,
};
```

Next, insert two compact scheduling functions right below `pub struct Contacts` in `src/solver.rs`:

**📄 File: `my_xpbd/src/solver.rs` (insert immediately below `pub struct Contacts`)**
<!-- @step file="src/solver.rs" action="insert_after_item" item="struct Contacts" -->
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

Now open `src/lib.rs` and update `impl Plugin for NewtonPlugin` to initialize both resources, attach `.run_if(physics_should_run)` to the chained `FixedUpdate` pipeline, and schedule `consume_step_once` right after `sync_transforms` (unchanged Chapter 5 substep-schedule setup is collapsed—click `👁️` at top right of the code block to expand the full `build` method, and run `cargo check` to confirm Step 1 compiles):

**📄 File: `my_xpbd/src/lib.rs` (replace `impl Plugin for NewtonPlugin` with pause gate & single-step consumer)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<PhysicsPaused>()
            .register_type::<PhysicsStepOnce>();

        app.init_resource::<Gravity>()
            .init_resource::<SubstepCount>()
            .init_resource::<SubstepDt>()
            .init_resource::<PhysicsPaused>()
            .init_resource::<PhysicsStepOnce>()
            .init_resource::<CollisionPairs>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));

        // ... (Chapter 5 PhysicsSubstepSchedule 4-set setup unchanged; click 👁️ to expand) ...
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
    }
}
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

Our engine freezes on `Space` and steps forward on `S` now, yet opaque colored `Mesh2d` quads still leave us debugging blind: we cannot see body velocities, circle spin, or which way a contact normal is pointing. Let's render every hidden solver vector directly onto the screen.

### 1. Upgrade `SolvedContact` to Export Contact Points & Penetration Depth

In Chapter 5, `solve_positions` only recorded the entity pair, lever arms `r_a` / `r_b`, and `normal` so `solve_velocities` could apply rotational restitution. To draw exact contact locations on screen, open `src/solver.rs` and expand `SolvedContact` with world-space `point` and `penetration`:

**📄 File: `my_xpbd/src/solver.rs` (replace `pub struct SolvedContact`)**
<!-- @step file="src/solver.rs" action="replace_item" item="struct SolvedContact" -->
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
```

Next, update `solve_positions` in `src/solver.rs`: the entire Chapter 5 narrowphase and Catto normal projection stays untouched (collapsed below), and we simply compute the anchor midpoint `world_pt = 0.5 * ((pos_a + r_a_final) + (pos_b + r_b_final))` in the bottom loop to populate `point` and `penetration: init_depth`:

**📄 File: `my_xpbd/src/solver.rs` (update the contact-export loop at the bottom of `pub fn solve_positions`)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" check="compile" -->
```rust
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();
    // ... (Chapter 5 narrowphase & Catto 2-point normal solver unchanged; click 👁️ to expand) ...
#
#     for &(entity_a, entity_b) in &pairs.0 {
#         if entity_a == entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
#             continue;
#         };
#         let Some(shape_a) = Collider::resolve(a.5, a.6, a.7) else {
#             continue;
#         };
#         let Some(shape_b) = Collider::resolve(b.5, b.6, b.7) else {
#             continue;
#         };
#
#         let mut pos_a = a.0.0;
#         let mut pos_b = b.0.0;
#         let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
#         let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());
#         if inv_mass_a + inv_mass_b <= 0.0 {
#             continue;
#         }
#
#         let Some(manifold) = collide_shapes(pos_a, rot_a, shape_a, pos_b, rot_b, shape_b) else {
#             continue;
#         };
#
#         let normal = manifold.normal;
#         let pt_count = manifold.points.len();
#
#         let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
#         for cp in &manifold.points {
#             let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
#             let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
#             local_anchors.push((
#                 rot_a.inv().rotate_vec(surface_ra),
#                 rot_b.inv().rotate_vec(surface_rb),
#                 cp.penetration,
#             ));
#         }
#
#         let mut point_lambdas = vec![0.0f32; pt_count];
#         let mut total_lambda = 0.0f32;
#         let micro_passes = if pt_count > 1 { 4 } else { 1 };
#
#         for _ in 0..micro_passes {
#             if pt_count == 2 {
#                 let (lra0, lrb0, _) = local_anchors[0];
#                 let (lra1, lrb1, _) = local_anchors[1];
#                 let (ra0, rb0) = (rot_a.rotate_vec(lra0), rot_b.rotate_vec(lrb0));
#                 let (ra1, rb1) = (rot_a.rotate_vec(lra1), rot_b.rotate_vec(lrb1));
#
#                 let d0 = ((pos_a + ra0) - (pos_b + rb0)).dot(normal);
#                 let d1 = ((pos_a + ra1) - (pos_b + rb1)).dot(normal);
#
#                 let (rn_a0, rn_b0) = (cross_2d(ra0, normal), cross_2d(rb0, normal));
#                 let (rn_a1, rn_b1) = (cross_2d(ra1, normal), cross_2d(rb1, normal));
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
#                 let (mut dl0, mut dl1, mut solved_block) = (0.0f32, 0.0f32, false);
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
#                     let (imp0, imp1) = (dl0 * normal, dl1 * normal);
#                     let imp_total = imp0 + imp1;
#                     pos_a -= inv_mass_a * imp_total;
#                     pos_b += inv_mass_b * imp_total;
#                     if inv_inertia_a > 0.0 {
#                         let dtheta_a =
#                             -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                         rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
#                     }
#                     if inv_inertia_b > 0.0 {
#                         let dtheta_b =
#                             inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#                         rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
#                     }
#                     point_lambdas[0] += dl0;
#                     point_lambdas[1] += dl1;
#                     total_lambda += dl_sum;
#                 }
#             } else if pt_count == 1 {
#                 let (local_ra, local_rb, _) = local_anchors[0];
#                 let (curr_ra, curr_rb) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
#                 let depth = ((pos_a + curr_ra) - (pos_b + curr_rb)).dot(normal);
#                 if depth > 0.0 {
#                     let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
#                     let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
#                     let denom = w_a + w_b;
#                     if denom > 1e-12 {
#                         let dl = depth / denom;
#                         let impulse = dl * normal;
#                         pos_a -= inv_mass_a * impulse;
#                         pos_b += inv_mass_b * impulse;
#                         if inv_inertia_a > 0.0 {
#                             rot_a = rot_a
#                                 .mul(Rot::from_angle(-inv_inertia_a * cross_2d(curr_ra, impulse)))
#                                 .normalize();
#                         }
#                         if inv_inertia_b > 0.0 {
#                             rot_b = rot_b
#                                 .mul(Rot::from_angle(inv_inertia_b * cross_2d(curr_rb, impulse)))
#                                 .normalize();
#                         }
#                         point_lambdas[0] += dl;
#                         total_lambda += dl;
#                     }
#                 }
#             }
#         }
#
#         if total_lambda <= 0.0 {
#             continue;
#         }
#
        for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
            if point_lambdas[idx] <= 0.0 {
                continue;
            }
            let (r_a_final, r_b_final) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
            let world_pt = 0.5 * ((pos_a + r_a_final) + (pos_b + r_b_final));
            contacts.0.push(SolvedContact {
                entity_a,
                entity_b,
                point: world_pt,
                r_a: r_a_final,
                r_b: r_b_final,
                normal,
                penetration: init_depth,
            });
        }

        a.0.0 = pos_a;
        b.0.0 = pos_b;
        if let Some(ref mut ra_c) = a.1 {
            **ra_c = rot_a;
        }
        if let Some(ref mut rb_c) = b.1 {
            **rb_c = rot_b;
        }
    }
}
```

Because `Contacts` is only cleared inside `solve_positions`, pausing `FixedUpdate` automatically preserves the last stepped tick's contact manifold so `Update` can keep rendering it while frozen!

### 2. Create `src/debug.rs` & Hand-Code `DebugGizmoConfig` + `draw_physics_gizmos`

Create a new file `src/debug.rs` in two clean pieces. First write `DebugGizmoConfig` (toggles and vector display scales for collider outlines, velocity arrows, contacts, center-of-mass axes, and broadphase AABBs) alongside our HUD marker and mouse-slingshot drag state:

**📄 File: `my_xpbd/src/debug.rs` (create new file with `DebugGizmoConfig` and state markers)**
<!-- @step file="src/debug.rs" action="write" -->
```rust
// ... (Bevy color palettes, Isometry2d & crate imports collapsed; click 👁️ to expand) ...
# use std::path::{Path, PathBuf};
#
# use bevy::{
#     color::palettes::css::{AQUA, CORAL, GOLD, LIME, MAGENTA, ORANGE_RED, SLATE_GRAY, WHITE},
#     math::{Isometry2d, Rot2},
#     prelude::*,
# };
#
# use crate::{
#     builders::{DynamicBoxBuilder, DynamicCircleBuilder},
#     collision::update_aabbs,
#     components::{
#         Aabb, AngVel, BoxCollider, CircleCollider, Collider, DynamicBody, Gravity, Mass,
#         MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
#         Restitution, StaticBody, SubstepCount, Vel,
#     },
#     integrator::sync_transforms,
#     rotation::{PrevRot, Rot},
#     solver::Contacts,
# };
#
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

impl Default for DebugGizmoConfig {
    fn default() -> Self {
        Self {
            show_colliders: true,
            show_velocities: true,
            show_contacts: true,
            show_com_axes: true,
            show_aabbs: false,
            velocity_scale: 0.18,
            normal_scale: 0.45,
            enable_controls: true,
            enable_mouse_spawn: true,
            enable_hud: true,
            snapshot_path: PathBuf::from("/tmp/bevy_newton_snapshot.json"),
        }
    }
}

#[derive(Component)]
struct DebugHudText;

#[derive(Resource, Default)]
struct SlingshotState {
    left_drag_start: Option<Vec2>,
    right_drag_start: Option<Vec2>,
    cursor_world: Option<Vec2>,
}
```

Next, append `draw_physics_gizmos` at the bottom of `src/debug.rs` to draw each physical vector layer with Bevy's immediate-mode `Gizmos`:

**📄 File: `my_xpbd/src/debug.rs` (append `fn draw_physics_gizmos` at the end of the file)**
<!-- @step file="src/debug.rs" action="append" -->
```rust
# #[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    // ... (Query tuple over body Pos / Rot / Vel / Aabb / Collider; click 👁️ to expand) ...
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
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }

    // ... (Mouse slingshot drag-aim preview arrows; click 👁️ to expand) ...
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

### Unpacking the Geometry Lines Inside `draw_physics_gizmos`

- **`let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));`**: Bevy 0.20's 2D `Gizmos` primitives accept an `Isometry2d` (combining 2D translation `Vec2` + rotation `Rot2`). Passing `iso` into `gizmos.rect_2d(iso, size, ...)` draws an exact oriented box wireframe without manually rotating all four corners!
- **`let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);`**: A plain circle outline looks identical at $0^\circ$ and $180^\circ$. Rotating the local $+X$ radius vector `(radius, 0)` by `r` and drawing a radial **orientation spoke** makes ball spin versus flat skidding jump out immediately in Chapter 7.
- **`gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);`**: Draws a `0.45 m` magenta normal arrow rooted at each coral contact dot `c.point`. An inverted **A -> B** normal is visible in half a second.

![Gizmo vector overlay anatomy and flipped-normal 12-substep blow-up](images/svg/ch06-flipped-normal-gizmo-anatomy.svg)

### 3. Hand-Coding the Mouse Slingshot Spawner (`debug_mouse_slingshot`)

Passive wireframes show what is happening; firing test bodies into tight corners on demand lets us provoke edge cases at will. Insert `debug_mouse_slingshot` right above `draw_physics_gizmos` in `src/debug.rs` (left-click drag launches a circle; right-click drag launches a spinning box):

**📄 File: `my_xpbd/src/debug.rs` (insert immediately above `fn draw_physics_gizmos`)**
<!-- @step file="src/debug.rs" action="insert_before_item" item="fn draw_physics_gizmos" -->
```rust
# #[allow(clippy::too_many_arguments)]
fn debug_mouse_slingshot(
    // ... (Window, Camera & Mesh/Material resource unwraps collapsed; click 👁️ to expand) ...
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
    let world_pos = window
        .cursor_position()
        .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
    slingshot.cursor_world = world_pos;

    let Some(pos) = world_pos else {
        return;
    };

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

    if mouse.just_pressed(MouseButton::Right) {
        slingshot.right_drag_start = Some(pos);
    }
    if mouse.just_released(MouseButton::Right)
        && let Some(start) = slingshot.right_drag_start.take()
    {
        let launch_vel = (start - pos) * 3.5;
        let size = Vec2::new(0.75, 0.55);
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(materials.add(Color::srgb(0.98, 0.62, 0.24))),
            Transform::from_translation(start.extend(0.0)),
            DynamicBoxBuilder::new(size)
                .pos(start)
                .rot(Rot::from_degrees(18.0))
                .vel(launch_vel)
                .ang_vel(1.5)
                .restitution(0.35)
                .build(),
        ));
    }
}
```

Check out two handy details in that code:
1. **`camera.viewport_to_world_2d(cam_transform, cursor)`**: Raw cursor pixels (measured from the top-left window corner, like `(640, 360)`) cannot be fed into physics meters directly. Bevy 0.20's `viewport_to_world_2d` inverts the camera's `OrthographicProjection { scale: 0.02, .. }` and camera transform in one call, returning exact world meters `pos`.
2. **`let launch_vel = (start - pos) * 3.5;`**: Subtracting release position `pos` from click anchor `start` creates an intuitive slingshot—pulling down-left launches the ball up-right! Because this system lives in `Update`, you can even pause with `Space`, queue up three projectiles aimed at a stack, and tap `S` to watch the multi-way impact frame by frame!

---

## Step 3: Hand-Coding Deterministic JSON Snapshots (`PhysicsSnapshot`)

We can freeze time, see hidden normals, and fling projectiles—yet single-stepping only moves **forward**. What if your finger taps `S` one tick past Frame 142? Re-launching the binary and trying to reproduce the exact crash by hand wastes minutes every iteration. Let's bring in [`serde`](https://serde.rs/) and [`serde_json`](https://docs.rs/serde_json) and build `PhysicsSnapshot` inside `src/debug.rs` so `K` saves the entire physics world to readable JSON and `L` rewinds time instantaneously.

### 1. Add `serde` & Upgrade Existing Components with Serialization Derives

First open `Cargo.toml` and add `serde` and `serde_json` under `[dependencies]`:

**📄 File: `my_xpbd/Cargo.toml` (complete file adding `serde` and `serde_json`)**
<!-- @step file="Cargo.toml" action="write" -->
```toml
[package]
name = "my_xpbd"
version = "0.1.0"
edition = "2024"

[dependencies]
bevy = "0.20"
serde = { version = "1.0", features = ["derive"] }
serde_json = "1.0"

[profile.dev.package."*"]
opt-level = 3

[workspace]
```

So our physics state serializes cleanly to JSON (and registers with Bevy's reflection registry), add `Reflect`, `Serialize`, and `Deserialize` derives onto our Chapters 1–5 geometry and physics types:

````admonish note title="Adding Reflect & Serialize/Deserialize Derives to src/rotation.rs, src/collision.rs, and src/components.rs"
First open `src/rotation.rs` and add `Reflect, Serialize, Deserialize` to `Rot` and `PrevRot`:

**📄 File: `my_xpbd/src/rotation.rs` (replace `pub struct Rot` and import `serde`)**
<!-- @step file="src/rotation.rs" action="replace_item" item="struct Rot" -->
```rust
use serde::{Deserialize, Serialize};

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}
```

**📄 File: `my_xpbd/src/rotation.rs` (replace `pub struct PrevRot` at the end of the file)**
<!-- @step file="src/rotation.rs" action="replace_item" item="struct PrevRot" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevRot(pub Rot);
```

Next open `src/collision.rs`, import `serde`, and derive `Serialize, Deserialize` on `ContactPoint` and `ContactManifold`:

**📄 File: `my_xpbd/src/collision.rs` (add `serde` import below `use bevy::prelude::*;`)**
<!-- @step file="src/collision.rs" action="replace_item" item="use bevy" -->
```rust
use bevy::prelude::*;
use serde::{Deserialize, Serialize};
```

**📄 File: `my_xpbd/src/collision.rs` (replace `pub struct ContactPoint`)**
<!-- @step file="src/collision.rs" action="replace_item" item="struct ContactPoint" -->
```rust
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ContactPoint {
    pub point: Vec2,
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub penetration: f32,
}
```

**📄 File: `my_xpbd/src/collision.rs` (replace `pub struct ContactManifold`)**
<!-- @step file="src/collision.rs" action="replace_item" item="struct ContactManifold" -->
```rust
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}
```

Finally, open `src/components.rs` and add `Reflect, Serialize, Deserialize` across our components and resources (repetitive middle structs and unchanged `impl` methods are collapsed—click `👁️` to expand the full file):

**📄 File: `my_xpbd/src/components.rs` (upgrade components and resources with `Reflect` and `Serialize`/`Deserialize`)**
<!-- @step file="src/components.rs" action="write" -->
```rust
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{
    DEFAULT_SUBSTEPS, DELTA_TIME,
    rotation::{PrevRot, Rot},
};

pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Pos(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevPos(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Vel(pub Vec2);

// ... (Remaining components & resources get identical Reflect, Serialize, Deserialize derives; click 👁️ to expand) ...
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct PreSolveVel(pub Vec2);
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct AngVel(pub f32);
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct PreSolveAngVel(pub f32);
#
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct MomentOfInertia(pub f32);
#
# impl MomentOfInertia {
#     pub const LOCKED: Self = Self(0.0);
#
#     #[inline]
#     pub fn for_circle(mass: f32, radius: f32) -> Self {
#         if mass > 0.0 && mass.is_finite() && radius > 0.0 {
#             Self(0.5 * mass * radius * radius)
#         } else {
#             Self::LOCKED
#         }
#     }
#
#     #[inline]
#     pub fn for_box(mass: f32, size: Vec2) -> Self {
#         if mass > 0.0 && mass.is_finite() && size.x > 0.0 && size.y > 0.0 {
#             Self((1.0 / 12.0) * mass * size.length_squared())
#         } else {
#             Self::LOCKED
#         }
#     }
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
# impl Default for MomentOfInertia {
#     fn default() -> Self {
#         Self(1.0)
#     }
# }
#
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub enum Collider {
#     Circle { radius: f32 },
#     Box { size: Vec2 },
# }
#
# impl Collider {
#     #[inline]
#     pub const fn circle(radius: f32) -> Self {
#         Self::Circle { radius }
#     }
#
#     #[inline]
#     pub const fn rectangle(width: f32, height: f32) -> Self {
#         Self::Box {
#             size: Vec2::new(width, height),
#         }
#     }
#
#     #[inline]
#     pub fn resolve(
#         col: Option<&Collider>,
#         circle: Option<&CircleCollider>,
#         rbox: Option<&BoxCollider>,
#     ) -> Option<Collider> {
#         if let Some(c) = col {
#             Some(*c)
#         } else if let Some(c) = circle {
#             Some(Collider::Circle { radius: c.radius })
#         } else {
#             rbox.map(|b| Collider::Box { size: b.size })
#         }
#     }
# }
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct Aabb {
#     pub min: Vec2,
#     pub max: Vec2,
# }
#
# impl Aabb {
#     #[inline]
#     pub fn intersects(&self, other: &Self) -> bool {
#         self.max.x >= other.min.x
#             && self.max.y >= other.min.y
#             && self.min.x <= other.max.x
#             && self.min.y <= other.max.y
#     }
# }
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
# #[reflect(Component)]
# #[require(
#     Transform,
#     Visibility,
#     Pos,
#     PrevPos,
#     Rot,
#     PrevRot,
#     Vel,
#     PreSolveVel,
#     AngVel,
#     PreSolveAngVel,
#     Mass,
#     MomentOfInertia,
#     Restitution,
#     Aabb
# )]
# pub struct DynamicBody;
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
# #[reflect(Component)]
# #[require(Transform, Visibility, Pos, Rot, Restitution, Aabb)]
# pub struct StaticBody;
#
# #[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Resource)]
# pub struct Gravity(pub Vec2);
#
# impl Default for Gravity {
#     fn default() -> Self {
#         Self(Vec2::new(0.0, -9.81))
#     }
# }
#
# #[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
# #[reflect(Resource)]
# pub struct SubstepCount(pub u32);
#
# impl Default for SubstepCount {
#     fn default() -> Self {
#         Self(DEFAULT_SUBSTEPS)
#     }
# }
#
# impl SubstepCount {
#     #[inline]
#     pub fn count(self) -> u32 {
#         self.0.max(1)
#     }
#
#     #[inline]
#     pub fn sub_dt(self, dt: f32) -> f32 {
#         dt / (self.count() as f32)
#     }
# }
#
# #[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Resource)]
# pub struct SubstepDt(pub f32);
#
# impl Default for SubstepDt {
#     fn default() -> Self {
#         Self(DEFAULT_SUB_DT)
#     }
# }
#
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsPaused(pub bool);

# impl PhysicsPaused {
#     #[inline]
#     pub fn is_paused(self) -> bool {
#         self.0
#     }
#
#     #[inline]
#     pub fn pause(&mut self) {
#         self.0 = true;
#     }
#
#     #[inline]
#     pub fn resume(&mut self) {
#         self.0 = false;
#     }
#
#     #[inline]
#     pub fn toggle(&mut self) {
#         self.0 = !self.0;
#     }
# }
#
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

# impl PhysicsStepOnce {
#     #[inline]
#     pub fn request(&mut self) {
#         self.0 = true;
#     }
# }
```
````

Now return to `src/debug.rs`, add `use serde::{Deserialize, Serialize};` at the top, and define our 14-field `BodySnapshot` and `PhysicsSnapshot` right below `impl Default for DebugGizmoConfig`:

**📄 File: `my_xpbd/src/debug.rs` (add `serde` import below `use bevy::{ ... }`)**
<!-- @step file="src/debug.rs" action="insert_before" anchor="use crate::{" -->
```rust
use serde::{Deserialize, Serialize};
```

**📄 File: `my_xpbd/src/debug.rs` (insert immediately below `impl Default for DebugGizmoConfig`)**
<!-- @step file="src/debug.rs" action="insert_after_item" item="impl Default for DebugGizmoConfig" -->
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
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
}
```

### 2. Hand-Code `capture` & `restore` — Unpacking Three Subtle ECS Details

Right below `pub struct PhysicsSnapshot`, insert `impl PhysicsSnapshot` (`capture`, `restore`, and JSON helpers) alongside the in-memory `SavedSnapshot` resource (repetitive field getters and mesh-respawn lines are collapsed so deterministic `to_bits()` sorting and cached transform sync stand out—click `👁️` to inspect every line):

**📄 File: `my_xpbd/src/debug.rs` (insert immediately below `pub struct PhysicsSnapshot`)**
<!-- @step file="src/debug.rs" action="insert_after_item" item="struct PhysicsSnapshot" -->
```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
#         let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
#         let substeps = world
#             .get_resource::<SubstepCount>()
#             .copied()
#             .unwrap_or_default()
#             .0;
#
        let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
        let raw_entities: Vec<Entity> = {
            let mut q = world.query_filtered::<Entity, With<Pos>>();
            q.iter(world).collect()
        };

        for entity in raw_entities {
#             let col = world.get::<Collider>(entity);
#             let circle = world.get::<CircleCollider>(entity);
#             let rbox = world.get::<BoxCollider>(entity);
#             let Some(collider) = Collider::resolve(col, circle, rbox) else {
#                 continue;
#             };
#
            let pos = world.get::<Pos>(entity).copied().unwrap_or_default().0;
            let prev_pos = world.get::<PrevPos>(entity).map_or(pos, |p| p.0);
            let rot = world.get::<Rot>(entity).copied().unwrap_or(Rot::ZERO);
            let prev_rot = world.get::<PrevRot>(entity).map_or(rot, |r| r.0);
            // ... (Read prev_rot / vel / pre_solve_vel / mass / inertia / color_rgba; click 👁️ to expand) ...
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
            entity_list.push((
                entity,
                BodySnapshot {
                    is_static,
                    pos,
                    prev_pos,
                    rot,
#                     prev_rot,
#                     vel,
#                     pre_solve_vel,
#                     ang_vel,
#                     pre_solve_ang_vel,
#                     mass,
#                     inertia,
#                     restitution,
#                     collider,
#                     color_rgba,
#                 },
            ));
        }

        entity_list.sort_by_key(|(e, _)| e.to_bits());

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
        }
    }

    pub fn restore(&self, world: &mut World) {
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
        for entity in to_despawn {
            let _ = world.despawn(entity);
        }
#
#         let has_render_assets = world.contains_resource::<Assets<Mesh>>()
#             && world.contains_resource::<Assets<ColorMaterial>>();
#
        for b in &self.bodies {
            let mut entity_mut = if b.is_static {
                world.spawn((
                // ... (Respawn static/dynamic body components, collider & Mesh2d color; click 👁️ to expand) ...
#                     StaticBody,
#                     Pos(b.pos),
#                     b.rot,
#                     Restitution(b.restitution),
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
        }

        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
    }
#
#     pub fn to_json(&self) -> Result<String, serde_json::Error> {
#         serde_json::to_string_pretty(self)
#     }
#
#     pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
#         serde_json::from_str(json)
#     }
    // ... (save_to_file / load_from_file std::fs wrappers; click 👁️ to expand) ...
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

#[derive(Resource, Debug, Default, Clone)]
pub struct SavedSnapshot {
    pub snapshot: Option<PhysicsSnapshot>,
    pub last_status: String,
}
```

Why does each of those three ECS details inside `capture` and `restore` matter—and what forward clue does Detail B plant for Chapter 8?
1. **Why store `prev_pos`, `prev_rot`, and `pre_solve_vel` alongside `pos` and `vel`?**
   XPBD's velocity derivation and restitution bounce read previous-substep history components. Omitting them leaves stale or zeroed history on the first substep after loading, fabricating a sudden velocity spike.
2. **Details A & B: Why sort by `e.to_bits()`, and why must we NEVER serialize raw `Entity` IDs into JSON?**
   - ECS query iteration order depends on archetype table history, and sequential Gauss-Seidel pair solving produces slightly different floating-point rounding if pair order changes. Sorting by `Entity::to_bits()` locks down body save and respawn order.
   - Even more important (**Detail B — planting a key clue for Chapter 8**): every Bevy `Entity` packs `(index, generation)`. When `restore` despawns old bodies and calls `world.spawn(...)`, Bevy increments the `generation` counter on recycled slots! Right now each rigid body stands alone; when Chapter 8 adds two-body `DistanceJoint`s, storing raw `Entity` handles in JSON would point every restored joint at a dead generation. Because `bodies` is already a sorted `0..bodies.len()` array, Chapter 8 will simply serialize `usize` array indices and reconnect via `spawned_entities[idx]` across unlimited reloads!
3. **Detail C: Why call `world.run_system_cached(sync_transforms)` at the end of `restore`?**
   You almost always press `L` while **paused** (`PhysicsPaused(true)`), when `FixedUpdate` is gated off! Without running `update_aabbs` and `sync_transforms` right away on `&mut World`, `Pos` would rewind while rendered `Mesh2d` sprites stayed frozen at their post-crash positions until you unpaused. Running both cached systems snaps visuals back on the exact frame you hit `L`.

---

## Step 4: Assembling `NewtonDebugPlugin` & Catching the Frame 142 Bug Live

All three mechanisms—pause/single-step gates, `Gizmos` vector overlays, and deterministic snapshots—are coded. Now we bind them to keyboard hotkeys and a live top-left HUD inside `NewtonDebugPlugin`.

First insert `NewtonDebugPlugin` and `setup_debug_hud` right below `struct SlingshotState` in `src/debug.rs`—scheduling all four interactive systems in `Update` so they stay responsive even while `FixedUpdate` is paused:

**📄 File: `my_xpbd/src/debug.rs` (insert `NewtonDebugPlugin` and `setup_debug_hud` below `struct SlingshotState`)**
<!-- @step file="src/debug.rs" action="insert_after_item" item="struct SlingshotState" -->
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

fn setup_debug_hud(mut commands: Commands, config: Res<DebugGizmoConfig>) {
    if !config.enable_hud {
        return;
    }
    commands.spawn((
        DebugHudText,
        Text::new("my_xpbd debugger"),
        TextFont {
            font_size: FontSize::Px(14.0),
            ..default()
        },
        TextColor(Color::srgb(0.92, 0.95, 0.99)),
        Node {
            position_type: PositionType::Absolute,
            top: px(12),
            left: px(12),
            ..default()
        },
    ));
}
```

Right below `setup_debug_hud`, insert `debug_keyboard_controls`. Notice why its parameter is an **exclusive `world: &mut World` reference**: exclusive World access lets `K` (`capture`) and `L` (`restore`) query, despawn, respawn, and run cached transform sync synchronously on the exact frame you press the key—without waiting for deferred `Commands`!

**📄 File: `my_xpbd/src/debug.rs` (insert `fn debug_keyboard_controls` immediately below `fn setup_debug_hud`)**
<!-- @step file="src/debug.rs" action="insert_after_item" item="fn setup_debug_hud" -->
```rust
fn debug_keyboard_controls(world: &mut World) {
    // ... (Read DebugGizmoConfig::enable_controls & snapshot_path; click 👁️ to expand) ...
#     let (enabled, snapshot_path) = {
#         let Some(cfg) = world.get_resource::<DebugGizmoConfig>() else {
#             return;
#         };
#         (cfg.enable_controls, cfg.snapshot_path.clone())
#     };
#     if !enabled {
#         return;
#     }

    let (toggle_pause, step_once, save_pressed, load_pressed, t1, t2, t3, t4) = {
        let Some(keys) = world.get_resource::<ButtonInput<KeyCode>>() else {
            return;
        };
        (
            keys.just_pressed(KeyCode::Space),
            keys.just_pressed(KeyCode::KeyS) || keys.just_pressed(KeyCode::ArrowRight),
            keys.just_pressed(KeyCode::KeyK) || keys.just_pressed(KeyCode::F5),
            keys.just_pressed(KeyCode::KeyL) || keys.just_pressed(KeyCode::F9),
            keys.just_pressed(KeyCode::Digit1),
            keys.just_pressed(KeyCode::Digit2),
            keys.just_pressed(KeyCode::Digit3),
            keys.just_pressed(KeyCode::Digit4),
        )
    };

    if toggle_pause {
        world.resource_mut::<PhysicsPaused>().toggle();
    }
    if step_once {
        world.resource_mut::<PhysicsPaused>().pause();
        world.resource_mut::<PhysicsStepOnce>().request();
    }

    // ... (Digit keys 1..4 toggle collider / velocity / contact / AABB layers; click 👁️ to expand) ...
#     if t1 || t2 || t3 || t4 {
#         let mut cfg = world.resource_mut::<DebugGizmoConfig>();
#         if t1 {
#             cfg.show_colliders = !cfg.show_colliders;
#         }
#         if t2 {
#             cfg.show_velocities = !cfg.show_velocities;
#         }
#         if t3 {
#             cfg.show_contacts = !cfg.show_contacts;
#         }
#         if t4 {
#             cfg.show_aabbs = !cfg.show_aabbs;
#         }
#     }
#
    if save_pressed {
        let snap = PhysicsSnapshot::capture(world);
        let file_msg = match snap.save_to_file(&snapshot_path) {
            Ok(()) => format!(
                "Saved {} bodies to {}",
                snap.bodies.len(),
                snapshot_path.display()
            ),
            Err(err) => format!("Saved in memory (disk error: {err})"),
        };
        let mut slot = world.resource_mut::<SavedSnapshot>();
        slot.snapshot = Some(snap);
        slot.last_status = file_msg;
    }

    if load_pressed {
        let maybe_snap = world
            .resource::<SavedSnapshot>()
            .snapshot
            .clone()
            .or_else(|| PhysicsSnapshot::load_from_file(&snapshot_path).ok());

        if let Some(snap) = maybe_snap {
            let count = snap.bodies.len();
            snap.restore(world);
            world.resource_mut::<SavedSnapshot>().last_status =
                format!("Restored {count} bodies from snapshot");
        } else {
            world.resource_mut::<SavedSnapshot>().last_status =
                "No snapshot saved yet (press K first)".to_string();
        }
    }
}
```

Next, append `update_debug_hud` at the bottom of `src/debug.rs` to display live body count, active contacts, pause state, and last snapshot status:

**📄 File: `my_xpbd/src/debug.rs` (append `update_debug_hud` at the end of the file)**
<!-- @step file="src/debug.rs" action="append" -->
```rust
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn update_debug_hud(
    time: Res<Time>,
    paused: Res<PhysicsPaused>,
    substeps: Res<SubstepCount>,
    contacts: Res<Contacts>,
    saved: Res<SavedSnapshot>,
    config: Res<DebugGizmoConfig>,
    bodies: Query<Entity, Or<(With<CircleCollider>, With<BoxCollider>, With<Collider>)>>,
    mut hud_query: Query<&mut Text, With<DebugHudText>>,
) {
    let Ok(mut text) = hud_query.single_mut() else {
        return;
    };

    let dt = time.delta_secs();
    let fps = if dt > 1e-6 { 1.0 / dt } else { 0.0 };
    let state_label = if paused.0 { "PAUSED" } else { "RUNNING" };
    let body_count = bodies.iter().count();
    let snap_line = if saved.last_status.is_empty() {
        "Snapshot: [K] Save JSON | [L] Load JSON"
    } else {
        saved.last_status.as_str()
    };

    **text = format!(
        "my_xpbd Debug Inspector  [{state_label}]  FPS: {fps:>5.1}
         Bodies: {body_count}  |  Contacts: {}  |  Substeps: {}
         Gizmos [1..4]: Colliders={}  Vel={}  Contacts={}  AABB={}
         Controls: [Space] Pause/Resume  |  [S / ->] Step 1 Frame  |  LMB/RMB Drag: Fling Ball/Box
         {snap_line}",
        contacts.0.len(),
        substeps.count(),
        if config.show_colliders { "ON" } else { "off" },
        if config.show_velocities { "ON" } else { "off" },
        if config.show_contacts { "ON" } else { "off" },
        if config.show_aabbs { "ON" } else { "off" },
    );
}
```

Open `src/lib.rs` to export `pub mod debug; pub use debug::*;` and register all reflected types inside `NewtonPlugin::build` (repetitive `.register_type` lines and Step 1's unchanged schedule wiring are collapsed):

**📄 File: `my_xpbd/src/lib.rs` (export `debug` module and register all reflected physics types)**
<!-- @step file="src/lib.rs" action="write" check="compile" -->
```rust
use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};

pub mod builders;
pub mod collision;
pub mod components;
pub mod debug;
pub mod integrator;
pub mod rotation;
pub mod solver;

pub use builders::*;
pub use collision::*;
pub use components::*;
pub use debug::*;
pub use integrator::*;
pub use rotation::*;
pub use solver::*;

pub const DELTA_TIME: f32 = 1.0 / 60.0;
pub const DEFAULT_SUBSTEPS: u32 = 12;

#[derive(Debug, Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<Pos>()
            .register_type::<PrevPos>()
            .register_type::<Rot>()
            // ... (18 remaining component & resource register_type calls collapsed; click 👁️ to expand) ...
#             .register_type::<PrevRot>()
#             .register_type::<Vel>()
#             .register_type::<PreSolveVel>()
#             .register_type::<AngVel>()
#             .register_type::<PreSolveAngVel>()
#             .register_type::<Mass>()
#             .register_type::<MomentOfInertia>()
#             .register_type::<Restitution>()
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
            .register_type::<PhysicsStepOnce>();

        app.init_resource::<Gravity>()
        // ... (Resource init, substep schedule & FixedUpdate pause gate unchanged from Step 1; click 👁️ to expand) ...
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

Now create `examples/part6_debugging.rs`, attaching `NewtonDebugPlugin` right beside `NewtonPlugin` and staging our arena floor, `-16°` angled wedge, five-layer crate tower, and incoming red wrecker ball:

**📄 File: `my_xpbd/examples/part6_debugging.rs` (create interactive physics debugger sandbox)**
<!-- @step file="examples/part6_debugging.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
}

fn setup_sandbox(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // ... (Spawn 2D orthographic camera & arena floor/wall/wedge loop header; click 👁️ to expand) ...
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.02,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
#     let floor_mat = materials.add(Color::srgb(0.18, 0.22, 0.30));
#     for (pos, size, deg) in [
#         (Vec2::new(0.0, -5.0), Vec2::new(18.0, 0.9), 0.0),
#         (Vec2::new(-8.6, -1.2), Vec2::new(0.8, 8.4), 0.0),
#         (Vec2::new(8.6, -1.2), Vec2::new(0.8, 8.4), 0.0),
#         (Vec2::new(-3.2, -1.8), Vec2::new(3.8, 0.4), -16.0),
#     ] {
#         let rot = Rot::from_degrees(deg);
#         commands.spawn((
#             Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
#             MeshMaterial2d(floor_mat.clone()),
#             Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            StaticBoxBuilder::new(size)
                .pos(pos)
                .rot(rot)
                .restitution(0.35)
                .build(),
        ));
    }

    let box_size = Vec2::new(1.0, 0.65);
    let box_mesh = meshes.add(Rectangle::new(box_size.x, box_size.y));
    for row in 0..5 {
        let y = -4.55 + box_size.y * 0.5 + (row as f32) * box_size.y;
        let color = Color::srgb(0.22, 0.45 + 0.09 * (row as f32), 0.78);
        commands.spawn((
            Mesh2d(box_mesh.clone()),
            MeshMaterial2d(materials.add(color)),
            DynamicBoxBuilder::new(box_size)
                .pos(Vec2::new(3.5, y))
                .restitution(0.15)
                .build(),
        ));
    }

    let ball_r = 0.5;
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(ball_r))),
        MeshMaterial2d(materials.add(Color::srgb(0.95, 0.36, 0.44))),
        DynamicCircleBuilder::new(ball_r)
            .pos(Vec2::new(-5.0, 2.2))
            .vel(Vec2::new(6.8, 1.2))
            .mass(2.5)
            .restitution(0.5)
            .build(),
    ));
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

While your new debugger is running, try two quick slingshot tests in your Chapter 6 sandbox:

1. **Right-click** just above the `-16°` tilted wedge on the left to drop a crate with near-zero initial speed: even though $16^\circ$ is a gentle incline ($\tan 16^\circ \approx 0.287$), the crate refuses to rest for a single frame, sliding straight off the edge like wet soap on greased glass.
2. **Left-click drag** low across the arena floor to send a ball skimming horizontally, and watch the **lime-green orientation spoke** we just drew inside `draw_physics_gizmos`: as the ball travels from the left wall all the way to the right wall, its green spoke stays dead horizontal—**pure ice-skating translation with zero rolling spin**!

Why? Because up through Chapter 6, `solve_positions` and `solve_velocities` only push along the magenta contact normal $\mathbf{n}$, ignoring **tangential contact slip** completely. Armed with our orientation spoke, coral contact dots, and single-stepper, we now have the exact instruments needed to code **static and dynamic Coulomb friction** in Chapter 7—locking crates onto gentle slopes and spinning rolling balls to life!

```admonish note title="Complete Chapter Code & Verification"
Typing through Steps 1–4 produces the exact standalone Chapter 6 reference crate in the repository:
- **Standalone Chapter 6 Crate**: [**`chapters/ch06_debugging_tooling`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch06_debugging_tooling) (run `cargo run --example part6_debugging` directly inside that folder)
- **Direct Source Links**: [`src/debug.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch06_debugging_tooling/src/debug.rs) · [`examples/part6_debugging.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch06_debugging_tooling/examples/part6_debugging.rs)
- **Full 8-Chapter Integrated Crate**: Top-level [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)'s `src/debug.rs` further extends `BodySnapshot` with Chapter 7's `friction` and Chapter 8's `compliance` (16 body fields total) plus Chapter 8's `joints: Vec<JointSnapshot>`.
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
