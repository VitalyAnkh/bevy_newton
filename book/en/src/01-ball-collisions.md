# Ball Collisions & the Core XPBD Loop

<!-- toc -->

![Strobe View of Elastic Two-Ball Collision](images/ch01-elastic-balls.png)

At the end of our Chapter 00 build-along, our 45-line `my_xpbd` crate launched a single ball across the window along a clean gravity parabola. What happens if we turn gravity off (`Gravity(Vec2::ZERO)`) and fire **two** balls head-on toward the center of the screen? Right now, neither ball knows the other exists—**they glide straight through each other like holograms!**

Picking up directly from the `my_xpbd` files you typed in Chapter 00, we will now add circle-circle collision detection, inverse-mass position projection, and momentum-conserving elastic bounce—building the complete four-stage XPBD inner loop from scratch.

### Chapter Build Roadmap

1. **Step 1 (Reproduce Ghosting Balls on Screen)**: Add `CircleCollider` and `ParticleBundle` to `my_xpbd`, write `examples/balls.rs` firing two balls head-on, run `cargo run --example balls`, and watch them pass straight through each other.
2. **Step 2 (Project Overlaps Apart with `iter_combinations_mut()`)**: Derive circle-circle overlap depth, `A -> B` unit normal, coincident-center `NaN` protection, and inverse-mass weights $w_a / (w_a + w_b)$. Type `solve_pos`, unpack Bevy `0.20`'s safe pair iterator line by line, and run it—discovering why pure position projection makes balls thud together like wet clay!
3. **Step 3 (Upgrade to the 4-Stage XPBD Loop for Crisp Elastic Bounce)**: Introduce `Vel`, `PreSolveVel`, `Restitution`, and `Contacts`, split the solver into `integrate -> solve_pos -> update_vel -> solve_vel`, unpack every sign and clamp inside `solve_vel`, and run a 3-lane billiard lab testing equal masses, `3 kg` vs. `1 kg`, and `e = 0` inelastic impacts.
4. **Step 4 (Hand-Worked Arithmetic & Production Engine Deep-Dive)**: Trace `2 kg` vs. `1 kg` numbers through all four stages by hand, then compare how Unity/Godot/Unreal/Bevy implement fixed-timestep accumulators and how `Box2D`, `Rapier`, and `PhysX` handle velocity and resting bounce cutoffs.

By the end of this chapter, your `my_xpbd/` directory tree grows to:

```text
my_xpbd/
├── Cargo.toml
├── src/
│   └── lib.rs            # <-- MODIFIED: upgraded to our full 4-stage XPBD circle collision & bounce core
└── examples/
    ├── ball.rs           # (kept from Chapter 00)
    └── balls.rs          # <-- NEW: two-ball lab (evolving from ghosting -> wet clay -> 3-lane billiard bounce)
```

---

## Step 1: Adding `CircleCollider` & Watching Two Balls Ghost Through Each Other

In Chapter 00's `examples/ball.rs`, spawning one ball meant manually typing `Pos`, `PrevPos(start_pos - initial_vel * DELTA_TIME)`, and `Mass` every time. Worse, our particle was still an infinitely tiny mathematical point (carrying only two translational coordinates $(x, y)$—**2 Degrees of Freedom / 2 DoF**). To collide, each ball needs a physical radius.

Open `my_xpbd/src/lib.rs`, insert an inverse-mass helper `Mass::inv()` right below `pub struct Mass`, and insert `CircleCollider` plus `ParticleBundle` right below `impl Default for Mass`:

**📄 File: `my_xpbd/src/lib.rs` (insert `impl Mass` right below `pub struct Mass`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="struct Mass" -->
```rust
impl Mass {
    /// <-- NEW: inverse mass w = 1 / m; returns 0.0 for non-positive mass (foreshadowing Ch 02 static walls!)
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (insert `CircleCollider` and `ParticleBundle` right below `impl Default for Mass`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// <-- NEW: circular collider shape (radius in meters), defaulting to 0.5 m
#[derive(Component, Debug, Clone, Copy)]
pub struct CircleCollider {
    pub radius: f32,
}

impl CircleCollider {
    pub const fn new(radius: f32) -> Self {
        Self { radius }
    }
}

impl Default for CircleCollider {
    fn default() -> Self {
        Self { radius: 0.5 }
    }
}

/// Bundles all particle components together for one-call spawning
#[derive(Bundle, Default)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub mass: Mass,
    pub collider: CircleCollider,
}

impl ParticleBundle {
    /// Spawn a particle at `pos` and encode initial velocity `vel` into `prev_pos`
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DELTA_TIME),
            ..default()
        }
    }
}
```

Now create `examples/balls.rs`: disable gravity to mimic a flat billiard table, and launch two `0.5 m` balls head-on from `x = -3.5` and `x = +3.5` at `2.5 m/s`:

**📄 File: `my_xpbd/examples/balls.rs` (create new two-ball head-on collision example)**
<!-- @step file="examples/balls.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(Gravity(Vec2::ZERO)) // Zero-G tabletop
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

    let circle_mesh = meshes.add(Circle::new(0.5));

    // Left ball: flying right (+2.5 m/s)
    commands.spawn((
        Mesh2d(circle_mesh.clone()),
        MeshMaterial2d(materials.add(Color::srgb(0.20, 0.78, 0.96))),
        ParticleBundle::new_with_pos_and_vel(Vec2::new(-3.5, 0.0), Vec2::new(2.5, 0.0)),
    ));

    // Right ball: flying left (-2.5 m/s)
    commands.spawn((
        Mesh2d(circle_mesh),
        MeshMaterial2d(materials.add(Color::srgb(0.98, 0.68, 0.22))),
        ParticleBundle::new_with_pos_and_vel(Vec2::new(3.5, 0.0), Vec2::new(-2.5, 0.0)),
    ));
}
```

Run `cargo run --example balls`: the cyan and amber balls meet at the origin, overlap completely, and sail right past each other. We attached `CircleCollider`, and nothing is reading it yet!

---

## Step 2: Deriving Non-Penetration & Coding `solve_pos`

In Position-Based Dynamics, fixing overlap could not be more direct: right after `integrate` advances tentative positions, run a **position constraint solver `solve_pos`** that checks every pair of circles and **pushes any overlapping pair back to exact tangency**.

Let's work out the geometry for Circle $A$ (center $\mathbf{p}_a$, radius $r_a$, mass $m_a$) and Circle $B$ (center $\mathbf{p}_b$, radius $r_b$, mass $m_b$):

![Circle-Circle Penetration Depth, Normal, and Inverse-Mass Corrections](images/svg/circle-circle-penetration.svg)

1. **Penetration depth & normal direction convention**:
   The center-to-center vector from $A$ to $B$ is $\mathbf{ab} = \mathbf{p}_b - \mathbf{p}_a$, and external tangency occurs at combined radius $R = r_a + r_b$. Whenever $\|\mathbf{ab}\| < R$, the circles overlap by a positive **penetration depth**:

$$
d = (r_a + r_b) - \|\mathbf{ab}\| > 0
$$

   Lock in one ironclad rule across our entire engine: **contact normal $\mathbf{n} = \frac{\mathbf{ab}}{\|\mathbf{ab}\|}$ always points from Body $A$ toward Body $B$**. Separating an overlap therefore always shifts $A$ backward along $-\mathbf{n}$ and $B$ forward along $+\mathbf{n}$.

2. **Inverse-mass displacement weighting**:
   Equal-mass balls split the overlap $50 / 50$. When a $3\,\text{kg}$ bowling ball hits a $1\,\text{kg}$ plastic ball, equal-and-opposite contact impulses shift each body in inverse proportion to its mass—that is, proportional to its **inverse mass** $w_i = 1 / m_i$—while the two shifts sum to $d$:

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

   Sanity-check $3\,\text{kg}$ ($w_a = \frac{1}{3}$) vs. $1\,\text{kg}$ ($w_b = 1$): total inverse mass is $\frac{4}{3}$, so the heavy ball yields $\frac{1/3}{4/3} = \frac{1}{4}d$ while the light ball yields $\frac{1}{4/3} = \frac{3}{4}d$—three times as much!

```admonish warning title="Edge-Case Trap: Coincident Centers (dist_sq == 0)"
Never write unguarded `ab.normalize()` or `ab / ab.length()`! If gameplay code spawns two balls on the exact same `(0.0, 0.0)` pixel, `ab` is `(0.0, 0.0)` and `0.0 / 0.0` evaluates to `(NaN, NaN)`. Floating-point `NaN` never panics in Rust—it silently infects `Pos` and `Transform`, making both balls vanish from the screen forever! Whenever `dist_sq <= 1e-12`, fall back to a deterministic axis such as `Vec2::Y` with depth `r_a + r_b`.
```

![Standard Circle-Circle Normal vs. Coincident-Center (dist_sq == 0) Deterministic Fallback](images/svg/ch01-coincident-center-guard.svg)

Insert `solve_pos` into `my_xpbd/src/lib.rs` right below `fn integrate`:

**📄 File: `my_xpbd/src/lib.rs` (insert position solver `solve_pos` right below `fn integrate`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="fn integrate" -->
```rust
fn solve_pos(mut query: Query<(&mut Pos, &CircleCollider, &Mass)>) {
    // Iterate over every unique unordered pair [(A), (B)]
    let mut iter = query.iter_combinations_mut();
    while let Some([(mut pos_a, circle_a, mass_a), (mut pos_b, circle_b, mass_b)]) =
        iter.fetch_next()
    {
        let w_a = mass_a.inv();
        let w_b = mass_b.inv();
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let ab = pos_b.0 - pos_a.0;
        let combined_radius = circle_a.radius + circle_b.radius;
        let dist_sq = ab.length_squared();

        // Compare squared distance first to skip expensive sqrt() on separated pairs!
        if dist_sq >= combined_radius * combined_radius {
            continue;
        }

        let (n, depth) = if dist_sq > 1e-12 {
            let dist = dist_sq.sqrt();
            (ab / dist, combined_radius - dist)
        } else {
            // Coincident-center guard: push apart cleanly along +Y, avoiding 0/0 = NaN
            (Vec2::Y, combined_radius)
        };

        pos_a.0 -= n * (depth * (w_a / w_sum));
        pos_b.0 += n * (depth * (w_b / w_sum));
    }
}
```

Add a zero-inverse-mass guard at the top of `integrate` and wire `solve_pos` into `NewtonPlugin::build`:

**📄 File: `my_xpbd/src/lib.rs` (replace existing `fn integrate` to add the `w == 0.0` guard)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn integrate" -->
```rust
fn integrate(mut query: Query<(&mut Pos, &mut PrevPos, &Mass)>, gravity: Res<Gravity>) {
    for (mut pos, mut prev_pos, mass) in &mut query {
        let w = mass.inv();
        if w == 0.0 {
            continue; // <-- NEW: w = 0 bodies ignore external forces (foreshadowing Ch 02 static walls!)
        }
        let external_forces = mass.0 * gravity.0;
        let velocity = (pos.0 - prev_pos.0) / DELTA_TIME + DELTA_TIME * (external_forces * w);

        prev_pos.0 = pos.0;
        pos.0 += velocity * DELTA_TIME;
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `impl Plugin for NewtonPlugin` at the bottom of the file)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            // <-- NEW: slot solve_pos right between integrate and sync_transforms
            .add_systems(FixedUpdate, (integrate, solve_pos, sync_transforms).chain());
    }
}
```

### Unpacking Every Tricky Line of `solve_pos`

1. **How does `query.iter_combinations_mut()` mutate two entities safely with zero `unsafe`?**
   In standard Rust, you cannot run two nested mutable loops over the same `Query`—if outer and inner loops hit the same entity, you would create two aliased `&mut Pos` references to the exact same memory! [Bevy](https://bevyengine.org/)'s `iter_combinations_mut::<2>()` (inferred automatically from the 2-element array pattern `[a, b]`) solves both aliasing and double-counting at once:
   - Given three balls $A, B, C$, it yields `[A, B]`, `[A, C]`, and `[B, C]`—never pairing `[A, A]` with itself, and never visiting `[B, A]` a second time!
   - Why `while let Some(...) = iter.fetch_next()` instead of `for`? Because each yielded pair borrows mutably from the iterator itself (a *lending iterator*), which Rust's `for` trait (`Iterator`) cannot express.
2. **Why test `dist_sq >= combined_radius * combined_radius` before `.sqrt()`?**
   In a multi-ball scene, 95%+ of pairs are separated. `length_squared()` costs two multiplies and an add ($x^2 + y^2$), avoiding hardware `sqrt()` altogether until an actual overlap occurs—and once an overlap *is* found, `let dist = dist_sq.sqrt();` serves double duty for both `combined_radius - dist` and `ab / dist` (saving a second `sqrt()` hidden inside `ab.normalize()`!).
3. **Run `cargo run --example balls` right now and watch what happens!**
   The cyan and amber balls race toward `x = 0`, collide cleanly without overlapping by a single pixel—**and stop dead in the center like two lumps of wet clay!**

Trace why: on the impact tick, `solve_pos` pushes both balls back to `x = -0.5` and `x = +0.5`. On the very next tick, `integrate` computes `(pos - prev_pos) / DELTA_TIME`, sees nearly zero net forward travel, and wipes out both velocities—giving us a perfectly inelastic ($e = 0$) collision!

---

## Step 3: Splitting the 4-Stage XPBD Loop for Crisp Billiard Bounce

How do we make colliding balls bounce like billiard balls ($e = 1.0$) or rubber ($e = 0.7$) instead of wet clay ($e = 0.0$)?

Following [Müller et al. (2020)](https://matthias-research.github.io/pages/publications/PBDBodies.pdf), XPBD separates **geometric overlap removal (`solve_pos`)** from **velocity restitution (`solve_vel`)** across a clean four-stage loop:

![Position Prediction and Implicit Velocity Update](images/svg/verlet-position-update.svg)

Follow the data dependencies to see why four small types appear next:

1. **Explicit `Vel` component & dedicated `update_vel` pass**: instead of computing velocity as a throwaway local variable inside `integrate`, we store `Vel(pub Vec2)`:
   - **Stage ① `integrate`**: save `prev_pos = pos`, integrate gravity `vel += g * dt`, advance tentative `pos += vel * dt`.
   - **Stage ② `solve_pos`**: push overlapping `pos` apart by inverse mass.
   - **Stage ③ `update_vel`**: reconcile velocity with moved positions via `vel = (pos - prev_pos) / dt`.
2. **Why add `PreSolveVel`? (Trap 1)**
   Newton's law of restitution says post-impact separation speed equals $e$ times **pre-impact** closing speed. By the time Stage ④ `solve_vel` runs, Stage ③ `update_vel` has *already overwritten* `Vel` with post-pushout velocity! We must snapshot predicted velocity into `PreSolveVel(pub Vec2)` at the end of `integrate`—*before* `solve_pos` touches `Pos`.
3. **Why add a `Contacts` resource? (Trap 2 & a Cross-Chapter Clue)**
   Why not just call `iter_combinations_mut()` again inside `solve_vel`? **Because `solve_pos` just pushed every colliding pair out to exact tangency (`dist == r_a + r_b`)!** Re-running the distance check inside `solve_vel` would see zero overlaps and skip 100% of bounces! Instead, `solve_pos` pushes `(entity_a, entity_b, n)` into `ResMut<Contacts>` for `solve_vel` to consume.
   Notice our intentional **information hiding** here: inside `solve_pos`, we compute the scalar normal impulse multiplier $\Delta\lambda_n = \frac{d}{w_a + w_b}$ (shifting $A$ by $-w_a \Delta\lambda_n \mathbf{n}$ and $B$ by $+w_b \Delta\lambda_n \mathbf{n}$), yet right now `Contacts` keeps only the bare 3-tuple `(entity_a, entity_b, n)` and throws $\Delta\lambda_n$ away! Hold onto that discarded $\Delta\lambda_n$: when we reach **Chapter 05 (rotational lever arms)**, **Chapter 07 (Coulomb static friction cones capped by $\mu_s \lambda_n$)**, and **Chapter 08 (Hookean springs)**, saving that single scalar in our contact record will power friction and compliance directly!

![Why Restitution Requires Caching PreSolveVel Before Position Projection](images/svg/restitution-presolve-vel.svg)

```mermaid
flowchart LR
    Int["① integrate<br/>Predict Pos<br/>save PreSolveVel"] --> SPos["② solve_pos<br/>Project overlap<br/>push Contacts"]
    SPos --> UVel["③ update_vel<br/>(Pos - PrevPos) / dt"]
    Int -. "Pre-impact Vel" .-> SVel
    SPos -. "Contacts & normal n" .-> SVel
    UVel --> SVel["④ solve_vel<br/>Restitution impulse<br/>from PreSolveVel"]
```

### Checking Every Sign in the Restitution Impulse Formula

Let's nail down the signs in `solve_vel` before typing a line of code.

Because $\mathbf{n}$ points **$A \to B$**, define relative velocity as $\mathbf{v}_{\text{rel}} = \mathbf{v}_a - \mathbf{v}_b$ and dot with $\mathbf{n}$:

- **Pre-impact closing speed**: $v_{n,\text{pre}} = (\mathbf{v}_{a,\text{pre}} - \mathbf{v}_{b,\text{pre}}) \cdot \mathbf{n}$.
  Check with our two balls: Left Ball $A$ moves right ($+2.5$), Right Ball $B$ moves left ($-2.5$), and $\mathbf{n} = (+1, 0)$ points left-to-right. Then $(2.5 - (-2.5)) \times 1 = +5.0 > 0$! So **$v_{n,\text{pre}} > 0$ means approaching**, while $v_{n,\text{pre}} \le 0$ means already separating.
- **Current post-projection normal speed**: $v_n = (\mathbf{v}_a - \mathbf{v}_b) \cdot \mathbf{n}$.
- **Target post-bounce normal speed**: after bouncing apart, $A$ moves left (negative) and $B$ moves right (positive), so $(\mathbf{v}_a' - \mathbf{v}_b') \cdot \mathbf{n}$ must be **negative** with magnitude $e \, v_{n,\text{pre}}$ (where $e = \frac{1}{2}(e_a + e_b)$):

$$
v_{n,\text{target}} = \begin{cases}
-e \, v_{n,\text{pre}}, & \text{if } v_{n,\text{pre}} > 0 \\
0, & \text{otherwise}
\end{cases}
$$

The required normal velocity jump is clamped $\le 0$ so contacts only **push apart** and never act like suction glue if a deep spawn de-penetration already popped the pair apart faster than $v_{n,\text{target}}$:

$$
\Delta v_n = \min\big(v_{n,\text{target}} - v_n,\; 0\big)
$$

Weighting $\mathbf{J}_v = \frac{\Delta v_n}{w_a + w_b}\mathbf{n}$ by inverse mass updates both velocities while conserving total momentum ($m_a w_a \mathbf{J}_v - m_b w_b \mathbf{J}_v = \mathbf{0}$):

$$
\mathbf{v}_a' = \mathbf{v}_a + w_a \mathbf{J}_v, \qquad \mathbf{v}_b' = \mathbf{v}_b - w_b \mathbf{J}_v
$$

### Upgrading `src/lib.rs` Step by Step to the 4-Stage XPBD Loop

No need to re-type `Pos`, `PrevPos`, `Mass`, `CircleCollider`, `Gravity`, or `sync_transforms`—let's upgrade `my_xpbd/src/lib.rs` in three focused steps:

#### 1. Add Velocity, Restitution & the Contact Buffer

**📄 File: `my_xpbd/src/lib.rs` (insert `Vel` and `PreSolveVel` right below `pub struct PrevPos`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="struct PrevPos" -->
```rust
/// <-- NEW: linear 2D velocity (in m/s)
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Vel(pub Vec2);

/// <-- NEW: predicted velocity captured right before `solve_pos`, used for elastic restitution
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PreSolveVel(pub Vec2);
```

**📄 File: `my_xpbd/src/lib.rs` (insert `Restitution` right below `impl Default for Mass`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// <-- NEW: coefficient of restitution e ∈ [0, 1] (0.0 = wet clay, 1.0 = elastic billiard ball)
#[derive(Component, Debug, Clone, Copy)]
pub struct Restitution(pub f32);

impl Restitution {
    pub const ZERO: Self = Self(0.0);
    pub const PERFECT: Self = Self(1.0);

    pub fn combine(a: Self, b: Self) -> f32 {
        0.5 * (a.0 + b.0)
    }
}

impl Default for Restitution {
    fn default() -> Self {
        Self(0.3)
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `pub struct ParticleBundle` to include velocity and restitution)**
<!-- @step file="src/lib.rs" action="replace_item" item="struct ParticleBundle" -->
```rust
#[derive(Bundle, Default)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,                   // <-- NEW
    pub pre_solve_vel: PreSolveVel, // <-- NEW
    pub mass: Mass,
    pub collider: CircleCollider,
    pub restitution: Restitution,   // <-- NEW
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `impl ParticleBundle` right below it)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl ParticleBundle" -->
```rust
impl ParticleBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DELTA_TIME),
            vel: Vel(vel),                   // <-- NEW
            pre_solve_vel: PreSolveVel(vel), // <-- NEW
            ..default()
        }
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (insert `Contacts` right below `impl Default for Gravity`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Gravity" -->
```rust
/// <-- NEW: bare 3-tuple `(entity_a, entity_b, normal_a_to_b)` collected during `solve_pos`
#[derive(Resource, Debug, Default)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);
```

#### 2. Upgrade Stage ① `integrate` & Stage ② `solve_pos`

Update `integrate` to step explicit `Vel` and snapshot `PreSolveVel`, and update `solve_pos` to push active `(entity_a, entity_b, n)` triples into `Contacts` (the unchanged inner distance check from Step 2 is collapsed—click `👁️` in the top-right corner of the code card anytime to expand the full function):

**📄 File: `my_xpbd/src/lib.rs` (replace `fn integrate` to snapshot `PreSolveVel`)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn integrate" -->
```rust
/// Stage ①: save `PrevPos`, integrate gravity into tentative `Pos`, and snapshot `PreSolveVel`
fn integrate(
    mut query: Query<(&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass)>,
    gravity: Res<Gravity>,
) {
    for (mut pos, mut prev_pos, mut vel, mut pre_solve_vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * DELTA_TIME;
        pos.0 += vel.0 * DELTA_TIME;
        pre_solve_vel.0 = vel.0; // <-- NEW: snapshot pre-impact speed before solve_pos runs!
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `fn solve_pos` to record active contacts into `Contacts`)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn solve_pos" -->
```rust
/// Stage ②: project overlapping circles apart and record each contact into `Contacts`
fn solve_pos(
    mut query: Query<(Entity, &mut Pos, &CircleCollider, &Mass)>, // <-- NEW: query Entity
    mut contacts: ResMut<Contacts>,                               // <-- NEW
) {
    contacts.0.clear(); // <-- NEW: reset contact list each tick
    let mut iter = query.iter_combinations_mut();
    while let Some(
        [(entity_a, mut pos_a, circle_a, mass_a), (entity_b, mut pos_b, circle_b, mass_b)],
    ) = iter.fetch_next()
    {
        # let w_a = mass_a.inv();
        # let w_b = mass_b.inv();
        # let w_sum = w_a + w_b;
        # if w_sum <= 0.0 {
        #     continue;
        # }
        #
        # let ab = pos_b.0 - pos_a.0;
        # let combined_radius = circle_a.radius + circle_b.radius;
        # let dist_sq = ab.length_squared();
        # if dist_sq >= combined_radius * combined_radius {
        #     continue;
        # }
        #
        # let (n, depth) = if dist_sq > 1e-12 {
        #     let dist = dist_sq.sqrt();
        #     (ab / dist, combined_radius - dist)
        # } else {
        #     (Vec2::Y, combined_radius)
        # };
        #
        // (Distance check & coincident-center guard unchanged from Step 2 — click 👁️ to expand)
        // Normal impulse multiplier Δλ_n = depth / w_sum (we will save this in Ch 07 for friction!)
        let delta_lambda_n = depth / w_sum;
        pos_a.0 -= n * (w_a * delta_lambda_n);
        pos_b.0 += n * (w_b * delta_lambda_n);
        contacts.0.push((entity_a, entity_b, n)); // <-- NEW: hand pair & normal to Stage ④
    }
}
```

#### 3. Add Stage ③ `update_vel`, Stage ④ `solve_vel` & Wire `NewtonPlugin`

**📄 File: `my_xpbd/src/lib.rs` (insert `update_vel` and `solve_vel` right below `fn solve_pos`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="fn solve_pos" -->
```rust
/// <-- NEW Stage ③: derive implicit velocity from the net displacement actually traveled
fn update_vel(mut query: Query<(&Pos, &PrevPos, &mut Vel, &Mass)>) {
    for (pos, prev_pos, mut vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) / DELTA_TIME;
    }
}

/// <-- NEW Stage ④: iterate `Contacts` and reflect normal velocity using `PreSolveVel`
fn solve_vel(
    mut query: Query<(&mut Vel, &PreSolveVel, &Mass, &Restitution)>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
) {
    // Micro-bounce cutoff (Müller et al. 2020 Eq. 30); automatically 0.0 when gravity is zero
    let bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME;

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([(mut vel_a, pre_vel_a, mass_a, rest_a), (mut vel_b, pre_vel_b, mass_b, rest_b)]) =
            query.get_many_mut([entity_a, entity_b])
        else {
            continue;
        };

        let w_a = mass_a.inv();
        let w_b = mass_b.inv();
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let pre_normal_vel = (pre_vel_a.0 - pre_vel_b.0).dot(n);
        let normal_vel = (vel_a.0 - vel_b.0).dot(n);

        let mut e = Restitution::combine(*rest_a, *rest_b);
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
            vel_a.0 += w_a * impulse;
            vel_b.0 -= w_b * impulse;
        }
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `impl Plugin for NewtonPlugin` at the bottom of the file)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<Contacts>() // <-- NEW
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(
                FixedUpdate,
                // <-- NEW: full 4-stage XPBD pipeline + transform sync
                (integrate, solve_pos, update_vel, solve_vel, sync_transforms).chain(),
            );
    }
}
```

### Unpacking Two Key Details in `solve_vel`

1. **Why switch from `iter_combinations_mut()` to `query.get_many_mut([entity_a, entity_b])`?**
   In `solve_pos` we searched across all pairs; in `solve_vel` we already have the exact `(entity_a, entity_b)` IDs inside `contacts.0`. Bevy `0.20`'s `get_many_mut([entity_a, entity_b])` verifies `entity_a != entity_b` at runtime and hands back disjoint mutable borrows with zero `unsafe` blocks (replacing the `unsafe { query.get_unchecked(...) }` workaround required in [Johan Helsing's 2022 Part 1 tutorial](https://johanhelsing.studio/posts/physics-01-balls) on Bevy `0.6`).
2. **Why `bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME`?**
   Once we add a floor under Earth gravity in Chapter 02, `integrate` adds a tiny downward speed $|\mathbf{g}|\Delta t$ to resting balls every step; zeroing `e` below `2 |g| dt` keeps resting balls from buzzing forever, while vanishing (`0.0`) automatically in zero-G tabletop scenes!

### Upgrading `examples/balls.rs` to Three Parallel Collision Lanes

Update `setup` in `examples/balls.rs` to test equal-mass elastic swap, `3 kg` vs. `1 kg` momentum transfer, and `e = 0` inelastic sticking side by side (`main` and camera setup are unchanged from Step 1—click `👁️` to expand the full file):

**📄 File: `my_xpbd/examples/balls.rs` (replace `examples/balls.rs` with the 3-lane billiard collision lab)**
<!-- @step file="examples/balls.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;
#
# fn main() {
#     App::new()
#         .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.13)))
#         .add_plugins((DefaultPlugins, NewtonPlugin))
#         .insert_resource(Gravity(Vec2::ZERO))
#         .add_systems(Startup, setup)
#         .run();
# }

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    # commands.spawn((
    #     Camera2d,
    #     Projection::Orthographic(OrthographicProjection {
    #         scale: 0.02,
    #         ..OrthographicProjection::default_2d()
    #     }),
    # ));
    #
    let small = meshes.add(Circle::new(0.5));
    let heavy = meshes.add(Circle::new(0.75));
    let cyan = materials.add(Color::srgb(0.20, 0.78, 0.96));
    let amber = materials.add(Color::srgb(0.98, 0.68, 0.22));
    let coral = materials.add(Color::srgb(0.96, 0.38, 0.44));
    let mint = materials.add(Color::srgb(0.32, 0.88, 0.62));

    // Top lane (y = +3.0): 1 kg vs 1 kg, perfectly elastic (e = 1.0) — clean velocity swap
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(cyan.clone()),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(amber),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 3.0), Vec2::new(-2.5, 0.0))
        },
    ));

    // Middle lane (y = 0.0): 3 kg vs 1 kg, perfectly elastic (e = 1.0) — light ball rockets right
    commands.spawn((
        Mesh2d(heavy),
        MeshMaterial2d(coral),
        ParticleBundle {
            mass: Mass(3.0),
            collider: CircleCollider::new(0.75),
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 0.0), Vec2::new(2.2, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(cyan),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 0.0), Vec2::new(-2.2, 0.0))
        },
    ));

    // Bottom lane (y = -3.0): perfectly inelastic (e = 0.0) — zero bounce, coast together
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(mint.clone()),
        ParticleBundle {
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, -3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small),
        MeshMaterial2d(mint),
        ParticleBundle {
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, -3.0), Vec2::new(-1.5, 0.0))
        },
    ));
}
```

Run `cargo run --example balls`:

- **Top lane**: equal-mass balls trade velocities cleanly ($\pm 2.5\,\text{m/s} \to \mp 2.5\,\text{m/s}$).
- **Middle lane**: the $3\,\text{kg}$ coral ball nearly stops while launching the $1\,\text{kg}$ cyan ball fast to the right.
- **Bottom lane**: the two $e = 0$ mint balls stick without rebounding and drift right together at $(2.5 - 1.5) / 2 = +0.5\,\text{m/s}$!

---

## Step 4: Worked Numerical Trace — `2 kg` vs. `1 kg` Through All Four Stages

Let's verify every stage by hand with clean numbers on a zero-G table ($\mathbf{g} = \mathbf{0}$, $r_1 = r_2 = 0.5\,\text{m}$, illustrative step $h = 0.1\,\text{s}$):

- **Ball 1 (Heavy, Left)**: $m_1 = 2.0\,\text{kg}$, starts at $x_{1,\text{prev}} = -0.4\,\text{m}$ moving right at $u_1 = +4.0\,\text{m/s}$.
- **Ball 2 (Light, Right)**: $m_2 = 1.0\,\text{kg}$, starts at $x_{2,\text{prev}} = +0.9\,\text{m}$ moving left at $u_2 = -2.0\,\text{m/s}$.

Initial center separation is $1.3\,\text{m} > 1.0\,\text{m}$ ($0.3\,\text{m}$ surface gap). Pre-impact momentum is $p = 2(4) + 1(-2) = +6.0\,\text{kg}\cdot\text{m/s}$ and kinetic energy is $E_k = \frac{1}{2}(2)(16) + \frac{1}{2}(1)(4) = 18.0\,\text{J}$.

1. **Stage ① `integrate`**:
   `PrevPos` stores $(-0.4, +0.9)$, `PreSolveVel` snapshots $(+4.0, -2.0)$, and `Pos` advances by $0.1\,\text{s}$:

$$
x_1 = -0.4 + 4.0(0.1) = 0.0\,\text{m}, \qquad x_2 = +0.9 + (-2.0)(0.1) = +0.7\,\text{m}
$$

2. **Stage ② `solve_pos`**:
   Distance $0.7\,\text{m} < 1.0\,\text{m} \implies$ overlap $d = 0.3\,\text{m}$, normal $n = +1.0$. Inverse masses $w_1 = 0.5, w_2 = 1.0, w_1 + w_2 = 1.5\,\text{kg}^{-1}$ (1/3 vs. 2/3 split):

$$
x_{1,\text{solved}} = 0.0 - \frac{1}{3}(0.3) = -0.1\,\text{m}, \qquad x_{2,\text{solved}} = 0.7 + \frac{2}{3}(0.3) = +0.9\,\text{m}
$$

   New distance $0.9 - (-0.1) = 1.0\,\text{m}$ (exact tangency!). `Contacts` records `(Ball 1, Ball 2, n = +1)`.

3. **Stage ③ `update_vel`**:

$$
v_1 = \frac{-0.1 - (-0.4)}{0.1} = +3.0\,\text{m/s}, \qquad v_2 = \frac{+0.9 - (+0.9)}{0.1} = 0.0\,\text{m/s}
$$

   Because the $0.3\,\text{m}$ air gap closed *halfway* through the $0.1\,\text{s}$ step ($t = 0.05\,\text{s}$), position pushout only undid the second half of the step—leaving $v_n = 3.0 - 0.0 = +3.0\,\text{m/s} > 0$ still converging!

4. **Stage ④ `solve_vel`**:
   From `PreSolveVel`, $v_{n,\text{pre}} = 4.0 - (-2.0) = +6.0\,\text{m/s}$ while current $v_n = +3.0\,\text{m/s}$:
   - **Perfectly elastic ($e = 1.0$)**: $v_{n,\text{target}} = -6.0$, $\Delta v_n = \min(-6.0 - 3.0, 0) = -9.0$, $J_v = \frac{-9.0}{1.5} = -6.0 \implies v_1' = 3.0 + 0.5(-6.0) = 0.0\,\text{m/s}$ (dead stop!), $v_2' = 0.0 - 1.0(-6.0) = +6.0\,\text{m/s}$. Momentum $2(0)+1(6) = +6.0\,\text{kg}\cdot\text{m/s}$ and kinetic energy $\frac{1}{2}(1)(36) = 18.0\,\text{J}$ are **100% conserved**!
   - **Partially elastic ($e = 0.5$)**: $v_{n,\text{target}} = -3.0$, $\Delta v_n = -6.0$, $J_v = -4.0 \implies v_1' = +1.0\,\text{m/s}, v_2' = +4.0\,\text{m/s}$.
   - **Perfectly inelastic ($e = 0.0$)**: $v_{n,\text{target}} = 0.0$, $\Delta v_n = -3.0$, $J_v = -2.0 \implies v_1' = v_2' = +2.0\,\text{m/s}$ (coasting together at center-of-mass velocity $6.0 / 3.0 = +2.0\,\text{m/s}$).

![Three-Stage Velocity Timeline for 2 kg vs. 1 kg Head-On Impact (e = 1.0 vs. e = 0.0)](images/svg/ch01-restitution-velocity-pass.svg)

````admonish note title="Complete Chapter Code & Verification"
- **Finished standalone crate for this chapter**: [**`chapters/ch01_ball_collisions`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch01_ball_collisions) (containing the complete [`src/lib.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch01_ball_collisions/src/lib.rs) and 3-lane [`examples/balls.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch01_ball_collisions/examples/balls.rs) you just typed).
- **Automated build-along replay & momentum check**: from the companion [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) repository root, replay Chapters 00–01 step by step and run headless elastic and inelastic momentum/energy tests (or launch the companion showcase `part1_ball_collisions`):

```bash
python3 book/scripts/verify_chapters.py --from 0 --upto 1
cargo run --example part1_ball_collisions
```

In `bevy_newton`'s multi-module layout, our four-stage loop maps cleanly onto `src/components.rs` (state & collider components), `src/integrator.rs` (`integrate` / `update_velocities` / `sync_transforms`), `src/collision.rs` (`collide_circle_circle`), and `src/solver.rs` (`solve_positions` / `solve_velocities`).
````

---

## How Production Engines Do It: Timesteps, Velocity Authority & Bounce Cutoffs

Now that your own four-stage billiard engine runs on screen, let's see how major commercial engines tackle the three foundational design choices behind Chapter 01.

### 1. Degrees of Freedom (DoF) & Glenn Fiedler's *"Fix Your Timestep!"* Accumulator

Our balls currently track just two coordinates $(x, y)$—a **2-DoF translational particle**. Adding box corners and orientation angle $\theta$ in Chapters 04–05 upgrades each body to a **3-DoF 2D rigid body** $(x, y, \theta)$, while 3D engines ([`Jolt`](https://github.com/jrouwe/JoltPhysics), [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX), [`Rapier3D`](https://rapier.rs/), [`Avian3D`](https://github.com/Jondolf/avian)) track three translation axes plus three rotation axes (**6 DoF**).

Regardless of dimension, every engine obeys one golden rule: **never feed variable render `time.delta_secs()` into physics!** As Glenn Fiedler's classic article [*Fix Your Timestep!*](https://gafferongames.com/post/fix_your_timestep/) demonstrated:

- **Framerate-dependent jump heights**: discrete Euler steps approximate gravity differently at `144 FPS` ($6.94\,\text{ms}$) versus `25 FPS` ($40\,\text{ms}$), making a jump clear a ledge on one monitor and miss on another.
- **Window-drag explosions**: dragging a window pauses rendering for `0.5 s`, handing the next frame `dt = 0.5` and teleporting fast bodies straight through walls.
- **Broken replays**: fluctuating microsecond frame times ruin deterministic playback.

Production engines universally use a **Fixed-Timestep Accumulator**: pour elapsed render time `frame_dt` into an `accumulator` bucket (capped at ~`250 ms` to prevent a lag spike from triggering an endless catch-up **"Spiral of Death"**), drain exact fixed-size cups of `FIXED_DT` to step physics deterministically, and optionally use the leftover fraction $\alpha \in [0, 1)$ to render $\operatorname{lerp}(\mathbf{x}_{\text{prev}}, \mathbf{x}_{\text{curr}}, \alpha)$:

- [**Unity**](https://unity.com/): `Update()` vs. **`FixedUpdate()`** (`Time.fixedDeltaTime`, default `0.02 s` / 50 Hz);
- [**Godot**](https://godotengine.org/): `_process(delta)` vs. **`_physics_process(delta)`** (default 60 Hz);
- [**Unreal Engine (Chaos)**](https://www.unrealengine.com/): **Physics Sub-stepping** & dedicated **Async Physics Tick**;
- [**Bevy `0.20`**](https://bevyengine.org/): the **`FixedUpdate`** + **`Time<Fixed>`** schedule we wired into `NewtonPlugin`.

![Variable-Framerate Trajectory Drift vs. the Universal Fixed-Timestep Accumulator](images/svg/ch01-fixed-vs-variable-timestep.svg)

### 2. Explicit Velocity (`Box2D` / `Rapier`) vs. Position-Difference Velocity (`XPBD`)

- **Velocity-first ([`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/), [`Jolt`](https://github.com/jrouwe/JoltPhysics))**: `Vel` is primary; impulse iterations mutate `Vel`, and `pos += vel * dt` runs last. Easy for gameplay velocity edits (`vel.y = 8.0`), at the cost of gradual positional wall-sinking.
- **Position-first ([`Avian`](https://github.com/Jondolf/avian) & our XPBD engine)**: projecting `Pos` first prevents wall-sinking outright, then `update_vel` overwrites `Vel = (Pos - PrevPos) / dt`. Caching `PreSolveVel` preserves elastic bounce, and starting `integrate` from explicit `Vel` lets gameplay scripts between ticks read and write `Vel` just as cleanly as in `Box2D`!

### 3. Resting Bounce Thresholds Across Engines

- **Fixed world-speed cutoffs ([`Box2D`](https://box2d.org/) / [`Rapier`](https://rapier.rs/) / [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX))**: `Box2D` (`b2_velocityThreshold`) and `Rapier` default to **`1.0 m/s`** (`PhysX` defaults to **`2.0 m/s`**), treating slower impacts as $e = 0$. Great for quieting 60 Hz stacks, though slow `0.5 m/s` billiard shots stick to cushions unless you lower the cutoff manually.
- **Gravity-scaled cutoff (XPBD)**: our `2.0 * |g| * dt` vanishes (`0.0`) in zero-G billiards and shrinks to $\approx 0.027\,\text{m/s}$ once Chapter 03 enables 12 substeps ($h = \frac{1}{720}\,\text{s}$), preserving gentle settling bounces before locking dead still.

---

## Hands-On Experiments

1. **Billiard Stop Shot**: in the top lane of your `examples/balls.rs`, set the right ball's initial velocity to `Vec2::ZERO` at `(0.0, 3.0)` and fire the left `1 kg` ball dead-on from `(-4.0, 3.0)` at `(5.0, 0.0)` with `Restitution::PERFECT`. Verify that the cue ball freezes dead on impact while the target ball rockets away at `+5.0 m/s`!
2. **Off-Center $90^\circ$ Scattering**: keep the right ball stationary at `(0.0, 3.0)` and offset the incoming ball slightly upward to `(-4.0, 3.4)`. Classical mechanics proves two equal-mass frictionless elastic spheres colliding off-center scatter at an exact **$90^\circ$ right angle**—check it on screen!
3. **Trigger the Chapter 02 Crisis**: delete `.insert_resource(Gravity(Vec2::ZERO))` from `examples/balls.rs` and run again—within half a second, all six balls plummet off the bottom of the window into empty space!

In Chapter 02, we will add immovable `StaticBody` platforms and `BoxCollider` walls to `my_xpbd` and pour a continuous waterfall of colorful marbles down stepped shelves.
