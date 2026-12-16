# Static Boxes, AABBs & the Marble Pour

<!-- toc -->

![Stream of Marbles Pouring Down Angled Static Shelves](images/ch02-marble-pour.png)

If you ran Experiment 3 at the end of Chapter 01—deleting `.insert_resource(Gravity(Vec2::ZERO))` from `my_xpbd`'s `examples/balls.rs`—you saw our missing piece immediately: the instant `-9.81 m/s²` gravity turned back on, all six balls plummeted off the bottom of the window in half a second.

Building directly on top of the 175-line `my_xpbd` crate you just typed in Chapter 01, we will now add two new capabilities: **immovable static bodies (`StaticBody`)** and **axis-aligned rectangular colliders (`BoxCollider`)**.

### Chapter Build Roadmap

1. **Step 1 (Add `StaticBody` with $w = 0$ & `BoxCollider`)**: See why static walls use zero inverse mass ($w = 0$) instead of `Mass(f32::INFINITY)`, and add `StaticBody`, `BoxCollider`, and `StaticBoxBundle` to `my_xpbd/src/lib.rs`.
2. **Step 2 (Derive & Unpack `collide_circle_aabb` Line by Line)**: Derive both branches of circle-vs-box geometry—**exterior coordinate clamping** across all 8 outer face/corner regions, and **interior shallowest-face escape** when a fast ball's center tunnels inside a box. Unpack every single line and minus sign, then verify both branches with concrete hand-worked coordinates.
3. **Step 3 (Wire into One Unified Velocity Solver & Code the Marble Pour)**: Connect `solve_pos_static_boxes` into `NewtonPlugin`, upgrade `solve_vel` so one system handles both ball-ball and ball-wall bounces, and hand-type `examples/marble_pour.rs` pouring 180 colorful marbles down stepped shelves into a catch basin!
4. **Step 4 (Collision Dispatch Recap & How Production Engines Do It)**: Review how our dual narrowphase passes feed one unified `solve_vel` and map onto `bevy_newton`, then explore `Dynamic` / `Static` / `Kinematic` elevators, the Collider Shape Zoo, the notorious Tile-Seam Ghost Collision bug, and 3-tier Continuous Collision Detection (CCD).

By the end of this chapter, your `my_xpbd/` directory tree grows to:

```text
my_xpbd/
├── Cargo.toml
├── src/
│   └── lib.rs                # <-- MODIFIED: adds StaticBody, BoxCollider, collide_circle_aabb & unified solve_vel
└── examples/
    ├── ball.rs               # (kept from Chapter 00)
    ├── balls.rs              # (kept from Chapter 01)
    └── marble_pour.rs        # <-- NEW: 180-marble waterfall pouring across staggered shelves into a U-basin
```

---

## Step 1: Why Static Walls Use Inverse Mass $w = 0$ Instead of `f32::INFINITY`

When asked to represent an immovable wall, almost everyone reaches first for `Mass(f32::INFINITY)` or a giant number like `Mass(1e12)`. Under IEEE-754 floating-point math, both choices lay traps:

- **`f32::INFINITY` breeds `NaN`s**: evaluating `f32::INFINITY * 0.0` (infinite mass times zero gravity) produces **`NaN`**, not `0.0`; two touching static walls evaluating `INFINITY / INFINITY` likewise detonate into **`NaN`**.
- **Giant `1e12` masses drift**: a `1e12 kg` floor still accelerates downward at `-9.81 m/s²` unless exempted from gravity, and `f32`'s 24-bit mantissa loses precision when adding $10^{12}$ and $1.0$, letting heavy platforms creep under sustained impacts.

Look back at `Mass::inv()` and the `w_a / (w_a + w_b)` inverse-mass weights we already typed in Chapter 01, and **our first cross-chapter design payoff drops right into our lap**! Because Chapter 01 weighted every position and velocity update by **inverse mass $w = 1 / m$** (with `Mass::inv()` returning `0.0` for non-positive mass) rather than dividing by `mass.0` inline, **defining static bodies by zero inverse mass ($w = 0$)** works inside our existing math with zero special-case branches:

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

Plug a dynamic marble ($w_a = 1 / m_a > 0$) against a static wall ($w_b = 0$):

$$
\frac{w_a}{w_a + 0} = 1, \qquad \frac{0}{w_a + 0} = 0
$$

Dynamic Ball $A$ automatically takes **$100\%$** of the pushout ($\Delta \mathbf{p}_a = -d\mathbf{n}$) and $100\%$ of the restitution velocity reflection, while Static Wall $B$ moves by an **exact `0.0`**!

Better yet, an immovable wall never needs `PrevPos`, `Vel`, or `PreSolveVel` components—we simply mark it with `StaticBody` and **keep `Restitution`** so a rubber bumper (`Restitution(0.8)`) bounces harder than a deadened floor (`Restitution::ZERO`).

Open `my_xpbd/src/lib.rs` from Chapter 01 and add `Mass::STATIC`, `StaticBody`, `BoxCollider` (storing full width `size.x` and full height `size.y`), and `StaticBoxBundle` in their natural positions:

**📄 File: `my_xpbd/src/lib.rs` (replace `impl Mass` to add `Mass::STATIC`)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Mass" -->
```rust
impl Mass {
    pub const STATIC: Self = Self(0.0); // <-- NEW: static mass constant; inv() returns 0.0

    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (insert `StaticBody` right below `impl Default for Mass`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// <-- NEW: marker for immovable static bodies (skipped by integration, effective w = 0)
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct StaticBody;
```

**📄 File: `my_xpbd/src/lib.rs` (insert `BoxCollider` right below `impl Default for CircleCollider`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for CircleCollider" -->
```rust
/// <-- NEW: axis-aligned rectangular collider (`size.x` = full width, `size.y` = full height, in m)
#[derive(Component, Debug, Clone, Copy)]
pub struct BoxCollider {
    pub size: Vec2,
}

impl BoxCollider {
    pub const fn new(width: f32, height: f32) -> Self {
        Self {
            size: Vec2::new(width, height),
        }
    }

    pub const fn from_size(size: Vec2) -> Self {
        Self { size }
    }

    /// Half-width and half-height `(width / 2, height / 2)`
    pub fn half_extents(self) -> Vec2 {
        self.size * 0.5
    }
}

impl Default for BoxCollider {
    fn default() -> Self {
        Self { size: Vec2::ONE }
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (insert `StaticBoxBundle` right below `impl ParticleBundle`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl ParticleBundle" check="compile" -->
```rust
/// <-- NEW: static box bundle (position, collider, and restitution—zero velocity components!)
#[derive(Bundle, Default)]
pub struct StaticBoxBundle {
    pub marker: StaticBody,
    pub pos: Pos,
    pub collider: BoxCollider,
    pub restitution: Restitution,
}
```

---

## Step 2: Deriving & Unpacking `collide_circle_aabb` Line by Line

Now let's solve the core geometry problem: given Circle $A$ (center $\mathbf{p}_{\text{circle}}$, radius $r$) and axis-aligned Box $B$ (center $\mathbf{p}_{\text{box}}$, full dimensions `box_size`), how do we detect overlap and compute the **`A -> B` unit normal $\mathbf{n}$** and **penetration depth $d$**?

First, shift the coordinate origin to the box's center to get the circle center in **box-local coordinates** $\mathbf{c}$ alongside the box's **half-extents** $\mathbf{h} = (h_x, h_y)$:

$$
\mathbf{h} = \frac{1}{2}\text{box\_size}, \qquad \mathbf{c} = \mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}
$$

No matter where the box sits in the world, inside local coordinates it is always centered at $(0, 0)$ spanning $[-h_x, +h_x] \times [-h_y, +h_y]$. (**Bookmark this single offset line $\mathbf{c} = \mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}$!** In Chapter 02 we intentionally shield away rotation so every box stays axis-aligned at $0^\circ$; when Chapter 05 introduces 2D orientation, rotating this one offset vector into the box's local frame before `clamp`—and rotating the normal back out afterward—will upgrade `collide_circle_aabb` to tilted boxes without changing a single line of our clamping or shallowest-face math!)

From here, **we must handle two distinct geometric regimes**—coding only the first regime is the single most common bug in beginner 2D physics engines!

![Circle-AABB Exterior Clamping vs. Interior Shallowest-Face Pushout](images/svg/circle-aabb-clamp.svg)

### Regime 1: Circle Center Outside the Box — One `clamp` Covers All 4 Faces & 4 Corners

When $\mathbf{c} = (c_x, c_y)$ lies outside $[-h_x, +h_x] \times [-h_y, +h_y]$, the circle touches the box if and only if the **closest point $\mathbf{q}$ on the rectangle** sits within distance $r$ of $\mathbf{c}$.

You do not need eight `if-else` branches for four edges and four corners! Because squared distance $(c_x - q_x)^2 + (c_y - q_y)^2$ splits into independent $x$ and $y$ sums, clamping each coordinate independently to $[-h_x, +h_x]$ and $[-h_y, +h_y]$ finds $\mathbf{q}$ across all 8 exterior regions in one line:

$$
\mathbf{q} = \operatorname{clamp}(\mathbf{c}, -\mathbf{h}, +\mathbf{h}) = \Big(\operatorname{clamp}(c_x, -h_x, +h_x),\; \operatorname{clamp}(c_y, -h_y, +h_y)\Big)
$$

Trace how that single expression adapts automatically:

- **Directly above the top edge** ($|c_x| \le h_x, c_y > h_y$): $c_x$ is untouched ($q_x = c_x$) while $c_y$ clamps to $h_y$. Offset $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0, c_y - h_y)$ points straight up along $+Y$!
- **Diagonally past the top-right corner** ($c_x > h_x, c_y > h_y$): both coordinates clamp, pinning $\mathbf{q} = (h_x, h_y)$ right onto the corner vertex! Offset $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ radiates smoothly outward from the corner so marbles roll cleanly around shelf tips.

![Nine Voronoi Regions Around an AABB: Orthogonal Face Normals vs. Radial Corner Clamping](images/svg/circle-outside-voronoi-regions.svg)

Check squared length $\|\boldsymbol{\delta}\|^2$ of $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$:

- If $\|\boldsymbol{\delta}\|^2 \ge r^2$: separated, return `None`.
- If $0 < \|\boldsymbol{\delta}\|^2 < r^2$: overlapping by $d = r - \|\boldsymbol{\delta}\|$. **Watch the normal sign!** Since $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ points from the box outward to the circle ($B \to A$), our **Circle $A \to$ Box $B$** normal negates it:

$$
\mathbf{n} = -\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|}
$$

### Regime 2: Circle Center Inside the Box — Shallowest-Face Escape

```admonish warning title="Why Naive Clamping Fails When a Circle Center Tunnels Inside a Box"
Suppose a fast-falling marble hits a thin shelf and `integrate` steps its center $\mathbf{c}$ right inside $[-h_x, +h_x] \times [-h_y, +h_y]$!

Because $\mathbf{c}$ is already inside those bounds, `local_c.clamp(-half, half)` returns `clamped == local_c` unchanged! Then `delta = local_c - clamped = (0.0, 0.0)` and `dist = 0.0`. Dividing `delta / dist` produces `NaN`, while treating `dist == 0` as "no push" traps the marble inside the shelf forever!
```

Whenever `dist_sq <= 1e-12` (`clamped == local_c`), we eject the circle across whichever of the four walls is closest to $\mathbf{c}$:

1. Measure clearance from $\mathbf{c}$ to the nearest vertical wall ($\pm h_x$) and nearest horizontal wall ($\pm h_y$):

$$
d_x = h_x - |c_x| \ge 0, \qquad d_y = h_y - |c_y| \ge 0
$$

2. Pick the smaller clearance (`dx < dy` vs. `dy <= dx`). Suppose $d_y \le d_x$ (closer to top or bottom): set outward sign `out_y = +1.0` if $c_y \ge 0$ (exit out top) or `-1.0` if $c_y < 0$ (exit out bottom).
3. **Why is penetration depth `r + dy` (addition) instead of `r - dist` (subtraction)?**
   Because the circle center is currently $d_y$ meters *inside* the wall! Shifting by $d_y$ only brings the circle's *center* up to the wall surface (leaving half the circle still buried); we must shift by **an extra full radius $r$** ($d = r + d_y$) so the circle's outer rim clears the surface completely! And since outward escape is `(0.0, out_y)`, the $A \to B$ normal pointing inward is `(0.0, -out_y)`.

![Deep-Tunneling Interior Rescue: Comparing Four Face Clearances to Select the Shallowest Exit](images/svg/circle-inside-shallowest-rescue.svg)

### Typing `collide_circle_aabb` into `src/lib.rs`

Insert `collide_circle_aabb` into `my_xpbd/src/lib.rs` right below `pub struct Contacts`, matching every line we just unpacked:

**📄 File: `my_xpbd/src/lib.rs` (insert `collide_circle_aabb` right below `pub struct Contacts`)**
<!-- @step file="src/lib.rs" action="insert_after_item" item="struct Contacts" check="compile" -->
```rust
/// Narrowphase Circle (Body A) vs. axis-aligned Box (Body B).
/// Returns `Some((normal, penetration))` with `normal` pointing Circle A -> Box B.
pub fn collide_circle_aabb(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_size: Vec2,
) -> Option<(Vec2, f32)> {
    let half = box_size * 0.5;
    let local_c = circle_pos - box_pos;
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    if dist_sq > 1e-12 {
        // Branch 1: circle center is outside the box
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        // `delta` points Box -> Circle (B -> A), so negate for A -> B normal
        Some((-delta / dist, circle_radius - dist))
    } else {
        // Branch 2: circle center is inside the box (`clamped == local_c`); exit via shallowest face
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            // Closer to left/right wall; `out_x` is outward direction (+1 right, -1 left)
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            // A -> B normal points opposite to outward push; total depth = radius + dx
            Some((Vec2::new(-out_x, 0.0), circle_radius + dx))
        } else {
            // Closer to top/bottom wall; `out_y` is outward direction (+1 up, -1 down)
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            Some((Vec2::new(0.0, -out_y), circle_radius + dy))
        }
    }
}
```

### Tracing Both Branches with Concrete Numbers

Place a static `size = (4.0, 2.0)` platform at $\mathbf{p}_{\text{box}} = (0, 0)$ ($\mathbf{h} = (2.0, 1.0)$) against a $r = 0.50\,\text{m}$ marble:

- **Case A (Exterior Corner Hit)**: marble center at $\mathbf{c} = (2.18, 1.24)$.
  1. `clamp` pins $\mathbf{q} = (2.00, 1.00)$ onto the top-right corner; $\boldsymbol{\delta} = (0.18, 0.24)$.
  2. $\|\boldsymbol{\delta}\| = \sqrt{0.18^2 + 0.24^2} = \sqrt{0.09} = 0.30\,\text{m} < 0.50\,\text{m}$ ($3:4:5$ triangle!).
  3. Depth $d = 0.50 - 0.30 = 0.20\,\text{m}$, normal $\mathbf{n} = -(0.18, 0.24)/0.30 = (-0.60, -0.80)$.
  4. Push marble out: `pos_a -= n * d` $= (2.18, 1.24) + 0.20(0.60, 0.80) = (2.30, 1.40)$, sitting $\sqrt{0.30^2 + 0.40^2} = 0.50\,\text{m}$ from corner $(2.00, 1.00)$!
- **Case B (Deep Tunneling Inside Box)**: fast marble center lands inside at $\mathbf{c} = (1.20, 0.70)$.
  1. `clamped == (1.20, 0.70) => dist_sq == 0.0 <= 1e-12` (Branch 2!).
  2. Clearances: $d_x = 2.00 - 1.20 = 0.80\,\text{m}$ (right wall), $d_y = 1.00 - 0.70 = 0.30\,\text{m}$ (top wall).
  3. Since $d_y < d_x$, eject out top (`out_y = +1.0`): $\mathbf{n} = (0.0, -1.0)$, total depth $d = 0.50 + 0.30 = 0.80\,\text{m}$.
  4. Push marble out: `pos_a -= (0.0, -1.0) * 0.80` $= (1.20, 1.50)$—bottom rim $1.50 - 0.50 = 1.00\,\text{m}$ flush on top of the platform!

![Coordinate-Grid Walkthrough of Case A (3:4:5 Corner Clamp) and Case B (Interior Shallowest-Face Escape)](images/svg/ch02-worked-corner-and-inside-rescue.svg)

---

## Step 3: Wiring One Unified Velocity Solver & Coding the Marble Pour

Our narrowphase function `collide_circle_aabb` now computes exact normals and depths, yet wiring it straight into Chapter 01's schedule would hit two immediate snags: first, Chapter 01's `solve_pos` called `contacts.0.clear()` internally, so running a second position solver right after it would wipe out the first solver's contacts; second, Chapter 01's `solve_vel` queried `(&mut Vel, &PreSolveVel, &Mass, &Restitution)` directly—because `StaticBoxBundle` omits velocity and mass components, `get_many_mut` would fail and skip every wall bounce!

Three small, clean upgrades in `my_xpbd/src/lib.rs` resolve both snags at once:

1. **Add `Without<StaticBody>` to dynamic queries** (`integrate`, `update_vel`, `solve_pos_balls`) so static entities are never integrated as particles.
2. **Pull `contacts.0.clear()` into a dedicated `clear_contacts` system** right before `solve_pos_balls` and `solve_pos_static_boxes`, so both narrowphase passes append `(entity_a, entity_b, n)` records into one shared `Contacts` list.
3. **Wrap `Option<...>` & `Has<StaticBody>` so one unified `solve_vel` handles both ball-ball and ball-wall bounces!**
   Instead of duplicating a separate `StaticContacts` resource and `solve_vel_statics` function (as in [Johan Helsing's 2022 Part 2 tutorial](https://johanhelsing.studio/posts/physics-02-static-boxes)), wrap `Vel` and `Mass` in `Option<...>` and query `Has<StaticBody>`: whenever an entity has `StaticBody`, its inverse mass is `0.0` and its velocity defaults to `Vec2::ZERO`. The exact same impulse formula handles both dynamic and static collisions!

Update the systems and `NewtonPlugin` in `my_xpbd/src/lib.rs` item by item (`sync_transforms` stays unchanged; every iterative change from Chapter 01 is marked with `<-- NEW`):

**📄 File: `my_xpbd/src/lib.rs` (replace `fn integrate` to add the `Without<StaticBody>` filter)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn integrate" -->
```rust
fn integrate(
    mut query: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass),
        Without<StaticBody>, // <-- NEW: skip immovable static bodies
    >,
    gravity: Res<Gravity>,
) {
    for (mut pos, mut prev_pos, mut vel, mut pre_solve_vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * DELTA_TIME;
        pos.0 += vel.0 * DELTA_TIME;
        pre_solve_vel.0 = vel.0;
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `fn solve_pos` with `clear_contacts`, `solve_pos_balls`, and `solve_pos_static_boxes`)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn solve_pos" -->
```rust
/// <-- NEW: clear Contacts once per tick before both position solvers append to it
fn clear_contacts(mut contacts: ResMut<Contacts>) {
    contacts.0.clear();
}

/// Position Solve A: dynamic ball vs. dynamic ball (renamed from solve_pos + Without<StaticBody>)
fn solve_pos_balls(
    mut query: Query<(Entity, &mut Pos, &CircleCollider, &Mass), Without<StaticBody>>, // <-- NEW filter
    mut contacts: ResMut<Contacts>,
) {
    // (Inner circle-circle check & pushout unchanged from Ch 01 — click 👁️ to expand)
    # let mut iter = query.iter_combinations_mut();
    # while let Some(
    #     [(entity_a, mut pos_a, circle_a, mass_a), (entity_b, mut pos_b, circle_b, mass_b)],
    # ) = iter.fetch_next()
    # {
    #     let w_a = mass_a.inv();
    #     let w_b = mass_b.inv();
    #     let w_sum = w_a + w_b;
    #     if w_sum <= 0.0 {
    #         continue;
    #     }
    #
    #     let ab = pos_b.0 - pos_a.0;
    #     let combined_radius = circle_a.radius + circle_b.radius;
    #     let dist_sq = ab.length_squared();
    #     if dist_sq >= combined_radius * combined_radius {
    #         continue;
    #     }
    #
    #     let (n, depth) = if dist_sq > 1e-12 {
    #         let dist = dist_sq.sqrt();
    #         (ab / dist, combined_radius - dist)
    #     } else {
    #         (Vec2::Y, combined_radius)
    #     };
    #
    #     let delta_lambda_n = depth / w_sum;
    #     pos_a.0 -= n * (w_a * delta_lambda_n);
    #     pos_b.0 += n * (w_b * delta_lambda_n);
    #     contacts.0.push((entity_a, entity_b, n));
    # }
}

/// <-- NEW Position Solve B: dynamic ball (A) vs. static box (B, w_b = 0)
fn solve_pos_static_boxes(
    mut balls: Query<(Entity, &mut Pos, &CircleCollider, &Mass), Without<StaticBody>>,
    boxes: Query<(Entity, &Pos, &BoxCollider), With<StaticBody>>,
    mut contacts: ResMut<Contacts>,
) {
    for (entity_a, mut pos_a, circle_a, mass_a) in &mut balls {
        if mass_a.inv() == 0.0 {
            continue;
        }
        for (entity_b, pos_b, box_b) in &boxes {
            if let Some((n, depth)) =
                collide_circle_aabb(pos_a.0, circle_a.radius, pos_b.0, box_b.size)
            {
                // Static box has w_b = 0, so Ball A absorbs 100% of pushout `-n * depth`
                pos_a.0 -= n * depth;
                contacts.0.push((entity_a, entity_b, n));
            }
        }
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `fn update_vel` to add `Without<StaticBody>`)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn update_vel" -->
```rust
// <-- NEW: add Without<StaticBody> filter to query
fn update_vel(mut query: Query<(&Pos, &PrevPos, &mut Vel, &Mass), Without<StaticBody>>) {
    for (pos, prev_pos, mut vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) / DELTA_TIME;
    }
}
```

**📄 File: `my_xpbd/src/lib.rs` (replace `fn solve_vel` with our unified `Option` + `Has<StaticBody>` solver)**
<!-- @step file="src/lib.rs" action="replace_item" item="fn solve_vel" -->
```rust
/// Unified velocity solver: handles both ball-ball and ball-static-box restitution!
#[allow(clippy::type_complexity)]
fn solve_vel(
    mut query: Query<(
        Option<&mut Vel>,     // <-- NEW: static boxes omit Vel, wrapped in Option
        Option<&PreSolveVel>, // <-- NEW
        Option<&Mass>,        // <-- NEW
        Option<&Restitution>, // <-- NEW
        Has<StaticBody>,      // <-- NEW: true when entity is static (w = 0)
    )>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME;

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([mut a, mut b]) = query.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        // Any entity carrying `StaticBody` has inverse mass 0.0
        let w_a = if a.4 { 0.0 } else { a.2.map_or(0.0, |m| m.inv()) };
        let w_b = if b.4 { 0.0 } else { b.2.map_or(0.0, |m| m.inv()) };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        // Static entities omit `Vel` / `PreSolveVel`, defaulting cleanly to Vec2::ZERO
        let vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
        let pre_vel_b = b.1.map_or(vel_b, |v| v.0);

        let pre_normal_vel = (pre_vel_a - pre_vel_b).dot(n);
        let normal_vel = (vel_a - vel_b).dot(n);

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

**📄 File: `my_xpbd/src/lib.rs` (replace `impl Plugin for NewtonPlugin` at the bottom of the file)**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(
                FixedUpdate,
                (
                    integrate,
                    clear_contacts,         // <-- NEW
                    solve_pos_balls,        // <-- NEW (renamed from solve_pos)
                    solve_pos_static_boxes, // <-- NEW
                    update_vel,
                    solve_vel,
                    sync_transforms,
                )
                    .chain(),
            );
    }
}
```

Notice why `solve_pos_static_boxes` can use a simple nested `for` loop instead of `iter_combinations_mut()`: `Without<StaticBody>` on `balls` and `With<StaticBody>` on `boxes` prove to [Bevy](https://bevyengine.org/)'s scheduler that those two queries are **100% disjoint**!

### Hand-Coding the Marble Pour Demo (`examples/marble_pour.rs`)

Create `my_xpbd/examples/marble_pour.rs`: build a U-shaped catch basin below three staggered shelves, include a 5-line deterministic LCG helper `next_unit_f32` (zero external `rand` dependency!), and pour a colorful marble every `0.07` seconds (camera and off-screen cleanup boilerplate are collapsed—click `👁️` to expand the full file):

**📄 File: `my_xpbd/examples/marble_pour.rs` (create new Marble Pour demo file)**
<!-- @step file="examples/marble_pour.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

#[derive(Resource)]
struct MarbleSpawner {
    timer: Timer,
    rng_state: u64,
    palette: Vec<Handle<ColorMaterial>>,
    mesh: Handle<Mesh>,
    radius: f32,
}

/// Tiny deterministic LCG returning floats in [0.0, 1.0) with zero external crate dependencies
fn next_unit_f32(state: &mut u64) -> f32 {
    *state = state
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    ((*state >> 40) as u32) as f32 / ((1u32 << 24) as f32)
}

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .add_systems(Update, (pour_marbles, despawn_fallen_marbles))
        .run();
}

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
    let shelf_mat = materials.add(Color::srgb(0.24, 0.30, 0.40));
    // U-shaped catch basin (floor + side walls) + three staggered horizontal shelves
    let static_boxes = [
        (Vec2::new(0.0, -5.2), Vec2::new(14.0, 0.8)),
        (Vec2::new(-6.8, -1.8), Vec2::new(0.7, 7.6)),
        (Vec2::new(6.8, -1.8), Vec2::new(0.7, 7.6)),
        (Vec2::new(-2.4, 2.2), Vec2::new(5.5, 0.45)),
        (Vec2::new(2.4, -0.4), Vec2::new(5.5, 0.45)),
        (Vec2::new(-2.0, -2.7), Vec2::new(4.8, 0.45)),
    ];

    for (pos, size) in static_boxes {
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(shelf_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            StaticBoxBundle {
                pos: Pos(pos),
                collider: BoxCollider::from_size(size),
                restitution: Restitution(0.45),
                ..default()
            },
        ));
    }

    let radius = 0.22;
    let palette = vec![
        materials.add(Color::srgb(0.22, 0.80, 0.96)),
        materials.add(Color::srgb(0.98, 0.65, 0.24)),
        materials.add(Color::srgb(0.96, 0.40, 0.50)),
        materials.add(Color::srgb(0.36, 0.90, 0.66)),
    ];

    commands.insert_resource(MarbleSpawner {
        timer: Timer::from_seconds(0.07, TimerMode::Repeating),
        rng_state: 0xBEEF_CAFE_1234_5678,
        palette,
        mesh: meshes.add(Circle::new(radius)),
        radius,
    });
}

fn pour_marbles(
    mut commands: Commands,
    time: Res<Time>,
    mut spawner: ResMut<MarbleSpawner>,
    marbles: Query<Entity, (With<Pos>, Without<StaticBody>)>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || marbles.iter().count() >= 180 {
        return;
    }

    let rx = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let ry = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let color_idx =
        (next_unit_f32(&mut spawner.rng_state) * spawner.palette.len() as f32) as usize
            % spawner.palette.len();

    let pos = Vec2::new(-3.6 + rx * 0.8, 5.4 + ry * 0.3);
    let vel = Vec2::new(2.2 + rx * 0.8, -0.5);

    commands.spawn((
        Mesh2d(spawner.mesh.clone()),
        MeshMaterial2d(spawner.palette[color_idx].clone()),
        Transform::from_translation(pos.extend(0.0)),
        ParticleBundle {
            collider: CircleCollider::new(spawner.radius),
            restitution: Restitution(0.45),
            ..ParticleBundle::new_with_pos_and_vel(pos, vel)
        },
    ));
}
#
# fn despawn_fallen_marbles(
#     mut commands: Commands,
#     query: Query<(Entity, &Pos), Without<StaticBody>>,
# ) {
#     for (entity, pos) in &query {
#         if pos.0.y < -15.0 {
#             commands.entity(entity).despawn();
#         }
#     }
# }
```

Launch your hand-typed Marble Pour right now:

```bash
cargo run --release --example marble_pour
```

Watch the stream bounce across the staggered shelves, roll smoothly around shelf corners via `clamp`, and cascade into the catch basin!

---

## Step 4: Collision Dispatch Recap & Mapping to `bevy_newton`

Look at how cleanly our Chapter 02 collision pipeline fits together: two specialized position passes (`solve_pos_balls` and the two-branch `solve_pos_static_boxes`) feed one shared `Contacts(Entity, Entity, n)` buffer consumed by **one unified inverse-mass `solve_vel`**:

```mermaid
flowchart LR
    Clear["clear_contacts<br/>Reset contact buffer"] --> Balls["solve_pos_balls<br/>Dynamic Ball vs. Ball<br/>Weight by w_a / (w_a + w_b)"]
    Clear --> Boxes{"solve_pos_static_boxes<br/>collide_circle_aabb<br/>local_c = circle - box"}
    Boxes -- "dist_sq > 1e-12" --> Ext["Exterior clamp branch<br/>4 faces / 4 corners<br/>d = r - dist"]
    Boxes -- "dist_sq <= 1e-12" --> Int["Interior escape branch<br/>Compare dx vs. dy<br/>d = r + min(dx, dy)"]
    Balls & Ext & Int --> CList["Contacts(A, B, n)<br/>update_vel → Unified solve_vel<br/>(Has&lt;StaticBody&gt; ⇒ w = 0)"]
```

````admonish note title="Complete Chapter Code & Verification"
- **Finished standalone crate for this chapter**: [**`chapters/ch02_static_boxes`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch02_static_boxes) (containing the complete [`src/lib.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch02_static_boxes/src/lib.rs) and [`examples/marble_pour.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch02_static_boxes/examples/marble_pour.rs) you just typed).
- **Automated build-along replay & interior-rescue check**: from the companion [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) repository root, replay Chapters 00–02 step by step and run headless static-box rebound and deep-interior shallowest-face escape assertions (or launch the tilted-shelf companion showcase `part2_static_boxes`):

```bash
python3 book/scripts/verify_chapters.py --from 0 --upto 2
cargo run --release --example part2_static_boxes
```

In `bevy_newton`, our routines map directly onto `src/components.rs` (`StaticBody`, `BoxCollider`, `Mass::STATIC`), `src/collision.rs` (combining the exact `clamp` and `dx / dy` shallowest-face rescue you just typed with unified shape dispatch from Chapter 04 and tilted-shelf local rotation from Chapter 05), and `src/solver.rs` (unified inverse-mass position and velocity solvers).
````

---

## How Production Engines Do It: Body Archetypes, Shape Zoos, Ghost Seams & CCD

### 1. The Unified Table Behind `Dynamic`, `Static`, and `Kinematic` Bodies

Open [Unity](https://unity.com/), [Unreal Engine](https://www.unrealengine.com/), [Godot](https://godotengine.org/), [`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/), or [`Jolt Physics`](https://github.com/jrouwe/JoltPhysics) and every rigid-body inspector offers the exact same three choices—all driven underneath by **inverse mass $w$** and **velocity authority**:

| Archetype | Inverse Mass $w = 1/m$ | Velocity $\mathbf{v}$ Source | Everyday Examples | Engine-Level Optimizations |
| :--- | :--- | :--- | :--- | :--- |
| **Dynamic** | $w > 0$ (finite mass) | Integrated from forces & deflected by contacts | Marbles, crates, ragdolls, debris | Grouped into sleeping islands once kinetic energy settles |
| **Static** | $w = 0$ (infinite mass) | Permanently $\mathbf{0}$, never integrated | Floors, walls, level terrain | Stored in a separate static BVH tree that never rebuilds per tick |
| **Kinematic** | $w = 0$ (infinite mass) | Driven directly by animation or gameplay script $\mathbf{v}_{\text{kin}}(t)$ | Moving elevators, train platforms, rotating doors | One-way "unstoppable mover": pushes dynamic bodies, never pushed back |

Look at **Kinematic Bodies**: an elevator rising at $+2.0\,\text{m/s}$ under a $500\,\text{kg}$ iron crate simply combines $w_{\text{elevator}} = 0$ (exempt from gravity, zero recoil) with scripted `pos += vel_kin * dt`. Inside the exact `solve_vel` loop we just typed, the elevator's own velocity never budges, while `pre_vel_a - pre_vel_b` transfers the full $+2.0\,\text{m/s}$ upward lift straight to the crate!

### 2. The Collider Shape Zoo & the Famous Tile-Seam "Ghost Collision" Bug

Commercial engines ([`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/) / [`Parry`](https://parry.rs/), [`Jolt`](https://github.com/jrouwe/JoltPhysics), [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX)) offer six standard collider shapes ordered from cheapest to heaviest:

1. **Sphere / Circle**: center + radius; rotation-invariant, fastest test possible.
2. **Capsule**: a line segment inflated by radius $r$ (rectangle + two semicircles in 2D; cylinder + two hemispheres in 3D)—nearly as fast as a circle with zero sharp corners.
3. **Box (AABB / OBB)**: center + half-extents (+ orientation), ideal for crates, walls, and beams.
4. **Convex Polygon / Convex Hull**: dent-free closed polygon (`8–64` vertices) for boulders and hulls.
5. **Heightfield & Static TriMesh / Chain**: thousands of connected triangles forming static terrain (engines forbid zero-thickness hollow raw `TriMesh`es on `Dynamic` bodies because once pierced, "inside" vs. "outside" is undefined!).
6. **Signed Distance Fields (SDF)**: returns signed distance $d(\mathbf{x})$ to the nearest surface (positive outside, negative inside, gradient $\nabla d = \mathbf{n}$)—our `collide_circle_aabb` literally evaluates the **exact 2D SDF of a rectangle**!

That shape hierarchy explains a famous 2D platformer headache—**the Tile-Seam Internal-Edge "Ghost Collision" Bug**:

Build a flat floor out of ten flush `1m × 1m` `StaticBox` tiles ($y = 1.0000\,\text{m}$) and slide a rectangular player `BoxCollider` across them under gravity. Every few tiles, **the player violently trips or dead-stops on an invisible seam!** Why? During `integrate`, gravity pulls the player down $0.2\,\text{mm}$ right as its leading bottom corner crosses $0.05\,\text{mm}$ into Tile $k+1$. Testing Tile $k+1$ first sees $0.05\,\text{mm}$ horizontal overlap $< 0.2\,\text{mm}$ vertical overlap—and our shallowest-axis rule fires a **horizontal `-X` wall normal** straight into the player's shins!

Production games cure internal-edge ghost collisions two ways:

- **Use a `Capsule` (or rounded bottom) for character controllers**: a rounded bottom meets tile corners from above so radial clamping points almost purely upward (`+Y`), gliding smoothly across seams;
- **Weld internal edges in the engine**: [`Box2D`](https://box2d.org/) uses `b2ChainShape` *ghost vertices*, [`Jolt`](https://github.com/jrouwe/JoltPhysics) runs `EnhancedInternalEdgeRemoval`, and [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX) plus [`Rapier`](https://rapier.rs/) (`TriMeshFlags::FIX_INTERNAL_EDGES`) mask internal mesh edges during cooking. When laying out flat floors, prefer one merged `StaticBox` slab over abutting micro-tiles!

![Dynamic, Static & Kinematic Body Archetypes and the Tile-Seam Ghost Collision Problem](images/svg/ch02-body-types-and-capsule-seams.svg)

### 3. "Bullet Through Paper" Discrete Tunneling & 3-Tier CCD Preview

Branch 2 rescues any fast ball whose center lands *inside* a box at the end of a step. What if a $0.02\,\text{m}$ rifle bullet flies at $300\,\text{m/s}$, jumping $5.0\,\text{m}$ per 60 Hz frame—$2.0\,\text{m}$ in front of a $0.2\,\text{m}$ door on Frame $k$ and $2.8\,\text{m}$ *behind* it on Frame $k+1$, touching nothing on either snapshot? Production engines fight **Discrete Tunneling** across three tiers:

1. **Collider Thickness + Substepping ([`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton), [`Avian`](https://github.com/Jondolf/avian), [`PhysX 5 TGS`](https://github.com/NVIDIA-Omniverse/PhysX))**: as Macklin et al. showed in [*Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf), splitting 60 Hz into 12 substeps ($h = \frac{1}{720}\,\text{s}$) in Chapter 03 shrinks per-step travel by $12\times$, curing tunneling for 99% of objects at near-zero complexity.
2. **Speculative Contacts ([`Box2D v3`](https://box2d.org/posts/2024/02/solver2d/), [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX), [Unity](https://unity.com/))**: inflate broadphase AABBs along velocity *before* moving and pre-insert a positive-gap ($C > 0$) braking constraint—parallel-friendly with no time rewinding.
3. **Swept Time-of-Impact (TOI) CCD ([`Rapier`](https://rapier.rs/), [`Jolt`](https://github.com/jrouwe/JoltPhysics), [`Bullet`](https://github.com/bulletphysics/bullet3), [`Box2D`](https://box2d.org/) bullets)**: sweep the moving circle from $\mathbf{p}_0$ to $\mathbf{p}_1$ into a spacetime capsule, solve for the exact first-touch fraction $t^* \in [0, 1]$, bounce at $t^*$, and simulate $1 - t^*$—exact even for Mach-speed bullets, enabled selectively via `ccd_enabled`.

---

## Hands-On Experiments: Spot the Chapter 03 Stacking Crisis Live!

1. **Stack a 10-ball vertical column at 60 Hz and watch the bottom balls squish and jitter!**
   Because your hand-typed `my_xpbd` still runs **1 single `1/60 s` step per frame** (no substeps yet!), look closely at the bottom-most row of marbles resting on the `marble_pour` floor—they visibly sink partway into the slate slab and boil with micro-jitter. To make the failure unmistakable, pause the spawner in `setup` and spawn a vertical column of 10 balls (`for i in 0..10`, radius `0.4 m`) at `Vec2::new(0.0, -4.3 + i as f32 * 0.85)` right above the floor: under the weight of 9 balls above them, **the bottom balls visibly squish into the floor and twitch uncontrollably**!
2. **Crank the cap to 300 marbles**: change `marbles.iter().count() >= 180` to `300` in `examples/marble_pour.rs` and watch the bottom compression and jitter grow even more dramatic under heavier stack weight.
3. **Find the 60 Hz thin-shelf tunneling threshold**: thin the top shelf from `0.45` down to `0.06` and fire marbles downward at `Vec2::new(1.5, -20.0)` inside `pour_marbles`. Watch fast marbles skip clean through the `0.06 m` slab in a single `16.67 ms` step!

Why does a single 60 Hz solver pass let five layers of marbles squash into the floor and boil—and how does slicing each frame into 12 substeps cure both stack squish and thin-shelf tunneling at once? Keep `my_xpbd` open and turn to Chapter 03!
