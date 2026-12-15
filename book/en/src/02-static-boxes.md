# Static Boxes, AABBs & the Marble Pour

<!-- toc -->

![Stream of Marbles Pouring Down Angled Static Shelves](images/ch02-marble-pour.png)

In Chapter 01 we muted gravity with `Gravity(Vec2::ZERO)` so our test balls would stay on a flat tabletop trajectory. Turn Earth gravity (`-9.81 m/s²`) back on, spawn fifty balls, and the window empties out in half a second—every single ball plummets off the bottom edge into the void.

To build an arena that holds bodies inside it, we need two new pieces:

1. **Immovable static bodies (`StaticBody`)**: floors, walls, and shelves that deflect incoming dynamic bodies without falling under gravity or recoiling by a single millimeter on impact.
2. **Flat rectangular colliders (`BoxCollider`)**: you can fake a floor for five minutes by parking a giant 100-meter circle below the screen, yet curved surfaces make terrible walls, ramps, and catch basins.

In this chapter we add both pieces, derive circle-vs-box collision geometry—including the notorious deep-tunneling trap when a fast circle center lands *inside* a box—and assemble the classic **Marble Pour** showcase.

---

## Why Represent Static Walls with Inverse Mass $w = 0$ Instead of `f32::INFINITY`?

When asked to model an immovable wall, almost everyone's first instinct is either `Mass(f32::INFINITY)` or a huge sentinel number like `Mass(1e12)`.

In IEEE-754 floating-point arithmetic, both shortcuts turn into bug factories:

- **`f32::INFINITY` breeds `NaN`s**: multiply infinite mass by zero gravity (`f32::INFINITY * 0.0`) and IEEE-754 hands you **`NaN`**. Worse, if two static walls overlap slightly at a corner, the mass ratio $\frac{m_b}{m_a + m_b}$ evaluates `INFINITY / INFINITY`—another instant **`NaN`** that wipes out entities silently.
- **"Really heavy" `1e12` floors drift and lose precision**: a `1e12 kg` floor integrated under gravity falls at the exact same $-9.81\,\text{m/s}^2$ as a `1 kg` marble! Even if you exempt it from gravity, single-precision `f32` carries only 24 bits of mantissa; adding $10^{12}$ and $1.0$ throws away low-order bits, letting heavy platforms creep downward under sustained bombardment.

Look back at the Chapter 01 projection formulas and a cleaner representation jumps right out: **never store infinite mass—set inverse mass directly to $w = 0$.**

Recall our two-body position and velocity updates:

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

$$
\mathbf{v}_a' = \mathbf{v}_a + \frac{w_a}{w_a + w_b} \Delta v_n \mathbf{n}, \qquad \mathbf{v}_b' = \mathbf{v}_b - \frac{w_b}{w_a + w_b} \Delta v_n \mathbf{n}
$$

Set Body $A$ to a dynamic marble ($w_a = 1 / m_a > 0$) and Body $B$ to a static wall ($w_b = 0$):

$$
\frac{w_a}{w_a + 0} = 1, \qquad \frac{0}{w_a + 0} = 0
$$

Three things fall into place immediately without a single special-case solver loop:

1. Dynamic Body $A$ automatically takes $100\%$ of the positional pushout ($\Delta \mathbf{p}_a = -d \mathbf{n}$) and $100\%$ of the restitution velocity jump ($\Delta \mathbf{v}_a = \Delta v_n \mathbf{n}$).
2. Static Body $B$ receives an exact `0.0` displacement and `0.0` velocity change—no `INFINITY`, no precision loss, zero creep.
3. Static-vs-static pairs have $w_a + w_b = 0$, so both broadphase pair collection and `solve_positions` skip them with a trivial `if inv_mass_a + inv_mass_b <= 0.0 { continue; }`.

```admonish tip title="Avoiding Combinatorial System Explosion"
In Part 2 of Johan Helsing's 2022 series, separating dynamic and static bodies into distinct `Contacts` and `StaticContacts` resources required five separate systems (`solve_pos`, `solve_pos_statics`, `solve_pos_static_boxes`, `solve_vel`, `solve_vel_statics`)—and adding dynamic boxes would have doubled that count again.

In `bevy_newton`, attaching `StaticBody` sets effective inverse mass and inverse inertia to `0.0`, excludes the entity from `integrate` and `update_velocities` via `Without<StaticBody>` (saving memory on `Vel`, `PrevPos`, and `PreSolveVel`), while still keeping `Restitution` and `Friction` via Required Components so rubber bumpers and deadened floors respond differently. One `solve_positions` and one `solve_velocities` handle every dynamic-dynamic and dynamic-static pair uniformly.
```

Here are `BoxCollider` and `StaticBody` in `src/components.rs`:

```rust
/// Rectangular box collider of full width `size.x` and full height `size.y` (in meters).
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct BoxCollider {
    pub size: Vec2,
}

impl BoxCollider {
    #[inline]
    pub const fn new(width: f32, height: f32) -> Self {
        Self {
            size: Vec2::new(width, height),
        }
    }

    #[inline]
    pub const fn from_size(size: Vec2) -> Self {
        Self { size }
    }

    #[inline]
    pub fn half_extents(self) -> Vec2 {
        self.size * 0.5
    }
}

/// Marker component for immovable static bodies (`w = 0`, `I⁻¹ = 0`).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(
    Transform,
    Visibility,
    Pos,
    Rot,
    Restitution,
    Friction,
    Compliance,
    Aabb
)]
pub struct StaticBody;
```

---

## The Three Universal Body Archetypes & the Collider Shape Zoo

Now that we have defined `StaticBody` via inverse mass $w = 0$, let's zoom out and demystify two universal menus you see in every commercial game engine.

### 1. Under the Hood of `Dynamic`, `Static`, and `Kinematic` Bodies

Open the rigid-body inspector in Unity, Unreal, Godot, `Box2D`, `Rapier`, or `Jolt Physics` and the very first dropdown always offers the same three radio buttons: **Dynamic**, **Static**, and **Kinematic**. Many developers memorize when to click each button without realizing that inside the solver, **all three archetypes drop out of one unified inverse-mass and velocity table**:

| Archetype | Inverse Mass $w = 1/m$ | Velocity $\mathbf{v}$ Source | Everyday Examples | Engine-Level Optimizations |
| :--- | :--- | :--- | :--- | :--- |
| **Dynamic** | $w > 0$ (finite mass) | Integrated from forces & deflected by contacts | Marbles, crates, ragdolls, debris | Grouped into sleeping islands once kinetic energy settles |
| **Static** | $w = 0$ (infinite mass) | Permanently $\mathbf{0}$, never integrated | Floors, walls, level terrain | Stored in a separate static BVH tree that never rebuilds per tick |
| **Kinematic** | $w = 0$ (infinite mass) | Driven directly by animation or gameplay script $\mathbf{v}_{\text{kin}}(t)$ | Moving elevators, train platforms, rotating doors | One-way "unstoppable mover": pushes dynamic bodies, never pushed back |

Look closely at the third row—**Kinematic Bodies**. Picture a rising elevator platform moving upward at a scripted $+2.0\,\text{m/s}$ when a $500\,\text{kg}$ iron crate drops onto it. You want the elevator to lift the crate cleanly at $+2.0\,\text{m/s}$ without sagging a single millimeter or drifting off its animated rail.

How do commercial engines pull that off without writing a separate elevator solver? **Give the elevator inverse mass $w_{\text{elevator}} = 0$ (immovable to contact impulses, exempt from gravity), while letting gameplay code set a nonzero velocity $\mathbf{v}_{\text{kin}} = (0, +2.0)$ and advance $\mathbf{p} \mathrel{+}= \mathbf{v}_{\text{kin}} h$!** Plug $w_b = 0$ and $\mathbf{v}_b = \mathbf{v}_{\text{kin}}$ into our Chapter 01 formulas: the elevator's own position and velocity shifts stay identically `0.0`, while relative contact velocity $\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{crate}} - \mathbf{v}_{\text{elevator}}$ automatically transfers the full $+2.0\,\text{m/s}$ upward lift to the crate! One inverse-mass equation powers all three body types across the entire industry.

### 2. The Collider Shape Zoo & the Famous Tile-Seam "Ghost Collision" Bug

Alongside those three body types, production engines (`Box2D`, `Rapier`'s geometry kernel `Parry`, `Jolt`, and `PhysX`) provide a standard **Collider Shape Zoo**, ordered from cheapest to heaviest:

1. **Sphere / Circle**: center + radius. Orientation-invariant and tested with a single squared-distance comparison—the fastest collider in existence.
2. **Capsule**: a line segment inflated by radius $r$ (a rectangle capped by two semicircles in 2D; a cylinder capped by two hemispheres in 3D). Almost as fast as a circle (point-to-segment distance $< r$) and completely free of sharp corners.
3. **Box (AABB / OBB)**: center + half-extents (+ orientation). Built for crates, bricks, walls, and beams.
4. **Convex Polygon / Convex Hull**: any dent-free closed polygon (typically capped at `8–64` vertices) for boulders, wedges, and vehicle hulls.
5. **Heightfield & Triangle Mesh / Polyline Chain**: thousands of connected triangles or segments forming static terrain. Almost every engine forbids attaching zero-thickness hollow raw `TriMesh`es to `Dynamic` bodies—once a thin skin tunnels past a vertex, there is no well-defined interior volume to tell which way pushes "out"!
6. **Signed Distance Fields (SDF)**: a grid or analytic function returning signed distance $d(\mathbf{x})$ to the nearest surface (positive outside, negative inside, with gradient $\nabla d$ pointing directly along the pushout normal). In fact, the Circle-vs-Box math we derive in the very next section is literally evaluating the **exact 2D Signed Distance Field of a rectangle**!

Knowing those shapes explains one of game development's most notorious rites of passage—**the Tile-Seam Internal-Edge "Ghost Collision" Bug**:

Suppose you build a completely flat hallway floor in a 2D platformer out of ten side-by-side `1m × 1m` `StaticBox` tiles whose top faces all sit at the exact same height $y = 1.0000\,\text{m}$, and slide a rectangular player `BoxCollider` horizontally across them under gravity. The floor is mathematically flat—so the box should glide straight across, right?

Run it, and every few tiles **your sliding box violently trips, pops into the air, or dead-stops against an invisible wall right on a flat seam!**

Zoom in $10{,}000\times$ on a single substep to see the culprit: during `integrate`, gravity pulls the sliding player box down by a microscopic $0.2\,\text{mm}$ ($y = 0.9998\,\text{m}$) at the exact tick its bottom-right corner crosses $0.05\,\text{mm}$ past the seam into Tile $k+1$. Whenever the solver visits Tile $k+1$ *before* Tile $k$ lifts the player back up, narrowphase compares the player's bottom-right corner against Tile $k+1$'s top-left corner: vertical overlap is $0.2\,\text{mm}$, horizontal overlap is $0.05\,\text{mm}$. Minimum-penetration resolution sees $0.05 < 0.2$ and fires a **horizontal `-X` wall normal** straight into the player's shins!

Commercial games and engines defeat internal-edge ghost collisions in two ways:

- **Use a `Capsule` (or rounded-bottom collider) for character controllers**: even across raw tile seams, a rounded capsule bottom meets Tile $k+1$'s corner from above, so radial corner clamping $(\mathbf{c} - \mathbf{q}) / \|\mathbf{c} - \mathbf{q}\|$ points almost straight up (`+Y`) instead of slamming horizontally into `-X`—gliding effortlessly over seams!
- **Weld internal edges inside the engine**: **`Box2D`** introduced `b2ChainShape` with *ghost vertices* (`prevVertex`, `nextVertex`) that suppress normals pointing into neighboring floor segments; **`Jolt Physics`** runs `EnhancedInternalEdgeRemoval`; and **`PhysX`** plus **`Rapier` (`Parry`'s `TriMeshFlags::FIX_INTERNAL_EDGES`)** precompute active-edge masks during mesh cooking. When laying out flat floors in `bevy_newton`, prefer a single merged `StaticBox` slab over dozens of abutting micro-tiles!

![Dynamic, Static & Kinematic Body Archetypes and the Tile-Seam Ghost Collision Problem](images/svg/ch02-body-types-and-capsule-seams.svg)

---

## Circle vs. Box Geometry: Exterior Clamping & Interior Escape

Now let's derive narrowphase collision detection between Circle $A$ (center $\mathbf{p}_{\text{circle}}$, radius $r$) and Box $B$ (center $\mathbf{p}_{\text{box}}$, half-extents $\mathbf{h} = (h_x, h_y) = \frac{1}{2}\text{size}$).

Start with one coordinate change that pays off immediately: transform the circle center into the **box's local coordinate frame**:

$$
\mathbf{c} = R_{\text{box}}^{-1}\big(\mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}\big)
$$

For an unrotated axis-aligned box (`Rot::ZERO`), $R_{\text{box}}^{-1}$ is the identity and $\mathbf{c} = \mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}$. Writing that single local-space transform up front means our static shelves can also tilt at $-14^\circ$ or $+14^\circ$ right away—because inside its own local frame, *every* box is an axis-aligned rectangle spanning $[-h_x, +h_x] \times [-h_y, +h_y]$!

That leaves one clean geometric problem in local coordinates: **given the solid rectangle $[-h_x, +h_x] \times [-h_y, +h_y]$ and a circle of radius $r$ centered at $\mathbf{c} = (c_x, c_y)$, test for overlap and compute contact point, penetration depth $d$, and normal $\mathbf{n}$.**

To get this right under all velocities, we must handle **two distinct geometric regimes**: when $\mathbf{c}$ lies *outside* the rectangle, and when $\mathbf{c}$ has tunneled *inside* the rectangle.

![Circle-AABB Exterior Clamping vs. Interior Shallowest-Face Pushout](images/svg/circle-aabb-clamp.svg)

### Regime 1: Circle Center Outside the Box — Coordinate Clamping

When $\mathbf{c}$ sits outside $[-h_x, +h_x] \times [-h_y, +h_y]$, the circle overlaps the box if and only if the distance from $\mathbf{c}$ to the **closest point $\mathbf{q}$ on the rectangle** is less than $r$.

How do we find the closest point $\mathbf{q} = (q_x, q_y)$ on an axis-aligned box to $\mathbf{c} = (c_x, c_y)$? You don't need eight `if-else` branches for four faces and four corners. Because squared Euclidean distance $(c_x - q_x)^2 + (c_y - q_y)^2$ separates cleanly into independent $x$ and $y$ terms, clamping each coordinate independently minimizes both terms at once:

$$
\mathbf{q} = \operatorname{clamp}(\mathbf{c}, -\mathbf{h}, +\mathbf{h}) = \Big(\operatorname{clamp}(c_x, -h_x, +h_x),\; \operatorname{clamp}(c_y, -h_y, +h_y)\Big)
$$

Watch how that one expression handles faces and corners automatically:

- **Facing a flat edge** (say above the top face, $|c_x| \le h_x$ and $c_y > h_y$): $c_x$ stays unchanged ($q_x = c_x$) while $c_y$ clamps to $q_y = h_y$. The offset $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0,\; c_y - h_y)$ points straight along $+Y$, perpendicular to the top face.
- **Outside a corner** (say diagonally past the top-right corner, $c_x > h_x$ and $c_y > h_y$): both axes clamp, pinning $\mathbf{q} = (h_x, h_y)$ right onto the corner vertex. Now $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (c_x - h_x,\; c_y - h_y)$ radiates smoothly from the corner toward the circle center, letting marbles roll cleanly around shelf tips without sudden normal snapping.

![Nine Voronoi Regions Around an AABB: Orthogonal Face Normals vs. Radial Corner Clamping](images/svg/circle-outside-voronoi-regions.svg)

Given $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$, check squared distance $\|\boldsymbol{\delta}\|^2$:

- If $\|\boldsymbol{\delta}\|^2 \ge r^2$, the circle clears the box—return `None`.
- If $0 < \|\boldsymbol{\delta}\|^2 < r^2$, let $\text{dist} = \|\boldsymbol{\delta}\|$. Penetration depth is:

$$
d = r - \|\boldsymbol{\delta}\|
$$

Watch the normal sign carefully! Our engine-wide rule says **`normal` points from Body $A$ (Circle) toward Body $B$ (Box)**. Because $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ points from the box's closest point *outward* to the circle center ($B \to A$), the $A \to B$ local normal is negated:

$$
\mathbf{n}_{\text{local}} = -\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|}
$$

When `solve_positions` applies `pos_circle -= inv_mass * d * normal`, the two minus signs cancel and push the circle outward along $+\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|}$.

### Regime 2: Deep Tunneling — Circle Center *Inside* the Box

```admonish warning title="The Classic Inside-Box Clamping Bug"
What happens when a fast-falling marble drops onto a thin shelf ($0.45\,\text{m}$ thick) and a single predicted step places its center $\mathbf{c}$ *inside* $[-h_x, +h_x] \times [-h_y, +h_y]$?

Inside the box, $\operatorname{clamp}(\mathbf{c}, -\mathbf{h}, +\mathbf{h})$ returns $\mathbf{q} = \mathbf{c}$ itself! Then $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0, 0)$ and $\|\boldsymbol{\delta}\| = 0$. If your narrowphase only implements Regime 1, dividing $\boldsymbol{\delta} / \|\boldsymbol{\delta}\|$ blows up with `NaN`, or an early `dist == 0` guard leaves the marble trapped inside the shelf forever!
```

Whenever $\|\boldsymbol{\delta}\|^2 \le 10^{-12}$ (the circle center lies inside or right on the box boundary), we escape via the **shallowest face**—the wall closest to $\mathbf{c}$:

Compute the distance from $\mathbf{c}$ to the nearest vertical wall ($\pm h_x$) and nearest horizontal wall ($\pm h_y$):

$$
d_x = h_x - |c_x| \ge 0, \qquad d_y = h_y - |c_y| \ge 0
$$

- **If $d_x < d_y$** (closer to the left or right vertical face): let $s_x = \operatorname{sign}(c_x)$ (`+1` if $c_x \ge 0$, else `-1`). To move the entire circle outside that vertical face, its center must travel $d_x$ to reach the face *plus* one full radius $r$:
  $$d = r + d_x, \qquad \mathbf{n}_{\text{local}} = (-s_x,\; 0), \qquad \mathbf{q}_{\text{local}} = (s_x h_x,\; c_y)$$
- **If $d_y \le d_x$** (closer to the top or bottom horizontal face—the standard case for thin horizontal shelves): let $s_y = \operatorname{sign}(c_y)$, and eject vertically:
  $$d = r + d_y, \qquad \mathbf{n}_{\text{local}} = (0,\; -s_y), \qquad \mathbf{q}_{\text{local}} = (c_x,\; s_y h_y)$$

![Deep-Tunneling Interior Rescue: Comparing Four Face Clearances to Select the Shallowest Exit](images/svg/circle-inside-shallowest-rescue.svg)

Finally, rotate `local_normal` and `local_point` back to world space via `box_rot` to obtain $\mathbf{n} = R_{\text{box}}\mathbf{n}_{\text{local}}$ and the box surface point $\mathbf{p}_{\text{box, surf}} = \mathbf{p}_{\text{box}} + R_{\text{box}}\mathbf{q}_{\text{local}}$, and place the manifold contact point at the midpoint between Circle $A$'s surface ($\mathbf{p}_{\text{box, surf}} + d\mathbf{n}$) and Box $B$'s surface: $\mathbf{p}_{\text{contact}} = \mathbf{p}_{\text{box, surf}} + \frac{1}{2}d\mathbf{n}$. Here is the complete implementation in `src/collision.rs`:

```rust
/// Narrowphase Circle (Body A) vs. Oriented Box (Body B) collision test.
///
/// Handles **both**:
/// 1. Circle center *outside* the box (clamping to `[-half, +half]` in box-local space), and
/// 2. Circle center *inside* the box (deep tunneling: projecting out of the shallowest face).
///
/// Returned `normal` points from Circle (Body A) toward Box (Body B).
pub fn collide_circle_box(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_rot: Rot,
    box_size: Vec2,
) -> Option<ContactManifold> {
    let half = box_size * 0.5;
    let local_c = box_rot.inv().rotate_vec(circle_pos - box_pos);
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    let (local_normal, penetration, local_point) = if dist_sq > 1e-12 {
        // Circle center is outside the box.
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        // `delta` points from box closest point to circle center, so A -> B normal is `-delta / dist`.
        (-delta / dist, circle_radius - dist, clamped)
    } else {
        // Circle center is inside (or exactly on the boundary of) the box: push out via shallowest axis.
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            (
                Vec2::new(-out_x, 0.0),
                circle_radius + dx,
                Vec2::new(out_x * half.x, local_c.y),
            )
        } else {
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            (
                Vec2::new(0.0, -out_y),
                circle_radius + dy,
                Vec2::new(local_c.x, out_y * half.y),
            )
        }
    };

    let normal = box_rot.rotate_vec(local_normal);
    let box_surface_point = box_pos + box_rot.rotate_vec(local_point);
    // Midpoint between Circle A's surface (`box_surface_point + d * n`) and Box B's surface.
    let point = box_surface_point + normal * (0.5 * penetration);

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - circle_pos,
            r_b: point - box_pos,
            penetration,
        }],
    })
}
```

What if the broadphase hands `(entity_a, entity_b)` in the opposite order—Box as Body $A$ and Circle as Body $B$? `collide_shapes` simply calls `collide_circle_box` with swapped arguments, negates `manifold.normal`, and swaps `r_a` with `r_b`:

```mermaid
flowchart LR
    Broad["Broadphase AABB<br/>Skip static-static<br/>Emit pairs (A, B)"] --> Dispatch{"collide_shapes<br/>(shape_a, shape_b)"}
    Dispatch -- "Circle, Circle" --> CC["collide_circle_circle(A, B)<br/>Normal A → B"]
    Dispatch -- "Circle, Box" --> CB["collide_circle_box(A, B)<br/>Normal Circle → Box"]
    Dispatch -- "Box, Circle" --> BC["collide_circle_box(B, A)<br/>Flip -n & swap r_a ↔ r_b"]
    Dispatch -- "Box, Box" --> BB["collide_box_box(A, B)<br/>Ch 04: 4-axis SAT"]
    CC & CB & BC & BB --> Solver["Unified Solvers<br/>solve_positions &<br/>solve_velocities<br/>(w > 0 moves, w = 0 fixed)"]
```

---

## Worked Numerical Examples: Exterior Corner Hit & Interior Tunneling

Let's plug actual coordinates into both branches of `collide_circle_box` and verify the geometry by hand.

Place a static horizontal platform at the origin $\mathbf{p}_{\text{box}} = (0.0, 0.0)$ (`Rot::ZERO`, $w_{\text{box}} = 0$) with `size = (4.0, 2.0)`, giving half-extents $\mathbf{h} = (2.0, 1.0)$ covering $[-2.0, +2.0] \times [-1.0, +1.0]$. Collide it against a dynamic marble of radius $r = 0.50\,\text{m}$ ($m = 1.0\,\text{kg} \implies w_{\text{circle}} = 1.0\,\text{kg}^{-1}$).

### Worked Case A: Exterior Corner Impact

Suppose `integrate` places the marble center just outside the top-right corner at $\mathbf{p}_{\text{circle}} = (2.18,\; 1.24)$:

1. **Local coordinates & clamping**:
   With the box unrotated at the origin, $\mathbf{c} = (2.18,\; 1.24)$. Clamping to $[-2.0, +2.0] \times [-1.0, +1.0]$ pins $\mathbf{q}$ onto the top-right vertex:

$$
\mathbf{q} = \big(\operatorname{clamp}(2.18, -2.0, 2.0),\; \operatorname{clamp}(1.24, -1.0, 1.0)\big) = (2.00,\; 1.00)
$$

2. **Distance & overlap depth**:
   $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0.18,\; 0.24)$—a classic $3:4:5$ right triangle:

$$
\|\boldsymbol{\delta}\| = \sqrt{0.18^2 + 0.24^2} = \sqrt{0.0324 + 0.0576} = \sqrt{0.09} = 0.30\,\text{m} < r = 0.50\,\text{m}
$$

   Penetration depth is:

$$
d = r - \|\boldsymbol{\delta}\| = 0.50 - 0.30 = 0.20\,\text{m}
$$

3. **Normal & position pushout**:
   The Circle $\to$ Box unit normal is:

$$
\mathbf{n} = -\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|} = -\frac{(0.18,\; 0.24)}{0.30} = (-0.60,\; -0.80)
$$

   Because $w_{\text{box}} = 0$, the marble absorbs $100\%$ of the correction $\Delta \mathbf{p}_{\text{circle}} = -d \mathbf{n} = +0.20 \times (0.60,\; 0.80) = (+0.12,\; +0.16)$:

$$
\mathbf{p}_{\text{circle, solved}} = (2.18 + 0.12,\; 1.24 + 0.16) = (2.30,\; 1.40)
$$

   **Check**: distance from $(2.30, 1.40)$ to corner $(2.00, 1.00)$ is $\sqrt{0.30^2 + 0.40^2} = 0.50\,\text{m} = r$—exact corner tangency!

### Worked Case B: Deep Tunneling (Circle Center Inside the Box)

Now suppose a fast marble steps straight inside the platform so its center lands at $\mathbf{p}_{\text{circle}} = (1.20,\; 0.70)$:

1. **Clamping detects interior center**:
   $\mathbf{q} = \operatorname{clamp}\big((1.20, 0.70),\; (-2.0, -1.0),\; (2.0, 1.0)\big) = (1.20,\; 0.70)$, giving $\boldsymbol{\delta} = (0.0, 0.0)$ and $\|\boldsymbol{\delta}\|^2 = 0 \le 10^{-12}$—routing straight into Regime 2.

2. **Compare clearances to the four walls**:
   - Distance to nearest vertical face ($x = +2.00$): $d_x = h_x - |c_x| = 2.00 - 1.20 = 0.80\,\text{m}$
   - Distance to nearest horizontal face ($y = +1.00$): $d_y = h_y - |c_y| = 1.00 - 0.70 = 0.30\,\text{m}$

   Since $d_y = 0.30\,\text{m} < d_x = 0.80\,\text{m}$, the top $+Y$ face is the shallowest exit (`out_y = +1.0`).

3. **Normal, total pushout depth, and resolved position**:
   - Circle $\to$ Box normal points downward into the box: $\mathbf{n} = (0.0,\; -1.0)$
   - Total penetration depth equals clearance to top face plus radius: $d = r + d_y = 0.50 + 0.30 = 0.80\,\text{m}$
   - Projected circle center:

$$
\mathbf{p}_{\text{circle, solved}} = (1.20,\; 0.70) - 0.80 \times (0.0,\; -1.0) = (1.20,\; 1.50)
$$

   **Check**: at $y = 1.50\,\text{m}$ with radius $0.50\,\text{m}$, the marble's bottom rim rests flush on the platform's top surface at $y = 1.00\,\text{m}$.

![Coordinate-Grid Walkthrough of Case A (3:4:5 Corner Clamp) and Case B (Interior Shallowest-Face Escape)](images/svg/ch02-worked-corner-and-inside-rescue.svg)

---

## When Interior Rescue Isn't Enough: "Bullet Through Paper" & Continuous Collision Detection (CCD)

Case B's interior shallowest-face escape rescues any fast marble whose center lands *inside* a platform at the end of a step—provided the marble and platform still overlap when that end-of-step snapshot is taken.

What if a projectile moves ten times faster? Picture a $0.02\,\text{m}$ rifle bullet flying at $300\,\text{m/s}$ toward a $0.20\,\text{m}$-thick wooden door. At 60 Hz, the bullet advances $300 \times \frac{1}{60} = 5.0\,\text{m}$ in a single tick! On Frame $k$ it sits $2.0\,\text{m}$ in front of the door; on Frame $k+1$ it materializes $2.8\,\text{m}$ *behind* the door—**at neither discrete snapshot did the bullet ever touch the door!** Game physics programmers call this the **"Bullet Through Paper" Discrete Tunneling Problem**.

Real-world physics engines fight tunneling with three escalating lines of defense:

1. **Sensible Collider Thickness + Substepping (`bevy_newton`, `Avian`, `PhysX 5 TGS`)**
   Your best bang-for-buck first line of defense. Slicing a 60 Hz frame into $N = 12$ substeps ($h = \frac{1}{720}\,\text{s}$) shrinks per-step travel by $12\times$. Against our Marble Pour shelves ($0.45\,\text{m}$ thick) and $0.22\,\text{m}$-radius marbles ($0.45 + 0.44 = 0.89\,\text{m}$ combined span), a marble would have to exceed $0.89 \times 720 \approx 640\,\text{m/s}$—nearly Mach 2!—to skip completely across a shelf in one substep. For 99% of rigid bodies, substepping eliminates tunneling outright.
2. **Speculative Contacts (`Box2D v3`, `PhysX`, Unity)**
   *Before* integrating movement, expand each body's broadphase AABB along its velocity vector, find upcoming walls along the path, and pre-generate a "preventive contact constraint" carrying a positive separation gap ($C > 0$). Even though the shapes haven't touched yet, the solver computes just enough braking impulse to stop the body flush at the wall surface without rewinding time. Speculative contacts parallelize cleanly, with one minor caveat: a fast diagonal ball skimming past a ledge corner can occasionally suffer a "phantom deflection" off the inflated corner envelope.
3. **Swept Time-of-Impact (TOI) CCD (`Rapier`, `Jolt`, `Bullet`, `Box2D` bullets)**
   For genuine Mach-speed projectiles against paper-thin walls, the engine extrudes the moving shape from $\mathbf{p}_0$ to $\mathbf{p}_1$ into a continuous **swept volume** (a moving circle sweeps out a capsule!) and runs **Conservative Advancement** or shape-casting to solve for the exact fractional **Time of Impact (TOI)** $t^* \in [0, 1]$ when the two surfaces first kiss, advances to $t^*$, resolves the bounce, and finishes the remaining $1 - t^*$. Exact and bulletproof—yet expensive enough that commercial engines enable swept CCD selectively via an opt-in `ccd_enabled` / `bullet` flag on fast projectiles. We will revisit swept CCD alongside broadphase trees in Chapter 08.

---

## Building the Classic Marble Pour (`part2_static_boxes`)

Let's put `StaticBoxBundle` and `collide_circle_box` to work in `examples/part2_static_boxes.rs`.

In `setup`, we assemble a U-shaped catch basin (floor + left and right retaining walls) below three alternating tilted shelves ($-14^\circ$, $+14^\circ$, and $-10^\circ$):

```rust
// Basin floor + left & right walls + stepped shelves: (center, size, angle_deg)
let static_boxes = [
    (Vec2::new(0.0, -5.2), Vec2::new(14.0, 0.8), 0.0),
    (Vec2::new(-6.8, -1.8), Vec2::new(0.7, 7.6), 0.0),
    (Vec2::new(6.8, -1.8), Vec2::new(0.7, 7.6), 0.0),
    (Vec2::new(-2.4, 2.2), Vec2::new(5.5, 0.45), -14.0),
    (Vec2::new(2.4, -0.4), Vec2::new(5.5, 0.45), 14.0),
    (Vec2::new(-2.0, -2.7), Vec2::new(4.8, 0.45), -10.0),
];

for (pos, size, angle_deg) in static_boxes {
    let rot = Rot::from_degrees(angle_deg);
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
        MeshMaterial2d(shelf_mat.clone()),
        Transform {
            translation: pos.extend(0.0),
            rotation: Quat::from(rot),
            ..default()
        },
        StaticBoxBundle {
            pos: Pos(pos),
            rot,
            collider: BoxCollider::from_size(size),
            restitution: Restitution(0.45),
            friction: Friction::coefficient(0.2),
            ..default()
        },
    ));
}
```

Then `pour_marbles` runs in `Update`, spawning a colorful marble every `0.07` seconds near the top-left spout (up to 220 active marbles), while `despawn_fallen_marbles` cleans up any stray marble that bounces over the walls below `y = -15.0`:

```rust
fn pour_marbles(
    mut commands: Commands,
    time: Res<Time>,
    mut spawner: ResMut<MarbleSpawner>,
    marbles: Query<Entity, With<DynamicBody>>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || marbles.iter().count() >= 220 {
        return;
    }

    let rx = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let ry = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let color_idx =
        (next_unit_f32(&mut spawner.rng_state) * spawner.palette.len() as f32) as usize
            % spawner.palette.len();

    let pos = Vec2::new(-3.6 + rx * 0.8, 5.4 + ry * 0.3);
    let vel = Vec2::new(1.1 + rx * 0.5, -0.5);
    let r = spawner.radius;

    commands.spawn((
        Mesh2d(spawner.mesh.clone()),
        MeshMaterial2d(spawner.palette[color_idx].clone()),
        Transform::from_translation(pos.extend(0.0)),
        ParticleBundle {
            collider: CircleCollider::new(r),
            restitution: Restitution(0.45),
            friction: Friction::coefficient(0.15),
            ..ParticleBundle::new_with_pos_and_vel(pos, vel)
        },
    ));
}
```

Run the Marble Pour in release mode for buttery-smooth 60 FPS pouring:

```bash
cargo run --release --example part2_static_boxes
```

Watch the stream cascade down all three shelves, round each shelf tip cleanly via exterior corner clamping, and settle six layers deep inside the catch basin.

---

## Hands-On Experiments: Triggering the Chapter 03 Stacking Crisis

Why does that six-layer pile of 220 marbles sit so calmly in the catch basin right out of the box? Because `NewtonPlugin` runs `DEFAULT_SUBSTEPS = 12` under the hood. Try three quick experiments to see what breaks without substepping:

1. **Drop to a single step (`SubstepCount(1)`)**: add `.insert_resource(SubstepCount(1))` to `App::new()` in `examples/part2_static_boxes.rs` so the solver runs just one raw `1/60 s` pass per frame. Re-run and watch the bottom row of marbles in the basin as the pile deepens—notice how the bottom marbles visibly sink into the floor and boil with jitter!
2. **Thin-shelf tunneling stress test**: still at `SubstepCount(1)`, thin the top shelf from `0.45` down to `0.08` and fire marbles downward at `Vec2::new(1.0, -18.0)`. See which marbles get rescued by Regime 2's interior shallowest-face pushout, and which ones step completely past the `0.08 m` slab in a single `16.67 ms` tick. Restore `SubstepCount(12)` and see the tunneling vanish.
3. **Bouncy vs. deadened shelves**: set the top shelf to `Restitution(0.95)` and the middle shelf to `Restitution::ZERO` to compare how `Restitution::combine` shapes the cascade.

Why does a single 60 Hz pass squash and destabilize multi-layer stacks—and why does splitting $\Delta t$ into 12 tiny substeps outperform running 12 solver iterations at full $\Delta t$? That is the exact mystery we crack in Chapter 03.
