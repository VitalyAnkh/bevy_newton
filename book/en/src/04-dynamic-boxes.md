# Dynamic Boxes & the Separating Axis Theorem (SAT)

<!-- toc -->

In Chapter 02's marble pour, rectangles existed purely as immovable props (`StaticBody`) while circles did all the moving. Promoting rectangles into **dynamic crates** that fall under gravity, ricochet off angled shelves, and collide mid-air with both balls and other crates immediately confronts us with two engineering hurdles:

1. **Combinatorial system spaghetti & aliasing borrows**: Writing a dedicated system per shape pair (`circle_vs_circle`, `circle_vs_static_circle`, `circle_vs_static_box`, `circle_vs_dynamic_box`, `box_vs_static_box`, `box_vs_dynamic_box`)—and duplicating all six again for velocity restitution—scales quadratically with every shape you add. Worse, borrowing two distinct entities mutably from the same Bevy `Query` pushed early tutorials into `unsafe { query.get_unchecked(...) }` wrappers.
2. **Oriented box-vs-box collision geometry**: Two circles need only a center-to-center distance check. Two oriented rectangles (OBBs) can collide corner-into-face (a 1-point impact) or flat face-onto-face (a 2-point shared support segment). Without exact separating normals and multi-point contact clipping, flat-stacked crates balance precariously on a single midpoint like spinning plates on a pin.

![Dynamic crates and spheres colliding mid-air and tumbling down angled shelves](images/ch04-dynamic-boxes.png)

In this chapter we first collapse all shape combinations into a **zero-`unsafe`, single-pass narrowphase dispatcher** built on Bevy `0.20`'s `get_many_mut`. Next, we step back to explain the geometric ground rules shared by every physics engine—**convex vs. concave shapes** and the two pillars of narrowphase collision (**SAT** vs. **GJK + EPA**). Finally, we derive the 2D **Separating Axis Theorem (SAT)** and **Sutherland-Hodgman reference/incident face clipping** from scratch, producing exact 1- or 2-point contact manifolds in under 90 lines of pure `Vec2` math with zero external collision crates.

---

## Taming Shape Combinations: Unified Dispatch & Zero-`unsafe` Pair Queries

Look at what every collision solver actually does. Once narrowphase geometry hands us a unit normal $\mathbf{n}$, a penetration depth $d$, and contact lever arms $\mathbf{r}_A, \mathbf{r}_B$, **the constraint projection math is identical regardless of whether Body A and Body B are circles, boxes, dynamic, or static**. Only contact generation depends on shape types.

### 1. Flexible Collider Components via `Collider::resolve`

In `src/components.rs`, entities can attach `CircleCollider`, `BoxCollider`, or the unified `Collider` enum interchangeably. `Collider::resolve` normalizes all three representations at query time:

```rust
/// Unified collider enum supporting both circles and oriented boxes.
///
/// Entities may attach [`CircleCollider`], [`BoxCollider`], or [`Collider`] interchangeably.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub enum Collider {
    Circle { radius: f32 },
    Box { size: Vec2 },
}

impl Collider {
    #[inline]
    pub fn resolve(
        col: Option<&Collider>,
        circle: Option<&CircleCollider>,
        rbox: Option<&BoxCollider>,
    ) -> Option<Collider> {
        if let Some(c) = col {
            Some(*c)
        } else if let Some(c) = circle {
            Some(Collider::Circle { radius: c.radius })
        } else {
            rbox.map(|b| Collider::Box { size: b.size })
        }
    }
}
```

### 2. `ContactManifold` & Symmetric `collide_shapes` Dispatch

Every narrowphase test in `src/collision.rs` returns `Option<ContactManifold>` carrying one consistent normal and 1–2 `ContactPoint`s:

```rust
/// Single contact point on a [`ContactManifold`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ContactPoint {
    /// World-space contact location.
    pub point: Vec2,
    /// Lever arm from Body A's center of mass (`point - pos_a`).
    pub r_a: Vec2,
    /// Lever arm from Body B's center of mass (`point - pos_b`).
    pub r_b: Vec2,
    /// Positive overlap depth along `normal`.
    pub penetration: f32,
}

/// Narrowphase collision manifold between Body A and Body B.
///
/// Convention: **`normal` always points from Body A toward Body B**.
/// Resolving overlap pushes Body A along `-normal` and Body B along `+normal`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}
```

With `ContactManifold` standardized, `collide_shapes` dispatches all four shape pairings in one `match` expression:

```rust
/// Unified narrowphase dispatch across all [`Collider`] shape pairs.
///
/// Always returns a manifold whose `normal` points from Body A toward Body B.
pub fn collide_shapes(
    pos_a: Vec2,
    rot_a: Rot,
    shape_a: Collider,
    pos_b: Vec2,
    rot_b: Rot,
    shape_b: Collider,
) -> Option<ContactManifold> {
    match (shape_a, shape_b) {
        (Collider::Circle { radius: r_a }, Collider::Circle { radius: r_b }) => {
            collide_circle_circle(pos_a, r_a, pos_b, r_b)
        }
        (Collider::Circle { radius }, Collider::Box { size }) => {
            collide_circle_box(pos_a, radius, pos_b, rot_b, size)
        }
        (Collider::Box { size }, Collider::Circle { radius }) => {
            let mut manifold = collide_circle_box(pos_b, radius, pos_a, rot_a, size)?;
            manifold.normal = -manifold.normal;
            for pt in &mut manifold.points {
                std::mem::swap(&mut pt.r_a, &mut pt.r_b);
            }
            Some(manifold)
        }
        (Collider::Box { size: size_a }, Collider::Box { size: size_b }) => {
            collide_box_box(pos_a, rot_a, size_a, pos_b, rot_b, size_b)
        }
    }
}
```

```admonish warning title="The #1 Physics Engine Bug: Flipped Normals & Unswapped Lever Arms"
Look closely at the `(Collider::Box, Collider::Circle)` arm above. Reusing `collide_circle_box(pos_b, radius, pos_a, rot_a, size)` passes Circle B as the first argument and Box A as the second, so the returned manifold's normal points **B $\to$ A** and `r_a` / `r_b` belong to B and A respectively!
Forgetting either `manifold.normal = -manifold.normal` or `std::mem::swap(&mut pt.r_a, &mut pt.r_b)` causes catastrophic bugs:
1. `solve_positions` pulls the overlapping box and circle **deeper into each other** on every substep, launching them to infinity at hundreds of meters per second;
2. Rotational torque (Chapter 05) applies the box's corner lever arm to the circle and vice versa.
**Invariant across `bevy_newton`: `normal` always points strictly from `entity_a` toward `entity_b`, pushing A along `-normal` and B along `+normal`.**
```

### 3. Safe Pair Mutation with `get_many_mut` & Unified Static Mass

In 2022, Bevy 0.6 lacked safe multi-entity mutable borrows, forcing Johan Helsing's Part 4 to wrap `unsafe { self.get_unchecked(a) }` in a custom `QueryExt::get_pair_mut` trait and maintain separate `solve_pos` vs. `solve_pos_statics` systems.

In Bevy `0.20`, both disappear:
- `let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b])` validates `entity_a != entity_b` in 100% safe Rust—`bevy_newton` contains **zero `unsafe` blocks** anywhere in the crate.
- Static bodies (`StaticBody` or `Mass::STATIC`) simply evaluate to `(inv_mass, inv_inertia) = (0.0, 0.0)` inside `effective_inv_mass_inertia`, so `a.0.0 -= 0.0 * impulse` leaves static walls immovable inside the exact same solver loop as dynamic pairs.

---

## Geometry Foundations Across Engines: Convexity, Concave Shapes & SAT vs. GJK + EPA

Before diving into rectangle projection equations, let's answer two foundational questions every newcomer to physics engines wonders about: **Why does every physics engine manual insist that dynamic polygon colliders must be *convex*? And how does our Separating Axis Theorem (SAT) relate to the famous `GJK / EPA` algorithms inside `Bullet`, `PhysX`, `Jolt`, and `Rapier`?**

### 1. Convex vs. Concave Shapes: Why Core Collision Solvers Demand Convexity

You don't need a textbook topology course to tell convex and concave apart—two everyday visual tests settle it immediately:
- **The Rubber-Band Test**: Hammer pegs around a shape's outer perimeter and stretch an elastic rubber band around them. If the band hugs every edge snugly without bridging over any hollow dent (circles, rectangles, triangles, hexagons), the shape is **convex**. If the band bridges across an inward bay or cave (an `L`-shaped Tetris piece, crescent moon, hollow bowl, or sword hilt), the shape is **concave**.
- **The Line-of-Sight Test**: Pick any two points inside the shape and connect them with a straight line segment. If that segment never steps outside the shape for *every* pair of interior points, it is convex; if a line between two interior points crosses empty air (like the two tips of a `U`-shaped horseshoe magnet), it is concave.

Why do **`Box2D`, `Rapier`, `PhysX`, `Jolt`, and `Bullet`** restrict their core narrowphase math strictly to convex primitives? Because when two convex shapes overlap, their shadow along any axis forms **one unbroken interval**, their intersection region is a single connected piece, and a well-defined shortest pushout vector exists. Drop a concave `U`-shaped bowl onto a wooden plank, by contrast, and its left and right rims pierce the plank at two disconnected locations simultaneously—shattering single-interval assumptions and trapping local hill-climbing solvers in false minima.

How, then, do real games collide concave chairs, car chassis, doughnut rings, and canyon terrain? Every production engine relies on three standard pipelines:
1. **Compound Shapes (preferred for dynamic props)**: Build a concave chair by attaching 6 simple convex primitives ("1 seat box + 1 backrest box + 4 capsule legs") to a single rigid-body entity sharing one center of mass and moment of inertia. Designers in Unity, Unreal, Godot, `Jolt`, and `Rapier` favor compound primitives because analytic primitives run fastest and yield clean, jitter-free contact normals.
2. **Automated Convex Decomposition (`V-HACD`)**: For intricate dynamic meshes (shattered rock chunks or ornate weapons), asset pipelines run **V-HACD (Volumetric Hierarchical Approximate Convex Decomposition)** offline at import time, slicing the concave mesh into a cluster of fitted convex hulls.
3. **Static Triangle Meshes & Heightfields (`TriMesh` / `Heightfield`)**: Immovable world terrain keeps thousands of raw triangles—even though the whole canyon is concave, **each individual triangle is convex**! Spatial trees (`BVH`) prune the terrain down to the 2–3 triangles touching a moving body and test each convex triangle individually.

### 2. The Two Pillars of Narrowphase: SAT vs. GJK + EPA (Minkowski Difference)

Once primitives are convex, virtually every rigid-body engine on Earth builds narrowphase detection on two classic geometric pillars:

![The two pillars of narrowphase collision: SAT flashlight axis projections vs GJK Minkowski Difference origin test](images/svg/ch04-sat-vs-gjk-minkowski.svg)

1. **The Separating Axis Theorem (SAT, our focus here)**:
   Cast parallel shadows onto candidate edge-normal walls. Finding even one gap proves non-intersection; when all candidate walls overlap, the shallowest overlap gives the exact separating normal and penetration depth. For low-face-count shapes like 2D oriented boxes (**4 axes**) or 3D boxes ($3 + 3 + 3\times 3 = \mathbf{15}$ axes), specialized SAT is pure straight-line dot products—zero iterative loops, zero convergence edge cases, and rock-solid even under deep overlap.
2. **Minkowski Difference & GJK + EPA (the universal convex workhorse)**:
   What if your 3D engine supports spheres, capsules, cylinders, cones, *and* 64-vertex convex hulls? Writing pairwise axis formulas for every shape pair would explode. In 1988, Gilbert, Johnson, and Keerthi (**GJK**) reframed collision around one clever observation:
   *"Shape $A$ and Shape $B$ touch if and only if they share at least one point $\mathbf{p}$—which means $\mathbf{p} - \mathbf{p} = (0, 0)$ lies inside the subtracted point cloud $A \ominus B = \{\mathbf{a} - \mathbf{b} \mid \mathbf{a} \in A, \mathbf{b} \in B\}$!"*
   That combined convex shape $A \ominus B$ is the **Minkowski Difference** (geometrically equivalent to shrinking $B$ to a point while inflating $A$ by $B$'s dimensions). Better still, GJK never constructs all of $A \ominus B$: it only asks each shape for a three-line **Support Function** (*"return your furthest point along direction $\mathbf{d}$"*) and iteratively updates a tiny triangle (or 3D tetrahedron) stepping toward the origin $(0,0)$ in 3–5 iterations!
   There is one catch: once two bodies *already penetrate* (the origin sits strictly inside $A \ominus B$), GJK only reports *"hit"* without knowing the shortest exit normal. Engines must then run a second pass called **EPA (Expanding Polytope Algorithm)**, inflating the inner triangle outward like a balloon until it touches the closest boundary wall of $A \ominus B$.

Open the source code of **`Bullet`, `PhysX`, `Jolt Physics`, or `Rapier`'s `Parry` geometry library** and you will find a **hybrid dispatch table**: dedicated analytic solvers and specialized **SAT** handle `Sphere`, `Capsule`, and `Box-Box` pairs (which make up over $80\%$ of real game contacts, avoiding EPA's iterative cost and grazing-margin quirks), while **GJK + EPA** handles general convex polyhedra and swept shape casts. Writing 4-axis SAT in `bevy_newton` puts you face to face with the exact fast path used in production engines.

---

## The 2D Separating Axis Theorem (SAT), Derived Step by Step

Given two arbitrary oriented rectangles in world space—Box A $(\mathbf{p}_A, \theta_A, \mathbf{s}_A)$ and Box B $(\mathbf{p}_B, \theta_B, \mathbf{s}_B)$—how do we determine whether they intersect and find the **Minimum Translation Vector (MTV)** that separates them?

### 1. The Flashlight Shadow Intuition & Candidate Axes

Picture holding a parallel-beam flashlight in a dark room and casting shadows of two convex wooden blocks onto a flat wall:
- **If you can find even a single wall angle where a gap of light appears between the two shadows**, the two blocks cannot possibly touch in 2D space. That wall line is a **separating axis**.
- **Conversely, if their shadows overlap along every candidate axis**, convexity guarantees the two shapes intersect—and the axis with the **smallest shadow overlap** is the shortest path to push them apart!

For general curved shapes you would have infinitely many angles to check, **but for two convex polygons you only ever need to test the face normals of their edges**. A rectangle has four edges arranged in two parallel pairs, giving Box A two orthonormal local axes $(\mathbf{u}_A, \mathbf{v}_A)$ and Box B two orthonormal local axes $(\mathbf{u}_B, \mathbf{v}_B)$. **Testing two 2D oriented boxes therefore requires checking at most 4 unit axes!**

![4-axis OBB Separating Axis Theorem projection intervals and minimum overlap normal](images/svg/sat-box-box-contact.svg)

### 2. Projecting an Oriented Box onto Any Unit Axis $\mathbf{L}$

For box $X$ centered at $\mathbf{p}_X$ with half-extents $\mathbf{h}_X = (h_{X,x}, h_{X,y}) = \frac{1}{2}\mathbf{s}_X$ and local unit axes

$$
\mathbf{u}_X = (\cos\theta_X,\; \sin\theta_X), \qquad \mathbf{v}_X = (-\sin\theta_X,\; \cos\theta_X),
$$

its four corners sit at offsets $\pm h_{X,x}\mathbf{u}_X \pm h_{X,y}\mathbf{v}_X$ from $\mathbf{p}_X$. Taking the dot product against any unit test axis $\mathbf{L}$ ($\|\mathbf{L}\| = 1$), the maximum projected half-width $r_X(\mathbf{L})$ occurs when both terms add positively:

$$
r_X(\mathbf{L}) = h_{X,x} |\mathbf{u}_X \cdot \mathbf{L}| + h_{X,y} |\mathbf{v}_X \cdot \mathbf{L}|
$$

Sanity-check the formula on two familiar cases:
- When $\mathbf{L} = \mathbf{u}_X$ (one of the box's own axes), $|\mathbf{u}_X \cdot \mathbf{u}_X| = 1$ and $|\mathbf{v}_X \cdot \mathbf{u}_X| = 0$, so $r_X(\mathbf{u}_X) = h_{X,x}$ immediately.
- When neither box is rotated ($\theta_A = \theta_B = 0$), the 4 axes collapse onto world $X$ and $Y$, reducing directly to standard AABB overlap `(half_a + half_b) - (pos_b - pos_a).abs()`.

Let $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$ be the center-to-center vector. The projected center separation on $\mathbf{L}$ is $|\mathbf{d} \cdot \mathbf{L}|$, so the signed interval overlap along $\mathbf{L}$ is:

$$
\text{overlap}(\mathbf{L}) = r_A(\mathbf{L}) + r_B(\mathbf{L}) - |\mathbf{d} \cdot \mathbf{L}|
$$

Testing $\mathbf{L} \in \{\mathbf{u}_A, \mathbf{v}_A, \mathbf{u}_B, \mathbf{v}_B\}$ in sequence:
1. **Early exit**: If any axis yields $\text{overlap}(\mathbf{L}) \le 0$, a separating gap exists—return `None` immediately!
2. **Minimum overlap selection**: If all four overlaps are strictly positive, pick the axis $\mathbf{L}_{\min}$ with the smallest overlap $d_{\min}$ (with a tiny `1e-5` tie-breaking bias toward Box A so parallel stacked faces don't alternate reference ownership on floating-point noise).
3. **Consistent A $\to$ B normal sign**: Ensure $\mathbf{n}$ points from Box A toward Box B by checking its dot product against $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$:
   $$
   \mathbf{n} = \begin{cases} \mathbf{L}_{\min}, & \text{if } \mathbf{d} \cdot \mathbf{L}_{\min} \ge 0 \\ -\mathbf{L}_{\min}, & \text{if } \mathbf{d} \cdot \mathbf{L}_{\min} < 0 \end{cases}
   $$

---

## Contact Manifold Generation: Sutherland-Hodgman Edge Clipping

SAT tells us *which direction* to push ($\mathbf{n}$) and *how far* ($d_{\min}$), **not *where* the boxes touch**:
- When a tilted crate's **corner pokes into** another crate's side, contact occurs at **1 point** (that penetrating vertex), creating an off-center lever arm that spins both crates (Chapter 05).
- When a flat crate **rests squarely atop** another flat crate, contact spans an entire shared line segment. Emitting only a single midpoint turns the contact into a frictionless pinhead pivot that rocks back and forth; clipping the shared segment emits **2 contact points** at the segment endpoints, locking flat stacks dead level.

```admonish info title="Why 2 Points in 2D (and 4 in 3D)? Support Polygons, Feature IDs & 2×2 Block Solvers"
Set a flat brick on a table. If your narrowphase emits only **1 contact point** at the center of the bottom face, the brick balances on a single seesaw fulcrum—any slight asymmetry tips it left, then right. In 2D, the **2 endpoints** of the clipped contact segment span the entire support base.

In **3D engines (`PhysX`, `Bullet`, `Jolt`, `Rapier3D`)**, clipping one cube face against another can produce an 8-vertex polygon. Solving all 8 points wastes cycles, so 3D engines run **manifold reduction**: keeping the deepest penetrating point plus the 3 points that enclose the **largest quad support area**, reducing every 3D face contact to a stable **4-point manifold**. Production solvers (`Box2D`, `Rapier`, `Jolt`) also tag each clipped point with its **Feature ID** (which reference edge clipped which incident vertex) to match warm-started impulses across frames (Chapter 03), and solve the two corners of a 2D flat face *together* via a **$2\times 2$ simultaneous Block Solver** (Chapter 05) so symmetric stacks never rock!
```

Where Johan Helsing's 2022 Part 5 outsourced contact-point generation to `parry2d` + `nalgebra`, `bevy_newton` implements complete 2D **Sutherland-Hodgman reference/incident face clipping** directly in `src/collision.rs`:

![Reference vs incident face selection and Sutherland-Hodgman side-plane clipping for 1-point and 2-point manifolds](images/svg/sutherland-hodgman-clipping.svg)

The clipping pipeline runs in four geometric stages:

1. **Identify the Reference Face**:
   Whichever box owns the winning SAT axis becomes the **Reference Box**; the other is the **Incident Box**. On the reference box, pick the face whose outward normal $\mathbf{n}_{\text{face}}$ points toward the incident box, recording its center $\mathbf{c}_{\text{face}}$, tangent direction $\mathbf{t}_{\text{side}}$, and half-length $e_{\text{side}}$.
2. **Select the Incident Edge**:
   Which of the incident box's four edges is facing into the collision? The edge whose outward normal is **most anti-parallel** to $\mathbf{n}_{\text{face}}$ (most negative dot product)! Comparing $|\mathbf{u}_{\text{inc}} \cdot \mathbf{n}_{\text{face}}|$ against $|\mathbf{v}_{\text{inc}} \cdot \mathbf{n}_{\text{face}}|$ immediately gives the incident segment $[\mathbf{v}_0, \mathbf{v}_1]$.
3. **Clip Against Both Side Planes**:
   Trim $[\mathbf{v}_0, \mathbf{v}_1]$ against the two side walls bounding the reference face ($\mathbf{p} \cdot \mathbf{t}_{\text{side}} \le \mathbf{p}_{\text{ref}} \cdot \mathbf{t}_{\text{side}} + e_{\text{side}}$ and $\mathbf{p} \cdot (-\mathbf{t}_{\text{side}}) \le \mathbf{p}_{\text{ref}} \cdot (-\mathbf{t}_{\text{side}}) + e_{\text{side}}$) using `clip_segment_to_line`.
4. **Filter by Front-Plane Penetration Depth**:
   Keep every clipped vertex that lies on or behind the reference face ($\text{depth} = (\mathbf{c}_{\text{face}} - \mathbf{v}) \cdot \mathbf{n}_{\text{face}} \ge 0$). A corner impact leaves one vertex behind the face and one in front (**1 contact point**); a flat face-on-face contact keeps both clipped endpoints (**2 contact points**).

```mermaid
flowchart TD
    subgraph SAT["Stage 1: 4-Axis Separating Axis Test (SAT Minimum Overlap)"]
        direction LR
        Axes["4 unit axes<br/>u_a, v_a, u_b, v_b"] --> Loop["Axis overlap<br/>r_A + r_B - |d·L|"]
        Loop -->|"Any <= 0"| Miss["Gap found<br/>return None"]
        Loop -->|"All > 0"| Flip["Pick min axis<br/>orient normal A -> B"]
    end
    subgraph Clip["Stage 2: Sutherland-Hodgman Reference / Incident Clipping"]
        direction LR
        RefInc["Pick Reference Face<br/>& Incident Edge"] --> Side["Clip against<br/>±side_dir planes"]
        Side --> Depth["Depth filter<br/>keep depth >= 0"]
        Depth --> Out["ContactManifold<br/>1 or 2 points"]
    end
    SAT --> Clip
```

Here is the exact implementation from `src/collision.rs`:

```rust
/// Clip a 2D line segment `[v0, v1]` against the half-space `p · plane_normal <= max_offset`.
fn clip_segment_to_line(
    segment: [Vec2; 2],
    plane_normal: Vec2,
    max_offset: f32,
) -> ([Vec2; 2], usize) {
    let mut out = [Vec2::ZERO; 2];
    let mut count = 0;

    let d0 = segment[0].dot(plane_normal) - max_offset;
    let d1 = segment[1].dot(plane_normal) - max_offset;

    if d0 <= 0.0 {
        out[count] = segment[0];
        count += 1;
    }
    if d1 <= 0.0 {
        out[count] = segment[1];
        count += 1;
    }

    if d0 * d1 < 0.0 && count < 2 {
        let t = d0 / (d0 - d1);
        out[count] = segment[0] + (segment[1] - segment[0]) * t;
        count += 1;
    }

    (out, count)
}

/// Narrowphase Oriented Box A vs. Oriented Box B collision test using 4-axis SAT
/// and Sutherland-Hodgman reference/incident face clipping (1 or 2 contact points).
///
/// Returned `normal` consistently points from Body A toward Body B.
pub fn collide_box_box(
    pos_a: Vec2,
    rot_a: Rot,
    size_a: Vec2,
    pos_b: Vec2,
    rot_b: Rot,
    size_b: Vec2,
) -> Option<ContactManifold> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;

    let u_a = rot_a.rotate_vec(Vec2::X);
    let v_a = rot_a.rotate_vec(Vec2::Y);
    let u_b = rot_b.rotate_vec(Vec2::X);
    let v_b = rot_b.rotate_vec(Vec2::Y);

    let d = pos_b - pos_a;

    // Test all 4 candidate separating axes: A's 2 local axes and B's 2 local axes.
    let axes = [
        (u_a, true, 0usize),
        (v_a, true, 1usize),
        (u_b, false, 0usize),
        (v_b, false, 1usize),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;
    let mut ref_is_a = true;
    let mut best_local_idx = 0usize;

    for (axis, is_a, local_idx) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        if overlap <= 0.0 {
            return None;
        }

        // Small coherence bias (`1e-5`) avoids axis flip-flopping on symmetric face contacts.
        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
            ref_is_a = is_a;
            best_local_idx = local_idx;
        }
    }

    // Orient normal consistently from Body A toward Body B.
    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    // Select reference box face and incident box edge.
    let (ref_pos, ref_u, ref_v, ref_half, ref_outward_dir, inc_pos, inc_u, inc_v, inc_half) =
        if ref_is_a {
            (pos_a, u_a, v_a, half_a, normal, pos_b, u_b, v_b, half_b)
        } else {
            (pos_b, u_b, v_b, half_b, -normal, pos_a, u_a, v_a, half_a)
        };

    let (face_normal, face_center, side_dir, side_extent) = if best_local_idx == 0 {
        let sign = if ref_u.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_u * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.x, ref_v, ref_half.y)
    } else {
        let sign = if ref_v.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_v * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.y, ref_u, ref_half.x)
    };

    // Find the incident face most anti-parallel to `face_normal`.
    let du = inc_u.dot(face_normal);
    let dv = inc_v.dot(face_normal);
    let incident_edge = if du.abs() >= dv.abs() {
        let s = if du > 0.0 { -1.0 } else { 1.0 };
        let c = inc_pos + inc_u * (s * inc_half.x);
        [c - inc_v * inc_half.y, c + inc_v * inc_half.y]
    } else {
        let s = if dv > 0.0 { -1.0 } else { 1.0 };
        let c = inc_pos + inc_v * (s * inc_half.y);
        [c - inc_u * inc_half.x, c + inc_u * inc_half.x]
    };

    // Clip incident edge against the two side planes of the reference face.
    let max_pos_side = ref_pos.dot(side_dir) + side_extent;
    let (clipped1, count1) = clip_segment_to_line(incident_edge, side_dir, max_pos_side);
    if count1 < 2 {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        return Some(ContactManifold {
            normal,
            points: vec![ContactPoint {
                point: fallback_pt,
                r_a: fallback_pt - pos_a,
                r_b: fallback_pt - pos_b,
                penetration: min_overlap,
            }],
        });
    }

    let max_neg_side = ref_pos.dot(-side_dir) + side_extent;
    let (clipped2, count2) = clip_segment_to_line(clipped1, -side_dir, max_neg_side);

    let front_offset = face_center.dot(face_normal);
    let mut points = Vec::with_capacity(2);
    for v in clipped2.iter().take(count2) {
        let depth = front_offset - v.dot(face_normal);
        if depth >= -1e-6 {
            let clamped_depth = depth.max(0.0);
            let contact_pt = *v + face_normal * (0.5 * clamped_depth);
            points.push(ContactPoint {
                point: contact_pt,
                r_a: contact_pt - pos_a,
                r_b: contact_pt - pos_b,
                penetration: if clamped_depth > 0.0 { clamped_depth } else { min_overlap },
            });
        }
    }
    // ...
    Some(ContactManifold { normal, points })
}
```

---

## Worked Numerical Example: 4-Axis SAT, Clipping & Positional Correction

Let's walk two concrete overlapping boxes through every line of `collide_box_box` by hand. Choosing the classic $3:4:5$ rotation angle ($\cos\theta = 0.8,\; \sin\theta = 0.6$) makes every dot product and clipping intersection an **exact two-decimal number** with zero rounding fuzz.

### Input Geometry & Masses

- **Box A (heavy axis-aligned crate)**:
  - Center $\mathbf{p}_A = (0.00, 0.00)\,\text{m}$, size $\mathbf{s}_A = (2.00, 1.00)\,\text{m} \implies$ half-extents $\mathbf{h}_A = (1.00, 0.50)\,\text{m}$;
  - Angle $\theta_A = 0^\circ \implies \mathbf{u}_A = (1.0, 0.0),\; \mathbf{v}_A = (0.0, 1.0)$;
  - Mass $m_A = 3.0\,\text{kg} \implies$ inverse mass $w_A = \frac{1}{3}\,\text{kg}^{-1}$.
- **Box B (lighter tilted crate)**:
  - Center $\mathbf{p}_B = (1.50, 0.30)\,\text{m}$, size $\mathbf{s}_B = (1.60, 1.00)\,\text{m} \implies$ half-extents $\mathbf{h}_B = (0.80, 0.50)\,\text{m}$;
  - Rotation $\cos\theta_B = 0.8,\; \sin\theta_B = 0.6$ ($\theta_B \approx 36.87^\circ$) $\implies \mathbf{u}_B = (0.8, 0.6),\; \mathbf{v}_B = (-0.6, 0.8)$;
  - Mass $m_B = 1.0\,\text{kg} \implies$ inverse mass $w_B = 1.0\,\text{kg}^{-1}$.
- **Center offset**: $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A = (1.50, 0.30)\,\text{m}$.

---

### Step 1: Project Onto All 4 Candidate Axes

1. **Axis 1: $\mathbf{L}_1 = \mathbf{u}_A = (1.0, 0.0)$**
   - $r_A = 1.00(1) + 0.50(0) = 1.00\,\text{m}$
   - $r_B = 0.80|0.8| + 0.50|-0.6| = 0.64 + 0.30 = 0.94\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_A| = |1.50| = 1.50\,\text{m}$
   - $\text{overlap}(\mathbf{u}_A) = (1.00 + 0.94) - 1.50 = \mathbf{0.44\,\text{m}} > 0$
2. **Axis 2: $\mathbf{L}_2 = \mathbf{v}_A = (0.0, 1.0)$**
   - $r_A = 0.50\,\text{m}$
   - $r_B = 0.80|0.6| + 0.50|0.8| = 0.48 + 0.40 = 0.88\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{v}_A| = |0.30| = 0.30\,\text{m}$
   - $\text{overlap}(\mathbf{v}_A) = (0.50 + 0.88) - 0.30 = \mathbf{1.08\,\text{m}} > 0$
3. **Axis 3: $\mathbf{L}_3 = \mathbf{u}_B = (0.8, 0.6)$**
   - $r_A = 1.00|0.8| + 0.50|0.6| = 0.80 + 0.30 = 1.10\,\text{m}$
   - $r_B = 0.80\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_B| = |1.50(0.8) + 0.30(0.6)| = |1.20 + 0.18| = 1.38\,\text{m}$
   - $\text{overlap}(\mathbf{u}_B) = (1.10 + 0.80) - 1.38 = \mathbf{0.52\,\text{m}} > 0$
4. **Axis 4: $\mathbf{L}_4 = \mathbf{v}_B = (-0.6, 0.8)$**
   - $r_A = 1.00|-0.6| + 0.50|0.8| = 0.60 + 0.40 = 1.00\,\text{m}$
   - $r_B = 0.50\,\text{m}$
   - Raw dot product: $\mathbf{d} \cdot \mathbf{v}_B = 1.50(-0.6) + 0.30(0.8) = -0.90 + 0.24 = \mathbf{-0.66}$ (negative sign reveals $\mathbf{v}_B$ points B $\to$ A; $|\mathbf{d} \cdot \mathbf{v}_B| = 0.66\,\text{m}$)
   - $\text{overlap}(\mathbf{v}_B) = (1.00 + 0.50) - 0.66 = \mathbf{0.84\,\text{m}} > 0$

Summary across all four axes:

| Candidate Axis $\mathbf{L}$ | $r_A(\mathbf{L})$ | $r_B(\mathbf{L})$ | $|\mathbf{d} \cdot \mathbf{L}|$ | $\text{overlap}(\mathbf{L})$ | Verdict |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **$\mathbf{u}_A = (1.0, 0.0)$** | $1.00\,\text{m}$ | $0.94\,\text{m}$ | $1.50\,\text{m}$ | **$0.44\,\text{m}$** | **Minimum overlap (Winner!)** |
| $\mathbf{v}_A = (0.0, 1.0)$ | $0.50\,\text{m}$ | $0.88\,\text{m}$ | $0.30\,\text{m}$ | $1.08\,\text{m}$ | Deeper overlap |
| $\mathbf{u}_B = (0.8, 0.6)$ | $1.10\,\text{m}$ | $0.80\,\text{m}$ | $1.38\,\text{m}$ | $0.52\,\text{m}$ | Runner-up ($+0.08\,\text{m}$ larger) |
| $\mathbf{v}_B = (-0.6, 0.8)$ | $1.00\,\text{m}$ | $0.50\,\text{m}$ | $0.66\,\text{m}$ | $0.84\,\text{m}$ | Deeper (would flip to $(0.6, -0.8)$) |

### Step 2: Reference Face, Incident Edge & Side-Plane Clipping

- **Winning normal & depth**: $\mathbf{u}_A = (1.0, 0.0)$ wins with $d_{\min} = 0.44\,\text{m}$. Since $\mathbf{d} \cdot \mathbf{u}_A = +1.50 > 0$, $\mathbf{n} = (+1.0, 0.0)$ already points A $\to$ B.
- **Reference face (Box A's right face)**: $\mathbf{n}_{\text{face}} = (1, 0)$, $\mathbf{c}_{\text{face}} = (1.00, 0.00)$, $\mathbf{t}_{\text{side}} = (0, 1)$, spanning $y \in [-0.50, +0.50]$ at $x = 1.00$.
- **Incident edge (Box B's $-\mathbf{u}_B$ left face)**:
  Since $\mathbf{u}_B \cdot \mathbf{n}_{\text{face}} = +0.80$ beats $|\mathbf{v}_B \cdot \mathbf{n}_{\text{face}}| = 0.60$, we select the $-\mathbf{u}_B$ edge centered at $(1.50, 0.30) - 0.80(0.8, 0.6) = (0.86, -0.18)$ and extending $\pm 0.50\mathbf{v}_B = \pm(-0.30, 0.40)$:
  $$
  \mathbf{v}_0 = (1.16, -0.58), \qquad \mathbf{v}_1 = (0.56, 0.22)
  $$
- **Side-plane clips**:
  1. Top plane $y \le +0.50$: both $-0.58$ and $0.22$ lie inside $\implies$ keeps $[\mathbf{v}_0, \mathbf{v}_1]$.
  2. Bottom plane $y \ge -0.50$ ($-y \le 0.50$): $\mathbf{v}_0$ has $d_0 = 0.58 - 0.50 = +0.08 > 0$ (outside) while $\mathbf{v}_1$ has $d_1 = -0.22 - 0.50 = -0.72 \le 0$ (inside). Interpolation ratio:
     $$t = \frac{d_0}{d_0 - d_1} = \frac{0.08}{0.08 - (-0.72)} = \frac{0.08}{0.80} = 0.10$$
     Intersection with $y = -0.50$: $\mathbf{v}_0' = (1.16, -0.58) + 0.10(-0.60, 0.80) = \mathbf{(1.10, -0.50)}$.
- **Front-plane depth filter ($x \le 1.00$)**:
  - Vertex $\mathbf{v}_1 = (0.56, 0.22)$: penetration $\text{depth} = 1.00 - 0.56 = \mathbf{+0.44\,\text{m}} \ge 0$ $\implies$ **kept!** Box B's top-left corner has poked $0.44\,\text{m}$ inside Box A's right face, producing midpoint contact $\mathbf{c} = (0.56 + 0.22,\; 0.22) = \mathbf{(0.78, 0.22)\,\text{m}}$.
  - Clipped point $\mathbf{v}_0' = (1.10, -0.50)$: $\text{depth} = 1.00 - 1.10 = -0.10\,\text{m} < 0$ (outside Box A) $\implies$ **discarded**.

### Step 3: Translational Positional Correction (Rotation Locked)

With rotation locked ($I^{-1} = 0$), total inverse mass is $w_A + w_B = \frac{1}{3} + 1 = \frac{4}{3}\,\text{kg}^{-1}$, giving mass shares $\frac{w_A}{w_A + w_B} = 0.25$ and $\frac{w_B}{w_A + w_B} = 0.75$:

$$
\begin{aligned}
\Delta \mathbf{p}_A &= -0.25 \times 0.44 \times (1.0, 0.0) = \mathbf{(-0.11, 0.00)\,\text{m}} \\
\Delta \mathbf{p}_B &= +0.75 \times 0.44 \times (1.0, 0.0) = \mathbf{(+0.33, 0.00)\,\text{m}}
\end{aligned}
$$

Geometric check: Box A's right face shifts left from $x = 1.00$ to $x = 0.89\,\text{m}$, while Box B's penetrating corner shifts right from $x = 0.56$ to $0.56 + 0.33 = \mathbf{0.89\,\text{m}}$—touching flush at $x = 0.89\,\text{m}$ with zero remaining overlap!

---

## Running `examples/part4_dynamic_boxes.rs`

Run the mixed crate-and-marble pour demo to watch all three narrowphase paths (`Circle-Circle`, `Circle-Box`, and `Box-Box` SAT) work side by side:

```bash
cargo run --example part4_dynamic_boxes
```

Every $0.14\,\text{s}$, the spawner alternates between dropping spheres (`ParticleBundle`) and dynamic crates (`DynamicBoxBundle`) onto two $\pm 18^\circ$ angled funnel shelves:

```rust
    if spawner.count.is_multiple_of(2) {
        commands.spawn((
            Mesh2d(spawner.box_mesh.clone()),
            MeshMaterial2d(spawner.box_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            DynamicBoxBundle {
                collider: BoxCollider::new(0.65, 0.65),
                restitution: Restitution(0.2),
                friction: Friction::coefficient(0.45),
                ..DynamicBoxBundle::new_with_pos_and_vel(pos, vel)
            },
        ));
    } else {
        commands.spawn((
            Mesh2d(spawner.ball_mesh.clone()),
            MeshMaterial2d(spawner.ball_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            ParticleBundle {
                collider: CircleCollider::new(0.32),
                restitution: Restitution(0.4),
                friction: Friction::coefficient(0.3),
                ..ParticleBundle::new_with_pos_and_vel(pos, vel)
            },
        ));
    }
```

````admonish tip title="Why Boxes Without Torque Look Like 'Ice-Hockey Bricks'"
Because `DynamicBoxBundle::default()` in `bevy_newton` already populates `MomentOfInertia::for_box(...)`, the crates in `part4_dynamic_boxes` tumble naturally off the funnel edges.
To witness the funny "ice-hockey brick" artifact from the end of Johan Helsing's Part 4, temporarily add one line to `DynamicBoxBundle` in `examples/part4_dynamic_boxes.rs`:
```rust
inertia: MomentOfInertia::LOCKED,
```
Re-run the demo: every crate freezes upright while sliding down the $18^\circ$ ramps, and crates overhanging $80\%$ past the edge of a lower crate hover stiffly in mid-air instead of tipping over! That uncanny stiffness is exactly what happens when collisions push centers of mass without applying rotational torque.
````

---

## Hands-On Experiments

1. **Compare locked-rotation "ice-hockey bricks" vs. tumbling crates**:
   Add `inertia: MomentOfInertia::LOCKED` to `DynamicBoxBundle` in `examples/part4_dynamic_boxes.rs`, watch overhanging crates refuse to tip over ledges, then remove the override to see rotational lever arms bring the pile back to life.
2. **Pour long wooden planks (`1.60 × 0.25`)**:
   Change both the rectangle mesh and `BoxCollider::new(0.65, 0.65)` to slender planks `(1.60, 0.25)`. Watch planks jam and bridge across the narrow funnel throat before collapsing under the weight of incoming marbles—testing 4-axis SAT and 2-point edge clipping on high-aspect-ratio bodies.
3. **Trace a deliberately broken SAT normal sign**:
   Inspect the normal-orientation check `if d.dot(normal) < 0.0 { normal = -normal; }` inside `collide_box_box` in `src/collision.rs`. Work out on paper (or in a unit test) what happens when Box B approaches Box A from the **left** ($\mathbf{p}_B = (-1.5, 0.0)$, $\mathbf{d} \cdot \mathbf{u}_A = -1.5 < 0$) if that sign flip is omitted: `solve_positions` pushes left-hand Box B rightward and right-hand Box A leftward, swallowing them through each other in a single frame!

Our narrowphase manifold now delivers exact contact points and lever arms `r_a` and `r_b`. Next, in Chapter 05, we put those lever arms to work—deriving **2D Rotational Dynamics, unit-circle rotors `Rot { cos, sin }`, generalized inverse mass, and modern Bevy body builders**!
