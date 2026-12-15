# Dynamic Boxes & the Separating Axis Theorem (SAT)

<!-- toc -->

Flip back to the bottom of `solve_positions` at the end of Chapter 03 and look at the placeholder arm we left behind: `_ => None // Box-vs-Box arrives in Chapter 04 with 4-axis SAT!`. Across our first three chapters, `BoxCollider` only ever sat on immovable floors and walls (`StaticBody`). The instant we strip away `StaticBody` and drop **dynamic crates** under gravity, two roadblocks hit at once: first, every crate ghosts straight through the floor and through other crates because `_ => None` skips `(Box, Box)`; second, writing a separate solver system for every pairing (`circle-circle`, `circle-static-box`, `circle-dynamic-box`, `box-static-box`, `box-dynamic-box`) scales quadratically into unmaintainable spaghetti.

![Dynamic crates and spheres colliding mid-air and tumbling down angled shelves](images/ch04-dynamic-boxes.png)

### Chapter Build Roadmap

Building directly on Chapter 03's 12-substep loop, we dedicate this chapter's entire focus to **unified shape dispatch** and **2D box-vs-box collision geometry** (keeping rotational torque and spin shielded until Chapter 05 so we can nail the geometry without distractions):

1. **Step 1: Unified Collider Dispatch & `DynamicBoxBundle`** — Fold every shape combination into one `collide_shapes` entry point via `Collider::resolve`, unpacking the #1 physics-engine sign bug (`(Box, Circle)` normal negation) line by line.
2. **Step 2: Hand-Code `collide_box_box` v1 (4-Axis Separating Axis Theorem)** — Build intuition from parallel flashlight shadows, derive the oriented-box projection radius formula, write the 35-line 4-axis SAT test, and watch dynamic crates collide and stack on the floor.
3. **Step 3: Iterate to `ContactManifold` (Sutherland-Hodgman Edge Clipping)** — Spot what v1 is missing (*where* on the perimeter the boxes touched!), hand-code and trace the 22-line `clip_segment_to_line` helper first, then append Reference/Incident edge clipping to emit 1- or 2-point manifolds—and witness overhanging "ice-hockey bricks" refuse to tip off a shelf ledge.
4. **Step 4: Hand-Calculated `3:4:5` Trace & How Production Engines Do It** — Trace two overlapping rotated boxes through every dot product and clip ratio on paper, then see how production engines handle concave meshes (Compound Shapes, [`V-HACD`](https://github.com/kmammou/v-hacd), `TriMesh`) and divide duties between **SAT** and **GJK + EPA (Minkowski Difference)**.

---

## Step 1: Unified Shape Dispatch & `DynamicBoxBundle`

Notice one simplifying truth about collision response: whether a pair involves two spheres, a sphere and a crate, or two crates, **once geometry hands us a unit `normal` (pointing A $\to$ B) and a positive `depth`, the inverse-mass positional push is identical**! Only narrowphase contact detection cares about shapes.

### 1. Hand-Code `Collider` & `DynamicBoxBundle`

So entities can either keep attaching `CircleCollider` / `BoxCollider` from Chapters 01–02 or attach a single `Collider` enum, add `Collider::resolve` and `DynamicBoxBundle` to your components module:

```rust
/// Unified collider enum: attachable directly, or normalized from CircleCollider / BoxCollider.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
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

/// Marker and bundle for dynamic crates (translation-only (x, y) for now; rotation arrives in Ch 05!).
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct DynamicBody;

#[derive(Bundle, Debug, Default, Clone)]
pub struct DynamicBoxBundle {
    pub marker: DynamicBody,
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub mass: Mass,
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub aabb: Aabb,
}

impl DynamicBoxBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            // Chapter 03 substep invariant: step PrevPos back by one substep DEFAULT_SUB_DT!
            prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..Default::default()
        }
    }
}
```

Update `update_aabbs` and `collect_collision_pairs` from Chapter 03 to call `Collider::resolve(col, circle, rbox)` so entities carrying `Collider::Box { size }` get broadphase AABBs automatically.

### 2. First-Pass Dispatcher `collide_shapes` & the Normal-Sign Invariant

Collapse all four shape pairings into a single pure function `collide_shapes`. In our first iteration, keep Chapter 03's minimal return type `Option<(Vec2, f32)>` (`(normal, depth)`):

```rust
/// Unified narrowphase dispatch (v1): returned `normal` always points strictly from Body A to Body B!
pub fn collide_shapes(
    pos_a: Vec2,
    shape_a: Collider,
    pos_b: Vec2,
    shape_b: Collider,
) -> Option<(Vec2, f32)> {
    match (shape_a, shape_b) {
        (Collider::Circle { radius: rad_a }, Collider::Circle { radius: rad_b }) => {
            collide_circle_circle(pos_a, rad_a, pos_b, rad_b)
        }
        (Collider::Circle { radius }, Collider::Box { size }) => {
            collide_circle_aabb(pos_a, radius, pos_b, size)
        }
        (Collider::Box { size }, Collider::Circle { radius }) => {
            // <-- Critical sign flip: swapping (B, A) into collide_circle_aabb returns B -> A!
            let (normal_b_to_a, depth) = collide_circle_aabb(pos_b, radius, pos_a, size)?;
            Some((-normal_b_to_a, depth))
        }
        (Collider::Box { size: size_a }, Collider::Box { size: size_b }) => {
            // <-- NEW: 4-axis SAT box-vs-box check we are about to write in Step 2!
            collide_box_box(
                pos_a, Vec2::X, Vec2::Y, size_a,
                pos_b, Vec2::X, Vec2::Y, size_b,
            )
        }
    }
}
```

```admonish warning title="The #1 Physics Engine Bug: Forgetting to Negate the Swapped Normal"
Stare hard at `-normal_b_to_a` in the `(Collider::Box, Collider::Circle)` arm above!
`collide_circle_aabb(circle_pos, radius, box_pos, size)` treats its first argument (the circle) as Body A and its second argument (the box) as Body B. When Entity A is a box and Entity B is a circle, passing `(pos_b, ..., pos_a, ...)` produces a normal pointing **Circle B $\to$ Box A**!
Downstream, `solve_positions` unconditionally executes `a.pos -= w_a * impulse; b.pos += w_b * impulse;`. Omit that minus sign and the solver **sucks overlapping boxes and balls deeper into each other** across all 12 substeps, firing them off-screen at hundreds of meters per second!
**Engine-wide invariant: `normal` always points strictly from `entity_a` toward `entity_b`.**
```

Notice the parameters on `collide_box_box` in that fourth arm: even though our crates currently sit upright (`Vec2::X` and `Vec2::Y`), passing arbitrary orthonormal local axes `(u_a, v_a)` and `(u_b, v_b)` right from the start means our 4-axis SAT kernel will handle rotated boxes in Chapter 05 **without rewriting a single line of SAT geometry**!

---

## Step 2: Hand-Code `collide_box_box` v1 — The 4-Axis Separating Axis Theorem (SAT)

Now let's fill in `collide_box_box`: given two 2D boxes centered at $\mathbf{p}_A, \mathbf{p}_B$ with orthonormal local axes $(\mathbf{u}_A, \mathbf{v}_A)$, $(\mathbf{u}_B, \mathbf{v}_B)$ and full sizes $\mathbf{s}_A, \mathbf{s}_B$, how do we test whether they overlap and find the shortest pushout vector?

### 1. Convex Shapes & the Flashlight Shadow Intuition

Circles and rectangles share a geometric property that makes fast collision math possible: both are **convex shapes**. Stretch a rubber band around the outer corners of a rectangle and the band hugs all four edges without bridging across any inward dent (whereas an `L`-shaped Tetris block or `U`-shaped horseshoe has an inward bay, making it **concave**).

Project a convex polygon onto any line and its shadow is always **one unbroken interval**. Picture holding a parallel-beam flashlight in a dark room and casting shadows of two floating wooden rectangles onto a wall at various angles:
- **If you find even a single angle where a gap of light separates the two shadows on the wall**, the two rectangles cannot touch anywhere in 2D space! That wall line is a **separating axis**.
- **Conversely, if their shadows overlap along every candidate direction**, convexity guarantees the two boxes intersect—and the axis with the **smallest shadow overlap** is the shortest path to push them apart!

Do we need to sweep the flashlight through infinitely many angles? For convex polygons, geometry proves **we only ever need to test the edge normals of the two polygons**. Each rectangle has two pairs of parallel edges, giving Box A two local axes $(\mathbf{u}_A, \mathbf{v}_A)$ and Box B two local axes $(\mathbf{u}_B, \mathbf{v}_B)$. **Any 2D box-vs-box collision comes down to checking at most 4 unit axes!**

![4-axis OBB Separating Axis Theorem projection intervals and minimum overlap normal](images/svg/sat-box-box-contact.svg)

### 2. Three Lines of Algebra for Axis Overlap

Let box $X$ have half-extents $\mathbf{h}_X = (h_{X,x}, h_{X,y}) = \frac{1}{2}\mathbf{s}_X$. Its four corners sit at offsets $\pm h_{X,x}\mathbf{u}_X \pm h_{X,y}\mathbf{v}_X$ from center $\mathbf{p}_X$.

Dotting those four offsets against any unit test axis $\mathbf{L}$ ($\|\mathbf{L}\| = 1$), the corner reaching furthest along $\mathbf{L}$ is the one where both signs add positively, giving the box's **projected half-width (shadow radius)**:

$$
r_X(\mathbf{L}) = h_{X,x} |\mathbf{u}_X \cdot \mathbf{L}| + h_{X,y} |\mathbf{v}_X \cdot \mathbf{L}|
$$

Sanity-check two familiar cases:
- When $\mathbf{L} = \mathbf{u}_X$ (the box's own horizontal axis), $|\mathbf{u}_X \cdot \mathbf{u}_X| = 1$ and $|\mathbf{v}_X \cdot \mathbf{u}_X| = 0$, reducing immediately to $r_X(\mathbf{u}_X) = h_{X,x}$.
- When neither box is rotated ($\mathbf{u} = (1,0),\; \mathbf{v} = (0,1)$), the 4 axes collapse onto world $X$ and $Y$, reducing to standard AABB interval overlap!

With center-to-center vector $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$, the projected distance between centers along $\mathbf{L}$ is $|\mathbf{d} \cdot \mathbf{L}|$, so the signed shadow overlap is simply:

$$
\text{overlap}(\mathbf{L}) = r_A(\mathbf{L}) + r_B(\mathbf{L}) - |\mathbf{d} \cdot \mathbf{L}|
$$

### 3. Type & Unpack `collide_box_box` v1 (4-Axis SAT Only)

Translate those two equations straight into Rust:

```rust
/// Box-vs-Box narrowphase (v1): 4-axis SAT returning `(normal, min_overlap)`.
pub fn collide_box_box(
    pos_a: Vec2,
    u_a: Vec2,
    v_a: Vec2,
    size_a: Vec2,
    pos_b: Vec2,
    u_b: Vec2,
    v_b: Vec2,
    size_b: Vec2,
) -> Option<(Vec2, f32)> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;
    let d = pos_b - pos_a;

    // All 4 candidate separating axes: (unit_axis, belongs_to_a)
    let axes = [
        (u_a, true),
        (v_a, true),
        (u_b, false),
        (v_b, false),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;

    for (axis, is_a) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        // Any gap (overlap <= 0) proves a separating axis exists — exit immediately!
        if overlap <= 0.0 {
            return None;
        }

        // Coherence bias (1e-5): prefer Box A on ties so parallel stacks don't flip-flop
        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
        }
    }

    // Orient normal consistently from Body A toward Body B
    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    Some((normal, min_overlap))
}
```

Let's walk line by line through the **three subtle guards** inside those 35 lines:

1. **Why can `if overlap <= 0.0 { return None; }` return on the very first miss?**
   When two nearby rotated boxes pass diagonally inside overlapping broadphase AABBs without actually touching, Axis 1 or Axis 2 typically spots `overlap <= 0.0` right away, skipping the remaining projections altogether.
2. **What bug does `let bias = if is_a { 0.0 } else { 1e-5 };` prevent?**
   Stack two upright boxes flat on top of each other: `v_a = (0, 1)` and `v_b = (0, 1)` point along the exact same vertical line, so their mathematical overlaps are equal! With raw `overlap < min_overlap`, tiny `1e-7` floating-point rounding jitter can pick `v_a` on Substep 1 and `v_b` on Substep 2. Requiring Box B's axis to beat Box A's by at least `1e-5` ($10\,\mu\text{m}$) locks axis ownership steady across substeps—setting up flicker-free reference face selection in Step 3.
3. **Why check `if d.dot(normal) < 0.0 { normal = -normal; }` at the bottom?**
   Local axis `u_a = (1, 0)` always points right. When Box B sits to the right of Box A, $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$ also points right (`d.dot(normal) > 0`), so `(+1, 0)` already points A $\to$ B. **When Box B approaches from the left**, $\mathbf{d}$ points left (`d.dot(normal) < 0`); without flipping `normal` to `(-1, 0)`, `solve_positions` pulls both boxes backward through each other!

Plug `collide_shapes` into `solve_positions` and drop a pile of `DynamicBoxBundle` crates onto a static floor right now—**they land, bounce, collide with marbles, and stack without tunneling!**

### 4. Hitting v1's Limitation: Knowing *Which Way* to Push, Not *Where* We Hit

If crates already collide and stack, why iterate to v2?

Look at what `(normal, min_overlap)` threw away: **it has no idea *where* on the box boundary the contact happened!**
- When a tilted crate's **sharp corner pokes into** another crate's side, contact happens at **that 1 penetrating corner**—an off-center point whose distance from the center of mass determines which way the crate should spin in Chapter 05!
- When a flat crate **rests squarely on** a table or lower crate, contact spans an entire shared base segment bounded by **2 corner contact points**. Emit only a single imaginary center point and, the instant rotation turns on in Chapter 05, every flat crate balances precariously on a pinhead fulcrum like a seesaw!

Let's upgrade our narrowphase return type from `(Vec2, f32)` to a 1- or 2-point **`ContactManifold`**.

---

## Step 3: Iterate to `ContactManifold` — Sutherland-Hodgman Edge Clipping

Start by defining `ContactPoint` and `ContactManifold` in your collision module (following strict information hiding, we include only `point` and `penetration` right now—no premature lever-arm fields until Chapter 05 needs them):

```rust
/// Single contact point on a manifold (v1: world-space position and normal penetration depth).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoint {
    pub point: Vec2,
    pub penetration: f32,
}

/// Narrowphase contact manifold between Body A and Body B (`normal` points A -> B, 1 or 2 points).
#[derive(Debug, Clone, PartialEq)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}

impl ContactManifold {
    /// Deepest contact point (used by Chapter 04's translation-only positional push).
    #[inline]
    pub fn deepest(&self) -> ContactPoint {
        self.points
            .iter()
            .copied()
            .max_by(|a, b| a.penetration.total_cmp(&b.penetration))
            .expect("ContactManifold always contains at least one ContactPoint")
    }
}
```

Wrapping `collide_circle_circle` and `collide_circle_aabb` in `ContactManifold` takes two lines each (placing `point` halfway across the overlap along `normal`). The real geometric craft lies in **finding the 1 or 2 shared contact points of two overlapping boxes** using 2D **Sutherland-Hodgman Reference / Incident Face Clipping**. Rather than dumping a 100-line block on the page, let's build it cleanly in two bite-sized pieces: **Step 3a** (a 22-line segment clipper) and **Step 3b** (reference/incident face assembly).

![Reference vs incident face selection and Sutherland-Hodgman side-plane clipping for 1-point and 2-point manifolds](images/svg/sutherland-hodgman-clipping.svg)

### Step 3a: Hand-Code & Trace `clip_segment_to_line` (22 Lines)

Suppose a boundary wall defines the valid half-space $\mathbf{p} \cdot \mathbf{n}_{\text{plane}} \le \text{max\_offset}$ (points $\le \text{max\_offset}$ lie inside; points $> \text{max\_offset}$ stick out past the wall). Given a line segment `segment = [v0, v1]`, how do we chop off whatever sticks past the wall?

Type this 22-line helper first, then trace every branch:

```rust
/// Clip a 2D line segment `[v0, v1]` against the half-space `p · plane_normal <= max_offset`,
/// returning up to 2 kept endpoints and the valid vertex count (`0`, `1`, or `2`).
fn clip_segment_to_line(
    segment: [Vec2; 2],
    plane_normal: Vec2,
    max_offset: f32,
) -> ([Vec2; 2], usize) {
    let mut out = [Vec2::ZERO; 2];
    let mut count = 0;

    // 1. Signed distances to the boundary plane (<= 0 means inside, > 0 means outside)
    let d0 = segment[0].dot(plane_normal) - max_offset;
    let d1 = segment[1].dot(plane_normal) - max_offset;

    // 2. Keep any endpoint that already lies inside (or right on) the boundary plane
    if d0 <= 0.0 {
        out[count] = segment[0];
        count += 1;
    }
    if d1 <= 0.0 {
        out[count] = segment[1];
        count += 1;
    }

    // 3. If the segment straddles the plane (d0 and d1 have opposite signs), intersect the plane!
    if d0 * d1 < 0.0 && count < 2 {
        let t = d0 / (d0 - d1);
        out[count] = segment[0] + (segment[1] - segment[0]) * t;
        count += 1;
    }

    (out, count)
}
```

Unpack the two lines of math that do all the work:
- **Why does `d0 * d1 < 0.0` isolate straddling segments?**
  - Both inside ($d_0 \le 0,\; d_1 \le 0$): the first two `if`s keep both endpoints (`count == 2`), leaving the segment untouched.
  - Both outside ($d_0 > 0,\; d_1 > 0$): neither `if` fires and $d_0 \cdot d_1 > 0$, returning `count == 0` (clipped away completely).
  - Strictly one inside ($< 0$) and one outside ($> 0$): their product is strictly negative ($d_0 \cdot d_1 < 0$), so we compute the exact boundary crossing as our second output vertex!
- **Where does `let t = d0 / (d0 - d1);` come from?**
  Walking along $\mathbf{p}(t) = \mathbf{v}_0 + t(\mathbf{v}_1 - \mathbf{v}_0)$ for $t \in [0, 1]$, signed distance varies linearly: $d(t) = d_0 + t(d_1 - d_0)$. Setting $d(t) = 0$ at the boundary plane solves directly for $t$:
  $$
  d_0 + t(d_1 - d_0) = 0 \implies t(d_0 - d_1) = d_0 \implies t = \frac{d_0}{d_0 - d_1}
  $$
  Test it with numbers: clip from `x = 0.6` ($d_0 = -0.4$, inside $x \le 1.0$) to `x = 1.4` ($d_1 = +0.4$, outside). Then $t = \frac{-0.4}{-0.4 - 0.4} = \frac{-0.4}{-0.8} = 0.5$, landing right on $x = 1.0$ regardless of which endpoint was inside!

### Step 3b: Append Reference & Incident Clipping onto `collide_box_box`

Now bolt four clean clipping steps right onto the bottom of Step 2's 4-axis SAT function:

```mermaid
flowchart TD
    subgraph SAT["Stage 1: 4-Axis Separating Axis Test (Built in Step 2)"]
        direction LR
        Axes["① 4 unit axes<br/>u_a, v_a, u_b, v_b"] --> Loop["② Axis overlap<br/>r_A + r_B - |d·L|"]
        Loop -->|"Any <= 0"| Miss["Gap found<br/>return None"]
        Loop -->|"All > 0"| Flip["③ Pick min axis<br/>orient normal A -> B"]
    end
    subgraph Clip["Stage 2: Sutherland-Hodgman Clipping (Added in Step 3b)"]
        direction LR
        RefInc["① Reference Face<br/>& Incident Edge"] --> Side["② Side-plane clips<br/>±side_dir bounds"]
        Side --> Depth["③ Front depth filter<br/>keep depth >= 0"]
        Depth --> Out["④ ContactManifold<br/>1 or 2 points"]
    end
    SAT --> Clip
```

Here is `collide_box_box` v2 with `// <-- NEW:` markers showing every addition onto Step 2:

```rust
pub fn collide_box_box(
    pos_a: Vec2,
    u_a: Vec2,
    v_a: Vec2,
    size_a: Vec2,
    pos_b: Vec2,
    u_b: Vec2,
    v_b: Vec2,
    size_b: Vec2,
) -> Option<ContactManifold> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;
    let d = pos_b - pos_a;

    // <-- NEW third tuple slot `local_idx` (0 = local u-axis, 1 = local v-axis)
    let axes = [
        (u_a, true, 0usize),
        (v_a, true, 1usize),
        (u_b, false, 0usize),
        (v_b, false, 1usize),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;
    let mut ref_is_a = true;         // <-- NEW: did Box A or Box B own the winning axis?
    let mut best_local_idx = 0usize; // <-- NEW: was it that box's u-axis (0) or v-axis (1)?

    for (axis, is_a, local_idx) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        if overlap <= 0.0 {
            return None;
        }

        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
            ref_is_a = is_a;
            best_local_idx = local_idx;
        }
    }

    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    // ==================== NEW IN STEP 3b: EDGE CLIPPING ====================

    // ① Assign Reference Box (owner of winning SAT axis) vs. Incident Box (the other box).
    // Note `ref_outward_dir`: if A is Reference, outward toward B is `+normal`; if B is Reference, outward toward A is `-normal`!
    let (ref_pos, ref_u, ref_v, ref_half, ref_outward_dir, inc_pos, inc_u, inc_v, inc_half) =
        if ref_is_a {
            (pos_a, u_a, v_a, half_a, normal, pos_b, u_b, v_b, half_b)
        } else {
            (pos_b, u_b, v_b, half_b, -normal, pos_a, u_a, v_a, half_a)
        };

    // Extract the Reference Face: outward `face_normal`, `face_center`, tangent `side_dir`, half-length `side_extent`
    let (face_normal, face_center, side_dir, side_extent) = if best_local_idx == 0 {
        let sign = if ref_u.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_u * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.x, ref_v, ref_half.y)
    } else {
        let sign = if ref_v.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_v * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.y, ref_u, ref_half.x)
    };

    // ② Find the Incident Edge on the incident box most anti-parallel (most negative dot) to `face_normal`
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

    // ③ Clip the incident segment against the two perpendicular side walls (+side_dir and -side_dir)
    let max_pos_side = ref_pos.dot(side_dir) + side_extent;
    let (clipped1, count1) = clip_segment_to_line(incident_edge, side_dir, max_pos_side);
    if count1 < 2 {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        return Some(ContactManifold {
            normal,
            points: vec![ContactPoint { point: fallback_pt, penetration: min_overlap }],
        });
    }

    let max_neg_side = ref_pos.dot(-side_dir) + side_extent;
    let (clipped2, count2) = clip_segment_to_line(clipped1, -side_dir, max_neg_side);

    // ④ Front-plane depth filter: keep only clipped vertices that actually poked behind the reference face!
    let front_offset = face_center.dot(face_normal);
    let mut points = Vec::with_capacity(2);
    for v in clipped2.iter().take(count2) {
        let depth = front_offset - v.dot(face_normal);
        if depth >= -1e-6 {
            let clamped_depth = depth.max(0.0);
            // Midpoint between penetrating vertex `*v` and the reference face plane
            let contact_pt = *v + face_normal * (0.5 * clamped_depth);
            points.push(ContactPoint {
                point: contact_pt,
                penetration: if clamped_depth > 0.0 { clamped_depth } else { min_overlap },
            });
        }
    }

    if points.is_empty() {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        points.push(ContactPoint { point: fallback_pt, penetration: min_overlap });
    }

    Some(ContactManifold { normal, points })
}
```

Walk carefully through the **three geometric subtleties** in Stages ①–④:

1. **Why does Stage ② invert the sign in `let s = if du > 0.0 { -1.0 } else { 1.0 };`?**
   `face_normal` points *out* of the reference box toward the incident box. The face of the incident box crashing *into* the reference face must point **back against** `face_normal` (negative dot product)! So when `inc_u.dot(face_normal) > 0.0`, the `+inc_u` face points away from the collision, meaning the `-inc_u` face (`s = -1.0`) is the one facing into impact. Stepping `s * inc_half.x` reaches that edge's midpoint `c`, and `±inc_v * inc_half.y` expands its two corners!
2. **Why does Stage ③ clip against `±side_dir` walls instead of `face_normal`?**
   Picture a wide wooden plank resting atop a narrow stone pillar: the plank's bottom edge overhangs empty air on both left and right, so only the segment bracketed between the pillar's left wall (`-side_dir`) and right wall (`+side_dir`) actually touches stone! `clip_segment_to_line` trims those overhanging wings flush to the reference face's width.
3. **How does Stage ④'s `let depth = front_offset - v.dot(face_normal);` automatically distinguish 1-point corner hits from 2-point flat stacks?**
   `front_offset` is the plane offset of the reference surface along `face_normal`.
   - Any vertex `v` poked *inside* the reference box has `v.dot(face_normal) < front_offset`, yielding `depth > 0`!
   - In a corner-into-face impact, one clipped endpoint sits behind the face (`depth > 0`, kept) while the other floats outside in open air (`depth < 0`, discarded)—naturally emitting **1 contact point**!
   - In a flat face-on-face stack, both trimmed endpoints lie behind the reference face (`depth >= 0`, both kept)—naturally emitting **2 symmetric corner support points**!

### Wire `ContactManifold` into `solve_positions` & Spot the Shelf-Ledge Mystery

Update `collide_shapes` to return `Option<ContactManifold>` and resolve `manifold.deepest()` inside `solve_positions`:

```rust
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&Mass>,
        Option<&StaticBody>,
        Option<&Collider>,       // <-- NEW: unified Collider support
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };
        let Some(shape_a) = Collider::resolve(a.3, a.4, a.5) else { continue; };
        let Some(shape_b) = Collider::resolve(b.3, b.4, b.5) else { continue; };

        let w_a = if a.2.is_some() { 0.0 } else { a.1.map_or(0.0, |m| m.inv()) };
        let w_b = if b.2.is_some() { 0.0 } else { b.1.map_or(0.0, |m| m.inv()) };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        // <-- NEW: handles Circle-Circle, Circle-Box, Box-Circle, and Box-Box in one call!
        let Some(manifold) = collide_shapes(a.0.0, shape_a, b.0.0, shape_b) else {
            continue;
        };

        // Translation-only push using deepest point (looping both points would push flat boxes 2×!)
        let deepest = manifold.deepest();
        let impulse = (deepest.penetration / w_sum) * manifold.normal;
        a.0.0 -= w_a * impulse;
        b.0.0 += w_b * impulse;

        contacts.0.push((entity_a, entity_b, manifold.normal));
    }
}
```

Note why translation-only `solve_positions` pushes once with `manifold.deepest()` instead of looping over `manifold.points`: when a flat crate sinks $1\,\text{mm}$ into the floor at both left and right corners, translating the crate upward by $1\,\text{mm}$ clears *both* corners at once—pushing $1\,\text{mm}$ per point would overshoot to $2\,\text{mm}$!

Now try a quick experiment in your scene: place a narrow static shelf (`width = 3.0` centered at `x = 0.0`) and drop a `1.0 m`-wide `DynamicBoxBundle` from `x = 1.7`—so only $0.3\,\text{m}$ of its left base catches the shelf ledge while **$70\%$ of the crate overhangs thin air**!

Run `cargo run` and watch the comedy unfold: **the crate hits the shelf corner and perches dead-level in mid-air like an upright "ice-hockey brick," refusing to tip! Nudge it past `x = 2.0` and it slides straight down off the ledge like a frozen elevator without tilting a single degree!**

Why? Because our bodies still have only two translational degrees of freedom $(x, y)$—they cannot rotate yet! And those exact world-space `ContactPoint` coordinates we just clipped in Step 3b are the exact lever-arm anchors that will make overhanging crates tip and tumble in Chapter 05.

```admonish note title="Mapping to Companion Repo Files (bevy_newton)"
In the complete [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) crate, the code we just built maps directly to:
- **`src/components.rs`**: `Collider` and `Collider::resolve`;
- **`src/collision.rs`**: `ContactPoint`, `ContactManifold`, `clip_segment_to_line`, `collide_box_box`, and `collide_shapes` (where Chapter 05 adds `Rot` orientation arguments and `r_a, r_b` lever arms).

Run the mixed crate-and-marble funnel demo (to reproduce our translation-only "frozen ice-hockey bricks" inside the finished repo, temporarily pass `inertia: MomentOfInertia::LOCKED` on `DynamicBoxBundle` in `examples/part4_dynamic_boxes.rs`):
`cargo run --example part4_dynamic_boxes`

This chapter corresponds to Part 4 of [Johan Helsing](https://johanhelsing.studio/)'s original series, [Physics engine - Part 4: Dynamic boxes](https://johanhelsing.studio/posts/physics-04-dynamic-boxes). The original leaned on an external geometry crate for contact points; this book hand-codes 4-axis SAT and edge clipping instead.
```

---

## Step 4: Worked Numerical Trace — 4-Axis SAT, Clipping & Positional Push

Let's trace two concrete overlapping boxes through every dot product and clip ratio of `collide_box_box` by hand. Using the classic $3:4:5$ right-triangle angle ($\cos\theta = 0.8,\; \sin\theta = 0.6$) makes every intermediate value an **exact two-decimal number** with zero square-root rounding.

### Input Geometry & Masses

- **Box A (heavy upright crate)**:
  - Center $\mathbf{p}_A = (0.00, 0.00)\,\text{m}$, size $\mathbf{s}_A = (2.00, 1.00)\,\text{m} \implies$ half-extents $\mathbf{h}_A = (1.00, 0.50)\,\text{m}$;
  - Axes $\mathbf{u}_A = (1.0, 0.0),\; \mathbf{v}_A = (0.0, 1.0)$; mass $m_A = 3.0\,\text{kg} \implies w_A = \frac{1}{3}\,\text{kg}^{-1}$.
- **Box B (lighter tilted crate)**:
  - Center $\mathbf{p}_B = (1.50, 0.30)\,\text{m}$, size $\mathbf{s}_B = (1.60, 1.00)\,\text{m} \implies$ half-extents $\mathbf{h}_B = (0.80, 0.50)\,\text{m}$;
  - Tilted $\approx 36.87^\circ$ with $\mathbf{u}_B = (0.8, 0.6),\; \mathbf{v}_B = (-0.6, 0.8)$; mass $m_B = 1.0\,\text{kg} \implies w_B = 1.0\,\text{kg}^{-1}$.
- **Center offset**: $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A = (1.50, 0.30)\,\text{m}$.

### 1. Project Onto All 4 Candidate Axes

1. **Axis 1: $\mathbf{L}_1 = \mathbf{u}_A = (1.0, 0.0)$**
   - $r_A = 1.00(1) + 0.50(0) = 1.00\,\text{m}$, $r_B = 0.80|0.8| + 0.50|-0.6| = 0.64 + 0.30 = 0.94\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_A| = 1.50\,\text{m} \implies \text{overlap}(\mathbf{u}_A) = (1.00 + 0.94) - 1.50 = \mathbf{0.44\,\text{m}} > 0$
2. **Axis 2: $\mathbf{L}_2 = \mathbf{v}_A = (0.0, 1.0)$**
   - $r_A = 0.50\,\text{m}$, $r_B = 0.80|0.6| + 0.50|0.8| = 0.48 + 0.40 = 0.88\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{v}_A| = 0.30\,\text{m} \implies \text{overlap}(\mathbf{v}_A) = (0.50 + 0.88) - 0.30 = \mathbf{1.08\,\text{m}} > 0$
3. **Axis 3: $\mathbf{L}_3 = \mathbf{u}_B = (0.8, 0.6)$**
   - $r_A = 1.00|0.8| + 0.50|0.6| = 1.10\,\text{m}$, $r_B = 0.80\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_B| = |1.50(0.8) + 0.30(0.6)| = 1.38\,\text{m} \implies \text{overlap}(\mathbf{u}_B) = (1.10 + 0.80) - 1.38 = \mathbf{0.52\,\text{m}} > 0$
4. **Axis 4: $\mathbf{L}_4 = \mathbf{v}_B = (-0.6, 0.8)$**
   - $r_A = 1.00|-0.6| + 0.50|0.8| = 1.00\,\text{m}$, $r_B = 0.50\,\text{m}$
   - Raw dot $\mathbf{d} \cdot \mathbf{v}_B = 1.50(-0.6) + 0.30(0.8) = \mathbf{-0.66}$ (points B $\to$ A!), $\text{overlap}(\mathbf{v}_B) = 1.50 - 0.66 = \mathbf{0.84\,\text{m}} > 0$

| Candidate Axis $\mathbf{L}$ | $r_A(\mathbf{L})$ | $r_B(\mathbf{L})$ | $|\mathbf{d} \cdot \mathbf{L}|$ | $\text{overlap}(\mathbf{L})$ | Verdict |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **$\mathbf{u}_A = (1.0, 0.0)$** | $1.00\,\text{m}$ | $0.94\,\text{m}$ | $1.50\,\text{m}$ | **$0.44\,\text{m}$** | **Minimum overlap (Winner!)** |
| $\mathbf{v}_A = (0.0, 1.0)$ | $0.50\,\text{m}$ | $0.88\,\text{m}$ | $0.30\,\text{m}$ | $1.08\,\text{m}$ | Deeper overlap |
| $\mathbf{u}_B = (0.8, 0.6)$ | $1.10\,\text{m}$ | $0.80\,\text{m}$ | $1.38\,\text{m}$ | $0.52\,\text{m}$ | Runner-up ($+0.08\,\text{m}$ larger) |
| $\mathbf{v}_B = (-0.6, 0.8)$ | $1.00\,\text{m}$ | $0.50\,\text{m}$ | $0.66\,\text{m}$ | $0.84\,\text{m}$ | Deeper (would flip to $(0.6, -0.8)$) |

### 2. Edge Clipping & Translational Position Correction

- **Normal & Reference Face**: $\mathbf{u}_A = (1.0, 0.0)$ wins with $d_{\min} = 0.44\,\text{m}$ and $\mathbf{d} \cdot \mathbf{u}_A = +1.50 > 0 \implies \mathbf{n} = (+1.0, 0.0)$. Reference face is **Box A's right face**: $\mathbf{n}_{\text{face}} = (1, 0)$, $\mathbf{c}_{\text{face}} = (1.00, 0.00)$, $\mathbf{t}_{\text{side}} = (0, 1)$, spanning $y \in [-0.50, +0.50]$.
- **Incident Edge**: $\mathbf{u}_B \cdot \mathbf{n}_{\text{face}} = +0.80$ beats $|\mathbf{v}_B \cdot \mathbf{n}_{\text{face}}| = 0.60$ with `du > 0`, picking `s = -1.0` (Box B's $-\mathbf{u}_B$ edge) centered at $(1.50, 0.30) - 0.80(0.8, 0.6) = (0.86, -0.18)$ and extending $\pm 0.50\mathbf{v}_B = \pm(-0.30, 0.40)$:
  $$\mathbf{v}_0 = (1.16, -0.58), \qquad \mathbf{v}_1 = (0.56, 0.22)$$
- **Two side-plane clips**:
  1. Top wall $y \le +0.50$: both endpoints lie inside, kept unchanged.
  2. Bottom wall $-y \le +0.50$ ($y \ge -0.50$): $\mathbf{v}_0$ has $d_0 = 0.58 - 0.50 = +0.08 > 0$ (outside) while $\mathbf{v}_1$ has $d_1 = -0.22 - 0.50 = -0.72 \le 0$ (inside). `clip_segment_to_line` computes:
     $$t = \frac{d_0}{d_0 - d_1} = \frac{0.08}{0.08 - (-0.72)} = \frac{0.08}{0.80} = 0.10 \implies \mathbf{v}_0' = (1.16, -0.58) + 0.10(-0.60, 0.80) = \mathbf{(1.10, -0.50)}$$
- **Front-plane depth filter ($x \le 1.00$)**:
  - $\mathbf{v}_1 = (0.56, 0.22)$: $\text{depth} = 1.00 - 0.56 = \mathbf{+0.44\,\text{m}} \ge 0$ $\implies$ **kept!** Midpoint contact $\mathbf{c} = (0.56 + 0.22,\; 0.22) = \mathbf{(0.78, 0.22)\,\text{m}}$.
  - $\mathbf{v}_0' = (1.10, -0.50)$: $\text{depth} = 1.00 - 1.10 = -0.10\,\text{m} < 0$ (outside Box A) $\implies$ **discarded**.
- **Translational shift**: $w_A + w_B = \frac{1}{3} + 1 = \frac{4}{3}\,\text{kg}^{-1}$ splits $0.44\,\text{m}$ in a $0.25 : 0.75$ ratio:
  $$\Delta \mathbf{p}_A = -0.25 \times 0.44 \times (1, 0) = \mathbf{(-0.11, 0.00)\,\text{m}}, \qquad \Delta \mathbf{p}_B = +0.75 \times 0.44 \times (1, 0) = \mathbf{(+0.33, 0.00)\,\text{m}}$$
  Box A's right face moves to $x = 0.89\,\text{m}$ and Box B's leftmost corner moves to $0.56 + 0.33 = \mathbf{0.89\,\text{m}}$—flush with zero overlap!

---

## How Production Engines Do It: Concave Meshes, SAT vs. GJK + EPA & 3D Manifolds

Now that our 4-axis SAT clipper is up and running, let's see how commercial engines ([`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/), [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX), [`Jolt`](https://github.com/jrouwe/JoltPhysics), [`Bullet`](https://github.com/bulletphysics/bullet3)) scale narrowphase geometry to arbitrary game worlds.

### 1. Colliding Concave Shapes (Chairs, Rings & Canyon Terrain)

Core narrowphase solvers reject concave polygons because a `U`-shaped bowl dropped across a beam pierces the beam in two disconnected places at once, shattering single-interval assumptions. Production games handle concave art through three standard pipelines:
1. **Compound Shapes (preferred for dynamic props)**: Assemble a concave chair out of 6 simple convex primitives ("1 seat box + 1 backrest box + 4 capsule legs") attached to one rigid body. Designers in [Unity](https://unity.com/), [Unreal](https://www.unrealengine.com/), [Godot](https://godotengine.org/), `Jolt`, and `Rapier` prefer compound shapes because analytic primitives run fastest and produce jitter-free contact normals.
2. **Offline Convex Decomposition (`V-HACD`)**: For intricate dynamic meshes (fractured rock chunks or ornate weapons), asset pipelines run **V-HACD (Volumetric Hierarchical Approximate Convex Decomposition)** at import time, slicing concave meshes into fitted clusters of convex hulls.
3. **Static Triangle Meshes & Heightfields (`TriMesh` / `Heightfield`)**: Immovable world terrain keeps thousands of raw triangles indexed in a `BVH` tree—even though the canyon as a whole is concave, **each individual triangle is convex**, so moving bodies simply test the 2–3 nearby convex triangles!

### 2. The Two Narrowphase Pillars: SAT vs. GJK + EPA (Minkowski Difference)

Inside convex narrowphase, open `Bullet`, `PhysX`, `Jolt`, or `Rapier`'s [`Parry`](https://parry.rs/) library and you will find SAT working side-by-side with **GJK + EPA**:

![The two pillars of narrowphase collision: SAT flashlight axis projections vs GJK Minkowski Difference origin test](images/svg/ch04-sat-vs-gjk-minkowski.svg)

- **Separating Axis Theorem (SAT)**: For low-face-count primitives like 2D boxes (**4 axes**) or 3D boxes ($3 + 3 + 3\times 3 = \mathbf{15}$ axes), specialized SAT is branch-light straight-line dot products—zero iteration loops, immune to deep-penetration convergence failures, and directly paired with face clipping for clean multi-point manifolds.
- **Minkowski Difference & GJK + EPA (the general convex workhorse)**: When a 3D engine pairs cones, cylinders, capsules, and 64-vertex convex hulls, writing pairwise axis tables explodes. The 1988 [**GJK (Gilbert-Johnson-Keerthi)**](https://doi.org/10.1109/56.2083) algorithm reframes overlap around one equivalence: *"Shapes $A$ and $B$ share a point $\mathbf{p}$ if and only if the origin $(0,0) = \mathbf{p} - \mathbf{p}$ lies inside their **Minkowski Difference** $A \ominus B = \{\mathbf{a} - \mathbf{b} \mid \mathbf{a} \in A, \mathbf{b} \in B\}$!"* Asking each shape only for a 3-line **Support Function** (*"furthest point along direction $\mathbf{d}$"*), GJK walks a tiny triangle/tetrahedron toward $(0,0)$ in 3–5 steps; if $(0,0)$ lies strictly inside $A \ominus B$, **EPA (Expanding Polytope Algorithm)** inflates that simplex outward to find the closest exit wall.

Virtually every production engine therefore uses **hybrid dispatch**: analytic formulas and specialized **SAT** handle `Sphere`, `Capsule`, and `Box-Box` contacts (over $80\%$ of gameplay collisions), while **GJK + EPA** covers arbitrary convex hulls and swept shape casts.

```admonish info title="From 2D 2-Point Clipping to 3D 4-Point Manifold Reduction"
In 2D, **2 clipped endpoints** span an entire flat contact segment. In **3D engines (`PhysX`, `Bullet`, `Jolt`, `Rapier3D`)**, clipping one cube face against another can yield up to an 8-vertex polygon; 3D solvers run **manifold reduction**—keeping the deepest point plus the 3 vertices enclosing the **largest quad support area**—to distill every 3D face contact down to a stable **4-point manifold**, tagged with **Feature IDs** for cross-frame warm starting (Chapter 03).
```

---

## Hands-On Experiments

1. **Witness "ice-hockey bricks" vs. tumbling crates**:
   Run `cargo run --example part4_dynamic_boxes`; then open `examples/part4_dynamic_boxes.rs` and temporarily add `inertia: MomentOfInertia::LOCKED` to `DynamicBoxBundle` to reproduce our translation-only overhanging bricks side by side with full rotation!
2. **Jamming & arching with slender planks (`1.60 × 0.25`)**:
   Change both the rectangle mesh and `BoxCollider::new(0.65, 0.65)` in `part4_dynamic_boxes.rs` to `(1.60, 0.25)`. Watch long planks interlock into temporary arches across the narrow funnel throat before collapsing under incoming marbles.
3. **Break the SAT normal sign flip on purpose**:
   Temporarily comment out `if d.dot(normal) < 0.0 { normal = -normal; }` inside `collide_box_box` and send one crate into another from the **left**—watching the inverted normal pull both crates violently through each other within a single frame (then restore the line!).

Our `ContactManifold` now pinpoints exact world-space contact coordinates `point` for every collision. Next, in Chapter 05, we add the third degree of freedom of 2D rigid-body physics—hand-coding **unit-circle rotors `Rot { cos, sin }`, moment of inertia, generalized inverse mass, and [Bevy `0.20`](https://bevyengine.org/) body builders** so overhanging crates tip, spin, and tumble!
