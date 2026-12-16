# 2D Rotational Dynamics & Body Builders

<!-- toc -->

At the end of Chapter 04's shelf-ledge experiment we ran straight into an uncanny physics glitch: drop a dynamic crate onto the corner of a narrow shelf so $70\%$ of its body hangs out over empty air, and the crate perches horizontally in mid-air like an upright "ice-hockey brick," refusing to tip; fire a heavy sphere into the far-right end of a floating wooden beam and the entire beam slides sideways without twisting a single degree.

The diagnosis is simple: so far our bodies possess only two translational degrees of freedom $(x, y)$ (`Pos`, `Vel`, `Mass`), and Chapter 02's `collide_circle_aabb` still assumes every rectangle sits upright. In this chapter we add the third degree of freedom of 2D rigid-body physics—**orientation $\theta$**.

![Off-center sphere impact striking the corner of a floating block and sending it spinning around its center of mass](images/ch05-spinning-bodies.png)

### Chapter Build Roadmap & Project Layout

Iterating directly on Chapter 04's crate engine in four progressive steps, we turn upright "ice-hockey bricks" into tumbling, tipping, cleanly stackable 2D rigid bodies:

1. **Step 1: Hand-Code `Rot { cos, sin }`, `MomentOfInertia` & the 3-Line Rotated `collide_circle_box` Payoff** — Create `src/rotation.rs` for our trig-free unit-circle rotor `Rot` (including both branches of half-angle `From<Rot> for Quat`), add `AngVel` and `MomentOfInertia` in `src/components.rs`, and watch Chapter 02's upright `collide_circle_aabb` in `src/collision.rs` handle arbitrarily rotated boxes with just 3 lines of `Rot::inv()` wrapping!
2. **Step 2: Add Rotation to `integrate`, `update_velocities` & `sync_transforms`** — In `src/integrator.rs`, advance `Rot` by `AngVel * h`, recover wrap-around-proof angular velocity via `prev_rot.0.inv().mul(*rot).as_angle() / h`, and copy `Quat::from(*r)` onto Bevy's `Transform`.
3. **Step 3: Evolve from Single-Point Rotational XPBD to the `2×2` Catto Block Solver** — Derive lever-arm cross products $\mathbf{r} \times \mathbf{n}$, contact velocity $\mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp$, and generalized inverse mass $w_{\text{eff}}$. First code and compile `v1` single-point rotational projection in `src/solver.rs` so off-center beam hits spin, then observe flat 2-point crate stacks wobble slightly under sequential corner solving and iterate to `v2`—the **`2×2` Simultaneous Block Solver** unpacked line by line.
4. **Step 4: Tame 14-Component Spawning (`#[require(...)]` & `src/builders.rs`), Hand-Calculate a Corner Hit & Bridge to 3D** — Refactor spawning boilerplate with [Bevy `0.20`](https://bevyengine.org/) Required Components and shape-coupled builders, launch `examples/part5_spinning.rs`, verify a `1 kg` ball hitting the `(1.0, 0.5)` corner of a `2 kg` beam down to the millimeter, and see how 2D rotors map directly to 3D unit quaternions, $3\times 3$ inertia tensors, and gyroscopic torque.

When we finish this chapter, your `my_xpbd/` workspace will have the following layout:

```text
my_xpbd/
├── Cargo.toml                  # (Unchanged from Ch 04: depends only on bevy = "0.20")
├── src/
│   ├── lib.rs                  # [Modified] Register and re-export rotation & builders modules
│   ├── rotation.rs             # [New] 2D unit-circle rotor Rot { cos, sin }, PrevRot & zero-trig Quat
│   ├── components.rs           # [Modified] Add AngVel, MomentOfInertia & #[require(...)], move Bundles out
│   ├── collision.rs            # [Modified] Thread Rot & lever arms (r_a, r_b) into narrowphase & AABBs
│   ├── integrator.rs           # [Modified] Rotational integration, relative-rotor ω & Quat Transform sync
│   ├── solver.rs               # [Modified] Generalized inverse mass, 1-point rotational v1 -> 2×2 Catto v2
│   └── builders.rs             # [New] 14-component rigid-body Bundles & area-mass-inertia coupled Builders
└── examples/
    ├── ball.rs .. part4_dynamic_boxes.rs
    └── part5_spinning.rs       # [New] Off-center floating-beam impact & pre-spinning tumbling crates
```

---

## Step 1: Hand-Code `Rot { cos, sin }`, `MomentOfInertia` & Rotated Narrowphase

### 1. Thirty-Second Physical Intuition: Doors, Figure Skaters & Hollow Pipes

Before typing a line of Rust, ground torque and moment of inertia in three everyday experiences your hands already know:
- **Lever arms & torque (pushing a door hinge vs. the doorknob)**: Push a heavy door with $20\,\text{N}$ just $2\,\text{cm}$ from the hinge and it barely budges; push with the same $20\,\text{N}$ on the handle $80\,\text{cm}$ out and it swings wide (**$40\times$** the turning leverage). Shove inward straight along the door plank *toward* the hinge pin (line of force passing through the pivot) and the door never turns at all. **Torque** measures only the **perpendicular component** between lever arm $\mathbf{r}$ and the applied force—which is the exact geometry of the 2D cross product $\mathbf{r} \times \mathbf{n}$.
- **Moment of inertia (the spinning figure skater)**: When a skater spinning with arms outstretched pulls her arms tight against her chest, her mass doesn't change by a gram, yet her spin rate triples! Resistance to spinning—**moment of inertia $I = \sum m_i r_i^2$**—weights every bit of mass by the **square of its distance $r$ from the pivot**.
- **The ramp race (solid cylinder vs. thin hollow pipe)**: Release a $2\,\text{kg}$ solid cylinder and a $2\,\text{kg}$ thin hollow pipe of equal outer radius down a ramp and the solid cylinder wins every race: all $2\,\text{kg}$ of the pipe sits at full radius $r$ ($I = m r^2$), whereas half the solid disk's mass sits closer to the core ($I = \frac{1}{2} m r^2$), giving the pipe twice the rotational inertia!

### 2. Why Store `Rot { cos, sin }` Instead of Raw `f32` Radians?

Storing orientation as a raw angle `struct Rot(pub f32)` in radians looks tempting until it hits a 720 Hz inner substep loop:
1. **Repeated transcendental `sin_cos()` calls**: Rotating every local corner $(x, y)$ into world space evaluates $(x\cos\theta - y\sin\theta,\; x\sin\theta + y\cos\theta)$ across hundreds of pairs twelve times per frame;
2. **$2\pi$ wrap-around spikes at $\pm\pi$**: Suppose $\theta_{\text{prev}} = +3.13\,\text{rad}$ advances counter-clockwise by $+0.03\,\text{rad}$ across $\pi$ to $\theta = -3.123\,\text{rad}$. Naively dividing $(\theta - \theta_{\text{prev}}) / h$ sees a backward jump of $-6.253\,\text{rad}$ in $1.39\,\text{ms}$, injecting a **$-4500\,\text{rad/s}$** velocity explosion!

Just as 3D physics engines store unit quaternions rather than Euler angles, 2D engines store the unit-circle point $(\cos\theta, \sin\theta)$ directly in **`Rot { cos, sin }`**—a 2D rotor (unit complex number $z = \cos\theta + i\sin\theta$ with $\cos^2\theta + \sin^2\theta = 1$)!

![Unit-circle rotor complex multiplication and inverse rotation transforming Circle-OBB into local AABB space](images/svg/rotor-complex-multiplication.svg)

Create `my_xpbd/src/rotation.rs` for `Rot` and `PrevRot`, register `rotation` in `src/lib.rs`, and insert `AngVel`, `PreSolveAngVel`, and `MomentOfInertia` into `src/components.rs`:

**📄 File: `my_xpbd/src/rotation.rs` (new file: 2D unit-circle rotor `Rot`, trig-free `Quat` conversion, and `PrevRot`; click `👁️` to expand radian/degree aliases and trait impls)**
<!-- @step file="src/rotation.rs" action="write" -->
```rust
# use std::ops::Mul;
#
# use bevy::{math::Rot2, prelude::*};
#
/// 2D unit-circle rotor `(cos θ, sin θ)`: zero-trig vector transforms and immune to 2π wrap-around.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}
#
# impl Default for Rot {
#     fn default() -> Self {
#         Self::ZERO
#     }
# }

impl Rot {
    pub const ZERO: Self = Self { cos: 1.0, sin: 0.0 };
#     pub const IDENTITY: Self = Self::ZERO;

    #[inline]
    pub fn from_angle(radians: f32) -> Self {
        let (sin, cos) = radians.sin_cos();
        Self { cos, sin }
    }
#
#     #[inline]
#     pub fn from_radians(radians: f32) -> Self {
#         Self::from_angle(radians)
#     }
#
#     #[inline]
#     pub fn from_degrees(degrees: f32) -> Self {
#         Self::from_angle(degrees.to_radians())
#     }

    #[inline]
    pub fn as_angle(self) -> f32 {
        self.sin.atan2(self.cos)
    }
#
#     #[inline]
#     pub fn as_radians(self) -> f32 {
#         self.as_angle()
#     }
#
#     #[inline]
#     pub fn as_degrees(self) -> f32 {
#         self.as_angle().to_degrees()
#     }
#
#     #[inline]
#     pub fn cos(self) -> f32 {
#         self.cos
#     }
#
#     #[inline]
#     pub fn sin(self) -> f32 {
#         self.sin
#     }

    /// Compose two rotations (θ_self + θ_rhs) via unit-complex multiplication (c1 + i s1)(c2 + i s2).
    #[inline]
#     #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            cos: self.cos * rhs.cos - self.sin * rhs.sin,
            sin: self.sin * rhs.cos + self.cos * rhs.sin,
        }
    }

    /// Inverse rotation (-θ): complex conjugation flips only the sign of `sin`!
    #[inline]
    pub fn inv(self) -> Self {
        Self {
            cos: self.cos,
            sin: -self.sin,
        }
    }

    /// Rotate a 2D vector counter-clockwise by θ.
    #[inline]
    pub fn rotate_vec(self, vec: Vec2) -> Vec2 {
        Vec2::new(
            vec.x * self.cos - vec.y * self.sin,
            vec.x * self.sin + vec.y * self.cos,
        )
    }
#
#     #[inline]
#     pub fn rotate(self, vec: Vec2) -> Vec2 {
#         self.rotate_vec(vec)
#     }

    /// Project back onto the unit circle so thousands of substep multiplies never drift.
    #[inline]
    pub fn normalize(self) -> Self {
        let len_sq = self.cos * self.cos + self.sin * self.sin;
        if len_sq > 1e-12 {
            let inv_len = len_sq.sqrt().recip();
            Self {
                cos: self.cos * inv_len,
                sin: self.sin * inv_len,
            }
        } else {
            Self::ZERO
        }
    }
}
#
# impl Mul<Rot> for Rot {
#     type Output = Rot;
#
#     #[inline]
#     fn mul(self, rhs: Rot) -> Self::Output {
#         Self::mul(self, rhs)
#     }
# }

impl From<Rot> for Quat {
    /// Algebraic half-angle conversion to a Z-axis unit quaternion with zero `atan2` or `sin_cos` calls!
    #[inline]
    fn from(rot: Rot) -> Self {
        let rot = rot.normalize();
        if rot.cos >= 0.0 {
            let t = 1.0 + rot.cos;
            let d = (t * 2.0).sqrt().recip();
            Quat::from_xyzw(0.0, 0.0, rot.sin * d, t * d)
        } else {
            let t = 1.0 - rot.cos;
            let d = (t * 2.0).sqrt().recip();
            Quat::from_xyzw(0.0, 0.0, t * d, rot.sin * d)
        }
    }
}
#
# impl From<Rot> for Rot2 {
#     #[inline]
#     fn from(rot: Rot) -> Self {
#         Rot2::radians(rot.as_angle())
#     }
# }

/// Orientation at the start of the current substep (used to derive implicit angular velocity).
#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PrevRot(pub Rot);
```

Register and re-export `rotation` in `src/lib.rs`, then add `AngVel`, `PreSolveAngVel`, and `MomentOfInertia` into `src/components.rs`:

**📄 File: `my_xpbd/src/lib.rs` (register and re-export `rotation`)**
<!-- @step file="src/lib.rs" action="replace_between" start="pub mod collision;" end="pub use solver::*;" -->
```rust
pub mod collision;
pub mod components;
pub mod integrator;
pub mod rotation;
pub mod solver;

pub use collision::*;
pub use components::*;
pub use integrator::*;
pub use rotation::*;
pub use solver::*;
```

**📄 File: `my_xpbd/src/components.rs` (bring `rotation::{PrevRot, Rot}` into scope)**
<!-- @step file="src/components.rs" action="replace_between" start="use crate::" end=";" -->
```rust
use crate::{
    DEFAULT_SUBSTEPS, DELTA_TIME,
    rotation::{PrevRot, Rot},
};
```

**📄 File: `my_xpbd/src/components.rs` (insert `AngVel` and `PreSolveAngVel` right below `PreSolveVel`)**
<!-- @step file="src/components.rs" action="insert_after_item" item="struct PreSolveVel" -->
```rust
/// Angular velocity in `rad/s` (counter-clockwise positive) and pre-solve snapshot.
#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct AngVel(pub f32);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PreSolveAngVel(pub f32);
```

**📄 File: `my_xpbd/src/components.rs` (insert `MomentOfInertia` right below `impl Default for Mass`)**
<!-- @step file="src/components.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// Moment of inertia I (`kg·m²`): solid disk ½ m r², solid rectangle (1/12) m (w² + h²).
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct MomentOfInertia(pub f32);

impl MomentOfInertia {
    pub const LOCKED: Self = Self(0.0);

    #[inline]
    pub fn for_circle(mass: f32, radius: f32) -> Self {
        if mass > 0.0 && mass.is_finite() && radius > 0.0 {
            Self(0.5 * mass * radius * radius)
        } else {
            Self::LOCKED
        }
    }

    #[inline]
    pub fn for_box(mass: f32, size: Vec2) -> Self {
        if mass > 0.0 && mass.is_finite() && size.x > 0.0 && size.y > 0.0 {
            Self((1.0 / 12.0) * mass * size.length_squared())
        } else {
            Self::LOCKED
        }
    }

    #[inline]
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}

impl Default for MomentOfInertia {
    fn default() -> Self {
        Self(1.0)
    }
}
```

Unpack two subtle design choices in that block before moving on:

1. **Why `From<Rot> for Quat` splits into `if rot.cos >= 0.0` and `else` (and never divides by zero)**:
   Bevy's `Transform.rotation` expects the Z-axis unit quaternion $q = (0, 0, \sin\frac{\theta}{2}, \cos\frac{\theta}{2})$. From the half-angle identities $1 + \cos\theta = 2\cos^2\frac{\theta}{2}$ and $\sin\theta = 2\sin\frac{\theta}{2}\cos\frac{\theta}{2}$:
   - **When `rot.cos >= 0.0` ($\theta \in [-90^\circ, +90^\circ]$)**: $t = 1 + \cos\theta \ge 1.0$, keeping denominator $\sqrt{2t} = 2\cos\frac{\theta}{2} \ge \sqrt{2}$ safely away from zero so $w = \frac{t}{\sqrt{2t}} = \cos\frac{\theta}{2}$ and $z = \frac{\sin\theta}{\sqrt{2t}} = \sin\frac{\theta}{2}$.
   - **Why the `else` branch?** Near $\theta = \pm 180^\circ$ ($\cos\theta \to -1$), $1 + \cos\theta \to 0$ would divide $0 / 0$! Switching to $t = 1 - \cos\theta = 2\sin^2\frac{\theta}{2} > 1.0$ keeps $\sqrt{2t} = 2|\sin\frac{\theta}{2}| \ge \sqrt{2}$ equally well-conditioned, giving $z = \frac{t}{\sqrt{2t}}$ and $w = \frac{\sin\theta}{\sqrt{2t}}$ (since $+q$ and $-q$ represent the exact same 3D rotation). One `sqrt()`, zero inverse trig!
2. **Why orientation is a `Rot`, while angular velocity `AngVel(pub f32)` stays a scalar `f32`**:
   A unit-circle rotor repeats every $2\pi$ radians, so it cannot tell $\pi\,\text{rad/s}$ (half a turn per second) apart from $5\pi\,\text{rad/s}$ (two and a half turns per second)! Orientation lives on the compact circle $SO(2)$, whereas spin rate $\omega$ is unbounded. As long as a body turns less than $\pi\,\text{rad}$ *within one substep*—up to **360 revolutions per second** at $h = \frac{1}{720}\,\text{s}$—a plain `f32` tracks any spin speed cleanly.

### 3. Cross-Chapter Payoff: `Rot::inv()` Upgrades `collide_circle_aabb` in 3 Lines!

Remember `collide_circle_aabb` from Chapter 02, where `local_c = circle_pos - box_pos` and `local_c.clamp(-half, half)` handled exterior closest points and interior shallowest-face rescue?

Now that boxes can rotate to any `box_rot: Rot`, do we have to throw Chapter 02's math away and intersect circles against four tilted line segments? **Not a single line!** Viewed inside the rotated box's own local coordinate frame, the box is *still* an axis-aligned $[-\mathbf{h}, +\mathbf{h}]$ rectangle centered at the origin! Wrapping one `box_rot.inv().rotate_vec(...)` line before `clamp` and two `box_rot.rotate_vec(...)` lines at the exit promotes Chapter 02's code to full oriented-box collision:

Open `src/collision.rs`, import `rotation::Rot`, add the two center-to-contact lever-arm vectors `r_a = point - pos_a` and `r_b = point - pos_b` onto `ContactPoint` (matching the doorknob lever arm $\mathbf{r}$ from Step 1.1), and upgrade `collide_circle_aabb` in-place into `collide_circle_box`:

**📄 File: `my_xpbd/src/collision.rs` (update top imports to bring `rotation::Rot` into scope)**
<!-- @step file="src/collision.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    components::{Aabb, BoxCollider, CircleCollider, Collider, Mass, Pos, StaticBody, Vel},
    rotation::Rot,
};
```

**📄 File: `my_xpbd/src/collision.rs` (upgrade `ContactPoint` with lever-arm vectors `r_a` and `r_b`)**
<!-- @step file="src/collision.rs" action="replace_item" item="struct ContactPoint" -->
```rust
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoint {
    pub point: Vec2,
    pub r_a: Vec2, // <-- NEW: lever arm from Body A's center of mass (point - pos_a)
    pub r_b: Vec2, // <-- NEW: lever arm from Body B's center of mass (point - pos_b)
    pub penetration: f32,
}
```

**📄 File: `my_xpbd/src/collision.rs` (update `collide_circle_circle` to populate `r_a` and `r_b`; click `👁️` to expand unchanged distance check)**
<!-- @step file="src/collision.rs" action="replace_item" item="fn collide_circle_circle" -->
```rust
pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<ContactManifold> {
#     let ab = pos_b - pos_a;
#     let combined_radius = radius_a + radius_b;
#     let dist_sq = ab.length_squared();
#     if dist_sq >= combined_radius * combined_radius {
#         return None;
#     }
#
#     let (normal, penetration, point) = if dist_sq > 1e-12 {
#         let dist = dist_sq.sqrt();
#         let n = ab / dist;
#         let depth = combined_radius - dist;
#         (n, depth, pos_a + n * (radius_a - 0.5 * depth))
#     } else {
#         (Vec2::Y, combined_radius, pos_a)
#     };
#
    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - pos_a,
            r_b: point - pos_b,
            penetration,
        }],
    })
}
```

**📄 File: `my_xpbd/src/collision.rs` (upgrade and rename `collide_circle_aabb` in-place to `collide_circle_box`; click `👁️` to expand unchanged Chapter 02 clamping)**
<!-- @step file="src/collision.rs" action="replace_item" item="fn collide_circle_aabb" -->
```rust
pub fn collide_circle_box(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_rot: Rot, // <-- NEW: box's 2D rotor orientation
    box_size: Vec2,
) -> Option<ContactManifold> {
    let half = box_size * 0.5;
    // <-- NEW Line 1: pull circle center into the box's unrotated local frame!
    let local_c = box_rot.inv().rotate_vec(circle_pos - box_pos);

    // Clamping & interior rescue below are unchanged from Chapter 02 (click 👁️ to expand)
#     let clamped = local_c.clamp(-half, half);
#     let delta = local_c - clamped;
#     let dist_sq = delta.length_squared();
#
#     let (local_normal, penetration, local_point) = if dist_sq > 1e-12 {
#         if dist_sq >= circle_radius * circle_radius {
#             return None;
#         }
#         let dist = dist_sq.sqrt();
#         (-delta / dist, circle_radius - dist, clamped)
#     } else {
#         let dx = half.x - local_c.x.abs();
#         let dy = half.y - local_c.y.abs();
#         if dx < dy {
#             let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
#             (
#                 Vec2::new(-out_x, 0.0),
#                 circle_radius + dx,
#                 Vec2::new(out_x * half.x, local_c.y),
#             )
#         } else {
#             let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
#             (
#                 Vec2::new(0.0, -out_y),
#                 circle_radius + dy,
#                 Vec2::new(local_c.x, out_y * half.y),
#             )
#         }
#     };

    // <-- NEW Lines 2 & 3: rotate local normal and surface contact point back to world space!
    let normal = box_rot.rotate_vec(local_normal);
    let box_surface_point = box_pos + box_rot.rotate_vec(local_point);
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

And look how Chapter 04's `collide_box_box`, `collide_shapes`, and Chapter 03's `update_aabbs` snap into place right alongside it:
- **`collide_box_box(pos_a, rot_a: Rot, size_a, pos_b, rot_b: Rot, size_b)`** computes `u_a = rot_a.rotate_vec(Vec2::X)` and `v_a = rot_a.rotate_vec(Vec2::Y)` (and likewise for B) at the top—keeping all 80 lines of 4-axis SAT and clipping untouched while populating `r_a` and `r_b` on each `ContactPoint`!
- **`collide_shapes`** threads `rot_a` and `rot_b` into every arm, and in `(Collider::Box, Collider::Circle)` swaps `std::mem::swap(&mut pt.r_a, &mut pt.r_b)` right below `manifold.normal = -manifold.normal;` (because passing `(Circle B, Box A)` returned Circle B's lever arm in `r_a` and Box A's lever arm in `r_b`!).
- **`update_aabbs`** projects rotated box extents onto world $X$ and $Y$ using `rot.cos().abs()` and `rot.sin().abs()` with zero trig calls so a $4.0 \times 0.4$ plank rotated $90^\circ$ never pokes outside its broadphase `Aabb`:

**📄 File: `my_xpbd/src/collision.rs` (replace `collide_box_box` to take `rot_a: Rot` and `rot_b: Rot` and populate `r_a, r_b`; click `👁️` to expand unchanged Chapter 04 SAT & clipping)**
<!-- @step file="src/collision.rs" action="replace_item" item="fn collide_box_box" -->
```rust
pub fn collide_box_box(
    pos_a: Vec2,
    rot_a: Rot, // <-- NEW: Box A's rotor orientation
    size_a: Vec2,
    pos_b: Vec2,
    rot_b: Rot, // <-- NEW: Box B's rotor orientation
    size_b: Vec2,
) -> Option<ContactManifold> {
#     let half_a = size_a * 0.5;
#     let half_b = size_b * 0.5;
#
    // Compute rotated local axes via rotors; 4-axis SAT & clipping below are unchanged from Ch 04 (click 👁️)
    let u_a = rot_a.rotate_vec(Vec2::X);
    let v_a = rot_a.rotate_vec(Vec2::Y);
    let u_b = rot_b.rotate_vec(Vec2::X);
    let v_b = rot_b.rotate_vec(Vec2::Y);
#     let d = pos_b - pos_a;
#
#     let axes = [
#         (u_a, true, 0usize),
#         (v_a, true, 1usize),
#         (u_b, false, 0usize),
#         (v_b, false, 1usize),
#     ];
#
#     let mut min_overlap = f32::MAX;
#     let mut best_axis = u_a;
#     let mut ref_is_a = true;
#     let mut best_local_idx = 0usize;
#
#     for (axis, is_a, local_idx) in axes {
#         let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
#         let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
#         let dist = d.dot(axis).abs();
#         let overlap = proj_a + proj_b - dist;
#
#         if overlap <= 0.0 {
#             return None;
#         }
#
#         let bias = if is_a { 0.0 } else { 1e-5 };
#         if overlap < min_overlap - bias {
#             min_overlap = overlap;
#             best_axis = axis;
#             ref_is_a = is_a;
#             best_local_idx = local_idx;
#         }
#     }
#
#     let mut normal = best_axis;
#     if d.dot(normal) < 0.0 {
#         normal = -normal;
#     }
#
#     let (ref_pos, ref_u, ref_v, ref_half, ref_outward_dir, inc_pos, inc_u, inc_v, inc_half) =
#         if ref_is_a {
#             (pos_a, u_a, v_a, half_a, normal, pos_b, u_b, v_b, half_b)
#         } else {
#             (pos_b, u_b, v_b, half_b, -normal, pos_a, u_a, v_a, half_a)
#         };
#
#     let (face_normal, face_center, side_dir, side_extent) = if best_local_idx == 0 {
#         let sign = if ref_u.dot(ref_outward_dir) >= 0.0 {
#             1.0
#         } else {
#             -1.0
#         };
#         let fn_vec = ref_u * sign;
#         (fn_vec, ref_pos + fn_vec * ref_half.x, ref_v, ref_half.y)
#     } else {
#         let sign = if ref_v.dot(ref_outward_dir) >= 0.0 {
#             1.0
#         } else {
#             -1.0
#         };
#         let fn_vec = ref_v * sign;
#         (fn_vec, ref_pos + fn_vec * ref_half.y, ref_u, ref_half.x)
#     };
#
#     let du = inc_u.dot(face_normal);
#     let dv = inc_v.dot(face_normal);
#     let incident_edge = if du.abs() >= dv.abs() {
#         let s = if du > 0.0 { -1.0 } else { 1.0 };
#         let c = inc_pos + inc_u * (s * inc_half.x);
#         [c - inc_v * inc_half.y, c + inc_v * inc_half.y]
#     } else {
#         let s = if dv > 0.0 { -1.0 } else { 1.0 };
#         let c = inc_pos + inc_v * (s * inc_half.y);
#         [c - inc_u * inc_half.x, c + inc_u * inc_half.x]
#     };
#
#     let max_pos_side = ref_pos.dot(side_dir) + side_extent;
#     let (clipped1, count1) = clip_segment_to_line(incident_edge, side_dir, max_pos_side);
#     if count1 < 2 {
#         let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
#         return Some(ContactManifold {
#             normal,
#             points: vec![ContactPoint {
#                 point: fallback_pt,
#                 r_a: fallback_pt - pos_a,
#                 r_b: fallback_pt - pos_b,
#                 penetration: min_overlap,
#             }],
#         });
#     }
#
#     let max_neg_side = ref_pos.dot(-side_dir) + side_extent;
#     let (clipped2, count2) = clip_segment_to_line(clipped1, -side_dir, max_neg_side);
#
#     let front_offset = face_center.dot(face_normal);
#     let mut points = Vec::with_capacity(2);
    for v in clipped2.iter().take(count2) {
        let depth = front_offset - v.dot(face_normal);
        if depth >= -1e-6 {
            let clamped_depth = depth.max(0.0);
            let contact_pt = *v + face_normal * (0.5 * clamped_depth);
            points.push(ContactPoint {
                point: contact_pt,
                r_a: contact_pt - pos_a, // <-- NEW: populate contact lever arms
                r_b: contact_pt - pos_b,
                penetration: if clamped_depth > 0.0 {
                    clamped_depth
                } else {
                    min_overlap
                },
            });
        }
    }
#
#     if points.is_empty() {
#         let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
#         points.push(ContactPoint {
#             point: fallback_pt,
#             r_a: fallback_pt - pos_a,
#             r_b: fallback_pt - pos_b,
#             penetration: min_overlap,
#         });
#     }

    Some(ContactManifold { normal, points })
}
```

**📄 File: `my_xpbd/src/collision.rs` (replace `collide_shapes` to pass `Rot` and swap `(r_a, r_b)` on `(Box, Circle)`)**
<!-- @step file="src/collision.rs" action="replace_item" item="fn collide_shapes" -->
```rust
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
            // <-- Callback invariant: swapping (Circle B, Box A) returned B's lever arm in r_a and A's in r_b!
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

**📄 File: `my_xpbd/src/collision.rs` (replace `update_aabbs` to compute tight rotated-box AABBs with zero trig; click `👁️` to expand timestep setup)**
<!-- @step file="src/collision.rs" action="replace_item" item="fn update_aabbs" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn update_aabbs(
    time: Option<Res<Time<Fixed>>>,
    mut query: Query<(
        &mut Aabb,
        &Pos,
        Option<&Rot>, // <-- NEW: optional rotor orientation
        Option<&Vel>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
#     let dt = time
#         .map(|t| {
#             let d = t.delta_secs();
#             if d > 0.0 {
#                 d
#             } else {
#                 t.timestep().as_secs_f32()
#             }
#         })
#         .filter(|&d| d > 0.0)
#         .unwrap_or(DELTA_TIME);
#
    for (mut aabb, pos, rot, vel, col, circle, rbox) in &mut query {
#         let Some(shape) = Collider::resolve(col, circle, rbox) else {
#             continue;
#         };
        let rot = rot.copied().unwrap_or(Rot::ZERO);
#         let speed = vel.map_or(0.0, |v| v.0.length());
#         let margin = AABB_VEL_MARGIN_FACTOR * dt * speed;

        let half_extents = match shape {
            Collider::Circle { radius } => Vec2::splat(radius + margin),
            Collider::Box { size } => {
                let c = rot.cos().abs(); // <-- NEW: tight world AABB of a rotated rectangle, zero trig!
                let s = rot.sin().abs();
                let w = size.x * c + size.y * s;
                let h = size.x * s + size.y * c;
                Vec2::new(0.5 * w + margin, 0.5 * h + margin)
            }
        };

        aabb.min = pos.0 - half_extents;
        aabb.max = pos.0 + half_extents;
    }
}
```

---

## Step 2: Upgrade `integrate`, `update_velocities` & `sync_transforms`

After Step 1, our narrowphase and broadphase already know how to collide rotated boxes and report contact lever arms `(r_a, r_b)`—yet nothing in our substep loop actually advances `Rot` over time, recovers `AngVel` after constraint projection, or copies `Rot` onto Bevy's rendered `Transform`.

Now rewrite `src/integrator.rs` to thread `(Rot, PrevRot, AngVel, PreSolveAngVel)` through our inner substep integrator, implicit velocity update, and outer `Transform` sync:

**📄 File: `my_xpbd/src/integrator.rs` (replace file: rotational `integrate`, wrap-proof `update_velocities`, and `Quat` `sync_transforms`; click `👁️` to expand unchanged linear integration)**
<!-- @step file="src/integrator.rs" action="write" -->
```rust
# use bevy::prelude::*;
#
# use crate::{
#     components::{
#         AngVel, Gravity, Mass, Pos, PreSolveAngVel, PreSolveVel, PrevPos, StaticBody, SubstepDt,
#         Vel,
#     },
#     rotation::{PrevRot, Rot},
# };
#
# #[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    mut bodies: Query<
        (
            &mut Pos,
            &mut PrevPos,
            &mut Vel,
            Option<&mut PreSolveVel>,
            // <-- NEW: optional rotation tuple so point particles & rigid bodies coexist cleanly
            Option<(&mut Rot, &mut PrevRot, &mut AngVel, Option<&mut PreSolveAngVel>)>,
            &Mass,
        ),
        Without<StaticBody>,
    >,
) {
#     let h = sub_dt.0;
#     if h <= 0.0 {
#         return;
#     }
#
    for (mut pos, mut prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
#         if mass.inv() == 0.0 {
#             continue;
#         }
#
#         prev_pos.0 = pos.0;
#         vel.0 += gravity.0 * h;
#         pos.0 += vel.0 * h;
#         if let Some(mut pre_vel) = pre_solve_vel {
#             pre_vel.0 = vel.0;
#         }
#
        // <-- NEW: snapshot PrevRot, advance Rot by ω·h, and record PreSolveAngVel
        if let Some((mut rot, mut prev_rot, ang_vel, pre_solve_ang)) = rot_bundle {
            prev_rot.0 = *rot;
            if ang_vel.0 != 0.0 {
                *rot = rot.mul(Rot::from_angle(ang_vel.0 * h)).normalize();
            }
            if let Some(mut pre_ang) = pre_solve_ang {
                pre_ang.0 = ang_vel.0;
            }
        }
    }
}

# #[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<
        (
            &Pos,
            &PrevPos,
            &mut Vel,
            Option<&PreSolveVel>,
            Option<(&Rot, &PrevRot, &mut AngVel, Option<&PreSolveAngVel>)>,
            &Mass,
        ),
        Without<StaticBody>,
    >,
) {
#     let h = sub_dt.0;
#     if h <= 0.0 {
#         return;
#     }
    let inv_h = 1.0 / h;

    for (pos, prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
#         if mass.inv() == 0.0 {
#             continue;
#         }
#
#         if let Some(pre_v) = pre_solve_vel
#             && pos.0 == prev_pos.0 + pre_v.0 * h
#         {
#             vel.0 = pre_v.0;
#         } else {
#             vel.0 = (pos.0 - prev_pos.0) * inv_h;
#         }
#
        // <-- NEW: relative rotor ΔR = R_prev⁻¹ ⊗ R recovers implicit ω with zero ±π wrap bugs!
        if let Some((rot, prev_rot, mut ang_vel, pre_ang)) = rot_bundle {
            if let Some(pre_w) = pre_ang
                && (pre_w.0 == 0.0 && *rot == prev_rot.0)
            {
                ang_vel.0 = 0.0;
            } else {
                let delta_rot = prev_rot.0.inv().mul(*rot);
                ang_vel.0 = delta_rot.as_angle() * inv_h;
            }
        }
    }
}

pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
    for (mut transform, pos, rot) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
        if let Some(r) = rot {
            transform.rotation = Quat::from(*r); // <-- NEW: trig-free Z-quaternion copy
        }
    }
}
```

Trace `let delta_rot = pr.0.inv().mul(*r); w.0 = delta_rot.as_angle() * inv_h;` on that $\pm\pi$ wrap-around trap from Step 1:
- Suppose `prev_rot` sat at $+3.13\,\text{rad}$ and `rot` stepped $+0.03\,\text{rad}$ counter-clockwise across $\pi$ to $-3.123\,\text{rad}$.
- Complex multiplication `pr.0.inv().mul(*r)` evaluates the relative angle $(-3.123) - 3.13 \equiv +0.03\,\text{rad}$ directly on the unit circle, yielding `delta_rot = (cos 0.03, sin 0.03) ≈ (0.99955, +0.029995)`.
- Calling `.as_angle()` (`atan2`) on that small relative rotor returns `+0.03` every single time—without a single `rem_euclid(TAU)` hack anywhere in the engine!

---

## Step 3: Evolve from Single-Point Rotational XPBD to the `2×2` Block Solver

With `integrator.rs` wired up, any body spawned with an initial `AngVel` already spins smoothly in free flight—yet the instant it hits an obstacle, Chapter 04's `solver.rs` still pushes only `Pos` and ignores `Rot`, producing zero collision torque. That brings us to the central physics question of the chapter: when two bodies overlap at an off-center contact point, **how much of the correction translates their centers of mass and how much twists their orientations?**

### 1. Derive Lever-Arm Cross Products, Contact Velocity $\mathbf{v}_c$ & Generalized Inverse Mass $w_{\text{eff}}$

Define the **contact lever arm** from body center $\mathbf{p}$ to surface contact point $\mathbf{c}$ as $\mathbf{r} = \mathbf{c} - \mathbf{p}$. Embedding our 2D world in $z = 0$ with spin vector $\boldsymbol{\omega} = (0, 0, \omega)$:
1. **Total contact-point velocity $\mathbf{v}_c$**: Rotating around the center sweeps the tip of $\mathbf{r}$ at tangential velocity $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y,\; \omega r_x) = \omega \mathbf{r}^\perp$ (where $\mathbf{r}^\perp = (-r_y, r_x)$ is `r.perp()` in `glam`). Adding center translation $\mathbf{v}$ gives:
   $$
   \mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp
   $$
2. **2D scalar cross product (Z-torque)**: An impulse $\mathbf{J}$ applied at $\mathbf{r}$ exerts scalar torque:
   $$
   \mathbf{r} \times \mathbf{J} = r_x J_y - r_y J_x = \mathbf{r}^\perp \cdot \mathbf{J}
   $$

![Contact point velocity v_c = v + ω r⊥ combining center-of-mass velocity and rotational tangential sweep](images/svg/contact-point-velocity-perp.svg)

Suppose Body A and Body B overlap by depth $d > 0$ along unit normal $\mathbf{n}$ (A $\to$ B). Applying positional impulse $+\Delta\lambda_n\mathbf{n}$ to B and $-\Delta\lambda_n\mathbf{n}$ to A shifts both centers and twists both orientations:

$$
\begin{aligned}
\Delta\mathbf{p}_A &= -w_A \Delta\lambda_n \mathbf{n}, &\qquad \Delta\theta_A &= -I_A^{-1}(\mathbf{r}_A \times \mathbf{n})\Delta\lambda_n \\
\Delta\mathbf{p}_B &= +w_B \Delta\lambda_n \mathbf{n}, &\qquad \Delta\theta_B &= +I_B^{-1}(\mathbf{r}_B \times \mathbf{n})\Delta\lambda_n
\end{aligned}
$$

A small twist $\Delta\theta$ sweeps the contact tip by $\Delta\theta\,\mathbf{r}^\perp$, so canceling penetration $d$ along $\mathbf{n}$ (using $\mathbf{r}^\perp \cdot \mathbf{n} = \mathbf{r} \times \mathbf{n}$) requires:

$$
(\Delta\mathbf{c}_B - \Delta\mathbf{c}_A) \cdot \mathbf{n} = \Delta\lambda_n \left[ \underbrace{w_A + \frac{(\mathbf{r}_A \times \mathbf{n})^2}{I_A}}_{w_{\text{eff}, A}} + \underbrace{w_B + \frac{(\mathbf{r}_B \times \mathbf{n})^2}{I_B}}_{w_{\text{eff}, B}} \right] = d
$$

![Rigid body orientation Rot(cos θ, sin θ), contact lever arm r, torque cross product r × n, and angular correction Δθ](images/svg/rot-cos-sin-torque.svg)

Look at the payoff of Chapter 01's formulation: **our Chapter 01 impulse equation $\Delta\lambda_n = \frac{d}{w_A + w_B}$ keeps its exact algebraic form!** We simply replace linear inverse mass $w_i$ with **generalized inverse mass** $w_{\text{eff}, i} = w_i + I_i^{-1}(\mathbf{r}_i \times \mathbf{n})^2$:
- Dead-center or circle hit ($\mathbf{r} \times \mathbf{n} = 0$): the rotational term vanishes, reducing identically to Chapter 01's particle push;
- Tip hit on a long beam ($|\mathbf{r} \times \mathbf{n}| > 0$): $w_{\text{eff}}$ grows larger than $w_i$ because the tip yields easily by swinging away, trading center translation for angular spin!

Open `src/solver.rs`, update the top imports, and insert these three compact helpers right above `PhysicsSet`:

**📄 File: `my_xpbd/src/solver.rs` (update top imports to bring `AngVel`, `MomentOfInertia`, `PreSolveAngVel`, and `Rot` into scope)**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Gravity, Mass, MomentOfInertia, Pos,
        PreSolveAngVel, PreSolveVel, Restitution, StaticBody, SubstepCount, SubstepDt, Vel,
    },
    rotation::Rot,
};
```

**📄 File: `my_xpbd/src/solver.rs` (insert `cross_2d`, `contact_velocity`, and `generalized_inverse_mass` right above `PhysicsSet`)**
<!-- @step file="src/solver.rs" action="insert_before_item" item="enum PhysicsSet" -->
```rust
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}
```

### 2. Iteration `v1`: Upgrade `SolvedContact`, Code Point-by-Point Rotational Solving & Compile

To pass the lever arms `(r_a, r_b)` we populated on `ContactPoint` all the way into velocity restitution, upgrade Chapter 01's 3-tuple `Contacts(Vec<(Entity, Entity, Vec2)>)` in `src/solver.rs` to `SolvedContact`:

**📄 File: `my_xpbd/src/solver.rs` (replace `Contacts` with `SolvedContact` carrying lever arms `r_a` and `r_b`)**
<!-- @step file="src/solver.rs" action="replace_item" item="struct Contacts" -->
```rust
/// Resolved contact record passed from `solve_positions` into `solve_velocities`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub r_a: Vec2, // <-- NEW: lever arm from Body A's center of mass
    pub r_b: Vec2, // <-- NEW: lever arm from Body B's center of mass
    pub normal: Vec2,
}

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);
```

```admonish warning title="Callback Check: Swap (r_a, r_b) Inside collide_shapes's (Box, Circle) Arm!"
Recall `(Collider::Box, Collider::Circle)` in `src/collision.rs` -> `collide_shapes` from the end of Step 1! Because we passed `(Circle B, Box A)` into `collide_circle_box`, the returned `pt.r_a` held **Circle B's** lever arm and `pt.r_b` held **Box A's** lever arm!
That is why we placed `std::mem::swap(&mut pt.r_a, &mut pt.r_b)` directly below `manifold.normal = -manifold.normal;`. Forget that swap and Box A's long corner lever arm gets applied to Circle B, spinning impacts in wildly wrong directions!
```

Now let's write and compile our `v1` point-by-point rotational solver in three direct steps:
1. Reconstruct each body's true penetrated surface anchor from the manifold midpoint:
   `surface_ra = cp.r_a + normal * (0.5 * cp.penetration)` and `surface_rb = cp.r_b - normal * (0.5 * cp.penetration)` (since `normal` points A $\to$ B, Body A's poked surface sits half a penetration further along `+normal`, and Body B's sits half a penetration along `-normal`), caching `rot.inv().rotate_vec(...)` in body-local space;
2. Compute `dl = depth / (w_a + w_b)` and `impulse = dl * normal`, translating centers and twisting `rot_a` by `-inv_inertia_a * cross_2d(curr_ra, impulse)` and `rot_b` by `+inv_inertia_b * cross_2d(curr_rb, impulse)`;
3. In `solve_velocities`, replace `(vel_a - vel_b).dot(n)` with `(contact_velocity(vel_a, ang_vel_a, r_a) - contact_velocity(vel_b, ang_vel_b, r_b)).dot(n)` (and likewise for `pre_vn` using `PreSolveAngVel`), then run `cargo check`!

**📄 File: `my_xpbd/src/solver.rs` (insert `effective_inv_mass_inertia` right above `solve_positions`)**
<!-- @step file="src/solver.rs" action="insert_before_item" item="fn solve_positions" -->
```rust
#[inline]
fn effective_inv_mass_inertia(
    static_body: Option<&StaticBody>,
    mass: Option<&Mass>,
    inertia: Option<&MomentOfInertia>,
    has_rot: bool,
) -> (f32, f32) {
    if static_body.is_some() {
        return (0.0, 0.0);
    }
    let inv_m = mass.map_or(0.0, |m| m.inv());
    if inv_m == 0.0 {
        return (0.0, 0.0);
    }
    let inv_i = if has_rot {
        inertia.map_or(0.0, |i| i.inv())
    } else {
        0.0
    };
    (inv_m, inv_i)
}
```

**📄 File: `my_xpbd/src/solver.rs` (replace `solve_positions` with `v1` point-by-point rotational XPBD; click `👁️` to expand pair borrowing and shape resolution)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,         // <-- NEW: mutable rotor orientation
        Option<&Mass>,
        Option<&MomentOfInertia>, // <-- NEW: rotational inertia
        Option<&StaticBody>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
#     contacts.0.clear();
#
    for &(entity_a, entity_b) in &pairs.0 {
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
        let normal = manifold.normal;
        let mut local_anchors: Vec<(Vec2, Vec2)> = Vec::with_capacity(manifold.points.len());
        for cp in &manifold.points {
            let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
            let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
            local_anchors.push((
                rot_a.inv().rotate_vec(surface_ra),
                rot_b.inv().rotate_vec(surface_rb),
            ));
        }

        // v1: solve each contact point sequentially using generalized inverse mass
        for &(local_ra, local_rb) in &local_anchors {
            let (curr_ra, curr_rb) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
            let depth = ((pos_a + curr_ra) - (pos_b + curr_rb)).dot(normal);
            if depth > 0.0 {
                let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
                let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
                let denom = w_a + w_b;
                if denom > 1e-12 {
                    let dl = depth / denom;
                    let impulse = dl * normal;
                    pos_a -= inv_mass_a * impulse;
                    pos_b += inv_mass_b * impulse;
                    if inv_inertia_a > 0.0 {
                        rot_a = rot_a
                            .mul(Rot::from_angle(-inv_inertia_a * cross_2d(curr_ra, impulse)))
                            .normalize();
                    }
                    if inv_inertia_b > 0.0 {
                        rot_b = rot_b
                            .mul(Rot::from_angle(inv_inertia_b * cross_2d(curr_rb, impulse)))
                            .normalize();
                    }
                    let (r_a_final, r_b_final) =
                        (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
                    contacts.0.push(SolvedContact {
                        entity_a,
                        entity_b,
                        r_a: r_a_final,
                        r_b: r_b_final,
                        normal,
                    });
                }
            }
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

**📄 File: `my_xpbd/src/solver.rs` (replace `solve_velocities` with `v1` point-by-point rotational velocity restitution and verify compilation; click `👁️` to expand component extraction)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_velocities" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    mut bodies: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&mut AngVel>,       // <-- NEW: mutable angular velocity
        Option<&PreSolveAngVel>,   // <-- NEW: pre-solve angular velocity snapshot
        Option<&Mass>,
        Option<&MomentOfInertia>,  // <-- NEW: moment of inertia
        Option<&Restitution>,
        Option<&StaticBody>,
    )>,
) {
#     let h = sub_dt.0;
#     if h <= 0.0 {
#         return;
#     }
#     let bounce_threshold = 2.0 * gravity.0.length() * h;
#
    for c in &contacts.0 {
#         if c.entity_a == c.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([c.entity_a, c.entity_b]) else {
#             continue;
#         };
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.7, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.7, b.4, b.5, b.2.is_some());
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, c.r_a, c.normal);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, c.r_b, c.normal);
        let w_sum = w_a + w_b;
        if w_sum <= 1e-12 {
            continue;
        }
#
#         let vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
#         let ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);
#
#         let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
#         let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
#         let pre_ang_a = a.3.map_or(ang_vel_a, |w| w.0);
#         let pre_ang_b = b.3.map_or(ang_vel_b, |w| w.0);

        // Evaluate relative normal speed at the contact point via v + ω·r⊥
        let vn = (contact_velocity(vel_a, ang_vel_a, c.r_a)
            - contact_velocity(vel_b, ang_vel_b, c.r_b))
        .dot(c.normal);
        let pre_vn = (contact_velocity(pre_vel_a, pre_ang_a, c.r_a)
            - contact_velocity(pre_vel_b, pre_ang_b, c.r_b))
        .dot(c.normal);
#
#         let base_e = Restitution::combine(
#             a.6.copied().unwrap_or_default(),
#             b.6.copied().unwrap_or_default(),
#         );
#         let e = if pre_vn.abs() <= bounce_threshold {
#             0.0
#         } else {
#             base_e
#         };
        let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
        let delta_vn = (target_vn - vn).min(0.0);

        if delta_vn < 0.0 {
            let vel_impulse = (delta_vn / w_sum) * c.normal;
            if let Some(ref mut v_a) = a.0 {
                v_a.0 += inv_mass_a * vel_impulse;
            }
            if let Some(ref mut v_b) = b.0 {
                v_b.0 -= inv_mass_b * vel_impulse;
            }
            if let Some(ref mut w_a_mut) = a.2 {
                w_a_mut.0 += inv_inertia_a * cross_2d(c.r_a, vel_impulse);
            }
            if let Some(ref mut w_b_mut) = b.2 {
                w_b_mut.0 -= inv_inertia_b * cross_2d(c.r_b, vel_impulse);
            }
        }
    }
}
```

`cargo check --examples` passes cleanly! Once crates carry `Rot`, `PrevRot`, `AngVel`, and `MomentOfInertia` (which we bundle into builders in Step 4), **overhanging crates on Chapter 04's shelf ledges immediately catch torque on the corner fulcrum, tip, and tumble off the cliff!**

### 3. Hitting v1's Flat-Stack Wobble -> Iterating to the `2×2` Catto Block Solver

Now stack **5 flat upright crates in a neat vertical tower** and watch closely: why does a perfectly centered stack develop a faint left-right seesaw shimmer if you loop over `manifold.points` one corner at a time?

Look at what sequential point solving does on a flat 2-point contact (`pt 0` = left corner, `pt 1` = right corner):
- Pushing **left corner `0` first** applies an upward impulse to the left of the center of mass, **tilting a dead-level crate slightly clockwise**;
- Solving **right corner `1` second** now sees a deeper right corner and pushes back harder than corner `0`, breaking exact left-right symmetry!

How do [`Box2D`](https://box2d.org/), [`Rapier`](https://rapier.rs/), and [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) keep flat 2-point stacks dead level? With [Erin Catto](https://box2d.org/publications/)'s **$2\times 2$ Simultaneous Block Solver**: since a 2D face contact has at most 2 points (`0` and `1`), solve a $2\times 2$ linear system for **both impulses $(\Delta\lambda_0, \Delta\lambda_1)$ simultaneously**!

Applying $\Delta\lambda_0\mathbf{n}$ at corner `0` and $\Delta\lambda_1\mathbf{n}$ at corner `1` together couples the two corners through shared translation and shared rotation ($k_{01}$):

$$
\begin{bmatrix} k_{00} & k_{01} \\ k_{01} & k_{11} \end{bmatrix}
\begin{bmatrix} \Delta\lambda_0 \\ \Delta\lambda_1 \end{bmatrix}
=
\begin{bmatrix} d_0 \\ d_1 \end{bmatrix}
$$

where the diagonal entries are each corner's generalized inverse mass and $k_{01}$ is the cross-corner coupling:

$$
\begin{aligned}
k_{00} &= w_A + w_B + I_A^{-1}(\mathbf{r}_{A0}\times\mathbf{n})^2 + I_B^{-1}(\mathbf{r}_{B0}\times\mathbf{n})^2 \\
k_{11} &= w_A + w_B + I_A^{-1}(\mathbf{r}_{A1}\times\mathbf{n})^2 + I_B^{-1}(\mathbf{r}_{B1}\times\mathbf{n})^2 \\
k_{01} &= w_A + w_B + I_A^{-1}(\mathbf{r}_{A0}\times\mathbf{n})(\mathbf{r}_{A1}\times\mathbf{n}) + I_B^{-1}(\mathbf{r}_{B0}\times\mathbf{n})(\mathbf{r}_{B1}\times\mathbf{n})
\end{aligned}
$$

On a centered flat stack ($\mathbf{r}_{A0}\times\mathbf{n} = -\mathbf{r}_{A1}\times\mathbf{n}$ and $d_0 = d_1$), Cramer's rule yields $\Delta\lambda_0 \equiv \Delta\lambda_1$ to the last bit—zero net torque!

Upgrade `solve_positions` and `solve_velocities` in `src/solver.rs` to `v2`, handling both `pt_count == 1` and `pt_count == 2` via the `2×2` Catto block solver:

**📄 File: `my_xpbd/src/solver.rs` (upgrade `solve_positions` to `v2` with the `pt_count == 2` `2×2` Catto Simultaneous Block Solver; click `👁️` to expand unchanged `v1` single-point fallback)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_positions(
#     pairs: Res<CollisionPairs>,
#     mut contacts: ResMut<Contacts>,
#     mut bodies: Query<(
#         &mut Pos,
#         Option<&mut Rot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&StaticBody>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
#     )>,
# ) {
#     contacts.0.clear();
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
        // Query header, local surface anchor setup, and pt_count == 1 match v1 (click 👁️ to expand)
        let mut point_lambdas = vec![0.0f32; pt_count];
        let mut total_lambda = 0.0f32;
        let micro_passes = if pt_count > 1 { 4 } else { 1 };

        for _ in 0..micro_passes {
            if pt_count == 2 {
                // <-- NEW: 2×2 Catto Simultaneous Block Solver for exact flat-stack symmetry!
                let (lra0, lrb0, _) = local_anchors[0];
                let (lra1, lrb1, _) = local_anchors[1];
                let (ra0, rb0) = (rot_a.rotate_vec(lra0), rot_b.rotate_vec(lrb0));
                let (ra1, rb1) = (rot_a.rotate_vec(lra1), rot_b.rotate_vec(lrb1));

                let d0 = ((pos_a + ra0) - (pos_b + rb0)).dot(normal);
                let d1 = ((pos_a + ra1) - (pos_b + rb1)).dot(normal);

                let (rn_a0, rn_b0) = (cross_2d(ra0, normal), cross_2d(rb0, normal));
                let (rn_a1, rn_b1) = (cross_2d(ra1, normal), cross_2d(rb1, normal));

                let k00 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a0 * rn_a0
                    + inv_inertia_b * rn_b0 * rn_b0;
                let k11 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a1 * rn_a1
                    + inv_inertia_b * rn_b1 * rn_b1;
                let k01 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a0 * rn_a1
                    + inv_inertia_b * rn_b0 * rn_b1;

                let det = k00 * k11 - k01 * k01;
                let (mut dl0, mut dl1, mut solved_block) = (0.0f32, 0.0f32, false);

                if d0 > 0.0 && d1 > 0.0 && det > 1e-10 {
                    let cand0 = (k11 * d0 - k01 * d1) / det;
                    let cand1 = (k00 * d1 - k01 * d0) / det;
                    // Complementarity check: accept the 2×2 solve ONLY if both corners push (>= 0, never pull!)
                    if cand0 >= 0.0 && cand1 >= 0.0 {
                        dl0 = cand0;
                        dl1 = cand1;
                        solved_block = true;
                    }
                }
                // If one corner wants to lift off (cand < 0), fall back to pushing only the deeper pivot corner!
                if !solved_block {
                    if d0 >= d1 && d0 > 0.0 && k00 > 1e-12 {
                        dl0 = d0 / k00;
                    } else if d1 > 0.0 && k11 > 1e-12 {
                        dl1 = d1 / k11;
                    }
                }

                let dl_sum = dl0 + dl1;
                if dl_sum > 0.0 {
                    let (imp0, imp1) = (dl0 * normal, dl1 * normal);
                    let imp_total = imp0 + imp1;
                    pos_a -= inv_mass_a * imp_total;
                    pos_b += inv_mass_b * imp_total;
                    if inv_inertia_a > 0.0 {
                        let dtheta_a =
                            -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                        rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
                    }
                    if inv_inertia_b > 0.0 {
                        let dtheta_b =
                            inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
                        rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
                    }
                    point_lambdas[0] += dl0;
                    point_lambdas[1] += dl1;
                    total_lambda += dl_sum;
                }
            } else if pt_count == 1 {
                // Single-point rotational projection (identical to v1; click 👁️ to expand)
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
            }
        }
#
#         if total_lambda <= 0.0 {
#             continue;
#         }
#
#         for (idx, &(local_ra, local_rb, _init_depth)) in local_anchors.iter().enumerate() {
#             if point_lambdas[idx] <= 0.0 {
#                 continue;
#             }
#             let (r_a_final, r_b_final) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
#             contacts.0.push(SolvedContact {
#                 entity_a,
#                 entity_b,
#                 r_a: r_a_final,
#                 r_b: r_b_final,
#                 normal,
#             });
#         }
#
#         a.0.0 = pos_a;
#         b.0.0 = pos_b;
#         if let Some(ref mut ra_c) = a.1 {
#             **ra_c = rot_a;
#         }
#         if let Some(ref mut rb_c) = b.1 {
#             **rb_c = rot_b;
#         }
#     }
}
```

Check the two non-obvious lines inside that `pt_count == 2` block:
1. **Why test `if cand0 >= 0.0 && cand1 >= 0.0` before accepting the $2\times 2$ inverse?**
   Recall Chapter 03's complementarity rule (*dry wood pushes, never pulls like glue*)! Suppose a cannonball slams downward onto the left overhang of an upper crate: the crate wants to pivot around its left corner while its **right corner lifts into the air**. Solving a blind equality system would compute a negative glue force `cand1 < 0` yanking the right corner back down! Whenever either candidate goes negative, `!solved_block` falls back to pushing *only* the active deeper corner (`d0 / k00`), letting the crate pivot cleanly!
2. **Matching `2×2` block upgrade in `solve_velocities`**:
   Velocity restitution mirrors `solve_positions` directly—pairing consecutive same-normal `SolvedContact` entries (`if let Some(c2) = second`) and inverting the exact same `(k00, k11, k01)` $2\times 2$ matrix (`cand0 <= 0.0 && cand1 <= 0.0`) so flat drops rebound level:

**📄 File: `my_xpbd/src/solver.rs` (upgrade `solve_velocities` to `v2` with `2×2` block velocity restitution and verify compilation; click `👁️` to expand unchanged single-point fallback)**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_velocities" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_velocities(
#     sub_dt: Res<SubstepDt>,
#     gravity: Res<Gravity>,
#     contacts: Res<Contacts>,
#     mut bodies: Query<(
#         Option<&mut Vel>,
#         Option<&PreSolveVel>,
#         Option<&mut AngVel>,
#         Option<&PreSolveAngVel>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Restitution>,
#         Option<&StaticBody>,
#     )>,
# ) {
#     let h = sub_dt.0;
#     if h <= 0.0 {
#         return;
#     }
#     let bounce_threshold = 2.0 * gravity.0.length() * h;
#
    // Pair consecutive same-normal contacts on the same body pair for 2×2 block restitution (click 👁️ to expand)
    let mut ci = 0usize;
    while ci < contacts.0.len() {
        let first = contacts.0[ci];
        let second = contacts.0.get(ci + 1).copied().filter(|c2| {
            c2.entity_a == first.entity_a
                && c2.entity_b == first.entity_b
                && (c2.normal - first.normal).length_squared() < 1e-6
        });
        ci += if second.is_some() { 2 } else { 1 };
#
#         if first.entity_a == first.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([first.entity_a, first.entity_b]) else {
#             continue;
#         };
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.7, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.7, b.4, b.5, b.2.is_some());
#         if inv_mass_a + inv_inertia_a + inv_mass_b + inv_inertia_b <= 0.0 {
#             continue;
#         }
#
#         let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
#         let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);
#
#         let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
#         let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
#         let pre_ang_a = a.3.map_or(ang_vel_a, |w| w.0);
#         let pre_ang_b = b.3.map_or(ang_vel_b, |w| w.0);
#
#         let n = first.normal;
#         let base_e = Restitution::combine(
#             a.6.copied().unwrap_or_default(),
#             b.6.copied().unwrap_or_default(),
#         );
#
#         let compute_target_dvn =
#             |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
#                 let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
#                 let pre_vn = (contact_velocity(pre_vel_a, pre_ang_a, ra)
#                     - contact_velocity(pre_vel_b, pre_ang_b, rb))
#                 .dot(n);
#                 let e = if pre_vn.abs() <= bounce_threshold {
#                     0.0
#                 } else {
#                     base_e
#                 };
#                 let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
#                 (target_vn - vn).min(0.0)
#             };

        if let Some(c2) = second {
            let (ra0, rb0, ra1, rb1) = (first.r_a, first.r_b, c2.r_a, c2.r_b);
            let dvn0 = compute_target_dvn(ra0, rb0, vel_a, ang_vel_a, vel_b, ang_vel_b);
            let dvn1 = compute_target_dvn(ra1, rb1, vel_a, ang_vel_a, vel_b, ang_vel_b);

            let (rn_a0, rn_b0) = (cross_2d(ra0, n), cross_2d(rb0, n));
            let (rn_a1, rn_b1) = (cross_2d(ra1, n), cross_2d(rb1, n));

            let k00 = inv_mass_a
                + inv_mass_b
                + inv_inertia_a * rn_a0 * rn_a0
                + inv_inertia_b * rn_b0 * rn_b0;
            let k11 = inv_mass_a
                + inv_mass_b
                + inv_inertia_a * rn_a1 * rn_a1
                + inv_inertia_b * rn_b1 * rn_b1;
            let k01 = inv_mass_a
                + inv_mass_b
                + inv_inertia_a * rn_a0 * rn_a1
                + inv_inertia_b * rn_b0 * rn_b1;

            let det = k00 * k11 - k01 * k01;
            let (mut j0, mut j1, mut solved_block) = (0.0f32, 0.0f32, false);

            if dvn0 < 0.0 && dvn1 < 0.0 && det > 1e-10 {
                let cand0 = (k11 * dvn0 - k01 * dvn1) / det;
                let cand1 = (k00 * dvn1 - k01 * dvn0) / det;
                if cand0 <= 0.0 && cand1 <= 0.0 {
                    j0 = cand0;
                    j1 = cand1;
                    solved_block = true;
                }
            }
            if !solved_block {
                if dvn0 <= dvn1 && dvn0 < 0.0 && k00 > 1e-12 {
                    j0 = dvn0 / k00;
                } else if dvn1 < 0.0 && k11 > 1e-12 {
                    j1 = dvn1 / k11;
                }
            }

            if j0 < 0.0 || j1 < 0.0 {
                let (imp0, imp1) = (j0 * n, j1 * n);
                let imp_total = imp0 + imp1;
                vel_a += inv_mass_a * imp_total;
                vel_b -= inv_mass_b * imp_total;
                ang_vel_a += inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                ang_vel_b -= inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
            }
        } else {
            // Single-point velocity impulse fallback (identical to v1; click 👁️ to expand)
#             let (r_a, r_b) = (first.r_a, first.r_b);
#             let delta_vn = compute_target_dvn(r_a, r_b, vel_a, ang_vel_a, vel_b, ang_vel_b);
#             if delta_vn < 0.0 {
#                 let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, n);
#                 let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, n);
#                 let w_sum = w_a + w_b;
#                 if w_sum > 1e-12 {
#                     let vel_impulse = (delta_vn / w_sum) * n;
#                     vel_a += inv_mass_a * vel_impulse;
#                     vel_b -= inv_mass_b * vel_impulse;
#                     ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);
#                     ang_vel_b -= inv_inertia_b * cross_2d(r_b, vel_impulse);
#                 }
#             }
        }
#
#         if let Some(ref mut v_a) = a.0 {
#             v_a.0 = vel_a;
#         }
#         if let Some(ref mut v_b) = b.0 {
#             v_b.0 = vel_b;
#         }
#         if let Some(ref mut w_a) = a.2 {
#             w_a.0 = ang_vel_a;
#         }
#         if let Some(ref mut w_b) = b.2 {
#             w_b.0 = ang_vel_b;
#         }
    }
}
```

---

## Step 4: Refactor Spawning (`#[require(...)]` & Builders) + Worked Corner Trace

### 1. Tame the 14-Component Spawning Explosion in Bevy `0.20`

Our 2D rotational physics pipeline (`rotation` + `collision` + `integrator` + `2×2` block `solver`) is now mathematically complete! Before launching the interactive demo, one ergonomic hurdle remains: Chapter 04's bundles in `components.rs` still lack rotation fields, and a full dynamic crate now carries **14 components** (`Transform`, `Visibility`, `Pos`, `PrevPos`, `Rot`, `PrevRot`, `Vel`, `PreSolveVel`, `AngVel`, `PreSolveAngVel`, `Mass`, `MomentOfInertia`, `Restitution`, `Aabb`, plus a collider)! Writing raw struct literals every time you spawn a prop invites copy-paste bugs—especially forgetting to recompute `MomentOfInertia::for_box` when changing `size`.

In **Bevy `0.20`**, we combine native **Required Components (`#[require(...)]`)** with zero-macro **shape-coupled builders**:

```mermaid
flowchart TB
    subgraph Way1["Pattern 1: Bevy 0.20 #[require(...)] Tuples (Great for static props & custom entities)"]
        direction LR
        S["commands.spawn((StaticBody, Pos(p), rot, BoxCollider::new(w, h)))"] --> Auto["Bevy ECS auto-inserts Transform, Visibility, Restitution, Aabb"]
    end
    subgraph Way2["Pattern 2: DynamicBoxBuilder / DynamicCircleBuilder (Couples area mass, inertia & substep state)"]
        direction LR
        B["DynamicBoxBuilder::new(size).pos(p).vel(v).ang_vel(w).build()"] --> Calc["Couples Mass = w·h·ρ, I = m(w²+h²)/12, PrevPos = p - v·h, PrevRot = rot·Rot(-w·h)"]
    end
    Way1 ~~~ Way2
```

First, tidy up `my_xpbd/src/components.rs` so components stay pure while bundles and builders live in their own `src/builders.rs` module:
1. Delete the old translation-only `ParticleBundle` (plus `impl ParticleBundle`) and `StaticBoxBundle` from `my_xpbd/src/components.rs` so we can move their upgraded 14-field versions into `src/builders.rs`:
<!-- @step file="src/components.rs" action="delete_item" item="struct ParticleBundle" -->
<!-- @step file="src/components.rs" action="delete_item" item="impl ParticleBundle" -->
<!-- @step file="src/components.rs" action="delete_item" item="struct StaticBoxBundle" -->
2. Delete the old translation-only `DynamicBoxBundle` (plus `impl DynamicBoxBundle`) and the bottom-appended `Collider` (plus `impl Collider`) from `my_xpbd/src/components.rs` so we can place `Collider` right alongside `BoxCollider`:
<!-- @step file="src/components.rs" action="delete_item" item="struct DynamicBoxBundle" -->
<!-- @step file="src/components.rs" action="delete_item" item="impl DynamicBoxBundle" -->
<!-- @step file="src/components.rs" action="delete_item" item="enum Collider" -->
<!-- @step file="src/components.rs" action="delete_item" item="impl Collider" -->
3. Remove the old bare `DynamicBody` from the bottom of `my_xpbd/src/components.rs`, insert `Collider` right below `impl Default for BoxCollider`, and upgrade `DynamicBody` and `StaticBody` with Bevy `0.20`'s `#[require(...)]` declarations:
<!-- @step file="src/components.rs" action="delete_item" item="struct DynamicBody" -->

**📄 File: `my_xpbd/src/components.rs` (place `Collider` right below `impl Default for BoxCollider`)**
<!-- @step file="src/components.rs" action="insert_after_item" item="impl Default for BoxCollider" -->
```rust
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub enum Collider {
    Circle { radius: f32 },
    Box { size: Vec2 },
}

impl Collider {
    #[inline]
    pub const fn circle(radius: f32) -> Self {
        Self::Circle { radius }
    }

    #[inline]
    pub const fn rectangle(width: f32, height: f32) -> Self {
        Self::Box {
            size: Vec2::new(width, height),
        }
    }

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

**📄 File: `my_xpbd/src/components.rs` (replace `StaticBody` with `#[require(...)]`-equipped `DynamicBody` and `StaticBody`)**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBody" -->
```rust
#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[require(
    Transform,
    Visibility,
    Pos,
    PrevPos,
    Rot,
    PrevRot,
    Vel,
    PreSolveVel,
    AngVel,
    PreSolveAngVel,
    Mass,
    MomentOfInertia,
    Restitution,
    Aabb
)]
pub struct DynamicBody;

#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Aabb)]
pub struct StaticBody;
```

Now create `my_xpbd/src/builders.rs` containing the upgraded 14-field `ParticleBundle`, `DynamicBoxBundle`, `StaticBoxBundle` (now carrying `rot: Rot`), and our three shape-coupled builders (`DynamicCircleBuilder`, `DynamicBoxBuilder`, and `StaticBoxBuilder`):

**📄 File: `my_xpbd/src/builders.rs` (new file: 14-field `DynamicBoxBundle` and area-mass-inertia coupled `DynamicBoxBuilder`; click `👁️` to expand circle/static builders and chainable setters)**
<!-- @step file="src/builders.rs" action="write" -->
```rust
# use std::f32::consts::PI;
#
# use bevy::prelude::*;
#
# use crate::{
#     components::{
#         Aabb, AngVel, BoxCollider, CircleCollider, DEFAULT_SUB_DT, DynamicBody, Mass,
#         MomentOfInertia, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution, StaticBody, Vel,
#     },
#     rotation::{PrevRot, Rot},
# };
#
# #[derive(Bundle, Debug, Clone)]
# pub struct ParticleBundle {
#     pub marker: DynamicBody,
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub rot: Rot,
#     pub prev_rot: PrevRot,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub ang_vel: AngVel,
#     pub pre_solve_ang_vel: PreSolveAngVel,
#     pub mass: Mass,
#     pub inertia: MomentOfInertia,
#     pub collider: CircleCollider,
#     pub restitution: Restitution,
#     pub aabb: Aabb,
# }
#
# impl Default for ParticleBundle {
#     fn default() -> Self {
#         let radius = 0.5;
#         let mass = 1.0;
#         Self {
#             marker: DynamicBody,
#             pos: Pos::default(),
#             prev_pos: PrevPos::default(),
#             rot: Rot::ZERO,
#             prev_rot: PrevRot(Rot::ZERO),
#             vel: Vel::default(),
#             pre_solve_vel: PreSolveVel::default(),
#             ang_vel: AngVel::default(),
#             pre_solve_ang_vel: PreSolveAngVel::default(),
#             mass: Mass(mass),
#             inertia: MomentOfInertia::for_circle(mass, radius),
#             collider: CircleCollider::new(radius),
#             restitution: Restitution::default(),
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# impl ParticleBundle {
#     pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
#         Self {
#             pos: Pos(pos),
#             prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
#             vel: Vel(vel),
#             pre_solve_vel: PreSolveVel(vel),
#             ..Default::default()
#         }
#     }
# }
#
/// Upgrade Chapter 04's DynamicBoxBundle with rotor orientation, angular velocity, and inertia (14 fields).
#[derive(Bundle, Debug, Clone)]
pub struct DynamicBoxBundle {
    pub marker: DynamicBody,
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub rot: Rot,                          // <-- NEW: 2D rotor orientation
    pub prev_rot: PrevRot,                 // <-- NEW: substep-start orientation
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub ang_vel: AngVel,                   // <-- NEW: angular velocity (rad/s)
    pub pre_solve_ang_vel: PreSolveAngVel, // <-- NEW: pre-solve angular velocity snapshot
    pub mass: Mass,
    pub inertia: MomentOfInertia,          // <-- NEW: box moment of inertia I
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub aabb: Aabb,
}
#
# impl Default for DynamicBoxBundle {
#     fn default() -> Self {
#         let size = Vec2::ONE;
#         let mass = 1.0;
#         Self {
#             marker: DynamicBody,
#             pos: Pos::default(),
#             prev_pos: PrevPos::default(),
#             rot: Rot::ZERO,
#             prev_rot: PrevRot(Rot::ZERO),
#             vel: Vel::default(),
#             pre_solve_vel: PreSolveVel::default(),
#             ang_vel: AngVel::default(),
#             pre_solve_ang_vel: PreSolveAngVel::default(),
#             mass: Mass(mass),
#             inertia: MomentOfInertia::for_box(mass, size),
#             collider: BoxCollider::from_size(size),
#             restitution: Restitution::default(),
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# impl DynamicBoxBundle {
#     pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
#         Self {
#             pos: Pos(pos),
#             prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
#             vel: Vel(vel),
#             pre_solve_vel: PreSolveVel(vel),
#             ..Default::default()
#         }
#     }
# }
#
# #[derive(Bundle, Debug, Default, Clone)]
# pub struct StaticBoxBundle {
#     pub marker: StaticBody,
#     pub pos: Pos,
#     pub rot: Rot,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
#     pub aabb: Aabb,
# }
#
# #[derive(Debug, Clone)]
# pub struct DynamicCircleBuilder {
#     radius: f32,
#     pos: Vec2,
#     rot: Rot,
#     vel: Vec2,
#     ang_vel: f32,
#     density: f32,
#     explicit_mass: Option<f32>,
#     explicit_inertia: Option<MomentOfInertia>,
#     restitution: Restitution,
# }
#
# impl Default for DynamicCircleBuilder {
#     fn default() -> Self {
#         Self::new(0.5)
#     }
# }
#
# impl DynamicCircleBuilder {
#     pub fn new(radius: f32) -> Self {
#         Self {
#             radius: radius.max(1e-4),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             vel: Vec2::ZERO,
#             ang_vel: 0.0,
#             density: 1.0,
#             explicit_mass: None,
#             explicit_inertia: None,
#             restitution: Restitution::default(),
#         }
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn vel(mut self, vel: Vec2) -> Self {
#         self.vel = vel;
#         self
#     }
#
#     pub fn ang_vel(mut self, ang_vel: f32) -> Self {
#         self.ang_vel = ang_vel;
#         self
#     }
#
#     pub fn density(mut self, density: f32) -> Self {
#         self.density = density.max(1e-4);
#         self
#     }
#
#     pub fn mass(mut self, mass: f32) -> Self {
#         self.explicit_mass = Some(mass);
#         self
#     }
#
#     pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
#         self.explicit_inertia = Some(inertia);
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn build(self) -> ParticleBundle {
#         let mass_val = self
#             .explicit_mass
#             .unwrap_or(PI * self.radius * self.radius * self.density);
#         let inertia = self
#             .explicit_inertia
#             .unwrap_or_else(|| MomentOfInertia::for_circle(mass_val, self.radius));
#         let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
#         let prev_rot = self
#             .rot
#             .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
#             .normalize();
#
#         ParticleBundle {
#             marker: DynamicBody,
#             pos: Pos(self.pos),
#             prev_pos: PrevPos(prev_pos),
#             rot: self.rot,
#             prev_rot: PrevRot(prev_rot),
#             vel: Vel(self.vel),
#             pre_solve_vel: PreSolveVel(self.vel),
#             ang_vel: AngVel(self.ang_vel),
#             pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
#             mass: Mass(mass_val),
#             inertia,
#             collider: CircleCollider::new(self.radius),
#             restitution: self.restitution,
#             aabb: Aabb::default(),
#         }
#     }
# }

#[derive(Debug, Clone)]
pub struct DynamicBoxBuilder {
    size: Vec2,
    pos: Vec2,
    rot: Rot,
    vel: Vec2,
    ang_vel: f32,
    density: f32,
    explicit_mass: Option<f32>,
    explicit_inertia: Option<MomentOfInertia>,
    restitution: Restitution,
}
#
# impl Default for DynamicBoxBuilder {
#     fn default() -> Self {
#         Self::new(Vec2::ONE)
#     }
# }

impl DynamicBoxBuilder {
    pub fn new(size: Vec2) -> Self {
        Self {
            size: size.max(Vec2::splat(1e-4)),
            pos: Vec2::ZERO,
            rot: Rot::ZERO,
            vel: Vec2::ZERO,
            ang_vel: 0.0,
            density: 1.0,
            explicit_mass: None,
            explicit_inertia: None,
            restitution: Restitution::default(),
        }
    }
#
#     pub fn from_wh(width: f32, height: f32) -> Self {
#         Self::new(Vec2::new(width, height))
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn vel(mut self, vel: Vec2) -> Self {
#         self.vel = vel;
#         self
#     }
#
#     pub fn ang_vel(mut self, ang_vel: f32) -> Self {
#         self.ang_vel = ang_vel;
#         self
#     }
#
#     pub fn density(mut self, density: f32) -> Self {
#         self.density = density.max(1e-4);
#         self
#     }
#
#     pub fn mass(mut self, mass: f32) -> Self {
#         self.explicit_mass = Some(mass);
#         self
#     }
#
#     pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
#         self.explicit_inertia = Some(inertia);
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }

    // Chainable setters (.pos(), .rot(), .vel(), .ang_vel(), .mass(), ...) & circle/static builders collapsed (click 👁️)
    pub fn build(self) -> DynamicBoxBundle {
        // 1. Scale default mass by collider area × density so large crates weigh more than small blocks!
        let mass_val = self
            .explicit_mass
            .unwrap_or(self.size.x * self.size.y * self.density);
        // 2. Couple MomentOfInertia I = (1/12) m (w² + h²) automatically from final mass and size
        let inertia = self
            .explicit_inertia
            .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
        // 3. Rewind both PrevPos and PrevRot by one substep DEFAULT_SUB_DT!
        let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
        let prev_rot = self
            .rot
            .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
            .normalize();

        DynamicBoxBundle {
            marker: DynamicBody,
            pos: Pos(self.pos),
            prev_pos: PrevPos(prev_pos),
            rot: self.rot,
            prev_rot: PrevRot(prev_rot),
            vel: Vel(self.vel),
            pre_solve_vel: PreSolveVel(self.vel),
            ang_vel: AngVel(self.ang_vel),
            pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
            mass: Mass(mass_val),
            inertia,
            collider: BoxCollider::from_size(self.size),
            restitution: self.restitution,
            aabb: Aabb::default(),
        }
    }
}
#
# #[derive(Debug, Clone)]
# pub struct StaticBoxBuilder {
#     size: Vec2,
#     pos: Vec2,
#     rot: Rot,
#     restitution: Restitution,
# }
#
# impl StaticBoxBuilder {
#     pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             restitution: Restitution::default(),
#         }
#     }
#
#     pub fn from_wh(width: f32, height: f32) -> Self {
#         Self::new(Vec2::new(width, height))
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn build(self) -> StaticBoxBundle {
#         StaticBoxBundle {
#             marker: StaticBody,
#             pos: Pos(self.pos),
#             rot: self.rot,
#             collider: BoxCollider::from_size(self.size),
#             restitution: self.restitution,
#             aabb: Aabb::default(),
#         }
#     }
# }
```

Register `builders` in `src/lib.rs`, then create `my_xpbd/examples/part5_spinning.rs`—combining `#[require(...)]`-spawned tilted static ramps, a floating `2.0 kg` beam struck off-center at its right corner by a fast coral ball, and four pre-spinning tumbling crates:

**📄 File: `my_xpbd/src/lib.rs` (register and re-export `builders` and verify compilation)**
<!-- @step file="src/lib.rs" action="replace_between" start="pub mod collision;" end="pub use solver::*;" check="compile" -->
```rust
pub mod builders;
pub mod collision;
pub mod components;
pub mod integrator;
pub mod rotation;
pub mod solver;

pub use builders::*;
pub use collision::*;
pub use components::*;
pub use integrator::*;
pub use rotation::*;
pub use solver::*;
```

**📄 File: `my_xpbd/examples/part5_spinning.rs` (new file: off-center floating-beam impact and pre-spinning tumbling crates; click `👁️` to expand `main`, camera, and material handles)**
<!-- @step file="examples/part5_spinning.rs" action="write" check="compile" -->
```rust
# use bevy::prelude::*;
# use my_xpbd::*;
#
# fn main() {
#     App::new()
#         .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
#         .add_plugins((DefaultPlugins, NewtonPlugin))
#         .add_systems(Startup, setup)
#         .run();
# }
#
fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.02,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
#     let slate = materials.add(Color::srgb(0.24, 0.29, 0.39));
#     let amber = materials.add(Color::srgb(0.98, 0.66, 0.22));
#     let coral = materials.add(Color::srgb(0.96, 0.38, 0.46));
#     let cyan = materials.add(Color::srgb(0.20, 0.80, 0.96));
#
    // 1. Spawn floor and tilted static ramps using Bevy 0.20 #[require(...)] tuples
    for (pos, size, deg) in [
        (Vec2::new(0.0, -5.2), Vec2::new(18.0, 0.9), 0.0),
        (Vec2::new(-3.6, -1.2), Vec2::new(3.6, 0.4), -12.0),
        (Vec2::new(3.2, -2.4), Vec2::new(3.8, 0.4), 10.0),
    ] {
        let rot = Rot::from_degrees(deg);
        commands.spawn((
            StaticBody,
            Pos(pos),
            rot,
            BoxCollider::from_size(size),
            Restitution(0.25),
#             Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
#             MeshMaterial2d(slate.clone()),
#             Transform {
#                 translation: pos.extend(0.0),
#                 rotation: Quat::from(rot),
#                 ..default()
#             },
        ));
    }

    // 2. Floating 2.0 kg beam + fast 1.0 kg coral ball fired downward at x = 1.05 onto its right tip
    let beam_size = Vec2::new(2.4, 0.7);
    commands.spawn((
#         Mesh2d(meshes.add(Rectangle::new(beam_size.x, beam_size.y))),
#         MeshMaterial2d(amber.clone()),
        DynamicBoxBuilder::new(beam_size)
            .pos(Vec2::new(0.0, 2.8))
            .mass(2.0)
            .restitution(0.75)
            .build(),
    ));

    commands.spawn((
#         Mesh2d(meshes.add(Circle::new(0.35))),
#         MeshMaterial2d(coral),
        DynamicCircleBuilder::new(0.35)
            .pos(Vec2::new(1.05, 5.4))
            .vel(Vec2::new(0.0, -7.5))
            .mass(1.0)
            .restitution(0.8)
            .build(),
    ));

    // 3. Four tilted dynamic crates dropped with initial angular velocity
    let crate_size = Vec2::new(1.1, 0.7);
#     let crate_mesh = meshes.add(Rectangle::new(crate_size.x, crate_size.y));
    for (i, (pos, angle_deg, spin)) in [
        (Vec2::new(-4.8, 2.5), 28.0, -2.2),
        (Vec2::new(-2.1, 3.8), -35.0, 2.8),
        (Vec2::new(2.0, 1.8), 42.0, -1.8),
        (Vec2::new(4.6, 3.4), -22.0, 3.1),
    ]
    .into_iter()
    .enumerate()
    {
#         let mat = if i % 2 == 0 {
#             cyan.clone()
#         } else {
#             amber.clone()
#         };
        let rot = Rot::from_degrees(angle_deg);
        commands.spawn((
#             Mesh2d(crate_mesh.clone()),
#             MeshMaterial2d(mat),
#             Transform {
#                 translation: pos.extend(0.0),
#                 rotation: Quat::from(rot),
#                 ..default()
#             },
            DynamicBoxBuilder::new(crate_size)
                .pos(pos)
                .rot(rot)
                .ang_vel(spin)
                .restitution(0.3)
                .build(),
        ));
    }
}
```

Spawning an angled static ledge is now a compact tuple `(StaticBody, Pos(pos), rot, BoxCollider::from_size(size))`, while `DynamicBoxBuilder::new(size).pos(pos).rot(rot).ang_vel(spin).build()` keeps area mass, inertia, and `PrevRot` coupled automatically! Even better: re-run Chapter 04's `cargo run --example part4_dynamic_boxes` right now and watch those formerly frozen "ice-hockey bricks" catch the shelf corners, tip, and tumble!

```admonish note title="Complete Chapter Code & Verification"
Typing through Steps 1–4 produces the exact standalone Chapter 05 reference crate in the repository:
- **Standalone Chapter 05 Crate**: [**`chapters/ch05_spinning_builders`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch05_spinning_builders) (run `cargo run --example part5_spinning` directly inside that folder)
- **Direct Source Links**: [`src/rotation.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch05_spinning_builders/src/rotation.rs) · [`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch05_spinning_builders/src/solver.rs) · [`src/builders.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch05_spinning_builders/src/builders.rs) · [`examples/part5_spinning.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch05_spinning_builders/examples/part5_spinning.rs)
- **Full 8-Chapter Integrated Crate**: Top-level [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) extends this 2D rigid-body core across Chapters 06–08 with `Gizmos` / JSON snapshot debugging, Coulomb friction, and compliant distance joints. This chapter corresponds to Part 5 of [Johan Helsing](https://johanhelsing.studio/)'s original series, [Physics engine - Part 5: Spinning and body builders](https://johanhelsing.studio/posts/physics-05-rotation).
```

### 2. Worked Numerical Trace: `1 kg` Ball Hitting the `(1.0, 0.5)` Corner of a `2 kg` Box

Let's verify every millimeter of a concrete off-center impact on scratch paper to see how linear center shift and clockwise corner rotation team up to clear an overlap!

![Worked example geometry: 1 kg ball hitting the top-right corner of a floating 2 kg 2m × 1m box](images/svg/ch05-corner-impact-worked-example.svg)

- **Masses & Moments of Inertia**:
  - **Body A (floating `2.0 m × 1.0 m` box)**: $\mathbf{p}_A = (0, 0)\,\text{m}$, $\theta_A = 0$, top-right corner at $(1.00, 0.50)\,\text{m}$, $m_A = 2.00\,\text{kg} \implies w_A = \mathbf{0.50\,\text{kg}^{-1}}$;
    $$I_A = \frac{1}{12} \times 2.00 \times (2.00^2 + 1.00^2) = \frac{5}{6}\,\text{kg}\cdot\text{m}^2 \implies I_A^{-1} = \mathbf{1.20\,\text{kg}^{-1}\text{m}^{-2}}$$
  - **Body B (`1.0 kg` ball)**: $\mathbf{p}_B = (1.246, 0.828)\,\text{m}$, radius $r_B = 0.50\,\text{m}$, $m_B = 1.00\,\text{kg} \implies w_B = \mathbf{1.00\,\text{kg}^{-1}}$, $I_B = \frac{1}{2}(1.00)(0.50)^2 = \mathbf{0.125\,\text{kg}\cdot\text{m}^2}$.
- **Contact Geometry & Torque Cross Products**:
  - Clamping $\mathbf{p}_B$ to $[-1.0, +1.0] \times [-0.5, +0.5]$ hits $\mathbf{c}_{\text{box}} = (1.000, 0.500)\,\text{m}$; offset $\boldsymbol{\delta} = (0.246, 0.328)\,\text{m} = 0.082 \times (3, 4)$ gives $\|\boldsymbol{\delta}\| = \mathbf{0.41\,\text{m}}$;
  - Penetration $d = 0.50 - 0.41 = \mathbf{0.090\,\text{m}}$, unit normal (A $\to$ B) $\mathbf{n} = \frac{(0.246, 0.328)}{0.41} = \mathbf{(0.60, 0.80)}$;
  - Box lever arm $\mathbf{r}_A = (1.00, 0.50)\,\text{m} \implies \mathbf{r}_A \times \mathbf{n} = 1.00(0.80) - 0.50(0.60) = \mathbf{+0.50\,\text{m}}$;
  - Ball lever arm $\mathbf{r}_B = -0.50\mathbf{n} = (-0.30, -0.40)\,\text{m} \implies \mathbf{r}_B \times \mathbf{n} = (-0.30)(0.80) - (-0.40)(0.60) = \mathbf{0.00\,\text{m}}$ (a frictionless normal push passes straight through the sphere's center and imparts zero spin!).
- **Generalized Inverse Mass, Shifts & Angular Kick**:
  - $w_{\text{eff}, A} = 0.50 + 1.20 \times (0.50)^2 = \mathbf{0.80\,\text{kg}^{-1}}$ ($60\%$ more compliant at the corner than a dead-center hit!), $w_{\text{eff}, B} = \mathbf{1.00\,\text{kg}^{-1}} \implies w_{\text{eff}} = \mathbf{1.80\,\text{kg}^{-1}}$;
  - Multiplier $\lambda_n = \frac{0.090}{1.80} = \mathbf{0.050\,\text{kg}\cdot\text{m}}$, impulse $\Delta\mathbf{P} = \lambda_n\mathbf{n} = (0.030, 0.040)\,\text{kg}\cdot\text{m}$;
  - **Center shifts**: $\Delta\mathbf{p}_A = -0.50(0.030, 0.040) = \mathbf{(-0.015, -0.020)\,\text{m}}$ ($0.025\,\text{m}$ along $-\mathbf{n}$), $\Delta\mathbf{p}_B = \mathbf{(+0.030, +0.040)\,\text{m}}$ ($0.050\,\text{m}$ along $+\mathbf{n}$);
  - **Angular kick**: $\Delta\theta_A = -1.20 \times (0.50 \times 0.050) = \mathbf{-0.030\,\text{rad}} \approx \mathbf{-1.719^\circ}$ (clockwise!), $\Delta\theta_B = 0$.
- **Where Did the Missing `0.015 m` Go?**:
  Center shifts account for $0.025 + 0.050 = 0.075\,\text{m}$, while Box A's $-0.030\,\text{rad}$ clockwise twist ducks its top-right corner away along $-\mathbf{n}$ by $|\Delta\theta_A|(\mathbf{r}_A \times \mathbf{n}) = 0.030 \times 0.50 = \mathbf{0.015\,\text{m}}$:
  $$\underbrace{0.025\,\text{m}}_{\text{Box A COM shift}} + \underbrace{0.015\,\text{m}}_{\text{Box A corner rotation}} + \underbrace{0.050\,\text{m}}_{\text{Ball B COM shift}} = \mathbf{0.090\,\text{m}} = d$$
  Next, `update_velocities` ($h = \frac{1}{720}\,\text{s}$) turns $-0.030\,\text{rad}$ into $\omega_A = -0.030 \times 720 = -21.6\,\text{rad/s}$, sending the struck beam spinning clockwise!

---

## How Production Engines Do It: From 2D Rotors (`Box2D` / `Rapier`) to 3D Quaternions & Inertia Tensors

`Rot { cos, sin }` and generalized inverse mass aren't tutorial shortcuts—they are the exact 2D foundation that scales up into commercial 3D physics engines:

![Progression from 2D unit-circle rotor and scalar inertia to 3D unit quaternion and 3×3 inertia tensor](images/svg/ch05-2d-rotor-to-3d-quaternion.svg)

### 1. The Universal 2D Standard: `b2Rot` & `UnitComplex`

Why not store a 4-float $2\times 2$ rotation matrix? Beyond doubling memory, thousands of floating-point matrix multiplies drift out of orthogonality and shear rigid boxes into slanted parallelograms. Erin Catto's **`Box2D` (v2 and v3)** defines `typedef struct b2Rot { float c, s; } b2Rot;`, and Rust's [**`Rapier2D`**](https://rapier.rs/) ([`nalgebra::UnitComplex<f32>`](https://docs.rs/nalgebra/latest/nalgebra/geometry/type.UnitComplex.html)) and [**`Avian2D`**](https://github.com/Jondolf/avian) (`Rotation { cos, sin }`) store the exact same two-float unit complex rotor.

### 2. Stepping Up to 3D (`Jolt`, `PhysX 5`, `Rapier3D`, `Avian3D`)

Relax the 2D constraint ("bodies only spin around the screen-perpendicular $Z$ axis") so bodies can spin around *any* axis in 3D space, and every type we just coded maps 1-to-1 into 3D:

| Physical Quantity | 2D Engines ([`Box2D`](https://box2d.org/) / [`Rapier2D`](https://rapier.rs/) / [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)) | 3D Engines ([`Jolt`](https://github.com/jrouwe/JoltPhysics) / [`PhysX 5`](https://github.com/NVIDIA-Omniverse/PhysX) / [`Rapier3D`](https://rapier.rs/) / [`Avian3D`](https://github.com/Jondolf/avian)) | Why 3D Upgrades It This Way |
| :--- | :--- | :--- | :--- |
| **Orientation** | 2D unit rotor `Rot { cos, sin }` (2 floats on unit circle $S^1$) | **3D unit quaternion** `Quat(x, y, z, w)` (4 floats on 4D sphere $S^3$) | 3D Euler angles suffer **Gimbal Lock** at $\pm 90^\circ$ pitch; unit quaternions take 4 floats, never gimbal-lock, and renormalize cheaply. |
| **Angular Velocity** | Scalar `AngVel(f32)` (spin rate $\omega$ around $Z$) | **3D vector** `AngVel(Vec3)` ($\boldsymbol{\omega} = (\omega_x, \omega_y, \omega_z)$) | Vector direction defines the instantaneous 3D spin axis; $\|\boldsymbol{\omega}\|$ gives spin speed in $\text{rad/s}$. |
| **Moment of Inertia** | Scalar `MomentOfInertia(f32)` (one constant $I$) | **$3\times 3$ symmetric matrix (Inertia Tensor $\mathbf{I}$)** rotated via $\mathbf{I}_w^{-1} = \mathbf{R}\mathbf{I}_{\text{local}}^{-1}\mathbf{R}^T$ | Spinning a pencil like a drill bit takes tiny effort compared to flipping it end-over-end! 3D inertia depends on spin axis and rotates with the body. |
| **Generalized Inverse Mass** | $w_i + \dfrac{(\mathbf{r}_i \times \mathbf{n})^2}{I_i}$ | $w_i + (\mathbf{r}_i \times \mathbf{n})^T \mathbf{I}_{w,i}^{-1} (\mathbf{r}_i \times \mathbf{n})$ | Same physics: sandwich 3D torque $\mathbf{r}_i \times \mathbf{n}$ around world inverse inertia $\mathbf{I}_{w,i}^{-1}$. |

```admonish tip title="3D's Surprising Physics Bonus: Gyroscopic Torque & the Tennis-Racket Flip"
In 2D, a torque-free body spins at constant $\omega$ forever. Toss a tennis racket into the air spinning around its intermediate-length axis, however, and it **spontaneously flips $180^\circ$ mid-flight with zero external torque** (the **Dzhanibekov / Tennis-Racket Effect**)!
In 3D, Euler's equations pick up a nonlinear **gyroscopic torque** $\boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega})$ (identically zero in 2D because both vectors point along $Z$). Modern 3D engines (**`Jolt Physics`, `PhysX 5`, Erin Catto's implicit gyroscopic step, and `Avian3D`**) solve this gyroscopic term implicitly during integration so thrown footballs, boomerangs, and fast wheels precess realistically without blowing up numerically.
```

---

## Hands-On Experiments

1. **Dead-center hit vs. extreme tip hit**:
   In `examples/part5_spinning.rs`, move the coral projectile ball's initial X position from `1.05` to `0.0` (aimed straight through the beam's center of mass) to confirm $\mathbf{r}_A \times \mathbf{n} = 0$ yields pure vertical translation with zero spin—then sweep X across `0.5` and `1.15` to watch spin grow with lever arm.
2. **Figure-skater inertia distribution**:
   Keep `.mass(2.0)` fixed on the floating beam while comparing `.inertia(MomentOfInertia(0.15))` (mass concentrated near the hub) against `.inertia(MomentOfInertia(5.0))` (heavy lead weights at both ends).
3. **Zero-gravity orbital billiards**:
   Add `.insert_resource(Gravity(Vec2::ZERO))` to `App::new()` in `part5_spinning.rs` and watch the struck beam drift at constant linear velocity while spinning steadily around its center of mass in weightless space.

Our 2D rigid-body core now runs 12 substeps, clips 2-point SAT manifolds, and solves coupled rotational impulses! Soon, however, you will run headfirst into every physics programmer's classic debugging nightmare: **when a subtle normal sign or anchor glitch strikes on Substep 5 of Frame 142, a 60 FPS window flashes past in $16\,\text{ms}$ and launches the offending crate to the moon before `println!` can tell you what happened.**

In Chapter 06, we build X-ray vision and a time machine for our engine—hand-coding **live `Gizmos` contact vector overlays, frame-by-frame single-stepping, and deterministic JSON world snapshots**!
