# 2D Rotational Dynamics & Body Builders

<!-- toc -->

At the end of Chapter 04 we spotted an unmistakable tell of incomplete physics: lock a crate's rotational inertia (`MomentOfInertia::LOCKED`) and every falling box turns into an upright "ice-hockey brick." Fire a cannonball into the far-right tip of a floating wooden beam and the entire beam translates sideways without twisting a single degree; nudge a crate $75\%$ past the edge of a shelf and it hovers horizontally over thin air, refusing to tip.

Particles have only two translational degrees of freedom $(x, y)$. True 2D rigid bodies possess a third—**orientation $\theta$**. Off-center impacts exert torque around the center of mass, trading linear momentum for angular spin and making crates tumble, topple over ledges, and settle flat.

![Off-center sphere impact striking the corner of a floating block and sending it spinning around its center of mass](images/ch05-spinning-bodies.png)

In this chapter we build rotational dynamics from everyday physical intuition up to production 2D and 3D engine architecture:
1. Build zero-prerequisite intuition for **lever arms, torque, and moment of inertia** from pushing doors, spinning figure skaters, and rolling pipes;
2. Represent 2D orientation without trig calls or $2\pi$ wrap-around bugs using the unit-circle rotor **`Rot { cos, sin }`**, and see how `Box2D` and `Rapier` generalize this directly to **3D unit quaternions and $3\times 3$ inertia tensors** in `Jolt` and `PhysX`;
3. Transform circle-vs-box narrowphase and rotated broadphase AABBs cleanly via `Rot::inv()`;
4. Derive **moment of inertia $I$**, **2D scalar cross products $\mathbf{r} \times \mathbf{n}$**, **generalized inverse mass $w_{\text{eff}}$**, and **contact-point velocity $\mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp$** from first principles;
5. Replace sprawling bundle constructors with Bevy `0.20` **Required Components (`#[require(...)]`)** and ergonomic builders (`DynamicBoxBuilder`, `DynamicCircleBuilder`).

---

## Everyday Intuition for Rotational Physics: Doors, Figure Skaters & Hollow Pipes

Even if you haven't opened a mechanics textbook in years, your hands already know all three laws of rotational rigid-body physics from daily life:

1. **Lever Arms & Torque (Pushing a Door Near the Hinges vs. the Handle)**:
   Press a heavy wooden door with $20\,\text{N}$ of force just $2\,\text{cm}$ away from the hinges and it barely budges; press with the exact same $20\,\text{N}$ on the doorknob $80\,\text{cm}$ out and it swings open effortlessly—**40 times** the turning leverage! Direction matters just as much: shove hard inward along the edge of the door straight *toward* the hinge pin (so your line of force passes directly through the pivot) and the door never rotates at all. Physicists call this turning twist **torque**: it equals force multiplied strictly by the **perpendicular lever arm** from the pivot—which is the entire geometric meaning of the 2D cross product $\mathbf{r} \times \mathbf{F}$ we are about to write in Rust.
2. **Moment of Inertia (The Spinning Figure Skater)**:
   In linear motion, inertia depends solely on total mass $m$: a $2\,\text{kg}$ dumbbell and a $2\,\text{kg}$ broomstick resist linear acceleration identically. In rotation, watch a figure skater spinning slowly with arms outstretched: the instant she pulls her arms tight against her chest, her mass hasn't changed by a single gram, yet her spin speed triples! Resistance to spinning—**moment of inertia ($I = \sum m_i r_i^2$)**—weights every bit of mass by the **square of its distance $r$ from the rotation axis**. Spread mass outward and $r^2$ skyrockets, making the body sluggish to spin up and equally stubborn to stop.
3. **The Ramp Race (Solid Bowling Ball vs. Thin Hollow Pipe)**:
   Release a $2\,\text{kg}$ solid cylinder and a $2\,\text{kg}$ thin-walled hollow steel pipe of the exact same outer radius from the top of a ramp. The solid cylinder wins every single race! Why? All $2\,\text{kg}$ of the hollow pipe sits out at maximum radius $r$ ($I_{\text{pipe}} = m r^2$), whereas half the solid cylinder's mass sits closer to its core ($I_{\text{disk}} = \frac{1}{2} m r^2$)—giving the hollow pipe **twice** the rotational inertia of a solid disk of identical mass and size.

Keep those three everyday examples in mind and every equation below reads like plain common sense.

---

## Why Store Orientation as `Rot { cos, sin }` Instead of Raw `f32` Radians?

Ask ten programmers to add 2D rotation and nine will start with `struct Rot(pub f32)`, storing the counter-clockwise angle $\theta$ in radians. Early 2D engines did too—and promptly ran into three recurring headaches inside high-frequency XPBD substeps:

1. **Repeated transcendental `sin()` / `cos()` calls**:
   Transforming a local corner $\mathbf{p}_{\text{local}} = (x, y)$ to world space requires:
   $$
   x_{\text{world}} = x_{\text{center}} + x \cos\theta - y \sin\theta, \qquad
   y_{\text{world}} = y_{\text{center}} + x \sin\theta + y \cos\theta
   $$
   Evaluating `sin_cos()` across hundreds of colliders twelve times every 60 Hz tick burns cycles computing values we already knew.
2. **$2\pi$ wrap-around discontinuities at $\pm\pi$**:
   Suppose a spinning plank sits at $\theta_{\text{prev}} = +3.13\,\text{rad}$ and advances counter-clockwise by $0.03\,\text{rad}$ across the $\pm\pi$ cut to $\theta = -3.123\,\text{rad}$. Naively computing $(\theta - \theta_{\text{prev}}) / h$ sees a backward jump of $-6.253\,\text{rad}$ in $1.39\,\text{ms}$, injecting a catastrophic $-4500\,\text{rad/s}$ velocity spike unless every angle difference is carefully wrapped modulo $2\pi$.
3. **Mismatch with 3D unit quaternions**:
   In 3D physics engines, nobody integrates Euler angles; everyone stores unit quaternions (`Quat`). What is the direct 2D counterpart of a 3D unit quaternion on $SO(2)$? A **2D rotor (unit complex number)** $z = \cos\theta + i\sin\theta$ living on the unit circle $\cos^2\theta + \sin^2\theta = 1$!

![Unit-circle rotor complex multiplication and inverse rotation transforming Circle-OBB into local AABB space](images/svg/rotor-complex-multiplication.svg)

Storing `(cos θ, sin θ)` directly in `Rot { cos, sin }` turns every geometric operation into pure polynomial arithmetic:

- **Identity ($\theta = 0$)**: `(cos 0, sin 0) = (1.0, 0.0)`;
- **Composing rotations ($\theta_1 + \theta_2$)**: complex multiplication $(c_1 + i s_1)(c_2 + i s_2)$—four multiplies and two adds, zero trig:
  $$
  \cos(\theta_1 + \theta_2) = \cos\theta_1\cos\theta_2 - \sin\theta_1\sin\theta_2, \qquad
  \sin(\theta_1 + \theta_2) = \sin\theta_1\cos\theta_2 + \cos\theta_1\sin\theta_2
  $$
- **Inverse rotation ($-\theta$)**: complex conjugation $\cos(-\theta) = \cos\theta,\; \sin(-\theta) = -\sin\theta$—a single sign flip!
- **Relative angular displacement**: $\Delta R = R_{\text{prev}}^{-1} \otimes R$ lands naturally in $(-\pi, \pi]$ with zero wrap-around branches;
- **Drift suppression**: calling `.normalize()` scales $(c, s)$ back onto the unit circle across thousands of substeps, mirroring 3D quaternion normalization.

### `src/rotation.rs` & Trig-Free Half-Angle Conversion to `Quat`

Inspect `src/rotation.rs`—including how `From<Rot> for Quat` converts `(cos θ, sin θ)` into Bevy's Z-axis `Transform.rotation` quaternion $q = \left(0,\; 0,\; \sin\frac{\theta}{2},\; \cos\frac{\theta}{2}\right)$ without calling `atan2` or `sin_cos`!

Using the half-angle identities $1 + \cos\theta = 2\cos^2\frac{\theta}{2}$ and $\sin\theta = 2\sin\frac{\theta}{2}\cos\frac{\theta}{2}$:
- When $\cos\theta \ge 0$, setting $t = 1 + \cos\theta$ gives $\sqrt{2t} = 2\cos\frac{\theta}{2}$ (well away from zero), so $w = \frac{t}{\sqrt{2t}}$ and $z = \frac{\sin\theta}{\sqrt{2t}}$;
- When $\cos\theta < 0$ (near $\pm 180^\circ$ where $1 + \cos\theta \to 0$), switching to $t = 1 - \cos\theta = 2\sin^2\frac{\theta}{2}$ keeps the denominator bounded away from zero using just one `sqrt()`:

```rust
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}

impl Rot {
    pub const ZERO: Self = Self { cos: 1.0, sin: 0.0 };

    #[inline]
    pub fn from_angle(radians: f32) -> Self {
        let (sin, cos) = radians.sin_cos();
        Self { cos, sin }
    }

    #[inline]
    pub fn as_angle(self) -> f32 {
        self.sin.atan2(self.cos)
    }

    /// Compose two rotations (`θ_self + θ_rhs`).
    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            cos: self.cos * rhs.cos - self.sin * rhs.sin,
            sin: self.sin * rhs.cos + self.cos * rhs.sin,
        }
    }

    /// Inverse rotation (`-θ`).
    #[inline]
    pub fn inv(self) -> Self {
        Self {
            cos: self.cos,
            sin: -self.sin,
        }
    }

    /// Rotate a 2D vector counter-clockwise by `θ`.
    #[inline]
    pub fn rotate_vec(self, vec: Vec2) -> Vec2 {
        Vec2::new(
            vec.x * self.cos - vec.y * self.sin,
            vec.x * self.sin + vec.y * self.cos,
        )
    }
}

impl From<Rot> for Quat {
    /// Algebraic half-angle conversion from `(cos θ, sin θ)` to a Z-axis unit quaternion
    /// without calling `atan2` or `sin_cos`.
    #[inline]
    fn from(rot: Rot) -> Self {
        let rot = rot.normalize();
        if rot.cos >= 0.0 {
            let t = 1.0 + rot.cos;
            let d = (t * 2.0).sqrt().recip();
            let z = rot.sin * d;
            let w = t * d;
            Quat::from_xyzw(0.0, 0.0, z, w)
        } else {
            let t = 1.0 - rot.cos;
            let d = (t * 2.0).sqrt().recip();
            let z = t * d;
            let w = rot.sin * d;
            Quat::from_xyzw(0.0, 0.0, z, w)
        }
    }
}
```

```admonish note title="Why Orientation Is a Rotor (Rot), While Angular Velocity (AngVel) Must Stay an f32"
Could we store angular velocity as a `Rot` too? **No!**
A point on the unit circle wraps around every $2\pi$ radians, making it impossible to distinguish $\pi\,\text{rad/s}$ (half a turn per second) from $5\pi\,\text{rad/s}$ (two and a half turns per second). Orientation lives on the compact rotation group $SO(2)$ (`Rot`), whereas angular rate $\omega$ lives in its unbounded tangent space $\mathfrak{so}(2) \cong \mathbb{R}$ (`AngVel(pub f32)` in $\text{rad/s}$, positive counter-clockwise). As long as a body rotates by less than $\pi\,\text{rad}$ *within a single substep*—which at $h = \frac{1}{720}\,\text{s}$ allows up to **360 full revolutions per second**—`prev_rot.0.inv().mul(*rot).as_angle() / h` recovers $\omega$ without ambiguity.
```

---

## How Real Engines Represent Rotation: From 2D Rotors (`Box2D` / `Rapier`) to 3D Quaternions & Inertia Tensors

At first glance, `Rot { cos, sin }` might look like a clever shortcut we cooked up just for `bevy_newton`. Why not store a $2\times 2$ rotation matrix? Do commercial engines actually store two trig floats like this—and how does any of this carry over when you graduate to 3D physics?

Every piece carries over directly:

![Progression from 2D unit-circle rotor and scalar inertia to 3D unit quaternion and 3×3 inertia tensor](images/svg/ch05-2d-rotor-to-3d-quaternion.svg)

### 1. The Universal 2D Standard: `b2Rot` & `UnitComplex`

Storing a full $2\times 2$ rotation matrix $\begin{bmatrix} c & -s \\ s & c \end{bmatrix}$ burns 4 floats where two entries are redundant copies—and after thousands of floating-point matrix multiplies, rounding drift destroys orthogonality and shears rigid boxes into slanted parallelograms. That is why production 2D engines converged on the exact 2-float rotor we just built:
- Erin Catto's **`Box2D` (both v2 and v3)** defines `typedef struct b2Rot { float c, s; } b2Rot;`—field-for-field identical to our `Rot { cos, sin }`;
- Rust's **`Rapier2D`** (`nalgebra::UnitComplex<f32>`) and **`Avian2D`** (`Rotation { cos, sin }`) store the exact same unit complex number on every 2D rigid body.

### 2. Stepping Up to 3D Engines (`PhysX`, `Jolt`, `Rapier3D`, `Avian3D`)

Many programmers hit a wall the first time they open a 3D physics engine and meet unit quaternions, $3\times 3$ inertia tensors, and gyroscopic torque. Relax the 2D restriction ("everything spins only around the screen-perpendicular $Z$ axis") so bodies can spin around *any* axis in 3D space, and every 2D concept maps cleanly one-to-one into 3D:

| Physical Quantity | 2D Engines (`Box2D` / `Rapier2D` / `bevy_newton`) | 3D Engines (`Jolt` / `PhysX 5` / `Rapier3D` / `Avian3D`) | Why 3D Upgrades It This Way |
| :--- | :--- | :--- | :--- |
| **Orientation** | 2D unit rotor `Rot { cos, sin }` (2 floats on unit circle $S^1$) | **3D unit quaternion** `Quat(x, y, z, w)` (4 floats on 4D unit sphere $S^3$) | 3D Euler angles (pitch/yaw/roll) suffer **Gimbal Lock** at $\pm 90^\circ$ pitch, losing a degree of freedom; $3\times 3$ matrices take 9 floats and drift; unit quaternions take 4 floats, never gimbal-lock, and renormalize cheaply. |
| **Angular Velocity** | Scalar `AngVel(f32)` (spin rate $\omega$ around $Z$) | **3D vector** `AngVel(Vec3)` ($\boldsymbol{\omega} = (\omega_x, \omega_y, \omega_z)$) | Vector direction defines the instantaneous 3D spin axis; vector length $\|\boldsymbol{\omega}\|$ gives spin speed in $\text{rad/s}$. |
| **Moment of Inertia** | Scalar `MomentOfInertia(f32)` (one constant $I$) | **$3\times 3$ symmetric matrix (Inertia Tensor $\mathbf{I}$)** rotated each step via $\mathbf{I}_w^{-1} = \mathbf{R}\mathbf{I}_{\text{local}}^{-1}\mathbf{R}^T$ | Spin a long pencil like a drill bit along its length (tiny resistance) vs. tumbling it end-over-end like a baton (huge resistance)! 3D inertia depends on *which* axis you spin around and rotates with the body in world space. |
| **Generalized Inverse Mass** | $w_i + \dfrac{(\mathbf{r}_i \times \mathbf{n})^2}{I_i}$ | $w_i + (\mathbf{r}_i \times \mathbf{n})^T \mathbf{I}_{w,i}^{-1} (\mathbf{r}_i \times \mathbf{n})$ | Same physics: sandwich the 3D torque vector $\mathbf{r}_i \times \mathbf{n}$ around the world inverse inertia tensor $\mathbf{I}_{w,i}^{-1}$. |

```admonish tip title="3D's Surprising Physics Bonus: Gyroscopic Torque & the Tennis-Racket Flip"
In 2D, a torque-free rigid body spins at a constant rate $\omega$ forever. Toss a tennis racket (or your smartphone, carefully!) into the air spinning around its intermediate-length axis, however, and you will watch it **spontaneously flip $180^\circ$ mid-flight with zero external torque**—the famous **Dzhanibekov / Tennis-Racket Effect**!

In 3D, Euler's rotational equations pick up a nonlinear **gyroscopic torque** term $\boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega})$. In 2D, both $\boldsymbol{\omega}$ and $\mathbf{I}\boldsymbol{\omega}$ point strictly along $Z$, so their cross product vanishes identically; in 3D, unequal principal inertias tilt angular momentum $\mathbf{I}\boldsymbol{\omega}$ away from $\boldsymbol{\omega}$. Older game engines dropped that term to save math, making thrown footballs and spinning wheels feel weirdly lifeless; modern engines (**`Jolt Physics`, `PhysX 5`, Erin Catto's implicit gyroscopic solver, and `Avian3D`**) solve the gyroscopic step implicitly so boomerangs, wheels, and spacecraft precess naturally without blowing up numerically.
```

---

## Transforming Narrowphase & AABBs into Rotated Coordinates

Armed with `Rot::inv()`, supporting arbitrarily rotated boxes in circle-vs-box narrowphase and broadphase AABBs takes only a handful of lines.

### 1. Circle vs. Oriented Box (`collide_circle_box`)

Testing a circle against a $35^\circ$-tilted box directly in world coordinates looks daunting. In **the box's own local coordinate frame**, however, the box is still an axis-aligned rectangle $[-\mathbf{h}, +\mathbf{h}]$ centered at the origin!

Pull the circle center into box-local space with one inverse rotation:

$$
\mathbf{c}_{\text{local}} = R_{\text{box}}^{-1} (\mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}})
$$

Run Chapter 02's exact clamping and inside-center shallowest-face pushout in local coordinates, then rotate `local_normal` and `local_point` back into world space via `box_rot.rotate_vec(...)` (`src/collision.rs`):

```rust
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
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        (-delta / dist, circle_radius - dist, clamped)
    } else {
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            (Vec2::new(-out_x, 0.0), circle_radius + dx, Vec2::new(out_x * half.x, local_c.y))
        } else {
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            (Vec2::new(0.0, -out_y), circle_radius + dy, Vec2::new(local_c.x, out_y * half.y))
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

### 2. Rotated Box Broadphase AABB Envelope

Don't forget `update_aabbs`! If a long $4.0\,\text{m} \times 0.4\,\text{m}$ plank rotates to $90^\circ$ while its `Aabb` stays $4.0 \times 0.4$, its top and bottom ends stick $1.8\,\text{m}$ outside the bounding box and miss broadphase pair collection entirely.

Projecting a rotated rectangle $(w, h)$ onto world $X$ and $Y$ gives the exact tight world-AABB dimensions:

$$
W_{\text{aabb}} = w|\cos\theta| + h|\sin\theta|, \qquad H_{\text{aabb}} = w|\sin\theta| + h|\cos\theta|
$$

Since `rot.cos().abs()` and `rot.sin().abs()` are already stored on `Rot`, computing rotated AABBs requires four multiplications and zero trig calls.

---

## Deriving 2D Rotational XPBD Step by Step

Now for the heart of rigid-body physics: when two bodies overlap at an off-center contact point, **how should XPBD split the correction between translating their centers of mass and rotating their orientations?**

### 1. Moment of Inertia $I$ (`MomentOfInertia`)

Just as mass $m$ measures resistance to linear velocity changes ($\Delta \mathbf{v} = m^{-1}\mathbf{J}$), **moment of inertia** $I = \iint_A r^2\,\rho\,dA$ (in $\text{kg}\cdot\text{m}^2$) measures resistance to angular velocity changes around the center of mass ($\Delta \omega = I^{-1}\tau_{\text{imp}}$). A $1\,\text{kg}$ meter stick with mass spread out near its ends resists spinning far more strongly than a compact $1\,\text{kg}$ steel ball.

Integrating $r^2\,dm$ over uniform-density 2D shapes yields two standard closed-form formulas:
- **Uniform solid disk of mass $m$ and radius $r$**:
  $$
  I_{\text{circle}} = \frac{1}{2} m r^2
  $$
- **Uniform solid rectangle of mass $m$, width $w$, and height $h$**:
  $$
  I_{\text{box}} = \frac{1}{12} m (w^2 + h^2)
  $$

In `src/components.rs`, `MomentOfInertia` provides constructors for both shapes alongside `MomentOfInertia::LOCKED` (`0.0`, whose `.inv()` returns `0.0` for infinite rotational inertia):

```rust
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct MomentOfInertia(pub f32);

impl MomentOfInertia {
    /// Locked rotation (`I⁻¹ = 0.0`).
    pub const LOCKED: Self = Self(0.0);

    /// Moment of inertia of a uniform solid disk: `I = ½ m r²`.
    #[inline]
    pub fn for_circle(mass: f32, radius: f32) -> Self {
        if mass > 0.0 && mass.is_finite() && radius > 0.0 {
            Self(0.5 * mass * radius * radius)
        } else {
            Self::LOCKED
        }
    }

    /// Moment of inertia of a uniform solid rectangle: `I = (1/12) m (w² + h²)`.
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
        if self.0 > 0.0 && self.0.is_finite() { 1.0 / self.0 } else { 0.0 }
    }
}
```

### 2. Contact Lever Arm $\mathbf{r}$, 2D Cross Product & Contact Velocity $\mathbf{v}_c$

Define the **contact lever arm** from body center $\mathbf{p}$ to contact point $\mathbf{c}$ as $\mathbf{r} = \mathbf{c} - \mathbf{p}$.

Embed the 2D plane in 3D with $z = 0$: angular velocity points along the Z axis $\boldsymbol{\omega} = (0, 0, \omega)$ while $\mathbf{r} = (r_x, r_y, 0)$. Two 3D cross products reduce cleanly to 2D vectors and scalars:
1. **Tangential sweep velocity of the contact point**: $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y,\; \omega r_x,\; 0) = \omega \mathbf{r}^\perp$, where $\mathbf{r}^\perp = (-r_y, r_x)$ rotates $\mathbf{r}$ counter-clockwise by $90^\circ$ (`r.perp()` in `glam`). Adding center-of-mass translation $\mathbf{v}$ gives the **total contact-point velocity**:
   $$
   \mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp
   $$
2. **Scalar Z-torque of an impulse $\mathbf{J} = (J_x, J_y)$ applied at $\mathbf{r}$**, given by the **2D scalar cross product**:
   $$
   \mathbf{r} \times \mathbf{J} = r_x J_y - r_y J_x = \mathbf{r}^\perp \cdot \mathbf{J}
   $$
   Notice that $r_x J_y - r_y J_x = (-r_y)J_x + r_x J_y = \mathbf{r}^\perp \cdot \mathbf{J}$—in 2D, the scalar cross product is algebraically identical to dotting with $\mathbf{r}^\perp$!

![Contact point velocity v_c = v + ω r⊥ combining center-of-mass velocity and rotational tangential sweep](images/svg/contact-point-velocity-perp.svg)

### 3. Generalized Inverse Mass $w_{\text{eff}}$ & Positional / Angular Projection

Suppose Body A and Body B penetrate by depth $d = (\mathbf{c}_A - \mathbf{c}_B) \cdot \mathbf{n} > 0$ along unit normal $\mathbf{n}$ (pointing A $\to$ B).

Apply equal and opposite positional impulses at the contact point: $+\Delta\mathbf{P} = +\Delta\lambda_n \mathbf{n}$ on Body B and $-\Delta\mathbf{P} = -\Delta\lambda_n \mathbf{n}$ on Body A ($\Delta\lambda_n > 0$). Both centers translate and both orientations twist:

$$
\begin{aligned}
\Delta\mathbf{p}_A &= -w_A \Delta\mathbf{P}, &\qquad \Delta\theta_A &= -I_A^{-1} (\mathbf{r}_A \times \Delta\mathbf{P}) = -I_A^{-1} (\mathbf{r}_A \times \mathbf{n}) \Delta\lambda_n \\
\Delta\mathbf{p}_B &= +w_B \Delta\mathbf{P}, &\qquad \Delta\theta_B &= +I_B^{-1} (\mathbf{r}_B \times \Delta\mathbf{P}) = +I_B^{-1} (\mathbf{r}_B \times \mathbf{n}) \Delta\lambda_n
\end{aligned}
$$

For small angles $\Delta\theta$, rotating lever arm $\mathbf{r}$ shifts its tip by $\Delta\theta\,\mathbf{r}^\perp$, so the surface contact points move by:

$$
\Delta\mathbf{c}_A = \Delta\mathbf{p}_A + \Delta\theta_A \mathbf{r}_A^\perp, \qquad
\Delta\mathbf{c}_B = \Delta\mathbf{p}_B + \Delta\theta_B \mathbf{r}_B^\perp
$$

Requiring the net normal separation $(\Delta\mathbf{c}_B - \Delta\mathbf{c}_A) \cdot \mathbf{n}$ to cancel penetration $d$—and substituting $\mathbf{r}^\perp \cdot \mathbf{n} = \mathbf{r} \times \mathbf{n}$—yields:

$$
\begin{aligned}
(\Delta\mathbf{c}_B - \Delta\mathbf{c}_A) \cdot \mathbf{n}
&= \left[ w_B \Delta\lambda_n \mathbf{n} + I_B^{-1}(\mathbf{r}_B \times \mathbf{n})\Delta\lambda_n \mathbf{r}_B^\perp \right] \cdot \mathbf{n}
 + \left[ w_A \Delta\lambda_n \mathbf{n} + I_A^{-1}(\mathbf{r}_A \times \mathbf{n})\Delta\lambda_n \mathbf{r}_A^\perp \right] \cdot \mathbf{n} \\
&= \Delta\lambda_n \left[ w_A + \frac{(\mathbf{r}_A \times \mathbf{n})^2}{I_A} + w_B + \frac{(\mathbf{r}_B \times \mathbf{n})^2}{I_B} \right] = d
\end{aligned}
$$

Each body's bracketed contribution is its **generalized inverse mass** along $\mathbf{n}$ at lever arm $\mathbf{r}_i$:

$$
w_{\text{eff}, i}(\mathbf{r}_i, \mathbf{n}) = w_i + \frac{(\mathbf{r}_i \times \mathbf{n})^2}{I_i}
$$

With combined effective inverse mass $w_{\text{eff}} = w_{\text{eff}, A} + w_{\text{eff}, B}$ and optional XPBD compliance $\tilde{\alpha} = \alpha / h^2$ ($\tilde{\alpha} = 0$ for rigid contacts), the normal multiplier increment is:

$$
\Delta\lambda_n = \frac{d}{w_{\text{eff}} + \tilde{\alpha}} = \frac{d}{w_A + w_B + \dfrac{(\mathbf{r}_A \times \mathbf{n})^2}{I_A} + \dfrac{(\mathbf{r}_B \times \mathbf{n})^2}{I_B} + \tilde{\alpha}}
$$

![Rigid body orientation Rot(cos θ, sin θ), contact lever arm r, torque cross product r × n, and angular correction Δθ](images/svg/rot-cos-sin-torque.svg)

Check two limiting cases to appreciate what $w_{\text{eff}}$ does physically:
- **Center-line hit ($\mathbf{r} \times \mathbf{n} = 0$)**: For any normal impact on a circle ($\mathbf{r} = -r\mathbf{n}$) or a dead-center broadside hit on a box, $\mathbf{r} \times \mathbf{n} = 0$. The rotational term vanishes ($w_{\text{eff}, i} = w_i$, $\Delta\theta_i = 0$), recovering Chapter 01's pure particle projection.
- **Tip / corner hit ($|\mathbf{r} \times \mathbf{n}| > 0$)**: Striking the tip of a beam makes $w_{\text{eff}, i} > w_i$—the tip feels "softer / lighter" than the center of mass because it yields by rotating away, reducing center-of-mass translation while spinning the beam!

`src/friction.rs` expresses all three helpers in ten lines of Rust:

```rust
/// 2D scalar cross product `a × b = a_x b_y - a_y b_x`.
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// Velocity of a rigid body at contact lever arm `r = c - p`: `v_c = v + ω r⊥`.
#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

/// Generalized inverse mass of a 2D rigid body along unit direction `dir`:
/// `w_eff = m⁻¹ + I⁻¹ (r × dir)²`.
#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}
```

And `solve_positions` (`src/solver.rs`) reconstructs each body's exact surface anchor (`surface_ra = cp.r_a + normal * (0.5 * cp.penetration)`, `surface_rb = cp.r_b - normal * (0.5 * cp.penetration)`) from the manifold midpoint and projects both `pos` and `rot` together:

```rust
let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
let denom = w_a + w_b + alpha_tilde;
if denom > 1e-12 {
    let dl = depth / denom;
    let impulse = dl * normal;
    f_body_a.pos -= inv_mass_a * impulse;
    f_body_b.pos += inv_mass_b * impulse;
    if inv_inertia_a > 0.0 {
        let dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);
        f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
    }
    if inv_inertia_b > 0.0 {
        let dtheta_b = inv_inertia_b * cross_2d(curr_rb, impulse);
        f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
    }
    point_normal_lambdas[0] += dl;
    total_normal_lambda += dl;
}
```

```admonish info title="Under the Hood: 2×2 Simultaneous Block Solving for Flat 2-Point Contacts"
When one flat crate rests squarely on another, Chapter 04's Sutherland-Hodgman clipper emits **2 symmetric contact points** at the left and right corners. Solving the left corner before the right corner introduces a tiny temporary tilt within each pass.
To keep flat stacks dead level, `bevy_newton`'s `solve_positions` (`pt_count == 2` in `src/solver.rs`) implements Erin Catto's Box2D-style **$2 \times 2$ simultaneous block solver**: assembling the coupled $2 \times 2$ effective-mass matrix with off-diagonal coupling $k_{01} = w_A + w_B + I_A^{-1}(\mathbf{r}_{A0}\times\mathbf{n})(\mathbf{r}_{A1}\times\mathbf{n}) + I_B^{-1}(\mathbf{r}_{B0}\times\mathbf{n})(\mathbf{r}_{B1}\times\mathbf{n})$ and solving $(\Delta\lambda_0, \Delta\lambda_1)$ simultaneously for exact left-right symmetry!
```

### 4. Rotation-Aware Velocity Restitution (`PreSolveAngVel` & `solve_velocities`)

If you add rotation to `solve_positions` without updating `solve_velocities`, crates hit the floor and launch skyward spinning wildly! Why? When a tilted crate lands on one corner, its center of mass can still be moving downward while its *contact corner* has already swung upward. Evaluating restitution on center-of-mass velocities alone double-counts the impact and pumps energy into the body.

Instead, `integrate` snapshots `PreSolveAngVel` alongside `PreSolveVel`, and `solve_velocities` measures approach and post-solve speeds **at the contact points** via `contact_velocity(vel, ang_vel, r)`, dividing $\Delta v_n$ by $w_{\text{eff}}$ and applying angular velocity kicks $\Delta\omega$:

```rust
let compute_target_dvn = |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
    let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
    let pre_vn =
        (contact_velocity(pre_vel_a, pre_ang_a, ra) - contact_velocity(pre_vel_b, pre_ang_b, rb))
            .dot(n);
    let e = if pre_vn.abs() <= bounce_threshold { 0.0 } else { base_e };
    let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
    (target_vn - vn).min(0.0)
};

// Single-point normal velocity & angular-velocity restitution impulse:
let delta_vn = compute_target_dvn(r_a, r_b, vel_a, ang_vel_a, vel_b, ang_vel_b);
if delta_vn < 0.0 {
    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, n);
    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, n);
    let w_sum = w_a + w_b;
    if w_sum > 1e-12 {
        let vel_impulse = (delta_vn / w_sum) * n;
        vel_a += inv_mass_a * vel_impulse;
        vel_b -= inv_mass_b * vel_impulse;
        ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);
        ang_vel_b -= inv_inertia_b * cross_2d(r_b, vel_impulse);
    }
}
```

---

## Ergonomic Spawning in Bevy `0.20`: Required Components & Body Builders

A full 2D dynamic rigid body now carries 15 ECS components (`Pos`, `PrevPos`, `Rot`, `PrevRot`, `Vel`, `PreSolveVel`, `AngVel`, `PreSolveAngVel`, `Mass`, `MomentOfInertia`, `Restitution`, `Friction`, `Compliance`, `Aabb`, plus a collider). In Bevy 0.6, that explosion forced Johan Helsing into `new_with_pos_and_vel_and_rot_and_ang_vel` constructors and external `derive_builder` proc-macros.

Modern Bevy `0.20` gives us a clean two-tier ergonomic design combining native **Required Components (`#[require(...)]`)** with zero-macro **shape-coupled Body Builders**:

```mermaid
flowchart TB
    subgraph Way1["Pattern 1: Bevy 0.20 #[require(...)] Tuples (Ideal for static props & custom entities)"]
        direction LR
        S["commands.spawn((StaticBody, Pos(p), rot, BoxCollider::new(w, h)))"] --> Auto["Bevy ECS auto-inserts Transform, Visibility, Restitution, Friction, Compliance, Aabb"]
    end
    subgraph Way2["Pattern 2: DynamicBoxBuilder / DynamicCircleBuilder (Couples area mass, inertia & substep state)"]
        direction LR
        B["DynamicBoxBuilder::new(size).pos(p).vel(v).ang_vel(w).build()"] --> Calc["Auto-computes Mass = w·h·ρ, I = m(w²+h²)/12, PrevPos = p - v·h, PrevRot = rot·Rot(-w·h)"]
    end
    Way1 ~~~ Way2
```

### 1. Bevy `0.20` Required Components (`#[require(...)]`)

In `src/components.rs`, `DynamicBody` and `StaticBody` declare their full dependency trees right on the marker structs:

```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(
    Transform, Visibility, Pos, PrevPos, Rot, PrevRot, Vel, PreSolveVel,
    AngVel, PreSolveAngVel, Mass, MomentOfInertia, Restitution, Friction, Compliance, Aabb
)]
pub struct DynamicBody;

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Compliance, Aabb)]
pub struct StaticBody;
```

Spawning an angled static platform no longer needs a sprawling bundle literal with `..default()`—you pass only the components you want to customize, and Bevy fills in every remaining required component automatically:

```rust
commands.spawn((
    StaticBody,
    Pos(pos),
    rot,
    BoxCollider::from_size(size),
    Restitution(0.25),
    Friction::coefficient(0.5),
));
```

### 2. Shape-Coupled Builders (`DynamicBoxBuilder` & `DynamicCircleBuilder`)

Why provide `DynamicBoxBuilder` and `DynamicCircleBuilder` (`src/builders.rs`) alongside `#[require(...)]`?

Because `#[require(...)]` initializes each missing component with its *independent* `Default` value, whereas a dynamic rigid body has three **cross-component physical invariants**:
1. Default `Mass` should scale with collider area and density ($w \cdot h \cdot \rho$ for boxes, $\pi r^2 \rho$ for circles) unless explicitly overridden;
2. `MomentOfInertia` must be computed *from* that final mass and collider size via $\frac{1}{12}m(w^2+h^2)$ or $\frac{1}{2}mr^2$;
3. Initial `PrevPos` and `PrevRot` must step backward from `(pos, rot)` by `(vel, ang_vel) * DEFAULT_SUB_DT`.

`DynamicBoxBuilder::build` enforces all three invariants cleanly without a single external macro crate:

```rust
impl DynamicBoxBuilder {
    pub fn build(self) -> DynamicBoxBundle {
        let mass_val = self
            .explicit_mass
            .unwrap_or(self.size.x * self.size.y * self.density);
        let inertia = self
            .explicit_inertia
            .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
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
            friction: self.friction,
            compliance: self.compliance,
            aabb: Aabb::default(),
        }
    }
}
```

---

## Worked Numerical Example: `1 kg` Ball Hitting the Top-Right Corner of a `2 kg` `2m × 1m` Box

Let's trace an off-center corner impact in concrete numbers from start to finish—computing $I$, $\mathbf{r} \times \mathbf{n}$, $w_{\text{eff}}$, $\lambda_n$, linear shifts $\Delta\mathbf{p}$, and the angular kick $\Delta\theta$.

![Worked example geometry: 1 kg ball hitting the top-right corner of a floating 2 kg 2m × 1m box](images/svg/ch05-corner-impact-worked-example.svg)

### 1. Body Masses & Moments of Inertia

- **Body A (Floating `2.0 m × 1.0 m` Box)**:
  - Center $\mathbf{p}_A = (0.00, 0.00)\,\text{m}$, angle $\theta_A = 0\,\text{rad}$ (`Rot { cos: 1.0, sin: 0.0 }`);
  - Dimensions $w = 2.00\,\text{m},\; h = 1.00\,\text{m}$ (top-right corner sits at $(1.00, 0.50)\,\text{m}$);
  - Mass $m_A = 2.00\,\text{kg} \implies$ inverse mass $w_A = \frac{1}{2.00} = \mathbf{0.50\,\text{kg}^{-1}}$;
  - Moment of inertia & inverse inertia:
    $$
    I_A = \frac{1}{12} m_A (w^2 + h^2) = \frac{1}{12} \times 2.00 \times (2.00^2 + 1.00^2) = \frac{10}{12} = \frac{5}{6}\,\text{kg}\cdot\text{m}^2 \approx 0.8333\,\text{kg}\cdot\text{m}^2
    $$
    $$
    I_A^{-1} = \frac{6}{5} = \mathbf{1.20\,\text{kg}^{-1}\text{m}^{-2}}
    $$
- **Body B (Projectile `1.0 kg` Ball)**:
  - Center $\mathbf{p}_B = (1.246, 0.828)\,\text{m}$, radius $r_B = 0.50\,\text{m}$;
  - Mass $m_B = 1.00\,\text{kg} \implies$ inverse mass $w_B = \mathbf{1.00\,\text{kg}^{-1}}$;
  - Disk moment of inertia:
    $$
    I_B = \frac{1}{2} m_B r_B^2 = \frac{1}{2} \times 1.00 \times 0.50^2 = \mathbf{0.125\,\text{kg}\cdot\text{m}^2} \implies I_B^{-1} = \mathbf{8.00\,\text{kg}^{-1}\text{m}^{-2}}
    $$

### 2. Contact Geometry & Torque Lever Arms ($\mathbf{r} \times \mathbf{n}$)

1. **Clamped corner & penetration depth**:
   Clamping $\mathbf{p}_B = (1.246, 0.828)$ to $[-1.0, +1.0] \times [-0.5, +0.5]$ hits the top-right corner $\mathbf{c}_{\text{box}} = (1.000, 0.500)\,\text{m}$.
   The corner-to-ball vector is $\boldsymbol{\delta} = (0.246, 0.328)\,\text{m}$ (a $0.082\times$ scaled $3:4:5$ right triangle!), with length:
   $$\|\boldsymbol{\delta}\| = \sqrt{0.246^2 + 0.328^2} = \sqrt{0.060516 + 0.107584} = \sqrt{0.1681} = \mathbf{0.41\,\text{m}}$$
   - **Penetration depth**: $d = r_B - \|\boldsymbol{\delta}\| = 0.50 - 0.41 = \mathbf{0.090\,\text{m}}$;
   - **Unit normal (Box A $\to$ Ball B)**: $\mathbf{n} = \frac{(0.246, 0.328)}{0.41} = \mathbf{(0.60, 0.80)}$.
2. **Surface lever arms & 2D cross products**:
   - Box A lever arm: $\mathbf{r}_A = \mathbf{c}_{\text{box}} - \mathbf{p}_A = (1.00, 0.50)\,\text{m}$:
     $$
     \mathbf{r}_A \times \mathbf{n} = r_{A,x} n_y - r_{A,y} n_x = 1.00(0.80) - 0.50(0.60) = 0.80 - 0.30 = \mathbf{+0.50\,\text{m}}
     $$
   - Ball B lever arm: $\mathbf{r}_B = -r_B \mathbf{n} = (-0.30, -0.40)\,\text{m}$:
     $$
     \mathbf{r}_B \times \mathbf{n} = (-0.30)(0.80) - (-0.40)(0.60) = -0.24 + 0.24 = \mathbf{0.00\,\text{m}}
     $$
     (Confirming physical intuition: a frictionless normal push on a sphere points straight through its center and exerts zero torque!)

### 3. Generalized Inverse Mass, $\lambda_n$, Linear Shifts & Angular Kick

1. **Generalized inverse masses**:
   $$
   \begin{aligned}
   w_{\text{eff}, A} &= w_A + I_A^{-1}(\mathbf{r}_A \times \mathbf{n})^2 = 0.50 + 1.20 \times (0.50)^2 = 0.50 + 0.30 = \mathbf{0.80\,\text{kg}^{-1}} \\
   w_{\text{eff}, B} &= w_B + I_B^{-1}(0.00)^2 = \mathbf{1.00\,\text{kg}^{-1}} \\
   w_{\text{eff}} &= w_{\text{eff}, A} + w_{\text{eff}, B} = 0.80 + 1.00 = \mathbf{1.80\,\text{kg}^{-1}}
   \end{aligned}
   $$
   Notice how hitting the corner makes the $2\,\text{kg}$ box act **$60\%$ more compliant** at the contact point ($0.80\,\text{kg}^{-1}$ instead of $0.50\,\text{kg}^{-1}$) because the corner yields by twisting away!
2. **Lagrange multiplier $\lambda_n$** (rigid $\tilde{\alpha} = 0$):
   $$
   \lambda_n = \frac{d}{w_{\text{eff}}} = \frac{0.090}{1.80} = \mathbf{0.050\,\text{kg}\cdot\text{m}}, \qquad
   \Delta\mathbf{P} = \lambda_n \mathbf{n} = (0.030,\; 0.040)\,\text{kg}\cdot\text{m}
   $$
3. **Center-of-mass linear shifts $\Delta\mathbf{p}$**:
   $$
   \begin{aligned}
   \Delta\mathbf{p}_A &= -w_A \Delta\mathbf{P} = -0.50 \times (0.030, 0.040) = \mathbf{(-0.015,\; -0.020)\,\text{m}} \quad (0.025\,\text{m along } -\mathbf{n}) \\
   \Delta\mathbf{p}_B &= +w_B \Delta\mathbf{P} = +1.00 \times (0.030, 0.040) = \mathbf{(+0.030,\; +0.040)\,\text{m}} \quad (0.050\,\text{m along } +\mathbf{n})
   \end{aligned}
   $$
4. **Angular kick $\Delta\theta$**:
   $$
   \begin{aligned}
   \Delta\theta_A &= -I_A^{-1} (\mathbf{r}_A \times \Delta\mathbf{P}) = -1.20 \times (0.50 \times 0.050) = \mathbf{-0.030\,\text{rad}} \approx \mathbf{-1.719^\circ} \quad (\text{clockwise!}) \\
   \Delta\theta_B &= +I_B^{-1} (0.00) = \mathbf{0.000\,\text{rad}}
   \end{aligned}
   $$

### 4. Accounting for Every Millimeter: Where Did the Remaining `0.015 m` Go?

Look at the center-of-mass shifts: Box A's center backed away by $0.025\,\text{m}$ and Ball B backed away by $0.050\,\text{m}$—only $0.075\,\text{m}$ combined out of the $0.090\,\text{m}$ overlap! Where did the missing **$0.015\,\text{m}$** go?

Compute how far Box A's top-right corner $\mathbf{r}_A = (1.0, 0.5)$ ducked away along $-\mathbf{n}$ due to its clockwise rotation $\Delta\theta_A = -0.030\,\text{rad}$:

$$
-(\Delta\theta_A \mathbf{r}_A^\perp) \cdot \mathbf{n} = |\Delta\theta_A| (\mathbf{r}_A \times \mathbf{n}) = 0.030 \times 0.50 = \mathbf{0.015\,\text{m}}
$$

$$
\underbrace{0.025\,\text{m}}_{\text{Box A COM shift}} + \underbrace{0.015\,\text{m}}_{\text{Box A corner rotation}} + \underbrace{0.050\,\text{m}}_{\text{Ball B COM shift}} = \mathbf{0.090\,\text{m}} = d
$$

Every millimeter is accounted for. When `update_velocities` runs next (at $h = \frac{1}{720}\,\text{s}$), that $-0.030\,\text{rad}$ twist immediately becomes an angular velocity of $\omega_A = -0.030 \times 720 = -21.6\,\text{rad/s}$, sending the floating beam spinning clockwise!

---

## Running `examples/part5_spinning.rs`

Launch the rotational impact and tumbling-crates showcase:

```bash
cargo run --example part5_spinning
```

Notice how `examples/part5_spinning.rs` demonstrates both Bevy `0.20` Required Components (`(StaticBody, Pos(pos), rot, BoxCollider::from_size(size), ...)`) for the angled ledges and `DynamicBoxBuilder` / `DynamicCircleBuilder` for the floating beam struck off-center at `x = +1.05` by a fast `1.0 kg` sphere:

```rust
    // Static floor & stepped ledges (using Bevy 0.20 Required Components on `StaticBody`!)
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
            Friction::coefficient(0.5),
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(slate.clone()),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
        ));
    }

    // Floating 2.4m x 0.7m beam struck off-center at its right end by a fast projectile ball
    let beam_size = Vec2::new(2.4, 0.7);
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(beam_size.x, beam_size.y))),
        MeshMaterial2d(amber.clone()),
        DynamicBoxBuilder::new(beam_size)
            .pos(Vec2::new(0.0, 2.8))
            .mass(2.0)
            .restitution(0.75)
            .friction_coeff(0.3)
            .build(),
    ));

    // Fast 1 kg projectile sphere aimed squarely at the right end of the beam (`x = +1.05`)
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.35))),
        MeshMaterial2d(coral),
        DynamicCircleBuilder::new(0.35)
            .pos(Vec2::new(1.05, 5.4))
            .vel(Vec2::new(0.0, -7.5))
            .mass(1.0)
            .restitution(0.8)
            .friction_coeff(0.3)
            .build(),
    ));
```

---

## Hands-On Experiments

1. **Dead-center hit vs. extreme tip hit**:
   In `examples/part5_spinning.rs`, move the coral projectile ball's initial X position from `1.05` to `0.0` (aimed straight through the beam's center of mass). Verify that $\mathbf{r}_A \times \mathbf{n} = 0$ produces pure vertical translation with zero spin—then sweep X across `0.4`, `0.8`, and `1.15` to watch torque grow linearly with lever arm.
2. **Custom mass distribution (the figure-skater spin effect)**:
   Chain `.inertia(MomentOfInertia(0.15))` onto the floating beam's `DynamicBoxBuilder` (concentrating mass near its hub) and compare its post-impact spin rate against `.inertia(MomentOfInertia(5.0))` (heavy lead weights at both ends) for the exact same total `mass(2.0)`.
3. **Zero-gravity orbital billiards**:
   Insert `.insert_resource(Gravity(Vec2::ZERO))` in `App::new()` inside `examples/part5_spinning.rs`. Watch the struck beam drift at constant linear velocity while spinning steadily around its glowing center of mass in weightless free space.

With substepping, 4-axis SAT clipping, and full 2D rotational dynamics in place, `bevy_newton` is now a genuine rigid-body physics engine. Yet as solver complexity grows, tracking down a subtle normal glitch at 60 frames per second with `println!` alone becomes impossible—one bad sign on frame 142 and a crate teleports off-screen before your eyes can blink. In Chapter 06, we build the tooling every physics programmer wishes they wrote on day one: **live `Gizmos` contact visualizers, frame-by-frame single-stepping, and deterministic JSON world snapshots**.
