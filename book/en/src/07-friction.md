# Static & Dynamic Coulomb Friction

<!-- toc -->

Open the `part6_debugging` sandbox we just built in Chapter 6, left-click fling a ball diagonally across the floor—or drop a crate onto the `-16°` angled wedge—and watch the lime-green `Gizmos` wireframes for two seconds. Something immediately feels off: the entire world behaves as if it were coated in industrial grease! Crates glide all the way down gentle slopes like curling stones, slightly off-center stacks drift sideways until they topple, and the **orientation spoke** inside every circle stays frozen horizontally—balls skid flat across the floor without ever picking up spin!

Why? Up through Chapter 6, our contact solver only pushes and bounces along the surface normal $\mathbf{n}$. Nothing resists sliding along the surface tangent $\mathbf{t}$. Without tangential friction, ramps cannot hold resting blocks still, and floors cannot tug on the bottom rim of a ball to apply rotational torque.

In [Part 7](https://johanhelsing.studio/posts/physics-07-friction) of [Johan Helsing](https://johanhelsing.studio/)'s [original 2022 tutorial series](https://johanhelsing.studio/posts/bevy-xpbd/), he began sketching an "infinite friction" model—unconditionally zeroing out tangential contact slip—before the draft ended midway. Infinite friction takes five lines of code, yet glues crates motionless even onto an $89^\circ$ cliff face. Following [Matthias Müller et al.'s 2020 rigid-body XPBD paper](https://matthias-research.github.io/pages/publications/PBDBodies.pdf), let's hand-code true **position-level static friction** and **velocity-level dynamic Coulomb friction** step by step.

### Chapter Build Roadmap

We will weave Coulomb friction into our engine in four progressive steps:
1. **Step 1 — The Coulomb Friction Cone & `Friction` Component**: Build intuition for static breakaway vs. kinetic sliding and hand-code `Friction` + `Friction::combine` in `src/components.rs`.
2. **Step 2 — Position-Level Static Friction: Iterating from Infinite "Velcro" (v1) to Coulomb's Cone (v2)**: Create `src/friction.rs`, test an unconditional slip-zeroing v1 prototype (watching it glue crates onto an $85^\circ$ cliff), then recover Chapter 1 & 5's discarded normal impulse `dl` (`SolvedContact::normal_lambda`) to build `solve_static_friction`.
3. **Step 3 — Velocity-Level Dynamic Friction (`solve_dynamic_friction`, v3) & Solver Wiring**: Fix the half-finished v2 behavior where broken-free blocks slide as fast as ice, wire both passes into `src/solver.rs`, and verify the numbers by hand on a $30^\circ$ ramp.
4. **Step 4 — Building the 3-Ramp Comparison Lab (`examples/part7_friction.rs`)**: Run icy ($\mu = 0.0$), brushed-metal ($\mu = 0.25$), and rubberized ($\mu = 0.80$ two-box angled stack) ramps side by side—and plant our final clue for Chapter 8's soft constraints!

![Coulomb friction comparison across icy, brushed-metal, and high-grip rubber ramps](images/ch07-coulomb-friction.png)

---

## Step 1: From Coulomb's Cone to Hand-Coding `Friction` (`src/components.rs`)

Put a magnifying glass up to the seam between two wooden planks and dry friction makes immediate physical sense: even sanded lumber is covered in microscopic jagged ridges. At rest, upper ridges settle deep into lower valleys and interlock; push hard enough to lift or snap past those peaks and the upper plank starts "surfing" across the ridge tips, dropping resistance from the static breakaway peak down to a lower kinetic sliding plateau.

Pressed together by normal force $F_n \ge 0$, two dry surfaces obey Coulomb's two bounds:
1. **Static regime (zero relative slip)**: Tangential resistance matches external shear up to $|F_t| \le \mu_s F_n$;
2. **Dynamic / kinetic regime (active sliding)**: Interlocking breaks, producing an opposing force $|F_t| = \mu_d F_n$ opposite to relative sliding velocity (typically $\mu_s \ge \mu_d$).

Plotting total contact reaction $\mathbf{F} = F_n \mathbf{n} + F_t \mathbf{t}$ forms a cone of half-angle $\arctan \mu_s$ around the contact normal—the **Coulomb Friction Cone**. XPBD gives us two natural advantages here: pinning static contacts directly in **position space** eliminates the slow downhill "creep" that plagues pure velocity-damping solvers, and our normal solver's Lagrange multiplier $\lambda_n$ already measures normal contact force for free!

![Coulomb friction cone and static vs. dynamic clamping geometry](images/svg/coulomb-friction-cone.svg)

Open `src/components.rs` and hand-code the `Friction` component (adding `Friction` to `DynamicBody` and `StaticBody`'s `#[require(..., Friction, ...)]` attributes so every body defaults to $\mu_s = 0.5, \mu_d = 0.4$, and adding `pub friction: Friction` to Chapter 6's `BodySnapshot` in `src/debug.rs` so `K`/`L` snapshots preserve friction too):

```rust
/// Static (`μ_s`) and dynamic/kinetic (`μ_d`) Coulomb friction coefficients.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Friction {
    pub static_coeff: f32,
    pub dynamic_coeff: f32,
}

impl Friction {
    /// Frictionless surface (`μ_s = 0`, `μ_d = 0`).
    pub const ZERO: Self = Self {
        static_coeff: 0.0,
        dynamic_coeff: 0.0,
    };

    #[inline]
    pub const fn new(static_coeff: f32, dynamic_coeff: f32) -> Self {
        Self {
            static_coeff,
            dynamic_coeff,
        }
    }

    /// Set equal static and dynamic friction coefficients (`μ_s = μ_d = mu`).
    #[inline]
    pub const fn coefficient(mu: f32) -> Self {
        Self {
            static_coeff: mu,
            dynamic_coeff: mu,
        }
    }

    /// Combine two surfaces' friction coefficients by arithmetic averaging.
    #[inline]
    pub fn combine(a: Self, b: Self) -> Self {
        Self {
            static_coeff: (0.5 * (a.static_coeff + b.static_coeff)).max(0.0),
            dynamic_coeff: (0.5 * (a.dynamic_coeff + b.dynamic_coeff)).max(0.0),
        }
    }
}

impl Default for Friction {
    fn default() -> Self {
        Self {
            static_coeff: 0.5,
            dynamic_coeff: 0.4,
        }
    }
}
```

Friction belongs to a pair of touching surfaces, so `Friction::combine(a, b)` starts with a clean arithmetic average (we will compare ice-vs-rubber combine modes across commercial engines right after our demo runs).

---

## Step 2: Hand-Coding Position-Level Static Friction (`solve_static_friction` in `src/friction.rs`)

Static friction runs right inside `solve_positions` immediately after normal non-penetration: **measure how far the two touching material points slipped tangentially during this substep; if pulling them completely back together fits inside the static cone, undo that tangential slip right on the spot.**

### 1. Geometry Derivation: Rewinding Rotating Material Points to Find $\Delta \mathbf{p}_t$

For non-rotating particles, substep movement is just $(\mathbf{p}_a - \mathbf{p}_{a,\text{prev}}) - (\mathbf{p}_b - \mathbf{p}_{b,\text{prev}})$. For rotating rigid bodies, **zero center-of-mass motion does not mean zero contact slip**! Drop a rapidly spinning wheel straight onto asphalt: its center $\mathbf{p}_a = \mathbf{p}_{a,\text{prev}}$ has zero horizontal motion, yet its bottom rubber rim scrapes fiercely across the road.

How do we find where that exact speck of rubber sat at the beginning of the substep? Rewind in two quick steps:
1. Given current world lever arm $\mathbf{r}_a$ (from Body $A$'s center to the contact point) and current orientation $\mathbf{q}_a$ (`Rot`), un-rotate $\mathbf{r}_a$ back into Body $A$'s local frame via $\mathbf{q}_a^{-1}$:
   $$\mathbf{r}_{a,\text{local}} = \mathbf{q}_a^{-1} \mathbf{r}_a$$
2. Because a rigid body never deforms, that speck sat at the exact same local coordinates $\mathbf{r}_{a,\text{local}}$ at the start of the substep! Rotate it by pre-substep orientation $\mathbf{q}_{a,\text{prev}}$ (`PrevRot`) and add pre-substep center $\mathbf{p}_{a,\text{prev}}$ (`PrevPos`):
   $$\mathbf{c}_{a,\text{prev}} = \mathbf{p}_{a,\text{prev}} + \mathbf{q}_{a,\text{prev}} \mathbf{r}_{a,\text{local}}, \qquad \mathbf{c}_a = \mathbf{p}_a + \mathbf{r}_a$$

Rewinding Body $B$ the exact same way gives true relative contact displacement and tangential slip $\Delta \mathbf{p}_t$:
$$\Delta \mathbf{p} = (\mathbf{c}_a - \mathbf{c}_{a,\text{prev}}) - (\mathbf{c}_b - \mathbf{c}_{b,\text{prev}}), \qquad \Delta \mathbf{p}_t = \Delta \mathbf{p} - (\Delta \mathbf{p} \cdot \mathbf{n})\,\mathbf{n}$$

![Reconstructing material-point pre-substep positions and decomposing tangential slip](images/svg/ch07-material-point-slip.svg)

Whenever slip length $s = \|\Delta \mathbf{p}_t\| > 10^{-8}\,\text{m}$, define unit slip direction $\mathbf{t} = \Delta \mathbf{p}_t / s$. Pulling off-center anchors along $\mathbf{t}$ twists both bodies, giving generalized tangential inverse masses:
$$w_{a,t} = m_a^{-1} + I_a^{-1} (\mathbf{r}_a \times \mathbf{t})^2, \qquad w_{b,t} = m_b^{-1} + I_b^{-1} (\mathbf{r}_b \times \mathbf{t})^2$$

Zeroing out $s$ completely requires tangential multiplier $\Delta \lambda_t = \frac{s}{w_{a,t} + w_{b,t}}$.

### 2. First Attempt (v1): Unconditional Slip Pullback ("Infinite Velcro Friction")

Instead of jumping straight to the final code, let's build intuition by writing the simplest 15-line prototype first—just like Johan Helsing's Part 7 draft. Create `src/friction.rs` (exporting `pub mod friction; pub use friction::*;` in `src/lib.rs`), add our 2D rigid-body helpers, and write **`solve_infinite_friction_v1`**, which unconditionally pulls every tangential slip back to zero:

```rust
use bevy::prelude::*;
use crate::rotation::Rot;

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

/// State slice of one body passed into position-level static friction helpers.
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyPos {
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

/// First attempt (v1): unconditionally zero out tangential slip (Johan's Part 7 "infinite friction" draft).
pub fn solve_infinite_friction_v1(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
) {
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);
    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);

    let delta_p = ((body_a.pos + r_a) - prev_contact_a) - ((body_b.pos + r_b) - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return;
    }

    let tangent = delta_p_tangent / slip_len;
    let w_sum = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent)
        + generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    if w_sum <= 1e-12 {
        return;
    }

    // Flaw: applies full pullback regardless of how tiny the normal contact pressure is!
    let impulse = (slip_len / w_sum) * tangent;
    body_a.pos -= body_a.inv_mass * impulse;
    body_b.pos += body_b.inv_mass * impulse;
    if body_a.inv_inertia > 0.0 {
        body_a.rot = body_a.rot.mul(Rot::from_angle(-body_a.inv_inertia * cross_2d(r_a, impulse))).normalize();
    }
    if body_b.inv_inertia > 0.0 {
        body_b.rot = body_b.rot.mul(Rot::from_angle(body_b.inv_inertia * cross_2d(r_b, impulse))).normalize();
    }
}
```

Hook `solve_infinite_friction_v1` into `solve_positions` and test it: the good news is that crates finally stop sliding off our $-16^\circ$ wedge and rolling balls spin their green orientation spokes! **The bad news**: tilt that wedge to a nearly vertical **$-85^\circ$ cliff** and right-click drop a crate grazing the wall. As long as the crate touches the cliff with even $0.001\,\text{N}$ of normal contact, `v1` **glues the crate motionless in mid-air against an $85^\circ$ cliff face like industrial Velcro!**

### 3. Cross-Chapter Payoff & Refactor (v2): Recovering Discarded `dl` for Coulomb's Cone

Why did `v1` turn into Velcro? Because real static friction is bounded by normal pressure: $|F_t| \le \mu_s F_n$. Where do we get $F_n$ without running collision detection a second time?

**Look back at `solve_positions` from Chapters 1 and 5**—the answer has been sitting right under our fingers the entire time, thrown away at the end of every loop! Whenever we pushed two overlapping bodies apart along `normal`, we computed:

```rust
let dl = depth / (w_a + w_b);
let impulse = dl * normal;
```

Up through Chapter 6, we applied `dl * normal` and discarded `dl`. Yet in XPBD, that accumulated positional Lagrange multiplier $\lambda_n = \sum \text{dl}$ (units $\text{kg}\cdot\text{m} = \text{N}\cdot\text{s}^2$) relates to physical normal force via $F_n = \lambda_n / \Delta t_{\text{sub}}^2$! Multiply $|F_t| \le \mu_s F_n$ on both sides by $\Delta t_{\text{sub}}^2$ and timestep squared cancels out completely:
$$\Delta \lambda_t \le \mu_s \lambda_n$$

Zero extra collision math required! First open `src/solver.rs` and upgrade Chapter 6's `SolvedContact` with two `// <-- Ch 07 NEW` fields to retain the normal and tangential multipliers (deriving `Serialize, Deserialize` for debug inspection as well):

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
    pub normal_lambda: f32,   // <-- Ch 07 NEW: save the normal multiplier we used to discard!
    /// Tangential static-friction Lagrange multiplier `λ_t` applied during `solve_positions`.
    pub tangent_lambda: f32,  // <-- Ch 07 NEW: track consumed static friction budget
}
```

Now refactor `v1` inside `src/friction.rs` into **`solve_static_friction` (v2)**—notice that the only structural change is accepting `max_static_impulse` ($\mu_s \lambda_n$) and gating the pullback behind **one `if` check**:

```rust
#[inline]
pub fn solve_static_friction(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    max_static_impulse: f32, // <-- Ch 07 v2 NEW: Coulomb static cone budget μ_s * λ_n
) -> f32 {
    if max_static_impulse <= 0.0 {
        return 0.0;
    }

    // 1. Rewind where the currently touching material points sat at the start of the substep.
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);

    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let curr_contact_a = body_a.pos + r_a;

    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);
    let curr_contact_b = body_b.pos + r_b;

    // 2. Project out normal motion to isolate tangential slip Δp_t.
    let delta_p = (curr_contact_a - prev_contact_a) - (curr_contact_b - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return 0.0;
    }

    // 3. Generalized inverse mass along the slip tangent & full-lock multiplier Δλ_t.
    let tangent = delta_p_tangent / slip_len;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return 0.0;
    }

    let delta_lambda_t = slip_len / w_sum;

    // 4. <-- Ch 07 v2 NEW: Coulomb static cone check—lock position all-or-nothing within budget!
    if delta_lambda_t <= max_static_impulse {
        let impulse = delta_lambda_t * tangent;
        body_a.pos -= body_a.inv_mass * impulse;
        body_b.pos += body_b.inv_mass * impulse;

        if body_a.inv_inertia > 0.0 {
            let dtheta_a = -body_a.inv_inertia * cross_2d(r_a, impulse);
            body_a.rot = body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
        }
        if body_b.inv_inertia > 0.0 {
            let dtheta_b = body_b.inv_inertia * cross_2d(r_b, impulse);
            body_b.rot = body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
        }
        delta_lambda_t
    } else {
        0.0
    }
}
```

### Line-by-Line Walkthrough: Four Subtle Lines Inside `solve_static_friction`

Pause and trace the four trickiest lines in `solve_static_friction` so nothing stays opaque:

1. **`body_a.rot.inv().rotate_vec(r_a)` followed by `body_a.prev_rot.rotate_vec(local_ra)`**:
   Suppose a ball of radius $0.5\,\text{m}$ finishes the substep at $30^\circ$, touching the floor at world lever arm `r_a = (0, -0.5)`. Using `prev_pos + r_a` directly would pretend the ball did not rotate during the substep! Un-rotating by `rot.inv()` ($-30^\circ$) finds the body-fixed speck `local_ra`, and rotating by `prev_rot` (say $28^\circ$) converts that $2^\circ$ spin delta directly into horizontal rim arc-length $0.5 \times \Delta\theta$!
2. **Why `delta_p - delta_p.dot(normal) * normal` instead of `normal.perp()`?**
   Using `.perp()` forces you to track left-handed versus right-handed $90^\circ$ sign conventions; Gram-Schmidt vector subtraction **automatically points `delta_p_tangent` along Body $A$'s exact slip direction relative to Body $B$**, and generalizes verbatim to 3D!
3. **Why `-=` on `body_a` and `+=` on `body_b`?**
   Because `delta_p = move_a - move_b`, unit vector `tangent` points in the direction **$A$ slipped away from $B$**. Pulling $A$ back requires `-impulse` (and opposing angular twist `-cross_2d(r_a, impulse)`), while Newton's third law applies `+impulse` to $B$. Calling `.normalize()` inside both angular-update branches prevents floating-point drift off the unit circle over thousands of substeps.
4. **The critical `else { 0.0 }` — why not clamp to `max_static_impulse` in position space?**

```admonish warning title="Why Return 0.0 Instead of Clamping in Position Space When Static Friction Breaks?"
A tempting mistake is writing `let clamped = delta_lambda_t.min(max_static_impulse)` in `solve_positions` *and* also running dynamic friction in `solve_velocities`.

Trace what happens if you do both: right after `solve_positions`, `update_velocities` computes $\mathbf{v} = (\mathbf{p} - \mathbf{p}_{\text{prev}}) / h$. A partial position pullback of $\mu_s \lambda_n$ already deducts $\mu_s \lambda_n / h$ of velocity impulse! When `solve_velocities` then subtracts *another* $\mu_d \lambda_n / h$, the sliding crate suffers a double-counted friction coefficient of $\mu_s + \mu_d$!

Keeping position-level static lock all-or-nothing ([Müller et al. 2020](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)) keeps responsibilities clean: locked contacts get 100% zero-creep position pinning, while sliding contacts return `0.0` here and get decelerated purely by $\mu_d$ in Step 3.
```

Run `v2` by itself before moving on and watch what happens on screen: on the $85^\circ$ cliff, the Velcro bug is completely gone—the crate breaks free immediately! Yet on a moderately slick metal ramp ($25^\circ$ incline with $\mu_s = 0.25 < \tan 25^\circ \approx 0.466$), **once the crate breaks out of the static cone (`else { 0.0 }`), it races downhill at the exact same acceleration as a $\mu = 0.0$ frictionless ice block!**

That visual gap tells us exactly what is still missing: once static interlocking breaks, velocity-space kinetic friction has to take over. Let's add `v3` in Step 3!

---

## Step 3: Completing the Puzzle (v3) — Dynamic Friction (`solve_dynamic_friction`) & Wiring `src/solver.rs`

Whenever static friction breaks—or a fast box skids across a floor—the substep runs `update_velocities` and enters `solve_velocities`, where kinetic friction $\mu_d$ opposes tangential sliding speed.

### 1. Derive & Hand-Code `solve_dynamic_friction`

Evaluate relative tangential velocity at the contact anchors:
$$\mathbf{v}_{\text{rel}} = (\mathbf{v}_a + \omega_a \mathbf{r}_a^\perp) - (\mathbf{v}_b + \omega_b \mathbf{r}_b^\perp), \qquad \mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \mathbf{n})\,\mathbf{n}$$

Watch the unit conversion: our positional multiplier $\lambda_n = F_n h^2$ has units $\text{N}\cdot\text{s}^2$, whereas a velocity impulse $j_n = F_n h$ has units $\text{N}\cdot\text{s}$—so **normal velocity impulse is $j_n = \frac{\lambda_n}{h}$**! Coulomb caps kinetic impulse at $\mu_d \frac{\lambda_n}{h}$, while stopping tangential slip completely takes $\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}$. Taking `.min(...)` ensures friction never overshoots zero and flings a sliding box backward:
$$j_t = \min\!\left(\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}, \; \mu_d \frac{\lambda_n}{h}\right)$$

Append `FrictionBodyVel` and `solve_dynamic_friction` to `src/friction.rs`:

```rust
/// Velocity state slice of one body passed into dynamic friction helpers.
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyVel {
    pub vel: Vec2,
    pub ang_vel: f32,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

#[inline]
pub fn solve_dynamic_friction(
    body_a: &mut FrictionBodyVel,
    body_b: &mut FrictionBodyVel,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    dynamic_coeff: f32,
    normal_lambda: f32,
    sub_dt: f32,
) {
    if dynamic_coeff <= 0.0 || normal_lambda <= 0.0 || sub_dt <= 0.0 {
        return;
    }

    let v_rel = contact_velocity(body_a.vel, body_a.ang_vel, r_a)
        - contact_velocity(body_b.vel, body_b.ang_vel, r_b);
    let v_tangent = v_rel - v_rel.dot(normal) * normal;
    let vt_speed = v_tangent.length();
    if vt_speed <= 1e-7 {
        return;
    }

    let tangent = v_tangent / vt_speed;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return;
    }

    let normal_vel_impulse = normal_lambda / sub_dt;
    let max_friction_impulse = dynamic_coeff * normal_vel_impulse;
    let stop_impulse = vt_speed / w_sum;
    let jt = stop_impulse.min(max_friction_impulse);

    let impulse = jt * tangent;
    body_a.vel -= body_a.inv_mass * impulse;
    body_b.vel += body_b.inv_mass * impulse;
    body_a.ang_vel -= body_a.inv_inertia * cross_2d(r_a, impulse);
    body_b.ang_vel += body_b.inv_inertia * cross_2d(r_b, impulse);
}
```

Trace the last two `ang_vel` lines on an unspun ball ($\omega_a = 0$) skidding rightward across a floor: `r_a = (0, -r)` and `tangent = (1, 0)` give `cross_2d(r_a, impulse) = r * jt > 0`, so `body_a.ang_vel -= ...` immediately spins the ball clockwise! Forward skid slows while spin accelerates until rim velocity matches center velocity (`vt_speed == 0`)—transitioning cleanly into pure rolling.

### 2. Wire Both Stages Into `src/solver.rs`

Open `src/solver.rs` to hook both functions into our substep pipeline:
- **Inside `solve_positions`**: Right after solving normal multipliers `point_normal_lambdas` (summing to `total_normal_lambda`), compute the normal-load-weighted contact centroid `weighted_lra` / `weighted_lrb` (so a symmetrically stacked flat crate receives static friction right through its center without asymmetric twist!) and call `solve_static_friction`:

```rust
            // Apply static friction at the normal-load-weighted centroid of the manifold
            // so symmetric flat stacks stay centered without spurious twist.
            if combined_friction.static_coeff > 0.0 && total_normal_lambda > 0.0 {
                let remaining_cone = (combined_friction.static_coeff * total_normal_lambda
                    - total_tangent_lambda)
                    .max(0.0);
                if remaining_cone > 0.0 {
                    let mut weighted_lra = Vec2::ZERO;
                    let mut weighted_lrb = Vec2::ZERO;
                    for (idx, &(lra, lrb, _)) in local_anchors.iter().enumerate() {
                        let w = point_normal_lambdas[idx] / total_normal_lambda;
                        weighted_lra += lra * w;
                        weighted_lrb += lrb * w;
                    }
                    let r_a_now = f_body_a.rot.rotate_vec(weighted_lra);
                    let r_b_now = f_body_b.rot.rotate_vec(weighted_lrb);
                    let applied = solve_static_friction(
                        &mut f_body_a,
                        &mut f_body_b,
                        r_a_now,
                        r_b_now,
                        normal,
                        remaining_cone,
                    );
                    total_tangent_lambda += applied;
                }
            }
```

- **Inside `solve_velocities`**: Loop over `contacts.0`, pass `contact.normal_lambda` and `combined_friction.dynamic_coeff` into `solve_dynamic_friction` first, and then run normal `Restitution` bounce:

```mermaid
flowchart TB
    subgraph PosStage["① Position-Space Pass (integrate -> solve_positions)"]
        direction LR
        A["integrate<br/>PrevPos / PrevRot"] --> B["Normal solve<br/>λ_n & r_a, r_b"]
        B --> D["Anchor slip<br/>Tangent Δp_t"]
        D --> E{"Δλ_t <= μ_s λ_n?"}
        E -- "Yes" --> F["Pull back Pos/Rot<br/>(zero-creep lock)"]
        E -- "No" --> G["Return 0.0<br/>(no double-count)"]
    end
    subgraph VelStage["② Velocity-Space Pass (update_velocities -> solve_velocities)"]
        direction LR
        H["update_velocities<br/>Derive Vel/AngVel"] --> I["Tangential<br/>speed v_t"]
        I --> J["Clamped kinetic j_t<br/>min(|v_t|/w_t, μ_d λ_n/h)"]
        J --> K["Restitution<br/>bounce"]
    end
    PosStage --> VelStage
```

---

### Worked Numerical Trace: $2\,\text{kg}$ Block vs. $2\,\text{kg}$ Ball on a $30^\circ$ Ramp

Trace one single substep ($h = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}$, $h^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$) through our new functions by hand:

![30° inclined ramp comparison: flat block static cone vs. rolling ball torque](images/svg/ch07-inclined-ramp-block-vs-ball.svg)

On a static $30^\circ$ ramp ($\sin 30^\circ = 0.5, \cos 30^\circ \approx 0.866025, \tan 30^\circ \approx 0.577350$) with outward normal $\mathbf{n} = (-0.5, 0.866025)$, downhill tangent $\mathbf{t}_{\text{down}} = (-0.866025, -0.5)$, and $\mathbf{g} = (0, -9.81)\,\text{m/s}^2$:

1. **$2\,\text{kg}$ Flat Block ($w = 0.5\,\text{kg}^{-1}$, released from rest)**:
   - `integrate` drops the block by $\Delta \mathbf{p}_{\text{grav}} = (0, -9.81 h^2) = (0, -1.89236 \times 10^{-5})\,\text{m}$;
   - Normal overlap $d = 9.81 \cos 30^\circ h^2 \approx 1.63883 \times 10^{-5}\,\text{m}$ gives normal multiplier $\lambda_n = \frac{d}{0.5} \approx 3.27767 \times 10^{-5}\,\text{kg}\cdot\text{m}$;
   - Downhill slip $s = 9.81 \sin 30^\circ h^2 \approx 9.46181 \times 10^{-6}\,\text{m}$ demands full-stick multiplier $\Delta \lambda_t = \frac{s}{0.5} \approx 1.89236 \times 10^{-5}\,\text{kg}\cdot\text{m}$. Their ratio is $\frac{\Delta \lambda_t}{\lambda_n} = 0.577350 = \tan 30^\circ$!
   - **Rubber ramp ($\mu_s = 0.7 > \tan 30^\circ$)**: Budget $\mu_s \lambda_n \approx 2.29437 \times 10^{-5} \ge \Delta \lambda_t$; `solve_static_friction` pulls the block completely back to start, yielding `0.000000 m/s`!
   - **Metal ramp ($\mu_s = \mu_d = 0.3 < \tan 30^\circ$)**: Static cone breaks and returns `0.0`; `update_velocities` derives $v_t = s / h = 6.81250 \times 10^{-3}\,\text{m/s}$; `solve_dynamic_friction` computes $j_n = \lambda_n / h \approx 2.35992 \times 10^{-2}\,\text{N}\cdot\text{s}$ and clamps $j_t = 0.3 j_n \approx 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$, reducing speed to $v_{t,\text{after}} = 3.27262 \times 10^{-3}\,\text{m/s}$ $\implies$ $a_{\text{eff}} = v_{t,\text{after}} / h = \mathbf{2.3563\,\text{m/s}^2}$, matching $g(\sin 30^\circ - 0.3\cos 30^\circ) = 2.3563\,\text{m/s}^2$ to four decimal places!
2. **Swap in a $2\,\text{kg}$, $r = 0.5\,\text{m}$ Solid Ball on that same $\mu_s = 0.3$ Metal Ramp**:
   - Disk inertia $I = \frac{1}{2} m r^2 = 0.25\,\text{kg}\cdot\text{m}^2$ ($I^{-1} = 4.0$) with $|\mathbf{r}_1 \times \mathbf{t}_{\text{down}}| = 0.5\,\text{m}$ triples tangential generalized inverse mass: $w_t = m^{-1} + I^{-1} r^2 = 0.5 + 4.0 \times 0.25 = \mathbf{1.5\,\text{kg}^{-1}}$!
   - Pure-rolling static demand drops by a factor of three to $\Delta \lambda_{t,\text{roll}} = \frac{s}{1.5} \approx 6.30787 \times 10^{-6}\,\text{kg}\cdot\text{m}$, whose ratio against $\lambda_n$ is $\frac{1}{3}\tan 30^\circ \approx \mathbf{0.19245} < 0.3$! While the flat block slides, the ball locks its bottom contact point inside the static cone and rolls cleanly downhill at $\frac{2}{3} g \sin 30^\circ = 3.2700\,\text{m/s}^2$!

---

## Step 4: Building the 3-Ramp Friction Lab (`examples/part7_friction.rs`)

Create `examples/part7_friction.rs` to spawn three parallel $-25^\circ$ ramps ($\tan 25^\circ \approx 0.466$) with $\mu = 0.0$, $0.25$, and $0.80$:

```rust
    let slope_deg = -25.0f32;
    let rot = Rot::from_degrees(slope_deg);
    let normal = rot.rotate_vec(Vec2::Y);
    let tangent = rot.rotate_vec(Vec2::X);
    let ramp_size = Vec2::new(11.0, 0.5);
    let block_size = Vec2::new(0.95, 0.55);

    // Three parallel test lanes: (center_y, friction_mu, ramp_color, body_color)
    for (center_y, mu, ramp_color, body_color) in lanes {
        let ramp_center = Vec2::new(-0.5, center_y);
        // 1. Spawn inclined static ramp
        commands.spawn((
            Mesh2d(ramp_mesh.clone()),
            MeshMaterial2d(materials.add(ramp_color)),
            Transform { translation: ramp_center.extend(0.0), rotation: Quat::from(rot), ..default() },
            StaticBoxBuilder::new(ramp_size).pos(ramp_center).rot(rot).restitution(0.0).friction_coeff(mu).build(),
        ));

        // 2. Place dynamic block flush on the ramp surface along `normal`
        let block_pos = ramp_center - tangent * 3.2 + normal * (ramp_size.y * 0.5 + block_size.y * 0.5);
        commands.spawn((
            Mesh2d(block_mesh.clone()),
            MeshMaterial2d(materials.add(body_color)),
            Transform { translation: block_pos.extend(0.0), rotation: Quat::from(rot), ..default() },
            DynamicBoxBuilder::new(block_size).pos(block_pos).rot(rot).restitution(0.0).friction_coeff(mu).build(),
        ));
        // (Stack a second angled block when mu >= 0.7; otherwise spawn a sphere ahead of the block)
    }
```

Run the lab:

```bash
cargo run --example part7_friction
```

All three regimes appear side by side on screen:
- **Top icy ramp ($\mu = 0.0$)**: Crate and ball zip down at $g \sin 25^\circ$; add `NewtonDebugPlugin` to `.add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))` and watch the ball's green spoke stay dead horizontal!
- **Middle metal ramp ($\mu = 0.25 < \tan 25^\circ$)**: The crate slides down under kinetic braking while rim torque spins the ball into brisk rolling.
- **Bottom rubber ramp ($\mu = 0.80 > \tan 25^\circ$)**: Static friction holds a **two-story angled crate stack** completely motionless with zero creep!

### Clue for Chapter 8: Why Is Everything Infinitely Rigid—and Where Is the "X" in XPBD?

Step back and look at what we have built across Chapters 1 through 7: broadphase AABBs, rotated polygon SAT manifolds, an interactive time-travel debugger, and full static + dynamic Coulomb friction. Yet notice a surprising secret: **we have been calling our engine XPBD for seven chapters, when in fact every single solver equation we have written so far is classic PBD (Position-Based Dynamics)—the "X" (eXtended) hasn't even entered the code yet!**

Every collision and contact in our world is still **infinitely stiff** ($\alpha = 0$). What if you want a wooden suspension bridge that sags realistically under a falling boulder, or a vehicle suspension spring calibrated to $k = 500\,\text{N/m}$? If you try the old PBD hack—"just multiply the positional correction by `0.1`"—switching a player's monitor or substep count from `12` to `24` magically makes your spring **twice as stiff**!

In Chapter 8, adding **one single physical compliance term $\tilde{\alpha} = \alpha / h^2$** to our Chapter 1/5 Lagrange multiplier formula will unify rigid links and calibrated Hookean springs into frame-rate-invariant **XPBD**!

```admonish note title="Mapping to Companion Repo Files"
- Friction component & combiner in [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton): `src/components.rs` (`Friction`)
- Static & dynamic Coulomb solvers: `src/friction.rs` (`solve_static_friction`, `solve_dynamic_friction`) & `src/solver.rs`
- Three-ramp comparison demo: `examples/part7_friction.rs` (`cargo run --example part7_friction`)
```

---

## How Production Engines Do It: 3D Cones, Combine Rules, Warm-Started Anchors & Rolling Resistance

With our 2D Coulomb solver working, let's see how [**`Box2D`**](https://box2d.org/), [**`Rapier`**](https://rapier.rs/), [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics), [**`PhysX`**](https://github.com/NVIDIA-Omniverse/PhysX), and [**`MuJoCo`**](https://mujoco.org/) handle four real-world friction subtleties.

### 1. 3D Circular Cones vs. 4-Sided Friction Pyramids (`Bullet` & Early `PhysX`)
In 2D, tangent motion lies on a single line ($[-\mu F_n, +\mu F_n]$). On a 3D warehouse floor, a crate can slide in $360^\circ$ of horizontal directions, turning Coulomb's limit into a true circular cone $\sqrt{F_{t,1}^2 + F_{t,2}^2} \le \mu F_n$. Classic 3D engines ([**Bullet**](https://github.com/bulletphysics/bullet3) and early [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)) fed contacts into **Linear Complementarity Problem (LCP)** solvers—algebraic solvers restricted to flat linear inequalities that cannot express curved square-root circles. They approximated the cone with a **4-Sided Friction Pyramid** ($|F_{t,1}| \le \mu F_n$ and $|F_{t,2}| \le \mu F_n$ independently). Along a $45^\circ$ diagonal, the square's corner reaches $\sqrt{2}\,\mu F_n \approx 1.414\,\mu F_n$—giving drifting cars **$41\%$ extra diagonal grip** (**anisotropy**)! Modern iterative solvers ([**Jolt**](https://github.com/jrouwe/JoltPhysics), [**Rapier**](https://rapier.rs/), [**Avian3D**](https://github.com/Jondolf/avian)) use radial vector clamping ($\|\mathbf{j}_t\| \le \mu j_n$) just like our `solve_dynamic_friction`, keeping 3D sliding isotropic.

### 2. Wet Ice on Racing Rubber: Material Combine Rules
Drop wet ice ($\mu = 0.02$) onto sticky tire rubber ($\mu = 0.98$): arithmetic averaging `(0.02 + 0.98) / 2 = 0.50` makes wet ice stick to a $26^\circ$ slope! Because meltwater lubricates the whole boundary, commercial engines use two smarter strategies:
- **[Box2D](https://box2d.org/)'s geometric mean ($\mu = \sqrt{\mu_a \mu_b}$)**: preserves identical pairs ($\sqrt{0.6 \times 0.6} = 0.6$) while any zero-friction ice surface ($\mu_a = 0$) automatically drives $\sqrt{0 \times 0.98} = 0$!
- **Four-mode priority enums in [PhysX](https://github.com/NVIDIA-Omniverse/PhysX), [Unity](https://unity.com/), [Rapier](https://rapier.rs/), [Jolt](https://github.com/jrouwe/JoltPhysics) & [Avian](https://github.com/Jondolf/avian)**: colliders select `Average`, `Min` (essential for ice/oil), `Multiply`, or `Max` (sticky slime/Velcro), resolving mixed pairs via `Max > Multiply > Min > Average`.

### 3. How Velocity-Impulse Solvers (`Box2D`, `Rapier`, `Jolt`) Fight Slope Creep
How do velocity-only impulse solvers keep crates parked on hills without position-space static friction? [Erin Catto](https://box2d.org/publications/)'s **Persistent Contact Anchors + Warm-Started Tangential Impulses**: tagging contacts with geometric **Contact Feature IDs**, remembering initial touch anchors across frames, and warm-starting Frame $k$ with Frame $k-1$'s cached tangent impulse $\lambda_t$ while clamping the *running total* $|\lambda_t + \Delta j_t| \le \mu j_n$—acting like a stiff micro-spring tethered to the initial anchor. That trades cross-frame Feature-ID cache complexity for 1-step resting stability, whereas XPBD locks slopes statelessly from `(Pos, PrevPos)`.

### 4. Why an Ideal Rigid Sphere Rolls Forever on Flat Ground: Rolling Resistance
Roll a bowling ball across an **infinite horizontal rubber floor** ($\mu_s = 1.0$): once forward speed slows to match spin ($v = \omega r$ at $\frac{5}{7} v_0$), **bottom contact slip velocity hits exact zero ($v_t = 0$)**! With zero tangential gravity on level ground, Coulomb friction drops to $F_t = 0$ and every pure rigid-body engine (`Box2D`, `Rapier`, `PhysX`, [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)) rolls the ball forever! Real balls stop because slight contact-patch compression shifts normal pressure $F_n$ ahead of center by $e_{\text{roll}}$, creating opposing **rolling resistance torque** $\tau_{\text{roll}} = -e_{\text{roll}} F_n$. Engines model this either cheaply via global **`AngularDamping`** ($\omega \leftarrow \frac{\omega}{1 + c h}$, braking forward roll via static coupling) or accurately via normal-load-gated contact rolling torque in [**`MuJoCo`**](https://mujoco.org/) and [**`Bullet`**](https://github.com/bulletphysics/bullet3) (`m_rollingFriction`) (applied only when $\lambda_n > 0$ so mid-air frisbees keep spinning).

---

## Hands-On Experiments

1. **Measure the Critical Angle of Repose**:
   Attach `NewtonDebugPlugin` in `examples/part7_friction.rs` and set `mu = 0.57735` ($\approx \tan 30^\circ$) on one lane. Compare `slope_deg = -29.8` vs. `-30.2` while single-stepping with `Space` + `S` to watch the exact static-to-kinetic breakaway!
2. **Galileo's Ramp Race — Frictionless Block vs. Rolling Sphere**:
   Race a crate on a frictionless $25^\circ$ ramp ($\mu = 0$) against a solid ball on a grippy $25^\circ$ ramp ($\mu = 0.5$). Verify why the sliding block wins using $g \sin 25^\circ$ versus $\frac{2}{3} g \sin 25^\circ$.
3. **Lateral Nudge Tower Test**:
   Stack 8 boxes on a flat floor (with `NewtonDebugPlugin` attached) and flick a small ball sideways into box #4 using **left-click drag**. Contrast `Friction::ZERO` against `Friction::new(0.7, 0.5)` to see Coulomb shear carry upper boxes together instead of slipping apart.
