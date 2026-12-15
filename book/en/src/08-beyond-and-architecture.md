# XPBD Compliance & Engine Architecture Evolution

<!-- toc -->

With our three-ramp friction lab running at the end of Chapter 7, our hand-typed engine already handles rigid collisions, tall stacks, oriented SAT clipping, 2D rotors, single-step snapshots, and Coulomb friction. Yet one big mystery has been hanging since Chapter 0: **we call our engine XPBD—Extended Position-Based Dynamics—yet every collision constraint we coded across Chapters 1 through 7 pushed penetration straight to zero. Where is the "X" in our code?**

The "X" lives in one physical quantity: **Compliance ($\alpha$)**. Adding timestep-scaled compliance $\tilde{\alpha} = \alpha / \Delta t_{\text{sub}}^2$ to the denominator of our position solver lets the exact same constraint code simulate both inextensible iron chains ($\alpha = 0$) and physically calibrated Hookean springs ($\alpha = 1/k$, measured in meters per Newton)—curing classic Position-Based Dynamics (PBD) of springs that mysteriously stiffen whenever frame rate or substep count changes.

### Chapter Build Roadmap

In this final chapter, we will first complete the last coding milestone of our engine—compliant distance joints—in three progressive steps, then zoom out in Step 4 to see how production engines scale to 10,000+ bodies:
1. **Step 1 — Deriving $\tilde{\alpha}$, Hand-Coding `Compliance` + `DistanceJoint` & Snapshot Index Remapping**: Derive the unified XPBD update equation from Hooke's law (side-by-side with our Chapter 1/5 hard projection), add `Compliance` and `DistanceJoint` to `src/components.rs`, pay off Chapter 6's `JointSnapshot` index-remapping clue, and reset `joint.lambda = 0.0` per substep in `src/integrator.rs`.
2. **Step 2 — Joint Position Solve & Iterating Joint Damping from Exploding `v1` to Rotational Axial `v2`**: Hand-code `solve_distance_joints` in `src/solver.rs`, watch naive damping `v1` drag our pendulum and blow up our bridge via the **slender-plank `4×` rotational overshoot**, refactor into rotational axial damping `v2`, and verify frame-rate invariance numerically.
3. **Step 3 — Building the Chain Pendulum & 7-Plank Suspension Bridge (`examples/part8_joints_compliance.rs`)**: Run a rigid three-link pendulum ($\alpha = 0$) beside a $450\,\text{N/m}$ compliant bridge flexing under falling cargo spheres!
4. **Step 4 — Scaling to 10,000 Bodies & Navigating the Physics Engine Ecosystem**: Explore Spatial Hash / Dynamic BVH broadphases, Island Sleeping & SIMD, Swept CCD, `(Hz, ζ)` harmonic-oscillator tuning, Featherstone multibodies, and a practical 7-engine selection guide.

![XPBD compliant suspension bridge, rigid chain pendulum, and broadphase architecture](images/ch08-avian-evolution.png)

---

## Step 1: Putting the "X" in Code — Deriving $\tilde{\alpha}$ & Hand-Coding `Compliance` + `DistanceJoint`

### 1. Why Classic PBD Could Never Author Frame-Rate-Invariant Springs

In [classic 2007 PBD](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf), turning a rigid distance constraint $C(\mathbf{p}_a, \mathbf{p}_b) = \|\mathbf{p}_b - \mathbf{p}_a\| - L_0 = 0$ into a soft spring meant multiplying each positional pullback by a dimensionless factor $s \in (0, 1]$ (say $s = 0.2$, removing $20\%$ of stretch per pass):
- At **1 substep per frame**, residual stretch stays at $(1 - 0.2)^1 = 80\%$—a soft elastic cord.
- Raise `SubstepCount` to `12` to stabilize a nearby box tower, and that multiplier compounds twelve times per frame: $(1 - 0.2)^{12} \approx 6.87\%$! Your soft rope bridge abruptly stiffens into a steel beam! Switching from 60 Hz to 120 Hz breaks every spring in the game all over again.

In 2016, [Macklin and Müller](https://mmacklin.com/xpbd.pdf) solved this starting from Hooke's elastic potential energy $U(\mathbf{x}) = \frac{1}{2} k C(\mathbf{x})^2$. Because storing infinite stiffness $k \to \infty$ for a rigid rod overflows IEEE-754 floats into `f32::INFINITY` and `NaN`, XPBD stores inverse stiffness—**compliance** $\alpha = \frac{1}{k}$ (in $\text{m/N}$): a rigid iron link is simply $\alpha = 0.0$, while a $k = 500\,\text{N/m}$ spring is $\alpha = 0.002\,\text{m/N}$.

Equating physical restoring force $\mathbf{F}_c = -\nabla U^T = -\frac{1}{\alpha} C(\mathbf{x}) \nabla C^T$ with implicit position-integration force $\mathbf{F}_c = \frac{\lambda}{h^2} \nabla C^T$ (over substep $h = \Delta t_{\text{sub}}$) gives $C(\mathbf{x}) + \tilde{\alpha} \lambda = 0$, where **timestep-scaled compliance** is:
$$\tilde{\alpha} = \frac{\alpha}{\Delta t_{\text{sub}}^2} \qquad (\text{units: }\text{kg}^{-1}\text{, identical to inverse mass } w\text{!})$$

Linearizing $C(\mathbf{x} + \Delta \mathbf{x}) + \tilde{\alpha}(\lambda + \Delta \lambda) = 0$ via $\nabla C \, \Delta \mathbf{x} = (w_a + w_b) \Delta \lambda$ yields the **core XPBD update equation**:
$$\Delta \lambda = \frac{-C(\mathbf{x}) - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}, \qquad \lambda \leftarrow \lambda + \Delta \lambda$$

Place that line directly below the hard constraint projection we have been writing from Chapter 1 through Chapter 7 and watch the whole book snap into focus:

```rust
// Chapters 1–7 hard PBD projection (infinitely stiff, α = 0):
let delta_lambda = -c / (w_a + w_b);

// Chapter 8 unified XPBD update (adds ONLY timestep-scaled compliance α̃ = α / h²!):
let delta_lambda = (-c - alpha_tilde * joint.lambda) / (w_a + w_b + alpha_tilde);
```

- At $\alpha = 0$, $\tilde{\alpha} = 0$, collapsing the second line verbatim back into our Chapters 1–7 hard projection $\Delta \lambda = \frac{-C}{w_a + w_b}$;
- At $\alpha > 0$, halving substep size ($h \to h/2$) automatically quadruples $\tilde{\alpha} = \alpha / h^2$, scaling down each substep's nudge so physical force $F = \lambda / h^2$ stays locked onto $-k C$ (you can even add that exact same `alpha_tilde` term to contact normal denominators in `solve_positions` to turn rigid floors into soft trampolines)!

![Naive PBD stiffness trap vs. XPBD compliance frame-rate invariance and DistanceJoint geometry](images/svg/ch08-pbd-vs-xpbd-invariance.svg)

### 2. Hand-Code `Compliance` & `DistanceJoint` in `src/components.rs`

Open `src/components.rs` and type in `Compliance` alongside a two-body `DistanceJoint` supporting local body-space anchors:

```rust
/// XPBD constraint compliance `α` (inverse stiffness `1 / k`, in `m/N`).
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Compliance(pub f32);

impl Compliance {
    pub const RIGID: Self = Self(0.0);

    /// Convert Hookean spring stiffness `k` (in `N/m`) to compliance `α = 1 / k`.
    #[inline]
    pub fn from_stiffness(stiffness: f32) -> Self {
        if stiffness > 0.0 && stiffness.is_finite() {
            Self(1.0 / stiffness)
        } else {
            Self(0.0)
        }
    }
}

/// Two-body distance / spring joint constraint solved with XPBD compliance (`α̃ = α / Δt_sub²`).
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Compliance)]
pub struct DistanceJoint {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    /// Relative velocity damping coefficient along the joint axis (`0.0` = undamped).
    pub damping: f32,
    /// Accumulated XPBD Lagrange multiplier for the current substep.
    pub lambda: f32,
}

impl DistanceJoint {
    #[inline]
    pub fn new(entity_a: Entity, entity_b: Entity, rest_length: f32) -> Self {
        Self {
            entity_a,
            entity_b,
            local_anchor_a: Vec2::ZERO,
            local_anchor_b: Vec2::ZERO,
            rest_length: rest_length.max(0.0),
            damping: 0.0,
            lambda: 0.0,
        }
    }

    #[inline]
    pub fn with_anchors(mut self, anchor_a: Vec2, anchor_b: Vec2) -> Self {
        self.local_anchor_a = anchor_a;
        self.local_anchor_b = anchor_b;
        self
    }

    #[inline]
    pub fn with_damping(mut self, damping: f32) -> Self {
        self.damping = damping.max(0.0);
        self
    }
}
```

Thanks to [Bevy 0.20](https://bevyengine.org/)'s `#[require(Compliance)]`, spawning `DistanceJoint::new(a, b, 1.45)` alone defaults to `Compliance(0.0)` (an unyielding chain link); adding `Compliance::from_stiffness(450.0)` turns it into a calibrated $450\,\text{N/m}$ spring!

This is also where our **Chapter 6 Step 3 forward clue** pays off! Look at `entity_a: Entity` and `entity_b: Entity` inside `DistanceJoint`: because pressing `L` to restore a snapshot despawns old entities and spawns fresh ones with incremented `(index, generation)` counters, open `src/debug.rs`, add `pub compliance: f32` as the 16th field of `BodySnapshot`, and add `JointSnapshot`—remapping raw `Entity` handles into `0..bodies.len()` indices (alongside `show_joints` in `draw_physics_gizmos` to draw gold joint lines):

```rust
/// Serializable state of a [`DistanceJoint`] referencing body indices in [`PhysicsSnapshot::bodies`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointSnapshot {
    pub body_a: usize, // <-- Ch 06 clue payoff: store sorted `bodies` index, NEVER raw Entity!
    pub body_b: usize,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
    pub compliance: f32,
}
```

During `capture`, `entity_list.iter().position(|(e, _)| *e == joint.entity_a)` translates each handle into a deterministic `usize`; during `restore`, `spawned_entities[j.body_a]` reconnects every plank across unlimited `K` / `L` reloads and process restarts!

### 3. Reset `joint.lambda = 0.0` Every Substep in `src/integrator.rs`

Open `src/integrator.rs`, add `mut joints: Query<&mut DistanceJoint>` to `integrate`, and zero out `lambda` at the top of each substep:

```rust
    // Reset each joint's per-substep accumulated Lagrange multiplier!
    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }
```

```admonish warning title="Never Forget to Reset joint.lambda = 0.0 at the Start of Every Substep!"
In $\Delta \lambda = \frac{-C - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}$, $\lambda$ accumulates across multiple solver iterations **within the current substep**—never across separate timesteps! Forgetting those three lines feeds stale $\lambda$ back through $-\tilde{\alpha}\lambda$ on future substeps, pumping violent self-excited oscillations into every spring.
```

---

## Step 2: Hand-Coding `solve_distance_joints` & Rotational Axial Damping (`src/solver.rs`)

### 1. Hand-Code `solve_distance_joints` & Check Every Sign

Open `src/solver.rs` (and chain `(solve_positions, solve_distance_joints).chain()` inside `SubstepSet::SolvePositions` in `src/lib.rs`) to type in our position-level joint solver:

```rust
#[allow(clippy::type_complexity)]
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
    )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for (mut joint, compliance) in &mut joints {
        if joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };

        let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
        let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());

        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        // 1. Rotate local anchors to world space; find current distance len & unit axis dir (A -> B)
        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let world_a = a.0.0 + r_a;
        let world_b = b.0.0 + r_b;

        let diff = world_b - world_a;
        let len = diff.length();
        let dir = if len > 1e-8 { diff / len } else { Vec2::Y };

        // 2. Constraint stretch C = len - L_0 and timestep-scaled compliance α̃ = α / h²
        let c = len - joint.rest_length;
        let alpha = compliance.map_or(0.0, |comp| comp.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;

        // 3. Generalized inverse mass including anchor lever-arm torques
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let denom = w_a + w_b + alpha_tilde;
        if denom <= 1e-12 {
            continue;
        }

        let delta_lambda = (-c - alpha_tilde * joint.lambda) / denom;
        joint.lambda += delta_lambda;

        // 4. Gradients satisfy ∇_{p_a} C = -dir and ∇_{p_b} C = +dir
        let impulse = delta_lambda * dir;
        a.0.0 -= inv_mass_a * impulse;
        b.0.0 += inv_mass_b * impulse;

        if inv_inertia_a > 0.0 {
            let dtheta_a = -inv_inertia_a * cross_2d(r_a, impulse);
            rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
            if let Some(ref mut rot_comp) = a.1 {
                **rot_comp = rot_a;
            }
        }
        if inv_inertia_b > 0.0 {
            let dtheta_b = inv_inertia_b * cross_2d(r_b, impulse);
            rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
            if let Some(ref mut rot_comp) = b.1 {
                **rot_comp = rot_b;
            }
        }
    }
}
```

Verify the signs on a stretched spring:
- `diff = world_b - world_a` points `dir` from **$A$ toward $B$**.
- When stretched (`len > rest_length`), $c > 0 \implies \Delta\lambda < 0$, so `impulse = delta_lambda * dir` points along $-\text{dir}$.
- Subtracting a negative impulse on Body $A$ (`a.0.0 -= ...`) pulls $A$ along $+\text{dir}$ toward $B$, while `b.0.0 += ...` pulls $B$ along $-\text{dir}$ toward $A$! Compressed springs ($c < 0$) push both anchors apart automatically.

### 2. Iterating Joint Damping: From Bridge-Exploding `v1` to Rotational Axial `v2`

Pure Hookean springs conserve energy forever, leaving a struck suspension bridge oscillating endlessly. At the tail of `solve_velocities` (`src/solver.rs`), we need velocity damping for joints with `damping > 0.0`.

Almost everyone writing joint damping for the first time types the intuitive 4-line **naive draft (`v1`)** below—damping full relative anchor velocity `v_rel` divided by `inv_mass_a + inv_mass_b`:

```rust
        // First attempt (v1): damp the full 2D relative velocity vector using linear inverse masses
        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_rel * factor) / (inv_mass_a + inv_mass_b); // <-- TWO physics landmines on one line!
```

Run `v1` on our chain pendulum and 7-plank suspension bridge, and **two dramatic bugs immediately ruin the scene**:

1. **Bug 1 on Screen (Pendulum Swings Through Thick Honey)**: On the left, our rigid three-link pendulum (`Compliance::RIGID`, rod stretch = `0`) with mild `damping = 0.2` acts as if submerged underwater and grinds to a halt after two swings!
   - **Root cause**: As a pendulum bob swings along a circular arc around its pivot, its velocity is **perpendicular** to the rod axis `dir` (true axial stretch speed is `0`)! Damping full 2D `v_rel` kills free tangential swing alongside axial vibration.
2. **Bug 2 on Screen (Slender Bridge Planks Violently Explode!)**: On the right, the moment you raise damping (or lower substeps so `factor > 0.25`) and drop a cargo ball onto our 7-plank bridge, **the slender planks shudder violently and blast apart off screen in under a second**!
   - **Check the math to see why**: Take a slender plank of width $W$ and negligible thickness ($I \approx \frac{1}{12} m W^2$), pinned at its right tip $r_x = W/2$ and vibrating vertically along $\mathbf{d} = (0, 1)$ ($r_a \times \mathbf{d} = W/2$). Plug it into full rotational `generalized_inverse_mass`:
     $$w_a = \frac{1}{m} + \frac{1}{I}\left(\frac{W}{2}\right)^2 = \frac{1}{m} + \frac{12}{m W^2}\cdot\frac{W^2}{4} = \frac{1}{m} + \frac{3}{m} = \mathbf{\frac{4}{m}}$$
     **Tilting the tip of a slender plank is 4 times easier than translating its center of mass ($w_a = 4 m^{-1}$)!** Dividing by linear `1 / m` in `v1` instead of `4 / m` delivers **4× the impulse needed to stop the tip**! Whenever `factor > 0.25`, that 4× kick overshoots zero velocity, flips the plank's spin backward at up to **$3\times$ speed**, and pumps explosive kinetic energy into the bridge every substep!

Once you see both root causes, refactoring `v1` into **Rotational Axial Damping (`v2`)** takes two targeted fixes:

```rust
    // Tail of solve_velocities (v2): rotational-aware axial velocity damping for DistanceJoints
    for joint in &joints {
        if joint.damping <= 0.0 || joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };
        // ... (read inv_mass, inv_inertia, pos_a, pos_b, rot_a, rot_b)

        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let diff = (pos_b + r_b) - (pos_a + r_a);
        let len = diff.length();
        if len <= 1e-8 {
            continue;
        }
        let dir = diff / len;

        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        // <-- v2 Fix 1: Project strictly onto joint axis `dir` so tangential pendulum swing stays 100% free!
        let v_axial = v_rel.dot(dir);

        // <-- v2 Fix 2: Divide by full rotational generalized inverse mass w_a + w_b to cure 4× tip overshoot!
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let w_sum = w_a + w_b;
        if w_sum <= 1e-12 {
            continue;
        }

        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_axial * factor / w_sum) * dir;

        vel_a += inv_mass_a * impulse;
        vel_b -= inv_mass_b * impulse;
        ang_vel_a += inv_inertia_a * cross_2d(r_a, impulse);
        ang_vel_b -= inv_inertia_b * cross_2d(r_b, impulse);
        // ... (write updated vel and ang_vel back to components)
    }
```

With `v2` in place, the pendulum swings freely along its arc while our 7-plank suspension bridge damps heavy impacts smoothly at every plank aspect ratio!

---

### Worked Numerical Check: $k = 500\,\text{N/m}$ Spring Invariance Across Tick Rates & Substeps

Plug a $k = 500\,\text{N/m}$ spring ($\alpha = 0.002\,\text{m/N}$), fixed top anchor ($w_a = 0$), $m = 2.0\,\text{kg}$ bob ($w_b = 0.5\,\text{kg}^{-1}$), and stretch $C = +0.10\,\text{m}$ (exact Hooke's law $F_{\text{exact}} = -500 \times 0.10 = \mathbf{-50.0\,\text{N}}$) into `solve_distance_joints` across three schedules ($\lambda = 0$):

1. **60 Hz × 12 substeps (`bevy_newton` default, $h = 1/720\,\text{s}$)**:
   $\tilde{\alpha} = 0.002 \times 720^2 = 1036.80\,\text{kg}^{-1}$, $\Delta \lambda = \frac{-0.10}{0.5 + 1036.80} \approx -9.64041 \times 10^{-5}\,\text{kg}\cdot\text{m}$, giving physical restoring force $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9759\,\text{N}}$ (within $0.05\%$!).
2. **120 Hz × 12 substeps ($h = 1/1440\,\text{s}$)**:
   $\tilde{\alpha}$ quadruples automatically to $4147.20\,\text{kg}^{-1}$, $\Delta \lambda \approx -2.41097 \times 10^{-5}\,\text{kg}\cdot\text{m}$, giving $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9940\,\text{N}}$!
3. **60 Hz × 1 single substep (12× coarser $h = 1/60\,\text{s}$)**:
   $\tilde{\alpha} = 7.20\,\text{kg}^{-1}$, giving $F_{\text{eff}} = \mathbf{-46.7532\,\text{N}}$—holding steady around $-47\,\text{N}$ instead of collapsing $12\times$ like naive PBD! And at rest under Earth gravity ($g = 9.81\,\text{m/s}^2$), **all three schedules converge to the exact same equilibrium sag $\Delta y_{\text{eq}} = \frac{mg}{k} = \frac{2 \times 9.81}{500} = 3.924\,\text{cm}$**!

---

## Step 3: Hand-Coding the Chain Pendulum & 7-Plank Suspension Bridge (`examples/part8_joints_compliance.rs`)

Create `examples/part8_joints_compliance.rs` to build a three-link `Compliance::RIGID` ($\alpha = 0$) chaotic pendulum on the left alongside a seven-plank `Compliance::from_stiffness(450.0)` suspension bridge spanning two static piers on the right:

```rust
    // 1. Left: 3-link rigid chain pendulum (Compliance::RIGID, α = 0.0)
    for i in 1..=3 {
        let bob_pos = pivot_pos + Vec2::new(link_len * (i as f32), 0.0);
        let bob = commands.spawn((
            Mesh2d(bob_mesh.clone()),
            MeshMaterial2d(pendulum_mat.clone()),
            DynamicCircleBuilder::new(0.28).pos(bob_pos).mass(1.2).restitution(0.4).build(),
        )).id();
        commands.spawn((
            DistanceJoint::new(prev_entity, bob, link_len).with_damping(0.2),
            Compliance::RIGID,
        ));
        prev_entity = bob;
    }

    // 2. Right: 7-plank Hookean suspension bridge (k = 450 N/m, α = 1 / 450 m/N)
    let half_w = plank_size.x * 0.5;
    let spring_compliance = Compliance::from_stiffness(450.0);
    let mut prev_node = left_post;
    let mut prev_right_anchor = Vec2::new(0.25, 0.0);

    for i in 0..7 {
        let p_pos = left_post_pos + Vec2::new(((i + 1) as f32) * step_x, 0.0);
        let plank = commands.spawn((
            Mesh2d(plank_mesh.clone()),
            MeshMaterial2d(plank_mat.clone()),
            DynamicBoxBuilder::new(plank_size).pos(p_pos).mass(0.9).restitution(0.15).friction_coeff(0.7).build(),
        )).id();

        // Pin previous plank's right tip to current plank's left tip (-half_w, 0)
        commands.spawn((
            DistanceJoint::new(prev_node, plank, gap)
                .with_anchors(prev_right_anchor, Vec2::new(-half_w, 0.0))
                .with_damping(2.5),
            spring_compliance,
        ));
        prev_node = plank;
        prev_right_anchor = Vec2::new(half_w, 0.0);
    }
    // Connect final spring to right_post and drop two 2.4 kg cargo spheres onto the deck!
```

Run our capstone demo:

```bash
cargo run --example part8_joints_compliance
```

Watch the three-link chain whip around inextensibly on the left while two $2.4\,\text{kg}$ cargo spheres drop onto the seven-plank suspension bridge—flexing the planks smoothly along a catenary curve, damping out bounce, and settling into equilibrium. Congratulations: you have hand-built a complete 2D XPBD rigid-body engine from `cargo new` all the way to compliant suspension bridges!

```admonish note title="Mapping to Companion Repo Files"
- Compliance & joint components: `src/components.rs` (`Compliance`, `DistanceJoint`) & `src/integrator.rs` (`joint.lambda = 0.0`)
- Position & rotational axial-damping solvers: `src/solver.rs` (`solve_distance_joints`, `solve_velocities` section 3)
- Pendulum & suspension-bridge demo: `examples/part8_joints_compliance.rs` (`cargo run --example part8_joints_compliance`)
```

---

## Step 4: How Production Engines Do It — Soft Constraints, Multibodies, 10,000-Body Scaling & Ecosystem Guide

Now that every gear of our 1,500-line engine works in your own hands, let's see how industrial engines scale this exact foundation up to AAA worlds and robotics labs.

### 1. Soft Constraints Across Engines: XPBD $\alpha$ vs. Harmonic Oscillators `(Hz, ζ)`

Raw stiffness $k = 500\,\text{N/m}$ has one level-design catch: a $500\,\text{N/m}$ suspension tuned for a $10\,\text{kg}$ kart bottoms out $39.2\,\text{m}$ underground ($\Delta y = mg/k$) when pasted onto a $2{,}000\,\text{kg}$ truck! [Erin Catto](https://box2d.org/publications/)'s [**Box2D v2/v3**](https://box2d.org/) (`TGS Soft`), [**Rapier**](https://rapier.rs/) (`SpringParameters`), and [**Avian**](https://github.com/Jondolf/avian) expose two **mass-independent** harmonic-oscillator knobs instead: **Natural Frequency $f_{\text{Hz}}$** (`2 Hz` plush sedan, `10 Hz` taut sports car) and **Damping Ratio $\zeta$** ($\zeta = 1.0$ critical damping settles fastest with zero overshoot). With effective mass $m_{\text{eff}} = (w_a + w_b)^{-1}$ and $\omega_n = 2\pi f_{\text{Hz}}$, converting `(f_Hz, ζ)` into XPBD compliance $\alpha$ takes one line:
$$k = m_{\text{eff}} \omega_n^2 = \frac{(2\pi f_{\text{Hz}})^2}{w_a + w_b} \quad \Longrightarrow \quad \alpha = \frac{1}{k} = \frac{w_a + w_b}{(2\pi f_{\text{Hz}})^2}, \qquad c_{\text{damp}} = 2 \zeta m_{\text{eff}} \omega_n$$
For our $2\,\text{kg}, 500\,\text{N/m}$ worked example, $f_{\text{Hz}} = \frac{\sqrt{250}}{2\pi} \approx 2.516\,\text{Hz}$!

![Oscillation response curves comparing plain PBD stiffness drift against XPBD substep invariance](images/svg/xpbd-spring-response-curves.svg)

### 2. The Joint Zoo & Featherstone Reduced-Coordinate Multibodies

Every joint class in a commercial engine simply removes **Degrees of Freedom (DoF)** from a free 2D rigid body (3 DoF: $x, y, \theta$; 6 DoF in 3D):
- **Distance Joint (`DistanceJoint`)**: removes 1 DoF (fixes anchor distance $L_0$);
- **Revolute / Hinge Joint (wheels, ragdoll knees)**: pins two anchors together ($\mathbf{c}_b - \mathbf{c}_a = \mathbf{0}$), removing 2 DoF in 2D and leaving 1 rotational DoF (often paired with **Angle Limits** and **Motors**);
- **Prismatic / Slider Joint (pistons, elevators)**: locks relative angle and sideways drift, leaving 1 linear rail DoF;
- **Fixed / Weld Joint (breakable armor)**: locks all 3 DoF until $|\lambda| / h^2$ exceeds a break threshold.

Standard game solvers ([`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton), `Box2D`, `Jolt`, `Avian`) use **Maximal Coordinates**—storing full $(x, y, \theta)$ per link and pulling drifted hinges together iteratively—which handles closed loops (like our two-pier bridge!) naturally, though a $0.5\,\text{kg}$ robot wrist lifting a $500\,\text{kg}$ boulder can visibly stretch apart. Robotics and articulation solvers—[**MuJoCo**](https://mujoco.org/), [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX) (`PxArticulationReducedCoordinate`), [**Bullet**](https://github.com/bulletphysics/bullet3) (`btMultiBody`), and [**Rapier**](https://rapier.rs/) (`MultibodyJoint`)—use [**Roy Featherstone's Articulated-Body Algorithm (ABA)**](https://link.springer.com/book/10.1007/978-1-4899-7560-7) in **Reduced Coordinates**, storing *only* the **7 hinge angles $(q_1, \dots, q_7)$** of a 7-DOF arm in $O(N_{\text{links}})$ time so joint separation is mathematically zero at any mass ratio!

### 3. Scaling from 100 Bodies to 10,000 Bodies: Three Production Pillars

In `src/collision.rs`, `collect_collision_pairs` checks $\frac{N(N-1)}{2}$ pairs of **AABBs** (*Axis-Aligned Bounding Boxes*—non-rotated `[min, max]` rectangles): $4{,}950$ checks at $N = 100$, exploding to **$49{,}995{,}000$ checks per tick** at $N = 10{,}000$! Scaling to 10,000 bodies rests on three upgrades:

![XPBD compliance springs alongside a spatial hash broadphase grid](images/svg/xpbd-compliance-broadphase.svg)

1. **Spatial Broadphase (Spatial Hash & Dynamic BVH / SAP)**: Either bucket uniform bodies into a **Spatial Hash Grid**, or build a **Dynamic BVH** (*Bounding Volume Hierarchy*—a binary tree of nested fat bounding boxes pruning entire subtrees in $O(N \log N)$ and accelerating raycasts) or **SAP** (*Sweep and Prune*—sorted axis interval lists).
2. **Simulation Islands (`Sleeping`) & Graph-Colored SIMD**: Partition the contact/joint graph into connected **Islands**; tag islands resting for $0.5\,\text{s}$ as `Sleeping` to drop their solver cost to **zero** until touched. Solve separate awake islands across CPU cores, and partition large piles via **Graph Coloring** so independent contacts run 4–8 wide in **SIMD** (*Single Instruction, Multiple Data*) hardware vector registers without data races.
3. **Swept CCD (*Continuous Collision Detection* & TOI)**: Sweep fast $800\,\text{m/s}$ bullets along continuous segments $[\mathbf{p}_{\text{prev}}, \mathbf{p}]$ to find exact **Time of Impact ($\text{TOI} \in [0, 1]$)** or inject speculative contacts so thin walls never tunnel.

![World-space padded AABB envelopes around rotated shapes and two-stage Broadphase-to-Narrowphase pruning](images/svg/aabb-broadphase-pruning.svg)

```mermaid
flowchart TB
    subgraph Core["bevy_newton Core Pipeline (FixedUpdate + 12-Substep XPBD Loop)"]
        direction LR
        BP["Padded AABB<br/>collect_pairs"] --> INT["12× integrate<br/>Gravity & PrevPos"] --> POS["solve_pos + joints<br/>SAT / α̃ / Static Cone"] --> VVEL["update + solve_vel<br/>Kinetic μ_d + Bounce"] --> SYNC["sync_transforms<br/>Gizmos / Snapshots"]
    end
    subgraph Scale["10,000-Body Production Architecture (The Avian Path)"]
        direction LR
        S1["Broadphase O(N log N):<br/>Dynamic BVH / Grid"] --> S2["Solver Scale & Parallelism:<br/>Island Sleeping + SIMD"] --> S3["High-Speed Safety:<br/>Swept CCD & Raycasts"]
    end
    Core -. "Scaling from 100 to 10,000+ bodies" .-> Scale
```

### 4. From Johan Helsing to Avian & Choosing a Physics Engine in Practice

In early 2022, [**Johan Helsing**](https://johanhelsing.studio/) published his [`johanhelsing/bevy_xpbd`](https://johanhelsing.studio/posts/bevy-xpbd/) blog prototype; [**Joona Aalto**](https://joonaa.dev/) (`Jondolf`) grew that spark into a full 2D/3D Bevy ECS physics engine, blended in Box2D v3's **TGS Soft** (*Temporal Gauss-Seidel* substepped soft impulses), and rebranded the project into [**Avian**](https://github.com/Jondolf/avian) (`avian2d` / `avian3d`).

When picking an engine for your next project, use this field guide:

| Physics Engine | Language & Ecosystem | Core Solver Architecture | Standout Strengths | Best Project Fit |
| :--- | :--- | :--- | :--- | :--- |
| [**`Avian`**](https://github.com/Jondolf/avian) (`avian2d` / `avian3d`) | Pure Rust (Native [Bevy](https://bevyengine.org/) ECS) | Substepped TGS Soft / XPBD + [`Parry`](https://parry.rs/) geometry | Native Bevy components & schedules, spatial queries, sleeping islands & `Gizmos` | **Default top pick for 2D & 3D games built in Bevy** |
| [**`Rapier`**](https://rapier.rs/) (`rapier2d` / `rapier3d`) | Pure Rust (Bevy, Rust & WASM) | Sequential Impulse / TGS + Featherstone `MultibodyJoint` | `enhanced-determinism` delivers **bit-exact cross-platform** (`x86`/ARM/WASM) determinism | Cross-platform rollback multiplayer, browser physics games, reduced-coordinate Rust robotics |
| [**`Box2D v3`**](https://box2d.org/) | C17 (bindings everywhere) | Multi-core graph-colored SIMD + `TGS Soft` | 20-year 2D gold standard; handles thousands of stacked 2D bodies at blistering speed | Custom C/C++ 2D engines & commercial 2D games needing peak pile density |
| [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics) | C++17 ([Godot 4](https://godotengine.org/) default 3D) | Lock-free multi-core job graph + deterministic mode | Built for *Horizon Forbidden West*; scales across 16+ cores + [`JoltViewer`](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md) `.jor` telemetry | Large 3D open worlds, cross-play multiplayer action games, Godot 4 3D |
| [**`NVIDIA PhysX 5`**](https://github.com/NVIDIA-Omniverse/PhysX) | C++ / CUDA ([Unity](https://unity.com/) & [Unreal](https://www.unrealengine.com/)) | `TGS` rigid + Featherstone + **GPU XPBD** cloth/fluids | AAA feature breadth; GPU-accelerated cloth, soft bodies & million-particle fluids | Unreal / Unity 3D productions, heavy destruction & rigid-soft-fluid coupling |
| [**`MuJoCo`**](https://mujoco.org/) | C / Python (DeepMind) | Generalized Coordinates + convex 5D/6D friction cones | Zero joint stretch at any mass ratio, smooth differentiable contacts + rolling friction | **Robotics control, reinforcement learning (RL), biomechanics & manipulation** |
| **Custom XPBD** ([`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)) | Any language (~1,500 LOC) | Position projection + $\tilde{\alpha} = \alpha / h^2$ + substeps | Zero black boxes; trivial to hack custom gravity, portals, ropes & bespoke game rules | Mechanics-driven indie games, soft-body puzzlers, education & solver R&D |

```admonish info title="Where to Go Next"
1. **The Essential XPBD Papers & Tutorials**: [Macklin et al. (2016) *XPBD*](https://mmacklin.com/xpbd.pdf) ($\tilde{\alpha}$ derivation), [Macklin et al. (2019) *Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf) (why substepping beats single-step iterations), [Müller et al. (2020) *Detailed Rigid Body Simulation with XPBD*](https://matthias-research.github.io/pages/publications/PBDBodies.pdf) (rigid-body friction & joints), and [Matthias Müller's *Ten Minute Physics*](https://matthias-research.github.io/pages/tenMinutePhysics/).
2. **[Erin Catto's *Solver2D*](https://box2d.org/posts/2024/02/solver2d/) (Box2D v3 Notes)**: How modern substepped impulse solvers (`TGS Soft`) and XPBD converge on harmonic-oscillator soft constraints.
3. **Read [`avian2d`](https://github.com/Jondolf/avian) Source Code**: `Position`, `Rotation(cos, sin)`, `PreviousPosition`, and `SubstepSchedule` are the direct production descendants of what you typed with your own hands!
```

---

## Capstone Hands-On Challenges

1. **Test Substep Stiffness Invariance Live**:
   Compare `SubstepCount(4)` vs. `SubstepCount(24)` (a $6\times$ substep ratio!) in `examples/part8_joints_compliance.rs`, pressing `K` once the cargo balls settle to verify center-plank `pos.y` matches within millimeters—then delete `* inv_h2` from `alpha_tilde` in `solve_distance_joints` to witness classic PBD's substep stiffening firsthand!
2. **Code Breakable Suspension-Bridge Cables**:
   Read physical cable tension $F = |\text{joint.lambda}| / h^2$ (in Newtons!) right after `solve_distance_joints` and despawn any joint exceeding `180.0 N`. Fling a heavy ball into mid-span with left-click drag and watch the bridge snap and swing from both stone piers!
3. **Upgrade `collect_collision_pairs` with a 50-Line Spatial Hash Grid**:
   Bucket each body's `Aabb` into a `HashMap<(i32, i32), Vec<usize>>` with `cell_size = 2.0` inside `src/collision.rs`, deduplicating pairs before `aabb_a.intersects(&aabb_b)`, and pour 2,000 marbles into Chapter 2's basin to measure the FPS jump!
