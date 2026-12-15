# XPBD Compliance & Engine Architecture Evolution

<!-- toc -->

Across seven chapters, `bevy_newton` has grown from bouncing point masses into a full 2D rigid-body engine: tall stacks hold steady under substepping, oriented boxes collide via SAT clipping and spin around their centers of mass, static and dynamic Coulomb friction lock blocks onto slopes and spin spheres into pure rolling, and an interactive `Gizmos` + JSON snapshot debugger lets us freeze and rewind time. Yet one big question has been hiding in plain sight since Chapter 0:

**We call our solver XPBD—Extended Position-Based Dynamics—yet every collision constraint we solved up to Chapter 7 pushed penetration straight to zero. Where is the "X"?**

The "X" lives in a single physical quantity: **Compliance ($\alpha$)**.

Adding compliance to the denominator of our position solver cures the oldest headache in classic Position-Based Dynamics (PBD)—springs whose stiffness mysteriously changes whenever frame rate or substep count changes—and unifies rock-hard rigid rods ($\alpha = 0$) with physically calibrated Hookean springs ($\alpha = 1/k$, measured in real meters per Newton) inside one formula. In the first half of this final chapter, we derive XPBD compliance and walk through `DistanceJoint` and our suspension-bridge demo. In the second half, we step back to see how a 1,500-line engine scales from 100 bodies to 10,000 bodies, and trace how Johan Helsing's 2022 tutorial series sparked **Avian** (`avian2d` / `avian3d`), the flagship native ECS physics engine in the Bevy ecosystem.

![XPBD compliant suspension bridge, rigid chain pendulum, and broadphase architecture](images/ch08-avian-evolution.png)

---

## Putting the "X" in XPBD: Why Classic PBD Struggled with Soft Constraints

When Matthias Müller et al. introduced classic Position-Based Dynamics (PBD) in 2007, positional constraints were derived as infinitely rigid equations—for example, enforcing a fixed distance $C(\mathbf{p}_a, \mathbf{p}_b) = \|\mathbf{p}_b - \mathbf{p}_a\| - L_0 = 0$ between two particles by projecting the full stretch error back to zero in one shot.

What if a designer wanted an elastic rope bridge or a soft car suspension instead of an unyielding iron bar? Classic PBD scaled the positional projection by a dimensionless "stiffness multiplier" $s \in (0, 1]$:
$$\Delta \mathbf{p}_{\text{PBD}} = s \cdot \Delta \mathbf{p}_{\text{rigid}}$$

That shortcut looks innocent on paper and falls apart in production. Suppose you tune a suspension spring to $s = 0.2$, eliminating $20\%$ of the stretch per iteration and leaving $80\%$:
- At **1 substep per frame**, residual stretch after one frame is $(1 - 0.2)^1 = 0.80$—a soft, bouncy elastic band.
- Later, to stabilize a tall crate stack elsewhere in the level, you raise `SubstepCount` from `1` to `12`. Now that same multiplier compounds twelve times per frame: $(1 - 0.2)^{12} \approx 0.0687$! Your soft rope bridge abruptly stiffens into a steel girder!
- Worse still, switching the simulation clock from 60 Hz to 120 Hz alters every spring, rope, and cloth panel across the entire game. Designers can never author physical stiffness in real units.

In 2016, Miles Macklin, Matthias Müller, and Nuttapong Chentanez published *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*, deriving constraint projection directly from elastic potential energy and implicit Euler integration. One timestep-scaled term $\tilde{\alpha}$ eliminated iteration-count and frame-rate coupling for good.

### Deriving XPBD Compliance from Hooke's Law

Take any scalar constraint $C(\mathbf{x})$—such as the axial stretch $C = \|\mathbf{x}_b - \mathbf{x}_a\| - L_0$ of a spring with Hookean stiffness $k$ (in $\text{N/m}$). Its elastic potential energy is:
$$U(\mathbf{x}) = \frac{1}{2} k \, C(\mathbf{x})^2$$

Storing stiffness $k$ directly creates a floating-point headache: representing an infinitely stiff rigid link requires $k \to \infty$, flooding IEEE-754 arithmetic with `f32::INFINITY` and `NaN`. XPBD flips stiffness upside down and stores **compliance** $\alpha$, the inverse stiffness:
$$\alpha = \frac{1}{k} \qquad (\text{units: }\text{m/N})$$
- **Infinitely rigid constraint (iron link, hard non-penetration)**: $\alpha = 0$, a clean floating-point `0.0`!
- **Compliant spring**: a $k = 500\,\text{N/m}$ spring has $\alpha = 1 / 500 = 0.002\,\text{m/N}$; softer springs simply have larger $\alpha$.

Taking the negative gradient of potential energy gives the physical restoring force acting on the bodies:
$$\mathbf{F}_c = -\nabla U^T = -k \, C(\mathbf{x}) \nabla C^T = -\frac{1}{\alpha} C(\mathbf{x}) \nabla C^T$$

Meanwhile, under implicit position integration over substep duration $h = \Delta t_{\text{sub}}$, an XPBD Lagrange multiplier $\lambda$ corresponds to constraint force $\mathbf{F}_c = \frac{\lambda}{h^2} \nabla C^T$. Equating the two force expressions cancels $\nabla C^T$ and links $\lambda$ directly to $C(\mathbf{x})$:
$$\frac{\lambda}{h^2} = -\frac{1}{\alpha} C(\mathbf{x}) \quad \Longrightarrow \quad C(\mathbf{x}) + \frac{\alpha}{h^2} \lambda = 0$$

Define the timestep-scaled compliance $\tilde{\alpha}$:
$$\tilde{\alpha} = \frac{\alpha}{\Delta t_{\text{sub}}^2} \qquad (\text{units: }\text{kg}^{-1}\text{, identical to inverse mass } w\text{!})$$

Suppose $\lambda$ holds the multiplier accumulated so far within the current substep (reset to $\lambda = 0$ at the beginning of every substep). We seek an increment $\Delta \lambda$ and generalized positional correction $\Delta \mathbf{x}$ satisfying $C(\mathbf{x} + \Delta \mathbf{x}) + \tilde{\alpha}(\lambda + \Delta \lambda) = 0$. First-order Taylor linearization around $\mathbf{x}$ gives:
$$C(\mathbf{x}) + \nabla C \, \Delta \mathbf{x} + \tilde{\alpha} \lambda + \tilde{\alpha} \Delta \lambda \approx 0$$

Substituting the mass- and inertia-weighted correction $\nabla C \, \Delta \mathbf{x} = (w_a + w_b) \Delta \lambda = w_{\text{eff}} \Delta \lambda$ yields the **core XPBD update equation**:
$$\Delta \lambda = \frac{-C(\mathbf{x}) - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}, \qquad \lambda \leftarrow \lambda + \Delta \lambda$$

Pause for a moment to appreciate what that denominator achieves:
1. **Rigid limit ($\alpha = 0$)**: $\tilde{\alpha} = 0$, collapsing straight back to $\Delta \lambda = \frac{-C}{w_a + w_b}$—the exact hard projection formula we used across Chapters 1 through 7!
2. **Physical spring ($\alpha = 1/k > 0$)**: Halving the substep duration ($h \to h/2$) automatically quadruples $\tilde{\alpha} = \alpha / h^2$, shrinking each substep's positional pull so that the physical restoring force $F = \lambda / h^2$ stays locked onto $-k C$ regardless of frame rate or substep count!

![Naive PBD stiffness trap vs. XPBD compliance frame-rate invariance and DistanceJoint geometry](images/svg/ch08-pbd-vs-xpbd-invariance.svg)

---

## Worked Numerical Example: A $k = 500\,\text{N/m}$ Spring Across Tick Rates & Substeps

Let's plug real numbers into $\Delta \lambda = \frac{-C - \tilde{\alpha}\lambda}{w_{\text{eff}} + \tilde{\alpha}}$ across three completely different timestep configurations to verify frame-rate invariance firsthand.

### Setup

- Physical spring stiffness $k = 500\,\text{N/m}$, so compliance is $\alpha = \frac{1}{500} = 0.002\,\text{m/N}$;
- Top anchor fixed to a static post ($w_a = 0$), bottom anchor attached to the center of a $m = 2.0\,\text{kg}$ bob ($w_b = 0.5\,\text{kg}^{-1}$, zero lever arm so $w_{\text{eff}} = 0.5\,\text{kg}^{-1}$);
- Rest length $L_0 = 1.00\,\text{m}$, currently stretched to $L = 1.10\,\text{m}$, giving constraint violation $C = L - L_0 = +0.10\,\text{m}$;
- Analytical Hooke's law predicts an upward restoring force and instantaneous acceleration of:
  $$F_{\text{exact}} = -k C = -500 \times 0.10 = -50.0\,\text{N} \quad \Longrightarrow \quad a_{\text{exact}} = \frac{F_{\text{exact}}}{m} = -25.0\,\text{m/s}^2$$

Now evaluate the first substep ($\lambda = 0$) under three different schedules:

1. **Schedule A: 60 Hz fixed tick with 12 substeps (`bevy_newton` default)**
   - Substep duration $h = \frac{1}{60 \times 12} = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}$, $h^2 = \frac{1}{518{,}400}\,\text{s}^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$;
   - Scaled compliance:
     $$\tilde{\alpha} = \frac{0.002}{1 / 518{,}400} = 0.002 \times 518{,}400 = 1036.80\,\text{kg}^{-1}$$
   - Multiplier increment:
     $$\Delta \lambda = \frac{-0.10 - 0}{0.5 + 1036.80} = \frac{-0.10}{1037.30} \approx -9.64041 \times 10^{-5}\,\text{kg}\cdot\text{m}$$
   - Positional pullback during this substep: $\Delta y = -w_b \Delta \lambda \approx +4.82021 \times 10^{-5}\,\text{m}$;
   - Effective physical spring force and acceleration:
     $$F_{\text{eff}} = \frac{\Delta \lambda}{h^2} = -9.64041 \times 10^{-5} \times 518{,}400 = -49.9759\,\text{N}, \qquad a_{\text{eff}} = -24.988\,\text{m/s}^2$$
     That sits within **$0.05\%$** of exact Hooke's law ($-50.0\,\text{N}$)! The tiny $0.024\,\text{N}$ difference is simply the unconditionally stable implicit-Euler factor $\frac{1}{1 + w_{\text{eff}} / \tilde{\alpha}} = \frac{1}{1 + k h^2 / m}$.

2. **Schedule B: 120 Hz high-frequency tick with 12 substeps (1440 Hz substep rate)**
   - Substep duration halves to $h = \frac{1}{1440}\,\text{s}$, $h^2 = \frac{1}{2{,}073{,}600}\,\text{s}^2$;
   - $\tilde{\alpha}$ quadruples automatically: $\tilde{\alpha} = 0.002 \times 2{,}073{,}600 = 4147.20\,\text{kg}^{-1}$;
   - $\Delta \lambda$ shrinks by a factor of four: $\Delta \lambda = \frac{-0.10}{0.5 + 4147.20} \approx -2.41098 \times 10^{-5}\,\text{kg}\cdot\text{m}$;
   - Effective physical force:
     $$F_{\text{eff}} = \frac{\Delta \lambda}{h^2} = -2.41098 \times 10^{-5} \times 2{,}073{,}600 = -49.9940\,\text{N}, \qquad a_{\text{eff}} = -24.997\,\text{m/s}^2$$

3. **Schedule C: 60 Hz tick with 1 single substep (coarse $h = 1/60\,\text{s}$)**
   - $\tilde{\alpha} = 0.002 \times 3600 = 7.20\,\text{kg}^{-1}$, $\Delta \lambda = \frac{-0.10}{0.5 + 7.20} \approx -1.29870 \times 10^{-2}\,\text{kg}\cdot\text{m}$;
   - Effective physical force $F_{\text{eff}} = \Delta \lambda \times 3600 = -46.7532\,\text{N}$—even at a $12\times$ coarser timestep, force stays right around $-47\,\text{N}$ instead of collapsing $12\times$ like naive PBD! Better still, when the $2.0\,\text{kg}$ bob hangs motionless under Earth gravity ($g = 9.81\,\text{m/s}^2$), **all three schedules converge to the exact same static equilibrium sag**:
     $$\Delta y_{\text{eq}} = \frac{m g}{k} = \frac{2.0 \times 9.81}{500} = 0.03924\,\text{m} = 3.924\,\text{cm}$$

---

## Code Walkthrough: `Compliance`, `DistanceJoint`, and the Suspension Bridge

In `bevy_newton`, `src/components.rs` exposes `Compliance` alongside a two-body `DistanceJoint` supporting arbitrary local anchor offsets on rotating rigid bodies:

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
```

Thanks to Bevy 0.20's `#[require(Compliance)]`, spawning `DistanceJoint::new(a, b, len)` defaults automatically to `Compliance(0.0)` (an inextensible rigid link). Pair it with `Compliance::from_stiffness(450.0)` and the exact same component behaves as a calibrated $450\,\text{N/m}$ Hookean spring!

At the start of every substep, `integrate` (`src/integrator.rs`) zeros out `joint.lambda = 0.0`. Then, during `SubstepSet::SolvePositions`, `solve_distance_joints` (`src/solver.rs`) transforms both local anchors into world space, evaluates $\Delta \lambda$, and applies both linear shifts and rotational torques:

```rust
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
        Option<&RigidBody>,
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
            effective_inv_mass_inertia(a.4, a.5, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.5, b.2, b.3, b.1.is_some());

        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let world_a = a.0.0 + r_a;
        let world_b = b.0.0 + r_b;

        let diff = world_b - world_a;
        let len = diff.length();
        let dir = if len > 1e-8 { diff / len } else { Vec2::Y };

        let c = len - joint.rest_length;
        let alpha = compliance.map_or(0.0, |comp| comp.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;

        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let denom = w_a + w_b + alpha_tilde;
        if denom <= 1e-12 {
            continue;
        }

        let delta_lambda = (-c - alpha_tilde * joint.lambda) / denom;
        joint.lambda += delta_lambda;

        // `∇_{p_a} C = -dir`, `∇_{p_b} C = +dir`, so `Δp_a = -w_a Δλ dir` and `Δp_b = +w_b Δλ dir`.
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

Notice how `local_anchor_a` and `local_anchor_b` interact with `cross_2d(r_a, impulse)`: pinning joints to the left and right ends of each bridge plank (`Vec2::new(-half_w, 0.0)` and `Vec2::new(half_w, 0.0)`) automatically tilts the planks along a smooth catenary curve as heavy loads roll across them!

```admonish warning title="Never Forget to Reset joint.lambda = 0.0 at the Start of Every Substep!"
In $\Delta \lambda = \frac{-C - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}$, $\lambda$ tracks the total Lagrange multiplier accumulated **within the current substep** across multiple Gauss-Seidel solver iterations—never a running sum across separate timesteps!

If you forget to zero `joint.lambda = 0.0` inside `integrate` (`src/integrator.rs`) at the start of each substep, stale $\lambda$ values feed back through $-\tilde{\alpha}\lambda$ on subsequent substeps and pump wild self-excited oscillations into every spring. Accumulate `joint.lambda += delta_lambda` across iterations within a substep, and reset it to `0.0` whenever a new substep begins.
```

Run the Chapter 8 demo to see rigid and compliant constraints side by side:

```bash
cargo run --example part8_joints_compliance
```

On the left hangs a three-link chaotic pendulum (`Compliance::RIGID`, $\alpha = 0$) whose link lengths stay locked at `1.45 m`. Spanning the center and right is a seven-plank suspension bridge linked by calibrated springs (`Compliance::from_stiffness(450.0)`, $\alpha = 1/450\,\text{m/N}$) with axial damping. Watch two heavy $2.4\,\text{kg}$ cargo spheres drop onto the bridge deck: the planks flex downward to absorb the impact, propagate tension waves out to the stone piers, and rebound smoothly into static equilibrium. Gold joint lines rendered by `NewtonDebugPlugin` let you inspect every anchor live while flinging extra weights onto the bridge with your mouse!

---

## Scaling from 100 Bodies to 10,000 Bodies: Production Engine Architecture

In roughly 1,500 lines of safe, readable Rust, `bevy_newton` simulates rigid bodies, SAT manifolds, rotational inertia, Coulomb friction, compliant joints, and deterministic snapshots. For indie games with 100 to 300 active rigid bodies on screen, our current pipeline finishes each tick in well under a millisecond.

What happens if you build a massive castle-siege game and spawn **10,000 dynamic bodies** at once? Open `src/collision.rs` and look at `collect_collision_pairs`:

```rust
    for i in 0..bodies.len() {
        let (ent_a, aabb_a, static_a) = bodies[i];
        for &(ent_b, aabb_b, static_b) in &bodies[(i + 1)..] {
            if static_a && static_b {
                continue;
            }
            if aabb_a.intersects(&aabb_b) {
                pairs.0.push((ent_a, ent_b));
            }
        }
    }
```

We already included one smart optimization in `update_aabbs`: inflating each dynamic body's AABB by a velocity-proportional speculative margin (`AABB_VEL_MARGIN_FACTOR * dt * speed`) so broadphase runs **once per frame** outside the 12-substep loop rather than twelve times. Even so, that nested loop scales as $O(N^2)$:
- At $N = 100$, it performs $\frac{100 \times 99}{2} = 4{,}950$ AABB intersection tests—microseconds of work.
- At $N = 10{,}000$, pair tests explode to $\frac{10{,}000 \times 9{,}999}{2} = 49{,}995{,}000$ checks per tick (three billion checks per second at 60 Hz!), blowing your entire frame budget before narrowphase even starts.

Graduating from a 100-body educational engine to a 10,000-body production engine rests on three architectural pillars:

![XPBD compliance springs alongside a spatial hash broadphase grid](images/svg/xpbd-compliance-broadphase.svg)

### 1. Spatial Broadphase Acceleration (Spatial Hashing & Dynamic BVH)
A projectile in the top-left corner of the map cannot possibly collide with a crate in the bottom-right corner. Production broadphases prune distant pairs in near-$O(N)$ time using two classic structures:
- **Uniform Spatial Hash Grid**: Partition 2D space into square cells of width $\approx 2 \times \text{average body diameter}$, hashing every AABB into the integer `(gx, gy)` cells it overlaps. Only bodies sharing a cell are tested for AABB overlap. For roughly uniform body sizes (marbles, debris, particle fluids), fifty lines of grid hashing speeds up pair collection by orders of magnitude.
- **Dynamic Bounding Volume Hierarchy (BVH) / Sweep-and-Prune**: When tiny $0.1\,\text{m}$ bullets coexist with $200\,\text{m}$ starships, a fixed grid forces huge bodies into thousands of cells. An incrementally updated binary AABB tree (using padded "fat AABBs" so minor jitter does not trigger tree rebuilds) handles arbitrary size ratios cleanly while doubling as an $O(\log N)$ accelerator for raycasts and shapecasts.

![World-space padded AABB envelopes around rotated shapes and two-stage Broadphase-to-Narrowphase pruning](images/svg/aabb-broadphase-pruning.svg)

### 2. Simulation Islands, Sleeping & Multi-Core Graph Coloring
In a fortress built from 5,000 stacked stone blocks, firing a cannonball into the west gate leaves 4,500 bricks on the east wall completely undisturbed. Integrating gravity and solving 12 substeps of contact constraints on 4,500 motionless bricks every frame wastes $90\%$ of your CPU!
- Production engines build an undirected **constraint graph** (bodies as nodes, active contacts and joints as edges) and extract connected components called **Simulation Islands**.
- Whenever every body in an island keeps $\|\mathbf{v}\|$ and $|\omega|$ below a small threshold for half a second, the engine tags that island `Sleeping` and skips it completely during integration and solving—dropping its CPU cost to **zero** until an awake body's AABB overlaps a sleeping collider and wakes the island back up.
- Better yet, separate awake islands share zero bodies and can be solved in parallel across Bevy's multi-threaded task pool! For single giant piles, engines partition constraints via **Graph Coloring** so no two constraints of the same color touch the same body, solving 4 to 8 contacts simultaneously in SIMD registers without data races.

### 3. Continuous Collision Detection (Swept CCD & Speculative Contacts)
Twelve substeps shrink our timestep to $1/720\,\text{s}$, stopping everyday fast objects cleanly. Yet a $0.02\,\text{m}$-radius sniper round flying at $800\,\text{m/s}$ still travels $1.11\,\text{m}$ per substep—enough to skip straight past a thin wall. Production engines let fast projectiles opt into **Swept CCD**: casting the moving shape along $[\mathbf{p}_{\text{prev}}, \mathbf{p}]$ against candidate obstacles to find the exact earliest Time of Impact $\text{TOI} \in [0, 1]$ (or generating **speculative contact constraints** ahead of impact) so paper-thin walls stop hypersonic projectiles reliably.

Here is how `bevy_newton`'s architecture maps directly onto those production upgrades:

```mermaid
flowchart TB
    subgraph Core["bevy_newton Core Pipeline (Built Across Chapters 1–8)"]
        direction LR
        BP["Broadphase Padded AABBs & Pair Collection (update_aabbs / collect_collision_pairs)"] --> SUB["PhysicsSubstepSchedule x 12 (h = Δt / 12)"]
        subgraph Inner["Per-Substep XPBD Loop"]
            direction LR
            INT["integrate: Gravity prediction & PrevPos / PrevRot"] --> POS["solve_positions + solve_distance_joints: SAT / Compliance α̃ / Static Cone"]
            POS --> UVEL["update_velocities: Derive Vel & AngVel from Δpos, Δrot"]
            UVEL --> VVEL["solve_velocities: Dynamic Coulomb Friction + Restitution"]
        end
        SUB --> Inner
        Inner --> SYNC["sync_transforms + NewtonDebugPlugin (Gizmos / JSON Snapshots)"]
    end

    subgraph Scale["10,000-Body Production Architecture (The Avian Path)"]
        direction LR
        S1["Dynamic BVH / Spatial Hash Broadphase (O(N²) -> O(N log N))"]
        S2["Island Graph & Sleeping + Graph-Colored Multi-Core SIMD Solver"]
        S3["Swept CCD / Speculative Contacts & Spatial Ray/Shape Queries"]
    end

    BP -. "Replace nested loop" .-> S1
    POS -. "Skip resting islands & parallelize" .-> S2
    INT -. "Catch hypersonic projectiles" .-> S3
```

---

## Architectural Retrospective: From Johan Helsing's `bevy_xpbd` to Avian

Before closing the book, take a look at the real open-source lineage behind the code you just built.

In January 2022, indie developer **Johan Helsing** wanted a physics engine for his space game where rigid bodies, soft bodies, and fluids could interact natively inside Bevy's ECS. Inspired by Matthias Müller's *Ten Minute Physics* series and the XPBD papers, he published his seven-part tutorial blog and prototype repository `johanhelsing/bevy_xpbd`. Two architectural bets in his prototype stood out immediately: **representing physics state as flat, idiomatic Bevy ECS components** rather than opaque wrapper handles around an external C++-style world, and **leaning on high-frequency substepping** to keep stacks crisp and simple.

Soon afterward, Finnish developer **Joona Aalto (`Jondolf`)** picked up that torch—starting from Johan Helsing's tutorial concepts and building a full-scale 2D and 3D native Bevy ECS physics engine initially named `bevy_xpbd`. Over the next two years, the community expanded it with `parry`-powered convex polygon and trimesh collision detection, Dynamic BVH broadphase trees, revolute/prismatic/spherical joints, simulation island sleeping, swept CCD, and spatial raycasting/shapecasting pipelines.

At the same time, real-time physics research kept moving forward: while building Box2D v3, Erin Catto published *Solver2D*, comparing XPBD substepping against **TGS Soft** (Temporal Gauss-Seidel impulse solving with frequency/damping soft constraints) under extreme mass ratios. Absorbing those advances into its solver core, `bevy_xpbd` outgrew its original name and rebranded into **[Avian](https://github.com/Jondolf/avian)** (`avian2d` and `avian3d`)—now the premier native ECS physics engine for Bevy.

```admonish info title="Where to Go Next"
Because you derived and implemented every layer of `bevy_newton` from scratch, primary research papers and production engine codebases will now read like familiar territory:

1. **The Three Essential XPBD Papers**:
   - Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), *XPBD: Position-Based Simulation of Compliant Constrained Dynamics* (the original derivation of $\tilde{\alpha} = \alpha / \Delta t^2$);
   - Miles Macklin et al. (2019), *Small Steps in Physics Simulation* (mathematical proof of why substepping converges dramatically faster than single-step solver iterations);
   - Matthias Müller et al. (2020), *Detailed Rigid Body Simulation with Extended Position Based Dynamics* (the blueprint for our Chapters 5, 7, and 8 generalized inverse mass, static/dynamic friction split, and joint solvers).
2. **Erin Catto's *Solver2D* (Box2D v3 Notes)**: Compare how modern substepped impulse solvers (TGS Soft) and XPBD converge on harmonic oscillator tuning (natural frequency in Hz and damping ratio) for joints and contacts.
3. **Read `avian2d` Source Code Directly**: Open `avian2d`'s `BroadPhasePlugin`, `IslandPlugin`, and substep solver schedules—`Position`, `Rotation(cos, sin)`, `PreviousPosition`, and `SubstepSchedule` are the direct production descendants of what you built here!
```

---

## Capstone Hands-On Challenges

1. **Test Substep Stiffness Invariance Live**:
   In `examples/part8_joints_compliance.rs`, insert `.insert_resource(SubstepCount(4))` into `App::new()`, let the cargo spheres settle on the suspension bridge, and press `K` to record the center plank's equilibrium `pos.y` in `/tmp/bevy_newton_snapshot.json`. Now raise substeps sixfold to `.insert_resource(SubstepCount(24))` and run again—verify that resting bridge sag matches within millimeters! Then try removing `* inv_h2` from `alpha_tilde` inside `solve_distance_joints` to witness classic PBD's substep-dependent stiffening bug with your own eyes.
2. **Build Breakable Suspension-Bridge Cables**:
   XPBD hands you real physical tension for free: at the end of every substep, the force in Newtons carried by a `DistanceJoint` is $F = \frac{|\text{joint.lambda}|}{\Delta t_{\text{sub}}^2}$! Add a 10-line system right after `solve_distance_joints` that despawns any joint entity whose tension exceeds `180.0 N`. Fling a heavy ball hard into mid-span with left-click drag and watch the suspension bridge snap in half and swing from both stone piers!
3. **Upgrade `collect_collision_pairs` with a 50-Line Spatial Hash Grid**:
   Replace the nested loop in `src/collision.rs` with a `HashMap<(i32, i32), Vec<usize>>` bucketing each body's `Aabb` across integer grid cells of width `cell_size = 2.0`, deduplicating candidate pairs before calling `aabb_a.intersects(&aabb_b)`. Pour 2,000 marbles into Chapter 2's basin and measure the FPS jump!
