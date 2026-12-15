# Static & Dynamic Coulomb Friction

<!-- toc -->

Run any rigid-body simulation built up to Chapter 5 for ten seconds and something feels immediately off: the entire world behaves as if it were coated in industrial grease. Stack five crates slightly off-center and they drift sideways forever until the tower collapses. Rest a wooden block on a gentle $5^\circ$ ramp and it glides all the way to the bottom like a curling stone on freshly pebble-sprayed ice. Toss a ball diagonally onto the floor and it skids horizontally without ever picking up spin.

Without friction, our contacts only push and bounce along the surface normal $\mathbf{n}$. Nothing resists sliding along the surface tangent $\mathbf{t}$. And without a tangential force acting at the rim of a wheel or sphere, the ground can never exert a torque around the center of mass to make anything roll.

![Coulomb friction comparison across icy, brushed-metal, and high-grip rubber ramps](images/ch07-coulomb-friction.png)

In Part 7 of Johan Helsing's original 2022 `bevy_xpbd` blog series, he began sketching an "infinite friction" model—unconditionally zeroing out tangential contact displacement—before the post ended midway as an unfinished draft. Infinite friction takes barely five lines of code, yet its physics feel like industrial Velcro: a crate will stick motionless even to an $89^\circ$ cliff face.

Real surfaces obey **Coulomb's Law of Friction**, where the maximum tangential resistance scales directly with the normal force pressing the two bodies together. Following Matthias Müller et al.'s 2020 paper *Detailed Rigid Body Simulation with Extended Position Based Dynamics*, we will implement both **position-level static friction** and **velocity-level dynamic friction** in `bevy_newton`.

---

## Why Infinite Friction Falls Short: The Coulomb Friction Cone

Recall the two empirical laws of dry friction between two contacting surfaces pressed together by a normal force $F_n \ge 0$:

1. **Static regime (no relative slip)**: As long as external shear forces trying to slide the contact stay below the static threshold $\mu_s F_n$, microscopic surface asperities interlock and hold the contact point stationary with zero slip:
   $$|F_t| \le \mu_s F_n$$
2. **Dynamic / kinetic regime (active sliding)**: Once shear demand exceeds $\mu_s F_n$, the static lock breaks and the surfaces slide past one another, experiencing an opposing kinetic friction force proportional to $F_n$:
   $$|F_t| = \mu_d F_n$$

Most physical materials satisfy $\mu_s \ge \mu_d$: breaking a heavy crate loose from rest takes a harder shove than keeping it sliding across the warehouse floor. Plotting the total contact reaction vector $\mathbf{F} = F_n \mathbf{n} + F_t \mathbf{t}$ geometrically forms a cone of half-angle $\arctan \mu_s$ around the contact normal—known across physics engine literature as the **Coulomb Friction Cone**.

![Coulomb friction cone and static vs. dynamic clamping geometry](images/svg/coulomb-friction-cone.svg)

Put a magnifying glass up to the seam between two wooden planks and the switch from static to dynamic friction makes immediate physical sense. Even sanded wood is covered in microscopic jagged ridges. At rest, upper ridges settle deep into lower valleys and interlock—resisting sideways shoves through elastic micro-deformation. Push hard enough to snap or ride up over those ridge peaks and the upper plank starts "surfing" across the tips, never giving the peaks time to drop back into valleys; resistance drops from the static breakaway peak $\mu_s F_n$ down to the lower kinetic sliding plateau $\mu_d F_n$.

In force-based or pure velocity-damping engines, static friction is notoriously tricky: pure velocity damping can only generate resistance *after* a body starts moving, leaving tiny downhill velocities so blocks parked on a slope slowly creep downward over several minutes. XPBD gives us two built-in superpowers here:
- We solve constraints directly in **position space**, pinning a locked contact point back to its exact pre-substep coordinates with **zero numerical creep**.
- Our normal penetration solver already computes the normal Lagrange multiplier $\lambda_n$ on every substep—handing us an exact ruler for normal contact pressure at zero extra cost.

### From 2D Segments to 3D Cones: Circular Cones vs. 4-Sided Friction Pyramids

In a 2D engine (`bevy_newton` or `Box2D`), a contact surface has only a single tangent line (sliding left versus right along a slope), so the cross-section of the friction cone reduces to a simple 1D interval: $F_t \in [-\mu F_n, +\mu F_n]$.

Step into a 3D engine—picture a crate sliding across a flat warehouse floor—and the tangent plane spans two perpendicular axes $\mathbf{t}_1$ and $\mathbf{t}_2$. The crate can slide in any $360^\circ$ compass direction! True Coulomb friction bounds the combined 2D shear vector inside a circle:
$$\sqrt{F_{t,1}^2 + F_{t,2}^2} \le \mu F_n$$

Together with the vertical normal axis $F_n$, that circle sweeps out a true **circular cone**. Classic 3D engines such as **Bullet** and early **PhysX** formulated contact solving as a **Linear Complementarity Problem (LCP)**—plainly speaking, an algebraic solver that only accepts *flat linear inequalities* and cannot directly handle a curved square-root circle. Their classic workaround approximated the circular cone as a **4-Sided Friction Pyramid**, clamping $|F_{t,1}| \le \mu F_n$ and $|F_{t,2}| \le \mu F_n$ independently along the two tangent axes.

That square approximation produces a famous gameplay quirk: when a crate or drifting race car slides at a $45^\circ$ diagonal to the tangent axes, the corner of the square reaches $\sqrt{(\mu F_n)^2 + (\mu F_n)^2} = \sqrt{2}\,\mu F_n \approx 1.414\,\mu F_n$—giving **$41\%$ extra diagonal grip** compared to sliding due north or east (**anisotropy**)! Modern iterative engines (**Jolt Physics**, **Rapier**, **Box2D v3**, and 3D XPBD / **Avian3D**) clamp the full tangent vector radially ($\|\mathbf{j}_t\| \le \mu j_n$) at the cost of one fast square root, preserving uniform $360^\circ$ isotropic sliding.

---

## Modeling Surface Friction & Material Combination

Let's start with the `Friction` component in `src/components.rs`:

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
```

Friction belongs to a *pair* of interacting surfaces rather than a single body in isolation. When body `a` contacts floor `b`, `Friction::combine(a, b)` takes their non-negative arithmetic mean. Through Bevy 0.20 Required Components (`#[require(..., Friction, ...)]`), every `DynamicBody` and `StaticBody` automatically carries `Friction::default()` ($\mu_s = 0.5, \mu_d = 0.4$) unless overridden.

### What Happens When Wet Ice Hits Racing Rubber? Material Combine Rules Across Engines

Pause and test arithmetic averaging against an extreme physical pairing: drop a melting block of wet ice ($\mu_{\text{ice}} = 0.02$) onto high-grip racing tire rubber ($\mu_{\text{rubber}} = 0.98$). Arithmetic averaging yields `(0.02 + 0.98) / 2 = 0.50`—letting wet ice grip a $26^\circ$ rubber slope like dry lumber! Physically, the meltwater film on the ice lubricates the entire boundary; grip is bottlenecked by the *slipperiest* surface in the pair.

Production physics engines solve material mixing in two standard ways:

1. **Box2D's Geometric Mean ($\mu = \sqrt{\mu_a \mu_b}$)**:
   Erin Catto's **Box2D** combines friction coefficients via square-root multiplication by default. Two identical surfaces preserve their coefficient ($\sqrt{0.6 \times 0.6} = 0.6$), yet the moment *either* surface is frictionless ice ($\mu_a = 0$), $\sqrt{0 \times 0.98} = 0$ automatically makes the contact frictionless without needing special flags!
2. **Four-Mode Priority Rules in PhysX, Unity, Rapier, Jolt & Avian**:
   **NVIDIA PhysX**, Unity (`PhysicsMaterialCombine`), **Rapier** (`CoefficientCombineRule`), and **Avian** let each collider choose a combine rule enum (resolving conflicts via priority order `Max > Multiply > Min > Average`):
   - `Average` ($\frac{\mu_a + \mu_b}{2}$): sensible everyday default for wood, brick, stone, and metal props;
   - `Min` ($\min(\mu_a, \mu_b)$): essential for ice rinks, oil slicks, and Teflon slides so rubber boots still slip on ice;
   - `Multiply` ($\mu_a \cdot \mu_b$): useful when damp surfaces scale down partner traction proportionally;
   - `Max` ($\max(\mu_a, \mu_b)$): handy for gameplay Velcro, sticky slime traps, or climbing gloves that grip anything they touch.

If your own game features icy levels, swapping `0.5 * (a + b)` inside `Friction::combine` for `a.min(b)` or `(a * b).sqrt()` takes two tokens of Rust.

---

## Stage 1: Position-Level Static Friction (`solve_positions`)

Our goal during position solving is straightforward: **if two touching material points slipped tangentially during the current substep, check whether pulling them completely back together fits inside the static friction cone—and if it does, undo that tangential slip completely.**

### 1. Reconstructing True Material-Point Slip $\Delta \mathbf{p}_t$

For non-rotating particles, relative movement over a substep is just $(\mathbf{p}_a - \mathbf{p}_{a,\text{prev}}) - (\mathbf{p}_b - \mathbf{p}_{b,\text{prev}})$. For rotating 2D rigid bodies, **zero center-of-mass motion does not imply zero contact-point slip**! Picture a wheel spinning rapidly in mid-air and dropping straight onto asphalt: its center of mass has zero horizontal displacement, yet its bottom rim scrapes fiercely against the road.

To capture both translation and rotation, we track **where the currently touching material points were located at the start of the substep**.

Suppose narrowphase collision detection gives world-space contact anchors:
$$\mathbf{c}_a = \mathbf{p}_a + \mathbf{r}_a, \qquad \mathbf{c}_b = \mathbf{p}_b + \mathbf{r}_b$$
where $\mathbf{r}_a, \mathbf{r}_b$ are the current world-space lever arms from each body's center of mass to the contact point, and $\mathbf{q}_a, \mathbf{q}_b$ (`Rot { cos, sin }`) are the current orientations.

First, un-rotate $\mathbf{r}_a$ into Body A's local body frame using the inverse rotation $\mathbf{q}_a^{-1}$:
$$\mathbf{r}_{a,\text{local}} = \mathbf{q}_a^{-1} \mathbf{r}_a$$
Because a rigid body does not deform, that exact material point sat at the same local coordinates $\mathbf{r}_{a,\text{local}}$ at the beginning of the substep. Transforming it into world space using the pre-substep position $\mathbf{p}_{a,\text{prev}}$ (`PrevPos`) and pre-substep orientation $\mathbf{q}_{a,\text{prev}}$ (`PrevRot`) reveals where Body A's contact point started the substep:
$$\mathbf{c}_{a,\text{prev}} = \mathbf{p}_{a,\text{prev}} + \mathbf{q}_{a,\text{prev}} \mathbf{r}_{a,\text{local}}$$
Doing the exact same reconstruction for Body B:
$$\mathbf{r}_{b,\text{local}} = \mathbf{q}_b^{-1} \mathbf{r}_b, \qquad \mathbf{c}_{b,\text{prev}} = \mathbf{p}_{b,\text{prev}} + \mathbf{q}_{b,\text{prev}} \mathbf{r}_{b,\text{local}}$$

Subtracting the two displacements gives the true relative movement of the contact points across the substep:
$$\Delta \mathbf{p} = (\mathbf{c}_a - \mathbf{c}_{a,\text{prev}}) - (\mathbf{c}_b - \mathbf{c}_{b,\text{prev}})$$

Stripping out any motion along the contact normal $\mathbf{n}$ isolates the **tangential slip vector** $\Delta \mathbf{p}_t$:
$$\Delta \mathbf{p}_t = \Delta \mathbf{p} - (\Delta \mathbf{p} \cdot \mathbf{n})\,\mathbf{n}$$

If the slip distance $s = \|\Delta \mathbf{p}_t\| \le 10^{-8}\,\text{m}$, there is nothing to correct. Otherwise we define the unit slip tangent:
$$\mathbf{t} = \frac{\Delta \mathbf{p}_t}{\|\Delta \mathbf{p}_t\|}$$

![Reconstructing material-point pre-substep positions and decomposing tangential slip](images/svg/ch07-material-point-slip.svg)

### 2. Tangential Generalized Inverse Mass & the Static Cone Check

Just like normal collision solving in Chapter 5, pulling an off-center contact point along $\mathbf{t}$ both translates the center of mass and twists the body. Each body's **generalized inverse mass** along $\mathbf{t}$ is:
$$w_{a,t} = m_a^{-1} + I_a^{-1} (\mathbf{r}_a \times \mathbf{t})^2, \qquad w_{b,t} = m_b^{-1} + I_b^{-1} (\mathbf{r}_b \times \mathbf{t})^2$$
using the 2D scalar cross product $\mathbf{r} \times \mathbf{t} = r_x t_y - r_y t_x$.

To pull the tangential slip $s = \|\Delta \mathbf{p}_t\|$ all the way back to zero (hard constraint with compliance $\alpha = 0$), the required tangential Lagrange multiplier increment is:
$$\Delta \lambda_t = \frac{\|\Delta \mathbf{p}_t\|}{w_{a,t} + w_{b,t}}$$

Now comes the physical gatekeeper: **can static friction sustain $\Delta \lambda_t$?**

In XPBD, any positional Lagrange multiplier $\lambda$ relates to its physical constraint force $F$ via $F = \lambda / \Delta t_{\text{sub}}^2$. During the normal non-penetration step right before friction, the solver already obtained the normal multiplier $\lambda_n \ge 0$ (representing $F_n = \lambda_n / \Delta t_{\text{sub}}^2$). Multiplying Coulomb's static threshold $|F_t| \le \mu_s F_n$ by $\Delta t_{\text{sub}}^2$ on both sides cancels the substep duration out completely:
$$\Delta \lambda_t \le \mu_s \lambda_n$$

Both $\Delta \lambda_t$ and $\lambda_n$ share identical positional-impulse units ($\text{kg}\cdot\text{m}$), so we compare them directly without touching $\Delta t_{\text{sub}}$:

- **If $\Delta \lambda_t \le \mu_s \lambda_n$ (inside the static cone)**: Static friction holds! Applying positional impulse $\mathbf{P}_t = \Delta \lambda_t \mathbf{t}$ pins the contact points together in both position and angle:
  $$\mathbf{p}_a \leftarrow \mathbf{p}_a - m_a^{-1} \mathbf{P}_t, \qquad \mathbf{p}_b \leftarrow \mathbf{p}_b + m_b^{-1} \mathbf{P}_t$$
  $$\theta_a \leftarrow \theta_a - I_a^{-1} (\mathbf{r}_a \times \mathbf{P}_t), \qquad \theta_b \leftarrow \theta_b + I_b^{-1} (\mathbf{r}_b \times \mathbf{P}_t)$$
- **If $\Delta \lambda_t > \mu_s \lambda_n$ (outside the static cone)**: Static interlocking breaks! We apply **zero positional correction** (`return 0.0`) and let `solve_velocities` apply dynamic friction $\mu_d$ in velocity space.

```admonish warning title="Why Return 0.0 Instead of Clamping in Position Space When Static Friction Breaks?"
A classic bug when implementing XPBD friction is writing `let clamped = delta_lambda_t.min(mu_s * lambda_n)` inside `solve_positions` *and* also running dynamic friction inside `solve_velocities`.

Trace what happens if you do both: right after `solve_positions`, `update_velocities` sets $\mathbf{v} = (\mathbf{p} - \mathbf{p}_{\text{prev}}) / \Delta t_{\text{sub}}$. A partial position shift of $\mu_s \lambda_n$ automatically subtracts $\mu_s \lambda_n / \Delta t_{\text{sub}}$ of velocity impulse from the sliding body. When `solve_velocities` then subtracts *another* $\mu_d \lambda_n / \Delta t_{\text{sub}}$, the sliding body suffers an effective friction coefficient of $\mu_s + \mu_d$—nearly double what you asked for!

Following Müller et al. (2020), keeping position-level static lock all-or-nothing prevents double-counting: locked contacts stay 100% creep-free in position space, while sliding contacts are decelerated purely by $\mu_d$ in velocity space.
```

---

## Stage 2: Velocity-Level Dynamic Friction (`solve_velocities`)

Whenever static friction breaks—or a fast-moving crate is already skidding across a floor—the substep proceeds past `update_velocities` into `solve_velocities`. Here kinetic friction opposes relative tangential velocity using $\mu_d$.

First, compute each body's world velocity at the contact anchor using $\mathbf{r}^\perp = (-r_y, r_x)$:
$$\mathbf{v}_{c,a} = \mathbf{v}_a + \omega_a \mathbf{r}_a^\perp, \qquad \mathbf{v}_{c,b} = \mathbf{v}_b + \omega_b \mathbf{r}_b^\perp$$

Extract the relative tangential velocity $\mathbf{v}_t$:
$$\mathbf{v}_{\text{rel}} = \mathbf{v}_{c,a} - \mathbf{v}_{c,b}, \qquad \mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \mathbf{n})\,\mathbf{n}$$

If $v_t = \|\mathbf{v}_t\| \le 10^{-7}\,\text{m/s}$ (for example, because `solve_static_friction` already locked the contact point motionless!), we return early. Otherwise, let $\mathbf{t}_v = \mathbf{v}_t / v_t$ and evaluate the generalized inverse mass sum $w_{\Sigma} = w_{a,t} + w_{b,t}$ along $\mathbf{t}_v$.

Next, convert our position-level normal multiplier $\lambda_n$ into a velocity-level normal impulse $j_n$:
- Positional multiplier: $\lambda_n = F_n \Delta t_{\text{sub}}^2$;
- Velocity impulse ($\text{N}\cdot\text{s}$): $j_n = F_n \Delta t_{\text{sub}}$;
- Dividing by one factor of $\Delta t_{\text{sub}}$ gives $j_n = \frac{\lambda_n}{\Delta t_{\text{sub}}}$.

Coulomb's kinetic law caps the tangential velocity impulse at:
$$j_{t,\max} = \mu_d \, j_n = \mu_d \frac{\lambda_n}{\Delta t_{\text{sub}}}$$

Meanwhile, the exact impulse required to bring tangential sliding to a complete halt is:
$$j_{t,\text{stop}} = \frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}$$

Friction dissipates kinetic energy—it can **never overshoot zero and fling a rightward-sliding box backward to the left**! Clamping $j_t$ to the minimum of the two guarantees passivity:
$$j_t = \min\!\left(\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}, \; \mu_d \frac{\lambda_n}{\Delta t_{\text{sub}}}\right)$$

Finally, apply $-j_t \mathbf{t}_v$ and $+j_t \mathbf{t}_v$ to linear and angular velocities:
$$\mathbf{v}_a \leftarrow \mathbf{v}_a - m_a^{-1} (j_t \mathbf{t}_v), \qquad \mathbf{v}_b \leftarrow \mathbf{v}_b + m_b^{-1} (j_t \mathbf{t}_v)$$
$$\omega_a \leftarrow \omega_a - I_a^{-1} (\mathbf{r}_a \times j_t \mathbf{t}_v), \qquad \omega_b \leftarrow \omega_b + I_b^{-1} (\mathbf{r}_b \times j_t \mathbf{t}_v)$$

Look at the angular updates in the last line: when an unspun ball skids across a rough floor, $\mathbf{r}_a \times \mathbf{t}_v \neq 0$, so kinetic friction simultaneously slows the ball's forward skid *and* spins up $\omega_a$ until rim speed matches forward speed ($\mathbf{v}_t = \mathbf{0}$)—transitioning into pure rolling!

Here is how normal contact solving, position-level static friction, and velocity-level dynamic friction fit together inside each XPBD substep:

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

### How Velocity-Impulse Engines (`Box2D`, `Rapier`, `Jolt`) Fight Slope Creep

A sharp question naturally comes up here: *"If pure velocity damping creeps downhill, how do velocity-impulse engines like `Box2D`, `Rapier`, and `Jolt Physics` keep stacked crates motionless on a $20^\circ$ ramp without solving static friction in position space?"*

They rely on **Persistent Contact Anchors & Warm-Started Accumulated Tangential Impulses**:
- Solving tangential velocity from zero on every frame would indeed allow tiny residual drift;
- Instead, `Box2D` and `Rapier` tag each contact point with a geometric **Contact Feature ID** (for instance, *"Bottom-left vertex #2 of Crate A resting against Top edge #1 of Ramp B"*), remember the local anchor coordinates where static contact began, and **warm-start** Frame $k$ by re-applying Frame $k-1$'s cached tangential impulse $\lambda_t$ right at the start of the frame—clamping the **total accumulated impulse** $|\lambda_t + \Delta j_t| \le \mu j_n$ rather than each single-frame increment!
- Physically, warm-started tangent accumulation acts like a stiff microscopic horizontal spring pinned to the initial touch point, pushing back against gravity before the crate even begins to accelerate; only when total accumulated shear exceeds $\mu j_n$ does the anchor break loose and slide.

Comparing both architectures side by side clarifies the trade-off: `Box2D` and `Rapier` maintain cross-frame Contact Feature ID caches so resting stacks hold steady even at 1 step per frame, whereas XPBD achieves exact zero-creep static locking inside every substep directly from `(Pos, PrevPos)`—zero cross-frame feature-matching caches required.

---

## Worked Numerical Example: A $2\,\text{kg}$ Block & Ball on a $30^\circ$ Ramp

Let's plug concrete numbers into one single substep and watch Coulomb's critical angle $\tan \theta$ and rolling torque emerge directly from the arithmetic.

![30° inclined ramp comparison: flat block static cone vs. rolling ball torque](images/svg/ch07-inclined-ramp-block-vs-ball.svg)

### Scene Setup

- Static ramp inclined at $\theta = 30^\circ$ rising to the right ($\sin 30^\circ = 0.5$, $\cos 30^\circ \approx 0.866025$, $\tan 30^\circ \approx 0.577350$):
  - Outward ramp normal: $\mathbf{n} = (-\sin 30^\circ, \cos 30^\circ) = (-0.5, 0.866025)$;
  - Downhill unit tangent: $\mathbf{t}_{\text{down}} = (-\cos 30^\circ, -\sin 30^\circ) = (-0.866025, -0.5)$.
- Gravity $\mathbf{g} = (0, -9.81)\,\text{m/s}^2$.
- Fixed step $\Delta t = 1/60\,\text{s}$ with $N = 12$ substeps, giving substep duration:
  $$h = \Delta t_{\text{sub}} = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}, \qquad h^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$$
- Immovable ramp (`StaticBody`: $m_{\text{ramp}}^{-1} = 0, I_{\text{ramp}}^{-1} = 0$).

### Case A: $2\,\text{kg}$ Flat Block — Static Lock vs. Kinetic Slide

Place a $m = 2\,\text{kg}$ block ($w = m^{-1} = 0.5\,\text{kg}^{-1}$) at rest ($\mathbf{v} = \mathbf{0}, \omega = 0$) flush against the $30^\circ$ slope (isolating pure translational contact without tipping torque):

1. **Gravity prediction (`integrate`)**:
   Starting from rest over one substep $h$, gravity displaces the block straight downward by:
   $$\Delta \mathbf{p}_{\text{grav}} = \mathbf{g} h^2 = (0,\; -9.81 \times 1.92901 \times 10^{-6}) = (0,\; -1.89236 \times 10^{-5})\,\text{m}$$

2. **Normal penetration solve (`solve_positions`)**:
   Projecting $\Delta \mathbf{p}_{\text{grav}}$ onto $\mathbf{n}$ yields a penetration depth into the ramp of:
   $$d = -\Delta \mathbf{p}_{\text{grav}} \cdot \mathbf{n} = 9.81 \cos 30^\circ \, h^2 = 9.81 \times 0.866025 \times 1.92901 \times 10^{-6} \approx 1.63883 \times 10^{-5}\,\text{m}$$
   Because the ramp is static ($w_{\text{ramp}} = 0$), the normal Lagrange multiplier is:
   $$\lambda_n = \frac{d}{w} = \frac{1.63883 \times 10^{-5}}{0.5} \approx 3.27767 \times 10^{-5}\,\text{kg}\cdot\text{m}$$
   Pushing the block outward by $d \mathbf{n}$ clears the overlap.

3. **Tangential slip & full-stick demand**:
   Projecting $\Delta \mathbf{p}_{\text{grav}}$ onto the downhill tangent $\mathbf{t}_{\text{down}}$ gives the tangential slip:
   $$\|\Delta \mathbf{p}_t\| = \Delta \mathbf{p}_{\text{grav}} \cdot \mathbf{t}_{\text{down}} = 9.81 \sin 30^\circ \, h^2 = 9.81 \times 0.5 \times 1.92901 \times 10^{-6} \approx 9.46181 \times 10^{-6}\,\text{m}$$
   Pulling that slip completely back to zero requires:
   $$\Delta \lambda_t = \frac{\|\Delta \mathbf{p}_t\|}{w} = \frac{9.46181 \times 10^{-6}}{0.5} \approx 1.89236 \times 10^{-5}\,\text{kg}\cdot\text{m}$$
   Take the ratio of tangential demand to normal multiplier:
   $$\frac{\Delta \lambda_t}{\lambda_n} = \frac{1.89236 \times 10^{-5}}{3.27767 \times 10^{-5}} = 0.577350 = \tan 30^\circ$$
   The classical inclined-plane critical ratio $\tan \theta$ drops right out of the discrete XPBD multipliers!

4. **Comparing two surface friction values**:
   - **High-grip rubber ramp ($\mu_s = 0.7 > \tan 30^\circ \approx 0.5774$)**:
     The static cone budget is $\mu_s \lambda_n = 0.7 \times 3.27767 \times 10^{-5} \approx 2.29437 \times 10^{-5}\,\text{kg}\cdot\text{m}$.
     Since $\Delta \lambda_t = 1.89236 \times 10^{-5} \le 2.29437 \times 10^{-5}$, `solve_static_friction` shifts the block uphill by $w \Delta \lambda_t = 9.46181 \times 10^{-6}\,\text{m}$, restoring its exact initial coordinates! `update_velocities` then computes $\mathbf{v} = \mathbf{0} / h = \mathbf{0}$. Leave the app running overnight and total downhill drift stays `0.000000 m`.
   - **Brushed-metal ramp ($\mu_s = 0.3, \mu_d = 0.3 < \tan 30^\circ$)**:
     Here $\mu_s \lambda_n = 0.3 \times 3.27767 \times 10^{-5} \approx 9.83300 \times 10^{-6}\,\text{kg}\cdot\text{m} < \Delta \lambda_t$.
     Static friction breaks and returns `0.0`. Next, `update_velocities` derives the unbraked downhill speed:
     $$v_t = \frac{\|\Delta \mathbf{p}_t\|}{h} = \frac{9.46181 \times 10^{-6}}{1/720} = 6.81250 \times 10^{-3}\,\text{m/s}$$
     Inside `solve_velocities`, `solve_dynamic_friction` computes:
     - Normal velocity impulse: $j_n = \frac{\lambda_n}{h} = 3.27767 \times 10^{-5} \times 720 \approx 2.35992 \times 10^{-2}\,\text{N}\cdot\text{s}$;
     - Kinetic friction limit: $j_{t,\max} = \mu_d j_n = 0.3 \times 2.35992 \times 10^{-2} \approx 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$;
     - Full-stop impulse: $j_{t,\text{stop}} = \frac{v_t}{w} = \frac{6.81250 \times 10^{-3}}{0.5} = 1.36250 \times 10^{-2}\,\text{N}\cdot\text{s}$;
     - Clamped impulse $j_t = 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$, reducing downhill speed to:
       $$v_{t,\text{after}} = 6.81250 \times 10^{-3} - 0.5 \times 7.07976 \times 10^{-3} = 3.27262 \times 10^{-3}\,\text{m/s}$$
     Dividing by $h = 1/720\,\text{s}$ reveals the effective downhill acceleration:
     $$a_{\text{eff}} = \frac{v_{t,\text{after}}}{h} = 3.27262 \times 10^{-3} \times 720 = 2.3563\,\text{m/s}^2$$
     Compare against Newton's exact analytical formula: $g(\sin 30^\circ - \mu_d \cos 30^\circ) = 9.81 \times (0.5 - 0.3 \times 0.866025) = 2.3563\,\text{m/s}^2$—matching to all four decimal places!

### Case B: Why Does a $2\,\text{kg}$ Ball Roll Purely on That Same $\mu_s = 0.3$ Ramp?

Now swap the $2\,\text{kg}$ block for a solid ball of mass $m = 2\,\text{kg}$ and radius $r = 0.5\,\text{m}$ on the very same $\mu_s = 0.3$ metal ramp:
- Disk moment of inertia: $I = \frac{1}{2} m r^2 = 0.5 \times 2 \times 0.5^2 = 0.25\,\text{kg}\cdot\text{m}^2$ ($I^{-1} = 4.0\,\text{kg}^{-1}\cdot\text{m}^{-2}$).
- Contact lever arm from ball center to ramp surface: $\mathbf{r}_1 = -r \mathbf{n}$, so $|\mathbf{r}_1 \times \mathbf{t}_{\text{down}}| = r = 0.5\,\text{m}$.
- Generalized inverse mass along the tangent $\mathbf{t}_{\text{down}}$ jumps to:
  $$w_t = m^{-1} + I^{-1} r^2 = 0.5 + 4.0 \times 0.25 = 1.5\,\text{kg}^{-1}$$
  Because pulling the ball's rim spins the ball in addition to shifting its center, $w_t = 1.5\,\text{kg}^{-1}$ is **three times larger** than $m^{-1} = 0.5\,\text{kg}^{-1}$!
- Consequently, pinning the contact point for pure rolling requires only one-third as much tangential impulse:
  $$\Delta \lambda_{t,\text{roll}} = \frac{\|\Delta \mathbf{p}_t\|}{w_t} = \frac{9.46181 \times 10^{-6}}{1.5} \approx 6.30787 \times 10^{-6}\,\text{kg}\cdot\text{m}$$
- Its ratio against $\lambda_n$ is $\frac{1}{3} \tan 30^\circ \approx 0.19245 < \mu_s = 0.3$!
- Even though a flat block slides on $\mu_s = 0.3$, the ball's contact point stays well inside the static cone! `solve_static_friction` holds back one-third of the center's downhill fall (producing textbook rolling acceleration $\frac{2}{3} g \sin 30^\circ = 3.2700\,\text{m/s}^2$) while applying an angular twist $\Delta \theta = I^{-1} r \Delta \lambda_{t,\text{roll}} \approx 1.26157 \times 10^{-5}\,\text{rad}$ ($\alpha = 6.5400\,\text{rad/s}^2$, satisfying $\alpha r = 3.2700\,\text{m/s}^2$) so the ball rolls cleanly down the slope!

---

## Why Does an Ideal Rigid Sphere Roll Forever on Flat Ground? Rolling Friction & Angular Damping

Before jumping into the Rust code, try a classic brain-teaser that trips up almost everyone building their first physics engine:

> Roll an unspun bowling ball horizontally at $5\,\text{m/s}$ onto an infinitely long, **perfectly horizontal** rubber floor with high friction ($\mu_s = 1.0, \mu_d = 0.8$). Will the ball eventually stop?

In **every ideal rigid-body dry-Coulomb solver**—including `Box2D`, `Rapier`, `PhysX`, and `bevy_newton` out of the box—the answer is **no: it rolls forever!**

Trace the math to see why: during the first fraction of a second, the unspun ball skids across the rubber ($v_t \neq 0$), so dynamic friction decelerates forward speed $v$ while spinning up $\omega$. The instant forward speed drops to match rim speed ($v = \omega r$, at $\frac{5}{7}$ of initial launch velocity), **the bottom contact point's relative slip velocity hits exact zero ($v_t = 0$)**! On a horizontal floor, gravity has zero tangential component to disturb that rolling state, so Coulomb friction drops immediately to $F_t = 0$—and the rigid sphere coasts at constant speed to infinity!

Why do real bowling balls, billiard balls, and car tires roll to a stop? Because real materials **deform slightly** under weight: a heavy ball flattens a tiny contact patch into the floor. As the ball rolls forward, the leading half of the patch actively compresses (pushing upward harder) while the trailing half rebounds (pushing upward weaker). That shifts the ground's net normal force $F_n$ slightly ahead of the ball's center by an offset $e_{\text{roll}}$, creating an opposing **Rolling Resistance Torque** $\tau_{\text{roll}} = -e_{\text{roll}} F_n$.

Game and robotics engines model rolling resistance at two levels of fidelity:
1. **Global Angular Damping (`AngularDamping` in `Box2D`, `Rapier`, `Avian`)**:
   Decay angular velocity slightly on every step: $\omega \leftarrow \frac{\omega}{1 + c_{\text{damp}} h}$. Because static friction locks a rolling ball's forward speed to its spin ($v = \omega r$), damping $\omega$ automatically brakes linear rolling speed $v$ along with it! One line of code and zero contact cost, with the minor trade-off that objects spinning in mid-air also gradually lose spin.
2. **Contact Rolling Friction Torque (`MuJoCo` multi-dimensional cones & `Bullet` `m_rollingFriction`)**:
   Robotics simulator **MuJoCo** (which models full 5D/6D frictional cones including torsional and rolling resistance) and **Bullet** (`m_rollingFriction`) apply an opposing angular impulse clamped by $\mu_{\text{roll}} \lambda_n / h$ inside `solve_velocities` **only while the body is actively pressed against a surface ($\lambda_n > 0$)**—letting mid-air frisbees spin freely while billiard balls brake naturally on felt or sand.

---

## Implementing Friction in `bevy_newton` (`src/friction.rs`)

With every term derived, `src/friction.rs` reads directly off the equations. First, three compact helper functions handle 2D cross products, contact-point velocities, and generalized inverse mass:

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
```

Next comes `solve_static_friction`. Notice how `rot.inv().rotate_vec(r_a)` and `prev_rot.rotate_vec(local_ra)` reconstruct the pre-substep world coordinates of each contact anchor, and how breaking `max_static_impulse` cleanly returns `0.0`:

```rust
/// State slice of one body passed into static/dynamic friction helpers.
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyPos {
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

#[inline]
pub fn solve_static_friction(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    max_static_impulse: f32,
) -> f32 {
    if max_static_impulse <= 0.0 {
        return 0.0;
    }

    // Reconstruct where the current material contact points were at the start of the substep.
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);

    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let curr_contact_a = body_a.pos + r_a;

    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);
    let curr_contact_b = body_b.pos + r_b;

    let delta_p = (curr_contact_a - prev_contact_a) - (curr_contact_b - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return 0.0;
    }

    let tangent = delta_p_tangent / slip_len;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return 0.0;
    }

    let delta_lambda_t = slip_len / w_sum;

    // Coulomb static friction cone check: only lock position when within static threshold!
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

Finally, `solve_dynamic_friction` runs during `solve_velocities` for every `SolvedContact` recorded during the position pass (carrying `normal_lambda`):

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

```admonish tip title="Always Renormalize Rot After Incremental Angular Impulses"
Notice `.normalize()` inside both angular-update branches of `solve_static_friction`! Even though `Rot::from_angle(dtheta)` starts on the unit circle, multiplying `Rot` hundreds of times per second across 12 substeps and multiple contact points accumulates floating-point drift ($\cos^2\theta + \sin^2\theta \neq 1$). Left unchecked, a non-unit `Rot` silently scales lever arms inside `rotate_vec`. Renormalizing with a fast reciprocal square root keeps `Rot` locked onto the unit circle indefinitely.
```

---

## Running the Inclined Ramps Demo: `part7_friction`

Launch the Chapter 7 comparison scene:

```bash
cargo run --example part7_friction
```

In `examples/part7_friction.rs`, three parallel $25^\circ$ inclined ramps ($\tan 25^\circ \approx 0.466$) run side by side:
1. **Top icy ramp ($\mu = 0.0$)**: Both the crate and the ball zip downhill at $g \sin 25^\circ$; the ball skids without picking up any angular velocity.
2. **Middle brushed-metal ramp ($\mu = 0.25$)**: The flat crate breaks static lock and slides down at reduced acceleration $g(\sin 25^\circ - \mu \cos 25^\circ)$, while friction torque at the ball's bottom rim spins it into smooth downhill rolling.
3. **Bottom rubberized ramp ($\mu = 0.80 > \tan 25^\circ$)**: With the slope well inside the static cone, Coulomb static friction locks an entire **two-box angled stack** motionless on the incline with zero creep!

To inspect rotation spokes, contact normals, and single-step updates live, add `NewtonDebugPlugin` from Chapter 6 to `.add_plugins(...)` in `examples/part7_friction.rs`:

```rust
.add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
```

With the debugger attached, press `Space` to pause, tap `S` to step frame by frame, or click-and-drag with your left/right mouse buttons to fling extra balls and crates onto the slopes.

---

## Hands-On Experiments

1. **Pinpoint the Critical Angle of Repose**:
   In `examples/part7_friction.rs`, attach `NewtonDebugPlugin` and set `mu` on one lane to `0.57735` ($\approx \tan 30^\circ$). Test `slope_deg = -29.8` versus `slope_deg = -30.2` while single-stepping with `Space` + `S`: verify that the angled stack locks motionless at $29.8^\circ$ and breaks into a clean slide at $30.2^\circ$.
2. **Galileo's Ramp Race — Sliding Block vs. Rolling Sphere**:
   Place two $25^\circ$ ramps side by side: make the first frictionless ($\mu = 0$) carrying a crate, and give the second $\mu = 0.5$ carrying a solid ball. Release both simultaneously. Which reaches the bottom first, and how does $a_{\text{ball}} = \frac{2}{3} g \sin 25^\circ$ versus $a_{\text{block}} = g \sin 25^\circ$ explain the winner?
3. **Lateral Nudge Tower Test**:
   Stack 8 boxes vertically on a flat floor (with `NewtonDebugPlugin` attached) and flick a small ball sideways against box #4 using left-click drag. Compare `Friction::ZERO` against `Friction::new(0.7, 0.5)`: notice how Coulomb shear coupling lets upper boxes ride horizontally with the boxes beneath them and settle back to rest instead of slipping out like oiled Jenga tiles.
