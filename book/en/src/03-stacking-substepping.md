# Stacking Stability & Substepping

<!-- toc -->

Chapters 01 and 02 gave us lively two-ball collisions and a marble pour bouncing down static shelves. With single impacts behaving well, try the oldest stress test in game physics: stack 10 balls or 10 wooden crates vertically on a rigid floor and run the simulation at a standard 60 Hz fixed timestep ($\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$).

What appears on screen looks nothing like solid wood or steel. The bottom bodies sink visibly into the floor, middle layers squish into one another like half-baked marshmallows, and the entire column shivers up and down like an accordion. Stack 15 layers and the tower usually detonates sideways within a second.

![Tower stacking contrast: single large-step compression collapse vs rock-solid substepped tower](images/ch03-tower-stacking.png)

Vertical stacking is where toy physics engines go to die. When a single ball hits the floor, one constraint owns the body's position uncontested. When ten bodies rest in a vertical chain, ten contact constraints tug on shared bodies simultaneously, exposing two fundamental weaknesses of a single-step 60 Hz solver.

In this chapter we start from zero prior engine background and explain why a stack of ten crates forms a **coupled complementarity puzzle**, then dissect the two failure modes that sink a single-step 60 Hz solver. Next we tour how mainstream physics engines (`MuJoCo`, `Box2D v2/v3`, `Rapier`, `Jolt`, `PhysX 5`, and `Avian`) tackle stacking in production, implement XPBD's **substepping** architecture with a velocity-padded broadphase, and wire it cleanly in Bevy `0.20` around `PhysicsSubstepSchedule`.

---

## Why Stacking Is a Coupled Global Puzzle (Complementarity Without Jargon)

Even if you have never written a physics engine before, everyday intuition already tells you why a stack is fundamentally different from two billiard balls colliding in open space.

Picture ten heavy encyclopedias stacked on a soft tablecloth. Suppose Book 1 at the bottom has pressed $2\,\text{mm}$ into the cloth. If you slide a thin wooden shim underneath Book 1 to lift it up by $2\,\text{mm}$, you cannot move Book 1 in isolation—lifting Book 1 drives it straight into Book 2, lifting Book 2 drives it into Book 3, and so on all the way to Book 10. Every contact shares a body with the contacts above and below it, turning ten local touch points into **one coupled global puzzle**.

Better yet, rigid-body contacts aren't even ordinary linear equations ($A\mathbf{x} = \mathbf{b}$)—they act like **one-way mechanical switches**:
1. **No overlap (geometric inequality)**: the gap $C$ between two neighbors must remain non-negative ($C \ge 0$);
2. **Push only, never pull (force inequality)**: dry wood and stone aren't coated in superglue—normal support impulses $\lambda$ can push bodies apart ($\lambda \ge 0$) but must never suck separating bodies back together;
3. **Either-or switching (complementarity)**: either two books touch ($C = 0$) and exert a non-negative push ($\lambda \ge 0$), *or* a gap opens between them ($C > 0$) and the contact push drops strictly to zero ($\lambda = 0$). Their product always vanishes: $C \cdot \lambda = 0$.

Whenever you encounter the intimidating academic phrase **Mixed Linear Complementarity Problem (MLCP)** in physics-engine papers or GDC talks, strip away the jargon and those three plain rules are all it means: *find a web of pushes across touching bodies that prevents every overlap without ever acting like glue.*

With two bodies, anyone can solve that switch on paper. With hundreds of crates piled in a heap, no simple closed-form formula exists—so real-time game physics engines turn to **iterative relaxation**: resolve one pair of touching bodies at a time, sweep over all pairs repeatedly, and let local nudges converge toward global balance.

The trouble starts the moment we try to get away with just one sweep at 60 Hz.

---

## Why a Single 60 Hz Step Collapses Tall Stacks

Slow a collapsing stack down to individual arithmetic operations and two culprits emerge: **finite wave propagation in sequential Gauss-Seidel relaxation**, and **quadratic gravity drop ($g\Delta t^2$) amplified into spurious velocity**.

### 1. Sequential Gauss-Seidel Fighting: Support Travels Upward Slowly

Look closely at how `solve_positions` resolves contacts. It loops through candidate pairs one pair at a time, borrows both bodies mutably via `bodies.get_many_mut([entity_a, entity_b])`, and **writes the corrected positions back immediately**. Numerical analysts call this in-place, one-constraint-at-a-time loop **Gauss-Seidel relaxation**.

For an isolated two-body impact, in-place updates are ideal. Across a coupled chain (`Floor — Ball 1 — Ball 2 — Ball 3`), sequential pair updates end up fighting one another:

1. **After `integrate` (gravity prediction)**: Suppose three identical balls begin at rest in exact zero-overlap contact on a flat floor. Gravity $g = -9.81\,\text{m/s}^2$ accelerates every dynamic body identically, shifting Ball 1, Ball 2, and Ball 3 downward by the exact same $\Delta y_{\text{grav}} = g\Delta t^2$.
   Notice a subtle consequence: **immediately after gravity integration, the distance between Ball 1 and Ball 2—and between Ball 2 and Ball 3—has not shrunk at all! Only Ball 1 penetrates the floor.**
2. **If upper pairs happen to run before the floor pair**: Checking `(Ball 2, Ball 3)` sees zero overlap and does nothing; checking `(Ball 1, Ball 2)` sees zero overlap and does nothing; finally `(Floor, Ball 1)` shoves Ball 1 back up out of the floor—driving Ball 1 straight into Ball 2 after the pass has already finished!
3. **Even in the best possible bottom-up order**:
   - `(Floor, Ball 1)` runs first: the static floor has inverse mass $w_{\text{floor}} = 0$, so Ball 1 absorbs $100\%$ of the upward push back to the floor surface. That upward shift immediately creates overlap between Ball 1 and Ball 2.
   - `(Ball 1, Ball 2)` runs second: both balls have equal mass ($w_1 = w_2$), so they split the correction $50\% / 50\%$. Ball 2 moves halfway up, while **Ball 1 is shoved halfway back down into the solid floor**!
   - `(Ball 2, Ball 3)` runs third: Ball 3 pushes Ball 2 halfway back down again, recreating overlap between Ball 1 and Ball 2.

![Gauss-Seidel sequential in-place pair order and upward support wave attenuation](images/svg/gauss-seidel-wave-order.svg)

In a single Gauss-Seidel sweep, the floor's "immovable support" signal attenuates by half at every equal-mass interface while pushing lower bodies back into penetration. The taller the column, the deeper the bottom layer sinks under the unresolved weight above it.

### 2. Quadratic Gravity Sag & Spurious Implicit Velocity

Unresolved positional overlap is only half the trouble. Right after `solve_positions`, XPBD derives velocity implicitly from the net displacement over the step:

$$
\mathbf{v} = \frac{\mathbf{p}_{\text{solved}} - \mathbf{p}_{\text{prev}}}{\Delta t}
$$

At $\Delta t = \frac{1}{60}\,\text{s}$, a single freefall prediction drops every body by $|g|\Delta t^2 = 2.725\,\text{mm}$ and injects $|g|\Delta t = 0.1635\,\text{m/s}$ of downward speed. If a single Gauss-Seidel pass leaves even $1.36\,\text{mm}$ of downward sag on Ball 1, dividing by $\Delta t = \frac{1}{60}\,\text{s}$ hands a supposedly resting bottom ball a downward velocity of $-0.082\,\text{m/s}$—and leaves upper balls falling at $-0.123\,\text{m/s}$!

On frame 2, that leftover downward velocity compounds with fresh gravity, digging an even deeper overlap; when the floor eventually pushes back harder, `(p - p_prev) / dt` overshoots upward, feeding the familiar squishy oscillation or sudden stack explosion.

---

## How Real Physics Engines Solve Stacking: Global Matrices, Jacobi vs. Gauss-Seidel, Warm Starting & TGS

Before writing our substep loop, zoom out and ask: how have commercial game engines and robotics simulators solved this exact stacking problem over the past thirty years? Open up the hood of industry engines and four distinct solver families appear:

![Four stacking solver strategies across engines: Jacobi parallel snapshot, Gauss-Seidel sequential wave, Warm Starting cached impulses, and TGS/XPBD substepping](images/svg/ch03-jacobi-vs-gs-vs-warmstart.svg)

### 1. Global Matrix Solvers (`MuJoCo` & Robotics Simulators)

The most uncompromising option is to refuse pairwise shortcuts altogether: assemble the entire coupled contact matrix across all touching bodies and solve the whole system simultaneously via Newton, Cholesky, or Dantzig pivoting methods. Robotics and biomechanics engines such as **`MuJoCo`** take this global route (paired with joint-space coordinates). A simulated robot hand gripping a heavy steel wrench stays rock-solid with virtually zero spongy sag. The trade-off is scaling cost: factorizing coupled matrices grows super-linearly (up to $O(n^3)$ in dense islands). A 40-joint humanoid robot runs faster than real time, whereas an action game blasting 3,000 stacked crates apart inside a $2\,\text{ms}$ frame budget cannot afford global factorization—pushing every mainstream game engine toward iterative solvers.

### 2. Jacobi Parallel Iteration vs. Gauss-Seidel Sequential Iteration

Within pairwise iterative solvers, engines split over *when* updated positions become visible. Imagine ten people standing in a single-file queue trying to space themselves one meter apart:
- **Jacobi iteration**: At the whistle, all ten people look at a **frozen photograph taken one second ago**, compute their step independently, and move at the exact same instant. Because everyone reads a read-only snapshot, thousands of contacts have zero read/write data hazards—making Jacobi a natural fit for massively parallel GPU compute shaders (such as **`PhysX` GPU** particle and cloth solvers). Its weakness is slower, softer convergence: Body 2 gets pushed up by Body 1 and down by Body 3 simultaneously without either contact knowing about the other, often requiring under-relaxation (dividing corrections by each body's contact count, known as *mass splitting*) to avoid oscillation and taking roughly twice as many passes as Gauss-Seidel.
- **Gauss-Seidel iteration**: People step **one after another from front to back**, so Person 2 immediately reacts to Person 1's *newly updated* spot. On a CPU thread, Gauss-Seidel converges roughly $2\times$ faster than Jacobi, making it the workhorse inside **`Box2D`, `Rapier`, `Jolt`, `Bullet`, and `bevy_newton`**.
- **Combining both on modern CPUs — Graph Coloring**: Notice that Gauss-Seidel only forbids updating two contacts simultaneously when they *share* a body. What about contacts that don't touch the same body? **`Jolt Physics`, `Rapier`, `Box2D v3`, and `Avian`** partition the contact graph into conflict-free colors—just like red and black squares on a chessboard (e.g., Floor–Box 1, Box 2–Box 3, Box 4–Box 5 in Color A; Box 1–Box 2, Box 3–Box 4 in Color B). All contacts of Color A run simultaneously across CPU threads and SIMD lanes like Jacobi, while Color B immediately reads Color A's fresh updates like Gauss-Seidel!

### 3. Erin Catto's Classic Breakthrough: Warm Starting (`Box2D v2`, `Rapier`, `Jolt`, `Bullet`)

If you ever played *Angry Birds*, a natural question pops up: **`Box2D v2`** (Erin Catto's landmark 2D impulse engine, whose Sequential Impulse architecture also inspired **`Bullet`, `Rapier`, and `Jolt`**) didn't run 12 substeps—it ran one $\frac{1}{60}\,\text{s}$ step with ~8 velocity iterations. How did *Angry Birds* keep 15-story wooden towers standing still?

The trick is **Warm Starting**. Erin Catto exploited temporal coherence: **in a standing tower, the normal support forces required on Frame 101 are $99\%$ identical to the forces already computed on Frame 100.**

Throwing yesterday's converged forces away and restarting from zero every frame wastes almost all your iterations re-climbing the same hill. Instead, `Box2D`, `Rapier`, and `Jolt` attach a geometric **Contact Feature ID** to each contact point (e.g., *"Crate A Top Edge #2 against Crate B Bottom-Left Vertex #0"*) and cache the converged impulse $\lambda$ from Frame $k-1$. At the very start of Frame $k$—before Iteration 1 even begins—the solver looks up matching Feature IDs and **re-applies yesterday's cached impulses upfront**! The tower begins Frame $k$ already $95\%$ balanced, leaving the 6–8 velocity iterations to polish off only tiny frame-to-frame changes.

### 4. Modern Convergence on Small Substeps: TGS & XPBD (`Box2D v3`, `PhysX 5`, `Avian`)

Warm-started big steps powered games for fifteen years, yet they struggle during violent impacts, sudden explosions, or fast-swinging chains: when contacts break and reform rapidly across a long $16.67\,\text{ms}$ step, a large cached impulse from the previous frame can push along an outdated normal and inject jitter.

Over the past few years, the industry converged dramatically on smaller steps. NVIDIA rebuilt **`PhysX 5`** around **TGS (Temporal Gauss-Seidel)**—subdividing the frame into smaller time slices—and in 2024 Erin Catto himself redesigned **`Box2D v3`** around **substepping** (defaulting to 4 substeps with soft constraints and light warm starting) rather than single big-step iteration loops! Meanwhile, position-based **XPBD engines (`Avian`, Houdini Vellum, and `bevy_newton`)** put substepping front and center from day one. Whether an engine solves impulses in velocity space or projections in position space, cutting $\Delta t$ into small substeps has become the modern gold standard.

```admonish warning title="The Universal Game-Physics Boss Fight: Mass-Ratio Collapse (1,000 kg Tank on a 1 kg Crate)"
Place a $1\,\text{kg}$ wooden crate *on top of* a $1000\,\text{kg}$ battle tank and every engine handles it effortlessly. Flip them around—**drop a $1000\,\text{kg}$ tank onto a $1\,\text{kg}$ cardboard crate resting on the floor**—and virtually every pairwise iterative game engine will squash the crate flat or detonate the stack!

Two lines of inverse-mass arithmetic reveal why. The crate has $w_{\text{crate}} = 1.0\,\text{kg}^{-1}$, while the tank has $w_{\text{tank}} = \frac{1}{1000} = 0.001\,\text{kg}^{-1}$. When `(Crate, Tank)` resolves an overlap, the crate absorbs $\frac{1.0}{1.001} \approx \mathbf{99.9\%}$ of the push (getting shoved straight into the floor), while the tank budges upward by only **$\frac{0.001}{1.001} \approx 0.1\%$**! Next, the immovable floor shoves the crate back into the tank, lifting the tank another $0.1\%$... Transmitting floor support upward *through* a featherweight body into a massive load requires **roughly 1,000 Gauss-Seidel passes**!

**Production rules of thumb**: Game physics programmers tame extreme mass ratios in three ways: (1) clamp gameplay dynamic mass ratios within roughly **$10:1$** (triggering crate destruction scripts when a tank rolls over a box rather than asking a $1\,\text{kg}$ body to support 50 tons); (2) raise `SubstepCount` (`20 – 32`) for heavy wrecking-ball chains; or (3) use global / Featherstone reduced-coordinate solvers (`MuJoCo`, `PhysX Articulations`, Chapter 08) when true $1000:1$ mechanical leverage is mandatory.
```

---

## Substepping vs. Solver Iterations: Lessons from *Small Steps*

If one Gauss-Seidel pass cannot propagate floor support to the top of a 10-layer tower, the classic Position-Based Dynamics fix (Müller et al. 2007) was to wrap `solve_positions` in an inner iteration loop—running 10 or 20 constraint sweeps inside the same $\Delta t = \frac{1}{60}\,\text{s}$ step.

In 2019, Miles Macklin, Kier Storey, Michelle Lu, Pierre Terdiman, and Nuttapong Chentanez turned that conventional wisdom upside down in *Small Steps in Physics Simulation*. Their central finding: **for the exact same computational budget (say, 12 constraint sweeps per 60 Hz frame), splitting the frame into $N = 12$ substeps of $h = \Delta t / 12$ with just 1 solver pass per substep dramatically outperforms 1 full step with 12 solver iterations.**

Two physical mechanisms explain why smaller steps win so decisively at equal cost:

1. **Per-step gravitational sag shrinks quadratically as $1 / N^2$**:
   Dividing the timestep by $N$ ($h = \Delta t / N$) cuts the per-substep velocity increment to $|g|h \propto 1/N$, and slashes the **per-substep gravitational drop** to:
   $$
   |\Delta y_{\text{grav}}| = |g| h^2 = |g| \left(\frac{\Delta t}{N}\right)^2 = \frac{1}{N^2} |g|\Delta t^2
   $$
   At `bevy_newton`'s default $N = 12$ ($h = \frac{1}{720}\,\text{s} \approx 1.389\,\text{ms}$), gravity nudges bodies downward by only $\frac{2.725\,\text{mm}}{144} \approx \mathbf{0.0189\,\text{mm}}$ per substep—**144 times smaller** than a full 60 Hz step! Every constraint projection operates on microscopic perturbations where linearized contact geometry is nearly exact.
2. **Velocities and damping refresh every $1.39\,\text{ms}$**:
   In a "1 big step $\times$ 12 position iterations" loop, bodies first plunge the full $2.725\,\text{mm}$, and `update_velocities` / `solve_velocities` only execute once at the end of the $16.67\,\text{ms}$ step. With substepping, **every substep runs the complete `integrate -> solve_positions -> update_velocities -> solve_velocities` cycle**. Spurious downward velocity is quenched by inelastic contact damping twelve times per frame before it can ever snowball.

![Single large step residual squish vs N substeps bottom-to-top support convergence](images/svg/substep-convergence.svg)

```admonish note title="Equal-Budget Benchmark: 1 Step × 12 Iterations vs. 12 Substeps × 1 Iteration"
Simulate a 10-ball vertical column ($m = 1\,\text{kg}, r = 0.5\,\text{m}, e = 0$) for one 60 Hz frame using **exactly 12 constraint sweeps** in both configurations:
- **Classic PBD (1 full step $\times$ 12 solver iterations)**: peak residual overlap is **$0.439\,\text{mm}$**, with end-of-frame drift speed **$0.134\,\text{m/s}$**.
- **Substepped XPBD (12 substeps $\times$ 1 solver pass)**: peak residual overlap drops to **$0.195\,\text{mm}$**, and drift speed drops to **$0.069\,\text{m/s}$** after frame 1—and over subsequent frames, steady-state stack compression scales down by $1 / N^2$ ($144\times$) with zero micro-bounce jitter.
```

---

## Amortizing $O(M^2)$ Pair Checks: Broadphase Once + Velocity Margin

Dividing `DELTA_TIME` by 12 immediately raises a performance question. Suppose a scene contains $M = 300$ dynamic balls—$\frac{300 \times 299}{2} = 44{,}850$ unordered pairs. If `solve_positions` tested all $44{,}850$ pairs inside every substep, a single 60 Hz frame would perform **$44{,}850 \times 12 = 538{,}200$** pair checks (over 32 million checks per second!). When Johan Helsing first divided `DELTA_TIME` by 10 in Part 3 of his series, his laptop dropped straight to 3 FPS.

Following the XPBD paper, we split collision detection into two frequencies:

- **Outer Broadphase (once per `FixedUpdate` tick, 60 Hz)**: Compute a world-space Axis-Aligned Bounding Box (`Aabb { min, max }`) for every collider, test cheap 4-float AABB overlaps (skipping static-vs-static pairs), and store candidate `(Entity, Entity)` pairs in `Res<CollisionPairs>`.
- **Inner Narrowphase & Solver ($N = 12$ times per tick, 720 Hz)**: `solve_positions` iterates *only* over the short list of neighboring pairs in `CollisionPairs`, keeping the inner 720 Hz loop lean and cache-friendly.

### Catching Mid-Frame Impacts: The Broadphase Velocity Margin

Running pair collection once per 60 Hz frame introduces a subtle trap. Imagine two fast balls separated by $2\,\text{mm}$ at the beginning of a `FixedUpdate` tick (before Substep 1). If their `Aabb`s wrapped their current geometry tightly, the boxes wouldn't overlap at $t = 0$, so `collect_collision_pairs` would omit the pair. By Substep 7, the two balls collide mid-flight—yet because they aren't in `CollisionPairs`, substeps 7 through 12 ignore them completely! On the *next* 60 Hz frame, the solver suddenly discovers a deep overlap and violently ejects them apart ("popping").

![Tight broadphase AABBs missing a mid-frame substep impact vs velocity-expanded AABBs capturing the full frame trajectory](images/svg/ch03-broadphase-safety-margin.svg)

To guarantee no pair can sneak into contact unnoticed during the $N$ substeps, `update_aabbs` inflates every dynamic body's bounding box by a **velocity-proportional safety margin**:

$$
\text{margin} = k \cdot \Delta t \cdot \|\mathbf{v}\|
$$

Here $\|\mathbf{v}\| \cdot \Delta t$ is the distance the body travels over one full 60 Hz tick at its current speed, and the multiplier $k = 2.0 > 1$ provides headroom for sudden acceleration from gravity or neighboring impacts during the frame.

Here is the exact broadphase implementation from `src/collision.rs`:

```rust
/// Velocity safety margin multiplier (`k = 2`) expanding broadphase AABBs so fast-moving pairs
/// cannot miss each other across substeps within one `FixedUpdate` frame.
const AABB_VEL_MARGIN_FACTOR: f32 = 2.0;

/// Broadphase candidate entity pairs collected once per `FixedUpdate` tick.
#[derive(Resource, Debug, Default, Clone)]
pub struct CollisionPairs(pub Vec<(Entity, Entity)>);

/// Recompute world-space [`Aabb`]s for all colliders once per fixed step, expanding dynamic
/// bodies by a velocity-proportional safety margin for substep stability.
#[allow(clippy::type_complexity)]
pub fn update_aabbs(
    time: Option<Res<Time<Fixed>>>,
    mut query: Query<(
        &mut Aabb,
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    let dt = time
        .map(|t| {
            let d = t.delta_secs();
            if d > 0.0 {
                d
            } else {
                t.timestep().as_secs_f32()
            }
        })
        .filter(|&d| d > 0.0)
        .unwrap_or(DELTA_TIME);

    for (mut aabb, pos, rot, vel, col, circle, rbox) in &mut query {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let rot = rot.copied().unwrap_or(Rot::ZERO);
        let speed = vel.map_or(0.0, |v| v.0.length());
        let margin = AABB_VEL_MARGIN_FACTOR * dt * speed;

        let half_extents = match shape {
            Collider::Circle { radius } => Vec2::splat(radius + margin),
            Collider::Box { size } => {
                let c = rot.cos().abs();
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

Resting bodies in a stack have $\|\mathbf{v}\| \approx 0$, so their AABBs stay razor-tight and add zero false-positive pairs, while fast projectiles automatically cast a wider net across all 12 substeps.

---

## Structuring `PhysicsSubstepSchedule` in Bevy `0.20`

Back in Bevy 0.6/0.7, schedules had no clean way to nest a repeated inner loop, forcing the original `bevy_xpbd` tutorial to bolt together custom `ShouldRun::YesAndCheckAgain` state machines and `first_substep` / `last_substep` guards.

Modern Bevy `0.20` makes nested simulation loops first-class via custom schedules (`Schedule::new(...)` + `#[derive(ScheduleLabel)]`). We register a dedicated inner `PhysicsSubstepSchedule` and drive it $N$ times per `FixedUpdate` tick from a clean exclusive system `run_substep_schedule(world: &mut World)`.

```mermaid
flowchart TD
    subgraph Outer["FixedUpdate Outer Pipeline (Δt = 1/60 s, .run_if(physics_should_run))"]
        direction LR
        U["① update_aabbs<br/>2·Δt·|v| margin"] --> C["② collect_collision_pairs<br/>Res&lt;CollisionPairs&gt;"]
        C --> Sub["③ run_substep_schedule<br/>Run sub-schedule N×"]
        Sub --> Sync["④ SyncTransforms<br/>Sync Transform & step flag"]
    end
    subgraph SubLoop["PhysicsSubstepSchedule Inner Loop (k = 1..=N, SubstepDt = Δt / N)"]
        direction LR
        S1["① Integrate<br/>Gravity & PreSolveVel"] --> S2["② SolvePositions<br/>Contacts & joints"]
        S2 --> S3["③ UpdateVelocities<br/>(p - p_prev) / sub_dt"]
        S3 --> S4["④ SolveVelocities<br/>Restitution & friction"]
        S4 -->|"k < N"| S1
    end
    Outer --> SubLoop
```

### 1. Substep Resources (`src/components.rs`)

Two resources control substepping: `SubstepCount` (user-tunable at runtime, defaulting to `DEFAULT_SUBSTEPS = 12`) and `SubstepDt` (holding $h = \Delta t / N$ for systems inside the inner schedule):

```rust
/// Default fixed physics step duration (`60 Hz`).
pub const DELTA_TIME: f32 = 1.0 / 60.0;

/// Default number of XPBD substeps per `FixedUpdate` tick (`sub_dt = 1 / 720 s`).
pub const DEFAULT_SUBSTEPS: u32 = 12;

/// Number of XPBD substeps executed per fixed timestep tick (defaults to `12`).
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct SubstepCount(pub u32);

impl SubstepCount {
    #[inline]
    pub fn count(self) -> u32 {
        self.0.max(1)
    }

    #[inline]
    pub fn sub_dt(self, dt: f32) -> f32 {
        dt / (self.count() as f32)
    }
}

/// Current substep duration `Δt_sub = Δt / N` updated automatically before `PhysicsSubstepSchedule`.
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct SubstepDt(pub f32);
```

### 2. Sub-Schedule Driver & Plugin Wiring (`src/solver.rs` & `src/lib.rs`)

In `src/solver.rs`, `run_substep_schedule` reads the active `Time<Fixed>` step and `SubstepCount`, writes `SubstepDt(sub_dt)`, and runs `PhysicsSubstepSchedule` $N$ times:

```rust
/// Top-level `FixedUpdate` system sets for `bevy_newton`.
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum PhysicsSet {
    /// Updates collider AABBs and collects candidate collision pairs once per fixed step.
    Broadphase,
    /// Executes [`PhysicsSubstepSchedule`] `SubstepCount` times with `sub_dt = dt / substeps`.
    Substeps,
    /// Copies `Pos` and `Rot` to Bevy `Transform` and consumes single-step requests.
    SyncTransforms,
}

/// Inner per-substep system sets executed inside [`PhysicsSubstepSchedule`].
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum SubstepSet {
    Integrate,
    SolvePositions,
    UpdateVelocities,
    SolveVelocities,
}

/// Dedicated Bevy sub-schedule run `N = SubstepCount` times per `FixedUpdate` tick.
#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PhysicsSubstepSchedule;

/// Exclusive system that updates [`SubstepDt`] and runs [`PhysicsSubstepSchedule`] `N` times.
pub fn run_substep_schedule(world: &mut World) {
    let dt = world
        .get_resource::<Time<Fixed>>()
        .map(|t| {
            let d = t.delta_secs();
            if d > 0.0 {
                d
            } else {
                t.timestep().as_secs_f32()
            }
        })
        .filter(|&d| d > 0.0)
        .unwrap_or(DELTA_TIME);
    let substeps = world
        .get_resource::<SubstepCount>()
        .copied()
        .unwrap_or_default();
    let n = substeps.count();
    let sub_dt = substeps.sub_dt(dt);

    world.insert_resource(SubstepDt(sub_dt));

    for _ in 0..n {
        world.run_schedule(PhysicsSubstepSchedule);
    }
}
```

And `NewtonPlugin::build` (`src/lib.rs`) wires both schedules cleanly:

```rust
        // Configure dedicated inner substep schedule (`N` iterations per FixedUpdate tick).
        let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
        substep_schedule.set_build_settings(ScheduleBuildSettings::default());
        substep_schedule.configure_sets(
            (
                SubstepSet::Integrate,
                SubstepSet::SolvePositions,
                SubstepSet::UpdateVelocities,
                SubstepSet::SolveVelocities,
            )
                .chain(),
        );
        substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
        substep_schedule.add_systems(
            (solve_positions, solve_distance_joints)
                .chain()
                .in_set(SubstepSet::SolvePositions),
        );
        substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
        substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
        app.add_schedule(substep_schedule);

        // Configure top-level `FixedUpdate` pipeline gated by `physics_should_run`.
        app.configure_sets(
            FixedUpdate,
            (
                PhysicsSet::Broadphase,
                PhysicsSet::Substeps,
                PhysicsSet::SyncTransforms,
            )
                .chain()
                .run_if(physics_should_run),
        );
```

### 3. Replacing `DELTA_TIME` with `SubstepDt` Everywhere Inside the Loop

Every time-dependent formula inside `PhysicsSubstepSchedule` now consumes `h = sub_dt.0` rather than `DELTA_TIME`:

- `integrate` (`src/integrator.rs`): `vel.0 += gravity.0 * h; pos.0 += vel.0 * h;`
- `update_velocities` (`src/integrator.rs`): `vel.0 = (pos.0 - prev_pos.0) * (1.0 / h);`
- `solve_positions` (Chapter 08 compliance scaling): `alpha_tilde = alpha / (h * h);`

````admonish warning title="Watch Out for the PrevPos Initialization Trap!"
Whenever a bundle or builder initializes a body with an initial velocity `vel` (`ParticleBundle::new_with_pos_and_vel` or `DynamicCircleBuilder::build`), `PrevPos` must step backward by `DEFAULT_SUB_DT = DELTA_TIME / DEFAULT_SUBSTEPS as f32`—never by full `DELTA_TIME`:

```rust
const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
    Self {
        pos: Pos(pos),
        prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
        vel: Vel(vel),
        pre_solve_vel: PreSolveVel(vel),
        ..Default::default()
    }
}
```

Although `integrate` overwrites `prev_pos.0 = pos.0` at the top of each substep, any code inspecting `pos - prev_pos` before the first step—or porting pure-Verlet formulas—would accidentally multiply initial speed by $12\times$ if `PrevPos` used `DELTA_TIME`. Always remember: **`PrevPos` stores the position one substep ago, not one render frame ago.**
````

---

## Worked Numerical Example: 3 Stacked `1 kg` Balls at `dt` vs. `dt / 10` & `dt / 12`

Let's trace real numbers by hand through one $\frac{1}{60}\,\text{s}$ physics frame so you can see every tenth of a millimeter of overlap decay.

### Problem Setup

- **Static rigid floor**: top surface at $y = 0.0\,\text{m}$, inverse mass $w_{\text{floor}} = 0$.
- **3 identical balls**: masses $m_1 = m_2 = m_3 = 1.0\,\text{kg}$ ($w_1 = w_2 = w_3 = 1.0\,\text{kg}^{-1}$), radius $r = 0.5\,\text{m}$ (resting center spacing $2r = 1.0\,\text{m}$), restitution $e = 0.0$ (inelastic).
- **Initial resting state at $t = 0$** (touching with zero overlap):
  - Ball 1 (bottom): $y_1^{(0)} = 0.5000000\,\text{m},\; v_1^{(0)} = 0$
  - Ball 2 (middle): $y_2^{(0)} = 1.5000000\,\text{m},\; v_2^{(0)} = 0$
  - Ball 3 (top): $y_3^{(0)} = 2.5000000\,\text{m},\; v_3^{(0)} = 0$
- **Gravity**: $g = -9.81\,\text{m/s}^2$, advancing across one fixed frame $\Delta t = \frac{1}{60}\,\text{s}$.
- **Pair resolution order**: even giving the single-step solver the most favorable **bottom-up order**: `(Floor, Ball 1) -> (Ball 1, Ball 2) -> (Ball 2, Ball 3)`.

---

### Case A: 1 Full Step ($N = 1,\; h = \Delta t = \frac{1}{60}\,\text{s}$)

#### Step 1: `integrate`

After saving `prev_y = [0.5, 1.5, 2.5]`, all three balls accelerate downward identically:

$$
v_{\text{pred}} = 0 + (-9.81) \times \frac{1}{60} = -0.163500\,\text{m/s}
$$

$$
\Delta y_{\text{grav}} = v_{\text{pred}} \times \frac{1}{60} = -9.81 \times \frac{1}{3600} = -0.0027250\,\text{m} = -2.7250\,\text{mm}
$$

Predicted centers:

$$
y_1 = 0.4972750\,\text{m},\quad y_2 = 1.4972750\,\text{m},\quad y_3 = 2.4972750\,\text{m}
$$

#### Step 2: `solve_positions` (1 bottom-up Gauss-Seidel sweep)

1. **`(Floor, Ball 1)`**:
   Penetration below $y = 0.5\,\text{m}$ is $d_{f1} = 0.5 - 0.4972750 = 0.0027250\,\text{m}$. Since $w_{\text{floor}} = 0$ and $w_1 = 1$, Ball 1 moves up by the full $0.0027250\,\text{m}$:
   $$y_1 \leftarrow 0.5000000\,\text{m}$$
2. **`(Ball 1, Ball 2)`**:
   Center spacing is now $y_2 - y_1 = 1.4972750 - 0.5000000 = 0.9972750\,\text{m}$, giving overlap $d_{12} = 1.0 - 0.9972750 = 0.0027250\,\text{m}$. Equal weights ($\frac{w_1}{w_1 + w_2} = 0.5$) push each ball by $0.0013625\,\text{m}$ in opposite directions:
   $$
   \begin{aligned}
   y_1 &\leftarrow 0.5000000 - 0.0013625 = \mathbf{0.4986375\,\text{m}} \quad (\text{shoved } 1.3625\,\text{mm back into the floor!}) \\
   y_2 &\leftarrow 1.4972750 + 0.0013625 = 1.4986375\,\text{m}
   \end{aligned}
   $$
3. **`(Ball 2, Ball 3)`**:
   Center spacing is $y_3 - y_2 = 2.4972750 - 1.4986375 = 0.9986375\,\text{m}$, giving overlap $d_{23} = 0.0013625\,\text{m}$. Splitting $50 / 50$ ($0.00068125\,\text{m}$ each):
   $$
   \begin{aligned}
   y_2 &\leftarrow 1.4986375 - 0.00068125 = \mathbf{1.49795625\,\text{m}} \quad (\text{re-opening } 0.68125\,\text{mm overlap with Ball 1!}) \\
   y_3 &\leftarrow 2.4972750 + 0.00068125 = \mathbf{2.49795625\,\text{m}}
   \end{aligned}
   $$

The single position sweep ends with:
- Floor–Ball 1 penetration: $0.5 - 0.4986375 = \mathbf{1.36250\,\text{mm}}$;
- Ball 1–Ball 2 penetration: $1.0 - (1.49795625 - 0.4986375) = \mathbf{0.68125\,\text{mm}}$.

#### Step 3: `update_velocities` & `solve_velocities`

Implicit velocities $v_i = (y_i - y_{i,\text{prev}}) \times 60$ evaluate to:

$$
v_1 = -0.081750\,\text{m/s},\quad v_2 = -0.122625\,\text{m/s},\quad v_3 = -0.122625\,\text{m/s}
$$

Running `solve_velocities` ($e = 0$) in bottom-up contact order:
1. `(Floor, Ball 1)` clamps $v_1 \to 0.000000\,\text{m/s}$;
2. `(Ball 1, Ball 2)` sees Ball 2 approaching stationary Ball 1 at $-0.122625\,\text{m/s}$ and averages their equal-mass momenta to $\frac{0 + (-0.122625)}{2} = \mathbf{-0.0613125\,\text{m/s}}$—pulling Ball 1 downward again!
3. `(Ball 2, Ball 3)` averages $-0.0613125$ and $-0.122625$ to $\mathbf{-0.091969\,\text{m/s}}$.

At the end of frame 1, our "resting" stack is sunk $1.36\,\text{mm}$ into concrete and falling at nearly $9.2\,\text{cm/s}$.

---

### Case B: 10 Substeps ($h = \frac{\Delta t}{10} = \frac{1}{600}\,\text{s}$) & 12 Substeps ($h = \frac{\Delta t}{12} = \frac{1}{720}\,\text{s}$)

Now advance across the **exact same $\frac{1}{60}\,\text{s}$ frame** using $N = 10$ substeps ($h = \frac{1}{600}\,\text{s}$):

- On **Substep 1**, gravity's positional drop is 100 times smaller:
  $$\Delta y_{\text{grav}}^{(1)} = -9.81 \times \left(\frac{1}{600}\right)^2 = -0.00002725\,\text{m} = -0.02725\,\text{mm}$$
  leaving just $0.013625\,\text{mm}$ of floor overlap after Substep 1.
- Across **Substeps 2 through 10**, the floor's upward push ripples all the way through Ball 2 and Ball 3 nine more times while `solve_velocities` damps out residual relative speed every $1.67\,\text{ms}$.

Comparing all three configurations at $t = \frac{1}{60}\,\text{s}$:

| Metric at $t = \frac{1}{60}\,\text{s}$ | 1 Full Step ($N = 1,\; h = \frac{1}{60}\,\text{s}$) | 10 Substeps ($N = 10,\; h = \frac{1}{600}\,\text{s}$) | `bevy_newton` Default ($N = 12,\; h = \frac{1}{720}\,\text{s}$) |
| :--- | :---: | :---: | :---: |
| Per-substep gravity drop $|g|h^2$ | $2.72500\,\text{mm}$ | $0.02725\,\text{mm}$ (**$100\times$ smaller**) | $0.01892\,\text{mm}$ (**$144\times$ smaller**) |
| Ball 1 center $y_1$ | $0.4986375\,\text{m}$ | $0.4999477\,\text{m}$ | $0.4999649\,\text{m}$ |
| **Floor–Ball 1 overlap** | **$1.36250\,\text{mm}$** | **$0.05233\,\text{mm}$** (**$26.0\times$ smaller**) | **$0.03510\,\text{mm}$** (**$38.8\times$ smaller**) |
| **Ball 1–Ball 2 overlap** | **$0.68125\,\text{mm}$** | **$0.02616\,\text{mm}$** (**$26.0\times$ smaller**) | **$0.01755\,\text{mm}$** (**$38.8\times$ smaller**) |
| Peak spurious speed $\max |v_i|$ | **$0.091969\,\text{m/s}$** | **$0.002510\,\text{m/s}$** (**$36.6\times$ smaller**) | **$0.000173\,\text{m/s}$** (**$531\times$ smaller**) |

At $N = 12$, floor penetration shrinks to $35\,\mu\text{m}$ (thinner than a human hair) and spurious velocity vanishes to $0.17\,\text{mm/s}$. Visually, the column stands dead still.

---

## Running `examples/part3_stacking.rs`

Launch the interactive stacking demo to test substep counts live:

```bash
cargo run --example part3_stacking
```

On the left stand three 10-story crate towers; on the right stand three 10-ball columns inside frictionless guide rails. A live HUD banner in the top-left corner lets you adjust `SubstepCount` on the fly with **`[Up]`** and **`[Down]`**:

```rust
fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(SubstepCount(12))
        .add_systems(Startup, setup)
        .add_systems(Update, control_substeps)
        .run();
}

fn control_substeps(
    keys: Res<ButtonInput<KeyCode>>,
    mut substeps: ResMut<SubstepCount>,
    mut label: Query<&mut Text, With<SubstepBanner>>,
) {
    let mut changed = false;
    if keys.just_pressed(KeyCode::ArrowUp) {
        substeps.0 = (substeps.0 + 1).min(32);
        changed = true;
    }
    if keys.just_pressed(KeyCode::ArrowDown) {
        substeps.0 = substeps.0.saturating_sub(1).max(1);
        changed = true;
    }
    if changed
        && let Ok(mut text) = label.single_mut()
    {
        **text = format!(
            "Substeps: {}  (sub_dt = {:.5} s) — Press [Up] / [Down] to compare!",
            substeps.count(),
            substeps.sub_dt(DELTA_TIME)
        );
    }
}
```

```admonish tip title="Practical Rule of Thumb: Picking SubstepCount"
- **`4 – 6` substeps**: Plenty for top-down arcade games, pinball, or platformers where stacks rarely exceed 3–4 bodies.
- **`8 – 12` substeps (`12` default)**: Rock-solid for 10–15-layer crate stacks and stiff distance joints (Chapter 08) while costing well under half a millisecond per frame.
- **`20 – 32` substeps**: Useful for multi-link suspension bridges or extreme mass ratios (e.g., a $50\,\text{kg}$ wrecking ball hanging from $1\,\text{kg}$ chain links). Always benchmark large scenes with `cargo run --release --example part3_stacking`—Rust's vector math runs 10–20x faster in `--release` than in unoptimized debug builds.
```

---

## Hands-On Experiments

1. **Drop live to 1 substep (`SubstepCount = 1`)**:
   Run `cargo run --example part3_stacking` and press **`[Down]`** repeatedly until the HUD reads `Substeps: 1`. Watch the 10-ball columns visibly compress into the floor and the 10-box towers buckle; then press **`[Up]`** back to `12` and watch the solver pump the compressed columns back up to full height.
2. **Stress-test a 25-story tower & heavy top loads**:
   In `examples/part3_stacking.rs`, change `for row in 0..10` to `0..25` (and widen camera `scale` to `0.035`). Find the minimum `SubstepCount` that keeps 25 crates standing; then set `.mass(30.0)` on the topmost crate (`row == 24`) to experience why top-heavy mass ratios challenge Gauss-Seidel propagation—and see how raising `SubstepCount` to `24` tames it.
3. **Trigger the missing-margin broadphase bug**:
   Temporarily set `AABB_VEL_MARGIN_FACTOR` to `0.0` in `src/collision.rs` and fire a ball from $y = 8.0\,\text{m}$ downward at `Vec2::new(0.0, -25.0)` into the stack. Watch the fast ball tunnel halfway into a target mid-frame before violently popping out on the next tick—then restore `2.0` and see clean impact capture return.

Our towers stand tall now, yet we swept one huge piece of geometry under the rug: `part3_stacking` stacked rectangular boxes on top of rectangular boxes! How did `bevy_newton` detect overlap, pick a separating normal, and locate contact points between two arbitrary moving rectangles? Turn to Chapter 04, where we derive **Dynamic Boxes & the Separating Axis Theorem (SAT)**.
