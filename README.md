# `bevy_newton` — 2D XPBD Rigid-Body Physics Engine for Modern Bevy

[![Tutorial Book (中文 / English)](https://img.shields.io/badge/mdBook-Tutorial%20(%E4%B8%AD%E6%96%87%20%2F%20EN)-0ea5e9?style=flat-square)](https://vitalyankh.github.io/bevy_newton/)
[![Bevy 0.20](https://img.shields.io/badge/Bevy-0.20-f59e0b?style=flat-square)](https://crates.io/crates/bevy)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-10b981?style=flat-square)](#license)

**`bevy_newton`** is a clean, self-contained 2D **Extended Position-Based Dynamics (XPBD)** rigid-body physics engine built from scratch on **Bevy `0.20`** (Rust Edition 2024), paired with a step-by-step bilingual (`简体中文` / `English`) online tutorial book:

- **Read the Bilingual Tutorial Book**: **<https://vitalyankh.github.io/bevy_newton/>**
  - [简体中文教程](https://vitalyankh.github.io/bevy_newton/zh/00-introduction.html) | [English Tutorial](https://vitalyankh.github.io/bevy_newton/en/00-introduction.html)

Inspired by [Johan Helsing's classic XPBD tutorial series](https://johanhelsing.studio/posts/bevy-xpbd/) and the papers by Matthias Müller & Miles Macklin (*Small Steps in Physics Simulation*, *Detailed Rigid Body Simulation with Extended Position Based Dynamics*), `bevy_newton` modernizes the entire architecture for current Bevy (`FixedUpdate`, `PhysicsSubstepSchedule`, Required Components `#[require(...)]`, safe `get_many_mut`, native `Gizmos`, and deterministic JSON snapshots) with zero external collision dependencies.

---

## 中文简介 (Overview in Chinese)

**`bevy_newton`** 是一个基于 **Bevy `0.20`** 从零手写的 2D **扩展位置动力学（XPBD）** 刚体物理引擎，配套完整的中英双语图文在线教程（**<https://vitalyankh.github.io/bevy_newton/>**）。

核心特性：
- **纯正的 XPBD 子步求解管线**：在 `FixedUpdate` 中驱动独立的 `PhysicsSubstepSchedule`（默认 12 子步），高塔堆叠稳如磐石；
- **零外部几何依赖**：内置圆-圆、圆-旋转矩形（同时覆盖外部夹紧与内部深穿模浅轴推出）、旋转矩形-旋转矩形（4 轴 SAT 分离轴检测 + Sutherland-Hodgman 参考边裁剪双接触点流形）；
- **无三角函数开销的 2D 旋转表示**：以单位圆旋量 `Rot { cos, sin }` 表示朝向，完整支持转动惯量 $I$ 与广义逆质量 $w_i + (\mathbf{r}_i \times \mathbf{n})^2 / I_i$；
- **库仑静摩擦与动摩擦**：位置级静摩擦锥 $|\Delta\lambda_t| \le \mu_s \lambda_n$ 让斜坡木块完全锁死零蠕变，速度级动摩擦实现真实滑行与滚球起旋；
- **XPBD 柔度（Compliance $\alpha = 1/k$）与距离关节**：让硬约束（$\alpha = 0$）与物理标定的胡克弹簧（$\alpha > 0$）统一在同一套与子步数无关的公式下；
- **原生 `NewtonDebugPlugin` 调试器**：基于 Bevy `Gizmos` 实时绘制碰撞轮廓、速度矢量、接触点与法线，支持暂停、逐帧单步、鼠标弹弓发射以及 JSON 场景快照存取；
- **9 个独立可编译章节工程（`chapters/ch00_*` .. `ch08_*`）与端到端校验器**：每一章都对应一个完全独立、零超前剧透的 `my_xpbd` 参考工程，并由 `python3 book/scripts/verify_chapters.py` 对中英文教程代码块进行逐步重放、`cargo check` 编译检查与无头物理运行时断言校验。

---

## Quickstart

```rust
use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    commands.spawn((
        Camera2d,
        Projection::Orthographic(OrthographicProjection {
            scale: 0.02,
            ..OrthographicProjection::default_2d()
        }),
    ));

    // Static floor (`w = 0`, `I⁻¹ = 0`)
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(14.0, 0.8))),
        MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
        StaticBoxBuilder::from_wh(14.0, 0.8)
            .pos(Vec2::new(0.0, -3.5))
            .build(),
    ));

    // Dynamic bouncing ball
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.5))),
        MeshMaterial2d(materials.add(Color::srgb(0.22, 0.78, 0.96))),
        DynamicCircleBuilder::new(0.5)
            .pos(Vec2::new(-1.5, 3.0))
            .vel(Vec2::new(1.2, 0.0))
            .restitution(0.75)
            .build(),
    ));
}
```

---

## Progressive Chapter Examples (`examples/`)

Every chapter of the tutorial book corresponds to a standalone runnable example:

| Chapter | Command | Highlights |
| :--- | :--- | :--- |
| Quickstart | `cargo run --example simple` | Minimal 30-line bouncing ball scene |
| Ch 01 | `cargo run --example part1_ball_collisions` | Elastic (`e = 1`), unequal-mass (`3 kg` vs `1 kg`), and inelastic (`e = 0`) ball collisions |
| Ch 02 | `cargo run --example part2_static_boxes` | Marble pour cascading down angled static box shelves |
| Ch 03 | `cargo run --example part3_stacking` | 10-high box & ball towers with live `[Up]`/`[Down]` `SubstepCount` tuning |
| Ch 04 | `cargo run --example part4_dynamic_boxes` | Mixed dynamic crate & sphere pour using 4-axis SAT + edge clipping |
| Ch 05 | `cargo run --example part5_spinning` | Off-center corner impacts, `Rot { cos, sin }`, torque & tumbling crates |
| Ch 06 | `cargo run --example part6_debugging` | `NewtonDebugPlugin`: `Gizmos`, `[Space]` pause, `[S]` step, `[K]`/`[L]` JSON snapshots, mouse slingshot |
| Ch 07 | `cargo run --example part7_friction` | Three 25° inclined ramps comparing `μ = 0.0`, `0.25`, and `0.80` (angled stack lock!) |
| Ch 08 | `cargo run --example part8_joints_compliance` | Rigid 3-link pendulum (`α = 0`) vs compliant Hookean suspension bridge (`k = 450 N/m`) |

---

## Standalone Chapter Reference Crates (`chapters/`)

Following the tutorial book step by step builds a standalone `my_xpbd` crate from an empty directory. Every chapter's exact finished state is provided as a 100% self-contained crate under [`chapters/`](chapters/) with strict progressive information hiding (no future-chapter types or dependencies leaked early):

| Chapter Crate | Tutorial Chapter | Standalone Run Command |
| :--- | :--- | :--- |
| `chapters/ch00_minimal_fall` | Ch 00 — Introduction & Minimal Gravity Drop | `cd chapters/ch00_minimal_fall && cargo run --example ball` |
| `chapters/ch01_ball_collisions` | Ch 01 — Particle Collisions & Restitution | `cd chapters/ch01_ball_collisions && cargo run --example balls` |
| `chapters/ch02_static_boxes` | Ch 02 — Static Boxes & Inside-Center Rescue | `cd chapters/ch02_static_boxes && cargo run --example marble_pour` |
| `chapters/ch03_stacking_substepping` | Ch 03 — Substepping, Broadphase & Modular Split | `cd chapters/ch03_stacking_substepping && cargo run --example part3_stacking` |
| `chapters/ch04_dynamic_boxes` | Ch 04 — Dynamic Boxes, 4-Axis SAT & Clipping | `cd chapters/ch04_dynamic_boxes && cargo run --example part4_dynamic_boxes` |
| `chapters/ch05_spinning_builders` | Ch 05 — 2D Rotation (`Rot`), Torque & Builders | `cd chapters/ch05_spinning_builders && cargo run --example part5_spinning` |
| `chapters/ch06_debugging_tooling` | Ch 06 — `NewtonDebugPlugin` & JSON Snapshots | `cd chapters/ch06_debugging_tooling && cargo run --example part6_debugging` |
| `chapters/ch07_friction` | Ch 07 — Static & Dynamic Coulomb Friction | `cd chapters/ch07_friction && cargo run --example part7_friction` |
| `chapters/ch08_compliance_joints` | Ch 08 — XPBD Compliance (`α = 1/k`) & Joints | `cd chapters/ch08_compliance_joints && cargo run --example part8_joints_compliance` |

---

## Crate Architecture (`src/`)

| Module | Responsibility |
| :--- | :--- |
| `src/components.rs` | ECS data components (`Pos`, `PrevPos`, `Vel`, `PreSolveVel`, `AngVel`, `PreSolveAngVel`, `Mass`, `MomentOfInertia`, `Restitution`, `Friction`, `CircleCollider`, `BoxCollider`, `Collider`, `Aabb`, `Compliance`, `DistanceJoint`), Bevy 0.20 Required Component markers (`DynamicBody`, `StaticBody`), and solver resources (`Gravity`, `SubstepCount`, `PhysicsPaused`, `PhysicsStepOnce`) |
| `src/rotation.rs` | Unit-rotor 2D orientation `Rot { cos, sin }` and `PrevRot` with trigonometric-free vector rotation and half-angle `Quat` conversion |
| `src/collision.rs` | Velocity-padded `Aabb` broadphase (`update_aabbs`, `collect_collision_pairs`) and narrowphase contact manifolds (`collide_circle_circle`, `collide_circle_box`, `collide_box_box`) |
| `src/integrator.rs` | Substep prediction (`integrate`), implicit velocity derivation (`update_velocities`), and Bevy `Transform` synchronization (`sync_transforms`) |
| `src/friction.rs` | Generalized inverse mass $w_i + (\mathbf{r}_i \times \mathbf{n})^2 / I_i$, position-level Coulomb static friction (`solve_static_friction`), and velocity-level kinetic friction (`solve_dynamic_friction`) |
| `src/solver.rs` | `PhysicsSubstepSchedule` runner, non-penetration & static-friction solver (`solve_positions`), compliant `DistanceJoint` solver (`solve_distance_joints`), and restitution + dynamic-friction velocity solver (`solve_velocities`) |
| `src/builders.rs` | Classic bundles (`ParticleBundle`, `DynamicBoxBundle`, `StaticCircleBundle`, `StaticBoxBundle`) and ergonomic builders (`DynamicCircleBuilder`, `DynamicBoxBuilder`, `StaticCircleBuilder`, `StaticBoxBuilder`) |
| `src/debug.rs` | `NewtonDebugPlugin` (`Gizmos` wireframes, velocities, contact normals, HUD, pause/step hotkeys, mouse slingshot) and deterministic JSON world snapshots (`PhysicsSnapshot`) |

---

## Running Headless Tests & Tutorial Step-by-Step Verification

```bash
# Run root engine unit + headless integration tests & clippy
cargo test
cargo clippy --all-targets

# Replay every code block in both Chinese (zh) and English (en) tutorial chapters (00..08),
# check token-for-token parity against chapters/ch00..ch08, compile every milestone, and run
# headless physics assertions for all 9 chapters:
python3 book/scripts/verify_chapters.py

# Verify a specific chapter slice or language track (e.g. Chapters 03..05):
python3 book/scripts/verify_chapters.py --from 3 --upto 5 --lang all
```

`tests/physics_tests.rs` verifies freefall kinematics, momentum & kinetic energy conservation, zero-bounce inelastic collisions, coincident-center safety, outside & inside circle-box resolution, 8-layer stack stability, rotated box-box SAT symmetry, off-center angular momentum conservation, pause/single-step/JSON snapshot roundtrips, inclined-plane static lock vs kinetic sliding, and substep-invariant XPBD spring compliance.

## License

Dual-licensed under **MIT** or **Apache-2.0** at your option.
