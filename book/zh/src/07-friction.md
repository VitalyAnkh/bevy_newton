# 库仑静摩擦与动摩擦求解

<!-- toc -->

打开上一章刚敲好的调试沙盒 `part6_debugging`，用鼠标左键斜着往地面发射一颗圆球，或者把一块木箱扔到那块 `-16°` 的倾斜挡板上，盯住我们新画出来的绿色线框看两秒钟，一个违和的现象立刻暴露无遗：整个物理世界像抹了一层工业润滑油！木箱落在缓坡上像冰壶一样一路滑到底，叠歪的箱塔慢慢横向漂移散架，而圆球内部的**绿色旋转辐条线**更是端端正正地指着水平方向——球只是在地板上“溜冰平移”，压根没有滚起来！

原因很清楚：到第 6 章为止，我们的碰撞求解器只会沿接触法线 $\mathbf{n}$ 把重叠的刚体推开、反弹，却没有任何沿接触切线 $\mathbf{t}$ 抵抗滑移的力。没有切向摩擦力，斜坡就锁不住静止的木块，地面也无法拽住球体底部边缘施加力矩让它滚动。

在 [Johan Helsing](https://johanhelsing.studio/) [原版教程](https://johanhelsing.studio/posts/bevy-xpbd/)的[第 7 篇未完草稿](https://johanhelsing.studio/posts/physics-07-friction)中，他只写了一个“把切向位移无条件清零”的无限摩擦雏形——那会让木块像粘了强力魔术贴一样死死贴在 $89^\circ$ 的悬崖上不掉下来。本章我们将参照 [Matthias Müller 等人（2020）的刚体 XPBD 论文](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)，一步步手敲出真实的**库仑静摩擦与动摩擦求解器**。

### 本章手敲路线图与目录结构

我们将按“先核心物理算法、后外围配套工具”的顺序，分 4 步把摩擦力织进 `my_xpbd` 管线：
1. **Step 1 — 库仑摩擦锥与 `Friction` 组件**：从微观咬合直觉建立库仑摩擦锥（$|F_t| \le \mu_s F_n$），在 `src/components.rs` 中敲入 `Friction` 组件与合成规则，并挂入刚体默认依赖；
2. **Step 2 — 位置空间静摩擦：从“魔术贴无限摩擦 v1”迭代到“库仑静摩擦锥 v2”**：新建 `src/friction.rs`，先手敲无条件拉回滑移的 `v1` 原型并亲眼看到“$85^\circ$ 悬崖吸住木箱”的缺陷，再找回第 1、5 章随手丢弃的法向冲量 `dl`，重构出零蠕变的 `solve_static_friction`（`v2`）；
3. **Step 3 — 速度空间动摩擦 `solve_dynamic_friction`（v3）、求解器接线与手算验证**：解决破锥后“金属坡滑得和冰面一样快”的半成品问题，把两阶段摩擦接入 `src/solver.rs`，同步更新 `builders.rs` 与 `debug.rs`，并用真实数字手算 $30^\circ$ 斜坡上的滑块与滚球；
4. **Step 4 — 手敲三坡道对比实验室（`examples/part7_friction.rs`）**：同屏跑通冰面（$\mu = 0.0$）、金属坡（$\mu = 0.25$）与高抓地橡胶坡（$\mu = 0.80$ 双层倾斜堆叠），并为第 8 章的柔性约束埋下伏笔！

完成本章后，你的 `my_xpbd/` 工作区目录结构如下：

```text
my_xpbd/
├── Cargo.toml                  # (沿用第 6 章)
├── src/
│   ├── lib.rs                  # [本章修改] 导出 friction 模块并注册 Friction 反射类型
│   ├── components.rs           # [本章修改] 新增 Friction 组件并加入刚体默认依赖
│   ├── rotation.rs             # (沿用第 6 章)
│   ├── collision.rs            # (沿用第 6 章)
│   ├── integrator.rs           # (沿用第 6 章)
│   ├── friction.rs             # [本章新增] 物质点倒带静摩擦与速度级动摩擦求解
│   ├── solver.rs               # [本章修改] SolvedContact 记录 λ_n/λ_t，接入两阶段摩擦
│   ├── builders.rs             # [本章修改] 构建器新增 .friction() 与 .friction_coeff()
│   └── debug.rs                # [本章修改] BodySnapshot 与鼠标弹弓同步保存/附带 Friction
└── examples/
    ├── ball.rs .. part6_debugging.rs
    └── part7_friction.rs       # [本章新增] 冰面 / 金属 / 橡胶三坡道同屏对比实验室
```

![库仑摩擦：光滑冰面、拉丝金属与高摩擦橡胶斜面的滑动对比](images/ch07-coulomb-friction.png)

---

## Step 1：从库仑摩擦锥到手敲 `Friction` 组件（`src/components.rs`）

如果把放大镜贴到两块木板接触的缝隙上，静摩擦与动摩擦的切换其实非常直观：看似平整的木板表面布满了锯齿状微观山峰。静止叠放时，上下表面的山峰嵌进彼此的山谷里互相卡住；一旦外部推力大到把山峰顶起，木板开始贴着峰顶“冲浪”滑行，山峰来不及重新落回山谷咬死，阻力便从较高的静摩擦上限跌落到较低的动摩擦平台。

设接触面之间的法向正压力为 $F_n \ge 0$，中学物理里的库仑干摩擦定律给出了两条清晰的边界：
1. **静摩擦阶段（无相对滑动）**：切向阻力精确抵消外力趋势，上限为 $|F_t| \le \mu_s F_n$；
2. **动摩擦阶段（正在相对滑动）**：表面咬合断裂，产生与相对滑行速度相反的恒定阻力 $|F_t| = \mu_d F_n$（日常材料通常满足 $\mu_s \ge \mu_d$）。

把接触总反力 $\mathbf{F} = F_n \mathbf{n} + F_t \mathbf{t}$ 画在接触点上，允许的合力方向就构成了一个半顶角为 $\arctan \mu_s$ 的扇形锥域——即**库仑摩擦锥（Coulomb Friction Cone）**。XPBD 解静摩擦有两大天然优势：一是在**位置空间**直接把未破锥的接触点钉回原位，彻底根除传统速度阻尼器在斜坡上的“缓慢下滑蠕变（Creep）”；二是法向碰撞刚刚解出的拉格朗日乘子 $\lambda_n$，本身就是现成的正压力标尺！

![库仑摩擦锥与静/动摩擦几何](images/svg/coulomb-friction-cone.svg)

现在打开 `src/components.rs`，紧跟在 `impl Default for Restitution` 下方敲入 `Friction` 组件与材质合成方法 `Friction::combine`：

**📄 文件：`my_xpbd/src/components.rs`（紧跟在 `impl Default for Restitution` 下方插入 `Friction`）**
<!-- @step file="src/components.rs" action="insert_after_item" item="impl Default for Restitution" -->
```rust
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Friction {
    pub static_coeff: f32,
    pub dynamic_coeff: f32,
}

impl Friction {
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

    #[inline]
    pub const fn coefficient(mu: f32) -> Self {
        Self {
            static_coeff: mu,
            dynamic_coeff: mu,
        }
    }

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

接着在同一文件下方更新 `DynamicBody` 与 `StaticBody` 的 `#[require(...)]` 列表，让所有刚体自动带上默认摩擦系数（$\mu_s = 0.5, \mu_d = 0.4$）：

**📄 文件：`my_xpbd/src/components.rs`（更新 `pub struct DynamicBody` 的 `#[require(...)]` 列表）**
<!-- @step file="src/components.rs" action="replace_item" item="struct DynamicBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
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
    Friction,
    Aabb
)]
pub struct DynamicBody;
```

**📄 文件：`my_xpbd/src/components.rs`（更新 `pub struct StaticBody` 的 `#[require(...)]` 列表）**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Aabb)]
pub struct StaticBody;
```

摩擦力由一对接触表面共同决定，我们在 `Friction::combine(a, b)` 中先采用最简洁的非负算术平均值（本章末尾的“延伸视野”会进一步探讨冰面与橡胶相撞时各主流引擎的进阶合成规则）。借着 [Bevy 0.20](https://bevyengine.org/) 的 `#[require(Friction)]` 自动补全机制，现有代码不用改半行构建器就能直接进入核心摩擦求解器的编写！

---

## Step 2：手敲位置空间静摩擦 `solve_static_friction`（`src/friction.rs`）

静摩擦发生在子步的位置修正阶段（`solve_positions`）：**法向穿透刚刚推开之后，我们检查这两个接触点在当前子步内沿切线滑移了多远；只要拉回这段滑移所需的冲量还在静摩擦锥以内，就当场把两个接触点拉回对齐！**

### 1. 几何推导：如何算出旋转刚体接触点的真实滑移 $\Delta \mathbf{p}_t$？

对于不旋转的质点，子步位移差就是 $(\mathbf{p}_a - \mathbf{p}_{a,\text{prev}}) - (\mathbf{p}_b - \mathbf{p}_{b,\text{prev}})$。但对于会旋转的刚体，**质心不动绝不等于接触点没滑移**！想象一个悬空原地飞转的车轮落到地板上：车轮中心 $\mathbf{p}_a = \mathbf{p}_{a,\text{prev}}$ 纹丝未动，但车轮底部的橡胶边缘却在狠狠刮擦地板！

怎么知道接触点那颗“橡胶微粒”在当前子步开始时位于哪儿？分两步“倒带”即可：
1. 设当前法向求解后，从刚体 $A$ 质心指向接触点的世界空间力臂为 $\mathbf{r}_a$，当前姿态旋量为 $\mathbf{q}_a$（`Rot`）。先用逆旋转 $\mathbf{q}_a^{-1}$ 把它转回刚体 $A$ 自己的局部坐标系：
   $$\mathbf{r}_{a,\text{local}} = \mathbf{q}_a^{-1} \mathbf{r}_a$$
2. 刚体不会变形，这颗微粒在子步起点的局部坐标同样是 $\mathbf{r}_{a,\text{local}}$！用子步起点的历史位置 $\mathbf{p}_{a,\text{prev}}$（`PrevPos`）和历史旋量 $\mathbf{q}_{a,\text{prev}}$（`PrevRot`）把它重新转回世界空间，就拿到了它在子步起点的世界坐标：
   $$\mathbf{c}_{a,\text{prev}} = \mathbf{p}_{a,\text{prev}} + \mathbf{q}_{a,\text{prev}} \mathbf{r}_{a,\text{local}}, \qquad \mathbf{c}_a = \mathbf{p}_a + \mathbf{r}_a$$

对刚体 $B$ 做同样还原，两接触点在当前子步内的真实相对位移及其切向滑移分量 $\Delta \mathbf{p}_t$ 就是：
$$\Delta \mathbf{p} = (\mathbf{c}_a - \mathbf{c}_{a,\text{prev}}) - (\mathbf{c}_b - \mathbf{c}_{b,\text{prev}}), \qquad \Delta \mathbf{p}_t = \Delta \mathbf{p} - (\Delta \mathbf{p} \cdot \mathbf{n})\,\mathbf{n}$$

![旋转刚体物质点历史位置还原与切向滑移分解](images/svg/ch07-material-point-slip.svg)

若滑移长度 $s = \|\Delta \mathbf{p}_t\| > 10^{-8}\,\text{m}$，令单位滑移切线 $\mathbf{t} = \Delta \mathbf{p}_t / s$。沿切线方向拉动偏心力臂同样会引发转动，因此两物体沿 $\mathbf{t}$ 的广义逆质量分别为：
$$w_{a,t} = m_a^{-1} + I_a^{-1} (\mathbf{r}_a \times \mathbf{t})^2, \qquad w_{b,t} = m_b^{-1} + I_b^{-1} (\mathbf{r}_b \times \mathbf{t})^2$$

要把滑移 $s$ 彻底抹平归零，所需的切向拉格朗日乘子为 $\Delta \lambda_t = \frac{s}{w_{a,t} + w_{b,t}}$。

### 2. 第一版尝试（v1）：像 Johan 原版草稿一样“无条件抹平切向滑移”

先别急着一步到位写复杂判据！新建 `src/friction.rs`，先把三个通用二维刚体接触辅助函数（`cross_2d`、`contact_velocity`、`generalized_inverse_mass`）与位置状态切片 `FrictionBodyPos` 放进来：

**📄 文件：`my_xpbd/src/friction.rs`（新建文件：写入二维刚体接触辅助函数与 `FrictionBodyPos`）**
<!-- @step file="src/friction.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::rotation::Rot;

/// 二维标量叉积：`a × b = a_x b_y - a_y b_x`。
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// 刚体在接触力臂 `r = c - p` 处的世界空间速度：`v_c = v + ω r⊥`。
#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

/// 二维刚体沿单位方向 `dir` 的广义逆质量，
/// 计算公式：`w_eff = m⁻¹ + I⁻¹ (r × dir)²`。
#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}

/// 传入位置级静摩擦求解器的单个刚体状态切片。
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyPos {
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}
```

紧接着在 `src/friction.rs` 末尾追加**第一版无限静摩擦原型 `solve_infinite_friction_v1`**——只要检测到切向滑移 $s > 0$，就不问青红皂白把两个接触点拉回对齐：

**📄 文件：`my_xpbd/src/friction.rs`（在文件末尾追加第一版 `solve_infinite_friction_v1`）**
<!-- @step file="src/friction.rs" action="append" -->
```rust
/// 第一版尝试（v1）：无条件把切向滑移拉回零（Johan 原版第 7 篇草稿的“无限摩擦”模型）。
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

    // 缺陷：不管法向正压力有多微弱，无条件施加全额拉回位移！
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

同步打开 `src/lib.rs`，导出 `pub mod friction; pub use friction::*;` 并在 `NewtonPlugin::build` 中补上 `.register_type::<Friction>()`（未改动的第 6 章反射与调度代码已折叠；此时 `v1` 模块即可通过 `cargo check` 编译）：

**📄 文件：`my_xpbd/src/lib.rs`（导出 `friction` 模块并注册 `Friction` 类型反射）**
<!-- @step file="src/lib.rs" action="write" check="compile" -->
```rust
# use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};
#
# pub mod builders;
# pub mod collision;
# pub mod components;
pub mod debug;
pub mod friction;
# pub mod integrator;
# pub mod rotation;
# pub mod solver;
#
# pub use builders::*;
# pub use collision::*;
# pub use components::*;
pub use debug::*;
pub use friction::*;
# pub use integrator::*;
# pub use rotation::*;
# pub use solver::*;
#
# pub const DELTA_TIME: f32 = 1.0 / 60.0;
# pub const DEFAULT_SUBSTEPS: u32 = 12;
#
# #[derive(Debug, Default)]
# pub struct NewtonPlugin;
#
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        // ...（第 6 章其余反射注册与调度管线不变，仅补上 Friction 反射，点击 👁️ 展开）...
#         app.register_type::<Pos>()
#             .register_type::<PrevPos>()
#             .register_type::<Rot>()
#             .register_type::<PrevRot>()
#             .register_type::<Vel>()
#             .register_type::<PreSolveVel>()
#             .register_type::<AngVel>()
#             .register_type::<PreSolveAngVel>()
#             .register_type::<Mass>()
#             .register_type::<MomentOfInertia>()
            .register_type::<Restitution>()
            .register_type::<Friction>()
#             .register_type::<CircleCollider>()
#             .register_type::<BoxCollider>()
#             .register_type::<Collider>()
#             .register_type::<Aabb>()
#             .register_type::<DynamicBody>()
#             .register_type::<StaticBody>()
#             .register_type::<Gravity>()
#             .register_type::<SubstepCount>()
#             .register_type::<SubstepDt>()
#             .register_type::<PhysicsPaused>()
#             .register_type::<PhysicsStepOnce>();
#
#         app.init_resource::<Gravity>()
#             .init_resource::<SubstepCount>()
#             .init_resource::<SubstepDt>()
#             .init_resource::<PhysicsPaused>()
#             .init_resource::<PhysicsStepOnce>()
#             .init_resource::<CollisionPairs>()
#             .init_resource::<Contacts>()
#             .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));
#
#         let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
#         substep_schedule.set_build_settings(ScheduleBuildSettings::default());
#         substep_schedule.configure_sets(
#             (
#                 SubstepSet::Integrate,
#                 SubstepSet::SolvePositions,
#                 SubstepSet::UpdateVelocities,
#                 SubstepSet::SolveVelocities,
#             )
#                 .chain(),
#         );
#         substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
#         substep_schedule.add_systems(solve_positions.in_set(SubstepSet::SolvePositions));
#         substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
#         substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
#         app.add_schedule(substep_schedule);
#
#         app.configure_sets(
#             FixedUpdate,
#             (
#                 PhysicsSet::Broadphase,
#                 PhysicsSet::Substeps,
#                 PhysicsSet::SyncTransforms,
#             )
#                 .chain()
#                 .run_if(physics_should_run),
#         );
#         app.add_systems(
#             FixedUpdate,
#             (update_aabbs, collect_collision_pairs)
#                 .chain()
#                 .in_set(PhysicsSet::Broadphase),
#         );
#         app.add_systems(
#             FixedUpdate,
#             run_substep_schedule.in_set(PhysicsSet::Substeps),
#         );
#         app.add_systems(
#             FixedUpdate,
#             (sync_transforms, consume_step_once)
#                 .chain()
#                 .in_set(PhysicsSet::SyncTransforms),
#         );
    }
}
```

把 `solve_infinite_friction_v1` 挂进位置求解器试跑一下：好消息是，$-16^\circ$ 斜挡板上的木箱终于纹丝不动地停住了，平地上的圆球绿色辐条线也欢快地转了起来！**坏消息是**：把斜挡板立到近乎垂直的 **$-85^\circ$ 悬崖**，用鼠标右键把一块木箱贴着崖壁放下——只要木箱擦到崖壁产生哪怕 $0.001\,\text{N}$ 的微弱法向接触，`v1` 就会像涂了强力魔术贴一样**把木箱死死吸在 $85^\circ$ 的峭壁半空中掉不下来**！

### 3. 前后印证与重构（v2）：找回被丢弃的法向冲量 `dl`，升级库仑静摩擦锥

问题出在哪儿？真实的静摩擦上限必须正比于法向正压力 $|F_t| \le \mu_s F_n$！可我们上哪儿找正压力 $F_n$，难道要重新跑一遍碰撞检测吗？

**翻回第 1 章与第 5 章的 `solve_positions` 看看**——其实答案一直躺在我们的代码里，只是之前被随手丢掉了！在解每一个法向接触穿透时，我们早就写过这两行：

<!-- @step ignore -->
```rust
let dl = depth / (w_a + w_b);
let impulse = dl * normal;
```

在前 6 章里，用 `dl * normal` 推开两个重叠刚体之后，局部变量 `dl` 就直接丢弃了。但在 XPBD 中，累计的法向位置拉格朗日乘子 $\lambda_n = \sum \text{dl}$（单位 $\text{kg}\cdot\text{m} = \text{N}\cdot\text{s}^2$）与真实法向支持力满足 $F_n = \lambda_n / \Delta t_{\text{sub}}^2$！将 $|F_t| \le \mu_s F_n$ 两边同乘 $\Delta t_{\text{sub}}^2$，步长平方直接约掉，库仑静摩擦锥判据化简为极简形式：
$$\Delta \lambda_t \le \mu_s \lambda_n$$

一分钱额外计算都不用花！我们把 `src/friction.rs` 中的 `solve_infinite_friction_v1` 重构为正式版 **`solve_static_friction`（v2）**——注意看，核心改动仅仅是传入静摩擦预算 `max_static_impulse`（即 $\mu_s \lambda_n$）并套上一道 `if` 闸门：

**📄 文件：`my_xpbd/src/friction.rs`（将 `fn solve_infinite_friction_v1` 重构替换为正式版 `pub fn solve_static_friction`）**
<!-- @step file="src/friction.rs" action="replace_item" item="fn solve_infinite_friction_v1" check="compile" -->
```rust
#[inline]
pub fn solve_static_friction(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    max_static_impulse: f32, // <-- Ch 07 v2 新增：静摩擦锥上限 μ_s * λ_n
) -> f32 {
    if max_static_impulse <= 0.0 {
        return 0.0;
    }

    // 1. 倒带还原当前接触物质点在本次子步起点时的世界空间坐标。
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);

    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let curr_contact_a = body_a.pos + r_a;

    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);
    let curr_contact_b = body_b.pos + r_b;

    // 2. 提取纯切向相对滑移向量 Δp_t
    let delta_p = (curr_contact_a - prev_contact_a) - (curr_contact_b - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return 0.0;
    }

    // 3. 计算沿滑移切线方向的广义逆质量与所需锁死乘子 Δλ_t
    let tangent = delta_p_tangent / slip_len;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return 0.0;
    }

    let delta_lambda_t = slip_len / w_sum;

    // 4. <-- Ch 07 v2 新增：库仑静摩擦锥判据，仅在预算内才在位置空间锁死！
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

### 逐行拆解 `solve_static_friction` 中最容易看晕的四处细节

这段函数是整章的核心，我们把每一处非直觉的写法拆开揉碎：

1. **`body_a.rot.inv().rotate_vec(r_a)` 再接 `body_a.prev_rot.rotate_vec(local_ra)`**：
   假设圆球半径 $0.5\,\text{m}$，在当前子步结束时转到了 $30^\circ$，底部接触地面，世界力臂 `r_a = (0, -0.5)`。如果不转回局部空间，直接拿 `prev_pos + r_a` 当作子步起点，就等于假装圆球在这一步里根本没转过！先乘 `rot.inv()`（$-30^\circ$）算出球体局部点 `local_ra`，再乘子步开始时的角度 `prev_rot`（比如 $28^\circ$），两者的微小角度差 $2^\circ$ 就会精确转化成水平弧长位移 $0.5 \times \Delta\theta$，分毫不差地捕捉到边缘刮擦！
2. **为什么用 `delta_p - delta_p.dot(normal) * normal` 而不是 `normal.perp()`？**
   用 `.perp()` 取垂直切线时，你总得小心翼翼地区分左转 $90^\circ$ 还是右转 $90^\circ$ 的正负号；而用总位移减去它在法线上的投影（格拉姆-施密特正交投影），**算出来的 `delta_p_tangent` 天然指向刚体 $A$ 相对于刚体 $B$ 滑出去的方向**，而且这套向量写法以后搬到 3D 物理引擎里连一个字符都不用改！
3. **为什么 `body_a.pos -= ...` 是减号，`body_b.pos += ...` 是加号？**
   因为 `delta_p = move_a - move_b`，单位向量 `tangent` 指向的是 **$A$ 相对 $B$ 溜走的方向**。要把溜走的 $A$ 拽回来，当然要给 $A$ 施加反向位移 `-impulse`（同时给力臂施加反向扭矩 `-cross_2d(r_a, impulse)`），而对下方的 $B$ 施加作用与反作用力方向的 `+impulse`！每次增量旋转后顺手调一次 `.normalize()`，还能防止长年累月乘法带来的单位圆模长漂移。
4. **最关键的 `else { 0.0 }`——为什么破锥时不截断成 `max_static_impulse`？**

```admonish warning title="为什么冲破静摩擦锥时必须在位置层直接返回 0.0？"
很多新手会顺手写成 `let clamped = delta_lambda_t.min(max_static_impulse)` 在位置层拉一半，接着到 `solve_velocities` 里又跑一遍动摩擦。

算一笔账就会发现这会把摩擦力**翻倍重算**！因为位置层结束后的下一步就是 `update_velocities`：$\mathbf{v} = (\mathbf{p} - \mathbf{p}_{\text{prev}}) / h$。如果你在位置层已经往回拉了 $\mu_s \lambda_n$，导出的滑行速度就已经被扣掉了 $\mu_s \lambda_n / h$ 对应的冲量；紧接着 `solve_velocities` 再按动摩擦扣掉一次 $\mu_d \lambda_n / h$，木块实际承受的摩擦系数就变成了荒唐的 $\mu_s + \mu_d$！

严格遵循 [Müller 等人（2020）](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)的“全或无”分工：**未破锥时在位置层 100% 钉死（零蠕变），一旦破锥进入滑动，位置层立刻放手返回 `0.0`，全权交给 Step 3 的速度层按 $\mu_d$ 施加精确动摩擦**。
```

不过，如果你现在只跑 `v2` 的 `solve_static_friction`，会立刻看到一个有趣的“半成品”现象：在 $85^\circ$ 峭壁上，木箱终于不再悬空粘死、干脆利落地脱钩下落了；但在中等摩擦的金属坡（比如坡角 $25^\circ$、$\mu_s = 0.25 < \tan 25^\circ \approx 0.466$）上，**木箱一旦冲破静摩擦锥走了 `else { 0.0 }` 分支，滑下山坡的速度竟然跟 $\mu = 0.0$ 的冰面一模一样快**！

原因不言自明：位置层放手之后，滑动途中的持续动摩擦阻尼还没上岗呢。我们马上进入 Step 3 完成第三块拼图！

---

## Step 3：补齐第三块拼图（v3）——速度空间动摩擦 `solve_dynamic_friction` 与求解器接线

当木块冲破静摩擦阈值在斜坡上滑行、或者圆球带着高速砸上地板时，子步穿过 `update_velocities` 来到 `solve_velocities`。此时我们要用动摩擦系数 $\mu_d$ 对切向滑行速度做阻尼。

### 1. 推导并手敲 `solve_dynamic_friction`

两刚体在接触点处的瞬时切向相对速度为：
$$\mathbf{v}_{\text{rel}} = (\mathbf{v}_a + \omega_a \mathbf{r}_a^\perp) - (\mathbf{v}_b + \omega_b \mathbf{r}_b^\perp), \qquad \mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \mathbf{n})\,\mathbf{n}$$

注意单位换算：位置求解器算出的 $\lambda_n = F_n h^2$ 是位置乘子（$\text{N}\cdot\text{s}^2$），而速度冲量 $j_n = F_n h$ 的单位是 $\text{N}\cdot\text{s}$，所以**法向速度冲量等于 $j_n = \frac{\lambda_n}{h}$**！库仑动摩擦允许的最大速度冲量上限是 $\mu_d \frac{\lambda_n}{h}$，而把当前切向滑行彻底刹停所需的冲量是 $\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}$。摩擦力绝不能把向右滑的箱子反推向左方，因此取两者的较小值：
$$j_t = \min\!\left(\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}, \; \mu_d \frac{\lambda_n}{h}\right)$$

把这段逻辑追加到 `src/friction.rs` 文件末尾：

**📄 文件：`my_xpbd/src/friction.rs`（在文件末尾追加 `FrictionBodyVel` 与 `solve_dynamic_friction`）**
<!-- @step file="src/friction.rs" action="append" check="compile" -->
```rust
/// 传入速度级动摩擦求解器的单个刚体速度状态切片。
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyVel {
    pub vel: Vec2,
    pub ang_vel: f32,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

#[inline]
#[allow(clippy::too_many_arguments)]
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

盯住最后两行 `ang_vel` 更新：当一颗原本不转（$\omega_a = 0$）的圆球向右滑过地板时，`r_a = (0, -r)`，`tangent = (1, 0)`，叉积 `cross_2d(r_a, impulse) = r * jt > 0`；于是 `body_a.ang_vel -= ...` 立刻给圆球注入负向（顺时针）角速度！球一边减速一边越转越快，直到 `contact_velocity` 算出的底部边缘滑移速率 `vt_speed` 降为零，圆球顺滑进入纯滚动！

### 2. 升级 `SolvedContact` 并把静/动摩擦接入 `src/solver.rs`

现在打开 `src/solver.rs` 完成全套求解器接线：
1. 在文件顶部导入 `serde::{Deserialize, Serialize}` 与 `crate::friction::{ ... }`，并删掉原先留在 `src/solver.rs` 里的三处重复辅助函数（已统一移入 `src/friction.rs`）；
2. 给第 6 章的 `SolvedContact` 补上保存法向与切向位置乘子的 `normal_lambda` 与 `tangent_lambda` 字段；
3. 在 `solve_positions` 中按法向载荷权重算出接触质心锚点 `weighted_lra` / `weighted_lrb`（这样平放的对称木箱两个底角受力相等时，静摩擦作用在正中心，绝不会歪斜偏转！），调用 `solve_static_friction` 并把每个接触点的 `normal_lambda` 存入 `SolvedContact`；
4. 在 `solve_velocities` 中先用 `total_ln` 与载荷加权质心调用 `solve_dynamic_friction` 刹减切向滑速，再做法向弹性恢复（`Restitution`）。

按顺序在 `src/solver.rs` 中完成以下更新（未改动的第 5 章法向投影与弹性恢复代码已折叠，点击右上角 `👁️` 可展开完整函数）：

**📄 文件：`my_xpbd/src/solver.rs`（在顶部第 1 行 `use bevy::...` 下方插入 `serde` 导入）**
<!-- @step file="src/solver.rs" action="insert_after" anchor="use bevy::" -->
```rust
use serde::{Deserialize, Serialize};
```

**📄 文件：`my_xpbd/src/solver.rs`（替换顶部 `use crate::{ ... };` 导入列表，引入 `friction` 模块）**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Friction, Gravity, Mass, MomentOfInertia,
        PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution,
        StaticBody, SubstepCount, SubstepDt, Vel,
    },
    friction::{
        FrictionBodyPos, FrictionBodyVel, contact_velocity, cross_2d, generalized_inverse_mass,
        solve_dynamic_friction, solve_static_friction,
    },
    rotation::{PrevRot, Rot},
};
```

顺手从 `my_xpbd/src/solver.rs` 顶部删掉已移入 `src/friction.rs` 的 `cross_2d`、`contact_velocity` 与 `generalized_inverse_mass` 三处旧函数定义：
<!-- @step file="src/solver.rs" action="delete_item" item="fn cross_2d" -->
<!-- @step file="src/solver.rs" action="delete_item" item="fn contact_velocity" -->
<!-- @step file="src/solver.rs" action="delete_item" item="fn generalized_inverse_mass" -->

**📄 文件：`my_xpbd/src/solver.rs`（升级 `pub struct SolvedContact`，新增 `normal_lambda` 与 `tangent_lambda`）**
<!-- @step file="src/solver.rs" action="replace_item" item="struct SolvedContact" -->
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
    pub normal_lambda: f32,   // <-- Ch 07 新增：把之前随手丢弃的法向位置冲量存下来！
    pub tangent_lambda: f32,  // <-- Ch 07 新增：记录已消耗的切向静摩擦乘子
}
```

**📄 文件：`my_xpbd/src/solver.rs`（替换 `pub fn solve_positions`，接入载荷加权质心静摩擦）**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        // ...（在刚体查询元组中加入 Option<&PrevPos>, Option<&PrevRot>, Option<&Friction>，点击 👁️ 展开）...
#         &mut Pos,
#         Option<&PrevPos>,
#         Option<&mut Rot>,
#         Option<&PrevRot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Friction>,
#         Option<&StaticBody>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        // ...（窄相碰撞检测与逆质量检查保持不变，点击 👁️ 展开）...
#         if entity_a == entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
#             continue;
#         };
#         let Some(shape_a) = Collider::resolve(a.8, a.9, a.10) else {
#             continue;
#         };
#         let Some(shape_b) = Collider::resolve(b.8, b.9, b.10) else {
#             continue;
#         };
#
#         let rot_a_val = a.2.as_deref().copied().unwrap_or(Rot::ZERO);
#         let rot_b_val = b.2.as_deref().copied().unwrap_or(Rot::ZERO);
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.7, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.7, b.4, b.5, b.2.is_some());
#         if inv_mass_a + inv_mass_b <= 0.0 {
#             continue;
#         }
#
#         let Some(manifold) =
#             collide_shapes(a.0.0, rot_a_val, shape_a, b.0.0, rot_b_val, shape_b)
#         else {
#             continue;
#         };
#
        let normal = manifold.normal;
        let combined_friction = Friction::combine(
            a.6.copied().unwrap_or_default(),
            b.6.copied().unwrap_or_default(),
        );

#         let pt_count = manifold.points.len();
#         let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
#         for cp in &manifold.points {
#             let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
#             let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
#             local_anchors.push((
#                 rot_a_val.inv().rotate_vec(surface_ra),
#                 rot_b_val.inv().rotate_vec(surface_rb),
#                 cp.penetration,
#             ));
#         }
#
#         let mut f_body_a = FrictionBodyPos {
#             pos: a.0.0,
#             prev_pos: a.1.map_or(a.0.0, |p| p.0),
#             rot: rot_a_val,
#             prev_rot: a.3.map_or(rot_a_val, |r| r.0),
#             inv_mass: inv_mass_a,
#             inv_inertia: inv_inertia_a,
#         };
#         let mut f_body_b = FrictionBodyPos {
#             pos: b.0.0,
#             prev_pos: b.1.map_or(b.0.0, |p| p.0),
#             rot: rot_b_val,
#             prev_rot: b.3.map_or(rot_b_val, |r| r.0),
#             inv_mass: inv_mass_b,
#             inv_inertia: inv_inertia_b,
#         };
#
#         let mut point_normal_lambdas = vec![0.0f32; pt_count];
#         let mut point_tangent_lambdas = vec![0.0f32; pt_count];
#         let mut total_normal_lambda = 0.0f32;
#         let mut total_tangent_lambda = 0.0f32;
#
#         let micro_passes = if combined_friction.static_coeff > 0.0 || pt_count > 1 {
#             4
#         } else {
#             1
#         };
#
        for _ in 0..micro_passes {
            // ...（第 5 章 Catto 双点/单点法向穿透投影保持不变，累计出 point_normal_lambdas 与 total_normal_lambda）...
#             if pt_count == 2 {
#                 let (lra0, lrb0, _) = local_anchors[0];
#                 let (lra1, lrb1, _) = local_anchors[1];
#                 let ra0 = f_body_a.rot.rotate_vec(lra0);
#                 let rb0 = f_body_b.rot.rotate_vec(lrb0);
#                 let ra1 = f_body_a.rot.rotate_vec(lra1);
#                 let rb1 = f_body_b.rot.rotate_vec(lrb1);
#
#                 let d0 = ((f_body_a.pos + ra0) - (f_body_b.pos + rb0)).dot(normal);
#                 let d1 = ((f_body_a.pos + ra1) - (f_body_b.pos + rb1)).dot(normal);
#
#                 let rn_a0 = cross_2d(ra0, normal);
#                 let rn_b0 = cross_2d(rb0, normal);
#                 let rn_a1 = cross_2d(ra1, normal);
#                 let rn_b1 = cross_2d(rb1, normal);
#
#                 let k00 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a0 * rn_a0
#                     + inv_inertia_b * rn_b0 * rn_b0;
#                 let k11 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a1 * rn_a1
#                     + inv_inertia_b * rn_b1 * rn_b1;
#                 let k01 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a0 * rn_a1
#                     + inv_inertia_b * rn_b0 * rn_b1;
#
#                 let det = k00 * k11 - k01 * k01;
#                 let mut dl0 = 0.0f32;
#                 let mut dl1 = 0.0f32;
#                 let mut solved_block = false;
#
#                 if d0 > 0.0 && d1 > 0.0 && det > 1e-10 {
#                     let cand0 = (k11 * d0 - k01 * d1) / det;
#                     let cand1 = (k00 * d1 - k01 * d0) / det;
#                     if cand0 >= 0.0 && cand1 >= 0.0 {
#                         dl0 = cand0;
#                         dl1 = cand1;
#                         solved_block = true;
#                     }
#                 }
#                 if !solved_block {
#                     if d0 >= d1 && d0 > 0.0 && k00 > 1e-12 {
#                         dl0 = d0 / k00;
#                     } else if d1 > 0.0 && k11 > 1e-12 {
#                         dl1 = d1 / k11;
#                     }
#                 }
#
#                 let dl_sum = dl0 + dl1;
#                 if dl_sum > 0.0 {
#                     let imp0 = dl0 * normal;
#                     let imp1 = dl1 * normal;
#                     let imp_total = imp0 + imp1;
#
#                     f_body_a.pos -= inv_mass_a * imp_total;
#                     f_body_b.pos += inv_mass_b * imp_total;
#
#                     if inv_inertia_a > 0.0 {
#                         let dtheta_a =
#                             -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                         f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
#                     }
#                     if inv_inertia_b > 0.0 {
#                         let dtheta_b =
#                             inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#                         f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
#                     }
#
#                     point_normal_lambdas[0] += dl0;
#                     point_normal_lambdas[1] += dl1;
#                     total_normal_lambda += dl_sum;
#                 }
#             } else if pt_count == 1 {
#                 let (local_ra, local_rb, _) = local_anchors[0];
#                 let curr_ra = f_body_a.rot.rotate_vec(local_ra);
#                 let curr_rb = f_body_b.rot.rotate_vec(local_rb);
#                 let depth = ((f_body_a.pos + curr_ra) - (f_body_b.pos + curr_rb)).dot(normal);
#                 if depth > 0.0 {
#                     let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
#                     let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
#                     let denom = w_a + w_b;
#                     if denom > 1e-12 {
#                         let dl = depth / denom;
#                         let impulse = dl * normal;
#                         f_body_a.pos -= inv_mass_a * impulse;
#                         f_body_b.pos += inv_mass_b * impulse;
#                         if inv_inertia_a > 0.0 {
#                             let dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);
#                             f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
#                         }
#                         if inv_inertia_b > 0.0 {
#                             let dtheta_b = inv_inertia_b * cross_2d(curr_rb, impulse);
#                             f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
#                         }
#                         point_normal_lambdas[0] += dl;
#                         total_normal_lambda += dl;
#                     }
#                 }
#             }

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
#                     if applied > 0.0 {
#                         for (idx, ln) in point_normal_lambdas.iter().copied().enumerate() {
#                             point_tangent_lambdas[idx] += applied * (ln / total_normal_lambda);
#                         }
#                         total_tangent_lambda += applied;
#                     }
                }
            }
        }

#         if total_normal_lambda <= 0.0 {
#             continue;
#         }
#
#         for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
#             if point_normal_lambdas[idx] <= 0.0 {
#                 continue;
#             }
#             let r_a_final = f_body_a.rot.rotate_vec(local_ra);
#             let r_b_final = f_body_b.rot.rotate_vec(local_rb);
#             let world_pt = 0.5 * ((f_body_a.pos + r_a_final) + (f_body_b.pos + r_b_final));

            contacts.0.push(SolvedContact {
                entity_a,
                entity_b,
                point: world_pt,
                r_a: r_a_final,
                r_b: r_b_final,
                normal,
                penetration: init_depth,
                normal_lambda: point_normal_lambdas[idx],
                tangent_lambda: point_tangent_lambdas[idx],
            });
        }
#
#         a.0.0 = f_body_a.pos;
#         b.0.0 = f_body_b.pos;
#         if let Some(ref mut rot_a_comp) = a.2 {
#             **rot_a_comp = f_body_a.rot;
#         }
#         if let Some(ref mut rot_b_comp) = b.2 {
#             **rot_b_comp = f_body_b.rot;
#         }
    }
}
```

**📄 文件：`my_xpbd/src/solver.rs`（替换 `pub fn solve_velocities`，在法向弹性恢复前接入速度级动摩擦）**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_velocities" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    mut bodies: Query<(
        // ...（刚体速度查询元组新增 Option<&Friction>，点击 👁️ 展开）...
#         Option<&mut Vel>,
#         Option<&PreSolveVel>,
#         Option<&mut AngVel>,
#         Option<&PreSolveAngVel>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Restitution>,
#         Option<&Friction>,
#         Option<&StaticBody>,
    )>,
) {
    // ...（接触对配对与速度/历史速度解包保持不变，点击 👁️ 展开）...
#     let h = sub_dt.0;
#     if h <= 0.0 {
#         return;
#     }
#     let bounce_threshold = 2.0 * gravity.0.length() * h;
#
#     let mut ci = 0usize;
#     while ci < contacts.0.len() {
#         let first = contacts.0[ci];
#         let second = contacts.0.get(ci + 1).copied().filter(|c2| {
#             c2.entity_a == first.entity_a
#                 && c2.entity_b == first.entity_b
#                 && (c2.normal - first.normal).length_squared() < 1e-6
#         });
#         ci += if second.is_some() { 2 } else { 1 };
#
#         if first.entity_a == first.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([first.entity_a, first.entity_b]) else {
#             continue;
#         };
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.8, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.8, b.4, b.5, b.2.is_some());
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

        let (total_ln, centroid_ra, centroid_rb) = if let Some(c2) = second {
            let sum_ln = (first.normal_lambda + c2.normal_lambda).max(1e-12);
            let w1 = first.normal_lambda / sum_ln;
            let w2 = c2.normal_lambda / sum_ln;
            (
                first.normal_lambda + c2.normal_lambda,
                first.r_a * w1 + c2.r_a * w2,
                first.r_b * w1 + c2.r_b * w2,
            )
        } else {
            (first.normal_lambda, first.r_a, first.r_b)
        };

        let combined_friction = Friction::combine(
            a.7.copied().unwrap_or_default(),
            b.7.copied().unwrap_or_default(),
        );
        if combined_friction.dynamic_coeff > 0.0 {
            let mut f_a = FrictionBodyVel {
                vel: vel_a,
                ang_vel: ang_vel_a,
                inv_mass: inv_mass_a,
                inv_inertia: inv_inertia_a,
            };
            let mut f_b = FrictionBodyVel {
                vel: vel_b,
                ang_vel: ang_vel_b,
                inv_mass: inv_mass_b,
                inv_inertia: inv_inertia_b,
            };
            solve_dynamic_friction(
                &mut f_a,
                &mut f_b,
                centroid_ra,
                centroid_rb,
                n,
                combined_friction.dynamic_coeff,
                total_ln,
                h,
            );
            vel_a = f_a.vel;
            ang_vel_a = f_a.ang_vel;
            vel_b = f_b.vel;
            ang_vel_b = f_b.ang_vel;
        }

        // ...（紧接着执行第 5 章原有的法向 Restitution 弹性恢复并写回速度，点击 👁️ 展开）...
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
#
#         if let Some(c2) = second {
#             let (ra0, rb0, ra1, rb1) = (first.r_a, first.r_b, c2.r_a, c2.r_b);
#             let dvn0 = compute_target_dvn(ra0, rb0, vel_a, ang_vel_a, vel_b, ang_vel_b);
#             let dvn1 = compute_target_dvn(ra1, rb1, vel_a, ang_vel_a, vel_b, ang_vel_b);
#
#             let (rn_a0, rn_b0) = (cross_2d(ra0, n), cross_2d(rb0, n));
#             let (rn_a1, rn_b1) = (cross_2d(ra1, n), cross_2d(rb1, n));
#
#             let k00 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a0 * rn_a0
#                 + inv_inertia_b * rn_b0 * rn_b0;
#             let k11 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a1 * rn_a1
#                 + inv_inertia_b * rn_b1 * rn_b1;
#             let k01 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a0 * rn_a1
#                 + inv_inertia_b * rn_b0 * rn_b1;
#
#             let det = k00 * k11 - k01 * k01;
#             let (mut j0, mut j1, mut solved_block) = (0.0f32, 0.0f32, false);
#
#             if dvn0 < 0.0 && dvn1 < 0.0 && det > 1e-10 {
#                 let cand0 = (k11 * dvn0 - k01 * dvn1) / det;
#                 let cand1 = (k00 * dvn1 - k01 * dvn0) / det;
#                 if cand0 <= 0.0 && cand1 <= 0.0 {
#                     j0 = cand0;
#                     j1 = cand1;
#                     solved_block = true;
#                 }
#             }
#             if !solved_block {
#                 if dvn0 <= dvn1 && dvn0 < 0.0 && k00 > 1e-12 {
#                     j0 = dvn0 / k00;
#                 } else if dvn1 < 0.0 && k11 > 1e-12 {
#                     j1 = dvn1 / k11;
#                 }
#             }
#
#             if j0 < 0.0 || j1 < 0.0 {
#                 let (imp0, imp1) = (j0 * n, j1 * n);
#                 let imp_total = imp0 + imp1;
#                 vel_a += inv_mass_a * imp_total;
#                 vel_b -= inv_mass_b * imp_total;
#                 ang_vel_a += inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                 ang_vel_b -= inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#             }
#         } else {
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
#         }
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
#     }
}
```

### 3. 同步构建器与快照支持（`src/builders.rs` & `src/debug.rs`）

核心摩擦求解器已经全部编译跑通！为了在下一节的三坡道对比实验室里直接用 `.friction_coeff(mu)` 链式设置坡面材质，并让 `K` / `L` 快照完整保留每个刚体的摩擦系数，我们顺手把 `Friction` 同步进 `src/builders.rs` 与 `src/debug.rs`：

````admonish note title="同步更新 src/builders.rs 与 src/debug.rs 支持 Friction（重复样板已折叠）"
打开 `src/builders.rs`，为各 Bundle 与 Builder 补上 `friction: Friction` 字段以及 `.friction(...)` / `.friction_coeff(mu)` 链式设置方法（下面以 `StaticBoxBuilder` 为代表展示新增方法，点击 `👁️` 可展开完整文件）：

**📄 文件：`my_xpbd/src/builders.rs`（加入 `Friction` 字段与 `.friction_coeff(mu)` 链式方法）**
<!-- @step file="src/builders.rs" action="write" -->
```rust
use std::f32::consts::PI;

use bevy::prelude::*;

use crate::{
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, DEFAULT_SUB_DT, DynamicBody, Friction, Mass,
        MomentOfInertia, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution, StaticBody, Vel,
    },
    rotation::{PrevRot, Rot},
};

// ...（ParticleBundle、DynamicBoxBundle、StaticBoxBundle 与两个动态 Builder 同样加入 friction 字段与方法，点击右上角 👁️ 展开全部 436 行）...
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
#     pub friction: Friction,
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
#             friction: Friction::default(),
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
# #[derive(Bundle, Debug, Clone)]
# pub struct DynamicBoxBundle {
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
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub aabb: Aabb,
# }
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
#             friction: Friction::default(),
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
#     pub friction: Friction,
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
#     friction: Friction,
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
#             friction: Friction::default(),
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
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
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
#             friction: self.friction,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# #[derive(Debug, Clone)]
# pub struct DynamicBoxBuilder {
#     size: Vec2,
#     pos: Vec2,
#     rot: Rot,
#     vel: Vec2,
#     ang_vel: f32,
#     density: f32,
#     explicit_mass: Option<f32>,
#     explicit_inertia: Option<MomentOfInertia>,
#     restitution: Restitution,
#     friction: Friction,
# }
#
# impl Default for DynamicBoxBuilder {
#     fn default() -> Self {
#         Self::new(Vec2::ONE)
#     }
# }
#
# impl DynamicBoxBuilder {
#     pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             vel: Vec2::ZERO,
#             ang_vel: 0.0,
#             density: 1.0,
#             explicit_mass: None,
#             explicit_inertia: None,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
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
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
#     pub fn build(self) -> DynamicBoxBundle {
#         let mass_val = self
#             .explicit_mass
#             .unwrap_or(self.size.x * self.size.y * self.density);
#         let inertia = self
#             .explicit_inertia
#             .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
#         let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
#         let prev_rot = self
#             .rot
#             .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
#             .normalize();
#
#         DynamicBoxBundle {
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
#             collider: BoxCollider::from_size(self.size),
#             restitution: self.restitution,
#             friction: self.friction,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# #[derive(Debug, Clone)]
pub struct StaticBoxBuilder {
    size: Vec2,
    pos: Vec2,
    rot: Rot,
    restitution: Restitution,
    friction: Friction,
}

impl StaticBoxBuilder {
    pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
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
    pub fn friction(mut self, friction: Friction) -> Self {
        self.friction = friction;
        self
    }

    pub fn friction_coeff(mut self, mu: f32) -> Self {
        self.friction = Friction::coefficient(mu);
        self
    }

    pub fn build(self) -> StaticBoxBundle {
        StaticBoxBundle {
            marker: StaticBody,
            pos: Pos(self.pos),
            rot: self.rot,
            collider: BoxCollider::from_size(self.size),
            restitution: self.restitution,
            friction: self.friction,
            aabb: Aabb::default(),
        }
    }
}
```

再打开第 6 章的 `src/debug.rs`，在顶部导入 `Friction`，并把 `friction` 加入 `BodySnapshot`、`PhysicsSnapshot` 的存取逻辑与鼠标弹弓默认参数：

**📄 文件：`my_xpbd/src/debug.rs`（在顶部 `use crate::{ ... };` 中导入 `Friction`）**
<!-- @step file="src/debug.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    builders::{DynamicBoxBuilder, DynamicCircleBuilder},
    collision::update_aabbs,
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Collider, DynamicBody, Friction, Gravity, Mass,
        MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        Restitution, StaticBody, SubstepCount, Vel,
    },
    integrator::sync_transforms,
    rotation::{PrevRot, Rot},
    solver::Contacts,
};
```

**📄 文件：`my_xpbd/src/debug.rs`（更新 `pub struct BodySnapshot`，新增第 15 个字段 `pub friction: Friction`）**
<!-- @step file="src/debug.rs" action="replace_item" item="struct BodySnapshot" -->
```rust
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodySnapshot {
    pub is_static: bool,
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub vel: Vec2,
    pub pre_solve_vel: Vec2,
    pub ang_vel: f32,
    pub pre_solve_ang_vel: f32,
    pub mass: f32,
    pub inertia: f32,
    pub restitution: f32,
    pub friction: Friction,
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}
```

**📄 文件：`my_xpbd/src/debug.rs`（更新 `impl PhysicsSnapshot` 以捕获与还原 `friction`）**
<!-- @step file="src/debug.rs" action="replace_item" item="impl PhysicsSnapshot" -->
```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
        // ...（第 6 章已有的刚体位置/速度/质量读取保持不变，点击 👁️ 展开）...
#         let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
#         let substeps = world
#             .get_resource::<SubstepCount>()
#             .copied()
#             .unwrap_or_default()
#             .0;
#
#         let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
#         let raw_entities: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, With<Pos>>();
#             q.iter(world).collect()
#         };
#
#         for entity in raw_entities {
#             let col = world.get::<Collider>(entity);
#             let circle = world.get::<CircleCollider>(entity);
#             let rbox = world.get::<BoxCollider>(entity);
#             let Some(collider) = Collider::resolve(col, circle, rbox) else {
#                 continue;
#             };
#
#             let pos = world.get::<Pos>(entity).copied().unwrap_or_default().0;
#             let prev_pos = world.get::<PrevPos>(entity).map_or(pos, |p| p.0);
#             let rot = world.get::<Rot>(entity).copied().unwrap_or(Rot::ZERO);
#             let prev_rot = world.get::<PrevRot>(entity).map_or(rot, |r| r.0);
#             let vel = world.get::<Vel>(entity).map_or(Vec2::ZERO, |v| v.0);
#             let pre_solve_vel = world.get::<PreSolveVel>(entity).map_or(vel, |v| v.0);
#             let ang_vel = world.get::<AngVel>(entity).map_or(0.0, |w| w.0);
#             let pre_solve_ang_vel = world.get::<PreSolveAngVel>(entity).map_or(ang_vel, |w| w.0);
#             let mass_opt = world.get::<Mass>(entity).copied();
#             let is_static =
#                 world.get::<StaticBody>(entity).is_some() || mass_opt.is_none_or(|m| m.inv() == 0.0);
#             let mass = mass_opt.map_or(0.0, |m| m.0);
#             let inertia = world.get::<MomentOfInertia>(entity).map_or(0.0, |i| i.0);
#             let restitution = world
#                 .get::<Restitution>(entity)
#                 .copied()
#                 .unwrap_or_default()
#                 .0;
            let friction = world
                .get::<Friction>(entity)
                .copied()
                .unwrap_or_default();

#             let color_rgba = world
#                 .get::<MeshMaterial2d<ColorMaterial>>(entity)
#                 .and_then(|mat_handle| {
#                     world
#                         .get_resource::<Assets<ColorMaterial>>()
#                         .and_then(|assets| assets.get(&mat_handle.0))
#                         .map(|mat| mat.color.to_srgba().to_f32_array())
#                 });
#
            entity_list.push((
                entity,
                BodySnapshot {
#                     is_static,
#                     pos,
#                     prev_pos,
#                     rot,
#                     prev_rot,
#                     vel,
#                     pre_solve_vel,
#                     ang_vel,
#                     pre_solve_ang_vel,
#                     mass,
#                     inertia,
#                     restitution,
                    friction,
#                     collider,
#                     color_rgba,
#                 },
#             ));
#         }
#
#         entity_list.sort_by_key(|(e, _)| e.to_bits());
#
#         Self {
#             gravity,
#             substeps,
#             bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
#         }
    }

    pub fn restore(&self, world: &mut World) {
        // ...（清空旧实体后，在重生静态/动态刚体时一并插回 b.friction，点击 👁️ 展开）...
#         world.insert_resource(Gravity(self.gravity));
#         world.insert_resource(SubstepCount(self.substeps.max(1)));
#         if let Some(mut contacts) = world.get_resource_mut::<Contacts>() {
#             contacts.0.clear();
#         }
#
#         let to_despawn: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, Or<(
#                 With<Pos>,
#                 With<CircleCollider>,
#                 With<BoxCollider>,
#                 With<Collider>,
#             )>>();
#             q.iter(world).collect()
#         };
#         for entity in to_despawn {
#             let _ = world.despawn(entity);
#         }
#
#         let has_render_assets = world.contains_resource::<Assets<Mesh>>()
#             && world.contains_resource::<Assets<ColorMaterial>>();
#
#         for b in &self.bodies {
#             let mut entity_mut = if b.is_static {
                world.spawn((
                    StaticBody,
                    Pos(b.pos),
                    b.rot,
                    Restitution(b.restitution),
                    b.friction,
#                     Aabb::default(),
#                     Transform {
#                         translation: b.pos.extend(0.0),
#                         rotation: Quat::from(b.rot),
#                         ..default()
#                     },
#                 ))
#             } else {
#                 world.spawn((
#                     (
#                         DynamicBody,
#                         Pos(b.pos),
#                         PrevPos(b.prev_pos),
#                         b.rot,
#                         PrevRot(b.prev_rot),
#                         Vel(b.vel),
#                         PreSolveVel(b.pre_solve_vel),
#                     ),
#                     (
                        AngVel(b.ang_vel),
                        PreSolveAngVel(b.pre_solve_ang_vel),
                        Mass(b.mass),
                        MomentOfInertia(b.inertia),
                        Restitution(b.restitution),
                        b.friction,
#                         Aabb::default(),
#                         Transform {
#                             translation: b.pos.extend(0.0),
#                             rotation: Quat::from(b.rot),
#                             ..default()
#                         },
#                     ),
#                 ))
#             };
#
#             match b.collider {
#                 Collider::Circle { radius } => {
#                     entity_mut.insert(CircleCollider::new(radius));
#                 }
#                 Collider::Box { size } => {
#                     entity_mut.insert(BoxCollider::from_size(size));
#                 }
#             }
#
#             let entity = entity_mut.id();
#
#             if has_render_assets {
#                 let rgba = b.color_rgba.unwrap_or(if b.is_static {
#                     [0.28, 0.33, 0.42, 1.0]
#                 } else {
#                     [0.22, 0.74, 0.97, 1.0]
#                 });
#                 let mesh_handle = {
#                     let mut meshes = world.resource_mut::<Assets<Mesh>>();
#                     match b.collider {
#                         Collider::Circle { radius } => meshes.add(Circle::new(radius)),
#                         Collider::Box { size } => meshes.add(Rectangle::new(size.x, size.y)),
#                     }
#                 };
#                 let mat_handle = {
#                     let mut mats = world.resource_mut::<Assets<ColorMaterial>>();
#                     mats.add(Color::srgba(rgba[0], rgba[1], rgba[2], rgba[3]))
#                 };
#                 world
#                     .entity_mut(entity)
#                     .insert((Mesh2d(mesh_handle), MeshMaterial2d(mat_handle)));
#             }
#         }
#
#         let _ = world.run_system_cached(update_aabbs);
#         let _ = world.run_system_cached(sync_transforms);
#     }
#
#     pub fn to_json(&self) -> Result<String, serde_json::Error> {
#         serde_json::to_string_pretty(self)
#     }
#
#     pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
#         serde_json::from_str(json)
#     }
#
#     pub fn save_to_file(&self, path: impl AsRef<Path>) -> std::io::Result<()> {
#         let json = self
#             .to_json()
#             .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
#         std::fs::write(path, json)
#     }
#
#     pub fn load_from_file(path: impl AsRef<Path>) -> std::io::Result<Self> {
#         let json = std::fs::read_to_string(path)?;
#         Self::from_json(&json)
#             .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))
#     }
}
```

**📄 文件：`my_xpbd/src/debug.rs`（更新 `fn debug_mouse_slingshot`，为弹射物附带默认摩擦系数）**
<!-- @step file="src/debug.rs" action="replace_item" item="fn debug_mouse_slingshot" check="compile" -->
```rust
# #[allow(clippy::too_many_arguments)]
fn debug_mouse_slingshot(
    // ...（相机坐标转换与拖拽起点记录保持不变，仅在生成弹射物时附上默认摩擦系数，点击 👁️ 展开）...
#     mut commands: Commands,
#     config: Res<DebugGizmoConfig>,
#     mouse: Option<Res<ButtonInput<MouseButton>>>,
#     windows: Query<&Window>,
#     cameras: Query<(&Camera, &GlobalTransform)>,
#     mut meshes: Option<ResMut<Assets<Mesh>>>,
#     mut materials: Option<ResMut<Assets<ColorMaterial>>>,
#     mut slingshot: ResMut<SlingshotState>,
# ) {
#     if !config.enable_mouse_spawn {
#         return;
#     }
#     let (Some(mouse), Some(meshes), Some(materials)) = (mouse, meshes.as_mut(), materials.as_mut())
#     else {
#         return;
#     };
#     let (Ok(window), Ok((camera, cam_transform))) = (windows.single(), cameras.single()) else {
#         return;
#     };
#
#     let world_pos = window
#         .cursor_position()
#         .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
#     slingshot.cursor_world = world_pos;
#
#     let Some(pos) = world_pos else {
#         return;
#     };
#
#     if mouse.just_pressed(MouseButton::Left) {
#         slingshot.left_drag_start = Some(pos);
#     }
#     if mouse.just_released(MouseButton::Left)
#         && let Some(start) = slingshot.left_drag_start.take()
#     {
#         let launch_vel = (start - pos) * 3.5;
#         let radius = 0.35;
#         commands.spawn((
#             Mesh2d(meshes.add(Circle::new(radius))),
#             MeshMaterial2d(materials.add(Color::srgb(0.25, 0.82, 0.96))),
#             Transform::from_translation(start.extend(0.0)),
            DynamicCircleBuilder::new(radius)
                .pos(start)
                .vel(launch_vel)
                .restitution(0.55)
                .friction_coeff(0.45)
                .build(),
        ));
    }
#
#     if mouse.just_pressed(MouseButton::Right) {
#         slingshot.right_drag_start = Some(pos);
#     }
#     if mouse.just_released(MouseButton::Right)
#         && let Some(start) = slingshot.right_drag_start.take()
#     {
#         let launch_vel = (start - pos) * 3.5;
#         let size = Vec2::new(0.75, 0.55);
#         commands.spawn((
#             Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
#             MeshMaterial2d(materials.add(Color::srgb(0.98, 0.62, 0.24))),
#             Transform::from_translation(start.extend(0.0)),
            DynamicBoxBuilder::new(size)
                .pos(start)
                .rot(Rot::from_degrees(18.0))
                .vel(launch_vel)
                .ang_vel(1.5)
                .restitution(0.35)
                .friction_coeff(0.5)
                .build(),
        ));
    }
}
```
````

整个子步的两阶段摩擦协作流程一目了然：

```mermaid
flowchart TB
    subgraph PosStage["① 位置空间阶段 (integrate -> solve_positions)"]
        direction LR
        A["integrate<br/>存 PrevPos / PrevRot"] --> B["法向求解 λ_n<br/>与力臂 r_a, r_b"]
        B --> D["还原物质点滑移<br/>切向分量 Δp_t"]
        D --> E{"Δλ_t <= μ_s λ_n?"}
        E -- "是" --> F["位置层回拉 Pos/Rot<br/>(零蠕变静摩擦)"]
        E -- "否" --> G["位置层返回 0.0<br/>(避免重复扣减)"]
    end
    subgraph VelStage["② 速度空间阶段 (update_velocities -> solve_velocities)"]
        direction LR
        H["update_velocities<br/>位移转角差导速度"] --> I["求接触点<br/>切向速度 v_t"]
        I --> J["截断动摩擦冲量<br/>min(|v_t|/w_t, μ_d λ_n/h)"]
        J --> K["法向弹性恢复<br/>Restitution"]
    end
    PosStage --> VelStage
```

---

### 手算数值追踪：$30^\circ$ 斜坡上的 $2\,\text{kg}$ 滑块 vs $2\,\text{kg}$ 滚球

把真实数字代进我们刚敲的代码跑一个子步（$h = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}$，$h^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$），亲眼验证代码算出的每一个小数位：

![30° 斜坡上的平底滑块 vs 滚动实心球冲量对比](images/svg/ch07-inclined-ramp-block-vs-ball.svg)

设静态斜坡倾角 $\theta = 30^\circ$（$\sin 30^\circ = 0.5, \cos 30^\circ \approx 0.866025, \tan 30^\circ \approx 0.577350$），外法线 $\mathbf{n} = (-0.5, 0.866025)$，沿坡向下切线 $\mathbf{t}_{\text{down}} = (-0.866025, -0.5)$，重力 $\mathbf{g} = (0, -9.81)\,\text{m/s}^2$：

1. **$2\,\text{kg}$ 平底木块（$w = 0.5\,\text{kg}^{-1}$，从静止释放）**：
   - `integrate` 重力下落 $\Delta \mathbf{p}_{\text{grav}} = (0, -9.81 h^2) = (0, -1.89236 \times 10^{-5})\,\text{m}$；
   - 法向刺入深度 $d = 9.81 \cos 30^\circ h^2 \approx 1.63883 \times 10^{-5}\,\text{m}$，解出法向乘子 $\lambda_n = \frac{d}{0.5} \approx 3.27767 \times 10^{-5}\,\text{kg}\cdot\text{m}$；
   - 沿坡向下切向滑移 $s = 9.81 \sin 30^\circ h^2 \approx 9.46181 \times 10^{-6}\,\text{m}$，完全锁死所需乘子 $\Delta \lambda_t = \frac{s}{0.5} \approx 1.89236 \times 10^{-5}\,\text{kg}\cdot\text{m}$。两者比值 $\frac{\Delta \lambda_t}{\lambda_n} = 0.577350 = \tan 30^\circ$！
   - **当 $\mu_s = 0.7 > \tan 30^\circ$**：预算 $\mu_s \lambda_n \approx 2.29437 \times 10^{-5} \ge \Delta \lambda_t$，`solve_static_friction` 原地拉回，导出速度严格为 `0.000000 m/s`！
   - **当 $\mu_s = \mu_d = 0.3 < \tan 30^\circ$**：位置层破锥返回 `0.0`，`update_velocities` 算出下滑初速 $v_t = s / h = 6.81250 \times 10^{-3}\,\text{m/s}$；随后 `solve_dynamic_friction` 算出法向速度冲量 $j_n = \lambda_n / h \approx 2.35992 \times 10^{-2}\,\text{N}\cdot\text{s}$，截断冲量 $j_t = 0.3 j_n \approx 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$，扣减后速度 $v_{t,\text{after}} = 3.27262 \times 10^{-3}\,\text{m/s}$，对应加速度 $a_{\text{eff}} = v_{t,\text{after}} / h = \mathbf{2.3563\,\text{m/s}^2}$——与牛顿解析解 $g(\sin 30^\circ - 0.3\cos 30^\circ) = 2.3563\,\text{m/s}^2$ 四位小数全等！
2. **换成同质量 $2\,\text{kg}$、半径 $r = 0.5\,\text{m}$ 的实心圆球（放在同一个 $\mu_s = 0.3$ 斜坡上！）**：
   - 圆盘转动惯量 $I = \frac{1}{2} m r^2 = 0.25\,\text{kg}\cdot\text{m}^2$（$I^{-1} = 4.0$），接触力臂叉积 $|\mathbf{r}_1 \times \mathbf{t}_{\text{down}}| = 0.5\,\text{m}$；
   - 切向广义逆质量暴涨 3 倍：$w_t = m^{-1} + I^{-1} r^2 = 0.5 + 4.0 \times 0.25 = \mathbf{1.5\,\text{kg}^{-1}}$！
   - 锁死接触点纯滚动所需乘子骤降为 $\Delta \lambda_{t,\text{roll}} = \frac{s}{1.5} \approx 6.30787 \times 10^{-6}\,\text{kg}\cdot\text{m}$，与 $\lambda_n$ 之比仅为 $\frac{1}{3}\tan 30^\circ \approx \mathbf{0.19245} < 0.3$！于是在木块打滑的同一条金属坡上，圆球底部稳稳锁在静摩擦锥内，以 $\frac{2}{3} g \sin 30^\circ = 3.2700\,\text{m/s}^2$ 欢快地纯滚动下坡！

---

## Step 4：手敲三坡道对比实验室（`examples/part7_friction.rs`）

现在新建 `examples/part7_friction.rs`，并排摆出三条 $-25^\circ$ 倾角（$\tan 25^\circ \approx 0.466$）的平行斜坡，分别赋予 $\mu = 0.0$（冰面）、$\mu = 0.25$（金属）与 $\mu = 0.80$（橡胶，叠放双层木箱）（渲染网格与说明文字样板已折叠，点击右上角 `👁️` 可展开完整示例）：

**📄 文件：`my_xpbd/examples/part7_friction.rs`（新建三坡道摩擦同屏对比实验室）**
<!-- @step file="examples/part7_friction.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // ...（生成 2D 正交相机，点击 👁️ 展开）...
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.022,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
    let slope_deg = -25.0f32;
    let rot = Rot::from_degrees(slope_deg);
#     let ramp_size = Vec2::new(11.0, 0.5);
#     let ramp_mesh = meshes.add(Rectangle::new(ramp_size.x, ramp_size.y));
#
    let lanes = [
#         (
#             3.6f32,
#             0.0f32,
#             Color::srgb(0.32, 0.68, 0.95),
#             Color::srgb(0.72, 0.90, 1.0),
#         ),
#         (
#             0.0f32,
#             0.25f32,
#             Color::srgb(0.45, 0.52, 0.62),
#             Color::srgb(0.98, 0.72, 0.24),
#         ),
#         (
#             -3.6f32,
#             0.80f32,
#             Color::srgb(0.28, 0.58, 0.42),
#             Color::srgb(0.96, 0.44, 0.36),
#         ),
#     ];

#     let normal = rot.rotate_vec(Vec2::Y);
#     let tangent = rot.rotate_vec(Vec2::X);
#     let block_size = Vec2::new(0.95, 0.55);
#     let block_mesh = meshes.add(Rectangle::new(block_size.x, block_size.y));
#
    for (center_y, mu, ramp_color, body_color) in lanes {
        let ramp_center = Vec2::new(-0.5, center_y);
        commands.spawn((
#             Mesh2d(ramp_mesh.clone()),
#             MeshMaterial2d(materials.add(ramp_color)),
#             Transform {
#                 translation: ramp_center.extend(0.0),
#                 rotation: Quat::from(rot),
#                 ..default()
#             },
            StaticBoxBuilder::new(ramp_size)
                .pos(ramp_center)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        ));

#         let block_pos =
#             ramp_center - tangent * 3.2 + normal * (ramp_size.y * 0.5 + block_size.y * 0.5);
#         let body_mat = materials.add(body_color);
        commands.spawn((
#             Mesh2d(block_mesh.clone()),
#             MeshMaterial2d(body_mat.clone()),
#             Transform {
#                 translation: block_pos.extend(0.0),
#                 rotation: Quat::from(rot),
#                 ..default()
#             },
            DynamicBoxBuilder::new(block_size)
                .pos(block_pos)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        ));

        if mu >= 0.7 {
#             let top_block_pos = block_pos + normal * block_size.y;
            commands.spawn((
#                 Mesh2d(block_mesh.clone()),
#                 MeshMaterial2d(body_mat),
#                 Transform {
#                     translation: top_block_pos.extend(0.0),
#                     rotation: Quat::from(rot),
#                     ..default()
#                 },
                DynamicBoxBuilder::new(block_size)
                    .pos(top_block_pos)
                    .rot(rot)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            ));
        } else {
#             let r = 0.3;
#             let ball_pos = ramp_center - tangent * 1.4 + normal * (ramp_size.y * 0.5 + r);
#             commands.spawn((
#                 Mesh2d(meshes.add(Circle::new(r))),
#                 MeshMaterial2d(body_mat),
#                 Transform::from_translation(ball_pos.extend(0.0)),
                DynamicCircleBuilder::new(r)
                    .pos(ball_pos)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            ));
        }
    }

    // ...（左上角三坡道说明文字 UI 节点已折叠，点击 👁️ 展开）...
#     commands.spawn((
#         Text::new(
#             "25 deg Inclined Ramps (tan 25 deg = 0.466)
#              Top:    mu = 0.00 (Icy — fast slide, zero ball spin)
#              Middle: mu = 0.25 (Metal — damped kinetic slide + rolling ball)
#              Bottom: mu = 0.80 (Rubber — static friction locks 2-box angled stack!)",
#         ),
#         TextFont {
#             font_size: FontSize::Px(15.0),
#             ..default()
#         },
#         Node {
#             position_type: PositionType::Absolute,
#             top: px(12),
#             left: px(12),
#             ..default()
#         },
#     ));
}
```

运行对比实验：

```bash
cargo run --example part7_friction
```

画面一跑起来，三种物理状态同屏对照清晰无比：
- **顶层冰面坡（$\mu = 0.0$）**：木块与圆球飞速滑落；如果你在 `.add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))` 里挂上调试器，会看到冰面圆球里的绿色辐条线始终水平不转！
- **中层金属坡（$\mu = 0.25 < \tan 25^\circ$）**：木块受动摩擦阻尼缓慢滑下，前方的圆球则被底部切向力矩拧着飞快旋转滚落。
- **底层橡胶坡（$\mu = 0.80 > \tan 25^\circ$）**：静摩擦锥稳稳锁死了**双层倾斜木箱堆**，哪怕挂机十分钟也零蠕变！

### 埋下第 8 章的线索：为什么我们的世界只有“钢铁硬块”，造不出弹簧与吊桥？

回顾第 1 章到第 7 章，我们的物理引擎已经五脏俱全：宽相包围盒、旋转多边形 SAT、单步快照调试器、以及刚跑通的库仑静/动摩擦。但不知道你有没有发现一个奇怪的事实——**我们嘴上说了七章的 XPBD，其实到现在写的全都是传统 PBD（Position-Based Dynamics），名字里最核心的那个字母 “X”（eXtended）还没有出场！**

因为在我们的引擎里，迄今所有碰撞和约束都是**绝对刚性**的钢铁硬块。假如你想在游戏里造一座踩上去会微微下沉晃动的木板吊桥，或者给赛车装一套刚度系数为 $k = 500\,\text{N/m}$ 的胡克弹簧避震器，该怎么办？如果你用老式 PBD 的土办法——“每次只修正位置误差的 `10%`”——只要玩家把显示器帧率从 60 Hz 切到 144 Hz（或者把子步数从 `12` 改成 `24`），原本软绵绵的弹簧瞬间就会硬得像钢筋！

下一章（也是全书的收官之章），我们只需要在第 1、5 章的位置乘子公式里**加上唯一一项物理柔度 $\tilde{\alpha} = \alpha / h^2$**，就能把刚体连杆与胡克弹簧彻底统一进与帧率无关的真正 **XPBD** 方程！

```admonish note title="本章成品代码与对照验证"
按上面 4 步逐块敲完后，你的本地工程应与仓库中的第 7 章独立成品 crate 100% 一致：
- **本章完整独立工程**：[**`chapters/ch07_friction`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch07_friction)（可直接在该目录下运行 `cargo run --example part7_friction`）
- **核心源码直达**：[`src/friction.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch07_friction/src/friction.rs) · [`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch07_friction/src/solver.rs) · [`examples/part7_friction.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch07_friction/examples/part7_friction.rs)
- **全书整合参考库**：顶层 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) crate。
```

---

## 延伸视野：主流物理引擎如何处理三维摩擦锥、材质合成、斜坡抗蠕变与滚动阻力？

亲手跑通二维库仑摩擦后，我们来看看 [**`Box2D`**](https://box2d.org/)、[**`Rapier`**](https://rapier.rs/)、[**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics)、[**`PhysX`**](https://github.com/NVIDIA-Omniverse/PhysX) 与 [**`MuJoCo`**](https://mujoco.org/) 在真实游戏与机器人场景中还会遇到哪些进阶摩擦难题。

### 1. 三维圆锥截断 vs 老牌引擎的“四棱摩擦金字塔”
在二维世界里，切线只有一条直线，摩擦锥退化为区间 $[-\mu F_n, +\mu F_n]$。但进入三维仓库地面后，木箱可以朝水平 $360^\circ$ 任意方向打滑，真实库仑定律要求两条正交切线上的合力满足圆锥方程 $\sqrt{F_{t,1}^2 + F_{t,2}^2} \le \mu F_n$。早年的三维引擎（[**Bullet**](https://github.com/bulletphysics/bullet3) 与早期 [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)）采用**线性互补问题求解器**（LCP，Linear Complementarity Problem——只接受平直线性不等式、算不了平方根圆周的代数求解器），被迫把圆锥近似削成**四棱摩擦金字塔**（在 $\mathbf{t}_1, \mathbf{t}_2$ 上各自独立截断 $|F_{t,1}| \le \mu F_n$ 和 $|F_{t,2}| \le \mu F_n$）。结果当赛车沿 $45^\circ$ 对角线漂移时，正方形顶角上限变成 $\sqrt{2}\,\mu F_n \approx 1.414\,\mu F_n$，**斜着滑居然比正北滑多出 $41\%$ 的抓地力**（各向异性）！现代迭代求解器（[**Jolt**](https://github.com/jrouwe/JoltPhysics)、[**Rapier**](https://rapier.rs/)、[**Avian3D**](https://github.com/Jondolf/avian)）都改用和我们 `solve_dynamic_friction` 完全一致的径向向量模长截断（$\|\mathbf{j}_t\| \le \mu j_n$），彻底恢复了 $360^\circ$ 各向同性。

### 2. 湿冰块滑上橡胶轮胎：四种材质合成规则（Combine Rules）
如果把湿冰块（$\mu = 0.02$）放到高抓地橡胶坡（$\mu = 0.98$）上，算术平均 `(0.02 + 0.98) / 2 = 0.50` 会让冰块粘在坡上不滑！因为现实中冰面薄水膜决定了接触上限，商业引擎提供了两类更聪明的规则：
- **[Box2D](https://box2d.org/) 的几何平均（$\mu = \sqrt{\mu_a \mu_b}$）**：相同材质保持原值（$\sqrt{0.6 \times 0.6} = 0.6$），而一旦任一方是零摩擦冰面（$\mu_a = 0$），$\sqrt{0 \times 0.98} = 0$ 自动变成绝对光滑！
- **[PhysX](https://github.com/NVIDIA-Omniverse/PhysX) / [Unity](https://unity.com/) / [Rapier](https://rapier.rs/) / [Jolt](https://github.com/jrouwe/JoltPhysics) / [Avian](https://github.com/Jondolf/avian) 的四档优先级规则**：允许每块碰撞体指定 `Average`、`Min`（冰面/油污专用，取最滑一方）、`Multiply` 或 `Max`（魔术贴/史莱姆陷阱专用，取最粘一方），冲突时按 `Max > Multiply > Min > Average` 裁决。

### 3. Box2D / Rapier 等纯速度引擎是怎么防斜坡蠕变的？
既然纯速度阻尼会蠕变，为什么 `Box2D`、`Rapier` 和 `Jolt` 这些不在位置空间解静摩擦的速度脉冲引擎也能在斜坡上停稳箱子？靠的是 [Erin Catto](https://box2d.org/publications/) 发明的**持久化接触锚点 + 跨帧热启动切向累积冲量**（Warm-Started Persistent Tangent Impulses）：引擎给接触点打上几何特征身份证（Contact Feature ID），跨帧记住初次接触锚点，把上一帧解出的切向冲量 $\lambda_t$ 直接带入下一帧开头累加并截断 $|\lambda_t + \Delta j_t| \le \mu j_n$——相当于在锚点挂了一根隐形切向硬弹簧顶住重力。代价是需要维护复杂的跨帧特征匹配缓存，而 XPBD 仅凭子步内的 `(Pos, PrevPos)` 就能无状态实现零蠕变锁死。

### 4. 为什么理想刚体球在平地上永远滚不停？滚动摩擦与角阻尼
试想把一颗保龄球水平推上**无限长水平橡胶地板**（$\mu_s = 1.0$）：前一瞬滑行减速并拧起自转，可一旦达到纯滚动 $v = \omega r$，**底部接触点相对地面的瞬时滑速就变成了严格的 $v_t = 0$**！水平面上又没有重力切向分力，库仑摩擦瞬间归零，所有纯刚体引擎（包括默认配置的 `Box2D`、`Rapier`、`PhysX` 和 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)）里的圆球都会匀速滚到世界尽头！现实中球会停，是因为接触斑前端受压大于后端回弹，使法向支持力 $F_n$ 向前偏移了微小距离 $e_{\text{roll}}$，产生对抗转动的**滚动摩阻力矩** $\tau_{\text{roll}} = -e_{\text{roll}} F_n$。工程上通常用两种方式模拟：一是极简的全局**角阻尼 `AngularDamping`**（每步衰减 $\omega \leftarrow \frac{\omega}{1 + c h}$，通过静摩擦顺带刹停平动）；二是 [**MuJoCo**](https://mujoco.org/) / [**Bullet**](https://github.com/bulletphysics/bullet3)（`m_rollingFriction`）的接触滚动摩擦（仅在压紧地面 $\lambda_n > 0$ 时施加反向角冲量，不影响空中飞盘自转）。

---

## 动手实验与练习

1. **实测静摩擦临界角**：
   在 `examples/part7_friction.rs` 中挂上 `NewtonDebugPlugin`，把某条跑道的 `mu` 改为 `0.57735`（对应 $\tan 30^\circ$）。分别将 `slope_deg` 设为 `-29.8` 与 `-30.2`，按 `Space` + `S` 单步观察双层木箱在 $29.8^\circ$ 下的彻底锁死与 $30.2^\circ$ 下的破锥起滑。
2. **伽利略斜坡竞速：冰面滑块 vs 粗糙滚球**：
   并排摆两条 $25^\circ$ 斜坡：一条设 $\mu = 0$ 放滑块，另一条设 $\mu = 0.5$ 放圆球，同时释放。谁先到底？用球心纯滚动加速度 $\frac{2}{3} g \sin 25^\circ$ 与冰面滑块加速度 $g \sin 25^\circ$ 解释胜负。
3. **抗侧推高塔测试**：
   在平地上叠一座 8 层木箱高塔（挂载 `NewtonDebugPlugin`），用**鼠标左键拖拽**从侧面轻轻弹射一颗小球擦撞第 4 层木箱。对比 `Friction::ZERO` 与 `Friction::new(0.7, 0.5)` 下高塔的反应：观察库仑剪切力如何让上层木箱跟着下层一起微小平移再停稳，而不是像涂油积木一样原地散架。
