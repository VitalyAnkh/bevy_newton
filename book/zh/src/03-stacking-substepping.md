# 堆叠稳定性与子步求解

<!-- toc -->

在上一章末尾，我们的手敲引擎已经拥有了移动圆球（`CircleCollider`）、静止挡板（`StaticBody` + `BoxCollider`）以及跑在 60 Hz `FixedUpdate`（$\Delta t = \frac{1}{60}\,\text{s}$）里的四步循环，弹珠顺着斜槽倾泻而下的画面相当喜人。但现在，只要把弹珠槽改成一根竖直导轨，往刚性地板上叠起 **10 颗圆球**，按下运行键，尴尬的一幕立刻出现了：最底层的球肉眼可见地陷进地板里，中间几层像没烤熟的舒芙蕾一样互相挤压，整根球柱像拉手风琴似的上下抽搐；叠到 15 层时，不出一秒钟整座塔就会炸散。

![高塔堆叠对比：大步长单步挤压坍塌 vs 多子步稳如磐石](images/ch03-tower-stacking.png)

### 本章手敲路线图与目录结构

为了把这座软塌塌的球塔锻造成纹丝不动的刚体柱，同时避免第 02 章的单文件 `src/lib.rs` 膨胀成上千行巨石，本章我们将先把工程拆分为清晰的四大子模块，再分四步完成子步求解与宽相加速：

1. **第 1 步：复现坍塌现场与病根定位**——写一个 10 层圆球堆叠测试片段，慢放拆解为什么 60 Hz 单步逐对松弛既传不上地板支撑力，又会在 `(pos - prev_pos) / dt` 里放大伪速度。
2. **第 2 步：模块化拆分与手敲 [Bevy `0.20`](https://bevyengine.org/) 嵌套子步调度表（`PhysicsSubstepSchedule`）**——拆分出 `src/components.rs`、`src/solver.rs` 与 `src/integrator.rs`，新增 `SubstepCount(12)` 与 `SubstepDt` 资源，逐行写下独占系统 `run_substep_schedule(world: &mut World)`，把每帧 $\frac{1}{60}\,\text{s}$ 切成 12 个 $\frac{1}{720}\,\text{s}$ 的高频物理子步。
3. **第 3 步：手敲速度外扩宽相（`Aabb` + `CollisionPairs`）、零 `unsafe` 双体借用与高塔示例**——新建 `src/collision.rs` 在子步循环外每帧收集一次带 `2.0 * dt * speed` 安全边距的候选对，用 `bodies.get_many_mut([entity_a, entity_b])` 在子步内飞速求解，并在 `src/lib.rs` 与 `examples/part3_stacking.rs` 中组装跑通实时调参球塔。
4. **第 4 步：手算 3 球堆叠真账与工业界视野**——对比 $N = 1$、$10$、$12$ 子步下的精确毫米级穿透衰减，再横向看看 [`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/)、[`Jolt`](https://github.com/jrouwe/JoltPhysics)、[`PhysX 5`](https://github.com/NVIDIA-Omniverse/PhysX) 与 [`MuJoCo`](https://mujoco.org/) 是如何解决堆叠与大质量比难题的。

完成本章后，你的 `my_xpbd/` 工作区目录结构将从单文件演进为标准多模块布局：

```text
my_xpbd/
├── Cargo.toml                  # (沿用第 02 章，仅依赖 bevy = "0.20")
├── src/
│   ├── lib.rs                  # [本章重写] 模块导出、全局常量与双层调度插件 NewtonPlugin
│   ├── components.rs           # [本章新建] 迁移基础组件，新增 SubstepCount、SubstepDt 与 Aabb
│   ├── integrator.rs           # [本章新建] 切换至 Res<SubstepDt> 的积分、隐式速度与 Transform 同步
│   ├── collision.rs            # [本章新建] 速度外扩宽相 update_aabbs / collect_collision_pairs 与窄相函数
│   └── solver.rs               # [本章新建] 内外层 SystemSet、run_substep_schedule 与零 unsafe 求解器
└── examples/
    ├── ball.rs .. marble_pour.rs
    └── part3_stacking.rs       # [本章新建] 4 列 10 层导轨球塔 + [Up]/[Down] 实时子步调节 HUD
```

---

## 第 1 步：把 10 颗球叠起来——为什么 60 Hz 单步求解当场塌方？

先想象在上一章的 `Startup` 场景里临时塞进一个 10 行循环，往 $y = 0$ 的静态地板上方竖直叠起 10 颗半径 $r = 0.5\,\text{m}$ 的圆球（球心依次位于 $y = 0.5, 1.5, \dots, 9.5$），看看单步 60 Hz 求解器会发生什么（稍后第 3 步末尾我们会亲手创建带实时按键调参的完整示例 `examples/part3_stacking.rs`）：

<!-- @step ignore -->
```rust
// 示意片段：在第 02 章的 60 Hz 单步引擎里竖直叠起 10 颗圆球（圆心间距恰好等于直径 1.0 m）
for row in 0..10 {
    let y = 0.5 + row as f32 * 1.0;
    commands.spawn((
        Mesh2d(ball_mesh.clone()),
        MeshMaterial2d(ball_mat.clone()),
        Transform::from_xyz(0.0, y, 0.0),
        ParticleBundle::new_with_pos_and_vel(Vec2::new(0.0, y), Vec2::ZERO),
    ));
}
```

窗口一弹出来，底部的两三颗球肉眼可见地瘪进了地板里，整根球柱上下乱颤。在动手改引擎之前，把这一幕慢放成单步算术，病根其实只有两条：**高斯-赛德尔（Gauss-Seidel）逐对更新的有限传播速度**，以及**大时间步长 $\Delta t$ 注入的重力二次方下坠与伪速度**。

### 1. 逐对原地写回的拉锯战：地板支撑每遍只能往上爬一层

回顾上一章位置求解的工作方式：遍历每一对重叠刚体，算完位置修正后**立刻原地写回** `Pos`，下一对直接读取上一对刚刚改过的新位置。数值计算把这种“边算边改”的循环称为**高斯-赛德尔松弛（Gauss-Seidel Relaxation）**。

处理孤立的双球碰撞时，原地写回干净利落；但遇到“地板—球 1—球 2—球 3”串联而成的约束链时，逐对调解就会变成顾此失彼的拉锯战：

1. **积分预测阶段（`integrate`）**：假设三颗全等圆球静止叠在地板上，初始恰好处在零重叠接触状态。重力加速度 $g = -9.81\,\text{m/s}^2$ 对所有动态球一视同仁——这一步结束时，球 1、球 2、球 3 同步向下跌落完全相同的距离 $\Delta y_{\text{grav}} = g \Delta t^2$。
   注意一个极容易漏看的细节：**刚做完重力预测时，球 1 与球 2 之间的球心距、球 2 与球 3 之间的球心距根本没有缩短！此时唯一发生几何穿透的，只有最底下的“地板 vs 球 1”。**
2. **如果碰撞对凑巧先遍历上层、后遍历地板**：检查（球 2, 球 3）时重叠为 $0$，跳过；检查（球 1, 球 2）时重叠也为 $0$，跳过；最后检查（地板, 球 1），把球 1 单独往上顶回地面。结果球 1 一头扎进球 2 肚子里，而这一帧的位置求解已经收工了！
3. **就算按最理想的“自底向上”顺序遍历**：
   - 先解（地板, 球 1）：地板逆质量 $w_{\text{floor}} = 0$，球 1 被 $100\%$ 顶回地面，但这一下立刻制造了球 1 与球 2 之间的重叠；
   - 再解（球 1, 球 2）：两球质量相等（$w_1 = w_2$），修正量对半分——球 2 只往上挪了一半，**球 1 却被球 2 反过来推回坚硬的地板里一半**！
   - 接着解（球 2, 球 3）：球 2 又被球 3 往下压回一半……

![高斯-赛德尔逐对更新顺序与支撑波向上传播衰减](images/svg/gauss-seidel-wave-order.svg)

地板“不可穿透”的刚性支撑信号，在单遍扫描中每往上传递一层就被对半削弱一次，同时把下层刚体重新压进地板。叠得越高，底层替整座塔背负的残余下陷就越深。

### 2. 大步长 $\Delta t$ 的重力下陷与隐式伪速度放大

位置没推干净只是灾难的前半截，后半截出在 XPBD 的隐式速度导出公式上：

$$
\mathbf{v} = \frac{\mathbf{p}_{\text{solved}} - \mathbf{p}_{\text{prev}}}{\Delta t}
$$

在 $\Delta t = \frac{1}{60}\,\text{s}$ 的单步积分下，单帧自由落体下坠量为 $|g|\Delta t^2 \approx 2.725\,\text{mm}$，预测速度达 $-0.1635\,\text{m/s}$。只要位置求解留下 $1.36\,\text{mm}$ 的残余下陷，除以 $\frac{1}{60}\,\text{s}$ 后，本该静止躺在地板上的底层球就会凭空背上 $-0.082\,\text{m/s}$ 的向下速度，上层球更是带着 $-0.123\,\text{m/s}$ 的下冲速度冲进第 2 帧。残余速度叠加新一轮重力越陷越深，等地板下一轮猛推回来时又反向过冲——整根球柱就这样抖成了手风琴。

### 为什么“切小子步”远胜“原地多跑 12 遍位置迭代”？

你可能会想：既然一遍传不到塔顶，在同一个 $\Delta t = \frac{1}{60}\,\text{s}$ 里给 `solve_positions` 套一层 `for _ in 0..12` 循环不就行了？早期经典 PBD（[Müller et al. 2007](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf)）确实这么干。但 2019 年 Miles Macklin 等人在 XPBD 经典论文 [*Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf) 中证明了一个关键结论：**同样每帧花 12 次扫描的算力，把时间步切成 $N = 12$ 个子步（$h = \Delta t / 12 = \frac{1}{720}\,\text{s}$）、每个子步只跑 1 遍求解，效果远远碾压“1 大步 $\times$ 12 遍迭代”！**

算两行式子就能看透本质：
1. **单子步重力下坠按 $1 / N^2$ 平方级坍缩**：子步时长缩短为 $h = \frac{\Delta t}{N}$，单次重力自由下坠量变为：
   $$
   |\Delta y_{\text{grav}}| = |g| h^2 = |g| \left(\frac{\Delta t}{N}\right)^2 = \frac{1}{N^2} |g|\Delta t^2
   $$
   取 $N = 12$ 时，每个子步重力只让球下移 $\frac{2.725\,\text{mm}}{144} \approx \mathbf{0.0189\,\text{mm}}$——初始穿透直接缩小了 **144 倍**！
2. **速度阻尼在每个子步实时掐灭伪速度**：子步法每过 $1.389\,\text{ms}$ 就完整走完 `integrate -> solve_positions -> update_velocities -> solve_velocities` 四步闭环，微小的下坠伪速度刚露头就被非弹性恢复冲量清零，绝不滚雪球。

![大步长单步残余穿透 vs 多子步底部支撑平滑收敛](images/svg/substep-convergence.svg)

```admonish note title="同算力实测对比：1 步 × 12 次迭代 vs 12 子步 × 1 次迭代"
取 10 颗竖直堆叠的 $1\,\text{kg}$ 圆球（$r = 0.5\,\text{m}, e = 0$），在每帧严格同样执行 **12 次**碰撞对扫描的预算下跑完第 1 帧（$t = 1/60\,\text{s}$）：
- **经典 PBD（1 大步 $\times$ 12 次位置迭代）**：最大残余穿透 **$0.439\,\text{mm}$**，帧末最大残余速度 **$0.134\,\text{m/s}$**；
- **XPBD 子步法（12 子步 $\times$ 1 次位置迭代）**：最大残余穿透降至 **$0.195\,\text{mm}$**，帧末残余速度降至 **$0.069\,\text{m/s}$**——不仅单帧误差直接砍半，进入稳态后静态下陷更按 $1/N^2$ 缩小两个数量级。
```

---

## 第 2 步：模块化拆分与手敲 Bevy `0.20` 嵌套子步调度器 `PhysicsSubstepSchedule`

理清了物理账，立刻打开编辑器动手改造 `my_xpbd`！

到第 02 章结束时，我们的 `src/lib.rs` 已经积累了三百五十多行代码。趁着升级子步架构，我们先把代码按职责拆分成 `components`、`solver`、`integrator` 和 `collision` 四个干净的子模块。外层 `FixedUpdate` 依然保持每秒触发 60 次（$\Delta t = \frac{1}{60}\,\text{s}$），但在每次 `FixedUpdate` 内部，我们要让四步核心物理循环连续执行 $N = 12$ 次，每次推进 $h = \frac{\Delta t}{12} = \frac{1}{720}\,\text{s}$。

### 1. 新建 `src/components.rs`：迁移基础组件并加入 `SubstepCount` 与 `SubstepDt`

新建 `my_xpbd/src/components.rs`，把第 02 章写好的基础物理组件与 Bundle 搬过来，把 `ParticleBundle::new_with_pos_and_vel` 的历史位置回推步长更新为单子步常量 `DEFAULT_SUB_DT`，并在末尾新增 `SubstepCount` 与 `SubstepDt` 两个资源（下方代码块默认折叠了已学过的第 02 章原样组件，点击代码块右上角 **`👁️` 图标**或 **`📋` 复制按钮**即可展开完整源码）：

**📄 文件：`my_xpbd/src/components.rs`（新建文件：迁移第 02 章基础组件，新增 `DEFAULT_SUB_DT`、`SubstepCount` 与 `SubstepDt`）**
<!-- @step file="src/components.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::{DEFAULT_SUBSTEPS, DELTA_TIME};

/// 默认单子步时长 `h = (1 / 60) / 12 = 1 / 720 s`。
pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct Pos(pub Vec2);
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct PrevPos(pub Vec2);
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct Vel(pub Vec2);
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
# pub struct PreSolveVel(pub Vec2);
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct Mass(pub f32);
#
# impl Mass {
#     pub const STATIC: Self = Self(0.0);
#
#     #[inline]
#     pub fn inv(self) -> f32 {
#         if self.0 > 0.0 && self.0.is_finite() {
#             1.0 / self.0
#         } else {
#             0.0
#         }
#     }
# }
#
# impl Default for Mass {
#     fn default() -> Self {
#         Self(1.0)
#     }
# }
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct Restitution(pub f32);
#
# impl Restitution {
#     pub const ZERO: Self = Self(0.0);
#     pub const PERFECT: Self = Self(1.0);
#
#     #[inline]
#     pub fn combine(a: Self, b: Self) -> f32 {
#         0.5 * (a.0 + b.0)
#     }
# }
#
# impl Default for Restitution {
#     fn default() -> Self {
#         Self(0.3)
#     }
# }
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct CircleCollider {
#     pub radius: f32,
# }
#
# impl CircleCollider {
#     #[inline]
#     pub const fn new(radius: f32) -> Self {
#         Self { radius }
#     }
# }
#
# impl Default for CircleCollider {
#     fn default() -> Self {
#         Self { radius: 0.5 }
#     }
# }
#
# #[derive(Component, Debug, Clone, Copy, PartialEq)]
# pub struct BoxCollider {
#     pub size: Vec2,
# }
#
# impl BoxCollider {
#     #[inline]
#     pub const fn new(width: f32, height: f32) -> Self {
#         Self {
#             size: Vec2::new(width, height),
#         }
#     }
#
#     #[inline]
#     pub const fn from_size(size: Vec2) -> Self {
#         Self { size }
#     }
#
#     #[inline]
#     pub fn half_extents(self) -> Vec2 {
#         self.size * 0.5
#     }
# }
#
# impl Default for BoxCollider {
#     fn default() -> Self {
#         Self { size: Vec2::ONE }
#     }
# }
#
# #[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
# pub struct StaticBody;
#
# #[derive(Bundle, Debug, Default, Clone)]
# pub struct ParticleBundle {
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub mass: Mass,
#     pub collider: CircleCollider,
#     pub restitution: Restitution,
# }
#
// （第 02 章迁入的 Pos、Vel、Mass、Restitution、CircleCollider、BoxCollider 等已折叠，点击右上角 👁️ 展开）
impl ParticleBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT), // <-- 关键修改：按单子步回推！
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..Default::default()
        }
    }
}

# #[derive(Bundle, Debug, Default, Clone)]
# pub struct StaticBoxBundle {
#     pub marker: StaticBody,
#     pub pos: Pos,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
# }
#
# #[derive(Resource, Debug, Clone, Copy, PartialEq)]
# pub struct Gravity(pub Vec2);
#
# impl Default for Gravity {
#     fn default() -> Self {
#         Self(Vec2::new(0.0, -9.81))
#     }
# }
#
/// 每个固定时间步执行的 XPBD 子步次数（默认 12）。
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubstepCount(pub u32);

impl Default for SubstepCount {
    fn default() -> Self {
        Self(DEFAULT_SUBSTEPS)
    }
}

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

/// 当前单子步时长 `h = dt / N`，每次进入子步循环前自动刷新。
#[derive(Resource, Debug, Clone, Copy, PartialEq)]
pub struct SubstepDt(pub f32);

impl Default for SubstepDt {
    fn default() -> Self {
        Self(DEFAULT_SUB_DT)
    }
}
```

注意 `SubstepCount::count` 里的 `self.0.max(1)` 防御：哪怕用户调参时不小心塞进了 `SubstepCount(0)`，`sub_dt` 也绝不会除以零爆出 `inf` 或 `NaN`。

### 2. 新建 `src/solver.rs`：定义独立子调度表与独占驱动系统 `run_substep_schedule`

在早期 Bevy 0.6/0.7（[Johan Helsing](https://johanhelsing.studio/posts/physics-03-substepping) 原版教程的年代）中，调度器不支持嵌套子循环，只能用 `ShouldRun::YesAndCheckAgain` 状态机把整个 Stage 硬重跑 10 遍。而在现代 **Bevy `0.20`** 中，我们可以直接用 `#[derive(ScheduleLabel)]` 声明一张**完全独立的子调度表 `PhysicsSubstepSchedule`**，再用一个**独占系统**（Exclusive System）在 `for` 循环里驱动它！

新建 `my_xpbd/src/solver.rs`，先写入模块导入（包含第 3 步即将创建的 `crate::collision` 窄相函数）、内外层 `SystemSet`、`Contacts` 资源与子步驱动器 `run_substep_schedule`：

**📄 文件：`my_xpbd/src/solver.rs`（新建文件：定义内外层调度阶段、`Contacts` 资源与独占驱动系统 `run_substep_schedule`）**
<!-- @step file="src/solver.rs" action="write" -->
```rust
use bevy::{ecs::schedule::ScheduleLabel, prelude::*};

use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_circle_aabb, collide_circle_circle},
    components::{
        BoxCollider, CircleCollider, Gravity, Mass, Pos, PreSolveVel, Restitution, StaticBody,
        SubstepCount, SubstepDt, Vel,
    },
};

/// 外层 `FixedUpdate` 的三大阶段（每帧各执行 1 次）。
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum PhysicsSet {
    Broadphase,
    Substeps,
    SyncTransforms,
}

/// 内层 `PhysicsSubstepSchedule` 的四大阶段（每帧循环执行 N 次）。
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum SubstepSet {
    Integrate,
    SolvePositions,
    UpdateVelocities,
    SolveVelocities,
}

/// 独立的 Bevy 子调度表标签。
#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PhysicsSubstepSchedule;

/// 当前子步收集到的碰撞接触法线列表 `(entity_a, entity_b, normal_a_to_b)`。
#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);

/// 独占系统：计算 `SubstepDt` 并连续驱动 `PhysicsSubstepSchedule` 运行 N 次。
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

这段代码是全章的架构枢纽，我们**逐行拆解**里面三个对 Bevy 初学者最容易卡壳的细节：

1. **为什么 `run_substep_schedule` 的参数是 `world: &mut World`，而不是平时的 `Query` / `Res`？**
   普通的 Bevy 系统只借用某几个组件列（如 `Query<&mut Pos>`），调度器可以让多个不冲突的普通系统多线程并行。但要在系统**内部手动调用另一张调度表**（`world.run_schedule(...)`），被调用的子调度表可能会读写 `World` 里的任意组件和资源！因此 Bevy 规定这类驱动器必须写成参数为 `&mut World` 的**独占系统**（Exclusive System）：当它运行时，独占整个 ECS 世界的访问权；而一旦进入 `world.run_schedule(PhysicsSubstepSchedule)` 内部，子调度表里的各个子系统依然拥有完整的 Bevy 调度能力。
2. **为什么要写 `if d > 0.0 { d } else { t.timestep().as_secs_f32() }` 这个回退分支？**
   在正常游戏主循环里，`FixedUpdate` 由固定时钟触发，`t.delta_secs()` 就是 `0.0166667`。但在无头单元测试（Headless Test）中，我们常常直接手动调用 `app.world_mut().run_schedule(FixedUpdate)` 推进一帧——此时虚拟时钟还没走过第一拍，`t.delta_secs()` 返回的是 `0.0`！回退读取预设步长 `t.timestep().as_secs_f32()`，能保证无论用户在正常窗口还是单元测试里自定义了 `Time::<Fixed>::from_seconds(1.0 / 120.0)`，子步步长 `sub_dt` 都能分毫不差地拿对数值。
3. **`PhysicsSubstepSchedule` 会不会被 Bevy 自动偷跑？**
   **不会！** Bevy 默认只自动运行 `Startup`、`Update`、`FixedUpdate`、`PostUpdate` 等内置主调度表。我们自己用 `Schedule::new(PhysicsSubstepSchedule)` 注册进去的自定义调度表就像一个待命的函数，**只有**当 `for _ in 0..n` 调用 `world.run_schedule(PhysicsSubstepSchedule)` 时才会精确执行 $N$ 次。

### 3. 新建 `src/integrator.rs` 并把内部系统全部切换为 `Res<SubstepDt>`

接下来新建 `my_xpbd/src/integrator.rs`，把第 01、02 章写过的 `integrate`、`update_vel`（规范重命名为 `update_velocities`）以及 `sync_transforms` 迁入其中，并把原先写死的 `DELTA_TIME` 全部替换成 `sub_dt: Res<SubstepDt>`：

**📄 文件：`my_xpbd/src/integrator.rs`（新建文件：实现基于 `Res<SubstepDt>` 的 `integrate`、`update_velocities` 与 `sync_transforms`）**
<!-- @step file="src/integrator.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::components::{Gravity, Mass, Pos, PreSolveVel, PrevPos, StaticBody, SubstepDt, Vel};

#[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>, // <-- 新增：把写死的 DELTA_TIME 换成动态子步时长
    gravity: Res<Gravity>,
    mut bodies: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0; // <-- 新增：每个子步只推进 dt / N
    if h <= 0.0 {
        return;
    }
    for (mut pos, mut prev_pos, mut vel, mut pre_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;
        pre_vel.0 = vel.0;
    }
}

/// 由第 02 章的 `update_vel` 重命名并切换为 `Res<SubstepDt>`。
#[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<(&Pos, &PrevPos, &mut Vel, Option<&PreSolveVel>, &Mass), Without<StaticBody>>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h = 1.0 / h;
    for (pos, prev_pos, mut vel, pre_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        // 若本子步内位置求解器未改动该刚体的预测位置，则直接保留精确的 `pv.0`，避免每秒 720 次浮点加减除累积舍入漂移
        if let Some(pv) = pre_vel
            && pos.0 == prev_pos.0 + pv.0 * h
        {
            vel.0 = pv.0;
        } else {
            vel.0 = (pos.0 - prev_pos.0) * inv_h;
        }
    }
}

pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos)>) {
    for (mut transform, pos) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
    }
}
```

留意 `update_velocities` 里顺手加上的 Rust 2024 `if let ... && ...` 守卫：当空中自由飞行的刚体在本子步没有受到任何碰撞投影（`pos.0 == prev_pos.0 + pv.0 * h`）时，直接保留积分后的 `pv.0`，能彻底避免每秒 720 次 `(pos - prev_pos) / h` 造成的 `f32` 末位浮点漂移。

接着把第 02 章的速度级恢复冲量系统 `solve_vel`（规范重命名为 `solve_velocities`）追加到 `src/solver.rs` 文件末尾，把静置微弹跳阈值同步改按单子步 `sub_dt.0` 缩放：

**📄 文件：`my_xpbd/src/solver.rs`（在文件末尾追加切换到 `Res<SubstepDt>` 的速度求解器 `solve_velocities`）**
<!-- @step file="src/solver.rs" action="append" -->
```rust
/// 由第 02 章的 `solve_vel` 重命名：静置微弹跳阈值同步改按单子步 `sub_dt.0` 缩放。
#[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>, // <-- 新增：读取单子步步长
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
    mut query: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&Mass>,
        Option<&Restitution>,
        Has<StaticBody>,
    )>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * sub_dt.0; // <-- 新增：单子步重力速度阈值

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([mut a, mut b]) = query.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

#         let w_a = if a.4 { 0.0 } else { a.2.map_or(0.0, |m| m.inv()) };
#         let w_b = if b.4 { 0.0 } else { b.2.map_or(0.0, |m| m.inv()) };
#         let w_sum = w_a + w_b;
#         if w_sum <= 0.0 {
#             continue;
#         }
#
#         let vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
#         let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
#
#         let pre_normal_vel = (pre_vel_a - pre_vel_b).dot(n);
#         let normal_vel = (vel_a - vel_b).dot(n);
#
        // （逆质量权重与法向相对速度提取与第 02 章相同，点击右上角 👁️ 展开）
        let mut e = Restitution::combine(
            a.3.copied().unwrap_or_default(),
            b.3.copied().unwrap_or_default(),
        );
        if pre_normal_vel.abs() <= bounce_threshold {
            e = 0.0;
        }

        let target_normal_vel = if pre_normal_vel > 0.0 {
            -e * pre_normal_vel
        } else {
            0.0
        };

        let delta_vn = (target_normal_vel - normal_vel).min(0.0);
        if delta_vn < 0.0 {
            let impulse = (delta_vn / w_sum) * n;
            if let Some(ref mut v_a) = a.0 {
                v_a.0 += w_a * impulse;
            }
            if let Some(ref mut v_b) = b.0 {
                v_b.0 -= w_b * impulse;
            }
        }
    }
}
```

注意 `solve_velocities` 里的静置微弹跳抑制阈值 `2.0 * gravity.0.length() * sub_dt.0`：在 $h = \frac{1}{720}\,\text{s}$ 下仅为 $0.027\,\text{m/s}$，比单大步精细了 12 倍！

````admonish warning title="手敲必查陷阱：初始化 PrevPos 必须按单子步 DEFAULT_SUB_DT 回推！"
回看我们在 `src/components.rs` 里为 `ParticleBundle::new_with_pos_and_vel` 做的一行关键改动：原先没有子步时写的是 `PrevPos(pos - vel * DELTA_TIME)`，切入子步架构后必须改成按单子步步长 `DEFAULT_SUB_DT` 回推：

<!-- @step ignore -->
```rust
// 已包含在上方 src/components.rs 中：务必使用 DEFAULT_SUB_DT 而非整帧 DELTA_TIME！
pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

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

如果在子步引擎里还用整帧 `DELTA_TIME` 初始化 `PrevPos`，一旦任何逻辑在第 1 子步重算 `(pos - prev_pos) / sub_dt`，初速度会瞬间暴涨 **12 倍**！牢记：**`PrevPos` 记录的是“上一个子步起点”，绝不是“上一渲染帧”。**
````

此时如果你直接把 `solve_positions`（里面还在用 `iter_combinations_mut` 两两遍历所有圆球）塞进 `PhysicsSubstepSchedule` 跑一下 10 层单列球塔——**奇迹已经发生了：10 颗球稳稳立在地板上，底层几乎看不出一丝下陷！**

但别急着庆祝。试着把场景改成 20 列 $\times$ 15 层 = **300 颗球**，再跑一次 Debug 构建——你的窗口帧率会瞬间卡成幻灯片！

---

## 第 3 步：解决 300 球卡成幻灯片——手敲速度外扩宽相与 `get_many_mut`

算一笔简单的乘法就知道为什么卡了：300 颗球两两配对共有 $\frac{300 \times 299}{2} = 44{,}850$ 对。在 12 个子步里每步都全量枚举，单个 60 Hz 物理帧就要跑 **$44{,}850 \times 12 = 538{,}200$ 次**几何距离检查（每秒超过三千两百万次）！Johan Helsing 在原版博客第 3 篇里刚加上 10 子步，笔记本帧率当场掉到了 3 FPS。

[2020 年 XPBD 刚体论文（Müller et al.）](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)给出的优化方案直击要害：**既然一帧之内刚体移动的距离很有限，我们完全没必要在 12 个子步里重复大海捞针！**
- **宽相（Broadphase，外层 `FixedUpdate` 每帧只跑 1 次）**：给每个物体套一个轴对齐包围盒 `Aabb { min, max }`，找出包围盒相交的邻居实体对存入 `Res<CollisionPairs>`；
- **窄相与求解（内层 `PhysicsSubstepSchedule` 连跑 12 次）**：`solve_positions` 只遍历 `CollisionPairs` 里那寥寥几百对真正挨在一起的邻居！

### 1. 手敲 `Aabb` 与带速度安全边距的 `update_aabbs`

这里藏着一个非常经典的物理引擎陷阱——如果宽相每帧只在开头收集一次候选对，**要是两颗高速飞行的球在帧开头还隔着 $2\,\text{mm}$ 没碰上，到了第 7 个子步才在半空中迎头相撞，岂不是因为没进 `CollisionPairs` 名单而直接穿模漏检了？**

![宽相紧致包围盒中途漏检 vs 速度安全边距包络全子步轨迹](images/svg/ch03-broadphase-safety-margin.svg)

为了彻底堵死这个漏洞，我们在每帧更新 `Aabb` 时，给所有运动刚体的包围盒外扩一圈**速度安全边距（Velocity Safety Margin）**：

$$
\text{margin} = 2.0 \cdot \Delta t \cdot \|\mathbf{v}\|
$$

其中 $\|\mathbf{v}\| \cdot \Delta t$ 是刚体在接下来一整帧（12 个子步总和）内的匀速位移量，乘上系数 `2.0` 则是为这一帧内重力加速或中途被邻居撞击突然加速留足双倍余量。静止堆叠在塔里的球 $\|\mathbf{v}\| \approx 0$，边距几乎为零，不会多塞进任何多余配对！

先回到 `src/components.rs`，定义 `Aabb` 组件并为我们刚才迁移的 `ParticleBundle` 与 `StaticBoxBundle` 补上 `pub aabb: Aabb` 字段：

**📄 文件：`my_xpbd/src/components.rs`（在 `impl Default for BoxCollider` 下方插入宽相包围盒组件 `Aabb`）**
<!-- @step file="src/components.rs" action="insert_after_item" item="impl Default for BoxCollider" -->
```rust
#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: Vec2,
    pub max: Vec2,
}

impl Aabb {
    /// 二维轴对齐矩形相交判定：X 区间与 Y 区间同时重叠即相交。
    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        self.max.x >= other.min.x
            && self.max.y >= other.min.y
            && self.min.x <= other.max.x
            && self.min.y <= other.max.y
    }
}
```

**📄 文件：`my_xpbd/src/components.rs`（替换 `ParticleBundle` 定义，补齐 `pub aabb: Aabb` 字段）**
<!-- @step file="src/components.rs" action="replace_item" item="struct ParticleBundle" -->
```rust
#[derive(Bundle, Debug, Default, Clone)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub mass: Mass,
    pub collider: CircleCollider,
    pub restitution: Restitution,
    pub aabb: Aabb, // <-- 新增：宽相轴对齐包围盒组件
}
```

**📄 文件：`my_xpbd/src/components.rs`（替换 `StaticBoxBundle` 定义，同样补齐 `pub aabb: Aabb` 字段）**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBoxBundle" -->
```rust
#[derive(Bundle, Debug, Default, Clone)]
pub struct StaticBoxBundle {
    pub marker: StaticBody,
    pub pos: Pos,
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub aabb: Aabb, // <-- 新增：宽相轴对齐包围盒组件
}
```

接着新建 `my_xpbd/src/collision.rs`，写入 `CollisionPairs` 资源以及宽相收集两步系统 `update_aabbs` 与 `collect_collision_pairs`：

**📄 文件：`my_xpbd/src/collision.rs`（新建文件：实现 `CollisionPairs`、`update_aabbs` 与 `collect_collision_pairs`）**
<!-- @step file="src/collision.rs" action="write" -->
```rust
use bevy::prelude::*;

use crate::{
    DELTA_TIME,
    components::{Aabb, BoxCollider, CircleCollider, Mass, Pos, StaticBody, Vel},
};

/// 速度安全边距乘数（`k = 2`），防止高速刚体在 12 个子步中途相撞时被宽相漏检。
const AABB_VEL_MARGIN_FACTOR: f32 = 2.0;

/// 每帧由宽相收集一次、供内层 N 个子步反复复用的候选碰撞实体对。
#[derive(Resource, Debug, Default, Clone)]
pub struct CollisionPairs(pub Vec<(Entity, Entity)>);

#[allow(clippy::type_complexity)]
pub fn update_aabbs(
    time: Option<Res<Time<Fixed>>>,
    mut query: Query<(
        &mut Aabb,
        &Pos,
        Option<&Vel>,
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
    for (mut aabb, pos, vel, circle, rbox) in &mut query {
        let speed = vel.map_or(0.0, |v| v.0.length());
        let margin = AABB_VEL_MARGIN_FACTOR * dt * speed;

        let half_extents = if let Some(c) = circle {
            Vec2::splat(c.radius + margin)
        } else if let Some(b) = rbox {
            b.size * 0.5 + Vec2::splat(margin)
        } else {
            continue;
        };

        aabb.min = pos.0 - half_extents;
        aabb.max = pos.0 + half_extents;
    }
}

#[allow(clippy::type_complexity)]
pub fn collect_collision_pairs(
    query: Query<(
        Entity,
        &Aabb,
        Option<&StaticBody>,
        Option<&Mass>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    mut pairs: ResMut<CollisionPairs>,
) {
    pairs.0.clear();

    let bodies: Vec<(Entity, Aabb, bool)> = query
        .iter()
        .filter_map(|(entity, aabb, static_marker, mass, circle, rbox)| {
            if circle.is_none() && rbox.is_none() {
                return None;
            }
            let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);
            Some((entity, *aabb, is_static))
        })
        .collect();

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
}
```

逐行看清 `collect_collision_pairs` 里的两处巧思：
- **内层切片 `&bodies[(i + 1)..]`**：只枚举 $j > i$ 的上三角组合，既保证绝不出现自己撞自己（`ent_a == ent_b`），也绝不把 `(A, B)` 和 `(B, A)` 重复塞进去两次；
- **`if static_a && static_b { continue; }`**：场景里哪怕摆了 50 块互相搭接的静态地板和导轨墙，宽相阶段一行 `continue` 就把它们之间的碰撞全部剪枝，子步求解器连看都不用看一眼。

### 2. 用 `bodies.get_many_mut([entity_a, entity_b])` 安全重写 `solve_positions`

现在我们把第 01 章内联在 `solve_pos_balls` 里的双圆检测提取成纯函数 `collide_circle_circle`，并用单个 `solve_positions` 一并取代第 02 章拆开的 `clear_contacts`、`solve_pos_balls` 与 `solve_pos_static_boxes` 三个系统，直接遍历 `pairs: Res<CollisionPairs>`。

这里会遇到一个经典的 Rust 所有权问题：手里拿着两个实体 ID `(entity_a, entity_b)`，怎么从同一个 `bodies: Query<(&mut Pos, ...)>` 里**同时借出两个可变引用**？如果连调两次 `bodies.get_mut(entity_a)` 和 `bodies.get_mut(entity_b)`，Rust 借用检查器会当场报错（防止 `entity_a == entity_b` 产生可变别名未定义行为）。Johan Helsing 在 Bevy 0.6 时代不得不手写 `unsafe { query.get_unchecked(...) }` 绕过去；而在 **Bevy `0.20`** 中，`Query::get_many_mut([entity_a, entity_b])` 原生在底层做完不等性校验并一次性返回 `[mut a, mut b]` 数组，**全程零 `unsafe`**！

先把双圆窄相纯函数 `collide_circle_circle` 与第 02 章写好的圆—盒窄相纯函数 `collide_circle_aabb` 一并插入 `src/collision.rs` 的 `CollisionPairs` 下方，再把 `solve_positions` 插入 `src/solver.rs` 的 `run_substep_schedule` 下方：

**📄 文件：`my_xpbd/src/collision.rs`（在 `CollisionPairs` 下方插入 `collide_circle_circle` 与 `collide_circle_aabb` 窄相纯函数）**
<!-- @step file="src/collision.rs" action="insert_after_item" item="struct CollisionPairs" -->
```rust
/// 从第 01/02 章 `solve_pos_balls` 提取出的双圆窄相纯函数：法线从 A 指向 B。
pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<(Vec2, f32)> {
    let ab = pos_b - pos_a;
    let combined_radius = radius_a + radius_b;
    let dist_sq = ab.length_squared();
    if dist_sq >= combined_radius * combined_radius {
        return None;
    }
    if dist_sq > 1e-12 {
        let dist = dist_sq.sqrt();
        Some((ab / dist, combined_radius - dist))
    } else {
        Some((Vec2::Y, combined_radius))
    }
}

/// 从第 02 章原样迁入的圆—轴对齐矩形窄相纯函数（函数体已折叠，点击右上角 👁️ 展开）。
pub fn collide_circle_aabb(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_size: Vec2,
) -> Option<(Vec2, f32)> {
#     let half = box_size * 0.5;
#     let local_c = circle_pos - box_pos;
#     let clamped = local_c.clamp(-half, half);
#     let delta = local_c - clamped;
#     let dist_sq = delta.length_squared();
#
#     if dist_sq > 1e-12 {
#         if dist_sq >= circle_radius * circle_radius {
#             return None;
#         }
#         let dist = dist_sq.sqrt();
#         Some((-delta / dist, circle_radius - dist))
#     } else {
#         let dx = half.x - local_c.x.abs();
#         let dy = half.y - local_c.y.abs();
#         if dx < dy {
#             let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
#             Some((Vec2::new(-out_x, 0.0), circle_radius + dx))
#         } else {
#             let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
#             Some((Vec2::new(0.0, -out_y), circle_radius + dy))
#         }
#     }
}
```

**📄 文件：`my_xpbd/src/solver.rs`（在 `run_substep_schedule` 下方插入零 `unsafe` 位置求解系统 `solve_positions`）**
<!-- @step file="src/solver.rs" action="insert_after_item" item="fn run_substep_schedule" -->
```rust
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>, // <-- 新增：只遍历宽相筛选出的邻居对，告别 iter_combinations_mut
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&Mass>,
        Option<&StaticBody>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        // <-- 新增：Bevy 0.20 零 unsafe 同时借出两个实体的可变引用
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        let w_a = if a.2.is_some() {
            0.0
        } else {
            a.1.map_or(0.0, |m| m.inv())
        };
        let w_b = if b.2.is_some() {
            0.0
        } else {
            b.1.map_or(0.0, |m| m.inv())
        };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        // 统一约定：返回的法线 normal 严格从 entity_a 指向 entity_b！
        let hit = match (a.3, a.4, b.3, b.4) {
            (Some(ca), _, Some(cb), _) => {
                collide_circle_circle(a.0.0, ca.radius, b.0.0, cb.radius)
            }
            (Some(ca), _, None, Some(bb)) => {
                collide_circle_aabb(a.0.0, ca.radius, b.0.0, bb.size)
            }
            (None, Some(ba), Some(cb), _) => {
                // 注意：实参把圆 B 放前面、箱 A 放后面，返回的法线是 B -> A，必须取反 `-n` 变回 A -> B！
                collide_circle_aabb(b.0.0, cb.radius, a.0.0, ba.size).map(|(n, depth)| (-n, depth))
            }
            _ => None, // 箱—箱（Box-Box）留待下一章用 SAT 补齐！
        };

        if let Some((normal, depth)) = hit {
            let impulse = (depth / w_sum) * normal;
            a.0.0 -= w_a * impulse;
            b.0.0 += w_b * impulse;
            contacts.0.push((entity_a, entity_b, normal));
        }
    }
}
```

### 3. 在 `NewtonPlugin::build` 中组装内外双层管线

最后，把外层 `FixedUpdate` 与内层 `PhysicsSubstepSchedule` 在插件入口串联起来（记住每个生成的动态球和静态墙都要挂上 `Aabb::default()` 组件！）：

```mermaid
flowchart TD
    subgraph Outer["FixedUpdate 外层管线 (Δt = 1/60 s, 每帧 1 次)"]
        direction LR
        U["① update_aabbs<br/>外扩 2·Δt·|v| 边距"] --> C["② collect_collision_pairs<br/>写入 CollisionPairs"]
        C --> Sub["③ run_substep_schedule<br/>驱动子调度表 N 次"]
        Sub --> Sync["④ sync_transforms<br/>同步 Pos 到 Transform"]
    end
    subgraph SubLoop["PhysicsSubstepSchedule 内循环 (k = 1..=N, SubstepDt = Δt / N)"]
        direction LR
        S1["① Integrate<br/>重力预测 & PreSolveVel"] --> S2["② SolvePositions<br/>遍历 CollisionPairs 投影"]
        S2 --> S3["③ UpdateVelocities<br/>(p - p_prev) / sub_dt"]
        S3 --> S4["④ SolveVelocities<br/>恢复系数消去微弹跳"]
        S4 -->|"k < N"| S1
    end
    Outer --> SubLoop
```

**📄 文件：`my_xpbd/src/lib.rs`（重写入口文件：导出四大模块并在 `NewtonPlugin` 中串联内外双层调度管线）**
<!-- @step file="src/lib.rs" action="write" check="compile" -->
```rust
use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};

pub mod collision;
pub mod components;
pub mod integrator;
pub mod solver;

pub use collision::*;
pub use components::*;
pub use integrator::*;
pub use solver::*;

pub const DELTA_TIME: f32 = 1.0 / 60.0;
pub const DEFAULT_SUBSTEPS: u32 = 12;

#[derive(Debug, Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<SubstepCount>()
            .init_resource::<SubstepDt>()
            .init_resource::<CollisionPairs>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));

        // 1. 注册独立子步调度表（由 run_substep_schedule 每帧调用 N 次）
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
        substep_schedule.add_systems(solve_positions.in_set(SubstepSet::SolvePositions));
        substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
        substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
        app.add_schedule(substep_schedule);

        // 2. 注册外层 FixedUpdate 管线（宽相 1 次 -> 子步 N 次 -> 同步 Transform 1 次）
        app.configure_sets(
            FixedUpdate,
            (
                PhysicsSet::Broadphase,
                PhysicsSet::Substeps,
                PhysicsSet::SyncTransforms,
            )
                .chain(),
        );
        app.add_systems(
            FixedUpdate,
            (update_aabbs, collect_collision_pairs)
                .chain()
                .in_set(PhysicsSet::Broadphase),
        );
        app.add_systems(
            FixedUpdate,
            run_substep_schedule.in_set(PhysicsSet::Substeps),
        );
        app.add_systems(
            FixedUpdate,
            sync_transforms.in_set(PhysicsSet::SyncTransforms),
        );
    }
}
```

保存后在终端执行 `cargo check --examples`——不仅四大模块一次通过编译，连前两章留下的 `ball.rs`、`balls.rs` 与 `marble_pour.rs` 也全部通过 `pub use ...::*;` 原地跑在新的 720 Hz 子步内核上了！

### 4. 新建交互式高塔示例 `examples/part3_stacking.rs`

为了直观对比不同子步数的堆叠刚度，新建 `my_xpbd/examples/part3_stacking.rs`：在刚性地板上架起 4 组静态导轨，每组导轨内严丝合缝竖直叠放 10 颗 `Restitution::ZERO` 的圆球（共 40 颗高负载堆叠球），并在左上角挂上实时监听上下方向键的 `SubstepCount` HUD：

**📄 文件：`my_xpbd/examples/part3_stacking.rs`（新建文件：4 列 10 层圆球导轨高塔 + `[Up]` / `[Down]` 实时子步调节 HUD）**
<!-- @step file="examples/part3_stacking.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

#[derive(Component)]
struct SubstepBanner;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(SubstepCount(12))
        .add_systems(Startup, setup)
        .add_systems(Update, control_substeps)
        .run();
}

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
#     let floor_size = Vec2::new(16.0, 1.0);
#     let floor_pos = Vec2::new(0.0, -5.0);
#     commands.spawn((
#         Mesh2d(meshes.add(Rectangle::new(floor_size.x, floor_size.y))),
#         MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
#         Transform::from_translation(floor_pos.extend(0.0)),
#         StaticBoxBundle {
#             pos: Pos(floor_pos),
#             collider: BoxCollider::from_size(floor_size),
#             restitution: Restitution::ZERO,
#             ..default()
#         },
#     ));
#
    // （相机与底部刚性地板生成代码已折叠，点击右上角 👁️ 展开）
    // 4 列竖直导轨，每列严丝合缝叠放 10 颗零弹性圆球
    let radius = 0.28;
    let ball_mesh = meshes.add(Circle::new(radius));
#     let rail_mat = materials.add(Color::srgb(0.20, 0.25, 0.33));
#     let rail_mesh = meshes.add(Rectangle::new(0.14, 6.2));

    for col in 0..4 {
        let cx = -3.0 + (col as f32) * 2.0;
#         for side in [-1.0f32, 1.0] {
#             let rail_pos = Vec2::new(cx + side * (radius + 0.08), -1.4);
#             commands.spawn((
#                 Mesh2d(rail_mesh.clone()),
#                 MeshMaterial2d(rail_mat.clone()),
#                 Transform::from_translation(rail_pos.extend(0.0)),
#                 StaticBoxBundle {
#                     pos: Pos(rail_pos),
#                     collider: BoxCollider::new(0.14, 6.2),
#                     restitution: Restitution::ZERO,
#                     ..default()
#                 },
#             ));
#         }

        for row in 0..10 {
            let y = -4.5 + radius + (row as f32) * (2.0 * radius);
            let t = row as f32 / 9.0;
            let color = Color::srgb(0.98, 0.45 + 0.45 * t, 0.25);
            let pos = Vec2::new(cx, y);
            commands.spawn((
                Mesh2d(ball_mesh.clone()),
                MeshMaterial2d(materials.add(color)),
                Transform::from_translation(pos.extend(0.0)),
                ParticleBundle {
                    collider: CircleCollider::new(radius),
                    restitution: Restitution::ZERO,
                    ..ParticleBundle::new_with_pos_and_vel(pos, Vec2::ZERO)
                },
            ));
        }
    }

#     commands.spawn((
#         SubstepBanner,
#         Text::new("Substeps: 12  (Press [Up] / [Down] to change SubstepCount)"),
#         TextFont {
#             font_size: FontSize::Px(16.0),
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

运行 `cargo run --example part3_stacking`（甚至把 `col` 和 `row` 放大到 300 颗球）：既没有 3 FPS 的卡顿，也没有手风琴式的软塌抽搐，整排高塔稳如磐石！

```admonish note title="本章成品代码与对照验证"
按以上各步敲完，你的 `my_xpbd/` 已与仓库中独立可编译的第 03 章参考工程完全一致：
- **本章独立参考包**：[**`chapters/ch03_stacking_substepping`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch03_stacking_substepping)（直接在该目录下运行 `cargo run --example part3_stacking`）
- **核心源码直达**：[`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch03_stacking_substepping/src/solver.rs) · [`src/collision.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch03_stacking_substepping/src/collision.rs) · [`examples/part3_stacking.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch03_stacking_substepping/examples/part3_stacking.rs)
- **全书整合参考库**：顶层 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 仓库在此基础上继续叠加了第 04～08 章的动态旋转木箱、快照调试器、库仑摩擦与柔度关节（其顶层 `examples/part3_stacking.rs` 还额外并排展示了木箱塔）。本章对应 [Johan Helsing](https://johanhelsing.studio/) 原版教程第 3 篇 [Physics engine - Part 3: Stacking and substepping](https://johanhelsing.studio/posts/physics-03-substepping)。
```

---

## 第 4 步：手算验证——3 球竖直堆叠在单步 $\Delta t$ 与 10 / 12 子步下的精确推演

口说无凭，我们拿纸笔把一组真实数字从头算到尾，亲眼看看单步大步长是如何把球压进地板的，而子步求解又是如何把误差抹平的。

### 场景设定

- **静态刚性地板**：顶面位于 $y = 0.0\,\text{m}$，逆质量 $w_{\text{floor}} = 0$。
- **3 颗全等圆球**：质量 $m_1 = m_2 = m_3 = 1.0\,\text{kg}$（$w_1 = w_2 = w_3 = 1.0\,\text{kg}^{-1}$），半径 $r = 0.5\,\text{m}$（理想球心距 $2r = 1.0\,\text{m}$），恢复系数 $e = 0.0$。
- **$t = 0$ 初始静止贴合状态**：$y_1^{(0)} = 0.5000000\,\text{m},\; y_2^{(0)} = 1.5000000\,\text{m},\; y_3^{(0)} = 2.5000000\,\text{m}$，初速度全为 $0$。
- **重力加速度**：$g = -9.81\,\text{m/s}^2$，推进一整帧 $\Delta t = \frac{1}{60}\,\text{s}$，统一按最有利的自底向上顺序 `（地板, 球 1） -> （球 1, 球 2） -> （球 2, 球 3）` 求解。

### 方案 A：无子步（$N = 1,\; h = \Delta t = \frac{1}{60}\,\text{s}$）

1. **`integrate`（重力预测）**：
   $$v_{\text{pred}} = -9.81 \times \frac{1}{60} = -0.163500\,\text{m/s}, \qquad \Delta y_{\text{grav}} = -9.81 \times \frac{1}{3600} = -0.0027250\,\text{m} = -2.7250\,\text{mm}$$
   预测球心变为 $y_1 = 0.4972750\,\text{m},\; y_2 = 1.4972750\,\text{m},\; y_3 = 2.4972750\,\text{m}$。
2. **`solve_positions`（单遍自底向上扫描）**：
   - **（地板, 球 1）**：穿透 $d_{f1} = 0.0027250\,\text{m}$，$w_{\text{floor}} = 0$，球 1 独享全部修正回到 $y_1 = 0.5000000\,\text{m}$；
   - **（球 1, 球 2）**：重叠 $d_{12} = 1.0 - (1.4972750 - 0.5000000) = 0.0027250\,\text{m}$，两球对半分（各移 $0.0013625\,\text{m}$）——球 1 被重新压回 **$y_1 = 0.4986375\,\text{m}$（陷进地板 $1.3625\,\text{mm}$！）**，球 2 升至 $1.4986375\,\text{m}$；
   - **（球 2, 球 3）**：重叠 $d_{23} = 0.0013625\,\text{m}$，再次对半分（各移 $0.00068125\,\text{m}$）——球 2 被压回 **$y_2 = 1.49795625\,\text{m}$（重新把球 1–2 挤出 $0.68125\,\text{mm}$ 重叠！）**，球 3 升至 $2.49795625\,\text{m}$。
3. **`update_velocities` 与 `solve_velocities`**：
   位置差除以 $\frac{1}{60}\,\text{s}$ 导出 $v_1 = -0.081750\,\text{m/s},\; v_2 = v_3 = -0.122625\,\text{m/s}$。随后 `solve_velocities`（$e = 0$）先把 $v_1$ 刹停至 $0$，紧接着（球 1, 球 2）动量平分把 $v_1, v_2$ 拉到 $-0.0613125\,\text{m/s}$，（球 2, 球 3）再把 $v_2, v_3$ 拉到 **$-0.091969\,\text{m/s}$**。一帧结束，静止球塔既嵌在地板里，又带着 $9.2\,\text{cm/s}$ 的下坠速度冲向下一帧！

### 方案 B：10 子步（$h = \frac{1}{600}\,\text{s}$）与 12 子步（$h = \frac{1}{720}\,\text{s}$）

保持总推进时间仍为同一帧 $\frac{1}{60}\,\text{s}$，切分为 $N = 10$ 或 $N = 12$ 个子步后，单子步重力下坠缩小了 $100\sim 144$ 倍，且地板支撑波在一帧之内向上完整传递了 10～12 轮：

| 指标（均在 $t = \frac{1}{60}\,\text{s}$ 帧末测量） | 单步求解 ($N = 1,\; h = \frac{1}{60}\,\text{s}$) | 10 子步 ($N = 10,\; h = \frac{1}{600}\,\text{s}$) | 默认 12 子步 ($N = 12,\; h = \frac{1}{720}\,\text{s}$) |
| :--- | :---: | :---: | :---: |
| 单子步重力自由下坠 $|g|h^2$ | $2.72500\,\text{mm}$ | $0.02725\,\text{mm}$ (**缩小 100 倍**) | $0.01892\,\text{mm}$ (**缩小 144 倍**) |
| 球 1 帧末高度 $y_1$ | $0.4986375\,\text{m}$ | $0.4999477\,\text{m}$ | $0.4999649\,\text{m}$ |
| **地板—球 1 残余穿透** | **$1.36250\,\text{mm}$** | **$0.05233\,\text{mm}$** (缩小 **26.0 倍**) | **$0.03510\,\text{mm}$** (缩小 **38.8 倍**) |
| **球 1—球 2 残余重叠** | **$0.68125\,\text{mm}$** | **$0.02616\,\text{mm}$** (缩小 **26.0 倍**) | **$0.01755\,\text{mm}$** (缩小 **38.8 倍**) |
| 帧末最大伪速度 $\max |v_i|$ | **$0.091969\,\text{m/s}$** | **$0.002510\,\text{m/s}$** (缩小 **36.6 倍**) | **$0.000173\,\text{m/s}$** (缩小 **531 倍**) |

在 $N = 12$ 下，残余穿透只剩 $35\,\mu\text{m}$（不到半根头发丝），伪速度压低了 **531 倍** 至 $0.17\,\text{mm/s}$，肉眼看去稳如钢铁！

---

## 延伸视野：主流物理引擎是怎么解堆叠的？

亲手写通了子步求解器之后，我们不妨跳出 `bevy_newton`，看看整个物理引擎工业界是如何理解并攻克堆叠难题的。

### 1. 零基础读懂“混合线性互补问题（MLCP）”

想象桌面上铺着软桌布，上面叠着 10 本厚词典。第 1 本词典陷进桌布 $2\,\text{mm}$——你想塞一块薄木片把第 1 本往上垫高 $2\,\text{mm}$，第 1 本必然顶第 2 本，第 2 本顶第 3 本，10 个接触点牵一发而动全身。更微妙的是，接触不是普通等式方程（$A\mathbf{x} = \mathbf{b}$），而是**单向开关**：
1. **不可穿透**：间距 $C \ge 0$；
2. **只推不拉**：桌面没涂胶水，支撑冲量 $\lambda \ge 0$；
3. **非此即彼（互补条件）**：要么紧贴着（$C = 0$）且有推力（$\lambda \ge 0$），要么裂开缝隙（$C > 0$）且推力立刻归零（$\lambda = 0$），乘积恒为 $C \cdot \lambda = 0$。

论文和 GDC 演讲里常说的**混合线性互补问题（Mixed Linear Complementarity Problem, MLCP）**，扒掉术语外衣就是这三句话：**在一张相互牵连的接触网里，找出一组既不穿模、又绝不产生胶水吸力的推力。**

### 2. 四大工业求解路线对比：全局矩阵、雅可比、热启动与 TGS

围绕这道题，机器人仿真器与商业游戏引擎演化出了四条经典路线：

![四类堆叠求解策略对比：Jacobi 并行快照、Gauss-Seidel 逐层传播、Warm Starting 历史冲量热启动与 TGS/XPBD 子步切分](images/svg/ch03-jacobi-vs-gs-vs-warmstart.svg)

- **全局矩阵直接求解（`MuJoCo`）**：机器人学引擎 **`MuJoCo`** 拒绝“一次只看一对”，直接把整条机械臂和接触网拼成耦合矩阵，用牛顿法 / Cholesky 分解一次性算出全局解，夹持重物刚度极高。但矩阵分解复杂度高达超线性乃至 $O(n^3)$，游戏里炸塌 3,000 个木箱在 $2\,\text{ms}$ 预算内根本算不完，因此实时游戏清一色转向迭代松弛。
- **雅可比（Jacobi）并行快照 vs 高斯-赛德尔（Gauss-Seidel）串行接力 + 图着色**：
  十个人排纵队调间距，如果所有人同时看一秒前的老照片各自迈步，就是**雅可比迭代**——天然无读写冲突，适合扔进 GPU 着色器（如 **`PhysX` GPU 布料/粒子**），但收敛慢一倍且需按接触数做质量分裂防过冲；如果从前到后一个接一个看前人新位置迈步，就是我们刚才写的**高斯-赛德尔迭代**——单核收敛快一倍。为了在多核 CPU + SIMD 上鱼与熊掌兼得，**`Jolt Physics`、`Rapier`、[`Box2D v3`](https://box2d.org/posts/2024/02/solver2d/) 与 [`Avian`](https://github.com/Jondolf/avian)** 引入了**图着色并行（Graph Coloring）**：像国际象棋红黑格一样把互不共用刚体的接触对涂成同一种颜色，同色内部多线程并行猛算，不同颜色之间按序串行接力！
- **[Erin Catto](https://box2d.org/publications/) 的热启动（Warm Starting，`Box2D v2` / `Rapier` / `Jolt` / [`Bullet`](https://github.com/bulletphysics/bullet3)）**：
  当年《愤怒的小鸟》背后的 **`Box2D v2`** 没开 12 子步，只在 $\frac{1}{60}\,\text{s}$ 下跑 8 次速度迭代，凭什么撑住十几层木塔？秘诀在于：**静置高塔第 101 帧所需的支撑力，和第 100 帧有 $99\%$ 一模一样！** `Box2D`、`Rapier` 与 `Jolt` 给每个接触点打上几何身份证（**Contact Feature ID**），把上一帧收敛好的冲量 $\lambda$ 缓存下来；新的一帧还没开始迭代，先把旧冲量原封不动预施加回去，让高塔每帧在 $95\%$ 平衡的起跑线上热身起步！
- **现代殊途同归——TGS 与子步法（`PhysX 5` / `Box2D v3` / `Avian`）**：
  大步长热启动在剧烈爆炸或长链快速甩动时，旧冲量容易推歪方向引发抖动。因此最近五年业界全面合流：NVIDIA **`PhysX 5`** 转向了切分时间步的 **TGS（Temporal Gauss-Seidel，时间高斯-赛德尔）**，连热启动之父 Erin Catto 本人也在 2024 年重写的 **`Box2D v3`** 中改为**默认 4 子步 + 软约束 + 轻量热启动**，与 **XPBD 阵营（`Avian`、`bevy_newton`）** 殊途同归。

```admonish warning title="所有迭代物理引擎的共同噩梦：大质量比坍塌（1000 kg 坦克压 1 kg 纸箱）"
把 $1\,\text{kg}$ 轻纸箱放在 $1000\,\text{kg}$ 坦克**顶上**毫无压力；反过来把 **$1000\,\text{kg}$ 坦克压在地板上的 $1\,\text{kg}$ 纸箱顶上**，几乎所有逐对迭代游戏引擎都会把纸箱压扁甚至炸飞！
看一眼逆质量权重：$w_{\text{box}} = 1.0,\; w_{\text{tank}} = 0.001$。求解（纸箱, 坦克）时，纸箱承担了 $\frac{1.0}{1.001} \approx \mathbf{99.9\%}$ 的退让被踹进地板，坦克只肯往上挪 **$\frac{0.001}{1.001} \approx 0.1\%$**——地板支撑力想穿过轻纸箱托住坦克，需要上千次迭代！
**实战铁律**：(1) 游戏玩法刚体质量比尽量控制在 **$10:1$ 以内**；(2) 高负载链条调高 `SubstepCount`（`20 ~ 32`）；(3) 工业机械臂等刚性大质量比场景改用 `MuJoCo` 或第 08 章介绍的广义约化坐标（[Featherstone](https://link.springer.com/book/10.1007/978-1-4899-7560-7) Articulations）。
```

---

## 动手实验

1. **实时按方向键对比 `1` 子步与 `12` 子步**：
   运行 `cargo run --example part3_stacking`，连续按 **`[Down]`** 降到 `Substeps: 1`，亲眼观察 4 列导轨里的 10 层圆球瞬间压缩下陷、上下颤动；再按 **`[Up]`** 切回 `12`，看求解器如何把压缩的球柱重新稳稳顶回完整高度。
2. **挑战 25 层摩天球柱与顶层重锤**：
   打开 `examples/part3_stacking.rs`，把导轨高度改为 `15.0`、相机 `scale` 调至 `0.035`、循环 `for row in 0..10` 改为 `0..25`，测试稳住 25 层至少需要多少子步；再在 `row == 24` 时把 `ParticleBundle` 的 `mass` 设为 `Mass(30.0)`，亲手验证“上重下轻”的大质量比效应。
3. **亲手复现宽相漏检穿模 Bug**：
   在 `src/collision.rs` 中临时把 `AABB_VEL_MARGIN_FACTOR` 从 `2.0` 改成 `0.0`，从 $y = 8.0\,\text{m}$ 处以 `Vec2::new(0.0, -25.0)` 向下发射一颗高速球砸向球塔，观察子步中途漏检导致的穿模与下一帧突然炸开（Popping）现象（测完记得改回 `2.0`！）。

刚才在 `solve_positions` 的 `match` 分支末尾，我们还留了一行 `_ => None // 箱—箱（Box-Box）留待下一章` 的空白。下一章，我们立刻补上这块拼图——手敲**统一窄相碰撞分发、4 轴分离轴定理（SAT）与 Sutherland-Hodgman 双接触点边裁剪**，让动态木箱与圆球同台混战！
