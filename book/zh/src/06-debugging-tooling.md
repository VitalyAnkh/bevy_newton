# 物理调试器、单步执行与快照回放

<!-- toc -->

在第 5 章结束时，我们亲手敲出来的物理引擎已经能跑通带旋转的圆球与木箱混战（`examples/part5_spinning.rs`）。但只要你试着继续改几行窄相碰撞代码，很快就会撞上物理开发里最让人抓狂的一幕：程序前两秒跑得好好的，第 142 帧画面一切正常，到了第 143 帧，屏幕上的木箱突然原地人间蒸发——查一下坐标，它已经飞到了地下 `y = -7.31 m`，向下速度飙到了 `-710 m/s`（超过两倍音速）。

为什么在 60 FPS 的实时画面里几乎不可能靠肉眼或 `println!` 抓到这类物理 Bug？算一笔账就明白了。假设半高 $0.50\,\text{m}$ 的动态木箱 $A$ 正以 $v_y = -0.50\,\text{m/s}$ 落向顶面位于 $y = 0.50\,\text{m}$ 的静态平台 $B$（接触阈值 $y = 1.00\,\text{m}$）。第 142 帧结束时木箱中心在 $y = 0.995\,\text{m}$，仅有 $5\,\text{mm}$ 轻微重叠。按我们的 **A -> B** 法线约定，正确法线应朝下指向平台 $\mathbf{n} = (0, -1)$，从而沿 $-\mathbf{n} = (0, +1)$ 把木箱向上推离地板；假如分离轴（SAT）符号写反成了 $\mathbf{n} = (0, +1)$，反手把木箱**向下**摁进地板，看看接下来**仅仅一帧**（$\Delta t = 1/60\,\text{s}$，内部连跑 12 个子步，$h = 1/720\,\text{s}$）内会发生什么：

| 子步序号 | 重力预测位置 $y_{\text{pred}}$ ($\text{m}$) | 穿透深度 $d$ ($\text{m}$) | 错误法线修正后 $y_{\text{solved}}$ ($\text{m}$) | 反推导出速度 $v_y$ ($\text{m/s}$) |
| :---: | :---: | :---: | :---: | :---: |
| 1 | `0.994287` | `0.005713` | `0.988573` | `-4.627` |
| 2 | `0.982128` | `0.017872` | `0.964255` | `-17.509` |
| 3 | `0.939918` | `0.060082` | `0.879836` | `-60.781` |
| 4 | `0.795399` | `0.204601` | `0.590798` | `-208.108` |
| 5 | `0.301740` | `0.698260` | `-0.396520` | `-710.869` |
| 12 | `-7.308277` | （已穿出底面） | `-7.308277` | `-710.964` |

仅仅 5 个子步（不到 7 毫秒），`update_velocities` 就把错误方向的位移修正放大成了两倍音速，赶在第 143 帧渲染器画出一丁点像素前就把整块平台击穿了！而往终端打日志每秒会喷出 $100 \times 12 \times 60 = 72{,}000$ 行文本。在继续手敲第 7 章的摩擦力之前，我们必须先花一章时间，亲手给引擎装上一套“显微镜 + 时光机”调试插件 `NewtonDebugPlugin`。

### 本章手敲路线图与目录结构

我们将分 4 步把这套零外部 UI 依赖的交互式物理调试器敲进 `my_xpbd` 工程：
1. **Step 1 — 冻结时间与逐帧单步**：在 `src/components.rs`、`src/solver.rs` 与 `src/lib.rs` 中敲入 `PhysicsPaused`、`PhysicsStepOnce`、`physics_should_run` 与 `consume_step_once`，用 `Space` 暂停物理、用 `S` 精确单步推进一帧；
2. **Step 2 — 矢量透视线框与鼠标弹弓**：升级 `src/solver.rs` 的 `SolvedContact` 导出接触点与深度，新建 `src/debug.rs` 分步手敲 `DebugGizmoConfig`、`draw_physics_gizmos`（碰撞框、圆球旋转辐条线、速度箭头、黄色 AABB 与接触法线）以及 `debug_mouse_slingshot` 鼠标弹弓；
3. **Step 3 — 确定性 JSON 世界快照**：在 `Cargo.toml` 中引入 `serde` 与 `serde_json`，手敲 `PhysicsSnapshot::capture` 与 `restore`，攻克 `Entity` 确定性排序与重生代数（Generation）陷阱；
4. **Step 4 — 组装 `NewtonDebugPlugin` 并实战抓虫**：挂载独占世界键盘控制系统 `debug_keyboard_controls` 与实时 HUD，跑通 `examples/part6_debugging.rs`，三步揪出“第 142 帧法线反号”真凶，并用新弹弓和旋转辐条线发现“冰面滑行”线索。

完成本章后，你的 `my_xpbd/` 工作区目录结构如下：

```text
my_xpbd/
├── Cargo.toml                  # [本章修改] 引入 serde 与 serde_json 序列化依赖
├── src/
│   ├── lib.rs                  # [本章修改] 注册类型反射、暂停门控与 debug 模块
│   ├── components.rs           # [本章修改] 新增 PhysicsPaused/StepOnce，补齐 Reflect/Serialize
│   ├── rotation.rs             # [本章修改] 为 Rot 与 PrevRot 补齐 Reflect/Serialize
│   ├── collision.rs            # [本章修改] 为 ContactPoint/ContactManifold 派生 Serialize
│   ├── integrator.rs           # (沿用第 5 章)
│   ├── solver.rs               # [本章修改] 新增暂停门控函数，SolvedContact 导出接触点与深度
│   ├── builders.rs             # (沿用第 5 章)
│   └── debug.rs                # [本章新增] Gizmos 线框、鼠标弹弓、JSON 快照与调试 HUD
└── examples/
    ├── ball.rs .. part5_spinning.rs
    └── part6_debugging.rs      # [本章新增] 交互式物理调试检视器与破坏球沙盒
```

![物理调试检视器：碰撞体线框、速度向量、接触法线与时间步控制](images/ch06-debug-inspector.png)

---

## Step 1：手敲暂停与逐帧单步控制（`PhysicsPaused` & `PhysicsStepOnce`）

在 [Johan Helsing](https://johanhelsing.studio/) 写于 2022 年（Bevy 0.6）的[原版第 6 篇教程](https://johanhelsing.studio/posts/physics-06-debugging)中，他引入了第三方编辑器插件 [`bevy_editor_pls`](https://github.com/jakobhellermann/bevy_editor_pls) 和 [`bevy_snap`](https://github.com/johanhelsing/bevy_snap)，并在自定义累加器里手写 `ShouldRun::YesAndCheckAgain` 控制暂停。经历过 Bevy 升级的开发者都知道重型第三方 UI 插件经常落后主版本数月无法编译；而在现代 [**Bevy 0.20**](https://bevyengine.org/) 中，内置的 `FixedUpdate` 条件门控（`.run_if(...)`）、原生 `Gizmos` 和 [`serde_json`](https://docs.rs/serde_json) 足够直接用两百行纯正 Bevy 代码造出更轻快的专用调试器。

暂停物理模拟有一条铁律：**只能冻住 `FixedUpdate` 里的物理求解器，绝不能冻住 `Update` 里的相机、键盘监听和线框渲染。**

![调试循环、单步状态机与快照数据流](images/svg/debug-gizmo-frame-loop.svg)

### 1. 添加暂停与单步控制资源

打开 `src/components.rs`，在文件最末尾追加两个轻量级全局控制资源 `PhysicsPaused` 与 `PhysicsStepOnce`：

**📄 文件：`my_xpbd/src/components.rs`（在文件末尾追加 `PhysicsPaused` 与 `PhysicsStepOnce`）**
<!-- @step file="src/components.rs" action="append" -->
```rust
/// 控制 `FixedUpdate` 物理求解器是否处于暂停状态。
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Resource)]
pub struct PhysicsPaused(pub bool);

impl PhysicsPaused {
    #[inline]
    pub fn is_paused(self) -> bool {
        self.0
    }

    #[inline]
    pub fn pause(&mut self) {
        self.0 = true;
    }

    #[inline]
    pub fn resume(&mut self) {
        self.0 = false;
    }

    #[inline]
    pub fn toggle(&mut self) {
        self.0 = !self.0;
    }
}

/// 当 [`PhysicsPaused`] 处于激活状态且该标志为 `true` 时，精确推进一个固定物理主步。
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

impl PhysicsStepOnce {
    #[inline]
    pub fn request(&mut self) {
        self.0 = true;
    }
}
```

### 2. 编写运行条件门控与单步消费系统

接着打开 `src/solver.rs`，先在文件顶部的 `use crate::{ ... };` 导入列表里补上 `PhysicsPaused` 与 `PhysicsStepOnce`：

**📄 文件：`my_xpbd/src/solver.rs`（更新顶部 `use crate::{ ... };` 导入列表，加入 `PhysicsPaused` 与 `PhysicsStepOnce`）**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Gravity, Mass, MomentOfInertia,
        PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, Restitution,
        StaticBody, SubstepCount, SubstepDt, Vel,
    },
    rotation::Rot,
};
```

紧接着在 `src/solver.rs` 的 `pub struct Contacts` 下方插入两个短小但极其关键的调度函数：

**📄 文件：`my_xpbd/src/solver.rs`（紧跟在 `pub struct Contacts` 下方插入）**
<!-- @step file="src/solver.rs" action="insert_after_item" item="struct Contacts" -->
```rust
/// 门控 `FixedUpdate` 物理系统的运行条件（暂停时仅在请求单步时放行）。
pub fn physics_should_run(paused: Res<PhysicsPaused>, step_once: Res<PhysicsStepOnce>) -> bool {
    !paused.0 || step_once.0
}

/// 在单步物理帧末尾清零 [`PhysicsStepOnce`]，确保执行完一帧后自动回到暂停态。
pub fn consume_step_once(mut step_once: ResMut<PhysicsStepOnce>) {
    if step_once.0 {
        step_once.0 = false;
    }
}
```

然后打开 `src/lib.rs`，更新 `impl Plugin for NewtonPlugin`：初始化这两个控制资源，用 `.run_if(physics_should_run)` 门控整条 `FixedUpdate` 管线，并把 `consume_step_once` 串在 `PhysicsSet::SyncTransforms` 阶段的末尾（未改动的第 5 章子步调度代码已折叠，点击代码块右上角 `👁️` 可展开完整实现；敲完可运行 `cargo check` 校验编译）：

**📄 文件：`my_xpbd/src/lib.rs`（替换 `impl Plugin for NewtonPlugin`，挂上暂停门控与单步消费）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<PhysicsPaused>()
            .register_type::<PhysicsStepOnce>();

        app.init_resource::<Gravity>()
            .init_resource::<SubstepCount>()
            .init_resource::<SubstepDt>()
            .init_resource::<PhysicsPaused>()
            .init_resource::<PhysicsStepOnce>()
            .init_resource::<CollisionPairs>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));

        // ...（第 5 章 PhysicsSubstepSchedule 4 阶段子步管线保持不变，点击右上角 👁️ 展开）...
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
            (sync_transforms, consume_step_once)
                .chain()
                .in_set(PhysicsSet::SyncTransforms),
        );
    }
}
```

### 逐行拆解：为什么 `consume_step_once` 绝不能放在 `Update` 里？

这几行调度代码看似简单，藏着一个新手十有八九会踩的跨时钟陷阱——我们一行行看明白：

1. **条件表达式 `!paused.0 || step_once.0`**：
   - 正常运行时 `paused.0 == false`，条件恒为 `true`，`FixedUpdate` 按 60 Hz 持续推进；
   - 按下 `Space` 后 `paused.0 = true` 且 `step_once.0 == false`，条件返回 `false`，`Broadphase -> Substeps -> SyncTransforms` 整条链全部跳过，刚体坐标与速度冻结在原地；
   - 按下 `S` 键单步时，我们在键盘系统里把 `paused.0` 设为 `true`、同时把 `step_once.0` 设为 `true`。此时条件临时变为 `true`，放行物理管线。
2. **为什么 `consume_step_once` 必须挂在 `FixedUpdate` 的末尾，而不能挂在 `Update` 的末尾？**
   拿一台 **144 Hz 高刷显示器**算一下时间轴就全清楚了：渲染循环 `Update` 每 `6.94 ms` 跑一次，而物理时钟 `Time<Fixed>` 每攒够 `16.67 ms` 才跑一次 `FixedUpdate`。
   - 假如你把 `consume_step_once` 放在 `Update` 帧末：你在第 1 个渲染帧（累计 `6.94 ms < 16.67 ms`）按下了 `S` 键置位 `step_once.0 = true`；这一帧 `FixedUpdate` 压根还没到钟点触发，帧末的 `Update` 就先把 `step_once.0` 清成 `false` 吞掉了！结果你连按两三次 `S` 键画面才动一下。
   - 反过来，假如某帧电脑卡了一下（`35 ms`），一次渲染帧内 Bevy 会连跑 **2 次** `FixedUpdate` 追赶时间。因为 `consume_step_once` 就绑在 `FixedUpdate` 自身的 `SyncTransforms` 尾巴上，第 1 次 `FixedUpdate` 跑完 12 个子步并同步完 `Transform` 的下一微秒，就会立刻把 `step_once.0` 关回 `false`；紧接着第 2 次 `FixedUpdate` 检查 `physics_should_run` 时已经被精准拦下！无论显示器是 30 Hz 还是 240 Hz，按一次 `S` **不多不少，严格推进唯一一个主物理步（12 个子步）**。

![渲染帧 Update、固定步长时钟与 12 子步 PhysicsSubstepSchedule 时间轴](images/svg/fixedupdate-substep-timeline.svg)

配合稍后实现的 `K` / `L` 快照键，我们的单步状态机如下：

```mermaid
stateDiagram-v2
    [*] --> Running: 启动引擎
    Running --> Paused: 按下 Space (PhysicsPaused = true)
    Paused --> Running: 按下 Space (PhysicsPaused = false)
    Paused --> StepOnce: 按下 S 或右方向键 (PhysicsStepOnce = true)
    Running --> StepOnce: 按下 S 或右方向键 (自动置 PhysicsPaused = true)
    StepOnce --> Paused: 执行完 1 次 FixedUpdate (12 子步) 后 consume_step_once 清零标志
    Paused --> Paused: 按下 K 保存 JSON 快照 / 按下 L 恢复快照并刷新 Gizmos
```

---

## Step 2：手敲 `Gizmos` 矢量透视图层与鼠标弹弓（`src/debug.rs`）

现在引擎能随时按 `Space` 定格、按 `S` 单步推进了。但只靠屏幕上的彩色矩形（`Mesh2d`），我们依然像蒙着眼睛排障：看不到刚体瞬时速度有多快、圆球有没有自转、更看不到碰撞那一刻接触法线到底朝哪边指。接下来我们把底层物理矢量全部画到屏幕上。

### 1. 升级 `SolvedContact` 导出世界接触点与穿透深度

在第 5 章中，`solve_positions` 为了给速度恢复系数（Restitution）传参，只记录了实体对、力臂 `r_a` / `r_b` 和接触法线 `normal`。为了让屏幕上的调试图层能直接标出接触发生的具体坐标，我们打开 `src/solver.rs`，先给 `SolvedContact` 补上世界空间接触点 `point` 与穿透深度 `penetration`：

**📄 文件：`my_xpbd/src/solver.rs`（替换 `pub struct SolvedContact` 定义）**
<!-- @step file="src/solver.rs" action="replace_item" item="struct SolvedContact" -->
```rust
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub point: Vec2,       // <-- Ch 06 新增：世界空间接触点（供珊瑚红圆点绘制）
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub normal: Vec2,
    pub penetration: f32,  // <-- Ch 06 新增：当前穿透深度
}
```

随后更新 `src/solver.rs` 中的 `solve_positions`：前半段第 5 章的窄相检测与法向位置投影原封不动（已折叠），只需在末尾压入 `SolvedContact` 的循环里算出双边锚点中点 `world_pt = 0.5 * ((pos_a + r_a_final) + (pos_b + r_b_final))`，并填进 `point` 与 `penetration`：

**📄 文件：`my_xpbd/src/solver.rs`（更新 `pub fn solve_positions` 末尾循环以导出 `point` 与 `penetration`）**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" check="compile" -->
```rust
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();
    // ...（第 5 章窄相检测与 Catto 双点法向投影保持不变，点击右上角 👁️ 展开完整函数）...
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
#         let mut point_lambdas = vec![0.0f32; pt_count];
#         let mut total_lambda = 0.0f32;
#         let micro_passes = if pt_count > 1 { 4 } else { 1 };
#
#         for _ in 0..micro_passes {
#             if pt_count == 2 {
#                 let (lra0, lrb0, _) = local_anchors[0];
#                 let (lra1, lrb1, _) = local_anchors[1];
#                 let (ra0, rb0) = (rot_a.rotate_vec(lra0), rot_b.rotate_vec(lrb0));
#                 let (ra1, rb1) = (rot_a.rotate_vec(lra1), rot_b.rotate_vec(lrb1));
#
#                 let d0 = ((pos_a + ra0) - (pos_b + rb0)).dot(normal);
#                 let d1 = ((pos_a + ra1) - (pos_b + rb1)).dot(normal);
#
#                 let (rn_a0, rn_b0) = (cross_2d(ra0, normal), cross_2d(rb0, normal));
#                 let (rn_a1, rn_b1) = (cross_2d(ra1, normal), cross_2d(rb1, normal));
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
#                 let (mut dl0, mut dl1, mut solved_block) = (0.0f32, 0.0f32, false);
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
#                     let (imp0, imp1) = (dl0 * normal, dl1 * normal);
#                     let imp_total = imp0 + imp1;
#                     pos_a -= inv_mass_a * imp_total;
#                     pos_b += inv_mass_b * imp_total;
#                     if inv_inertia_a > 0.0 {
#                         let dtheta_a =
#                             -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                         rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
#                     }
#                     if inv_inertia_b > 0.0 {
#                         let dtheta_b =
#                             inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#                         rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
#                     }
#                     point_lambdas[0] += dl0;
#                     point_lambdas[1] += dl1;
#                     total_lambda += dl_sum;
#                 }
#             } else if pt_count == 1 {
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
#             }
#         }
#
#         if total_lambda <= 0.0 {
#             continue;
#         }
#
        for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
            if point_lambdas[idx] <= 0.0 {
                continue;
            }
            let (r_a_final, r_b_final) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
            let world_pt = 0.5 * ((pos_a + r_a_final) + (pos_b + r_b_final));
            contacts.0.push(SolvedContact {
                entity_a,
                entity_b,
                point: world_pt,
                r_a: r_a_final,
                r_b: r_b_final,
                normal,
                penetration: init_depth,
            });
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

因为 `Contacts` 资源只有在 `solve_positions` 运行时才会被清空重建，所以一旦物理进入暂停态，`Update` 里的渲染系统就能稳稳读到最后一帧定格的接触流形！

### 2. 新建 `src/debug.rs` 手敲配置开关与矢量线框绘制系统

现在新建 `src/debug.rs`。我们分两小步敲入：先写入图层开关资源 `DebugGizmoConfig`（控制碰撞框、速度箭头、接触法线、质心坐标轴与宽相 AABB 的显隐及缩放比例）以及 HUD 和鼠标弹弓的状态标记：

**📄 文件：`my_xpbd/src/debug.rs`（新建文件：写入 `DebugGizmoConfig` 与调试状态结构体）**
<!-- @step file="src/debug.rs" action="write" -->
```rust
// ...（Bevy 调色板、Isometry2d 与本 crate 组件导入已折叠，点击右上角 👁️ 展开）...
# use std::path::{Path, PathBuf};
#
# use bevy::{
#     color::palettes::css::{AQUA, CORAL, GOLD, LIME, MAGENTA, ORANGE_RED, SLATE_GRAY, WHITE},
#     math::{Isometry2d, Rot2},
#     prelude::*,
# };
#
# use crate::{
#     builders::{DynamicBoxBuilder, DynamicCircleBuilder},
#     collision::update_aabbs,
#     components::{
#         Aabb, AngVel, BoxCollider, CircleCollider, Collider, DynamicBody, Gravity, Mass,
#         MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
#         Restitution, StaticBody, SubstepCount, Vel,
#     },
#     integrator::sync_transforms,
#     rotation::{PrevRot, Rot},
#     solver::Contacts,
# };
#
#[derive(Resource, Debug, Clone)]
pub struct DebugGizmoConfig {
    pub show_colliders: bool,
    pub show_velocities: bool,
    pub show_contacts: bool,
    pub show_com_axes: bool,
    pub show_aabbs: bool,
    pub velocity_scale: f32,
    pub normal_scale: f32,
    pub enable_controls: bool,
    pub enable_mouse_spawn: bool,
    pub enable_hud: bool,
    pub snapshot_path: PathBuf,
}

impl Default for DebugGizmoConfig {
    fn default() -> Self {
        Self {
            show_colliders: true,
            show_velocities: true,
            show_contacts: true,
            show_com_axes: true,
            show_aabbs: false,
            velocity_scale: 0.18,
            normal_scale: 0.45,
            enable_controls: true,
            enable_mouse_spawn: true,
            enable_hud: true,
            snapshot_path: PathBuf::from("/tmp/bevy_newton_snapshot.json"),
        }
    }
}

#[derive(Component)]
struct DebugHudText;

#[derive(Resource, Default)]
struct SlingshotState {
    left_drag_start: Option<Vec2>,
    right_drag_start: Option<Vec2>,
    cursor_world: Option<Vec2>,
}
```

紧接着在 `src/debug.rs` 末尾追加核心矢量透视绘制系统 `draw_physics_gizmos`，用 Bevy 内置的即时模式 `Gizmos` 把每一类物理量画成不同颜色的几何图元：

**📄 文件：`my_xpbd/src/debug.rs`（在文件末尾追加 `fn draw_physics_gizmos`）**
<!-- @step file="src/debug.rs" action="append" -->
```rust
# #[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    // ...（查询刚体 Pos / Rot / Vel / Aabb / Collider 组件元组，点击 👁️ 展开）...
#     bodies: Query<(
#         &Pos,
#         Option<&Rot>,
#         Option<&Vel>,
#         Option<&Aabb>,
#         Option<&StaticBody>,
#         Option<&Mass>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
#     )>,
) {
    for (pos, rot, vel, aabb, static_marker, mass, col, circle, rbox) in &bodies {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let r = rot.copied().unwrap_or(Rot::ZERO);
        let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);

        let outline_color: Color = if is_static {
            SLATE_GRAY.into()
        } else {
            LIME.into()
        };
        let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));

        if config.show_colliders {
            match shape {
                Collider::Circle { radius } => {
                    gizmos.circle_2d(iso, radius, outline_color);
                    let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);
                    gizmos.line_2d(pos.0, spoke, outline_color);
                }
                Collider::Box { size } => {
                    gizmos.rect_2d(iso, size, outline_color);
                }
            }
        }

        if config.show_com_axes && !is_static {
            let axis_len = 0.22;
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::X * axis_len), ORANGE_RED);
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
        }

        if config.show_velocities
            && !is_static
            && let Some(v) = vel
            && v.0.length_squared() > 1e-4
        {
            gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
        }
#
#         if config.show_aabbs
#             && let Some(box_aabb) = aabb
#         {
#             let center = 0.5 * (box_aabb.min + box_aabb.max);
#             let size = box_aabb.max - box_aabb.min;
#             gizmos.rect_2d(
#                 Isometry2d::from_translation(center),
#                 size,
#                 Color::srgba(1.0, 0.85, 0.2, 0.35),
#             );
#         }
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }

    // ...（鼠标弹弓拖拽瞄准预览箭头，点击 👁️ 展开）...
#     if let Some(cursor) = slingshot.cursor_world {
#         if let Some(start) = slingshot.left_drag_start {
#             gizmos.circle_2d(Isometry2d::from_translation(start), 0.35, AQUA);
#             gizmos.arrow_2d(start, start + (start - cursor), WHITE);
#         }
#         if let Some(start) = slingshot.right_drag_start {
#             gizmos.rect_2d(
#                 Isometry2d::from_translation(start),
#                 Vec2::new(0.75, 0.55),
#                 GOLD,
#             );
#             gizmos.arrow_2d(start, start + (start - cursor), GOLD);
#         }
#     }
}
```

### 逐行拆解 `draw_physics_gizmos` 里的几何细节

- **`let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));`**：Bevy 0.20 的 2D Gizmos API 采用二维刚体等距变换 `Isometry2d`（打包了平移 `Vec2` 与旋转 `Rot2`）。把我们自定义旋量 `r.as_angle()` 喂进去后，`gizmos.rect_2d(iso, size, ...)` 会自动画出精确旋转后的碰撞框，不需要我们手动去算矩形四个顶点！
- **`let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);`**：圆本身是旋转对称的，只画圆周根本看不出球体有没有转动。我们把局部 $+X$ 半径向量 `(radius, 0)` 用 `r.rotate_vec(...)` 转到世界空间，从球心连一条**旋转辐条线**（Orientation Spoke）到圆周——下一章调试圆球在斜坡上是“打滑”还是“纯滚动”全靠这根指针！
- **`gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);`**：在每个珊瑚红接触点 `c.point` 上画出一根长为 `0.45 m` 的品红色法线箭头。只要看到箭头指反了方向，符号 Bug 一秒现形。

![Gizmo 矢量诊断图层解剖与法线反号子步指数爆炸](images/svg/ch06-flipped-normal-gizmo-anatomy.svg)

### 3. 手敲鼠标弹弓发射器（`debug_mouse_slingshot`）

光看预设场景还不够过瘾——抓物理边界 Bug 最快的方法，是能随时随地朝任意死角发射测试刚体。我们在 `src/debug.rs` 的 `draw_physics_gizmos` 上方插入交互式“鼠标弹弓系统”，左键拖拽发射圆球、右键拖拽发射带初始角速度的旋转木箱：

**📄 文件：`my_xpbd/src/debug.rs`（插入在 `fn draw_physics_gizmos` 上方）**
<!-- @step file="src/debug.rs" action="insert_before_item" item="fn draw_physics_gizmos" -->
```rust
# #[allow(clippy::too_many_arguments)]
fn debug_mouse_slingshot(
    // ...（窗口、相机与 Mesh/Material 资源参数解包已折叠，点击 👁️ 展开）...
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
    let world_pos = window
        .cursor_position()
        .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
    slingshot.cursor_world = world_pos;

    let Some(pos) = world_pos else {
        return;
    };

    if mouse.just_pressed(MouseButton::Left) {
        slingshot.left_drag_start = Some(pos);
    }
    if mouse.just_released(MouseButton::Left)
        && let Some(start) = slingshot.left_drag_start.take()
    {
        let launch_vel = (start - pos) * 3.5;
        let radius = 0.35;
        commands.spawn((
            Mesh2d(meshes.add(Circle::new(radius))),
            MeshMaterial2d(materials.add(Color::srgb(0.25, 0.82, 0.96))),
            Transform::from_translation(start.extend(0.0)),
            DynamicCircleBuilder::new(radius)
                .pos(start)
                .vel(launch_vel)
                .restitution(0.55)
                .build(),
        ));
    }

    if mouse.just_pressed(MouseButton::Right) {
        slingshot.right_drag_start = Some(pos);
    }
    if mouse.just_released(MouseButton::Right)
        && let Some(start) = slingshot.right_drag_start.take()
    {
        let launch_vel = (start - pos) * 3.5;
        let size = Vec2::new(0.75, 0.55);
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(materials.add(Color::srgb(0.98, 0.62, 0.24))),
            Transform::from_translation(start.extend(0.0)),
            DynamicBoxBuilder::new(size)
                .pos(start)
                .rot(Rot::from_degrees(18.0))
                .vel(launch_vel)
                .ang_vel(1.5)
                .restitution(0.35)
                .build(),
        ));
    }
}
```

注意两行关键交互技巧：
1. **`camera.viewport_to_world_2d(cam_transform, cursor)`**：窗口左上角原点的屏幕像素坐标（如 `(640, 360)`）不能直接喂给物理世界！Bevy 0.20 的 `Camera::viewport_to_world_2d` 会自动读取正交相机的 `scale: 0.02` 与相机位姿，一步反解出以米为单位的二维物理坐标 `pos`。
2. **`let launch_vel = (start - pos) * 3.5;`**：用**按下起点 `start` 减去松手终点 `pos`**，就像拉弹弓一样：你往左下方拉得越远，松手时小球就以越高的初速度朝右上方飞出去！而且这套系统跑在 `Update` 里，你甚至可以先按 `Space` 暂停时间，在空中摆好三颗不同角度的“炮弹”，再按 `S` 逐帧欣赏它们同时撞击的慢动作！

---

## Step 3：手敲确定性 JSON 快照系统（`PhysicsSnapshot`）

到现在为止，我们已经能随时冻结画面、透视接触法线、并用弹弓发射炮弹。但单步执行只能**往后走**——万一手指按快了一下 `S`，刚好跳过了第 142 帧的案发第一现场，难道要关掉程序重新摆半天场景吗？接下来我们引入 [`serde`](https://serde.rs/) 与 [`serde_json`](https://docs.rs/serde_json)，在 `src/debug.rs` 里敲出确定性快照系统 `PhysicsSnapshot`，按 `K` 随时把整个世界存成可读的 JSON 文件、按 `L` 瞬间时光倒流。

### 1. 引入 `serde` 并为已有组件补齐序列化派生

首先打开 `Cargo.toml`，在 `[dependencies]` 中补上 `serde` 与 `serde_json`：

**📄 文件：`my_xpbd/Cargo.toml`（完整文件内容：新增 `serde` 与 `serde_json`）**
<!-- @step file="Cargo.toml" action="write" -->
```toml
[package]
name = "my_xpbd"
version = "0.1.0"
edition = "2024"

[dependencies]
bevy = "0.20"
serde = { version = "1.0", features = ["derive"] }
serde_json = "1.0"

[profile.dev.package."*"]
opt-level = 3

[workspace]
```

为了让物理状态能直接序列化进 JSON（并能注册进 Bevy 类型反射表），我们给第 1～5 章写好的几何与物理组件统一补上 `Reflect`、`Serialize` 与 `Deserialize` 派生：

````admonish note title="为 src/rotation.rs、src/collision.rs 与 src/components.rs 补齐序列化与反射派生"
先打开 `src/rotation.rs`，为 `Rot` 与文件末尾的 `PrevRot` 补上 `Reflect, Serialize, Deserialize`：

**📄 文件：`my_xpbd/src/rotation.rs`（替换 `pub struct Rot` 定义并导入 `serde`）**
<!-- @step file="src/rotation.rs" action="replace_item" item="struct Rot" -->
```rust
use serde::{Deserialize, Serialize};

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}
```

**📄 文件：`my_xpbd/src/rotation.rs`（替换文件末尾的 `pub struct PrevRot`）**
<!-- @step file="src/rotation.rs" action="replace_item" item="struct PrevRot" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevRot(pub Rot);
```

再打开 `src/collision.rs`，导入 `serde` 并为 `ContactPoint` 与 `ContactManifold` 补上序列化派生：

**📄 文件：`my_xpbd/src/collision.rs`（在顶部 `use bevy::prelude::*;` 下方导入 `serde`）**
<!-- @step file="src/collision.rs" action="replace_item" item="use bevy" -->
```rust
use bevy::prelude::*;
use serde::{Deserialize, Serialize};
```

**📄 文件：`my_xpbd/src/collision.rs`（替换 `pub struct ContactPoint`）**
<!-- @step file="src/collision.rs" action="replace_item" item="struct ContactPoint" -->
```rust
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ContactPoint {
    pub point: Vec2,
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub penetration: f32,
}
```

**📄 文件：`my_xpbd/src/collision.rs`（替换 `pub struct ContactManifold`）**
<!-- @step file="src/collision.rs" action="replace_item" item="struct ContactManifold" -->
```rust
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}
```

最后打开 `src/components.rs`，为其中的全部组件与资源统一加上 `Reflect, Serialize, Deserialize` 派生（重复的中间组件与未改动的 `impl` 方法已折叠，点击右上角 `👁️` 可展开完整文件）：

**📄 文件：`my_xpbd/src/components.rs`（补齐 `Reflect` 与 `Serialize`/`Deserialize` 派生）**
<!-- @step file="src/components.rs" action="write" -->
```rust
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{
    DEFAULT_SUBSTEPS, DELTA_TIME,
    rotation::{PrevRot, Rot},
};

pub const DEFAULT_SUB_DT: f32 = DELTA_TIME / (DEFAULT_SUBSTEPS as f32);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Pos(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevPos(pub Vec2);

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Vel(pub Vec2);

// ...（其余刚体组件与资源同样补齐 Reflect, Serialize, Deserialize，点击右上角 👁️ 展开全部 324 行）...
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct PreSolveVel(pub Vec2);
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct AngVel(pub f32);
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct PreSolveAngVel(pub f32);
#
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct MomentOfInertia(pub f32);
#
# impl MomentOfInertia {
#     pub const LOCKED: Self = Self(0.0);
#
#     #[inline]
#     pub fn for_circle(mass: f32, radius: f32) -> Self {
#         if mass > 0.0 && mass.is_finite() && radius > 0.0 {
#             Self(0.5 * mass * radius * radius)
#         } else {
#             Self::LOCKED
#         }
#     }
#
#     #[inline]
#     pub fn for_box(mass: f32, size: Vec2) -> Self {
#         if mass > 0.0 && mass.is_finite() && size.x > 0.0 && size.y > 0.0 {
#             Self((1.0 / 12.0) * mass * size.length_squared())
#         } else {
#             Self::LOCKED
#         }
#     }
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
# impl Default for MomentOfInertia {
#     fn default() -> Self {
#         Self(1.0)
#     }
# }
#
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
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
# #[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub enum Collider {
#     Circle { radius: f32 },
#     Box { size: Vec2 },
# }
#
# impl Collider {
#     #[inline]
#     pub const fn circle(radius: f32) -> Self {
#         Self::Circle { radius }
#     }
#
#     #[inline]
#     pub const fn rectangle(width: f32, height: f32) -> Self {
#         Self::Box {
#             size: Vec2::new(width, height),
#         }
#     }
#
#     #[inline]
#     pub fn resolve(
#         col: Option<&Collider>,
#         circle: Option<&CircleCollider>,
#         rbox: Option<&BoxCollider>,
#     ) -> Option<Collider> {
#         if let Some(c) = col {
#             Some(*c)
#         } else if let Some(c) = circle {
#             Some(Collider::Circle { radius: c.radius })
#         } else {
#             rbox.map(|b| Collider::Box { size: b.size })
#         }
#     }
# }
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Component)]
# pub struct Aabb {
#     pub min: Vec2,
#     pub max: Vec2,
# }
#
# impl Aabb {
#     #[inline]
#     pub fn intersects(&self, other: &Self) -> bool {
#         self.max.x >= other.min.x
#             && self.max.y >= other.min.y
#             && self.min.x <= other.max.x
#             && self.min.y <= other.max.y
#     }
# }
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
# #[reflect(Component)]
# #[require(
#     Transform,
#     Visibility,
#     Pos,
#     PrevPos,
#     Rot,
#     PrevRot,
#     Vel,
#     PreSolveVel,
#     AngVel,
#     PreSolveAngVel,
#     Mass,
#     MomentOfInertia,
#     Restitution,
#     Aabb
# )]
# pub struct DynamicBody;
#
# #[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
# #[reflect(Component)]
# #[require(Transform, Visibility, Pos, Rot, Restitution, Aabb)]
# pub struct StaticBody;
#
# #[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Resource)]
# pub struct Gravity(pub Vec2);
#
# impl Default for Gravity {
#     fn default() -> Self {
#         Self(Vec2::new(0.0, -9.81))
#     }
# }
#
# #[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
# #[reflect(Resource)]
# pub struct SubstepCount(pub u32);
#
# impl Default for SubstepCount {
#     fn default() -> Self {
#         Self(DEFAULT_SUBSTEPS)
#     }
# }
#
# impl SubstepCount {
#     #[inline]
#     pub fn count(self) -> u32 {
#         self.0.max(1)
#     }
#
#     #[inline]
#     pub fn sub_dt(self, dt: f32) -> f32 {
#         dt / (self.count() as f32)
#     }
# }
#
# #[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
# #[reflect(Resource)]
# pub struct SubstepDt(pub f32);
#
# impl Default for SubstepDt {
#     fn default() -> Self {
#         Self(DEFAULT_SUB_DT)
#     }
# }
#
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsPaused(pub bool);

# impl PhysicsPaused {
#     #[inline]
#     pub fn is_paused(self) -> bool {
#         self.0
#     }
#
#     #[inline]
#     pub fn pause(&mut self) {
#         self.0 = true;
#     }
#
#     #[inline]
#     pub fn resume(&mut self) {
#         self.0 = false;
#     }
#
#     #[inline]
#     pub fn toggle(&mut self) {
#         self.0 = !self.0;
#     }
# }
#
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

# impl PhysicsStepOnce {
#     #[inline]
#     pub fn request(&mut self) {
#         self.0 = true;
#     }
# }
```
````

接着回到 `src/debug.rs`，先在顶部导入 `serde::{Deserialize, Serialize}`，然后在 `impl Default for DebugGizmoConfig` 下方定义打包每个刚体全部物理与渲染状态的 14 字段 `BodySnapshot` 与 `PhysicsSnapshot`：

**📄 文件：`my_xpbd/src/debug.rs`（在顶部 `use bevy::{ ... }` 下方补上 `serde` 导入）**
<!-- @step file="src/debug.rs" action="insert_before" anchor="use crate::{" -->
```rust
use serde::{Deserialize, Serialize};
```

**📄 文件：`my_xpbd/src/debug.rs`（紧跟在 `impl Default for DebugGizmoConfig` 下方插入）**
<!-- @step file="src/debug.rs" action="insert_after_item" item="impl Default for DebugGizmoConfig" -->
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
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
}
```

### 2. 手敲 `capture` 与 `restore` 核心逻辑并逐行拆解

紧跟在 `pub struct PhysicsSnapshot` 下方，敲入 `capture`、`restore`、JSON 序列化方法以及内存快照槽 `SavedSnapshot`（重复的逐字段读取与渲染网格重建样板已折叠，聚焦确定性排序与重生刷新主干；点击 `👁️` 可查看完整实现）：

**📄 文件：`my_xpbd/src/debug.rs`（紧跟在 `pub struct PhysicsSnapshot` 下方插入）**
<!-- @step file="src/debug.rs" action="insert_after_item" item="struct PhysicsSnapshot" -->
```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
#         let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
#         let substeps = world
#             .get_resource::<SubstepCount>()
#             .copied()
#             .unwrap_or_default()
#             .0;
#
        let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
        let raw_entities: Vec<Entity> = {
            let mut q = world.query_filtered::<Entity, With<Pos>>();
            q.iter(world).collect()
        };

        for entity in raw_entities {
#             let col = world.get::<Collider>(entity);
#             let circle = world.get::<CircleCollider>(entity);
#             let rbox = world.get::<BoxCollider>(entity);
#             let Some(collider) = Collider::resolve(col, circle, rbox) else {
#                 continue;
#             };
#
            let pos = world.get::<Pos>(entity).copied().unwrap_or_default().0;
            let prev_pos = world.get::<PrevPos>(entity).map_or(pos, |p| p.0);
            let rot = world.get::<Rot>(entity).copied().unwrap_or(Rot::ZERO);
            let prev_rot = world.get::<PrevRot>(entity).map_or(rot, |r| r.0);
            // ...（逐一读取 prev_rot / vel / pre_solve_vel / mass / inertia / color_rgba，点击 👁️ 展开）...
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
#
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
                    is_static,
                    pos,
                    prev_pos,
                    rot,
#                     prev_rot,
#                     vel,
#                     pre_solve_vel,
#                     ang_vel,
#                     pre_solve_ang_vel,
#                     mass,
#                     inertia,
#                     restitution,
#                     collider,
#                     color_rgba,
#                 },
            ));
        }

        entity_list.sort_by_key(|(e, _)| e.to_bits());

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
        }
    }

    pub fn restore(&self, world: &mut World) {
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
        for entity in to_despawn {
            let _ = world.despawn(entity);
        }
#
#         let has_render_assets = world.contains_resource::<Assets<Mesh>>()
#             && world.contains_resource::<Assets<ColorMaterial>>();
#
        for b in &self.bodies {
            let mut entity_mut = if b.is_static {
                world.spawn((
                // ...（按快照字段还原静态/动态刚体组件、碰撞体与 Mesh2d 材质，点击 👁️ 展开）...
#                     StaticBody,
#                     Pos(b.pos),
#                     b.rot,
#                     Restitution(b.restitution),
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
#                         AngVel(b.ang_vel),
#                         PreSolveAngVel(b.pre_solve_ang_vel),
#                         Mass(b.mass),
#                         MomentOfInertia(b.inertia),
#                         Restitution(b.restitution),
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
        }

        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
    }
#
#     pub fn to_json(&self) -> Result<String, serde_json::Error> {
#         serde_json::to_string_pretty(self)
#     }
#
#     pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
#         serde_json::from_str(json)
#     }
    // ...（save_to_file / load_from_file 磁盘读写包装函数，点击 👁️ 展开）...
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

#[derive(Resource, Debug, Default, Clone)]
pub struct SavedSnapshot {
    pub snapshot: Option<PhysicsSnapshot>,
    pub last_status: String,
}
```

把 `capture` 与 `restore` 里三处最容易卡壳的 ECS 细节（连同一个为第 8 章埋下的重要伏笔）彻底讲透：
1. **为什么不能漏存 `prev_pos`、`prev_rot` 和 `pre_solve_vel`？**
   XPBD 不是只靠 `(pos, vel)` 运转的引擎——它的速度更新与恢复系数反弹依赖上一个子步的历史状态。如果只存 `pos` 和 `vel`，读档后的第一个子步一旦读取 `prev_pos` 或 `pre_solve_vel`，就会算出错误的速度跳变。
2. **关键细节 A 与 B：为什么要按 `e.to_bits()` 排序，且绝对不要直接把裸 `Entity` ID 存进 JSON？**
   - 首先，Bevy ECS 查询的遍历顺序取决于实体所在的 Archetype 表布局；而我们的高斯-赛德尔求解器是**按顺序逐对修改位置**的，顺序一变，浮点舍入次序就跟着变。按 `Entity::to_bits()` 排序能锁死保存与重建的刚体次序。
   - 其次（**细节 B，也是留给第 8 章的重要伏笔**）：Bevy 的 `Entity` 内部由 `(index, generation)`（槽位号 + 代数计数器）拼成。读档时我们调用 `world.despawn(entity)` 再重新 `world.spawn(...)`，回收槽位上的 `generation` 代数已经加 1 了！现在每个刚体各自独立还没问题；等第 8 章我们加入连接两个刚体的距离关节 `DistanceJoint` 时，如果直接把旧 `Entity` 存进 JSON，读档后关节指向的全是已失效的僵尸代数。正因为我们这里已经把刚体排成了确定性的 `0..bodies.len()` 数组，到第 8 章只需存数组下标 `usize`，读档时查 `spawned_entities[idx]` 就能跨任意次读档精准重连！
3. **关键细节 C：为什么末尾要调 `world.run_system_cached(sync_transforms)`？**
   因为玩家通常是在 **暂停状态（`PhysicsPaused(true)`）** 下按 `L` 读档的！此时 `FixedUpdate` 被门控拦住不运行；如果不主动在 `&mut World` 上跑一遍 `update_aabbs` 和 `sync_transforms`，底层 `Pos` 虽然已经回到了过去，屏幕上的渲染网格却还停留在崩坏后的位置。加上这两行，按 `L` 的同一帧画面瞬间复位！

---

## Step 4：组装 `NewtonDebugPlugin` 并实战抓出第 142 帧法线反号 Bug

三大核心部件（单步门控、矢量 Gizmos 与确定性快照）全部就位，最后一步是把它们绑上热键并挂上左上角实时状态栏（HUD）。

先在 `src/debug.rs` 的 `struct SlingshotState` 下方插入 `NewtonDebugPlugin` 与左上角状态栏文本初始化系统 `setup_debug_hud`——注意四个调试交互系统全部注册在每帧运行的 `Update` 调度中，完全不受 `FixedUpdate` 暂停门控影响：

**📄 文件：`my_xpbd/src/debug.rs`（紧跟在 `struct SlingshotState` 下方插入 `NewtonDebugPlugin` 与 `setup_debug_hud`）**
<!-- @step file="src/debug.rs" action="insert_after_item" item="struct SlingshotState" -->
```rust
#[derive(Debug, Default)]
pub struct NewtonDebugPlugin;

impl Plugin for NewtonDebugPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DebugGizmoConfig>()
            .init_resource::<SavedSnapshot>()
            .init_resource::<SlingshotState>()
            .add_systems(Startup, setup_debug_hud)
            .add_systems(
                Update,
                (
                    debug_keyboard_controls,
                    debug_mouse_slingshot,
                    draw_physics_gizmos,
                    update_debug_hud,
                ),
            );
    }
}

fn setup_debug_hud(mut commands: Commands, config: Res<DebugGizmoConfig>) {
    if !config.enable_hud {
        return;
    }
    commands.spawn((
        DebugHudText,
        Text::new("my_xpbd debugger"),
        TextFont {
            font_size: FontSize::Px(14.0),
            ..default()
        },
        TextColor(Color::srgb(0.92, 0.95, 0.99)),
        Node {
            position_type: PositionType::Absolute,
            top: px(12),
            left: px(12),
            ..default()
        },
    ));
}
```

紧跟在 `setup_debug_hud` 下方插入键盘总控系统 `debug_keyboard_controls`。注意它的函数签名直接接收**独占世界引用 `world: &mut World`**（Bevy 独占系统 Exclusive System）：这样按下 `K` 或 `L` 时，不用等下一帧命令队列刷新，当场就能把整座 `World` 传给 `PhysicsSnapshot::capture(world)` 或 `snap.restore(world)` 完成瞬间存档与回档！

**📄 文件：`my_xpbd/src/debug.rs`（紧跟在 `fn setup_debug_hud` 下方插入 `fn debug_keyboard_controls`）**
<!-- @step file="src/debug.rs" action="insert_after_item" item="fn setup_debug_hud" -->
```rust
fn debug_keyboard_controls(world: &mut World) {
    // ...（读取 DebugGizmoConfig::enable_controls 与快照路径，点击 👁️ 展开）...
#     let (enabled, snapshot_path) = {
#         let Some(cfg) = world.get_resource::<DebugGizmoConfig>() else {
#             return;
#         };
#         (cfg.enable_controls, cfg.snapshot_path.clone())
#     };
#     if !enabled {
#         return;
#     }

    let (toggle_pause, step_once, save_pressed, load_pressed, t1, t2, t3, t4) = {
        let Some(keys) = world.get_resource::<ButtonInput<KeyCode>>() else {
            return;
        };
        (
            keys.just_pressed(KeyCode::Space),
            keys.just_pressed(KeyCode::KeyS) || keys.just_pressed(KeyCode::ArrowRight),
            keys.just_pressed(KeyCode::KeyK) || keys.just_pressed(KeyCode::F5),
            keys.just_pressed(KeyCode::KeyL) || keys.just_pressed(KeyCode::F9),
            keys.just_pressed(KeyCode::Digit1),
            keys.just_pressed(KeyCode::Digit2),
            keys.just_pressed(KeyCode::Digit3),
            keys.just_pressed(KeyCode::Digit4),
        )
    };

    if toggle_pause {
        world.resource_mut::<PhysicsPaused>().toggle();
    }
    if step_once {
        world.resource_mut::<PhysicsPaused>().pause();
        world.resource_mut::<PhysicsStepOnce>().request();
    }

    // ...（数字键 1..4 切换碰撞框 / 速度箭头 / 接触法线 / 宽相 AABB 图层开关，点击 👁️ 展开）...
#     if t1 || t2 || t3 || t4 {
#         let mut cfg = world.resource_mut::<DebugGizmoConfig>();
#         if t1 {
#             cfg.show_colliders = !cfg.show_colliders;
#         }
#         if t2 {
#             cfg.show_velocities = !cfg.show_velocities;
#         }
#         if t3 {
#             cfg.show_contacts = !cfg.show_contacts;
#         }
#         if t4 {
#             cfg.show_aabbs = !cfg.show_aabbs;
#         }
#     }
#
    if save_pressed {
        let snap = PhysicsSnapshot::capture(world);
        let file_msg = match snap.save_to_file(&snapshot_path) {
            Ok(()) => format!(
                "Saved {} bodies to {}",
                snap.bodies.len(),
                snapshot_path.display()
            ),
            Err(err) => format!("Saved in memory (disk error: {err})"),
        };
        let mut slot = world.resource_mut::<SavedSnapshot>();
        slot.snapshot = Some(snap);
        slot.last_status = file_msg;
    }

    if load_pressed {
        let maybe_snap = world
            .resource::<SavedSnapshot>()
            .snapshot
            .clone()
            .or_else(|| PhysicsSnapshot::load_from_file(&snapshot_path).ok());

        if let Some(snap) = maybe_snap {
            let count = snap.bodies.len();
            snap.restore(world);
            world.resource_mut::<SavedSnapshot>().last_status =
                format!("Restored {count} bodies from snapshot");
        } else {
            world.resource_mut::<SavedSnapshot>().last_status =
                "No snapshot saved yet (press K first)".to_string();
        }
    }
}
```

再在 `src/debug.rs` 文件末尾追加每帧刷新左上角文本的状态栏系统 `update_debug_hud`：

**📄 文件：`my_xpbd/src/debug.rs`（在文件末尾追加 `update_debug_hud` 状态栏刷新系统）**
<!-- @step file="src/debug.rs" action="append" -->
```rust
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn update_debug_hud(
    time: Res<Time>,
    paused: Res<PhysicsPaused>,
    substeps: Res<SubstepCount>,
    contacts: Res<Contacts>,
    saved: Res<SavedSnapshot>,
    config: Res<DebugGizmoConfig>,
    bodies: Query<Entity, Or<(With<CircleCollider>, With<BoxCollider>, With<Collider>)>>,
    mut hud_query: Query<&mut Text, With<DebugHudText>>,
) {
    let Ok(mut text) = hud_query.single_mut() else {
        return;
    };

    let dt = time.delta_secs();
    let fps = if dt > 1e-6 { 1.0 / dt } else { 0.0 };
    let state_label = if paused.0 { "PAUSED" } else { "RUNNING" };
    let body_count = bodies.iter().count();
    let snap_line = if saved.last_status.is_empty() {
        "Snapshot: [K] Save JSON | [L] Load JSON"
    } else {
        saved.last_status.as_str()
    };

    **text = format!(
        "my_xpbd Debug Inspector  [{state_label}]  FPS: {fps:>5.1}
         Bodies: {body_count}  |  Contacts: {}  |  Substeps: {}
         Gizmos [1..4]: Colliders={}  Vel={}  Contacts={}  AABB={}
         Controls: [Space] Pause/Resume  |  [S / ->] Step 1 Frame  |  LMB/RMB Drag: Fling Ball/Box
         {snap_line}",
        contacts.0.len(),
        substeps.count(),
        if config.show_colliders { "ON" } else { "off" },
        if config.show_velocities { "ON" } else { "off" },
        if config.show_contacts { "ON" } else { "off" },
        if config.show_aabbs { "ON" } else { "off" },
    );
}
```

打开 `src/lib.rs`，导出 `pub mod debug; pub use debug::*;` 并在 `NewtonPlugin::build` 开头注册全部物理组件的类型反射（重复的 `.register_type` 与 Step 1 已写好的调度代码已折叠）：

**📄 文件：`my_xpbd/src/lib.rs`（导出 `debug` 模块并注册全部反射类型）**
<!-- @step file="src/lib.rs" action="write" check="compile" -->
```rust
use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};

pub mod builders;
pub mod collision;
pub mod components;
pub mod debug;
pub mod integrator;
pub mod rotation;
pub mod solver;

pub use builders::*;
pub use collision::*;
pub use components::*;
pub use debug::*;
pub use integrator::*;
pub use rotation::*;
pub use solver::*;

pub const DELTA_TIME: f32 = 1.0 / 60.0;
pub const DEFAULT_SUBSTEPS: u32 = 12;

#[derive(Debug, Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<Pos>()
            .register_type::<PrevPos>()
            .register_type::<Rot>()
            // ...（其余 18 个物理组件与资源的 register_type 调用已折叠，点击 👁️ 展开）...
#             .register_type::<PrevRot>()
#             .register_type::<Vel>()
#             .register_type::<PreSolveVel>()
#             .register_type::<AngVel>()
#             .register_type::<PreSolveAngVel>()
#             .register_type::<Mass>()
#             .register_type::<MomentOfInertia>()
#             .register_type::<Restitution>()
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
            .register_type::<PhysicsStepOnce>();

        app.init_resource::<Gravity>()
        // ...（与 Step 1 完全一致的资源初始化、子步调度与 FixedUpdate 暂停门控，点击 👁️ 展开）...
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

现在新建 `examples/part6_debugging.rs`，只需在 `App::new()` 里把 `NewtonDebugPlugin` 挂在 `NewtonPlugin` 旁边，摆好地板、`-16°` 斜挡板、5 层木箱塔与飞来的红色破坏球：

**📄 文件：`my_xpbd/examples/part6_debugging.rs`（新建交互式物理调试器沙盒示例）**
<!-- @step file="examples/part6_debugging.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
}

fn setup_sandbox(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // ...（生成 2D 正交相机与地板/左右围墙/斜挡板循环头部，点击 👁️ 展开）...
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.02,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
#     let floor_mat = materials.add(Color::srgb(0.18, 0.22, 0.30));
#     for (pos, size, deg) in [
#         (Vec2::new(0.0, -5.0), Vec2::new(18.0, 0.9), 0.0),
#         (Vec2::new(-8.6, -1.2), Vec2::new(0.8, 8.4), 0.0),
#         (Vec2::new(8.6, -1.2), Vec2::new(0.8, 8.4), 0.0),
#         (Vec2::new(-3.2, -1.8), Vec2::new(3.8, 0.4), -16.0),
#     ] {
#         let rot = Rot::from_degrees(deg);
#         commands.spawn((
#             Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
#             MeshMaterial2d(floor_mat.clone()),
#             Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            StaticBoxBuilder::new(size)
                .pos(pos)
                .rot(rot)
                .restitution(0.35)
                .build(),
        ));
    }

    let box_size = Vec2::new(1.0, 0.65);
    let box_mesh = meshes.add(Rectangle::new(box_size.x, box_size.y));
    for row in 0..5 {
        let y = -4.55 + box_size.y * 0.5 + (row as f32) * box_size.y;
        let color = Color::srgb(0.22, 0.45 + 0.09 * (row as f32), 0.78);
        commands.spawn((
            Mesh2d(box_mesh.clone()),
            MeshMaterial2d(materials.add(color)),
            DynamicBoxBuilder::new(box_size)
                .pos(Vec2::new(3.5, y))
                .restitution(0.15)
                .build(),
        ));
    }

    let ball_r = 0.5;
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(ball_r))),
        MeshMaterial2d(materials.add(Color::srgb(0.95, 0.36, 0.44))),
        DynamicCircleBuilder::new(ball_r)
            .pos(Vec2::new(-5.0, 2.2))
            .vel(Vec2::new(6.8, 1.2))
            .mass(2.5)
            .restitution(0.5)
            .build(),
    ));
}
```

运行交互式调试沙盒：

```bash
cargo run --example part6_debugging
```

一颗 $2.5\,\text{kg}$ 的红色破坏球从左侧飞向右侧 5 层木箱塔，全套调试快捷键如下：

| 按键 / 鼠标操作 | 调试器动作 |
| :--- | :--- |
| `Space` | 暂停 / 继续 `FixedUpdate` 物理求解（相机与 Gizmos 保持实时刷新） |
| `S` 或 `→`（右方向键） | 自动进入暂停态，并精确向前推进 **1 个固定主步（12 个子步）** |
| `K` 或 `F5` | 捕获当前物理世界，同时存入内存与 `/tmp/bevy_newton_snapshot.json` |
| `L` 或 `F9` | 从快照瞬间还原整个世界（可无限次重放撞击瞬间！） |
| `1` / `2` / `3` / `4` | 独立开关：碰撞体线框 / 青色速度箭头 / 接触点与品红法线 / 宽相黄色 AABB |
| 鼠标左键拖拽释放 | 弹弓发射一颗新的动态圆球（拖拽越长，初速度越大） |
| 鼠标右键拖拽释放 | 弹弓发射一个带初始旋转角速度的动态木箱 |

### 实战排障演练：三分钟揪出“第 143 帧瞬移消失”的元凶

回到本章开头那个木箱瞬间穿地消失的恶性故障，现在用刚敲好的工具只需三步就能结案：

1. **碰撞前夕拍快照（`Space` + `K`）**：趁木箱落到平台上方约两帧（第 140 帧）时暂停并按 `K`，HUD 显示 `Saved 10 bodies to /tmp/bevy_newton_snapshot.json`。
2. **单步逼近第一接触帧看品红箭头（`S`）**：点两次 `S` 走到第 142 帧（底边刚刺入平台顶面 $5\,\text{mm}$）。盯住珊瑚红接触点上的品红法线箭头——正常情况下上方木箱为 $A$、下方平台为 $B$，**A -> B** 法线必须朝下指 `(0, -1)`；而在故障现场，品红箭头竟然朝上指进了木箱肚子里！一眼锁定 `collide_box_box` 忘了做中心连线方向校准 `if d.dot(normal) < 0.0 { normal = -normal; }`。
3. **查 JSON 快照，改完代码按 `L` 原地回归验证**：打开 `/tmp/bevy_newton_snapshot.json`，每个刚体的坐标、历史位置与转动惯量一目了然：

```json
{
  "gravity": [0.0, -9.81],
  "substeps": 12,
  "bodies": [
    {
      "is_static": false,
      "pos": [3.5, -1.245],
      "prev_pos": [3.5, -1.2443],
      "rot": { "cos": 1.0, "sin": 0.0 },
      "prev_rot": { "cos": 1.0, "sin": 0.0 },
      "vel": [0.0, -0.5],
      "pre_solve_vel": [0.0, -0.5],
      "ang_vel": 0.0,
      "pre_solve_ang_vel": 0.0,
      "mass": 1.0,
      "inertia": 0.11854167,
      "restitution": 0.15,
      "collider": { "Box": { "size": [1.0, 0.65] } },
      "color_rgba": [0.22, 0.45, 0.78, 1.0]
    }
  ]
}
```

修好符号重新 `cargo run`，连场景都不用重摆，直接按 `Space` + `L` 从磁盘读回同一份 JSON，按 `S` 走过第 142、143 帧——品红箭头朝下，木箱稳稳停在台面上！你还可以把这份现场快照保存进测试集，调用 `PhysicsSnapshot::from_json(...)` 变成永久自动化回归测试。

```admonish tip title="区分“法线反号”与“高速隧穿（Tunneling）”的小窍门"
用鼠标左键从窗口最左侧拉满弹弓到最右侧松手，发射一颗 $40\,\text{m/s}$ 的高速球射向 $0.4\,\text{m}$ 厚的斜挡板。在默认 12 子步（单子步移动 $0.055\,\text{m} < 0.4\,\text{m}$）下球会被稳稳弹开；若把 `SubstepCount` 改成 `1`（单步移动 $0.67\,\text{m} > 0.4\,\text{m}$）再按 `S` 单步，你会看到球上一帧在板前、下一帧直接出现在板后，全程**从未出现过珊瑚红接触点**。没出接触点就是步长太大导致隧穿；出了接触点却往里吸，就是法线反号！
```

### 埋下第 7 章的线索：为什么木箱在缓坡上滑个不停，圆球只滑不转？

趁着调试器热乎，在你刚敲完的第 6 章沙盒里做两个小测试：

1. 用**鼠标右键**在左侧 `-16°` 斜挡板正上方轻轻放下一块零初速木箱：尽管 $16^\circ$ 是个非常平缓的坡面（$\tan 16^\circ \approx 0.287$），木箱却一秒都停不住，像抹了油的冰块一样一路滑到底；
2. 用**鼠标左键**贴着水平地板向右平射一颗圆球，盯住我们刚在 `draw_physics_gizmos` 里画上去的那根**亮绿色旋转辐条线**：小球从左墙一直滑到右墙，里面的绿色辐条线竟然纹丝不动地保持水平——**它在地板上纯平移“溜冰”，连一丁点滚动角速度都没有产生**！

原因很简单：到目前为止，`solve_positions` 和 `solve_velocities` 只沿着品红法线 $\mathbf{n}$ 推开重叠，对垂直于法线的**切向相对滑移**完全视而不见。好在现在我们手里已经有了旋转辐条线、接触点 Gizmos 和逐帧单步器——下一章，我们就把**库仑静摩擦与动摩擦**亲手敲进求解器，让木箱在斜坡上稳稳锁死、让圆球真正滚起来！

```admonish note title="本章成品代码与对照验证"
按上面 4 步逐块敲完后，你的本地工程应与仓库中的第 6 章独立成品 crate 100% 一致：
- **本章完整独立工程**：[**`chapters/ch06_debugging_tooling`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch06_debugging_tooling)（可直接在该目录下运行 `cargo run --example part6_debugging`）
- **核心源码直达**：[`src/debug.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch06_debugging_tooling/src/debug.rs) · [`examples/part6_debugging.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch06_debugging_tooling/examples/part6_debugging.rs)
- **全书整合参考库**：顶层 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) crate 的 `src/debug.rs` 是走完全书 8 章后的最终版，在 `BodySnapshot` 中额外包含了第 7 章的 `friction` 与第 8 章的 `compliance`（共 16 个刚体字段）以及第 8 章的 `joints: Vec<JointSnapshot>`。
```

---

## 延伸视野：商业物理引擎如何做调试器与跨平台联机确定性？

亲手敲完 `NewtonDebugPlugin` 和 `PhysicsSnapshot` 之后，我们不妨把视野拉高，看看大型游戏工作室和联机对战引擎是如何把这两样工具推向极致的。

### 1. 从 `b2DebugDraw` 到“飞行黑匣子”遥测流（PhysX PVD 与 JoltViewer）

在商业游戏里，**美术渲染画面几乎总是在“撒谎”**：角色网格带有骨骼动画平滑与脚底偏移，跟底层真实的碰撞胶囊体并不重合，空气墙与触发器（Sensor）更是完全隐形；而开放世界游戏里“玩两小时才偶发一次”的飞天 Bug 出现在测试员的主机上，现场根本没有挂载 `gdb` 调试器。为此，工业界普遍采用与我们刚才手敲架构一脉相承的两级工具：

- **与图形 API 解耦的即时线框回调（`Box2D` `b2DebugDraw`、`RapierDebugRenderPlugin`、`Avian`）**：
  物理引擎内核绝不直接绑定 Vulkan 或 DirectX。[Erin Catto](https://box2d.org/publications/) 在 [**Box2D**](https://box2d.org/) 中定义了极简的抽象绘图接口 `b2Draw`（画多边形、带旋转半径线的圆、线段与坐标轴），由宿主引擎负责画上屏幕。而在 Bevy ECS 中，[**Rapier**](https://rapier.rs/)、[**Avian**](https://github.com/Jondolf/avian) 和我们的 `NewtonDebugPlugin` 直接用 ECS 查询喂给内置 `Gizmos`，连虚函数回调都省了。
- **独立进程遥测录像机（NVIDIA [`PhysX Visual Debugger / Omniverse PVD`](https://developer.nvidia.com/omniverse/physx-visual-debugger) 与 [`JoltViewer`](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md)）**：
  在《地平线：西之绝境》（使用 [**Jolt Physics**](https://github.com/jrouwe/JoltPhysics)）或大型 [Unreal](https://www.unrealengine.com/) / [Unity](https://unity.com/) 项目（使用 [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)）中，单帧快照升级成了连续帧二进制遥测流（PVD 的 `.pxd2` 文件、Jolt 的 `.jor` 录像文件）。游戏后台每帧把刚体位姿、宽相包围盒树、休眠岛染色与接触冲量写入十几 MB 的录像流（剥离了几十 GB 的贴图音效）。测试员撞出飞天 Bug 后只需把 `.jor` 附件上传工单；物理程序员用独立的 [**`JoltViewer`**](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md) 打开录像，像拖视频进度条一样倒回崩溃前一帧，3D 旋转放大查看出错的那根接触法线，并一键切片导出单元测试！

### 2. 同机确定性 vs 跨平台联机确定性（Rollback Netcode）

我们在 Step 3 里靠固定步长 `FixedUpdate` + `Entity::to_bits()` 排序实现了**同机确定性**（Same-Machine Determinism）。而在采用**回滚网络同步**（Rollback Netcode）的多人联机游戏（如采用 [GGPO](https://www.ggpo.net/) 架构的《街头霸王》格斗游戏、《火箭联盟》高速物理球类竞技、以及同屏两千单位的锁步 RTS）中，客户端之间只传几十字节的按键输入；一旦第 104 帧收到对手在第 100 帧的迟到按键包，引擎必须瞬间**读回第 100 帧内存快照，并在 1 毫秒内快进重算 100 → 104 共 4 帧**！只要两台设备算同一帧碰撞差了 $10^{-6}\,\text{m}$，几秒钟内蝴蝶效应就会让两边画面彻底分叉（**Desync**）。

当联机双方分别使用 Windows PC（`x86_64`）、Mac / Switch（`aarch64` ARM）和网页端（`WebAssembly`）时，哪怕跑同一份 Rust 源码，标准 `f32` 运算依然会在末位比特（`1 ULP`）出现分叉：
1. **浮点加法不满足结合律**：`(a + b) + c != a + (b + c)`，因为每次加法都在 24 位尾数处舍入，不同编译器的指令重排会改变末位；
2. **FMA（Fused Multiply-Add，融合乘加）硬件指令差异**：ARM 或开启 AVX2 的芯片会把 `a * b + c` 合为一条 `fma` 指令（只舍入 **1 次**），而未开 FMA 的平台先乘舍入一次、再加舍入第二次，直接差出 `1 ULP`；
3. **操作系统数学库差异**：`sin`、`cos`、`atan2` 调用系统底层 C 库（MSVC、`glibc`、`libSystem`），边界输入上的多项式逼近并不完全比特一致。

主流引擎应对确定性的工程方案对比如下：

| 引擎 / 方案 | 确定性级别 | 核心工程手段 | 适用场景 |
| :--- | :--- | :--- | :--- |
| [**`bevy_newton`**](https://github.com/VitalyAnkh/bevy_newton) | 同平台确定性 | 固定步长 `FixedUpdate` + `Entity::to_bits()` 排序 + 完整 XPBD 历史分量 JSON 快照 | 本地排障回放、无头回归测试、同架构回滚原型 |
| [**`Rapier`**](https://rapier.rs/)（开启 `enhanced-determinism`） | 严格跨平台（单线程） | 纯软件 IEEE-754 数学库（`libm`）、禁用硬件 FMA 收缩、确定性岛屿与接触排序 | Rust / Bevy / WebAssembly 跨平台联机对战与回滚网络 |
| [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics)（`CROSS_PLATFORM_DETERMINISTIC`） | 严格跨平台（支持多核！） | 编译期 `-ffp-contract=off` 禁 FMA、自研跨平台一致 `Sin`/`ATan2`、多线程窄相结果按 `BodyID` 归并排序 | 大型 3D 跨主机/PC 多核联机动作与体育游戏 |
| **定点数物理引擎（Fixed-Point）** | 全平台天然比特一致 | 放弃 `f32`，改用 `i32`/`i64` 定点整数（如 `65536 = 1 米`），整数算术在任何 CPU 上绝对一致 | 帧判定极严苛的 2D/2.5D 格斗游戏与大规模锁步 RTS |

---

## 动手实验与练习

1. **定格慢镜头拆解攻城锤撞击**：
   运行 `part6_debugging`，在红色破坏球撞上 5 层木箱塔前按 `Space` 和 `K` 存档，按 `4` 打开黄色宽相 AABB。反复按 `S` 单步推进撞击过程，数一数冲击波传向塔底时单帧内同时亮起了多少个珊瑚红接触点；再按 `L` 倒回撞击前，用鼠标右键往塔顶补射一块配重木箱，对比倒塌轨迹的变化。
2. **手改 JSON 快照做“外科手术”**：
   按 `K` 生成 `/tmp/bevy_newton_snapshot.json` 后打开编辑器，把破坏球的 `"mass"` 从 `2.5` 改成 `250.0`（或把 `"gravity"` 改成 `[0.0, 2.0]` 微弱反重力）。重启 `cargo run --example part6_debugging`（让空内存槽回退读取磁盘 JSON）并按下 `L`，看看 250 公斤巨球轰塌木箱塔的场面！
3. **手敲 5 秒环形时间倒流缓冲区（Rollback Ring Buffer）**：
   仿照 `SavedSnapshot` 新建 `SnapshotHistory(VecDeque<PhysicsSnapshot>)` 资源，在每次 `FixedUpdate` 末尾压入快照（上限 300 帧即 5 秒）。在暂停态绑定左方向键 `ArrowLeft` 每次弹出上一帧调用 `snap.restore(world)`，亲手实现格斗游戏回滚网络的核心“逐帧倒带”功能！
