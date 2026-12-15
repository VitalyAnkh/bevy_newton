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

### 本章手敲路线图

我们将分 4 步把这套零外部 UI 依赖的交互式物理调试器敲出来：
1. **Step 1 — 冻结时间与逐帧单步**：在 `src/components.rs` 和 `src/solver.rs` 中敲入 `PhysicsPaused`、`PhysicsStepOnce`、`physics_should_run` 与 `consume_step_once`，用 `Space` 暂停物理、用 `S` 精确单步推进一帧；
2. **Step 2 — 矢量透视线框与鼠标弹弓**：在 `src/solver.rs` 中导出 `Contacts`，新建 `src/debug.rs` 手敲 `draw_physics_gizmos`（用 Bevy 0.20 原生 `Gizmos` 画出碰撞盒、圆球旋转辐条线、速度箭头与接触法线）以及 `debug_mouse_slingshot` 鼠标拖拽发射器；
3. **Step 3 — 确定性 JSON 世界快照**：引入 `serde` 与 `serde_json`，手敲 `PhysicsSnapshot::capture` 与 `restore`，攻克 `Entity` 确定性排序与重生代数（Generation）陷阱，按 `K` 存档、按 `L` 跨进程读档回放；
4. **Step 4 — 组装 `NewtonDebugPlugin` 并实战抓虫**：跑通 `examples/part6_debugging.rs`，三步揪出“第 142 帧法线反号”真凶，并用新弹弓和旋转辐条线揪出“冰面滑行”异象。

![物理调试检视器：碰撞体线框、速度向量、接触法线与时间步控制](images/ch06-debug-inspector.png)

---

## Step 1：手敲暂停与逐帧单步控制（`PhysicsPaused` & `PhysicsStepOnce`）

在 [Johan Helsing](https://johanhelsing.studio/) 写于 2022 年（Bevy 0.6）的[原版第 6 篇教程](https://johanhelsing.studio/posts/physics-06-debugging)中，他引入了第三方编辑器插件 [`bevy_editor_pls`](https://github.com/jakobhellermann/bevy_editor_pls) 和 [`bevy_snap`](https://github.com/johanhelsing/bevy_snap)，并在自定义累加器里手写 `ShouldRun::YesAndCheckAgain` 控制暂停。经历过 Bevy 升级的开发者都知道重型第三方 UI 插件经常落后主版本数月无法编译；而在现代 [**Bevy 0.20**](https://bevyengine.org/) 中，内置的 `FixedUpdate` 条件门控（`.run_if(...)`）、原生 `Gizmos` 和 [`serde_json`](https://docs.rs/serde_json) 足够直接用两百行纯正 Bevy 代码造出更轻快的专用调试器。

暂停物理模拟有一条铁律：**只能冻住 `FixedUpdate` 里的物理求解器，绝不能冻住 `Update` 里的相机、键盘监听和线框渲染。**

![调试循环、单步状态机与快照数据流](images/svg/debug-gizmo-frame-loop.svg)

### 1. 添加暂停与单步控制资源

打开 `src/components.rs`，在文件末尾敲入两个轻量级全局资源 `PhysicsPaused` 与 `PhysicsStepOnce`：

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

接着打开 `src/solver.rs`，加入两个短小但极其关键的调度函数：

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

然后打开 `src/lib.rs`，在 `NewtonPlugin::build` 中初始化这两个资源，并用 `.run_if(physics_should_run)` 门控整条 `FixedUpdate` 管线，把 `consume_step_once` 排在物理帧最末尾的 `PhysicsSet::SyncTransforms` 阶段：

```rust
        app.init_resource::<PhysicsPaused>()
            .init_resource::<PhysicsStepOnce>();

        // 配置由 `physics_should_run` 门控的顶层 `FixedUpdate` 物理管线。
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

现在引擎能随时定格了，但屏幕上的彩色矩形（`Mesh2d`）只告诉我们渲染位置，看不到速度大小、圆球有没有自转、更看不到接触法线朝哪儿指。接下来我们把底层物理矢量全部画到屏幕上。

### 1. 升级 `SolvedContact` 导出世界接触点与穿透深度

在第 5 章中，`solve_positions` 为了给速度恢复系数（Restitution）传参，只记录了实体对、力臂 `r_a` / `r_b` 和接触法线 `normal`。为了让屏幕上的调试图层能直接标出接触发生的具体坐标，我们打开 `src/solver.rs`，给 `SolvedContact` 补上世界空间接触点 `point` 与穿透深度 `penetration`（并在 `NewtonPlugin::build` 中确认已注册 `.init_resource::<Contacts>()`）：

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

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);
```

在 `solve_positions` 开头调用 `contacts.0.clear()`，每解完一个接触点就计算双边锚点中点 `world_pt = 0.5 * ((pos_a + r_a) + (pos_b + r_b))` 并压入一条 `SolvedContact`。因为 `Contacts` 资源在暂停期间不会被清空，`Update` 里的渲染系统即使在物理暂停时也能一直读到最后一帧定格的接触流形！

### 2. 新建 `src/debug.rs` 手敲矢量线框绘制系统

新建 `src/debug.rs`（并在 `src/lib.rs` 中加上 `pub mod debug; pub use debug::*;`）。先定义控制各图层开关的配置资源 `DebugGizmoConfig`：

```rust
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
```

接着敲入核心绘制系统 `draw_physics_gizmos`：

```rust
#[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    bodies: Query<(
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Aabb>,
        Option<&StaticBody>,
        Option<&Mass>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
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

        if config.show_aabbs
            && let Some(box_aabb) = aabb
        {
            let center = 0.5 * (box_aabb.min + box_aabb.max);
            let size = box_aabb.max - box_aabb.min;
            gizmos.rect_2d(
                Isometry2d::from_translation(center),
                size,
                Color::srgba(1.0, 0.85, 0.2, 0.35),
            );
        }
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }
}
```

### 逐行拆解 `draw_physics_gizmos` 里的几何细节

- **`let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));`**：Bevy 0.20 的 2D Gizmos API 采用二维刚体等距变换 `Isometry2d`（打包了平移 `Vec2` 与旋转 `Rot2`）。把我们自定义旋量 `r.as_angle()` 喂进去后，`gizmos.rect_2d(iso, size, ...)` 会自动画出精确旋转后的碰撞框，不需要我们手动去算矩形四个顶点！
- **`let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);`**：圆本身是旋转对称的，只画圆周根本看不出球体有没有转动。我们把局部 $+X$ 半径向量 `(radius, 0)` 用 `r.rotate_vec(...)` 转到世界空间，从球心连一条**旋转辐条线**（Orientation Spoke）到圆周——下一章调试圆球在斜坡上是“打滑”还是“纯滚动”全靠这根指针！
- **`gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);`**：在每个珊瑚红接触点 `c.point` 上画出一根长为 `0.45 m` 的品红色法线箭头。只要看到箭头指反了方向，符号 Bug 一秒现形。

![Gizmo 矢量诊断图层解剖与法线反号子步指数爆炸](images/svg/ch06-flipped-normal-gizmo-anatomy.svg)

### 3. 手敲鼠标弹弓发射器（`debug_mouse_slingshot`）

光看预设场景还不够过瘾，我们再敲一个交互式“弹弓系统”，随时用鼠标往场景里发射测试球和旋转木箱：

```rust
#[derive(Resource, Default)]
struct SlingshotState {
    left_drag_start: Option<Vec2>,
    right_drag_start: Option<Vec2>,
    cursor_world: Option<Vec2>,
}

fn debug_mouse_slingshot(
    mut commands: Commands,
    config: Res<DebugGizmoConfig>,
    mouse: Option<Res<ButtonInput<MouseButton>>>,
    windows: Query<&Window>,
    cameras: Query<(&Camera, &GlobalTransform)>,
    mut meshes: Option<ResMut<Assets<Mesh>>>,
    mut materials: Option<ResMut<Assets<ColorMaterial>>>,
    mut slingshot: ResMut<SlingshotState>,
) {
    if !config.enable_mouse_spawn {
        return;
    }
    let (Some(mouse), Some(meshes), Some(materials)) = (mouse, meshes.as_mut(), materials.as_mut())
    else {
        return;
    };
    let (Ok(window), Ok((camera, cam_transform))) = (windows.single(), cameras.single()) else {
        return;
    };

    // 将窗口像素坐标换算为 2D 物理世界米制坐标
    let world_pos = window
        .cursor_position()
        .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
    slingshot.cursor_world = world_pos;
    let Some(pos) = world_pos else { return };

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
    // （右键 MouseButton::Right 同理发射带初始角速度的 DynamicBoxBuilder）
}
```

注意两行关键交互技巧：
1. **`camera.viewport_to_world_2d(cam_transform, cursor)`**：窗口左上角原点的屏幕像素坐标（如 `(640, 360)`）不能直接喂给物理世界！Bevy 0.20 的 `Camera::viewport_to_world_2d` 会自动读取正交相机的 `scale: 0.02` 与相机位姿，一步反解出以米为单位的二维物理坐标 `pos`。
2. **`let launch_vel = (start - pos) * 3.5;`**：用**按下起点 `start` 减去松手终点 `pos`**，就像拉弹弓一样：你往左下方拉得越远，松手时小球就以越高的初速度朝右上方飞出去！而且这套系统跑在 `Update` 里，你甚至可以先按 `Space` 暂停时间，在空中摆好三颗不同角度的“炮弹”，再按 `S` 逐帧欣赏它们同时撞击的慢动作！

---

## Step 3：手敲确定性 JSON 快照系统（`PhysicsSnapshot`）

单步执行解决了“往后慢慢看”，但万一手指按快了 `S` 跳过了第 142 帧怎么办？接下来我们正式引入 [`serde`](https://serde.rs/) 与 [`serde_json`](https://docs.rs/serde_json)，在 `src/debug.rs` 里敲出 `PhysicsSnapshot`，按 `K` 随时把整个世界存成可读的 JSON 文件、按 `L` 瞬间时光倒流。

### 1. 引入 `serde` 并定义刚体快照结构

首先在 `Cargo.toml` 的 `[dependencies]` 中加上序列化依赖（注意为 `glam`/`bevy_math` 里的 `Vec2` 开启 `serde` 特性，并给我们第 4、5 章定义的 `Collider` 与 `Rot` 派生 `#[derive(Serialize, Deserialize)]`）：

```toml
serde = { version = "1", features = ["derive"] }
serde_json = "1"
```

接着在 `src/debug.rs` 中把迄今为止（第 1～5 章）每个刚体拥有的全部物理与渲染状态打包进 `BodySnapshot` 与 `PhysicsSnapshot`：

```rust
/// 单个物理刚体在 [`PhysicsSnapshot`] 中的完整可序列化状态。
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

/// 物理世界的确定性快照（包含重力、子步数与全部刚体历史分量）。
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
}
```

### 2. 手敲 `capture` 与 `restore` 核心逻辑并逐行拆解

实现 `PhysicsSnapshot::capture(world: &mut World)` 与 `restore(&self, world: &mut World)` 时，有**三个极易踩坑的底层 ECS 细节**决定了读档后能不能 100% 复现同一条物理轨迹：

```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
        let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
        let substeps = world.get_resource::<SubstepCount>().copied().unwrap_or_default().0;

        let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
        // 1. 收集每个碰撞实体的全部物理状态与 XPBD 历史分量（pos, prev_pos, rot, prev_rot...）
        // ... (逐实体读取组件并推入 entity_list)

        // 2. 关键细节 A：按 Entity 底层 64 位整数做确定性排序！
        entity_list.sort_by_key(|(e, _)| e.to_bits());

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
        }
    }
}
```

而在 `restore(&self, world: &mut World)` 中，我们先销毁场景里现有的全部物理刚体，按 `self.bodies` 顺序重新 `world.spawn(...)` 生成新实体列表 `spawned_entities: Vec<Entity>`，并在函数最末尾加上两行缓存系统调用：

```rust
        // 关键细节 C：恢复实体后立即刷新世界空间 AABB 与渲染 Transform！
        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
```

把这三处容易卡壳的地方（连同一个为第 8 章埋下的重要伏笔）彻底讲透：
1. **为什么不能漏存 `prev_pos`、`prev_rot` 和 `pre_solve_vel`？**
   XPBD 不是只靠 `(pos, vel)` 运转的引擎——它的速度更新与恢复系数反弹依赖上一个子步的历史状态。如果只存 `pos` 和 `vel`，读档后的第一个子步一旦读取 `prev_pos` 或 `pre_solve_vel`，就会算出错误的速度跳变。
2. **关键细节 A 与 B：为什么要按 `e.to_bits()` 排序，且绝对不要直接把裸 `Entity` ID 存进 JSON？**
   - 首先，Bevy ECS 查询的遍历顺序取决于实体所在的 Archetype 表布局；而我们的高斯-赛德尔求解器是**按顺序逐对修改位置**的，顺序一变，浮点舍入次序就跟着变。按 `Entity::to_bits()` 排序能锁死保存与重建的刚体次序。
   - 其次（**细节 B，也是留给第 8 章的重要伏笔**）：Bevy 的 `Entity` 内部由 `(index, generation)`（槽位号 + 代数计数器）拼成。读档时我们调用 `world.despawn(old_entity)` 再重新 `world.spawn(...)`，回收槽位上的 `generation` 代数已经加 1 了！现在每个刚体各自独立还没问题；等第 8 章我们加入连接两个刚体的距离关节 `DistanceJoint` 时，如果直接把旧 `Entity` 存进 JSON，读档后关节指向的全是已失效的僵尸代数。正因为我们这里已经把刚体排成了确定性的 `0..bodies.len()` 数组，到第 8 章只需存数组下标 `usize`，读档时查 `spawned_entities[idx]` 就能跨任意次读档精准重连！
3. **关键细节 C：为什么末尾要调 `world.run_system_cached(sync_transforms)`？**
   因为玩家通常是在 **暂停状态（`PhysicsPaused(true)`）** 下按 `L` 读档的！此时 `FixedUpdate` 被门控拦住不运行；如果不主动在 `&mut World` 上跑一遍 `update_aabbs` 和 `sync_transforms`，底层 `Pos` 虽然已经回到了过去，屏幕上的渲染网格却还停留在崩坏后的位置。加上这两行，按 `L` 的同一帧画面瞬间复位！

---

## Step 4：组装 `NewtonDebugPlugin` 并实战抓出第 142 帧法线反号 Bug

最后，把键盘快捷键系统 `debug_keyboard_controls`（监听 `Space` 切换暂停、`S`/`ArrowRight` 单步、`K`/`F5` 保存 JSON 到内存 `SavedSnapshot` 与 `/tmp/bevy_newton_snapshot.json`、`L`/`F9` 加载快照、`1..4` 开关线框图层）与左上角状态文字 `update_debug_hud` 一并注册进 `NewtonDebugPlugin`：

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
```

现在新建或打开 `examples/part6_debugging.rs`，只需在 `App::new()` 里把 `NewtonDebugPlugin` 挂在 `NewtonPlugin` 旁边：

```rust
fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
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

趁着调试器热乎，在你手敲到第 6 章的引擎里做两个小测试（如果你直接运行配套仓库编译好的 `examples/part6_debugging.rs`，仓库已经集成了第 7 章的摩擦力，可以把 `setup_sandbox` 里的 `.friction_coeff(...)` 临时改成 `.friction(Friction::ZERO)` 来还原我们当前的无摩擦世界）：

1. 用**鼠标右键**在左侧 `-16°` 斜挡板正上方轻轻放下一块零初速木箱：尽管 $16^\circ$ 是个非常平缓的坡面（$\tan 16^\circ \approx 0.287$），木箱却一秒都停不住，像抹了油的冰块一样一路滑到底；
2. 用**鼠标左键**贴着水平地板向右平射一颗圆球，盯住我们刚在 `draw_physics_gizmos` 里画上去的那根**亮绿色旋转辐条线**：小球从左墙一直滑到右墙，里面的绿色辐条线竟然纹丝不动地保持水平——**它在地板上纯平移“溜冰”，连一丁点滚动角速度都没有产生**！

原因很简单：到目前为止，`solve_positions` 和 `solve_velocities` 只沿着品红法线 $\mathbf{n}$ 推开重叠，对垂直于法线的**切向相对滑移**完全视而不见。好在现在我们手里已经有了旋转辐条线、接触点 Gizmos 和逐帧单步器——下一章，我们就把**库仑静摩擦与动摩擦**亲手敲进求解器，让木箱在斜坡上稳稳锁死、让圆球真正滚起来！

```admonish note title="对照 bevy_newton 仓库完整源码"
本章手敲的所有组件与调试器完整代码位于仓库：
- 暂停与单步资源：`src/components.rs`（`PhysicsPaused`、`PhysicsStepOnce`）与 `src/solver.rs`（`physics_should_run`、`consume_step_once`）
- 调试插件与 JSON 快照：`src/debug.rs`（`NewtonDebugPlugin`、`DebugGizmoConfig`、`PhysicsSnapshot`）
- 交互沙盒示例：`examples/part6_debugging.rs`（运行 `cargo run --example part6_debugging`）

注意：配套仓库 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 中的 `src/debug.rs` 是走完全书 8 章后的最终整合版，在 `BodySnapshot` 中额外包含了第 7 章新增的 `"friction": { "static_coeff": 0.65, "dynamic_coeff": 0.65 }` 与第 8 章新增的 `"compliance": 0.0`（共 16 个刚体字段），并在 `PhysicsSnapshot` 与 `DebugGizmoConfig` 中加入了第 8 章的距离关节快照 `"joints": []`（`JointSnapshot`）和 `show_joints` 图层开关。若直接调用完整仓库的 `PhysicsSnapshot::from_json(...)`，JSON 中需包含这三项扩展字段。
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
