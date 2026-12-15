# 物理调试器、单步执行与快照回放

<!-- toc -->

写物理引擎最让人崩溃的瞬间，通常不是代码编译不过，而是程序跑得好好的，到了第 142 帧一切正常，第 143 帧屏幕上的木箱突然原地蒸发——查一下坐标，它已经飞到了 `y = -7.31` 米的地下，速度飙到了每秒 `-710` 米（超过两倍音速）。

为什么在 60 FPS 的实时画面里几乎不可能靠肉眼或 `println!` 抓到物理 Bug？我们可以算一笔具体的账。

假设一块半高为 $0.50\,\text{m}$ 的动态木箱 $A$ 正以 $v_y = -0.50\,\text{m/s}$ 落向顶面位于 $y = 0.50\,\text{m}$ 的静态平台 $B$（接触阈值 $y = 1.00\,\text{m}$）。在第 142 帧结束时，木箱中心位于 $y = 0.995\,\text{m}$，仅有 $5\,\text{mm}$ 的轻微几何重叠，画面上看起来完全正常。按 `bevy_newton` 的约定，接触法线 $\mathbf{n}$ 从刚体 $A$ 指向刚体 $B$，正确方向应为朝下的 `(0, -1)`，从而通过 `a.pos -= inv_mass_a * (d * n)` 沿 $-\mathbf{n} = (0, +1)$ 把木箱 $A$ **向上**推离平台。但假如你的分离轴（SAT）法线符号写反了——$\mathbf{n}$ 反过来朝上指向了 `(0, +1)`，修正位移 $-\mathbf{n} = (0, -1)$ 就会反手把木箱**向下**摁进地板里——看看接下来**仅仅一帧（$\Delta t = 1/60\,\text{s}$，内部执行 12 个子步，$h = 1/720\,\text{s}$）**之内会发生什么：

| 子步序号 | 重力预测位置 $y_{\text{pred}}$ ($\text{m}$) | 穿透深度 $d$ ($\text{m}$) | 错误法线修正后 $y_{\text{solved}}$ ($\text{m}$) | 反推导出速度 $v_y$ ($\text{m/s}$) |
| :---: | :---: | :---: | :---: | :---: |
| 1 | `0.994287` | `0.005713` | `0.988573` | `-4.627` |
| 2 | `0.982128` | `0.017872` | `0.964255` | `-17.509` |
| 3 | `0.939918` | `0.060082` | `0.879836` | `-60.781` |
| 4 | `0.795399` | `0.204601` | `0.590798` | `-208.108` |
| 5 | `0.301740` | `0.698260` | `-0.396520` | `-710.869` |
| 12 | `-7.308277` | （已穿出底面） | `-7.308277` | `-710.964` |

这就是 XPBD 位置反推速度机制的双刃剑：第 1 个子步往错误方向多推了 $5.7\,\text{mm}$，`update_velocities` 立刻除以 $h = 1/720\,\text{s}$，凭空制造出 $-4.63\,\text{m/s}$ 的向下速度；第 2 个子步带着这个速度砸得更深，导出 $-17.51\,\text{m/s}$……仅仅 5 个子步（不到 7 毫秒），速度已经呈指数爆炸到 $-710.87\,\text{m/s}$，直接把整块平台击穿！等到第 143 帧渲染器终于有机会画下一帧图像时，惨案早就结束了。更糟的是，如果场景里有 100 个刚体，往终端里打印每个子步的接触日志每秒会喷出 $100 \times 12 \times 60 = 72{,}000$ 行文本，根本无从看起。

要降服这类瞬时物理故障，我们必须在引擎里造出一套趁手的“显微镜”与“时光机”：**随时冻结时间的暂停与单步执行、直接画在接触点上的几何矢量线框（Gizmos），以及能把任意故障现场原样打包带走的确切快照（Deterministic Snapshot）**。

![物理调试检视器：碰撞体线框、速度向量、接触法线与时间步控制](images/ch06-debug-inspector.png)

---

## 商业工作室如何调试物理引擎：从即时线框到“黑匣子”遥测流

初学游戏开发的同学常常会问：“屏幕上不是已经有渲染出来的木箱和角色模型了吗？为什么还要专门给物理引擎再写一套画线框和拍快照的工具？”

原因很简单：**在真实游戏里，画面几乎总是在“撒谎”。**
- 为了让角色动作顺滑，美术模型（Visual Mesh）往往带有骨骼蒙皮动画、视觉平滑插值甚至脚底偏移，跟底层真正参与碰撞的胶囊体或方盒根本不在同一个位置；而空气墙、触发器（Sensor / Trigger）和关节锚点更是完全没有渲染模型。
- 更棘手的是罕见偶发故障：想象你在开发《地平线：西之绝境》或《塞尔达传说》这样的大型开放世界游戏，测试员玩了两个小时，在第 `48,219` 帧把一辆马车开上碎石坡时，马车突然弹射到了平流层。测试员的机器上并没有挂载 `gdb` 或 `lldb` 调试器，等他切出画面截屏时，第一现场早就灰飞烟灭了。

为了捉住这种“万里挑一帧”的幽灵 Bug，工业界演化出了两层标准调试基建——而本章我们要在 `bevy_newton` 里亲手实现的，正是这两层基建的微缩核心版：

1. **与渲染解耦的即时线框图层（Immediate-Mode Debug Draw）**：
   物理引擎内核通常不包含任何 OpenGL、Vulkan 或 DirectX 代码。Erin Catto 在设计 **Box2D** 时定下了一个被沿用至今的范式：引擎只暴露一组极简的抽象绘图回调接口 `b2DebugDraw`（后演进为 `b2Draw`：画空心多边形、画带旋转半径线的圆、画线段与坐标轴），具体怎么把线条画上屏幕全权交给宿主游戏引擎。在 Bevy 生态中，**Rapier** 的 `RapierDebugRenderPlugin`、**Avian** 的 `PhysicsDebugPlugin` 以及我们的 `NewtonDebugPlugin` 更进一步：省去了面向对象的虚函数回调，直接用 ECS 系统查询碰撞体与接触点资源，喂给 Bevy 内置的 `Gizmos` 管线实时绘制。
2. **独立于画面的物理“飞行黑匣子”（Out-of-Process Telemetry Recorders）**：
   在大型商业引擎中，单帧快照还会升级为连续帧遥测录制器。最具代表性的两款工业神器是 **NVIDIA PhysX Visual Debugger（PVD，现已融入 Omniverse PVD）** 与 Jorrit Rouwe 为 **Jolt Physics** 打造的 **`JoltViewer`**。游戏运行时，物理引擎通过本地网络套接字或磁盘流（如 PVD 的 `.pxd2`、Jolt 的 `.jor` 二进制录像文件），把每一帧所有刚体的位姿、宽相包围盒树、休眠岛屿染色和接触冲量原样录制下来——完全剥离了几十 GB 的贴图、材质与音效。一旦测试员撞出飞天 Bug，只需把十几 MB 的 `.jor` 物理录像附在工单上；物理程序员用独立的 `JoltViewer` 打开录像，像拖视频进度条一样倒回第 `48,218` 帧，旋转视角放大查看出错的那根接触法线，再把那一帧直接切片导出为独立单元测试。我们稍后实现的 `PhysicsSnapshot` JSON 快照，走的就是完全相同的工程思路。

---

## 从 2022 到现代 Bevy 0.20：为什么不再依赖 `bevy_editor_pls`？

在 Johan Helsing 写于 2022 年的原版教程第 6 篇中，他引入了两个外部 Git 仓库依赖来搭建调试环境：
- 用第三方编辑器插件 `bevy_editor_pls` 检视组件数值、实现 `Ctrl + Click` 点选实体；
- 用他自己写的 `bevy_snap` 插件保存和回滚物理组件快照；
- 在自定义的 `XpbdLoop` 时间累加器里手写 `ShouldRun::YesAndCheckAgain` 循环控制暂停与单步，甚至还得专门避开旧版 Bevy `SystemSet::with_run_criteria` 覆盖 `AppState::Paused` 状态判定的调度器陷阱。

这套方案在当年很实用，但经历过 Bevy 版本迭代的开发者都知道第三方重型编辑器插件的痛点：`bevy_editor_pls` 深度绑定特定版本的 UI 与渲染底层，每逢 Bevy 大版本升级往往数月无法编译。而在现代 **Bevy 0.20** 中，引擎原生提供的三大基础设施足够直接用零外部 UI 依赖写出更轻量、更趁手的专用调试插件 `NewtonDebugPlugin`：

1. **彻底解耦的 `FixedUpdate` 与 `Update` 调度 + `.run_if(...)` 条件门控**：把物理求解关在 `FixedUpdate` 里用 `physics_should_run` 控制启停，而相机交互、键盘监听、HUD 面板与调试线框渲染全部留在每帧运行的 `Update` 中——物理世界冻住时，画面交互依然丝滑响应。
2. **一等公民级原生 `Gizmos` 矢量渲染器**：无需创建任何 `Mesh` 资产或实体，一行 `gizmos.rect_2d`、`gizmos.circle_2d` 或 `gizmos.arrow_2d` 就能实时画出旋转包围盒、速度矢量与接触法线。
3. **反射注册（`Reflect`）与 `serde_json` 确定性快照**：结合 `#[derive(Reflect, Serialize, Deserialize)]`，两百行安全 Rust 代码就能把整个物理世界（刚体、历史位置、距离关节与全局资源）序列化成人类可读的 JSON 文件，随时跨进程复现第 142 帧的现场。

![调试循环、单步状态机与快照数据流](images/svg/debug-gizmo-frame-loop.svg)

---

## 第一支柱：暂停与逐帧单步执行（`PhysicsPaused` & `PhysicsStepOnce`）

暂停物理模拟有一条铁律：**只能冻结物理求解器，绝不能冻结渲染循环与调试输入。** 如果你把 `Time<Virtual>` 直接暂停或者阻塞了主循环，连调试线框和按键本身都会一起卡死。

在 `bevy_newton` 中，我们在 `src/components.rs` 里定义了两个轻量级全局资源：

```rust
/// 控制 `FixedUpdate` 物理求解器是否处于暂停状态。
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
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
#[derive(Resource, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct PhysicsStepOnce(pub bool);

impl PhysicsStepOnce {
    #[inline]
    pub fn request(&mut self) {
        self.0 = true;
    }
}
```

接着在 `src/solver.rs` 中编写两个极简的调度辅助函数：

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

然后在 `src/lib.rs` 的 `NewtonPlugin::build` 中，将 `physics_should_run` 挂载到 `FixedUpdate` 顶层系统集链上，并把 `consume_step_once` 放在同一物理帧末尾的 `PhysicsSet::SyncTransforms` 阶段：

```rust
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

![渲染帧 Update、固定步长时钟与 12 子步 PhysicsSubstepSchedule 时间轴](images/svg/fixedupdate-substep-timeline.svg)

我们可以用状态机图看清 `Space`（暂停/继续）、`S` / `->`（单步推进一帧）与 `K` / `L`（保存/加载快照）之间的精确转换关系：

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

```admonish warning title="为什么 consume_step_once 必须放在 FixedUpdate 末尾，而不能放在 Update 里？"
假设你的显示器刷新率是 144 Hz（每 `6.94 ms` 跑一次 `Update`），而物理固定步长是 60 Hz（每 `16.67 ms` 才触发一次 `FixedUpdate`）。

如果你在 `Update` 的帧末就把 `PhysicsStepOnce(false)` 清零，那么当你按下 `S` 键的那一帧，恰逢 `Time<Fixed>` 累加器还没攒够 `16.67 ms`，`FixedUpdate` 根本没运行，单步请求就被 `Update` 提前吞掉了——你会发现按两三次 `S` 键物体才动一下！反过来，在高负载掉帧时，单次 `Update` 可能连跑两次 `FixedUpdate`；把 `consume_step_once` 严格放在 `FixedUpdate` 内部的 `PhysicsSet::SyncTransforms` 末尾，就能保证每次按键**不多不少，精确推进唯一一次主物理步（12 个子步）**，推完立刻重新锁回暂停态。
```

---

## 第二支柱：用 Bevy 原生 `Gizmos` 透视物理内部状态

渲染网格（`Mesh2d`）只告诉我们“美工贴图画在哪儿”，调试物理引擎真正需要看到的是**底层数学真相**：碰撞盒的实际旋转轮廓、圆球当前的旋转角、质心局部坐标轴、线速度方向与大小、宽相 AABB 包围盒，以及最核心的**接触流形（接触点位置与接触法线方向）**。

为此，我们在 `src/solver.rs` 中让 `solve_positions` 把最后一个子步解出的所有有效接触点写入全局资源 `Contacts(pub Vec<SolvedContact>)`：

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
    /// 法向位置拉格朗日乘子 `λ_n`（单位 `kg·m`），满足 `F_n = λ_n / sub_dt²`。
    pub normal_lambda: f32,
    /// `solve_positions` 阶段施加的切向静摩擦拉格朗日乘子 `λ_t`。
    pub tangent_lambda: f32,
}

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);
```

而在 `src/debug.rs` 中，`draw_physics_gizmos` 系统在每帧 `Update` 里读取刚体组件与 `Res<Contacts>`，利用 Bevy 0.20 的 `Isometry2d::new(pos.0, Rot2::radians(r.as_angle()))` 绘制全套矢量诊断图层：

```rust
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    bodies: Query<(
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Aabb>,
        Option<&StaticBody>,
        Option<&RigidBody>,
        Option<&Mass>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    joints: Query<&DistanceJoint>,
    positions: Query<(&Pos, Option<&Rot>)>,
) {
    for (pos, rot, vel, aabb, static_marker, rb, mass, col, circle, rbox) in &bodies {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let r = rot.copied().unwrap_or(Rot::ZERO);
        let is_static = static_marker.is_some()
            || matches!(rb, Some(RigidBody::Static))
            || mass.is_none_or(|m| m.inv() == 0.0);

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
            gizmos.line_2d(
                pos.0,
                pos.0 + r.rotate_vec(Vec2::X * axis_len),
                ORANGE_RED,
            );
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
        }

        if config.show_velocities
            && !is_static
            && let Some(v) = vel
            && v.0.length_squared() > 1e-4
        {
            gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
        }
        // ... (AABB 与 DistanceJoint 绘制)
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }
    // ...
}
```

每一层颜色都有明确的语义分工：
- **亮绿色（`LIME`）与灰蓝色（`SLATE_GRAY`）线框**：区分动态刚体与静态障碍物；圆球内部额外画出一条从球心连向局部 $+X$ 边缘的**旋转辐条线（Orientation Spoke）**，一眼就能看出圆球到底是在纯滑动还是在滚动！
- **橙红/亮绿短十字轴（`show_com_axes`）**：标出动态刚体的质心位置与局部正交基底。
- **青色箭头（`AQUA`）**：实时线速度向量 $\mathbf{v}$，长度按 `velocity_scale`（默认 `0.18`）缩放。
- **珊瑚红圆点（`CORAL`）+ 品红色箭头（`MAGENTA`）**：精确标出窄相裁剪得到的接触点 `c.point` 以及从刚体 $A$ 指向刚体 $B$ 的单位接触法线 `c.normal`。数字键 `1`、`2`、`3`、`4` 可随时独立开关碰撞体、速度、接触点与宽相 AABB 图层。

![Gizmo 矢量诊断图层解剖与法线反号子步指数爆炸](images/svg/ch06-flipped-normal-gizmo-anatomy.svg)

除了静态观察线框，`NewtonDebugPlugin` 还在 `debug_mouse_slingshot` 中利用 `camera.viewport_to_world_2d(cam_transform, cursor)` 实现了**鼠标弹弓发射器**：按住鼠标左键反向拖拽松手即可向任意角度弹射测试圆球，按住鼠标右键拖拽松手即可弹射带初始角速度的旋转木箱——哪怕在暂停状态下，你也可以先摆好几颗“炮弹”，再按 `S` 逐帧观察碰撞第一现场！

---

## 第三支柱：确定性世界快照（`PhysicsSnapshot`）与时光倒流

单步执行解决了“往后慢慢看”的问题，但如果你一不留神按快了 `S` 键跳过了第 142 帧，难道要重启程序重新操作一遍吗？这时候就需要**世界快照（World Snapshot）**出场了。

给 ECS 物理世界拍快照有三个极易踩坑的细节，直接决定了回放时能不能做到**比特级确定性复现（Bit-exact Reproducibility）**：

1. **不能只存 `Pos` 和 `Vel`，必须连同 XPBD 历史分量一起存**：
   `BodySnapshot` 完整保存了 `pos`、`prev_pos`、`rot`、`prev_rot`、`vel`、`pre_solve_vel`、`ang_vel`、`pre_solve_ang_vel` 以及质量、转动惯量、恢复系数、摩擦系数、柔度与碰撞形状。漏掉 `prev_pos` 或 `pre_solve_vel`，恢复后的第一个子步就会算出错误的速度跳变。
2. **实体遍历顺序必须确定性排序**：
   Bevy 查询迭代器的顺序可能随实体分配历史变化。而高斯-赛德尔（Gauss-Seidel）逐对求解器对碰撞对的遍历顺序是敏感的！因此在 `PhysicsSnapshot::capture` 中，我们显式按 `Entity::to_bits()` 排序：
   ```rust
   // 按 Entity 底层比特位做确定性排序，保证快照跨次保存与重放完全一致。
   entity_list.sort_by_key(|(e, _)| e.to_bits());
   ```
3. **关节中的 `Entity` ID 必须重映射为数组下标**：
   恢复快照时，我们会销毁当前场景中的旧刚体并重新 `world.spawn(...)` 新实体。新实体的 `Entity` 代数（Generation）已经变了，如果 `DistanceJoint` 里直接存旧的 `Entity` 句柄，恢复后关节就会指向失效实体！因此 `JointSnapshot` 存储的是刚体在 `bodies: Vec<BodySnapshot>` 中的序号 `body_a: usize` 与 `body_b: usize`，恢复时再通过 `spawned_entities[j.body_a]` 重新绑定新实体句柄：

```rust
/// [`DistanceJoint`] 的可序列化快照结构，通过数组下标引用 [`PhysicsSnapshot::bodies`] 中的刚体。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointSnapshot {
    pub body_a: usize,
    pub body_b: usize,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
    pub compliance: f32,
}

/// 物理世界的完整确定性快照（包含所有刚体、关节、重力与子步数设置）。
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
    pub joints: Vec<JointSnapshot>,
}
```

在 `PhysicsSnapshot::restore` 的末尾，我们还立即调用了两次 Bevy 的单次缓存系统执行：

```rust
        // 恢复实体后立即刷新世界空间 AABB 与渲染 Transform。
        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
```

这样即便当前处于 `PAUSED` 暂停状态，`FixedUpdate` 尚未运行，按下 `L`（或 `F9`）加载快照的同一瞬间，屏幕上所有网格与 Gizmos 线框也会立刻刷新到快照时刻的精确位置！快照同时保存在内存资源 `SavedSnapshot` 和磁盘文件 `/tmp/bevy_newton_snapshot.json` 中——哪怕你修改了引擎源码、重新 `cargo run` 编译启动，只要按一下 `L`，刚才保存在 `/tmp/bevy_newton_snapshot.json` 里的故障现场就会分毫不差地跨进程复活！

---

## 确定性（Determinism）与联机回滚网络（Rollback Netcode）

刚刚我们在 `PhysicsSnapshot::capture` 里特意写了一行 `entity_list.sort_by_key(|(e, _)| e.to_bits())`，并强调“比特级确定性复现”。如果你以前没写过物理或联机游戏，可能会好奇：**什么是物理引擎的“确定性”？为什么差最后一位小数都不行？**

用一句话定义**确定性（Determinism）**：给定完全相同的初始世界快照和每一帧完全相同的玩家按键输入，不管重放多少遍，第 5,000 帧算出来的每一个刚体浮点坐标在二进制比特位上都**一模一样**。

除了方便本地复现 Bug，确定性还是现代**回滚网络同步（Rollback Netcode）**的命根子。在《街头霸王》等格斗游戏（采用 GGPO 架构）、《火箭联盟（Rocket League）》这类高速物理球类竞技，或是同屏两千个单位的即时战略游戏（RTS）中，如果服务器每帧把几百个刚体的坐标打包发给所有玩家，带宽和延迟根本吃不消。回滚网络的解法非常聪明：
- 网络上只传输几十字节的“玩家在第 $k$ 帧按了什么键”；
- 本地客户端不等远端数据包到达，直接预测对手维持上一帧输入，继续往前跑物理模拟（零输入延迟手感！）；
- 假如第 104 帧时，网络突然收到了对手在 **第 100 帧** 真正按下的跳跃键数据包——客户端立刻调出保存在内存环形缓冲区里的**第 100 帧物理快照**，填入正确输入，在 **1 毫秒之内一口气快进重算 100 → 101 → 102 → 103 → 104 共 4 个物理帧**，把画面瞬间修正到真实轨道上！

可想而知，如果两台电脑算同一帧碰撞时哪怕只差了 $0.000001\,\text{m}$（百万分之一米），在多刚体连续碰撞的蝴蝶效应放大下，不出三秒钟就会演变成“甲玩家屏幕上球撞柱弹进了球门，乙玩家屏幕上球弹出了底线”——也就是联机游戏里最致命的**世界线分裂（Desync）**。

在工程实践中，物理引擎的确定性分为难度截然不同的两层：

### 1. 同机同平台确定性（Same-Machine Determinism）
只要求在同一台电脑、同一个编译产物上多次加载同一快照结果完全一致。哪怕只做到这一层，也必须堵住四个常见漏洞：
- **严禁把可变渲染帧间隔 `Time::delta_secs()` 混进物理计算**：必须像 `bevy_newton` 一样锁死固定步长 `FixedUpdate`；
- **消除容器遍历随机性**：Rust 标准库的 `HashMap` 默认带有随机哈希种子（每次启动遍历顺序都不同！），ECS 查询顺序也会随实体增删而重排。任何送入高斯-赛德尔逐对求解器的碰撞对都必须按确定性键值（如 `Entity::to_bits()` 或固定 `BodyId`）排序；
- **快照不留隐藏状态**：诸如 `joint.lambda`、`PrevPos`、`PreSolveVel` 等跨阶段状态必须一并清空或序列化；
- **多线程汇总顺序固定**：并行窄相收集到的接触列表在汇总进求解器前，必须按配对 ID 归并排序，绝不能按“哪个线程先算完谁先入队”。

### 2. 跨平台确定性（Cross-Platform Determinism：x86 vs ARM vs WASM）
当一场联机比赛里既有 Windows 台式机（Intel / AMD `x86_64`），又有 MacBook 或 Switch（`aarch64` ARM 架构），还有网页端（`WebAssembly`）时，哪怕你的 Rust 代码一行没改，不同 CPU 算出来的 `f32` 浮点数依然可能出现最后 1 比特（`1 ULP`，Unit in the Last Place）的分叉！罪魁祸首有三个：
1. **浮点加法不满足结合律**：在有限精度的 IEEE-754 浮点数里，`(a + b) + c` 往往不等于 `a + (b + c)`，因为每做一次加法都要在尾数第 24 位做一次舍入。编译器自动向量化重排指令顺序就会改变结果。
2. **FMA（Fused Multiply-Add，融合乘加）硬件指令差异**：现代 ARM 芯片或开启 AVX2 优化的编译器会把 `a * b + c` 合并成一条 `fma` 硬件指令（只在最后舍入 **1 次**），而未启用 FMA 的目标平台先算 `a * b` 舍入一次、再加 `c` 舍入第二次——两次舍入与一次舍入在尾数末位就会差出 `1`！
3. **系统数学库三角函数差异**：`f32::sin`、`cos`、`atan2` 默认调用操作系统底层的 C 数学库（Windows MSVC、Linux `glibc` 与 macOS `libSystem`），不同系统对超越函数的多项式逼近精度存在细微出入。

主流工业物理引擎是如何攻克跨平台确定性的？看下面这张横向对比表就清楚了：

| 引擎 / 方案 | 确定性级别 | 核心工程手段 | 适用场景 |
| :--- | :--- | :--- | :--- |
| **`bevy_newton`** | 同平台确定性 | 固定步长 `FixedUpdate` + `Entity::to_bits()` 排序 + 完整历史分量 JSON 快照 | 单机排障回放、自动化回归测试、同架构回滚实验 |
| **`Rapier`（开启 `enhanced-determinism`）** | 严格跨平台确定性 | 纯软件实现 IEEE-754 超越函数（`libm`）、禁用编译器硬件 FMA 收缩、确定性岛屿与接触排序（仅限单线程求解模式） | Rust / Bevy / WASM 跨平台联机对战与回滚网络 |
| **`Jolt Physics`（开启 `CROSS_PLATFORM_DETERMINISTIC`）** | 严格跨平台（含多核！） | 编译期强制 `-ffp-contract=off` 禁用 FMA、手写跨平台一致的 `Sin`/`ATan2` 多项式、多线程宽相与接触批次合并后强制按 `BodyID` 确定性排序 | 大型 3D 跨主机/PC 联机动作与体育游戏 |
| **定点数物理引擎（Fixed-Point，如传统格斗引擎）** | 天然全平台绝对一致 | 彻底放弃 `f32` 浮点数，用 `i32` / `i64` 整数表示坐标（如规定 `65536 = 1 米`），所有整数加减乘除在全世界任何 CPU 上天然比特一致 | 帧判定极其苛刻的硬核 2D/2.5D 格斗游戏与确定性锁步 RTS |

理解了这张表，你不仅明白了为什么我们在第 5 章宁愿存 `Rot { cos, sin }` 用纯乘加旋转向量、尽量少调 `atan2`/`sin_cos`，也彻底摸清了联机物理同步背后的底层门道。

---

## 实战排障演练：三步揪出“第 143 帧瞬移消失”的元凶

现在回到本章开头的那个恶性 Bug：木箱落在倾斜挡板或平台上时，偶尔会在某一帧瞬间穿地消失。有了 `NewtonDebugPlugin`，我们的排障流程从“大海捞针猜三天”变成了三分钟的标准动作：

### 第一步：在碰撞前夕拍下快照（`K` / `F5`）
启动场景，趁木箱正在下落、即将接触平台前大约两三帧（例如第 140 帧），按下 `Space` 暂停，再按 `K` 键保存快照。左上角 HUD 立即提示：
`Saved 10 bodies to /tmp/bevy_newton_snapshot.json`。

### 第二步：单步逼近第一接触帧，观察品红色法线箭头（`S` + `Gizmos`）
连续点按两次 `S` 键推进到第 142 帧（木箱底边刚刚擦进平台顶面 $5\,\text{mm}$）。此时不要再往下按——盯住接触点上的珊瑚红圆点与品红色箭头！
- **正常情况**：刚体 $A$ 是上方木箱，刚体 $B$ 是下方平台，`ContactManifold` 约定法线从 $A$ 指向 $B$（即指向下方 `(0, -1)`，从而 `a.pos -= inv_mass_a * impulse` 把 $A$ **向上**推离 $B$）。
- **故障现场**：你一眼看到品红色箭头竟然反过来朝上指着木箱内部！原来在 `collide_box_box` 挑选最小穿透轴时，忘了做中心连线方向校准 `if center_ab.dot(best_axis) < 0.0 { best_axis = -best_axis; }`，导致当木箱中心略偏左或略偏右时，SAT 分离轴符号随机翻转！
- 再按一下 `S` 进入第 143 帧验证猜想：青色速度箭头瞬间向下暴涨拉满全屏，木箱直接被吸进地板下方——抓个正着！

### 第三步：打开 JSON 快照核对数值，改完代码直接按 `L` 回归验证
打开 `/tmp/bevy_newton_snapshot.json`，所有刚体的精确坐标、旋量与速度一目了然：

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
      "friction": { "static_coeff": 0.65, "dynamic_coeff": 0.65 },
      "compliance": 0.0,
      "collider": { "Box": { "size": [1.0, 0.65] } },
      "color_rgba": [0.22, 0.45, 0.78, 1.0]
    }
  ],
  "joints": []
}
```

退出程序，在窄相代码里补上法线方向校准，重新运行示例。**无需重新手摆场景**，直接按下 `Space` 暂停、按下 `L` 键从磁盘读回 `/tmp/bevy_newton_snapshot.json`，再按 `S` 键一步步走过第 142、143、144 帧——品红色法线稳稳朝向正确方向，木箱干脆利落地停在平台上！你甚至可以把这份 JSON 直接贴进 `tests/physics_tests.rs` 写成永久回归单元测试，保证这个 Bug 永远不会死灰复燃。

```admonish tip title="区分“法线反号”与“高速隧穿（Tunneling）”的小窍门"
单步调试时还能轻松区分另一类常见故障——**高速子弹隧穿**。用鼠标左键按住屏幕最左侧、把弹弓拉到最右侧松手，发射一颗初速度高达 $40\,\text{m/s}$ 的小球射向厚度为 $0.4\,\text{m}$ 的薄挡板。

按 `S` 逐帧观察：在每个子步 $h = 1/720\,\text{s}$ 内，小球移动 $40 / 720 \approx 0.055\,\text{m}$，远小于挡板厚度 $0.4\,\text{m}$，因此 12 子步下根本不会穿板！但如果你把 `SubstepCount` 改成 `1`（单步移动 $40 / 60 \approx 0.67\,\text{m} > 0.4\,\text{m}$），单步回放就会清晰看到：上一帧球在板前、下一帧球直接出现在板后，全程**从未出现过珊瑚红接触点**。没出接触点就是隧穿（步长太大）；出了接触点却往里吸，就是法线反号！
```

---

## 运行交互式调试沙盒：`part6_debugging`

现在运行第 6 章的完整交互调试示例：

```bash
cargo run --example part6_debugging
```

整个 `examples/part6_debugging.rs` 只需在 `App::new()` 中同时注册 `(DefaultPlugins, NewtonPlugin, NewtonDebugPlugin)` 即可开箱获得全套检视器功能：

```rust
fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
}
```

场景启动后，一颗质量为 $2.5\,\text{kg}$ 的重型破坏球正从左侧飞向右侧的 5 层木箱塔。试试下面这组快捷键操作：

| 按键 / 鼠标操作 | 调试器动作 |
| :--- | :--- |
| `Space` | 暂停 / 继续 `FixedUpdate` 物理求解（相机与 Gizmos 保持实时刷新） |
| `S` 或 `→`（右方向键） | 自动进入暂停态，并精确向前推进 **1 个固定主步（12 个子步）** |
| `K` 或 `F5` | 捕获当前物理世界，同时存入内存与 `/tmp/bevy_newton_snapshot.json` |
| `L` 或 `F9` | 从快照瞬间还原整个世界（可无限次重放撞击瞬间！） |
| `1` / `2` / `3` / `4` | 独立开关：碰撞体线框 / 青色速度箭头 / 接触点与品红法线 / 宽相黄色 AABB |
| 鼠标左键拖拽释放 | 弹弓发射一颗新的动态圆球（拖拽越长，初速度越大） |
| 鼠标右键拖拽释放 | 弹弓发射一个带初始旋转角速度的动态木箱 |

---

## 动手实验与练习

1. **定格慢镜头拆解攻城锤撞击**：
   运行 `part6_debugging`，在红色破坏球即将撞上 5 层木箱塔前按下 `Space` 和 `K` 保存快照。接着反复按 `S` 一帧一帧推进撞击过程，按下 `4` 打开宽相黄色 AABB 框：观察撞击瞬间单帧内同时涌现出多少个接触点？按 `L` 回到撞击前，在塔顶用鼠标右键补射一块木箱改变塔的配重，对比倒塌轨迹的变化。
2. **手改 JSON 快照做“外科手术实验”**：
   按下 `K` 保存快照后保持窗口打开，用文本编辑器打开 `/tmp/bevy_newton_snapshot.json`，把破坏球的 `"mass"` 从 `2.5` 改成 `250.0`，或者把重力 `"gravity"` 改成 `[0.0, 2.0]`（微弱反重力）。如果你希望直接从磁盘强行重载修改后的文件，可以在源码中把内存槽优先逻辑改为优先调用 `PhysicsSnapshot::load_from_file`（或者重启一遍 `cargo run --example part6_debugging` 后直接按 `L`），看看 250 公斤的铁球撞上木箱塔是什么效果！
3. **实现“环形时间倒流缓冲区（Rollback Ring Buffer）”**：
   仿照 `SavedSnapshot`，新建一个 `SnapshotHistory(VecDeque<PhysicsSnapshot>)` 资源，在每次 `FixedUpdate` 结束时自动压入最近 300 帧（5 秒）的内存快照（超出 300 帧弹出队首）。绑定左方向键 `ArrowLeft` 每次弹出上一帧并调用 `snap.restore(world)`——你就亲手做出了格斗游戏与网络同步物理引擎中最核心的**逐帧时间倒流（Frame Rewind）**功能！
