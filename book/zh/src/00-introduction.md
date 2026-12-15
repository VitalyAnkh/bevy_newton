# 序章：为什么要从零手写物理引擎？

<!-- toc -->

![bevy_newton XPBD 物理引擎沙盒](images/hero-xpbd-engine.png)

往 2D 屏幕上扔二十个刚体小球，让它们按每秒 60 帧的节奏砸向地板、互相弹开、最后稳稳叠成一摞——单看中学物理课本，这件事似乎只靠牛顿第二定律 $\mathbf{F} = m\mathbf{a}$ 就能搞定。可一旦真正动手写代码，怪事往往在第三帧就冒出来了：小球要么直接穿进地板，要么像踩中地雷一样以十倍初速度炸飞到屏幕外；好不容易调稳了单个球，往上叠五个箱子，底下的箱子又开始疯狂抽搐、互相挤压，整座塔在几秒钟内轰然坍塌。

Rust 社区里并不缺现成的物理引擎。你可以直接引入 `rapier2d` 或 `avian2d`，挂几个组件就能跑起复杂的刚体场景。但只要做过稍微深入一点的物理玩法——比如需要精确控制堆叠刚度、绳索柔度、斜面静摩擦锁死，或者想把刚体与布料、软体耦合进同一套求解器——把物理引擎当成黑盒调参就会变成一场噩梦：你不知道为什么调大质量比会让关节拉裂，也不明白为什么改小时间步比单纯增加迭代次数管用得多。

本书的目标很直接：**基于 Bevy `0.20`，从零手写一个完整、可读、无任何 `unsafe` 代码的 2D 扩展位置动力学（Extended Position-Based Dynamics, XPBD）刚体物理引擎 `bevy_newton`。**

这套教程脱胎于 Johan Helsing 在 2022 年撰写的经典系列博客 *Making a physics engine with Bevy*（正是那个系列催生了后来的社区名作 `bevy_xpbd` 与如今的 **Avian** 引擎）。四年过去，Bevy 的调度器、组件模型和 2D 渲染管线早已天翻地覆。我们在保留原系列递进式物理直觉的基础上，用现代 Bevy `0.20` 架构重写了全部代码，并补齐了原系列留白的箱体碰撞、柔度关节与快照调试器。整个核心库只有一千余行 Rust 代码，每一行点乘、叉乘和冲量投影都可以亲手推演。

---

## 三代实时物理求解思路：从弹簧炸飞到位置投影

要理解 XPBD 为什么好写又抗造，先得看清游戏物理引擎走过的三条技术路线，尤其是最符合直觉的“算力—算加速度”路线究竟死在哪里。

### 1. 基于力的罚函数弹簧法（Force-Based / Penalty Method）

最朴素的想法是：真实世界里没有绝对刚体，两个球撞在一起之所以会弹开，是因为接触面发生了微小形变，产生了排斥力。于是我们允许刚体在代码里稍微重叠一点点，设穿透深度为 $d > 0$，然后按胡克定律施加一个把它们推开的弹簧罚力（Penalty Force）：

$$
F = k \cdot d
$$

其中 $k$ 是弹簧刚度系数（单位 $\text{N/m}$）。拿到力之后，除以质量算出加速度 $a = F / m$，再按时间步长 $\Delta t$ 更新速度和位置。

听起来顺理成章？我们来算一笔真账。

#### 数值算例：为什么 60 Hz 下的硬弹簧一撞就炸？

假设一个质量 $m = 1.0\,\text{kg}$ 的小球以 $v_{\text{in}} = -2.0\,\text{m/s}$ 的速度竖直落向 $y = 0$ 的刚性地板，模拟帧率为 60 Hz，即单步时间 $\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$。

为了让小球静止在地板上时肉眼看不出“陷进地面”，弹簧必须足够硬。我们选一个工程上很常见的刚度 $k = 54{,}000\,\text{N/m}$（在 $9.81\,\text{N}$ 重力下静态下陷量约为 $0.18\,\text{mm}$，看起来确实像硬地板）。

现在，某一步积分结束时，小球恰好向下穿入地板 $d = 0.02\,\text{m}$（仅仅 $2\,\text{cm}$ 的离散帧间穿透）。看看接下来这一帧会发生什么：

1. **计算排斥罚力**：

$$
F = k \cdot d = 54{,}000 \times 0.02 = 1080\,\text{N}
$$

2. **计算瞬时加速度**（忽略重力 $9.81\,\text{m/s}^2$ 的微小修正，或直接计入，结果量级完全一致）：

$$
a = \frac{F}{m} = \frac{1080}{1.0} = 1080\,\text{m/s}^2
$$

3. **按半隐式欧拉法更新单帧速度**：

$$
v_{\text{out}} = v_{\text{in}} + a \cdot \Delta t = -2.0 + 1080 \times \frac{1}{60} = -2.0 + 18.0 = +16.0\,\text{m/s}
$$

算完这个数字，灾难已经跃然纸上了：小球以 $2.0\,\text{m/s}$ 落地（初动能 $E_k = \frac{1}{2} \times 1.0 \times (-2.0)^2 = 2.0\,\text{J}$），仅仅因为离散采样导致它踏进地板 $2\,\text{cm}$，弹簧就在 $\frac{1}{60}\,\text{s}$ 内一直按满额的 $1080\,\text{N}$ 猛推它，结果小球以 **$+16.0\,\text{m/s}$** 倒飞上天，末动能暴涨到 $128.0\,\text{J}$——**单帧凭空制造了 64 倍的能量爆炸！**

从数值分析角度看，简谐振子的固有角频率为 $\omega = \sqrt{k / m} = \sqrt{54{,}000} \approx 232.38\,\text{rad/s}$。显式/半隐式欧拉积分保持稳定的临界步长上限是：

$$
\Delta t_{\text{crit}} = \frac{2}{\omega} \approx 8.61\,\text{ms}
$$

只要固定帧步长 $16.67\,\text{ms} > 8.61\,\text{ms}$，系统在数学上就必定发散振荡。如果你为了不炸飞而把 $k$ 砍小十倍，地板又会软得像海绵垫。这就是罚函数法在实时游戏帧率下进退两难的死结。

![60 Hz 罚函数硬弹簧过冲爆炸与 XPBD 位置直接投影对比](images/svg/ch00-penalty-spring-overshoot.svg)

### 2. 基于冲量的速度求解器（Impulse-Based Velocity Solvers）

既然“先算力、再积分改速度”在离散时间步里兜不住硬碰撞，Box2D、Bullet 和 Rapier 等经典刚体引擎退了一步：**跳过接触力的时间积分，直接在速度层面上施加瞬时冲量（Impulse）** $\Delta \mathbf{v} = \frac{j}{m}\mathbf{n}$。

在这套框架下，所有不穿透条件都被求导转化为速度约束（接触点法向相对速度 $v_n \ge 0$），求解器用投影高斯-赛德尔（Projected Gauss-Seidel, PGS）反复迭代修正速度，最后再积分更新位置。

冲量法彻底摆脱了硬弹簧的高频振荡，几十年来一直是工业界的主力。但它也有自己的包袱：因为约束只管得住**速度**、管不住**位置**，浮点误差和迭代残差会逐帧累积成肉眼可见的位置漂移（叠在一起的箱子慢慢互相陷进去）。为了把陷进去的物体推出来，引擎不得不引入 Baumgarte 位置稳定项（容易额外注入虚假动量）或者拆分伪速度求解（Split Impulse）；一旦还要把刚体与布料、绳索、软体放到一起耦合求解，雅可比矩阵和冲量系统的复杂度就会急剧膨胀。

### 3. 基于位置的动力学（PBD）与扩展位置动力学（XPBD）

2006 年，Matthias Müller 等人提出了**基于位置的动力学（Position-Based Dynamics, PBD）**，把传统动力学的主次关系直接倒了过来：

- **位置才是第一公民**：每一帧先按外力（如重力）大胆预测一个临时新位置 $\tilde{\mathbf{x}}$；如果两个物体重叠了 $0.02\,\text{m}$，不绕弯算力，也不绕弯算速度冲量，**直接按质量反比把两者的位置推开，让它们严丝合缝地停在表面上**。
- **速度由位置反推**：约束修好位置后，用修好的真实位置减去本步起点位置除以时间步长，直接得出隐式更新后的速度：

$$
\mathbf{v} = \frac{\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}}{\Delta t}
$$

直接改位置带来了一个巨大的工程红利：**它从根源上消灭了位置漂移，也绝不会像罚函数弹簧那样因为过冲而振荡发散**，天然带有隐式积分级别的数值稳定性。

早期 PBD 有两个著名的短板：一是约束的“软硬程度”会随着迭代次数和帧率变化（帧率越高弹簧越硬），缺乏真实的物理刚度单位；二是纯靠位置推开没法精确表达恢复系数（弹性反弹）和动摩擦耗散。

2016 年至 2020 年间，Miles Macklin 与 Matthias Müller 提出了 **XPBD（Extended Position-Based Dynamics）** 以及**子步求解（Substepping）**刚体框架，彻底补齐了这两块拼图：

1. **引入物理柔度 $\alpha$（Compliance，即刚度的倒数 $\alpha = 1/k$）**：通过拉格朗日乘子增量公式中的时间步缩放项 $\tilde{\alpha} = \alpha / \Delta t^2$，让硬刚体碰撞（$\alpha = 0$）和具备精确胡克刚度 $k$ 的软弹簧/关节（$\alpha > 0$）统一在同一个位置约束公式下，且刚度不再随帧率或子步数漂移。
2. **双阶段求解（位置求解 + 速度求解）**：位置阶段（`solve_positions`）负责消除穿透、处理静摩擦锁死与关节几何约束；紧接着在速度更新后运行一次独立的速度阶段（`solve_velocities`），对照碰撞前的速度实现精确的弹性恢复系数（Restitution）和动摩擦阻尼。

| 维度 | 罚函数弹簧法（Penalty） | 冲量速度求解器（Box2D / Rapier） | 扩展位置动力学（XPBD / `bevy_newton`） |
| :--- | :--- | :--- | :--- |
| **核心状态量** | 力 $\mathbf{F} \to$ 加速度 $\mathbf{a}$ | 速度 $\mathbf{v}$ 与冲量 $j$ | 位置 $\mathbf{x}$、姿态 $\theta$ 与乘子 $\lambda$ |
| **穿透消除方式** | 靠下一帧大弹簧力往回顶 | 靠 Baumgarte 补偿或伪速度修正 | 当步直接在位置空间投影推开 |
| **大步长稳定性** | 极差（刚度稍高即过冲爆炸） | 良好（Baumgarte 过大时仍有弹跳） | 极佳（隐式速度反推，天然抑制发散） |
| **物理刚度标定** | 直接对应胡克系数 $k$ | 软约束需额外推导 CFM/ERP 参数 | 柔度 $\alpha = 1/k$，与帧率/子步数解耦 |
| **实现复杂度** | 简单但无法用于硬刚体 | 较重（雅可比矩阵、热启动、分裂冲量） | 直观（几何投影 + 动量守恒速度反射） |

```admonish note title="XPBD 的两篇奠基文献"
如果你想对照学术原著阅读本书的代码，最核心的参考资料只有两篇，且数学符号非常平易近人：
1. Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*（提出柔度 $\tilde{\alpha} = \alpha / \Delta t^2$，解决刚度依赖帧率的问题）。
2. Matthias Müller et al. (2020), *Detailed Rigid Body Simulation with Extended Position Based Dynamics*（把刚体旋转、子步循环、`solve_positions` 与 `solve_velocities` 双阶段刚体碰撞完整落地；`bevy_newton` 的主循环正是这篇论文的 2D 实现）。
```

---

## 为什么 XPBD 天生契合 Bevy 的 ECS 架构？

很多面向对象风格的物理引擎会把所有数据塞进一个庞大的 `RigidBody` 类：位置、线速度、角速度、碰撞形状指针、材质、岛标记、接触链表全挂在同一个堆分配对象上。求解器遍历时指针满天飞，CPU 缓存命中率惨不忍睹。

而在 XPBD 里，整个模拟步被拆成了几段职责极其纯粹的数据流水线——有的阶段只读写位置和速度，有的阶段只读碰撞几何生成接触点，有的阶段只根据接触法线修正速度。这恰恰就是 **ECS（Entity-Component-System，实体-组件-系统）** 最擅长表达的结构：

- **实体（Entity）** 只是一个轻量级整数 ID；
- **组件（Component）** 是扁平的纯数据切片：`Pos(Vec2)`、`PrevPos(Vec2)`、`Rot`、`Vel(Vec2)`、`Mass(f32)`、`Restitution(f32)` 各自连续排列在 Bevy 的 Archetype 内存表里；
- **系统（System）** 是按严格顺序执行的函数，只向调度器声明自己需要访问的那三四个组件切片。

![ECS 与 XPBD 固定时间步流水线](images/svg/ecs-xpbd-pipeline.svg)

在 `bevy_newton` 中，我们把这套流水线挂载在 Bevy 的 **`FixedUpdate`** 固定时间步调度器上（默认 `DELTA_TIME = 1.0 / 60.0` 秒），并在每个固定帧内部驱动一个专用的子步调度器 `PhysicsSubstepSchedule` 循环执行 `N` 次（默认 `DEFAULT_SUBSTEPS = 12`，即单子步时长 $\Delta t_{\text{sub}} = \frac{1}{720}\,\text{s}$）：

```mermaid
flowchart TD
    Start(["FixedUpdate 触发 (dt = 1/60 s)"]) --> Gate{"physics_should_run?<br/>(未暂停 或 单步触发)"}
    Gate -- "否" --> End(["跳过本帧物理计算"])
    Gate -- "是" --> Broad["宽相碰撞收集 (PhysicsSet::Broadphase)<br/>update_aabbs -> collect_collision_pairs"]
    Broad --> SubLoop["进入子步循环 run_substep_schedule<br/>循环 N 次 (sub_dt = dt / N)"]

    subgraph Substep["PhysicsSubstepSchedule (单次子步)"]
        direction TB
        S1["① integrate<br/>记录 PrevPos/PrevRot，叠加重力预测新位置，缓存 PreSolveVel"] --> S2["② solve_positions<br/>窄相碰撞检测，按广义逆质量推开穿透 + 静摩擦投影"]
        S2 --> S3["③ solve_distance_joints<br/>按柔度 α 求解距离关节约束"]
        S3 --> S4["④ update_velocities<br/>由 (Pos - PrevPos) / sub_dt 与姿态差反推隐式速度"]
        S4 --> S5["⑤ solve_velocities<br/>对照 PreSolveVel 计算弹性恢复反弹 + 动摩擦阻尼"]
    end

    SubLoop --> Substep
    Substep --> NextSub{"已完成 N 个子步?"}
    NextSub -- "否" --> Substep
    NextSub -- "是" --> Sync["同步渲染变换 (PhysicsSet::SyncTransforms)<br/>sync_transforms (Pos/Rot -> Transform) & consume_step_once"]
    Sync --> End
```

看一眼这张流程图，整个引擎的骨架就已经一目了然了：

1. **物理状态与渲染 `Transform` 彻底解耦**：物理计算全程在紧凑的 2D 组件 `Pos(Vec2)` 和 `Rot { cos, sin }` 上跑，完全不碰 Bevy 渲染层庞大的 3D `Transform`（含 `Vec3` 位移、`Quat` 四元数和 `Vec3` 缩放）。直到 12 个子步全部算完，`sync_transforms` 才一次性把最终的 2D 坐标和朝向写回 `Transform`。这不仅省掉了大量无谓的 3D 数学开销，将来如果想做高刷新率屏幕的帧间插值渲染，也只需要改 `sync_transforms` 一个系统。
2. **宽相收集在帧级、窄相求解在子步级**：每帧开头算一次扩张包络盒 `Aabb` 并筛出潜在碰撞对 `CollisionPairs`，随后 12 个微小子步只在这批候选对上高速迭代 `integrate -> solve_positions -> update_velocities -> solve_velocities`。

---

## 从 Bevy 0.6/0.7 到 Bevy 0.20：现代架构迁移对照

如果你之前读过 Johan Helsing 2022 年的原版文章，并尝试在今天的 Rust 工具链上照着敲代码，编译器大概会在前十行就报出一屏幕错误。四年来 Bevy 经历了数次脱胎换骨的 API 演进，`bevy_newton` 直接建立在最新的 **Bevy `0.20`（Rust 2024 Edition）** 之上。

下面这张对照表列出了最关键的五处现代化改造，方便老读者迅速对齐坐标：

| 模块功能 | 2022 原版教程（Bevy 0.6 / 0.7） | 本书 `bevy_newton`（Bevy 0.20） | 演进带来的实际收益 |
| :--- | :--- | :--- | :--- |
| **固定时间步与子步** | 手写 `SystemStage::parallel()` + `FixedTimestep` 运行条件 | 原生 `FixedUpdate` + `Time::<Fixed>` + 自定义 `#[derive(ScheduleLabel)] PhysicsSubstepSchedule` | 帧率累积器由引擎内核接管，子步本身也是标准 Bevy Schedule，系统解耦清晰 |
| **实体生成与组件依赖** | `.spawn_bundle(PbrBundle { .. }).insert_bundle(ParticleBundle { .. })` | 元组直接 `commands.spawn((..))` + **Required Components** `#[require(Pos, PrevPos, Mass, ..)]` | 挂一个 `DynamicBody` 自动补齐全部物理状态组件，告别漏挂组件导致的静默失效 |
| **成对实体可变查询** | `unsafe { query.get_unchecked(a) }` 手写裸断言 | 100% 安全 Rust：`query.get_many_mut([entity_a, entity_b])` | 编译期与运行期双重保证无别名可变借用，**全库零 `unsafe` 代码块** |
| **2D 图形渲染** | 借用 3D `PbrBundle` + `Icosphere` + 无光照 `StandardMaterial` 凑合画圆 | 原生 2D 管线：`Camera2d` + `Mesh2d(meshes.add(Circle::new(r)))` + `MeshMaterial2d` | 真正的正交 2D 渲染，无需生成 3D 法线切线，启动与渲染开销大幅降低 |
| **调试器与状态检视** | 依赖第三方 `bevy_editor_pls`（常因版本滞后无法编译） | 原生 `Gizmos` 矢量线框/法线箭头 + `serde_json` 确定性场景快照存取（`NewtonDebugPlugin`） | 零外部编辑器依赖，随时按空格暂停、`S` 单步推进、`K`/`L` 存档读档复现任意碰撞帧 |

```admonish tip title="同时支持 Required Components、Builder 与 Bundle"
Bevy `0.20` 的 `#[require(...)]`（必需组件）机制非常适合定制实体：只要给实体插入 `DynamicBody` 和 `CircleCollider::new(0.5)`，Bevy 会自动为你补上默认初始化的 `Pos`、`PrevPos`、`Vel`、`Mass`、`Restitution`、`Friction` 等全套底层组件。而在需要指定初速度并自动换算 `PrevPos`、或者按几何尺寸自动计算转动惯量 `MomentOfInertia` 时，`bevy_newton` 也提供了链式构造器（`DynamicCircleBuilder`、`DynamicBoxBuilder`）和经典 `ParticleBundle`，我们在第 01 章和第 05 章会分别体会它们的手感。
```

![Bevy 0.20 扁平 ECS 组件表内存布局与 Required Components 自动展开示意](images/svg/ecs-component-storage.svg)

---

## 全书八章路线图：每一步解决一个真实的物理故障

我们不会在第一章就把所有最终组件一股脑倒给你，而是严格按照“先跑通最简闭环 $\to$ 暴露物理缺陷 $\to$ 推导数学补丁 $\to$ 升级代码”的节奏推进。每一章都有对应的独立可运行示例（位于 `examples/` 目录）：

1. **第 01 章：小球碰撞与 XPBD 核心循环**（`part1_ball_collisions`）
   从单个受重力下落的质点出发，搭建 `Pos` / `PrevPos` 预测—修正闭环；推导双球重叠检测、按逆质量 $w_i = 1/m_i$ 分配位移，以及为什么必须用 `PreSolveVel` 单独跑一遍速度求解才能做出守恒动量的弹性碰撞。
2. **第 02 章：静态刚体、AABB 与弹珠倾泻**（`part2_static_boxes`）
   为什么墙壁和地板应该用逆质量 $w = 0$（`StaticBody`）而不是 `f32::INFINITY`？一步步推导圆形对轴对齐矩形（`BoxCollider`）的边界夹紧（Clamping）几何，重点攻克圆心高速穿入矩形内部时的浅轴逃逸算法，并搭出经典的“弹珠倾泻（Marble Pour）”场景。
3. **第 03 章：堆叠稳定性与子步求解**（`part3_stacking`）
   把十个球竖着叠成高塔，60 Hz 单步求解下塔底立刻被压扁抖动。深入剖析高斯-赛德尔逐对求解的信息传播延迟，用 `PhysicsSubstepSchedule` 将单帧切分为 12 个微小子步，让高塔稳如磐石。
4. **第 04 章：动态矩形与分离轴定理（SAT）**（`part4_dynamic_boxes`）
   让箱子也动起来！推导二维分离轴定理（SAT）的 4 轴投影重叠检测与 Sutherland-Hodgman 接触边裁剪，统一处理圆—圆、圆—箱、箱—箱三类碰撞对。
5. **第 05 章：二维旋转动力学与刚体构造器**（`part5_spinning`）
   不会旋转的箱子撞击边角时像冰球一样平移，假得一眼就能看穿。引入二维单位旋量 `Rot { cos, sin }`、转动惯量 $I$、力臂叉乘 $\mathbf{r} \times \mathbf{n}$ 与广义逆质量，让偏心撞击自然激发旋转翻滚。
6. **第 06 章：物理调试器、单步执行与快照回放**（`part6_debugging`）
   60 帧一闪而过的法线符号 bug 靠 `println!` 根本抓不住。用 Bevy 原生 `Gizmos` 画出碰撞框、速度矢量与接触法线，结合运行条件实现暂停、逐帧单步、鼠标拖拽发射刚体与 JSON 现场快照存取。
7. **第 07 章：库仑静摩擦与动摩擦求解**（`part7_friction`）
   没有摩擦力的世界像涂满了润滑油，斜坡上的木块永远停不住。在位置阶段引入受库仑摩擦锥 $|\Delta \lambda_t| \le \mu_s \lambda_n$ 约束的切向纠偏实现零滑移静摩擦锁死，在速度阶段补上动摩擦冲量衰减。
8. **第 08 章：柔度约束（Compliance）与引擎架构演进**（`part8_joints_compliance`）
   亮出 **X**PBD 中那个 `X` 的真正威力：用 $\tilde{\alpha} = \alpha / \Delta t^2$ 实现帧率无关的软硬距离关节（悬索桥与钟摆），并展望空间哈希宽相加速、休眠岛（Island Sleeping）、连续碰撞检测（CCD）以及通往工业级引擎 **Avian** 的演进之路。

---

## 动手热身：跑通工作区与最小示例

进入第一章推导之前，先确认本地工具链能顺利编译运行 `bevy_newton`。进入项目根目录执行测试与最简示例：

```bash
# 运行全部无头物理集成测试（自由落体、动量守恒、堆叠、旋转、静摩擦等）
cargo test

# 启动 30 行极简快速上手窗口
cargo run --example simple
```

打开 `examples/simple.rs`，可以看到在 Bevy `0.20` 中挂载 `NewtonPlugin`、搭一块静态底板并扔下一颗弹性小球只需不到四十行代码：

```rust
use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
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

    // 静态地板 (w = 0)
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(14.0, 0.8))),
        MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
        StaticBoxBuilder::from_wh(14.0, 0.8)
            .pos(Vec2::new(0.0, -3.5))
            .build(),
    ));

    // 受重力下落并弹跳的小球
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

```admonish warning title="建议开启编译优化（特别是 Debug 模式运行多刚体场景时）"
物理模拟与 Bevy 渲染对浮点运算吞吐量比较敏感。如果在后续弹珠倾泻或高塔堆叠示例中觉得纯 Debug 构建帧率偏低，可以加上 `--release` 运行（例如 `cargo run --release --example part2_static_boxes`），或者在 `Cargo.toml` 中为依赖项配置 `[profile.dev.package."*"] opt-level = 3`。
```

### 课后思考与小实验

1. **手算临界刚度**：回到前面的罚函数弹簧算例。如果我们坚持不用子步、保持 $\Delta t = \frac{1}{60}\,\text{s}$ 不变，为了满足稳定性上限 $\Delta t < \frac{2}{\sqrt{k/m}}$（取 $m = 1.0\,\text{kg}$），弹簧刚度 $k$ 最大不能超过多少 $\text{N/m}$？在这个最大安全刚度下，一个 $10\,\text{kg}$ 的重球静止放在地板上，会往下陷多少毫米？
2. **观察固定时间步与渲染帧率的分离**：打开 `examples/simple.rs`，在 `.add_plugins((DefaultPlugins, NewtonPlugin))` 后面补上一行 `.insert_resource(Time::<Fixed>::from_seconds(1.0 / 10.0))`（覆盖 `NewtonPlugin` 内部默认注册的 `1.0 / 60.0`，让物理每秒只跑 10 步，而渲染窗口仍保持 60+ FPS）。观察画面中小球的运动为什么会出现“阶梯状跳动”？进一步思考：在默认 `SubstepCount(12)` 下，`PrevPos` 存的是**第 12 个子步**的起点而非整帧起点——如果想用 `Time::<Fixed>::overstep_fraction()` 在 `sync_transforms` 里做完整的帧间平滑插值，除了把子步设为 `SubstepCount(1)` 之外，在开启多子步时应该在 `run_substep_schedule` 之前额外保存一个什么样的帧级位置快照组件（例如 `FramePrevPos`）？

带着这两个问题，我们翻开第一章，亲手把第一对碰撞小球写出来。
