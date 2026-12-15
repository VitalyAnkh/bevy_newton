# 堆叠稳定性与子步求解

<!-- toc -->

前两章跑通了圆球对撞与静态挡板上的弹珠倾泻，单个刚体的落地反弹已经像模像样。现在做个最朴素的压力测试：在刚性地板上竖直叠起 10 个圆球或 10 个木箱，以 60 Hz 固定帧率（$\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$）运行模拟。

按下运行键，画面往往让人大跌眼镜——原本坚硬的刚体突然变得像一摞没烤熟的舒芙蕾：最底层的球肉眼可见地陷进地板里，中间几层互相挤压重叠，整根柱子像拉手风琴一样上下抽搐；要是叠到 15 层，不出一秒钟整座塔就会原地炸散。

![高塔堆叠对比：大步长单步挤压坍塌 vs 多子步稳如磐石](images/ch03-tower-stacking.png)

堆叠稳定性（Stacking Stability）是试探所有实时物理引擎成色的试金石。单个小球落地时，系统里只有一个接触约束说了算；可一旦十个物体上下咬合，十组接触约束同时抢夺中间刚体的位置，单帧大步长求解器的短板立刻暴露无遗。

本章我们先拆解 60 Hz 单步求解导致高塔坍塌的两条数学病根，随后引入 XPBD 论文的杀手锏——**子步求解（Substepping）**，用宽相配对摊销 $O(M^2)$ 碰撞开销，并在 Bevy `0.20` 中基于独立子调度器 `PhysicsSubstepSchedule` 把整条流水线跑得既稳又快。

---

## 为什么 60 Hz 单步求解撑不住十层高塔？

把高塔发软、抖动甚至爆裂的现场慢放成单步数据，罪魁祸首可以归结为两件事：**逐对高斯-赛德尔（Gauss-Seidel）松弛的有限传播速度**，以及**大时间步长 $\Delta t$ 注入的重力二次方下坠与伪速度**。

### 1. 高斯-赛德尔逐对拉扯：支撑信号每遍只能往上爬一层

回顾 `solve_positions` 的工作方式：它遍历碰撞对列表，每次用 `bodies.get_many_mut([entity_a, entity_b])` 取出两个刚体，算完位置修正后**立刻原地写回** `Pos`。数值线性代数里把这种“边算边改、下一对直接读取上一对新位置”的迭代策略称为**高斯-赛德尔松弛（Gauss-Seidel Relaxation）**。

处理孤立的双球碰撞时，原地写回干净利落；但遇到“地板—球 1—球 2—球 3”串联而成的约束链时，逐对求解就会引发约束之间的拉锯战：

1. **积分预测阶段（`integrate`）**：假设三个完全相同的圆球静止叠在地板上，初始时刻恰好处在零重叠接触状态。重力加速度 $g = -9.81\,\text{m/s}^2$ 对所有动态刚体一视同仁——这一步结束时，球 1、球 2、球 3 同步向下跌落完全相同的距离 $\Delta y_{\text{grav}} = g \Delta t^2$。
   注意一个极容易被忽略的事实：**刚做完重力预测时，球 1 与球 2 之间的中心距、球 2 与球 3 之间的中心距根本没有缩短！此时唯一发生几何穿透的，只有最底下的“地板 vs 球 1”。**
2. **如果碰撞对凑巧先遍历上层、后遍历地板**：求解器检查（球 2, 球 3）时重叠为 $0$，跳过；检查（球 1, 球 2）时重叠也为 $0$，跳过；最后检查（地板, 球 1），把球 1 单独往上顶回地面。结果球 1 一头扎进球 2 肚子里，而这一帧的位置求解已经结束了！
3. **就算按最理想的“自底向上”顺序遍历**：
   - 先解（地板, 球 1）：地板质量无限大（$w_{\text{floor}} = 0$），球 1 被完整顶回地面，但这一下直接制造了球 1 与球 2 之间的重叠；
   - 再解（球 1, 球 2）：两球质量相等（$w_1 = w_2$），位置修正对半分——球 2 只被往上推了一半，**球 1 却被球 2 反过来向下压回地板里一半**！
   - 接着解（球 2, 球 3）：球 2 又被球 3 往下压回一半……

![高斯-赛德尔逐对更新顺序与支撑波向上传播衰减](images/svg/gauss-seidel-wave-order.svg)

换句话说，地板“不可穿透”的刚性支撑信号，在单遍高斯-赛德尔扫描中就像穿过一串软弹簧，每往上传递一层就被对半削弱一次，同时把下层刚体重新压进地板。叠的层数越多，底层替整座塔背负的残余穿透就越深。

### 2. 大步长 $\Delta t$ 的重力下陷与隐式伪速度放大

位置没彻底推开只是灾难的前半截，后半截出在 XPBD 的隐式速度更新公式上：

$$
\mathbf{v} = \frac{\mathbf{p}_{\text{solved}} - \mathbf{p}_{\text{prev}}}{\Delta t}
$$

在 $\Delta t = \frac{1}{60}\,\text{s}$ 的单步积分下，单帧自由落体下坠量为 $|g|\Delta t^2 \approx 2.725\,\text{mm}$，预测速度高达 $|g|\Delta t = 0.1635\,\text{m/s}$。一旦 `solve_positions` 留下哪怕 $1.36\,\text{mm}$ 的残余下陷，除以 $\Delta t = \frac{1}{60}\,\text{s}$ 后，本该静止躺在地板上的底层小球就会凭空获得 $-0.082\,\text{m/s}$ 的向下速度，上层小球更是带着 $-0.123\,\text{m/s}$ 的向下冲量冲进下一帧。

到了下一帧，残余速度叠加上新一轮重力，穿透更深；穿透越深，下一轮位置修正把球猛推回来时产生的反向伪速度又越大——轻则整摞球软绵绵地上下呼吸抖动，重则在某一次过冲后直接炸飞。

---

## XPBD 的破局之道：为什么子步（Substepping）远胜多轮迭代？

既然单遍扫描不够让地板的支撑力传到塔顶，最直觉的补救办法似乎是在同一个 $\Delta t = \frac{1}{60}\,\text{s}$ 内，给 `solve_positions` 套一层循环，连跑 $K = 10$ 遍甚至 $20$ 遍位置投影。这也是早期经典 PBD（Position-Based Dynamics, Müller et al. 2007）的标准做法。

然而在 2019 年，Miles Macklin 等人在奠定现代实时物理格局的论文 *Small Steps in Physics Simulation* 中给出了一个颠覆传统的结论：**在完全相同的计算预算下（例如每帧同样执行 12 次约束投影），把时间步长切碎成 $N = 12$ 个子步（$\Delta t_{\text{sub}} = \Delta t / 12$）、每个子步只跑 1 遍约束求解，其收敛精度、刚度表现和能量稳定性远远碾压“1 个大步长 $\times$ 12 遍求解器迭代”！**

为什么同样是算 12 遍碰撞对，“切小时间步”会比“原地多迭代”强这么多？算清两笔账就全明白了：

1. **单步重力扰动按 $1 / N^2$ 平方级坍缩**：
   每个子步的时间长度缩短为 $h = \frac{\Delta t}{N}$。在 `integrate` 中，单次重力注入的速度增量变为 $|g|h \propto \frac{1}{N}$，而**单次重力造成的几何下坠量**是：
   $$
   |\Delta y_{\text{grav}}| = |g| h^2 = |g| \left(\frac{\Delta t}{N}\right)^2 = \frac{1}{N^2} |g|\Delta t^2
   $$
   取 `bevy_newton` 的默认配置 $N = 12$（即 $h = \frac{1}{720}\,\text{s} \approx 1.389\,\text{ms}$），每个子步重力只让刚体下移 $\frac{2.725\,\text{mm}}{144} \approx \mathbf{0.0189\,\text{mm}}$！几何穿透缩小了整整 **144 倍**，约束求解器始终工作在极微小的线性扰动区间内，几乎不需要大刀阔斧的位置搬运就能维持平衡。
2. **速度与接触几何在每个子步实时刷新**：
   在“1 大步 $\times$ 12 遍位置迭代”方案里，刚体先一口气跌落 $2.725\,\text{mm}$，12 遍迭代期间速度从未更新，也没有执行恢复系数与动摩擦修正（`solve_velocities`）；一旦刚体带有高速旋转（第 05 章），大步长线性外推还会造成几何失真。而在子步方案中，**每一个子步都完整走完 `积分预测 -> 位置投影 -> 隐式速度导出 -> 速度冲量求解` 闭环**，伪速度刚一冒头就在当前 $1.389\,\text{ms}$ 子步末尾被 `solve_velocities` 掐灭，绝不留到下一个子步滚雪球。

![大步长单步残余穿透 vs 多子步底部支撑平滑收敛](images/svg/substep-convergence.svg)

```admonish note title="同算力实测对比：1 步 × 12 次迭代 vs 12 子步 × 1 次迭代"
取 10 个竖直堆叠的 $1\,\text{kg}$ 圆球（$r = 0.5\,\text{m}, e = 0$），在每帧固定执行 **12 次**碰撞对扫描的严格同等算力下跑完第 1 帧（$t = 1/60\,\text{s}$）：
- **经典 PBD（1 大步 $\times$ 12 次位置迭代）**：最大残余穿透为 **$0.439\,\text{mm}$**，帧末最大残余漂移速度为 **$0.134\,\text{m/s}$**；
- **XPBD 子步法（12 子步 $\times$ 1 次位置迭代）**：最大残余穿透降至 **$0.195\,\text{mm}$**，帧末最大残余速度降至 **$0.069\,\text{m/s}$**——不仅误差直接砍半，进入多帧稳态后静态下陷更是按 $1/N^2$ 缩小两个数量级，且完全消除了大步长下的接触面微弹跳抖动。
```

---

## 摊销 $O(M^2)$ 开销：宽相每帧收集一次与速度安全边距

把时间步切成 $N = 12$ 份后，如果直接在每个子步里对场景中所有 $M$ 个刚体做两两窄相碰撞检测，性能立刻会撞上一堵墙。

算一下调用次数：假设场景里有 $M = 300$ 个小球，两两组合共有 $\frac{300 \times 299}{2} = 44{,}850$ 对。如果 12 个子步每一步都全量配对，单个 60 Hz 物理帧就要执行 **$44{,}850 \times 12 = 538{,}200$ 次**窄相几何测试，每秒超过三千两百万次！Johan Helsing 在原版教程第 3 篇里刚把 `DELTA_TIME` 除以 `10`，笔记本帧率当场就掉到了 3 FPS。

XPBD 原论文给出的工程解法非常干净：**把“寻找可能相撞的候选对（Broadphase）”与“高频求解接触约束（Substep Narrowphase & Solver）”拆成内外两层频率：**

- **外层（每个 `FixedUpdate` 跑 1 次，60 Hz）**：为每个碰撞体计算世界空间轴对齐包围盒 `Aabb { min, max }`，筛选出包围盒相交的候选实体对写入 `CollisionPairs(Vec<(Entity, Entity)>)` 资源（同时直接跳过“静态刚体 vs 静态刚体”的无意义组合）。
- **内层（每个子步跑 1 次，共 $N = 12$ 次，720 Hz）**：`solve_positions` 只遍历 `CollisionPairs` 中那几十对真正挨在一起的邻居，彻底甩掉全局 $O(M^2)$ 双重循环。

### 隐蔽陷阱：子步中途撞上的高速球漏检怎么办？

把候选对收集提到子步循环外面，会引入一个极隐蔽的边界 Bug：

假设在当前帧开头（第 0 子步前），两个相向高速飞行的圆球表面还隔着 $2\,\text{mm}$ 缝隙。如果只按它们当前的几何半径生成紧致的 `Aabb`，两个包围盒不相交，`collect_collision_pairs` 就会把这对球丢弃。结果到了第 6 个子步，两球在半路迎头撞上——由于它们不在本帧的 `CollisionPairs` 名单里，后半帧的 6 个子步对这次碰撞视而不见，直到下一帧两球已经深深嵌进彼此体内时才猛然把它们弹飞，画面上就会出现诡异的“穿模后突然炸开（Popping）”。

![宽相紧致包围盒中途漏检 vs 速度安全边距包络全子步轨迹](images/svg/ch03-broadphase-safety-margin.svg)

解决办法是在更新 `Aabb` 时，给动态刚体的包围盒外扩一圈与速率成正比的**速度安全边距（Velocity Safety Margin）**：

$$
\text{margin} = k \cdot \Delta t \cdot \|\mathbf{v}\|
$$

其中 $\Delta t$ 是外层完整帧步长（$\frac{1}{60}\,\text{s}$），$\|\mathbf{v}\| \cdot \Delta t$ 是刚体在一整帧内的匀速位移量；乘以系数 $k = 2.0 > 1$ 是为了给这一帧内重力加速或被其他刚体撞击突然加速留出富余空间。

打开 `src/collision.rs`，可以看到 `update_aabbs` 与 `collect_collision_pairs` 的完整实现：

```rust
/// 速度安全边距乘数（`k = 2`），外扩宽相 AABB，防止高速运动物体在同一 `FixedUpdate` 帧的各子步间漏检。
const AABB_VEL_MARGIN_FACTOR: f32 = 2.0;

/// 每个 `FixedUpdate` 步进收集一次的宽相候选实体对列表。
#[derive(Resource, Debug, Default, Clone)]
pub struct CollisionPairs(pub Vec<(Entity, Entity)>);

/// 每个固定步进重算所有碰撞体的世界空间 [`Aabb`]，并按速度比例为动态刚体外扩安全边距。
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

静止堆叠的刚体 $\|\mathbf{v}\| \approx 0$，外扩边距几乎为零，不会塞入多余的伪邻居；高速飞行的弹体则自动撑开保护伞，把整帧 12 个子步可能扫过的空间全部纳入 `CollisionPairs`。

---

## 在现代 Bevy `0.20` 中构建 `PhysicsSubstepSchedule`

在 Bevy 0.6/0.7 时代，调度器不支持干净的嵌套子循环，Johan Helsing 不得不手写一个状态机式的 `ShouldRun::YesAndCheckAgain` 运行条件，把整个阶段反复重跑 10 遍，再用 `first_substep` / `last_substep` 掩码把宽相和 `Transform` 同步强行屏蔽掉 9 遍，写起来既绕又容易出错。

到了现代 Bevy `0.20`，ECS 原生支持**自定义独立调度表（Custom `Schedule` + `#[derive(ScheduleLabel)]`）**。我们可以把子步内循环独立封装成一张名为 `PhysicsSubstepSchedule` 的子调度表，再在外层 `FixedUpdate` 中通过一个独占系统（Exclusive System `fn(&mut World)`）精确循环调用 `world.run_schedule(PhysicsSubstepSchedule)` $N$ 次。

整条 `FixedUpdate` 流水线的层次关系一目了然：

```mermaid
flowchart TD
    Tick["FixedUpdate 固定步进 (Δt = 1/60 s, .run_if(physics_should_run))"] --> Broad["PhysicsSet::Broadphase (每帧 1 次)"]
    subgraph Broadphase["宽相阶段"]
        U["update_aabbs (外扩 2·Δt·|v| 安全边距)"] --> C["collect_collision_pairs -> Res&lt;CollisionPairs&gt;"]
    end
    Broad --> U
    C --> SubEntry["PhysicsSet::Substeps: run_substep_schedule(&mut World)"]
    SubEntry --> CalcDt["更新 SubstepDt(Δt / N), 循环 k = 1..=N"]
    subgraph SubLoop["PhysicsSubstepSchedule (每帧循环 N = SubstepCount 次)"]
        S1["SubstepSet::Integrate (integrate: 重力预测 & PreSolveVel)"] --> S2["SubstepSet::SolvePositions (solve_positions -> solve_distance_joints)"]
        S2 --> S3["SubstepSet::UpdateVelocities (update_velocities: (p - p_prev) / sub_dt)"]
        S3 --> S4["SubstepSet::SolveVelocities (solve_velocities: 恢复系数 & 动摩擦)"]
    end
    CalcDt --> S1
    S4 -->|"k < N: 下一子步"| S1
    S4 -->|"k == N: 子步完成"| Sync["PhysicsSet::SyncTransforms (每帧 1 次: sync_transforms -> consume_step_once)"]
```

### 1. 子步资源定义（`src/components.rs`）

我们用两个轻量级资源管理子步参数：`SubstepCount` 允许用户在运行时动态调整每帧子步数（默认 `DEFAULT_SUBSTEPS = 12`），`SubstepDt` 则存放当前计算好的单子步时长 $h = \Delta t / N$：

```rust
/// 默认固定物理帧步长（`60 Hz`）。
pub const DELTA_TIME: f32 = 1.0 / 60.0;

/// 每个 `FixedUpdate` 默认执行的 XPBD 子步数（`sub_dt = 1 / 720 s`）。
pub const DEFAULT_SUBSTEPS: u32 = 12;

/// 每个固定时间步执行的 XPBD 子步次数（默认 `12`）。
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

/// 在运行 `PhysicsSubstepSchedule` 前自动更新的当前单子步时长 `Δt_sub = Δt / N`。
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct SubstepDt(pub f32);
```

### 2. 注册子调度表与外层驱动循环（`src/solver.rs` & `src/lib.rs`）

在 `src/solver.rs` 中，我们定义外层 `PhysicsSet`、内层 `SubstepSet`、调度标签 `PhysicsSubstepSchedule` 以及驱动内循环的 `run_substep_schedule`：

```rust
/// `bevy_newton` 外层 `FixedUpdate` 系统集。
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum PhysicsSet {
    /// 每个固定步进更新一次碰撞体 AABB 并收集候选碰撞对。
    Broadphase,
    /// 按 `sub_dt = dt / substeps` 循环执行 [`PhysicsSubstepSchedule`] 共 `SubstepCount` 次。
    Substeps,
    /// 将 `Pos` 与 `Rot` 同步回 Bevy `Transform`，并复位单步请求标记。
    SyncTransforms,
}

/// 在 [`PhysicsSubstepSchedule`] 内部按序执行的子步系统集。
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum SubstepSet {
    Integrate,
    SolvePositions,
    UpdateVelocities,
    SolveVelocities,
}

/// 每个 `FixedUpdate` 循环运行 `N = SubstepCount` 次的独立 Bevy 子调度表。
#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PhysicsSubstepSchedule;

/// 更新 [`SubstepDt`] 并连续驱动 [`PhysicsSubstepSchedule`] 运行 `N` 次的独占系统。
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

而在 `NewtonPlugin::build`（`src/lib.rs`）中，两张调度表各司其职，没有任何多余的条件分支：

```rust
        // 配置独立的子步内循环调度表（每个 FixedUpdate 执行 N 次）。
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

        // 配置受 `physics_should_run` 运行条件门控的外层 `FixedUpdate` 管线。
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

### 3. 把子步步长 `SubstepDt` 贯彻到积分与初值构造

切入子步架构后，所有位于 `PhysicsSubstepSchedule` 内部的时间量纲都必须从外层 `DELTA_TIME` 替换为 `Res<SubstepDt>`（记为 $h$）：

- `integrate`（`src/integrator.rs`）：`vel.0 += gravity.0 * h; pos.0 += vel.0 * h;`
- `update_velocities`（`src/integrator.rs`）：`vel.0 = (pos.0 - prev_pos.0) * (1.0 / h);`
- `solve_positions`（第 08 章柔度缩放）：`alpha_tilde = alpha / (h * h);`

````admonish warning title="极易踩坑的初值陷阱：PrevPos 必须按子步步长回推！"
生成带初速度 `vel` 的刚体时（例如 `ParticleBundle::new_with_pos_and_vel` 或 `DynamicCircleBuilder::build`），`PrevPos` 的初始化必须使用单子步时长 `DEFAULT_SUB_DT = DELTA_TIME / DEFAULT_SUBSTEPS as f32`，绝不能沿用整帧的 `DELTA_TIME`：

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

尽管 `integrate` 在每个子步开头都会执行 `prev_pos.0 = pos.0`，但如果外部代码或单步测试直接基于初始 `Pos - PrevPos` 测量位移，混用 `DELTA_TIME` 与 `SubstepDt` 会导致初速度瞬间放大 12 倍！时刻牢记：**在子步 XPBD 中，`PrevPos` 的物理定义是“上一个子步起点的位置”，而非“上一渲染帧的位置”。**
````

---

## 数值算例：3 球竖直堆叠在单步 $\Delta t$ 与 10 / 12 子步下的精确推演

口说无凭，我们拿纸笔把一组真实数字从头算到尾，亲眼看看单步大步长是如何把球压进地板的，而子步求解又是如何把误差抹平的。

### 场景设定

- **静态刚性地板**：顶面位于 $y = 0.0\,\text{m}$，逆质量 $w_{\text{floor}} = 0$。
- **3 个全等圆球**：质量 $m_1 = m_2 = m_3 = 1.0\,\text{kg}$（逆质量 $w_1 = w_2 = w_3 = 1.0\,\text{kg}^{-1}$），半径 $r = 0.5\,\text{m}$（球心理想间距 $2r = 1.0\,\text{m}$），恢复系数 $e = 0.0$（完全非弹性接触）。
- **$t = 0$ 初始静止状态**（刚好零重叠贴合）：
  - 球 1（底层）：$y_1^{(0)} = 0.5000000\,\text{m},\; v_1^{(0)} = 0$
  - 球 2（中层）：$y_2^{(0)} = 1.5000000\,\text{m},\; v_2^{(0)} = 0$
  - 球 3（顶层）：$y_3^{(0)} = 2.5000000\,\text{m},\; v_3^{(0)} = 0$
- **重力加速度**：$g = -9.81\,\text{m/s}^2$，目标推进一整帧 $\Delta t = \frac{1}{60}\,\text{s}$。
- **接触对遍历顺序**：统一采用最有利于支撑传播的**自底向上顺序**：`（地板, 球 1） -> （球 1, 球 2） -> （球 2, 球 3）`。

---

### 方案 A：无子步（$N = 1,\; h = \Delta t = \frac{1}{60}\,\text{s}$）

#### 第 1 步：`integrate`（重力预测）

记录 `prev_y = [0.5, 1.5, 2.5]` 后，三球同步获得预测速度与位移：

$$
v_{\text{pred}} = 0 + (-9.81) \times \frac{1}{60} = -0.163500\,\text{m/s}
$$

$$
\Delta y_{\text{grav}} = v_{\text{pred}} \times \frac{1}{60} = -9.81 \times \frac{1}{3600} = -0.0027250\,\text{m} = -2.7250\,\text{mm}
$$

预测位置变为：

$$
y_1 = 0.4972750\,\text{m},\quad y_2 = 1.4972750\,\text{m},\quad y_3 = 2.4972750\,\text{m}
$$

#### 第 2 步：`solve_positions`（单遍自底向上高斯-赛德尔投影）

1. **求解（地板, 球 1）**：
   地板顶面在 $y = 0$，球 1 半径 $0.5\,\text{m}$，穿透深度 $d_{f1} = 0.5 - 0.4972750 = 0.0027250\,\text{m}$。因为 $w_{\text{floor}} = 0, w_1 = 1$，球 1 承担 $100\%$ 修正：
   $$y_1 \leftarrow 0.4972750 + 0.0027250 = 0.5000000\,\text{m}$$
2. **求解（球 1, 球 2）**：
   此时球心距为 $y_2 - y_1 = 1.4972750 - 0.5000000 = 0.9972750\,\text{m}$，穿透深度 $d_{12} = 1.0 - 0.9972750 = 0.0027250\,\text{m}$。两球质量相等（$\frac{w_1}{w_1 + w_2} = 0.5$），各退让一半（$0.0013625\,\text{m}$）：
   $$
   \begin{aligned}
   y_1 &\leftarrow 0.5000000 - 0.0013625 = \mathbf{0.4986375\,\text{m}} \quad (\text{重新陷回地板 } 1.3625\,\text{mm}!) \\
   y_2 &\leftarrow 1.4972750 + 0.0013625 = 1.4986375\,\text{m}
   \end{aligned}
   $$
3. **求解（球 2, 球 3）**：
   此时球心距为 $y_3 - y_2 = 2.4972750 - 1.4986375 = 0.9986375\,\text{m}$，穿透深度 $d_{23} = 1.0 - 0.9986375 = 0.0013625\,\text{m}$。两球再次对半分（各移 $0.00068125\,\text{m}$）：
   $$
   \begin{aligned}
   y_2 &\leftarrow 1.4986375 - 0.00068125 = \mathbf{1.49795625\,\text{m}} \quad (\text{又把球 1–2 重叠挤出 } 0.68125\,\text{mm}!) \\
   y_3 &\leftarrow 2.4972750 + 0.00068125 = \mathbf{2.49795625\,\text{m}}
   \end{aligned}
   $$

单遍位置求解到此结束！盘点现场残余重叠：
- 地板与球 1 重叠：$0.5 - 0.4986375 = \mathbf{1.36250\,\text{mm}}$；
- 球 1 与球 2 重叠：$1.0 - (1.49795625 - 0.4986375) = \mathbf{0.68125\,\text{mm}}$。

#### 第 3 步：`update_velocities` 与 `solve_velocities`

由 $v_i = (y_i - y_{i,\text{prev}}) \times 60$ 导出隐式速度：

$$
v_1 = -0.081750\,\text{m/s},\quad v_2 = -0.122625\,\text{m/s},\quad v_3 = -0.122625\,\text{m/s}
$$

随后 `solve_velocities`（$e = 0$）按同样的接触顺序消去法向接近速度：
1. （地板, 球 1）把 $v_1$ 刹停至 $0.000000\,\text{m/s}$；
2. （球 1, 球 2）发现球 2 正以 $-0.122625\,\text{m/s}$ 砸向静止的球 1，非弹性动量平分把两球速度拉平为 $\frac{0 + (-0.122625)}{2} = \mathbf{-0.0613125\,\text{m/s}}$（球 1 再次被拽着往下掉！）；
3. （球 2, 球 3）把 $v_2 = -0.0613125$ 与 $v_3 = -0.122625$ 拉平为 $\mathbf{-0.091969\,\text{m/s}}$。

一整帧结束后，三颗本该纹丝不动的球既嵌在地板里，又带着近 $0.092\,\text{m/s}$ 的下坠速度冲向下一帧。

---

### 方案 B：切分为 10 子步（$h = \frac{\Delta t}{10} = \frac{1}{600}\,\text{s}$）与 12 子步（$h = \frac{\Delta t}{12} = \frac{1}{720}\,\text{s}$）

现在保持总时长仍为同一帧 $\Delta t = \frac{1}{60}\,\text{s}$，把步长切成 $N = 10$ 个子步（$h = \frac{1}{600}\,\text{s}$）：

- 在**第 1 个子步**中，重力预测位移骤降 100 倍：
  $$\Delta y_{\text{grav}}^{(1)} = -9.81 \times \left(\frac{1}{600}\right)^2 = -0.00002725\,\text{m} = -0.02725\,\text{mm}$$
  第 1 子步做完位置投影后，底层残余穿透只有 $0.013625\,\text{mm}$，残余速度仅有 $-0.0092\,\text{m/s}$。
- 紧接着在**第 2 至第 10 个子步**里，地板的支撑修正信号一轮接一轮地向上传递到球 2 和球 3，每一轮都用 `solve_velocities` 把刚露头的相对下坠速度削平。

走完相同的 $\frac{1}{60}\,\text{s}$ 物理帧后，三种配置的精确数值对比如下表所示：

| 指标（均在 $t = \frac{1}{60}\,\text{s}$ 帧末测量） | 单步求解 ($N = 1,\; h = \frac{1}{60}\,\text{s}$) | 10 子步 ($N = 10,\; h = \frac{1}{600}\,\text{s}$) | `bevy_newton` 默认 12 子步 ($N = 12,\; h = \frac{1}{720}\,\text{s}$) |
| :--- | :---: | :---: | :---: |
| 单子步重力自由下坠 $|g|h^2$ | $2.72500\,\text{mm}$ | $0.02725\,\text{mm}$ (**缩小 100 倍**) | $0.01892\,\text{mm}$ (**缩小 144 倍**) |
| 球 1 帧末高度 $y_1$ | $0.4986375\,\text{m}$ | $0.4999477\,\text{m}$ | $0.4999649\,\text{m}$ |
| **地板—球 1 残余穿透** | **$1.36250\,\text{mm}$** | **$0.05233\,\text{mm}$** (缩小 **26.0 倍**) | **$0.03510\,\text{mm}$** (缩小 **38.8 倍**) |
| **球 1—球 2 残余重叠** | **$0.68125\,\text{mm}$** | **$0.02616\,\text{mm}$** (缩小 **26.0 倍**) | **$0.01755\,\text{mm}$** (缩小 **38.8 倍**) |
| 帧末最大伪速度 $\max |v_i|$ | **$0.091969\,\text{m/s}$** | **$0.002510\,\text{m/s}$** (缩小 **36.6 倍**) | **$0.000173\,\text{m/s}$** (缩小 **531 倍**) |

看最后一行数字：在 $N = 12$ 下，单帧结束时底层穿透只剩 $0.035\,\text{mm}$（不到半根头发丝的直径），残余伪速度被压到了 $0.17\,\text{mm/s}$——在屏幕上肉眼看去，整座高塔就像焊死在钢铁基座上一样纹丝不动。

---

## 运行示例：`part3_stacking` 实时对比子步刚度

现在直接跑起本章配套的可交互示例 `examples/part3_stacking.rs`，亲手验证子步数对高塔刚度的立竿见影效果：

```bash
cargo run --example part3_stacking
```

场景左侧立着 3 列 10 层高的动态矩形木箱塔，右侧在光滑导轨槽内立着 3 列 10 层高的圆球柱，左上角实时显示当前的 `SubstepCount` 与单子步时长 `sub_dt`。核心场景搭建与按键调参代码如下：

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

```admonish tip title="实战性能经验：游戏里 SubstepCount 选多少合适？"
- **`4 ~ 6` 子步**：适合俯视角弹幕、休闲弹球等最高不超过 3～4 层堆叠的轻量场景；
- **`8 ~ 12` 子步（推荐默认值 `12`）**：能够稳稳撑住 10～15 层刚体高塔以及第 08 章的高刚度距离关节，单帧仅耗时几百微秒；
- **`20 ~ 32` 子步**：适合悬索桥、高质量比吊车（如 $1\,\text{kg}$ 绳节吊起 $50\,\text{kg}$ 重锤）等极端约束链。记得务必使用 `cargo run --release --example part3_stacking` 测试大场景性能——Rust 在 Debug 与 Release 优化级别下的向量数学吞吐量相差 10～20 倍。
```

---

## 动手实验

1. **实时退化到单步模式（`SubstepCount = 1`）**：
   运行 `cargo run --example part3_stacking`，连续按键盘 **`[Down]`** 方向键把 `SubstepCount` 从 `12` 一路降到 `1`。观察右侧导轨里的 10 层圆球是如何瞬间向下塌缩重叠的，左侧的 10 层木箱塔又是从第几层开始摇晃坍塌的；随后按 **`[Up]`** 切回 `12`，观察求解器能否把残余重叠重新顶起来。
2. **挑战 25 层摩天塔与质量比极限**：
   打开 `examples/part3_stacking.rs`，把 `for row in 0..10` 改成 `0..25`（相机 `scale` 调大到 `0.035`），测试稳住 25 层木箱最少需要多少个子步；再试着给最顶层第 24 号木箱加上 `.mass(30.0)`（顶层重锤压轻木箱），观察“上重下轻”的高质量比为什么对高斯-赛德尔传播最为苛刻，以及调高 `SubstepCount` 到 `24` 后的改善幅度。
3. **复现宽相漏检穿模 Bug**：
   在 `src/collision.rs` 中临时把 `AABB_VEL_MARGIN_FACTOR` 从 `2.0` 改成 `0.0`，并在场景上方 $y = 8.0\,\text{m}$ 处以初速度 `Vec2::new(0.0, -25.0)` 向下发射一颗重球砸向高塔。观察紧致包围盒在子步中途漏检所引发的瞬间穿模与爆裂弹飞现象，体会那一行 `2.0 * dt * speed` 安全边距的价值（实验完毕别忘了改回 `2.0`！）。

高塔已经稳稳立住了，但你也许注意到了一个限制：到目前为止，我们真正推导过碰撞几何的只有“球对球”和“球对静态矩形”，那两个动态木箱撞在一起时的法线、穿透深度与接触点究竟是怎么算出来的？下一章，我们正式推开多边形刚体几何的大门——实现**动态矩形与分离轴定理（SAT）**。
