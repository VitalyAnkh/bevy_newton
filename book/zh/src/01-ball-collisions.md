# 小球碰撞与 XPBD 核心循环

<!-- toc -->

![弹性小球碰撞频闪动量传递示意](images/ch01-elastic-balls.png)

想象光滑的台球桌上有两颗球迎面滚来：左边是一颗 $2\,\text{kg}$ 的重球，右边是一颗 $1\,\text{kg}$ 的轻球。没有墙壁，没有旋转，甚至连桌面的摩擦力都先撤掉。想在 60 帧的离散循环里把这两颗球的对撞算准，我们必须接连回答三个问题：

1. 如果位置才是第一公民，怎么在没有传统“力 $\to$ 加速度”积分器的前提下赋予小球初速度并施加重力？
2. 某一帧预测位置算出两颗球重叠了 $0.3\,\text{m}$，重球和轻球分别该往后退多少米？如果两颗球不巧生成在同一个坐标点上，距离为零怎么办？
3. 把重叠推开之后，两颗球只是“刚好贴在一起不穿模”，为什么不会自动按弹性恢复系数反弹？为什么还得专门引入一个 `PreSolveVel` 组件把碰撞前的速度存起来？

把这三个问题彻底解开，XPBD 求解器最核心的四步内循环——**预测积分（`integrate`）$\to$ 位置约束求解（`solve_positions`）$\to$ 隐式速度反推（`update_velocities`）$\to$ 速度约束求解（`solve_velocities`）**——也就完整成型了。

---

## 从质点自由度到固定时间步：所有物理引擎的第一课

在敲下第一行 Rust 组件之前，先把任何物理引擎都绕不开的两个基本概念——**自由度**与**固定时间步累加器**——彻底讲透。

### 1. 什么是“质点（Point Mass）”与“自由度（Degrees of Freedom, DoF）”？

物理书里常把最简单的运动物体称作**质点（Particle / Point Mass）**，把更复杂的箱子称作**刚体（Rigid Body）**。两者的本质区别只有一个词：**自由度（Degrees of Freedom，简称 DoF）**——也就是“**至少需要几个独立的数字，才能把这件物体在空间里的姿态彻底钉死？**”

- **2D 质点（2 DoF）**：只关心中心点在哪里，只需要水平坐标 $x$ 和竖直坐标 $y$ 两个数字。哪怕我们在屏幕上把它画成一颗半径 $r = 0.5\,\text{m}$ 的圆球，只要先不考虑摩擦力搓出的旋转（就像绝对光滑的台球），圆不管怎么转外形都一模一样，它的动力学状态依然只有 **2 个平动自由度** $(x, y)$。
- **2D 刚体（3 DoF）**：一旦物体有了棱角（第 04 章的木箱）或者表面有摩擦（第 07 章的滚球），光知道中心 $(x, y)$ 就不够了，还得加上第 3 个数字——朝向旋转角 $\theta$，合称 **3 自由度** $(x, y, \theta)$。
- **3D 刚体（6 DoF）**：到了三维空间（如 `Jolt`、`PhysX`、`Rapier3D`、`Avian3D`），平动变成 $(x, y, z)$ 三个轴，旋转也变成俯仰（Pitch）、偏航（Yaw）、翻滚（Roll）三个轴，合称 **6 自由度**。

任何成熟的物理引擎教材都会从 **2 自由度的圆形质点**起步：先把时间步、重叠推开和动量反弹的底子打牢，等到第 05 章再把第 3 个旋转自由度 $\theta$ 挂上去，整套方程就能自然长成完整的刚体动力学。

### 2. 为什么物理绝不能直接乘渲染帧间隔？（*Fix Your Timestep!*）

几乎所有第一次写游戏循环的程序员，都写出过这样的代码：在渲染帧函数里拿到上一帧耗时 `dt = time.delta_secs()`，直接算 `vel.y -= 9.81 * dt; pos += vel * dt;`。

这段代码看似考虑了帧率差异，实则藏着三个足以毁掉手感与稳定性的大雷——游戏网络物理先驱 Glenn Fiedler 在名篇 *Fix Your Timestep!* 中曾专门剖析过这一经典陷阱：

1. **不同显示器跳得不一样高**：离散的辛欧拉积分只是真实抛物线的阶梯近似。一台电竞显示器跑在 144 FPS（$\Delta t \approx 6.94\,\text{ms}$），一步迈得很细；一台老笔记本掉帧到 30 FPS（$\Delta t \approx 33.3\,\text{ms}$），一步迈得极粗。两边按下同一个跳跃键，角色跳出的最高点高度和落地落点竟然不一样！有的平台在 144 FPS 下刚好跳得上去，切到 30 FPS 就撞墙摔死了。
2. **拖动窗口瞬间的单帧爆炸**：当玩家在桌面上用鼠标按住游戏窗口标题栏拖动半秒钟，渲染循环恢复那一帧的 `delta_secs()` 会突然飙到 `0.5 秒`！一颗以 $10\,\text{m/s}$ 飞行的小球在这一帧一步迈出 $5$ 米，直接穿透所有墙壁；弹簧或关节约束也会在这一步巨型 $\Delta t$ 里当场炸飞。
3. **回放录像与联机同步彻底报废**：显卡渲染每帧的真实耗时永远在微秒级抖动（`16.41 ms`、`16.89 ms`、`15.97 ms`）。把忽长忽短的浮点数喂给物理求解器，哪怕输入一模一样，跑两遍算出的碰撞结果也对不上。

工业界的统一解法叫做**固定时间步累加器（Fixed-Timestep Accumulator）**：把显卡渲染当成“生产时间的人”，把物理引擎当成“只按固定小杯子喝水的人”。

- 渲染器每画完一帧，把真实流逝的时间 `frame_dt` 倒进一个蓄水桶：`accumulator += frame_dt`。
- 只要桶里的水够装满一只固定刻度的杯子 `FIXED_DT`（例如 $\frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$），就舀出一杯（`accumulator -= FIXED_DT`），驱动物理世界前进**严格固定**的一步！如果这一帧渲染卡了 $35\,\text{ms}$，物理就连跑 2 步追上来；如果在 144 Hz 屏幕上只过了 $6.9\,\text{ms}$ 还不够一杯，这帧就先不跑物理，直接拿现有状态渲染。
- 桶底最后剩下的那点不足一杯的零头（$\alpha = \text{accumulator} / \text{FIXED\_DT} \in [0, 1)$），渲染器可以用来在前一步物理位置与当前物理位置之间做线性混合 $\operatorname{lerp}(\mathbf{x}_{\text{prev}}, \mathbf{x}_{\text{curr}}, \alpha)$，消除高频屏幕上的视觉顿挫。为了防止机器严重卡顿时桶里积水太多导致物理越追越卡（俗称**死亡螺旋，Spiral of Death**），所有引擎都会给单帧灌入的 `frame_dt` 设一个封顶上限（例如最多追赶 $250\,\text{ms}$）。

翻开今天市面上任何主流游戏引擎，底层全都是这只一模一样的蓄水桶：

- **Unity**：渲染走 `Update()`（变步长），物理走 **`FixedUpdate()`**（`Time.fixedDeltaTime`，默认 `0.02 s` 即 50 Hz）；
- **Godot**：渲染走 `_process(delta)`，物理走 **`_physics_process(delta)`**（默认 60 Hz）；
- **Unreal Engine（Chaos）**：支持开启 **Physics Sub-stepping** 或独立的 **Async Physics Tick** 线程跑固定步长；
- **Bevy `0.20`**：渲染与输入走 `Update`，物理直接挂进内置的 **`FixedUpdate`** 调度器——`Time<Fixed>` 资源在内核里自动维护好了累加器、死亡螺旋保护以及残余比例 `overstep_fraction()`！在 `bevy_newton` 的 `NewtonPlugin` 中，一行 `.insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))` 就把这只 60 Hz 的精密时钟接管妥当了。

![可变帧率跳跃失真与全行业通用的固定时间步累加器时间线](images/svg/ch01-fixed-vs-variable-timestep.svg)

---

## 用扁平组件描述一颗物理质点

动手写算法前，先把单个圆形质点需要的数据组件定下来。

初学者在 Bevy 里写 2D 运动时，最容易顺手直接去改 Bevy 自带的 `Transform.translation`。但在 `bevy_newton` 里，我们专门定义了独立的二维位置组件 `Pos(pub Vec2)`，只在每帧物理步彻底跑完后才通过 `sync_transforms` 把结果拷给 `Transform`。这么做有两个实打实的工程理由：

- **内存紧凑与维度纯净**：Bevy 的 `Transform` 是完整的 3D 变换（`Vec3` 平移 + `Quat` 旋转 + `Vec3` 缩放，共 40 字节），而 2D 质点位置只需要 8 字节的 `Vec2`。在每帧要跑十几个子步的紧密循环里，不碰多余的 Z 轴与四元数既能减少缓存未命中，也能从类型上杜绝“不小心把球撞进 Z 轴深处”的隐患。
- **模拟频率与渲染频率解耦**：物理必须在固定的时间步（例如 60 Hz）下运行才能保持确定性；渲染帧率则可能是 144 Hz 甚至不锁帧。保留独立的 `Pos` 和 `PrevPos`，渲染层随时可以在两帧物理位置之间做平滑插值，绝不会篡改真实的物理状态。

打开 `src/components.rs`，支撑本章小球碰撞的核心组件与资源定义非常干净：

```rust
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

/// 世界坐标系下的 2D 质心位置（单位：米 m）
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Pos(pub Vec2);

/// 当前子步起点处的位置，用于反推隐式速度 Vel 以及后续计算切向位移
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PrevPos(pub Vec2);

/// 2D 线速度（单位：m/s）
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Vel(pub Vec2);

/// 进入 solve_positions 之前拍下的预测线速度快照，供弹性恢复计算使用
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct PreSolveVel(pub Vec2);

/// 刚体质量（单位：kg）。非正数或非有限值代表无限大质量（逆质量 w = 0）
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Mass(pub f32);

impl Mass {
    pub const STATIC: Self = Self(0.0);

    /// 计算逆质量 w = 1 / m；静态或无限质量物体直接返回 0.0
    #[inline]
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}

impl Default for Mass {
    fn default() -> Self {
        Self(1.0)
    }
}

/// 恢复系数 e ∈ [0, 1]（0.0 = 完全非弹性碰撞，1.0 = 完全弹性碰撞）
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Restitution(pub f32);

impl Restitution {
    pub const ZERO: Self = Self(0.0);
    pub const PERFECT: Self = Self(1.0);

    #[inline]
    pub fn combine(a: Self, b: Self) -> f32 {
        0.5 * (a.0 + b.0)
    }
}

impl Default for Restitution {
    fn default() -> Self {
        Self(0.3)
    }
}

/// 圆形碰撞体（半径单位：m）
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct CircleCollider {
    pub radius: f32,
}

impl CircleCollider {
    #[inline]
    pub const fn new(radius: f32) -> Self {
        Self { radius }
    }
}

impl Default for CircleCollider {
    fn default() -> Self {
        Self { radius: 0.5 }
    }
}

/// 全局重力加速度资源（默认地球表面重力 -9.81 m/s²；俯视角台球场景可设为 Vec2::ZERO）
#[derive(Resource, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Resource)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}
```

这里有两处细节值得留意：

第一，`Mass` 提供了一个 `inv(self) -> f32` 方法。在约束求解方程里，质量几乎从来不直接出现在分子上，永远以**逆质量（Inverse Mass）** $w = 1 / m$ 的形式参与加权。把 $w = 0$ 约定为“推不动”（无限质量），不仅省掉了到处写的除法，下一章引入静态墙壁时还能彻底避开 `f32::INFINITY` 相除产生 `NaN` 的陷阱。

第二，不同材质相撞时的综合恢复系数 $e$ 并没有严格的微观第一性原理公式，主流开源引擎通常在“取均值”、“取最小值”和“取最大值”之间选择。`Restitution::combine` 采用最直观的算术平均值 $e = \frac{1}{2}(e_a + e_b)$。

为了不在每次生成小球时手写十来个组件，`bevy_newton` 同时利用了 Bevy `0.20` 的 **Required Components**（在标记组件 `DynamicBody` 上声明 `#[require(Transform, Visibility, Pos, PrevPos, Vel, PreSolveVel, Mass, Restitution, ...)]`）以及构造辅助类型 `DynamicCircleBuilder` 和 `ParticleBundle::new_with_pos_and_vel(pos, vel)`。

---

## 位置预测与隐式速度反推

有了数据组件，接下来让小球动起来。设单个模拟步的时间步长为 $h$（在 `bevy_newton` 中存为资源 `SubstepDt(pub f32)`；若每帧只跑 1 步则 $h = \Delta t = \frac{1}{60}\,\text{s}$，默认开启 12 子步时 $h = \frac{1}{720}\,\text{s}$，公式对任意 $h > 0$ 完全通用）。

![Verlet 位置预测与隐式速度反推几何](images/svg/verlet-position-update.svg)

在无碰撞的自由空间中，半隐式欧拉法（Semi-Implicit Euler）先用外力加速度（重力 $\mathbf{g}$）更新速度，再用新速度推进位置：

$$
\begin{aligned}
\mathbf{x}_{\text{prev}} &\leftarrow \mathbf{x} \\
\mathbf{v}_{\text{pred}} &\leftarrow \mathbf{v} + \mathbf{g} h \\
\tilde{\mathbf{x}} &\leftarrow \mathbf{x}_{\text{prev}} + \mathbf{v}_{\text{pred}} h
\end{aligned}
$$

为什么要在这一步先把起点存进 `PrevPos`（$\mathbf{x}_{\text{prev}}$）？

因为 $\tilde{\mathbf{x}}$ 只是一个**无视所有障碍物的盲目预测位置**。紧随其后的 `solve_positions` 会检查所有几何约束：如果 $\tilde{\mathbf{x}}$ 撞进了别的球或者陷进了地板，求解器会强行施加一个位置修正量 $\Delta \mathbf{x}$，把球挪到合法位置 $\mathbf{x}_{\text{solved}} = \tilde{\mathbf{x}} + \Delta \mathbf{x}$。

一旦位置被强行改动了，原先预测的速度 $\mathbf{v}_{\text{pred}}$ 就已经跟真实的运动轨迹对不上了！XPBD 的做法干脆利落：在所有位置约束都修完之后，用真实走过的位移 $\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}$ 除以步长 $h$，直接反推出新的有效速度：

$$
\mathbf{v} = \frac{\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}}{h} = \frac{(\mathbf{x}_{\text{prev}} + \mathbf{v}_{\text{pred}} h + \Delta \mathbf{x}) - \mathbf{x}_{\text{prev}}}{h} = \mathbf{v}_{\text{pred}} + \frac{\Delta \mathbf{x}}{h}
$$

仔细端详等号最右边这一项 $\mathbf{v}_{\text{pred}} + \frac{\Delta \mathbf{x}}{h}$：

- 如果这一步风平浪静、没有发生任何碰撞（$\Delta \mathbf{x} = \mathbf{0}$），反推出来的 $\mathbf{v}$ 分毫不差地等于 $\mathbf{v}_{\text{pred}}$，自由落体轨迹与标准半隐式欧拉法完全一致。
- 如果小球向下落入地板 $0.01\,\text{m}$，位置求解器把它往上顶回 $\Delta y = +0.01\,\text{m}$，那么 $\frac{\Delta y}{h}$ 就会自动给速度加上一个向上的冲量，恰好抵消掉穿透那一段对应的下落速度！

对应到 `src/integrator.rs`，这两个阶段加上帧末的 `sync_transforms` 写出来非常精炼（这里展示线运动主干，旋转分量将在第 05 章展开）：

```rust
/// 子步阶段 1 (SubstepSet::Integrate)：保存起点位置，积分重力预测新位置，并拍下 PreSolveVel 快照
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    mut bodies: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, Option<&mut PreSolveVel>, &Mass),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for (mut pos, mut prev_pos, mut vel, pre_solve_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;

        if let Some(mut pre_vel) = pre_solve_vel {
            pre_vel.0 = vel.0;
        }
    }
}

/// 子步阶段 3 (SubstepSet::UpdateVelocities)：由约束修正后的位置反推隐式速度
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<(&Pos, &PrevPos, &mut Vel, &Mass), Without<StaticBody>>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h = 1.0 / h;

    for (pos, prev_pos, mut vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) * inv_h;
    }
}

/// 固定帧末尾 (PhysicsSet::SyncTransforms)：把 2D 物理坐标同步到 Bevy 渲染 Transform
pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
    for (mut transform, pos, rot) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
        if let Some(r) = rot {
            transform.rotation = Quat::from(*r);
        }
    }
}
```

### 显式速度（`Box2D` / `Rapier`）与隐式差分速度（`Verlet` / `XPBD`）的工程权衡

看到 `vel.0 = (pos.0 - prev_pos.0) * inv_h;` 这一行，不妨停下来跟传统冲量引擎做个对照——这也是区分“速度派”与“位置派”最直观的分水岭：

- **在 `Box2D`、`Rapier` 或 `Jolt`（显式速度主导）里**：`Vel` 是绝对权威。每一步先算外力改 `Vel`，再跑十轮冲量求解器改 `Vel`，**直到整帧最后一行才执行 `pos += vel * dt`**。好处是游戏玩法代码想给角色加个二段跳冲刺，直接改 `body.vel.y = 8.0` 就行；代价是只要速度没修干净，位置就会一点点陷进墙里。
- **在纯韦尔莱（Verlet）或 XPBD（位置主导）里**：先挪位置 `Pos`，再拿 `(Pos - PrevPos) / h` **覆盖**掉 `Vel`。它的红利是墙壁和关节永远严丝合缝不漂移；但作为交换，引擎作者必须处理好两件事：
  1. **碰撞前速度会被冲掉**：位置推开动作会直接覆盖 `Vel`，因此为了算准弹性反弹，必须在推开位置之前把入射速度单独备份一份到 `PreSolveVel`（见下文第四步）。
  2. **游戏逻辑如何直接改速度？** 在最早期的纯 Verlet 教学代码里甚至没有 `Vel` 组件，想给小球设初速度得手动倒推 `prev_pos = pos - vel * h`，在游戏运行中途改速度很不顺手。而 `bevy_newton` 采用了兼顾两头的混合设计：每个子步开头的 `integrate` 都是**从 `Vel` 出发**重置 `prev_pos = pos` 并向前推进，同时 `DynamicCircleBuilder` 与 `ParticleBundle::new_with_pos_and_vel` 在生成实体时把 `Vel`、`PreSolveVel` 和 `PrevPos` 一并对齐。因此在两帧之间的任何 Bevy 游戏系统里，你都可以像在 `Rapier` 或 `Box2D` 里一样直接读写 `Vel` 组件！

---

## 双圆不穿透约束推导：法线、重合奇点与逆质量加权

现在进入重头戏：`solve_positions`。当两颗圆形质点 $A$（圆心 $\mathbf{p}_a$，半径 $r_a$，质量 $m_a$）与 $B$（圆心 $\mathbf{p}_b$，半径 $r_b$，质量 $m_b$）靠近时，怎样判定它们撞上了，又该怎么把它们推开？

![双圆重叠深度、单位法线与逆质量加权修正](images/svg/circle-circle-penetration.svg)

### 1. 穿透深度与法线方向约定

连接两圆圆心的向量记为：

$$
\mathbf{ab} = \mathbf{p}_b - \mathbf{p}_a
$$

两圆相切时的临界中心距是半径之和 $R = r_a + r_b$。只要实际中心距 $\|\mathbf{ab}\| < R$，两圆就发生了重叠，正的**穿透深度（Penetration Depth）**为：

$$
d = (r_a + r_b) - \|\mathbf{ab}\| > 0
$$

在写代码判断重叠时，千万不要上来就调 `ab.length() < combined_radius`。绝大多数候选刚体对其实并没有撞上，开平方根 `sqrt()` 是有代价的；先比较平方距离 `ab.length_squared() >= combined_radius * combined_radius`，一旦未重叠立刻跳过，只有真撞上了才做一次 `sqrt()`，既能算出 $\|\mathbf{ab}\|$，又能顺手归一化算出**单位接触法线 $\mathbf{n}$**：

$$
\mathbf{n} = \frac{\mathbf{ab}}{\|\mathbf{ab}\|} = \frac{\mathbf{p}_b - \mathbf{p}_a}{\|\mathbf{p}_b - \mathbf{p}_a\|}
$$

在整本书与 `bevy_newton` 代码库中，我们严格遵守一条铁律：**接触法线 $\mathbf{n}$ 永远从刚体 $A$ 指向刚体 $B$**。有了这条统一约定，消除重叠的方向就再也不会搞混——永远把 $A$ 沿着 $-\mathbf{n}$ 往回推，把 $B$ 沿着 $+\mathbf{n}$ 往前推。

```admonish warning title="致命边界情况：圆心完全重合（dist_sq == 0）"
如果新手代码直接写 `let n = ab.normalize();` 或 `ab / dist`，只要游戏逻辑不小心在同一个出生点 `(0.0, 0.0)` 同时刷出两颗小球，`ab` 就是零向量 `(0.0, 0.0)`，`0.0 / 0.0` 会立刻算出 `(NaN, NaN)`！更阴险的是，`NaN` 不会触发 Rust panic，它会悄无声息地写进 `Pos`、`Vel` 和 `Transform`，下一帧这颗球就从屏幕上彻底人间蒸发了。

在 `src/collision.rs` 的 `collide_circle_circle` 中，我们显式拦截了 `dist_sq <= 1e-12` 的退化情形，回退到一个确定性的分离轴 `Vec2::Y`（穿透深度为 `r_a + r_b`），保证任何极端生成输入都不会产出 `NaN`。
```

![双圆常规重叠法线与圆心完全重合奇点（dist_sq == 0）保护对比](images/svg/ch01-coincident-center-guard.svg)

下面是 `src/collision.rs` 中 `collide_circle_circle` 的真实实现：

```rust
/// 圆 A 与圆 B 的窄相碰撞检测（法线始终从 A 指向 B）
pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<ContactManifold> {
    let ab = pos_b - pos_a;
    let combined_radius = radius_a + radius_b;
    let dist_sq = ab.length_squared();
    if dist_sq >= combined_radius * combined_radius {
        return None;
    }

    let (normal, penetration, point) = if dist_sq > 1e-12 {
        let dist = dist_sq.sqrt();
        let n = ab / dist;
        let depth = combined_radius - dist;
        let pt = pos_a + n * (radius_a - 0.5 * depth);
        (n, depth, pt)
    } else {
        // 圆心重合退化保护：选确定性的 +Y 轴将两球平稳推开
        (Vec2::Y, combined_radius, pos_a)
    };

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - pos_a,
            r_b: point - pos_b,
            penetration,
        }],
    })
}
```

### 2. 按逆质量分配位移修正量

拿到法线 $\mathbf{n}$ 和穿透深度 $d$ 后，最偷懒的推法是各退一半：$\Delta \mathbf{p}_a = -0.5 d \mathbf{n}$，$\Delta \mathbf{p}_b = +0.5 d \mathbf{n}$。两颗球质量相等时这没毛病，可如果一颗 $100\,\text{kg}$ 的铁球撞上一颗 $0.1\,\text{kg}$ 的乒乓球，铁球也跟着倒退一半距离，画面一眼看上去就违背物理常识。

按照牛顿第三定律与动量守恒，碰撞内力对两球施加的冲量大小相等、方向相反，因此两球在同一个时间步内产生的位移修正量 $\Delta \mathbf{p}_i$ 应当与各自的质量成**反比**（即与**逆质量** $w_i = 1 / m_i$ 成正比）：

$$
m_a \Delta \mathbf{p}_a + m_b \Delta \mathbf{p}_b = \mathbf{0} \implies \Delta \mathbf{p}_a = -w_a \Delta \lambda_n \mathbf{n}, \quad \Delta \mathbf{p}_b = +w_b \Delta \lambda_n \mathbf{n}
$$

与此同时，两球推开的距离之和必须恰好等于总穿透深度 $d$：

$$
(\Delta \mathbf{p}_b - \Delta \mathbf{p}_a) \cdot \mathbf{n} = (w_a + w_b) \Delta \lambda_n = d \implies \Delta \lambda_n = \frac{d}{w_a + w_b}
$$

代回位移式，就得到了 XPBD 最基础的双体硬约束位置投影公式：

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

验算两个极端：若 $m_a = m_b$，权重各为 $\frac{1}{2}$；若 $B$ 是下一章要讲的静态墙壁（$w_b = 0$），则 $\frac{w_a}{w_a + 0} = 1$，$\frac{0}{w_a + 0} = 0$，球 $A$ 独自承担 $100\%$ 的退让位移，墙壁纹丝不动！

在 Bevy `0.20` 中，要同时拿到两个不同实体的可变引用 `&mut Pos`，不需要任何 `unsafe` 代码，直接调用 `bodies.get_many_mut([entity_a, entity_b])` 即可：

```rust
let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
    continue;
};
// 硬碰撞（柔度 α = 0，无旋转时 w_a = inv_mass_a, w_b = inv_mass_b）
let delta_lambda_n = depth / (inv_mass_a + inv_mass_b);
let impulse = delta_lambda_n * normal;

// 在 solver.rs 的查询元组中，a.0 与 b.0 即为各自的 &mut Pos 组件
a.0.0 -= inv_mass_a * impulse;
b.0.0 += inv_mass_b * impulse;
```

---

## 为什么必须把 `solve_positions` 与 `solve_velocities` 拆开？

如果代码只写到这里就运行双球对撞，你会看到一个有趣的现象：两颗球迎面撞上后，并没有穿模，但也没有像台球那样清脆地弹开——它们像两团湿泥巴一样闷声贴在了一起（或者带着残余速度黏着走）。

原因很简单：`solve_positions` 的唯一职责是把重叠清零（把两球推到刚好相切的位置），它根本不知道这两个球是橡胶球（$e = 0.9$）还是橡皮泥（$e = 0.0$）。要做出可控的弹性反弹，必须在 `update_velocities` 之后专门跑一趟**速度约束求解（`solve_velocities`）**。

但动手写 `solve_velocities` 时，马上会撞上两个设计陷阱：

1. **陷阱一：不能在 `solve_velocities` 里重新做碰撞检测！**
   别忘了，`solve_positions` 刚刚才把重叠的两颗球推到 $\|\mathbf{p}_b - \mathbf{p}_a\| = r_a + r_b$ 的相切位置上。如果你在 `solve_velocities` 里再调一次 `collide_circle_circle`，`dist_sq >= combined_radius * combined_radius` 会直接返回 `None`，漏掉刚刚发生的所有碰撞！所以必须在 `solve_positions` 推开它们的同时，把真实发生过碰撞的接触对（含实体 ID 与法线 $\mathbf{n}$）记录到 `Contacts` 资源里。
2. **陷阱二：`update_velocities` 已经把碰撞前的真实入射速度覆盖掉了！**
   物理上的恢复系数定律规定：碰撞后的法向分离速度大小，等于恢复系数 $e$ 乘以**碰撞发生前**的法向接近速度大小。可是经过 `solve_positions` 推开和 `update_velocities` 反推之后，当前的 `Vel` 已经被位置推开动作改得面目全非了。这就是为什么我们在 `integrate` 末尾特意拍下了一份 `PreSolveVel` 快照！

![为什么弹性反弹必须在位置投影前保存 PreSolveVel 快照](images/svg/restitution-presolve-vel.svg)

```mermaid
flowchart LR
    Int["① integrate<br/>预测 Pos<br/>存 PreSolveVel"] --> SPos["② solve_positions<br/>推开重叠 Pos<br/>写入 Contacts"]
    SPos --> UVel["③ update_velocities<br/>(Pos - PrevPos) / h"]
    Int -. "碰撞前速度" .-> SVel
    SPos -. "接触对与法线 n" .-> SVel
    UVel --> SVel["④ solve_velocities<br/>对照 PreSolveVel<br/>施加弹性冲量"]
```

### 速度层弹性冲量推导

下面把 `src/solver.rs` 中 `solve_velocities` 的弹性反射公式一步步推出来。

因为法线 $\mathbf{n}$ 从 $A$ 指向 $B$，定义 $A$ 相对于 $B$ 的相对速度为 $\mathbf{v}_{\text{rel}} = \mathbf{v}_a - \mathbf{v}_b$，将其投影到法线 $\mathbf{n}$ 上：

- **碰撞前法向相对速度**：$v_{n,\text{pre}} = (\mathbf{v}_{a,\text{pre}} - \mathbf{v}_{b,\text{pre}}) \cdot \mathbf{n}$。注意符号：$v_{n,\text{pre}} > 0$ 表示 $A$ 正沿着 $+\mathbf{n}$ 朝 $B$ 逼近；$v_{n,\text{pre}} \le 0$ 表示两者本来就在远离。
- **当前（位置修正后）法向相对速度**：$v_n = (\mathbf{v}_a - \mathbf{v}_b) \cdot \mathbf{n}$。

根据牛顿碰撞恢复定律，若碰撞前两球确实在相互接近（$v_{n,\text{pre}} > 0$），碰撞结束后的目标法向相对速度应当反向分离（沿 $-\mathbf{n}$，即数值小于等于零）：

$$
v_{n,\text{target}} = \begin{cases}
-e \, v_{n,\text{pre}}, & \text{若 } v_{n,\text{pre}} > 0 \\
0, & \text{其他情况}
\end{cases}
$$

为了把当前的法向相对速度 $v_n$ 修正到 $v_{n,\text{target}}$，需要的法向相对速度改变量为：

$$
\Delta v_n = \min\big(v_{n,\text{target}} - v_n,\; 0\big)
$$

为什么要套一层 $\min(\dots, 0)$ 钳制？因为刚体接触只能**向外推开**（令相对法向速度变得更负），绝不能变成胶水把已经以更快速度弹开的两个球“吸回来”！

最后，按照与位置修正完全一致的逆质量权重分配速度冲量 $\mathbf{J}_v = \frac{\Delta v_n}{w_a + w_b}\mathbf{n}$：

$$
\mathbf{v}_a' = \mathbf{v}_a + w_a \mathbf{J}_v = \mathbf{v}_a + \frac{w_a}{w_a + w_b} \Delta v_n \mathbf{n}
$$

$$
\mathbf{v}_b' = \mathbf{v}_b - w_b \mathbf{J}_v = \mathbf{v}_b - \frac{w_b}{w_a + w_b} \Delta v_n \mathbf{n}
$$

顺手验算一下总动量变化：

$$
m_a (\mathbf{v}_a' - \mathbf{v}_a) + m_b (\mathbf{v}_b' - \mathbf{v}_b) = m_a w_a \mathbf{J}_v - m_b w_b \mathbf{J}_v = \mathbf{J}_v - \mathbf{J}_v = \mathbf{0}
$$

不论质量比是多少、恢复系数 $e$ 取何值，这套更新严格保持系统总动量守恒！

### 跨引擎横向对比：静止微弹跳阈值（Resting Bounce Threshold）

如果你把一颗弹性橡胶球（$e = 0.8$）扔到地板上，按理说它弹跳十几次、高度越来越低之后，最终应该彻底安静地停在地面上。可在没有特殊处理的物理引擎里，**这颗球永远停不下来，会在地板表面像通了电一样没完没了地高频哆嗦！**

为什么？想想重力积分器干了什么：哪怕球已经贴在地板上静止了，下一个时间步开头的 `integrate` 还是会尽职尽责地给它加上一段向下的重力速度 $\Delta v = |\mathbf{g}| h$（在 60 Hz 单步下约为 $9.81 / 60 \approx 0.1635\,\text{m/s}$）。如果 `solve_velocities` 不分青红皂白地把这 $0.1635\,\text{m/s}$ 当成一次正经撞击，乘上恢复系数 $e = 0.8$ 往上弹回 $+0.13\,\text{m/s}$，小球就永远无法进入静止状态，后续的休眠优化（Island Sleeping）也永远没法触发。

所有工业级物理引擎都设有一道**微弹跳抑制阈值（Bounce Velocity Threshold）**：只要撞击前的法向接近速度低于这个门槛，就强制按完全非弹性碰撞（$e = 0$）把球贴在表面上。各家引擎的门槛定法很有讲究：

- **固定世界速度门槛（`Box2D` / `Rapier` / `PhysX`）**：**`Box2D`** 默认设 `b2_velocityThreshold = 1.0 m/s`（**`Rapier`** 的默认 `restitution_velocity_threshold` 也是 `1.0 m/s`，**NVIDIA `PhysX`** 的 `bounceThresholdVelocity` 默认甚至高达 `2.0 m/s`）。为什么要设到 $1 \sim 2\,\text{m/s}$ 这么高？因为它们大多在 $60\,\text{Hz}$ 大步长下工作，一步重力就能攒出 $0.16\,\text{m/s}$，留足安全余量才能压住堆叠抖动；副作用是当一颗台球以 $0.5\,\text{m/s}$ 慢悠悠擦碰库边时，也会被一刀切当成烂泥吸住不弹（做台球游戏时必须手动调小这个参数！）。
- **随重力与子步自适应缩放的门槛（`Müller et al. 2020` / `bevy_newton`）**：因为 `bevy_newton` 默认跑 12 个子步（$h = \frac{1}{720}\,\text{s}$），单个子步里重力攒出的虚假下落速度只有 $9.81 / 720 \approx 0.0136\,\text{m/s}$！我们在 `src/solver.rs` 中直接采用 XPBD 刚体论文公式（Eq. 30），将门槛设为两倍单子步重力速度：

```admonish tip title="重力自适应微弹跳阈值：bounce_threshold = 2.0 * |g| * h"
在 `src/solver.rs` 中，每步开头计算 `let bounce_threshold = 2.0 * gravity.0.length() * h;`，当 `|pre_normal_vel| <= bounce_threshold` 时将当次反弹的 $e$ 置零。这个设计一举两得：
1. 在地球重力 12 子步下，门槛仅为 $\approx 0.027\,\text{m/s}$，比传统引擎 `1.0 m/s` 的固定死线精细了近 40 倍，哪怕只有 $0.15\,\text{m/s}$ 的轻柔落地也能呈现细腻的收尾小弹跳，最后稳稳停死；
2. 在无重力太空或俯视角台球场景（`Gravity(Vec2::ZERO)`）下，`bounce_threshold` 自动归零（`0.0`），再慢的碰撞也能 100% 保持精确弹性反射，无需玩家手动改配置！
```

---

## 完整数值算例：手算两颗不同质量小球的对撞全过程

光看符号公式容易眼花，我们直接拿纸笔跟踪一帧完整的数字。

设无重力桌面（$\mathbf{g} = \mathbf{0}$）上有两颗半径均为 $r_1 = r_2 = 0.5\,\text{m}$ 的小球沿 $x$ 轴迎面对撞（$y = 0$，只看 $x$ 分量）：

- **左球 1（重球）**：质量 $m_1 = 2.0\,\text{kg}$，半径 $r_1 = 0.5\,\text{m}$；本步开始前位于 $x_{1,\text{prev}} = -0.4\,\text{m}$，以初速度 $u_1 = +4.0\,\text{m/s}$ 向右运动。
- **右球 2（轻球）**：质量 $m_2 = 1.0\,\text{kg}$，半径 $r_2 = 0.5\,\text{m}$；本步开始前位于 $x_{2,\text{prev}} = +0.9\,\text{m}$，以初速度 $u_2 = -2.0\,\text{m/s}$ 向左运动。

注意本步开始前两球圆心相距 $0.9 - (-0.4) = 1.3\,\text{m} > r_1 + r_2 = 1.0\,\text{m}$，表面之间还有 $0.3\,\text{m}$ 的空隙，尚未接触。为了便于口算，取单步时长 $h = 0.1\,\text{s}$。碰撞前系统的总动量与总动能分别为：

$$
p_{\text{before}} = m_1 u_1 + m_2 u_2 = 2.0 \times 4.0 + 1.0 \times (-2.0) = +6.0\,\text{kg}\cdot\text{m/s}
$$

$$
E_{k,\text{before}} = \frac{1}{2}(2.0)(4.0)^2 + \frac{1}{2}(1.0)(-2.0)^2 = 16.0 + 2.0 = 18.0\,\text{J}
$$

现在一步步跟踪求解器内部四个阶段算出的精确数值：

### 第一步：`integrate`（位置预测与速度快照）

保存 `PrevPos` 为 $(-0.4, +0.9)$，无重力下速度不变，`PreSolveVel` 记下 $u_1 = +4.0\,\text{m/s}, u_2 = -2.0\,\text{m/s}$，向前推进 $h = 0.1\,\text{s}$ 得到预测位置：

$$
x_1 = -0.4 + 4.0 \times 0.1 = 0.0\,\text{m}
$$

$$
x_2 = +0.9 + (-2.0) \times 0.1 = +0.7\,\text{m}
$$

此时重球到了 $x_1 = 0\,\text{m}$，轻球到了 $x_2 = 0.7\,\text{m}$。

### 第二步：`solve_positions`（消除重叠）

1. **重叠检测**：中心向量 $ab = x_2 - x_1 = 0.7\,\text{m}$，小于半径和 $r_1 + r_2 = 1.0\,\text{m}$。穿透深度与法线为：

$$
d = 1.0 - 0.7 = 0.3\,\text{m}, \qquad n = +1.0 \quad (\text{由球 1 指向球 2})
$$

2. **逆质量权重**：

$$
w_1 = \frac{1}{m_1} = 0.5\,\text{kg}^{-1}, \qquad w_2 = \frac{1}{m_2} = 1.0\,\text{kg}^{-1}, \qquad w_1 + w_2 = 1.5\,\text{kg}^{-1}
$$

   重球分担 $\frac{w_1}{w_1 + w_2} = \frac{0.5}{1.5} = \frac{1}{3}$，轻球分担 $\frac{w_2}{w_1 + w_2} = \frac{1.0}{1.5} = \frac{2}{3}$（轻球退让的距离正好是重球的两倍！）。

3. **修正后的新坐标**：

$$
\Delta x_1 = -\frac{1}{3} \times 0.3 = -0.1\,\text{m} \implies x_{1,\text{solved}} = 0.0 - 0.1 = -0.1\,\text{m}
$$

$$
\Delta x_2 = +\frac{2}{3} \times 0.3 = +0.2\,\text{m} \implies x_{2,\text{solved}} = 0.7 + 0.2 = +0.9\,\text{m}
$$

   核对间距：$0.9 - (-0.1) = 1.0\,\text{m} = r_1 + r_2$，重叠彻底消除！同时向 `Contacts` 写入 `(球 1, 球 2, n = +1)`。

### 第三步：`update_velocities`（隐式速度反推）

由本步实际位移 $(x_{\text{solved}} - x_{\text{prev}}) / h$ 反推速度：

$$
v_1 = \frac{-0.1 - (-0.4)}{0.1} = \frac{+0.3}{0.1} = +3.0\,\text{m/s}
$$

$$
v_2 = \frac{+0.9 - (+0.9)}{0.1} = \frac{0.0}{0.1} = 0.0\,\text{m/s}
$$

看！这一步算出的中间速度非常有启发性：为什么两球明明已经被推到相切位置了，重球却还带着 $+3.0\,\text{m/s}$ 向右冲、轻球速度却是 $0.0\,\text{m/s}$（相对速度 $v_n = 3.0 - 0.0 = +3.0\,\text{m/s} > 0$，仍在继续往一块儿挤）？因为两球是在 $h = 0.1\,\text{s}$ 的**半途**（$t = 0.05\,\text{s}$ 空隙闭合时）才撞上的，位置投影只撤回了后半段步长产生的 $0.3\,\text{m}$ 穿透。如果不跑第四步，下一帧它们还会继续黏在一起死磕！

### 第四步：`solve_velocities`（弹性与非弹性速度反射）

读取 `PreSolveVel` 算出碰撞前法向接近速度：

$$
v_{n,\text{pre}} = u_1 - u_2 = 4.0 - (-2.0) = +6.0\,\text{m/s}
$$

当前法向相对速度为 $v_n = 3.0 - 0.0 = +3.0\,\text{m/s}$。我们对比三种恢复系数 $e$ 的最终结果：

- **情形 A：完全弹性碰撞（$e = 1.0$）**
  - 目标法向相对速度：$v_{n,\text{target}} = -1.0 \times 6.0 = -6.0\,\text{m/s}$
  - 速度跳变量：$\Delta v_n = \min(-6.0 - 3.0,\; 0) = -9.0\,\text{m/s}$
  - 冲量系数：$J_v = \frac{\Delta v_n}{w_1 + w_2} = \frac{-9.0}{1.5} = -6.0\,\text{kg}\cdot\text{m/s}$
  - 最终速度：
    $$v_{1,\text{final}} = 3.0 + 0.5 \times (-6.0) = 0.0\,\text{m/s}$$
    $$v_{2,\text{final}} = 0.0 - 1.0 \times (-6.0) = +6.0\,\text{m/s}$$
  - **守恒核验**：末动量 $p = 2.0(0.0) + 1.0(6.0) = +6.0\,\text{kg}\cdot\text{m/s}$（与初动量分毫不差！）；末动能 $E_k = \frac{1}{2}(2.0)(0)^2 + \frac{1}{2}(1.0)(6.0)^2 = 18.0\,\text{J}$（与初动能 $18.0\,\text{J}$ 100% 吻合！重球当场刹停，把全部动能干净利落地传给了轻球）。

- **情形 B：半弹性碰撞（$e = 0.5$）**
  - $v_{n,\text{target}} = -0.5 \times 6.0 = -3.0\,\text{m/s}$，$\Delta v_n = -6.0\,\text{m/s}$，$J_v = \frac{-6.0}{1.5} = -4.0\,\text{kg}\cdot\text{m/s}$
  - 最终速度：$v_{1,\text{final}} = 3.0 + 0.5(-4.0) = +1.0\,\text{m/s}$，$v_{2,\text{final}} = 0.0 - 1.0(-4.0) = +4.0\,\text{m/s}$（分离速度 $4.0 - 1.0 = 3.0\,\text{m/s}$，动量仍为 $2(1) + 1(4) = +6.0\,\text{kg}\cdot\text{m/s}$）。

- **情形 C：完全非弹性碰撞（$e = 0.0$）**
  - $v_{n,\text{target}} = 0.0\,\text{m/s}$，$\Delta v_n = -3.0\,\text{m/s}$，$J_v = \frac{-3.0}{1.5} = -2.0\,\text{kg}\cdot\text{m/s}$
  - 最终速度：$v_{1,\text{final}} = +2.0\,\text{m/s}$，$v_{2,\text{final}} = +2.0\,\text{m/s}$——两球不再分离，以共同的质心速度 $\frac{6.0}{2.0 + 1.0} = +2.0\,\text{m/s}$ 并肩向右滑行！

![2 kg 重球与 1 kg 轻球对撞三阶段速度演化对比（e = 1.0 与 e = 0.0）](images/svg/ch01-restitution-velocity-pass.svg)

---

## 运行示例与动手实验

现在用 `cargo` 跑起第一章配套的可视化示例，亲眼看看不同质量比和不同恢复系数下的双球对撞表现：

```bash
cargo run --example part1_ball_collisions
```

在 Bevy `0.20` 的原生 2D 渲染管线下，`examples/part1_ball_collisions.rs` 将重力设为 `Gravity(Vec2::ZERO)`，并在上、中、下三条平行轨道上同时对比了“等质量完全弹性交换速度”、“$3\,\text{kg}$ 对 $1\,\text{kg}$ 完全弹性动量传递”以及“$e = 0.0$ 完全非弹性黏合”三组对撞：

```rust
// 上轨道 (y = +3.0)：等质量 (1 kg vs 1 kg)，完全弹性 (e = 1.0) —— 速度干净互换
commands.spawn((
    Mesh2d(ball_small.clone()),
    MeshMaterial2d(cyan.clone()),
    ParticleBundle {
        restitution: Restitution::PERFECT,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 3.0), Vec2::new(2.5, 0.0))
    },
));
commands.spawn((
    Mesh2d(ball_small.clone()),
    MeshMaterial2d(amber.clone()),
    ParticleBundle {
        restitution: Restitution::PERFECT,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 3.0), Vec2::new(-2.5, 0.0))
    },
));

// 中轨道 (y = 0.0)：不等质量 (3 kg vs 1 kg)，完全弹性 (e = 1.0) —— 轻球高速弹飞
commands.spawn((
    Mesh2d(ball_heavy),
    MeshMaterial2d(coral),
    ParticleBundle {
        mass: Mass(3.0),
        collider: CircleCollider::new(0.75),
        restitution: Restitution::PERFECT,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 0.0), Vec2::new(2.2, 0.0))
    },
));

// 下轨道 (y = -3.0)：完全非弹性 (e = 0.0) —— 碰撞后贴合共速滑行，零反弹
commands.spawn((
    Mesh2d(ball_small.clone()),
    MeshMaterial2d(mint.clone()),
    ParticleBundle {
        restitution: Restitution::ZERO,
        friction: Friction::ZERO,
        ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, -3.0), Vec2::new(2.5, 0.0))
    },
));
```

### 动手实验

1. **复现台球“定杆（Stop Shot）”**：在 `examples/part1_ball_collisions.rs` 中将两球设为相同质量 $m_1 = m_2 = 1.0\,\text{kg}$、恢复系数 $e_1 = e_2 = 1.0$，让右球静止（$u_2 = 0$）、左球正中心水平撞击（$u_1 = +5.0\,\text{m/s}$）。验证碰撞后左球是否完全静止在原地，右球是否精确接过 $+5.0\,\text{m/s}$ 的速度。
2. **偏心斜撞与 $90^\circ$ 分离角**：保持等质量完全弹性（$m_1 = m_2 = 1.0, e = 1.0, \mu = 0$），把左球的初始 $y$ 坐标往上偏置半个半径（例如 `y = 0.4`）。观察两球撞开后的运动轨迹夹角——经典力学证明等质量光滑弹性球斜撞静止球后，两球飞出方向的夹角恒为 $90^\circ$，看看你的求解器算得准不准！
3. **测试圆心重合保护**：故意把两颗球都生成在 `Vec2::ZERO` 且初速度均为零。观察它们是否沿着 `+Y / -Y` 轴平稳推开而没有任何闪烁或消失；然后思考，如果我们把屏幕上生成的球增加到 50 颗并打开重力 `Gravity(Vec2::new(0.0, -9.81))`，没有地板和墙壁的它们瞬间就会掉出屏幕底边。

下一章，我们就用逆质量 $w = 0$ 的静态矩形给这个世界装上地板、围墙和倾斜挡板，倒下一整瀑布的弹珠。
