# 序章：为什么要从零手写物理引擎？

<!-- toc -->

![bevy_newton XPBD 物理引擎沙盒](images/hero-xpbd-engine.png)

往 2D 屏幕上扔二十个刚体小球，让它们按每秒 60 帧的节奏砸向地板、互相弹开、最后稳稳叠成一摞——单看中学物理课本，这件事似乎只靠牛顿第二定律 $\mathbf{F} = m\mathbf{a}$ 就能搞定。可一旦真正动手写代码，怪事往往在第三帧就冒出来了：小球要么直接穿进地板，要么像踩中地雷一样以十倍初速度炸飞到屏幕外；好不容易调稳了单个球，往上叠五个箱子，底下的箱子又开始疯狂抽搐、互相挤压，整座塔在几秒钟内轰然坍塌。

你可以直接引入 [`rapier2d`](https://rapier.rs/) 或 [`avian2d`](https://github.com/Jondolf/avian)，挂两个组件跑起场景；但只要把物理引擎当成黑盒，调大质量比为什么会拉裂关节、改小时间步为什么比加迭代次数管用得多，永远像在黑暗里拧没有刻度的旋钮。

本书只有一条主线：**打开编辑器，从 `cargo new` 的空白目录开始，基于 [Bevy](https://bevyengine.org/) `0.20` 一步步亲手敲出一个完整、零 `unsafe` 代码的 2D 扩展位置动力学（XPBD）刚体物理引擎；并在每敲通一个模块之后，拆开 [`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/)、[`Jolt Physics`](https://github.com/jrouwe/JoltPhysics)、[`PhysX 5`](https://github.com/NVIDIA-Omniverse/PhysX) 与 [`Avian`](https://github.com/Jondolf/avian) 的黑盒，看懂整个现代物理引擎工业界的底层门道。**

### 本章手敲路线图

1. **第 1 步（先让第一颗球飞起来）**：新建 `my_xpbd` 库项目，手敲 45 行最简核心代码（`Pos`、`PrevPos`、`Mass`、`Gravity` 与 `FixedUpdate` 插件）和 `examples/ball.rs`，跑通第一颗受重力抛物线运动的小球，并逐行拆解 Bevy `0.20` 与位置差分积分的每一个细节。
2. **第 2 步（拆解通用引擎流水线与数值积分）**：看清所有物理引擎在 $16.67\,\text{ms}$ 里共用的四步流水线，搞懂显式欧拉、隐式欧拉、辛欧拉、韦尔莱/XPBD 以及为什么刚体碰撞不用高阶 `RK4`。
3. **第 3 步（三代碰撞求解器大对决）**：亲手算一笔 60 Hz 硬弹簧 64 倍能量爆炸的真账，对比 `Box2D`/`Rapier` 的顺序冲量法与 XPBD / `TGS` 的位置投影路线。
4. **第 4 步（对齐 `bevy_newton` 架构与全书八章蓝图）**：看清最终的多子步 ECS 调度全貌、Bevy `0.6` 到 `0.20` 的现代化改造，以及配套仓库 `bevy_newton` 的对照运行方式。

完成本章第 1 步手敲后，你的 `my_xpbd/` 工程目录结构如下：

```text
my_xpbd/
├── Cargo.toml        # <-- 新建：项目配置与 Bevy 0.20 依赖
├── src/
│   └── lib.rs        # <-- 新建：45 行最简物理内核（Pos、PrevPos、Mass、Gravity、NewtonPlugin）
└── examples/
    └── ball.rs       # <-- 新建：第一颗受重力抛物线运动的小球
```

---

## 第 1 步：从 `cargo new` 手敲第一颗抛物线小球

千言万语不如先在屏幕上跑出第一帧物理运动。打开终端，新建一个干净的 Rust 库工程 `my_xpbd`（如果你想直接运行本书写好的完整配套仓库 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)，文末也附有对照说明）：

```bash
cargo new --lib my_xpbd
cd my_xpbd
```

打开 `Cargo.toml`，把 Rust 版本设为 `2024`，引入最新的 [`bevy = "0.20"`](https://crates.io/crates/bevy)，顺手加上开发期依赖优化配置（让 Bevy 渲染器在 Debug 模式下也能满帧流畅运行，而你自己的代码依然保持秒级增量编译），并在末尾加上空的 `[workspace]` 表以便该目录在任何位置都能作为独立工程编译：

**📄 文件：`my_xpbd/Cargo.toml`（用以下内容完整替换默认生成的 `Cargo.toml`）**
<!-- @step file="Cargo.toml" action="write" -->
```toml
[package]
name = "my_xpbd"
version = "0.1.0"
edition = "2024"

[dependencies]
bevy = "0.20"

# 优化第三方依赖（如 Bevy），保持本地物理代码快速编译
[profile.dev.package."*"]
opt-level = 3

[workspace]
```

### 1. 编写 45 行最简物理内核（`src/lib.rs`）

删掉 `src/lib.rs` 里默认生成的测试模板，亲手敲入下面这 45 行代码：

**📄 文件：`my_xpbd/src/lib.rs`（删掉默认测试模板，完整写入最简物理内核）**
<!-- @step file="src/lib.rs" action="write" -->
```rust
use bevy::prelude::*;

/// 固定物理时间步长：每秒 60 步（约 16.67 毫秒）
pub const DELTA_TIME: f32 = 1.0 / 60.0;

/// 世界坐标系下的 2D 位置（单位：米）
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Pos(pub Vec2);

/// 上一个物理步的位置，用于由位置差反推速度
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PrevPos(pub Vec2);

/// 质量（单位：千克），默认 1.0 kg
#[derive(Component, Debug, Clone, Copy)]
pub struct Mass(pub f32);

impl Default for Mass {
    fn default() -> Self {
        Self(1.0)
    }
}

/// 全局重力加速度资源（默认地球重力 -9.81 m/s²）
#[derive(Resource, Debug, Clone, Copy)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

/// 物理步阶段 1：利用当前位置与上一步位置推算速度，叠加重力并推进位置
fn integrate(mut query: Query<(&mut Pos, &mut PrevPos, &Mass)>, gravity: Res<Gravity>) {
    for (mut pos, mut prev_pos, mass) in &mut query {
        let grav_force = mass.0 * gravity.0;
        let external_forces = grav_force;
        let velocity =
            (pos.0 - prev_pos.0) / DELTA_TIME + DELTA_TIME * (external_forces / mass.0);

        prev_pos.0 = pos.0;
        pos.0 += velocity * DELTA_TIME;
    }
}

/// 物理步阶段 2：把 2D 物理坐标拷贝给 Bevy 渲染层的 Transform
fn sync_transforms(mut query: Query<(&mut Transform, &Pos)>) {
    for (mut transform, pos) in &mut query {
        transform.translation = pos.0.extend(0.0);
    }
}

/// 封装好的物理插件
#[derive(Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(FixedUpdate, (integrate, sync_transforms).chain());
    }
}
```

这段代码虽然短，里面却藏着四处决定后续整座引擎走向的关键设计，我们逐行掰开看：

1. **为什么单独定义 `Pos(pub Vec2)`，而不直接改 Bevy 自带的 `Transform`？**
   Bevy 的 `Transform` 是一个 40 字节的 3D 结构体（`Vec3` 平移 + `Quat` 四元数旋转 + `Vec3` 缩放）。我们做的是纯粹的 2D 物理，质心只需要 8 字节的 `Vec2`。把物理计算隔离在紧凑的 `Pos` 上，一来省内存带宽、不会误改 Z 轴坐标；二来以后做高刷屏幕的渲染插值时，可以在不碰真实物理坐标的前提下平滑过渡显示位置。`sync_transforms` 里的 `pos.0.extend(0.0)` 就是把二维 `(x, y)` 补上 `z = 0.0` 转成 `Vec3` 交给渲染器。
2. **连 `Vel` 速度组件都没定义，`integrate` 是怎么知道小球速度的？**
   看第 39 行：`(pos.0 - prev_pos.0) / DELTA_TIME`。在基于位置的动力学（PBD / Verlet）里，**速度不是独立供奉的神明，而是“现在在哪儿”减去“上一步在哪儿”除以时间步长算出来的副产品**！拿到这股惯性速度后，再加上外力产生的本步速度增量 `DELTA_TIME * (external_forces / mass.0)`，就是新的速度。
   你肯定注意到了：`grav_force = mass.0 * gravity.0` 先乘质量、后面又除以 `mass.0`，一乘一除刚好抵消（这就是伽利略比萨斜塔实验——自由落体加速度与质量无关）。我们故意保留 `external_forces / mass.0` 这个写法，是为了让你看清将来接风力、推力或火箭喷射力时，所有外力都往 `external_forces` 里累加即可。
3. **`prev_pos.0 = pos.0;` 与 `pos.0 += ...` 的先后顺序绝不能写反！**
   必须先把**移动前**的当前位置存进 `prev_pos.0`，再把 `pos.0` 往前推。如果写反了，`prev_pos` 和 `pos` 变成同一个值，下一帧相减速度就瞬间清零，小球会直接冻死在半空中。
4. **`FixedUpdate` 与 `.chain()` 干了什么？**
   如果把 `integrate` 放进普通的 `Update` 调度，60 Hz 屏幕每秒跑 60 次，240 Hz 电竞屏每秒跑 240 次，小球在电竞屏上会变成四倍速快进！注册到 `FixedUpdate` 并设定 `Time::<Fixed>::from_seconds(DELTA_TIME as f64)` 后，无论显示器帧率多少，物理严格按每秒 60 步推进。末尾的 `.chain()` 则强制 Bevy **先跑完 `integrate`、再跑 `sync_transforms`**，避免渲染器读到还没更新的旧位置。

### 2. 编写第一个可视化窗口示例（`examples/ball.rs`）

新建 `examples` 文件夹并在里面创建 `examples/ball.rs`，在屏幕上架一台 2D 相机，向右上角斜抛出一颗青色小球：

**📄 文件：`my_xpbd/examples/ball.rs`（新建示例文件，生成正交相机与抛物线小球）**
<!-- @step file="examples/ball.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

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
    // 1. 架设正交 2D 相机：scale = 0.02 表示 1 像素 = 0.02 米（即 50 像素 = 1 米）
    commands.spawn((
        Camera2d,
        Projection::Orthographic(OrthographicProjection {
            scale: 0.02,
            ..OrthographicProjection::default_2d()
        }),
    ));

    // 2. 设定出生点 (-3m, 2m) 与初速度 (向右 3.5 m/s, 向上 4.0 m/s)
    let start_pos = Vec2::new(-3.0, 2.0);
    let initial_vel = Vec2::new(3.5, 4.0);

    // 3. 生成半径 0.5 米的圆形网格与物理组件
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.5))),
        MeshMaterial2d(materials.add(Color::srgb(0.22, 0.78, 0.96))),
        Transform::from_translation(start_pos.extend(0.0)),
        Pos(start_pos),
        PrevPos(start_pos - initial_vel * DELTA_TIME),
        Mass(1.0),
    ));
}
```

这里也有两行新手最容易犯迷糊的细节：

- **为什么要改相机的 `scale: 0.02`？** Bevy 的 `Camera2d` 默认是 `1 世界单位 = 1 屏幕像素`。在物理公式里我们习惯用国际单位制（半径 `0.5` 米，重力 `-9.81` 米/秒²）——如果不缩放相机，直径 `1.0` 米的球在屏幕上只有 `1` 个像素大小，肉眼根本看不见！把 `scale` 设为 `0.02`（每个像素代表 `0.02` 米，即 `1 米 = 50 像素`），一个 `1280 × 720` 的窗口刚好覆盖 `25.6 米 × 14.4 米` 的实验台，尺寸比例一目了然。
- **`PrevPos(start_pos - initial_vel * DELTA_TIME)` 是怎么塞进初速度的？** 既然速度是由 `(pos - prev_pos) / dt` 算出来的，想让小球出生时就带着初速度 $\mathbf{v}_0$，只需把方程移项倒推：假装它在出生前一步位于 $\mathbf{x}_{\text{prev}} = \mathbf{x}_0 - \mathbf{v}_0 \Delta t$！你可以自己代进 `integrate` 第一帧验算：$(\mathbf{x}_0 - (\mathbf{x}_0 - \mathbf{v}_0 \Delta t)) / \Delta t = \mathbf{v}_0$，分毫不差。

现在在终端敲下运行命令：

```bash
cargo run --example ball
```

窗口弹出的瞬间，你会看到一颗青色小球从左侧腾空跃起，划出一道平滑的抛物线弧顶，然后加速坠出屏幕底边！恭喜，你的物理引擎已经迈出了第一步。

在进入第 01 章给它加上碰撞同伴之前，我们先花十分钟把视野拉高：看看刚才这 45 行代码在整台现代物理引擎里坐在哪个位置，以及为什么我们接下来要选择 **XPBD** 这条求解路线。

---

## 第 2 步：拆开黑盒——所有物理引擎通用的四步流水线与数值积分

如果你以前只从外部调过 [Unity](https://unity.com/)、[Unreal Engine](https://www.unrealengine.com/) 或 [Godot](https://godotengine.org/) 的接口，物理引擎看上去神秘莫测。其实不管是撑起《愤怒的小鸟》和《空洞骑士》的 [**`Box2D`**](https://box2d.org/)、撑起《地平线：西之绝境》的 [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics)、打磨二十年的 [**NVIDIA `PhysX`**](https://github.com/NVIDIA-Omniverse/PhysX)，还是 [**`Bullet`**](https://github.com/bulletphysics/bullet3)、[**`Rapier`**](https://rapier.rs/)、[**`Avian`**](https://github.com/Jondolf/avian) 与我们正在手敲的引擎，拆开外壳看主循环，它们在每 $16.67\,\text{ms}$ 的一次心跳里跑的都是**同一条四步流水线**：

1. **世界状态与数值积分（World State & Numerical Integrator）**
   用朴素的数字记住每个物体的位置 $\mathbf{x}$、旋转角 $\theta$、速度 $\mathbf{v}$、角速度 $\omega$、质量 $m$ 与转动惯量 $I$。每步开头，积分器先叠加上重力、推力等外力，假定前方没有障碍物，往前迈出试探性的一步——**刚才我们手敲的 `integrate` 就是这一格！**
2. **碰撞检测：宽相粗筛 + 窄相精测（Broadphase & Narrowphase）**
   盲目迈步后，撞上的物体发生了几何重叠。假如有 $1{,}000$ 个物体，两两配对有 $\frac{1000 \times 999}{2} = 499{,}500$ 对，挨个做精细多边形求交会把 CPU 算趴下。因此所有引擎都分两级过滤：
   - **宽相（Broadphase）**：给每个物体套一个宽松的轴对齐外接矩形框（**AABB**, Axis-Aligned Bounding Box，边平行于 $X/Y$ 轴的包络盒），瞬间筛掉 $99\%$ 根本挨不着的远邻（我们将在第 03 章亲手实现）。
   - **窄相（Narrowphase）**：只对挨得近的候选对做精确几何求交，算出**接触点**、**推开方向**（接触法线 $\mathbf{n}$）和**嵌进去了多深**（穿透深度 $d$）（第 01、02、04 章的核心任务）。
3. **约束与接触求解器（Constraint & Contact Solver）**
   整台引擎的心脏。拿到所有重叠接触点和关节（铰链、绳索、弹簧）后，算出冲量或位置修正，让硬物不穿模、弹性球反弹、斜坡木箱受摩擦锁死、高塔稳立不倒。
4. **场景查询与渲染同步（Scene Queries & Render Sync）**
   物理引擎自己不画一个像素。算完定稿坐标后同步给渲染层的 `Transform`（**刚才我们敲的 `sync_transforms` 就是这一格！**），同时回答射线检测（Raycast）等游戏逻辑提问。

### 为什么电脑不能直接套中学物理公式？（五种数值积分器对比）

中学算抛物线有一条一步到位的解析公式 $y(t) = y_0 + v_0 t + \frac{1}{2} g t^2$。为什么刚才我们的 `integrate` 不直接把运行时间 $t$ 代进公式，非要一帧一帧累加？

因为解析公式只在**外力永远恒定、中途没有任何突发互动**时才成立。真实游戏里，玩家第 $1.02$ 秒按下喷气背包，第 $1.15$ 秒撞上弹簧垫，第 $1.18$ 秒擦碰墙角——加速度 $\mathbf{a}(t) = \mathbf{F}(t) / m$ 每毫秒都在变，根本不存在闭合公式。电脑只能把时间切成小步长 $\Delta t$，一步步往前推演 $\frac{d\mathbf{x}}{dt} = \mathbf{v}, \frac{d\mathbf{v}}{dt} = \mathbf{a}$。这套迈步配方就叫**数值积分器（Numerical Integrator）**。

拿一颗系在弹簧上绕圆周运动的小球做测试，物理文献里最常见的五种积分器脾气截然不同：

- **显式欧拉法（Explicit Euler）—— 越转越疯的“能量印钞机”**：用本步开头的**旧速度**推位置（$\mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_n \Delta t$），再用旧加速度推速度（$\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n)\Delta t$）。在圆轨道上沿着旧切线直走一步，落点必定偏到圆外侧一点！一步步往外螺旋发散，弹簧没人推自己越晃越猛直到炸出屏幕。**正经物理引擎绝不用显式欧拉。**
- **隐式欧拉法（Implicit Euler）—— 永不爆炸但昂贵发闷**：反过来用下一步终点的**未知未来加速度** $\mathbf{a}(\mathbf{x}_{n+1})$ 倒推。它无条件稳定、绝不爆炸，但每一步都往圆轨道内侧缩，人为抽干能量（数值阻尼），且每帧都要联立求解庞大的非线性方程组矩阵，多见于离线影视布料与有限元（FEM），60 帧刚体游戏背不动。
- **辛欧拉 / 半隐式欧拉法（Symplectic / Semi-Implicit Euler）—— 刚体引擎的黄金主力**：只把显式欧拉法的两行代码**调换先后顺序**——先算出**新速度** $\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n)\Delta t$，立刻拿新速度推位置 $\mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1}\Delta t$！就这一行调换，使它在几何力学上保证了相空间面积守恒（辛性质）：轨道既不向外发散也不向内坍缩，总能量长期锁在真实值附近微幅波动，计算代价却只有两次乘加。**`Box2D`、`Rapier`、`Bullet` 和 `Jolt Physics` 全都建立在辛欧拉法之上。**
- **韦尔莱与位置差分（Verlet & PBD / XPBD）**：正是我们刚才在 `integrate` 里敲的写法！记住 `Pos` 和 `PrevPos`，自由飞行时数学轨迹与辛欧拉法完全等价；一旦撞上硬约束，直接改位置反推速度又赋予了它媲美隐式欧拉的抗爆炸稳定性。
- **四阶龙格-库塔法（RK4）—— 为什么游戏物理几乎不用它？** 大学《数值分析》盛赞 RK4 拥有 $O(\Delta t^4)$ 高阶精度。但 RK4 靠在每步内部采样 **4 次**不同中点的力做加权平均，死前提是**力函数必须光滑连续、四阶可导**。而刚体撞墙是断崖式的突变（离墙 $0.1\,\text{mm}$ 力为零，碰墙瞬间排斥力无穷大）！跨过碰撞断崖做四点平均不仅精度直接退回一阶，还得白白付出 **4 倍碰撞检测**开销。把同样的算力拿去跑 **4 个辛欧拉或 XPBD 小子步**，在刚体游戏里完胜 1 步 RK4。

![显式欧拉、隐式欧拉与辛欧拉/XPBD 的相空间能量轨迹对比](images/svg/ch00-euler-energy-drift.svg)

---

## 第 3 步：三代接触求解流派——为什么我们选 XPBD？

刚才的小球掉出屏幕底边了。如果我们放一块地板接住它，当窄相报告“小球已经穿入地板 $2\,\text{cm}$”时，求解器该怎么处理？游戏物理三十年演化出了三代方案。

### 1. 基于力的罚函数弹簧法（Force-Based / Penalty Method）

最符合直觉的想法是：允许小球稍微陷进地板穿透深度 $d > 0$，按胡克定律给它一个向上的弹簧排斥力 $F = k \cdot d$（$k$ 为弹簧刚度，单位 $\text{N/m}$），再除以质量算加速度弹回来。我们来算一笔真账，看看它在 60 Hz 下死在哪里。

#### 数值算例：为什么 60 Hz 下的硬弹簧一撞就炸？

设质量 $m = 1.0\,\text{kg}$ 的小球以 $v_{\text{in}} = -2.0\,\text{m/s}$ 落向 $y = 0$ 的地板，步长 $\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$。为了让静止在地板上的球肉眼看不出下陷，选一个常见的硬刚度 $k = 54{,}000\,\text{N/m}$（在 $9.81\,\text{N}$ 重力下静态下陷约 $0.18\,\text{mm}$）。

某一步积分结束时，小球恰好踏进地板 $d = 0.02\,\text{m}$（仅 $2\,\text{cm}$ 的帧间离散穿透）。看下一帧发生了什么：

1. **排斥罚力**：$F = k \cdot d = 54{,}000 \times 0.02 = 1080\,\text{N}$
2. **向上加速度**：$a = F / m = 1080 / 1.0 = 1080\,\text{m/s}^2$
3. **单步辛欧拉速度更新**：

$$
v_{\text{out}} = v_{\text{in}} + a \cdot \Delta t = -2.0 + 1080 \times \frac{1}{60} = -2.0 + 18.0 = +16.0\,\text{m/s}
$$

小球以 $2.0\,\text{m/s}$ 落地（初动能 $2.0\,\text{J}$），仅仅因为离散采样踏入地板 $2\,\text{cm}$，弹簧就在整整 $16.67\,\text{ms}$ 内按满额 $1080\,\text{N}$ 猛推它，把球以 **$+16.0\,\text{m/s}$** 倒射上天（末动能 $128.0\,\text{J}$）——**单帧凭空制造了 64 倍的能量爆炸！**

从数值稳定性看，简谐振子角频率 $\omega = \sqrt{k / m} \approx 232.38\,\text{rad/s}$，欧拉积分不发散的临界步长上限是：

$$
\Delta t_{\text{crit}} = \frac{2}{\omega} \approx 8.61\,\text{ms}
$$

$16.67\,\text{ms}$ 的帧间隔超出了稳定上限近两倍，数学上必定爆炸；把 $k$ 砍小十倍不炸了，水泥地又会软得像海绵垫。

![60 Hz 罚函数硬弹簧过冲爆炸与 XPBD 位置直接投影对比](images/svg/ch00-penalty-spring-overshoot.svg)

### 2. 基于冲量的速度求解器（Sequential Impulses：`Box2D`、`Rapier`、`Bullet`、`Jolt`）

2005 年前后，[**Erin Catto**](https://box2d.org/publications/) 在 [**`Box2D`**](https://box2d.org/) 中推广了**顺序冲量法**（Sequential Impulses, SI），成为 [**`Bullet`**](https://github.com/bulletphysics/bullet3)、[**`Rapier`**](https://rapier.rs/) 与 [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics) 的底座：跳过弹簧力积分，直接在**速度层面**施加瞬时冲量 $\Delta \mathbf{v} = \frac{j}{m}\mathbf{n}$，在一帧内循环十来遍（投影高斯-赛德尔迭代，**PGS**）把接触法向速度修到不再往里挤（$v_n \ge 0$），最后再更新位置。

冲量法根治了弹簧爆炸，却留下了**位置漂移**（Positional Drift）的软肋：就像汽车保险杠已经撞进车库墙里 $2\,\text{cm}$，交警只勒令车速清零（$v_n = 0$），车不往里走了，**可嵌在墙里的 $2\,\text{cm}$ 保险杠并没有退出来**！为了把重叠顶出去，冲量引擎不得不引入 [**鲍姆加特稳定项**](https://doi.org/10.1016/0045-7825%2872%2990018-7)（Baumgarte Stabilization，在目标速度里掺入 $\frac{\beta}{\Delta t} d$ 回推偏置，容易引发残余弹跳）或**分裂冲量**（Split Impulse，额外跑一套不计入动量的伪速度循环，状态与代码复杂度翻倍）。

### 3. 扩展位置动力学（XPBD）与现代引擎的子步化合流（`TGS`）

[Matthias Müller](https://matthias-research.github.io/pages/tenMinutePhysics/) 与 Miles Macklin 发展的 [**PBD**](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf) / **XPBD** 直接在**位置空间**快刀斩乱麻：

- **位置直接投影**：发现重叠 $2\,\text{cm}$，当场按质量反比把位置推开归零，然后由 $\mathbf{v} = (\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}) / h$ 反推隐式速度——从根源上消灭位置漂移，绝不过冲爆炸。
- **物理柔度 $\alpha = 1 / k$ 与双阶段求解**：通过 $\tilde{\alpha} = \alpha / h^2$ 让硬碰撞（$\alpha = 0$）与国际单位制软弹簧（$\alpha > 0$）统一在同一公式下且与帧率无关；位置阶段（`solve_positions`）消穿透、锁静摩擦，速度阶段（`solve_velocities`）对照碰撞前快照 `PreSolveVel` 做精确弹性反弹与动摩擦耗散。Bevy 社区旗舰 [**`Avian`**](https://github.com/Jondolf/avian)（原 [`bevy_xpbd`](https://github.com/Jondolf/avian)）与本书手敲的引擎都采用这套架构。
- **2020 年代的殊途同归**：[**NVIDIA `PhysX 5`**](https://github.com/NVIDIA-Omniverse/PhysX) 与 Erin Catto 2024 年重写的 [**`Box2D v3`**](https://box2d.org/posts/2024/02/solver2d/) 也纷纷从传统大步长 PGS 转向了 **TGS**（Temporal Gauss-Seidel，时域高斯-赛德尔子步求解）——把一帧切碎成多个微小子步，在每个子步里边推进位置边松弛约束。吃透我们手敲的这套 XPBD 子步循环，`Avian`、`Box2D v3` 与 `PhysX 5` 的核心思想就全通了。

| 维度 | 罚函数弹簧法（Penalty） | 经典顺序冲量（[`Box2D v2`](https://box2d.org/) / [`Rapier`](https://rapier.rs/) / [`Jolt`](https://github.com/jrouwe/JoltPhysics)） | 现代子步 XPBD（[`Avian`](https://github.com/Jondolf/avian) / 本书手敲引擎） |
| :--- | :--- | :--- | :--- |
| **核心状态量** | 力 $\mathbf{F} \to$ 加速度 $\mathbf{a}$ | 速度 $\mathbf{v}$ 与累积冲量 $j$ | 位置 $\mathbf{x}$、姿态 $\theta$ 与拉格朗日乘子 $\lambda$ |
| **穿透消除方式** | 靠下一帧大弹簧力往回顶 | 靠 Baumgarte 速度偏置或 Split Impulse 伪速度 | 当步直接在位置空间按逆质量投影推开 |
| **大步长稳定性** | 极差（刚度稍高即过冲爆炸） | 良好（Baumgarte 过大时有残余弹跳） | 极佳（隐式速度反推，天然抑制能量发散） |
| **物理刚度标定** | 直接对应胡克系数 $k$ | 软约束通常用固有频率 $\text{Hz}$ 与阻尼比标定 | 柔度 $\alpha = 1/k$（$\tilde{\alpha} = \alpha / h^2$），与帧率/子步数解耦 |
| **实现复杂度** | 极简但无法用于硬刚体 | 较重（雅可比矩阵、热启动缓存、分裂冲量） | 直观（几何投影 + 动量守恒速度反射） |

```admonish note title="XPBD 的两篇奠基文献"
如果你想对照学术原著阅读代码，最核心的参考资料只有两篇，数学符号非常平易近人：
1. Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), [*XPBD: Position-Based Simulation of Compliant Constrained Dynamics*](https://mmacklin.com/xpbd.pdf)（提出柔度 $\tilde{\alpha} = \alpha / \Delta t^2$）。
2. Matthias Müller et al. (2020), [*Detailed Rigid Body Simulation with Extended Position Based Dynamics*](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)（确立子步循环、`solve_positions` 与 `solve_velocities` 双阶段刚体碰撞框架）。
```

---

## 第 4 步：从 45 行原型长成完整引擎——ECS 架构与全书八章路线图

刚才我们敲的 `NewtonPlugin` 里只有 `integrate -> sync_transforms` 两个系统。随着后续八章一步步填肉，这套 Bevy **ECS（实体-组件-系统）** 流水线会自然长成下面这张完整的架构图（第 03 章引入 `PhysicsSubstepSchedule` 后，每个 60 Hz 固定帧会先做一次宽相粗筛，再循环跑 $N = 12$ 个微小子步）：

![ECS 与 XPBD 固定时间步流水线](images/svg/ecs-xpbd-pipeline.svg)

```mermaid
flowchart TD
    subgraph Frame["FixedUpdate 固定帧流水线 (dt = 1/60 s, 门控: physics_should_run)"]
        direction LR
        Broad["PhysicsSet::Broadphase<br/>update_aabbs →<br/>collect_collision_pairs"] --> SubLoop["PhysicsSet::Substeps<br/>run_substep_schedule<br/>(循环 N 次)"] --> Sync["PhysicsSet::SyncTransforms<br/>sync_transforms &<br/>consume_step_once"]
    end

    subgraph Substep["PhysicsSubstepSchedule (单次子步 sub_dt = dt / N)"]
        direction LR
        S1["① integrate<br/>预测 Pos<br/>存 PreSolveVel"] --> S2["② solve_positions →<br/>solve_distance_joints<br/>消穿透 + 静摩擦 + 关节"] --> S3["③ update_velocities<br/>(Pos - PrevPos) / sub_dt<br/>隐式速度反推"] --> S4["④ solve_velocities<br/>弹性恢复反弹<br/>+ 动摩擦阻尼"]
    end

    Frame -. "每帧循环执行 N 个子步" .-> Substep
```

如果你曾读过 [Johan Helsing](https://johanhelsing.studio/) 2022 年基于 Bevy `0.6 / 0.7` 的系列博客 [*Making a physics engine with Bevy*](https://johanhelsing.studio/posts/bevy-xpbd/)，下面这张迁移对照表能帮你一眼看清我们在 [**Bevy `0.20`**](https://bevyengine.org/) 里用到的现代特性（后续章节会手把手逐一敲出来）：

| 模块功能 | 2022 原版教程（Bevy 0.6 / 0.7） | 本书手敲架构（Bevy 0.20） | 演进带来的实际收益 |
| :--- | :--- | :--- | :--- |
| **固定时间步与子步** | 手写 `SystemStage::parallel()` + `FixedTimestep` | 原生 `FixedUpdate` + `Time::<Fixed>` + 自定义 `PhysicsSubstepSchedule` | 累加器由引擎内核接管，子步本身也是标准 Bevy Schedule |
| **实体生成与组件依赖** | `.spawn_bundle(PbrBundle { .. }).insert_bundle(..)` | 元组直接 `commands.spawn((..))` + **Required Components** `#[require(..)]` | 挂一个 `DynamicBody` 自动补齐底层状态组件，不怕漏挂 |
| **成对实体可变查询** | `unsafe { query.get_unchecked(a) }` 手写裸断言 | `iter_combinations_mut()` 与 `query.get_many_mut([a, b])` | 编译期与运行期双重保证无别名借用，**全库零 `unsafe` 代码** |
| **2D 图形渲染** | 借用 3D `PbrBundle` + `Icosphere` 凑合画圆 | 原生 2D 管线：`Camera2d` + `Mesh2d(Circle / Rectangle)` + `MeshMaterial2d` | 真正的正交 2D 渲染，无需生成 3D 法线切线，轻量直观 |
| **调试器与状态检视** | 依赖第三方 [`bevy_editor_pls`](https://github.com/jakobhellermann/bevy_editor_pls)（常因版本滞后无法编译） | 原生 `Gizmos` 矢量线框/法线箭头 + [`serde_json`](https://docs.rs/serde_json) 确定性快照存取 | 零外部 UI 依赖，空格暂停、`S` 单步推进、`K`/`L` 存档回放 |

![Bevy 0.20 扁平 ECS 组件表内存布局与 Required Components 自动展开示意](images/svg/ecs-component-storage.svg)

### 全书八章手敲推进表

接下来八章，我们始终沿着刚才新建的代码库往前生长——**每一章末尾暴露一个亲眼可见的物理故障，下一章开头立刻推导数学补丁并手敲代码修好它**：

1. **第 01 章：小球碰撞与 XPBD 核心循环** —— 从两颗互相穿模的幽灵球出发，用 `iter_combinations_mut()` 推开重叠，再补齐 `Vel`、`PreSolveVel` 与 `solve_vel` 实现守恒动量的台球反弹（对应配套仓库示例 `part1_ball_collisions`）。
2. **第 02 章：静态刚体、AABB 与弹珠倾泻** —— 用逆质量 $w = 0$ 造出推不动的 `StaticBody` 与 `BoxCollider`，逐行攻克圆对矩形的外部夹紧与内部穿模浅轴逃逸，手敲出 200 颗彩球的“弹珠倾泻”瀑布（`part2_static_boxes`）。
3. **第 03 章：堆叠稳定性与子步求解** —— 亲眼目睹 10 层球塔在 60 Hz 单步下压扁抖动，手写自定义调度器 `PhysicsSubstepSchedule`（12 子步）与扩张包络盒 `Aabb` 宽相收集，让高塔稳如磐石（`part3_stacking`）。
4. **第 04 章：动态矩形与分离轴定理（SAT）** —— 让箱子动起来！分步手敲 4 轴 SAT 最小穿透检测与线段半空间裁剪器 `clip_segment_to_line`，实现圆与箱混倒碰撞（`part4_dynamic_boxes`）。
5. **第 05 章：二维旋转动力学与刚体构造器** —— 治好“撞角不转的冰球砖块”，手敲二维旋量 `Rot { cos, sin }`、转动惯量 $I$、力臂叉乘与 $2\times 2$ 双接触点联立块求解器，并用 `#[require(...)]` 和 Builder 简化生成代码（`part5_spinning`）。
6. **第 06 章：物理调试器、单步执行与快照回放** —— 手敲 `NewtonDebugPlugin`：用 `Gizmos` 画出碰撞框、速度箭头与接触法线，实现空格暂停、`S` 键逐帧单步、鼠标弹弓发射刚体与 JSON 现场存档回放（`part6_debugging`）。
7. **第 07 章：库仑静摩擦与动摩擦求解** —— 终结“万物溜冰”，逐行手敲材质接触点回溯、位置层静摩擦锥锁死与速度层动摩擦衰减，让木块稳稳停在 $25^\circ$ 斜坡上（`part7_friction`）。
8. **第 08 章：柔度约束（Compliance）与引擎架构演进** —— 手敲 $\tilde{\alpha} = \alpha / h^2$ 柔度距离关节 `DistanceJoint` 搭出钟摆与七节悬索桥（`part8_joints_compliance`），最后梳理空间哈希/BVH、休眠岛、连续碰撞检测以及工业界七大引擎选型指南。

````admonish note title="本章成品代码与对照验证"
- **本章完整可运行工程**：[**`chapters/ch00_minimal_fall`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch00_minimal_fall)（包含与上文逐行一致的 [`Cargo.toml`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch00_minimal_fall/Cargo.toml)、[`src/lib.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch00_minimal_fall/src/lib.rs) 与 [`examples/ball.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch00_minimal_fall/examples/ball.rs)）。
- **自动化手敲重放与无头物理校验**：在配套仓库 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 根目录运行以下命令，即可从空白目录自动重放本章代码块、验证编译并执行无头重力自由落体断言（也可随时运行完整引擎的全量测试与极简示例）：

```bash
python3 book/scripts/verify_chapters.py --from 0 --upto 0
cargo test
cargo run --example simple
```
````

---

## 动手小实验

1. **关掉重力并发射两颗对撞小球（暴露下一章的“幽灵穿模”悬念！）**：打开你刚刚手敲的 `examples/ball.rs`，在 `.add_plugins((DefaultPlugins, NewtonPlugin))` 后面补上 `.insert_resource(Gravity(Vec2::ZERO))`，把第一颗球的初速度改成水平向右 `Vec2::new(3.5, 0.0)`，再复制粘贴一段 `commands.spawn((...))` 在右侧 `Vec2::new(3.0, 2.0)` 生成第二颗水平向左飞（`Vec2::new(-3.5, 0.0)`）的橙色小球。重新运行 `cargo run --example ball`——亲眼看着两颗球在屏幕中央迎头相遇，然后**像两团幽灵一样径直穿过去**！
2. **手算临界刚度**：回到第 3 步的罚函数弹簧算例。如果坚持不用子步、保持 $\Delta t = \frac{1}{60}\,\text{s}$ 不变，为了满足欧拉稳定上限 $\Delta t < \frac{2}{\sqrt{k/m}}$（取 $m = 1.0\,\text{kg}$），弹簧刚度 $k$ 最大不能超过多少 $\text{N/m}$？在这个最大安全刚度下，一个 $10\,\text{kg}$ 的重球静止放在地板上会往下陷多少毫米？
3. **观察固定时间步与渲染帧率的分离**：在 `examples/ball.rs` 中加上 `.insert_resource(Time::<Fixed>::from_seconds(1.0 / 10.0))`，让物理降为每秒只跑 10 步，而窗口仍以 60+ FPS 渲染。观察小球为什么会出现一顿一顿的“阶梯感”？思考如何利用 `Time::<Fixed>::overstep_fraction()` 在 `sync_transforms` 里对 `PrevPos` 与 `Pos` 做帧间线性视觉插值（提示：在第 03 章拆分成多子步后，只需额外存一份整帧起点位置即可）。

热身完毕，保留好你刚敲出来的 45 行 `my_xpbd` 代码——翻开第 01 章，我们立刻动手治好两颗小球的“幽灵穿模”！
