# 小球碰撞与 XPBD 核心循环

<!-- toc -->

![弹性小球碰撞频闪动量传递示意](images/ch01-elastic-balls.png)

在序章第 1 步结束时，我们的 `my_xpbd` 已经能让一颗小球在重力下划出抛物线了。但如果我们把重力关掉（`Gravity(Vec2::ZERO)`），在屏幕左右两边各放一颗小球让它们迎面飞向原点，会发生什么？答案毫无悬念：**两颗球根本不知道对方的存在，会像两团全息投影一样径直穿过去！**

这一章我们紧接序章刚敲好的 45 行 `my_xpbd` 代码，一步步给它装上真正的圆—圆碰撞与弹性动量反射，亲手把完整的 XPBD 四阶段核心循环敲出来。

### 本章手敲路线图

1. **第 1 步（复现“幽灵穿模”现场）**：给质点补上几何半径组件 `CircleCollider` 与打包生成的 `ParticleBundle`，新建 `examples/balls.rs` 发射两颗对撞小球，亲眼看到它们互相穿透。
2. **第 2 步（用 `iter_combinations_mut` 推开重叠）**：推导双圆穿透深度、法线方向、圆心重合防 `NaN` 保护以及逆质量权重 $w_a / (w_a + w_b)$；手敲 `solve_pos` 并逐行拆解 Bevy `0.20` 的无 `unsafe` 成对可变遍历——跑起来后你会看到两球不再穿模，却像两团湿泥巴一样闷声贴在了一起！
3. **第 3 步（拆出四阶段 XPBD 循环，做出清脆台球反弹）**：引入 `Vel`、`PreSolveVel`、`Restitution` 与 `Contacts`，把单函数积分升级为 `integrate -> solve_pos -> update_vel -> solve_vel` 四步流水线，逐行讲透速度反射符号与防吸附钳制，在三条平行轨道上同时跑通等质量、不等质量与完全非弹性对撞。
4. **第 4 步（纸笔手算验算与工业界视野）**：用一组真实数字把 $2\,\text{kg}$ 对 $1\,\text{kg}$ 的四个阶段从头算到尾，再横向拆解 Unity/Unreal/Godot/Bevy 的固定时间步累加器与 `Box2D`/`Rapier`/`PhysX` 的速度及微弹跳设计。

本章手敲完成后，你的 `my_xpbd/` 工程目录结构演进如下：

```text
my_xpbd/
├── Cargo.toml
├── src/
│   └── lib.rs            # <-- 修改：升级为完整的四阶段 XPBD 双圆碰撞与弹性反射内核
└── examples/
    ├── ball.rs           # （保留自序章）
    └── balls.rs          # <-- 新建：双球对撞实验台（从幽灵穿模、湿泥贴合升级至三轨道台球反弹）
```

---

## 第 1 步：打包 `ParticleBundle` 并复现双球幽灵穿模

在序章的 `examples/ball.rs` 里，生成一颗球要手动写 `Pos`、`PrevPos(start_pos - initial_vel * DELTA_TIME)` 和 `Mass` 三个组件，既啰嗦又容易漏算 `DELTA_TIME`。而且到目前为止，我们的物体在物理世界里只是一个没有体积的几何点（只有位置 $(x, y)$ **两个平动自由度，2 DoF**）；想让两颗球撞上，至少得告诉引擎每颗球的半径有多大。

打开 `my_xpbd/src/lib.rs`，先给 `Mass` 补一个后面马上要用的求逆质量方法 `inv()`，再在 `impl Default for Mass` 下方新增圆形碰撞体 `CircleCollider` 与一键打包初速度的 `ParticleBundle`：

**📄 文件：`my_xpbd/src/lib.rs`（在 `pub struct Mass` 下方插入 `impl Mass`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="struct Mass" -->
```rust
impl Mass {
    /// <-- 新增: 计算逆质量 w = 1 / m；非正数返回 0.0（为第 02 章推不动的静态墙埋下伏笔！）
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（在 `impl Default for Mass` 下方插入 `CircleCollider` 与 `ParticleBundle`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// <-- 新增: 圆形碰撞体（半径单位：米），默认半径 0.5 m
#[derive(Component, Debug, Clone, Copy)]
pub struct CircleCollider {
    pub radius: f32,
}

impl CircleCollider {
    pub const fn new(radius: f32) -> Self {
        Self { radius }
    }
}

impl Default for CircleCollider {
    fn default() -> Self {
        Self { radius: 0.5 }
    }
}

/// 圆形质点组件包：一次性挂齐位置、上一步位置、质量与圆形碰撞体
#[derive(Bundle, Default)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub mass: Mass,
    pub collider: CircleCollider,
}

impl ParticleBundle {
    /// 在指定位置生成质点，并自动把初速度 vel 换算进 prev_pos
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DELTA_TIME),
            ..default()
        }
    }
}
```

现在新建一个示例文件 `examples/balls.rs`：把重力设为零（模拟光滑的俯视角台球桌），在 `x = -3.5` 和 `x = +3.5` 各放一颗半径 `0.5` 米的小球，让它们以 `2.5 m/s` 迎面对冲：

**📄 文件：`my_xpbd/examples/balls.rs`（新建双球水平对撞示例文件）**
<!-- @step file="examples/balls.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(Gravity(Vec2::ZERO)) // 关掉重力，聚焦水平对撞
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

    let circle_mesh = meshes.add(Circle::new(0.5));

    // 左球：从 x = -3.5 向右飞 (+2.5 m/s)
    commands.spawn((
        Mesh2d(circle_mesh.clone()),
        MeshMaterial2d(materials.add(Color::srgb(0.20, 0.78, 0.96))),
        ParticleBundle::new_with_pos_and_vel(Vec2::new(-3.5, 0.0), Vec2::new(2.5, 0.0)),
    ));

    // 右球：从 x = +3.5 向左飞 (-2.5 m/s)
    commands.spawn((
        Mesh2d(circle_mesh),
        MeshMaterial2d(materials.add(Color::srgb(0.98, 0.68, 0.22))),
        ParticleBundle::new_with_pos_and_vel(Vec2::new(3.5, 0.0), Vec2::new(-2.5, 0.0)),
    ));
}
```

运行 `cargo run --example balls`：青球与橙球在屏幕正中央相遇、完全重叠、然后毫发无损地穿膛而过。原因很简单——我们虽然挂上了 `CircleCollider`，却还没有任何系统去读取它！

---

## 第 2 步：推导双圆不穿透约束，手敲 `solve_pos`

在基于位置的动力学（PBD / XPBD）里，解决穿模的思路非常直白：每一步 `integrate` 盲目推进位置之后，立刻跑一个**位置求解系统 `solve_pos`**——检查每一对小球有没有重叠；如果重叠了，**当场把两颗球沿着连线方向推开到刚好相切的位置**。

先拿草稿纸把推开的几何关系算清楚。设圆 $A$（圆心 $\mathbf{p}_a$，半径 $r_a$，质量 $m_a$）与圆 $B$（圆心 $\mathbf{p}_b$，半径 $r_b$，质量 $m_b$）：

![双圆重叠深度、单位法线与逆质量加权修正](images/svg/circle-circle-penetration.svg)

1. **穿透深度与法线方向约定**：
   从 $A$ 指向 $B$ 的圆心连线向量为 $\mathbf{ab} = \mathbf{p}_b - \mathbf{p}_a$，两圆相切时的临界距离是半径之和 $R = r_a + r_b$。只要实际距离 $\|\mathbf{ab}\| < R$，两圆就重叠了，正的**穿透深度**为：

$$
d = (r_a + r_b) - \|\mathbf{ab}\| > 0
$$

   我们在全书严格锁定一条方向铁律：**单位接触法线 $\mathbf{n} = \frac{\mathbf{ab}}{\|\mathbf{ab}\|}$ 永远从刚体 $A$ 指向刚体 $B$**。因此推开重叠时，永远把 $A$ 沿 $-\mathbf{n}$ 往回退，把 $B$ 沿 $+\mathbf{n}$ 往前推。

2. **按逆质量分配退让距离**：
   如果两球质量一样，各退 $0.5 d$ 就行；但如果左边是一颗 $3\,\text{kg}$ 的铅球，右边是一颗 $1\,\text{kg}$ 的塑料球，铅球显然不该跟塑料球退得一样多。根据动量守恒，内力在同一步内产生的位移与质量成反比——也就是与**逆质量** $w_i = 1 / m_i$ 成正比，且两球退让距离之和必须凑够总穿透深度 $d$：

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

   顺手验算：$3\,\text{kg}$ 铅球（$w_a = \frac{1}{3}$）对 $1\,\text{kg}$ 塑料球（$w_b = 1$），总逆质量 $w_a + w_b = \frac{4}{3}$，铅球只退 $\frac{1/3}{4/3} = \frac{1}{4}d$，塑料球退 $\frac{1}{4/3} = \frac{3}{4}d$，加起来正好等于 $1d$！

```admonish warning title="致命边界陷阱：圆心完全重合（dist_sq == 0）"
千万别不加判断直接写 `let n = ab.normalize();` 或 `ab / ab.length()`！万一游戏代码在同一个出生点 `(0.0, 0.0)` 同时刷出两颗球，`ab` 就是 `(0.0, 0.0)`，`0.0 / 0.0` 会当场算出浮点数黑洞 `(NaN, NaN)`。`NaN` 在 Rust 里不会触发 panic，它会悄无声息地写进 `Pos` 和 `Transform`，下一帧两颗球直接从屏幕上人间蒸发！因此当检测到平方距离 `dist_sq <= 1e-12` 时，必须回退到一个确定性的分离方向（例如正上方 `Vec2::Y`，穿透深度取 `r_a + r_b`）。
```

![双圆常规重叠法线与圆心完全重合奇点（dist_sq == 0）保护对比](images/svg/ch01-coincident-center-guard.svg)

现在把这段推导敲进 `src/lib.rs`。在 `fn integrate` 下方新增 `solve_pos` 函数：

**📄 文件：`my_xpbd/src/lib.rs`（在 `fn integrate` 函数下方插入位置求解系统 `solve_pos`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="fn integrate" -->
```rust
fn solve_pos(mut query: Query<(&mut Pos, &CircleCollider, &Mass)>) {
    // 遍历所有不重复的无序实体对 [(A), (B)]
    let mut iter = query.iter_combinations_mut();
    while let Some([(mut pos_a, circle_a, mass_a), (mut pos_b, circle_b, mass_b)]) =
        iter.fetch_next()
    {
        let w_a = mass_a.inv();
        let w_b = mass_b.inv();
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let ab = pos_b.0 - pos_a.0;
        let combined_radius = circle_a.radius + circle_b.radius;
        let dist_sq = ab.length_squared();

        // 先比平方距离，未重叠时直接省掉昂贵的 sqrt() 开方运算！
        if dist_sq >= combined_radius * combined_radius {
            continue;
        }

        let (n, depth) = if dist_sq > 1e-12 {
            let dist = dist_sq.sqrt();
            (ab / dist, combined_radius - dist)
        } else {
            // 圆心重合退化保护：沿 +Y 轴平稳推开，杜绝 0/0 = NaN
            (Vec2::Y, combined_radius)
        };

        pos_a.0 -= n * (depth * (w_a / w_sum));
        pos_b.0 += n * (depth * (w_b / w_sum));
    }
}
```

同时在 `integrate` 开头补上一行逆质量为零时的跳过判断，并把 `solve_pos` 插进 `NewtonPlugin::build` 的系统链中：

**📄 文件：`my_xpbd/src/lib.rs`（用带 `w == 0.0` 保护的新版替换原有的 `fn integrate` 函数）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn integrate" -->
```rust
fn integrate(mut query: Query<(&mut Pos, &mut PrevPos, &Mass)>, gravity: Res<Gravity>) {
    for (mut pos, mut prev_pos, mass) in &mut query {
        let w = mass.inv();
        if w == 0.0 {
            continue; // <-- 新增: 逆质量为 0 的物体不受外力移动（第 02 章静态刚体伏笔）
        }
        let external_forces = mass.0 * gravity.0;
        let velocity = (pos.0 - prev_pos.0) / DELTA_TIME + DELTA_TIME * (external_forces * w);

        prev_pos.0 = pos.0;
        pos.0 += velocity * DELTA_TIME;
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换文件末尾的 `impl Plugin for NewtonPlugin`，串联 `solve_pos`）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            // <-- 新增: 在 integrate 与 sync_transforms 之间插入 solve_pos
            .add_systems(FixedUpdate, (integrate, solve_pos, sync_transforms).chain());
    }
}
```

### 逐行拆解 `solve_pos` 里的三个关键技巧

1. **`query.iter_combinations_mut()` 是怎么做到零 `unsafe` 同时修改两个实体的？**
   在普通 Rust 循环里，你没法对同一个 `Query` 同时发起两次可变遍历（借用检查器会报错，因为万一外层循环和内层循环指向同一个实体，就会产生两个指向同一块 `Pos` 内存的 `&mut Pos` 别名引用！）。[Bevy](https://bevyengine.org/) 提供的 `iter_combinations_mut::<2>()`（此处由数组模式 `[a, b]` 自动推导长度 `K = 2`）在底层帮我们做了两件事：
   - **绝不自身配对，绝不重复配对**：假如有 $A, B, C$ 三个球，它只产出 `[A, B]`、`[A, C]`、`[B, C]` 三对——既不会产出自己撞自己的 `[A, A]`，也不会在算完 `[A, B]` 后又反过来算一遍 `[B, A]`！
   - **安全返回 `while let Some([...]) = iter.fetch_next()`**：因为流式迭代器每次返回的引用直接借用自迭代器自身（Lending Iterator 模式），Rust 标准 `for` 循环语法不支持这种生命周期，所以必须用 `while let Some(...) = iter.fetch_next()` 来写。全程 100% 安全 Rust，零 `unsafe`！
2. **为什么要先算 `dist_sq = ab.length_squared()`，过了判断才调 `.sqrt()`？**
   屏幕上有几十颗球时，$95\%$ 以上的球对根本没挨着。`length_squared()` 只是两次乘法加一次加法（$x^2 + y^2$），比硬件开平方根 `sqrt()` 快得多；而且一旦确认撞上了，`let dist = dist_sq.sqrt();` 算出来的 `dist` 既能求穿透深度 `combined_radius - dist`，又能直接做除法 `ab / dist` 归一化求法线 $\mathbf{n}$，避免调用 `ab.normalize()` 再重复开第二次平方根！
3. **现在立刻运行 `cargo run --example balls`，观察屏幕上的奇特现象！**
   敲下命令跑起来：青球和橙球飞到中心 `x = 0` 砰地撞上——**穿模彻底消失了！但两颗球并没有弹开，而是像两团湿橡皮泥一样啪地拍在原地一动不动了！**

为什么？仔细想一想刚才发生了什么：撞上的那一帧，`solve_pos` 把越过中线的青球往左推回 `-0.5`，把橙球往右推回 `+0.5`。下一帧进入 `integrate` 时，`(pos - prev_pos) / DELTA_TIME` 发现两颗球在这一帧里的净位移被推回成了接近零，于是两球的速度直接清零，等效于恢复系数 $e = 0$ 的**完全非弹性碰撞**！

---

## 第 3 步：拆出四阶段 XPBD 循环，做出清脆的台球弹性反弹

怎样让两颗球像真正的台球一样清脆地弹开，还能自由调节它们是高弹橡胶球（恢复系数 $e = 1.0$）还是湿泥团（$e = 0.0$）？

这就引出了 [Müller 等人 2020 年 XPBD 刚体论文](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)的标志性设计：**把单步循环拆成“位置阶段”与“速度阶段”两步走**。

![Verlet 位置预测与隐式速度反推几何](images/svg/verlet-position-update.svg)

看清这里的数据流因果链，你就明白为什么接下来要新增四个小类型了：

1. **显式速度 `Vel` 与 `update_vel` 拆分**：在刚才的第 2 步里，速度只是一个临时局部变量，算完就丢了。现在我们要在位置推开**之后**单独跑一个速度反弹系统 `solve_vel`，所以得把速度存成正式组件 `Vel(pub Vec2)`：
   - **阶段 ① `integrate`**：保存起点 `prev_pos = pos`，给 `vel` 加上重力加速度 `vel += g * dt`，再往前迈出试探位置 `pos += vel * dt`。
   - **阶段 ② `solve_pos`**：只管几何，把所有重叠的 `pos` 按逆质量推开到刚好相切。
   - **阶段 ③ `update_vel`**：用推开后的真实位移反推速度 `vel = (pos - prev_pos) / dt`。
2. **为什么还得加一个 `PreSolveVel` 组件？（陷阱一）**
   牛顿碰撞恢复定律说：**碰撞后的分离速度大小 = 恢复系数 $e \times$ 碰撞发生前的接近速度大小**。可等到阶段 ④ `solve_vel` 运行时，阶段 ③ `update_vel` 刚刚才把 `Vel` 覆盖成了推开后的残余速度（就像刚才湿泥团一样接近于零）！真正的入射速度已经被冲掉了。因此，必须在阶段 ① `integrate` 末尾、**`solve_pos` 还没动位置之前**，把预测速度拍一张快照存进 `PreSolveVel(pub Vec2)`！
3. **为什么还得加一个 `Contacts` 资源？（陷阱二与跨章伏笔）**
   你可能会想：在 `solve_vel` 里再调一次 `iter_combinations_mut()` 检查哪些球重叠不就行了？**绝对不行！** 因为阶段 ② `solve_pos` 刚刚才把所有撞上的球推到了 `dist == r_a + r_b` 的相切位置，在 `solve_vel` 里重新测距离，`dist_sq >= combined_radius * combined_radius` 会判定“大家都没有重叠”，漏掉百分之百的碰撞！因此 `solve_pos` 推开两球的同时，必须顺手把 `(entity_a, entity_b, n)` 塞进 `Contacts` 列表递给 `solve_vel`。
   留意我们在本章故意做的**信息屏蔽**：`solve_pos` 推开重叠时其实已经算出了标量法向推力乘子 $\Delta \lambda_n = \frac{d}{w_a + w_b}$（两球位移分别是 $-w_a \Delta \lambda_n \mathbf{n}$ 与 $+w_b \Delta \lambda_n \mathbf{n}$），但眼下 `Contacts` 只存最精简的三元组 `(entity_a, entity_b, n)`，用完即把 $\Delta \lambda_n$ 扔掉——先把额外字段彻底屏蔽在视野之外！记住这个被扔掉的 $\Delta \lambda_n$：到了**第 05 章**（旋转力臂）、**第 07 章**（库仑静摩擦锥需要正压力上限 $\mu_s \lambda_n$）与**第 08 章**（柔度弹簧），我们只需回头把它存进接触记录，就能直接解锁摩擦与弹簧！

![为什么弹性反弹必须在位置投影前保存 PreSolveVel 快照](images/svg/restitution-presolve-vel.svg)

```mermaid
flowchart LR
    Int["① integrate<br/>预测 Pos<br/>存 PreSolveVel"] --> SPos["② solve_pos<br/>推开重叠 Pos<br/>写入 Contacts"]
    SPos --> UVel["③ update_vel<br/>(Pos - PrevPos) / dt"]
    Int -. "碰撞前速度" .-> SVel
    SPos -. "接触对与法线 n" .-> SVel
    UVel --> SVel["④ solve_vel<br/>对照 PreSolveVel<br/>施加弹性冲量"]
```

### 推导速度层弹性冲量公式

在敲代码前，把 `solve_vel` 里最容易写反符号的三行数学彻底推准。

记住我们的法线铁律：**$\mathbf{n}$ 从 $A$ 指向 $B$**。我们定义 $A$ 相对于 $B$ 的相对速度为 $\mathbf{v}_{\text{rel}} = \mathbf{v}_a - \mathbf{v}_b$，点乘投影到法线 $\mathbf{n}$ 上：

- **碰撞前法向接近速度**：$v_{n,\text{pre}} = (\mathbf{v}_{a,\text{pre}} - \mathbf{v}_{b,\text{pre}}) \cdot \mathbf{n}$。
  用实际方向检验符号：左球 $A$ 往右飞（$+2.5$），右球 $B$ 往左飞（$-2.5$），法线 $\mathbf{n} = (+1, 0)$ 从左指向右。代入得 $(2.5 - (-2.5)) \times 1 = +5.0 > 0$！也就是说，**$v_{n,\text{pre}} > 0$ 代表两球碰撞前正在相互逼近**；若 $v_{n,\text{pre}} \le 0$ 则代表本来就在分开。
- **位置推开后的当前法向相对速度**：$v_n = (\mathbf{v}_a - \mathbf{v}_b) \cdot \mathbf{n}$。
- **碰撞后的目标法向相对速度**：撞完弹开后，左球往左飞（负）、右球往右飞（正），因此 $\mathbf{v}_a' - \mathbf{v}_b'$ 沿 $\mathbf{n}$ 的投影必须变成**负数**，大小等于 $e \cdot v_{n,\text{pre}}$（综合恢复系数取两球均值 $e = \frac{1}{2}(e_a + e_b)$）：

$$
v_{n,\text{target}} = \begin{cases}
-e \, v_{n,\text{pre}}, & \text{若 } v_{n,\text{pre}} > 0 \\
0, & \text{其他情况}
\end{cases}
$$

现在当前速度是 $v_n$，目标是 $v_{n,\text{target}}$，还差多少法向相对速度需要补上？

$$
\Delta v_n = \min\big(v_{n,\text{target}} - v_n,\; 0\big)
$$

为什么要加 `.min(0.0)`？因为刚体接触只能**往外推**（让 $\mathbf{v}_a - \mathbf{v}_b$ 沿 $\mathbf{n}$ 变得更负），绝不是强力胶水！万一两颗球出生时就深嵌在一起，`solve_pos` 一把将它们猛推开导致弹开速度已经比 $v_{n,\text{target}}$ 还快（$v_{n,\text{target}} - v_n > 0$），`.min(0.0)` 会直接令 $\Delta v_n = 0$，绝不把两颗球倒吸回来。

最后按逆质量权重把这份速度跳变分配给两球（令冲量向量 $\mathbf{J}_v = \frac{\Delta v_n}{w_a + w_b}\mathbf{n}$）：

$$
\mathbf{v}_a' = \mathbf{v}_a + w_a \mathbf{J}_v, \qquad \mathbf{v}_b' = \mathbf{v}_b - w_b \mathbf{J}_v
$$

注意符号：因为 $\Delta v_n < 0$，$\mathbf{J}_v$ 指向 $-\mathbf{n}$ 方向，所以 $\mathbf{v}_a$ **加上** $w_a \mathbf{J}_v$ 是把 $A$ 往 $-\mathbf{n}$ 推，$\mathbf{v}_b$ **减去** $w_b \mathbf{J}_v$ 是把 $B$ 往 $+\mathbf{n}$ 推；总动量改变量 $m_a (w_a \mathbf{J}_v) + m_b (-w_b \mathbf{J}_v) = \mathbf{J}_v - \mathbf{J}_v = \mathbf{0}$，动量严格守恒！

### 动手按模块把 `src/lib.rs` 升级为四阶段 XPBD 循环

不需要推倒重写我们已经敲好的 `Pos`、`PrevPos`、`Mass`、`CircleCollider`、`Gravity` 和 `sync_transforms`——只需在 `my_xpbd/src/lib.rs` 里分三小步把新组件和速度求解阶段补进去：

#### 1. 补入速度、恢复系数与接触记录表

**📄 文件：`my_xpbd/src/lib.rs`（在 `pub struct PrevPos` 下方插入 `Vel` 与 `PreSolveVel`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="struct PrevPos" -->
```rust
/// <-- 新增: 2D 线速度（单位：m/s）
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Vel(pub Vec2);

/// <-- 新增: 进入 solve_pos 之前拍下的预测速度快照，供弹性反弹计算使用
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PreSolveVel(pub Vec2);
```

**📄 文件：`my_xpbd/src/lib.rs`（在 `impl Default for Mass` 下方插入恢复系数组件 `Restitution`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// <-- 新增: 恢复系数 e ∈ [0, 1]（0.0 = 完全非弹性湿泥，1.0 = 完全弹性台球）
#[derive(Component, Debug, Clone, Copy)]
pub struct Restitution(pub f32);

impl Restitution {
    pub const ZERO: Self = Self(0.0);
    pub const PERFECT: Self = Self(1.0);

    pub fn combine(a: Self, b: Self) -> f32 {
        0.5 * (a.0 + b.0)
    }
}

impl Default for Restitution {
    fn default() -> Self {
        Self(0.3)
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换原有的 `ParticleBundle` 定义与构造函数，挂齐速度与恢复系数）**
<!-- @step file="src/lib.rs" action="replace_item" item="struct ParticleBundle" -->
```rust
#[derive(Bundle, Default)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,                   // <-- 新增
    pub pre_solve_vel: PreSolveVel, // <-- 新增
    pub mass: Mass,
    pub collider: CircleCollider,
    pub restitution: Restitution,   // <-- 新增
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换紧随其后的 `impl ParticleBundle`）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl ParticleBundle" -->
```rust
impl ParticleBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DELTA_TIME),
            vel: Vel(vel),                   // <-- 新增
            pre_solve_vel: PreSolveVel(vel), // <-- 新增
            ..default()
        }
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（在 `impl Default for Gravity` 下方插入接触记录表 `Contacts`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Gravity" -->
```rust
/// <-- 新增: 仅记录本步真实碰撞的三元组 (entity_a, entity_b, normal_a_to_b)
#[derive(Resource, Debug, Default)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);
```

#### 2. 升级阶段 ① `integrate` 与阶段 ② `solve_pos`

让 `integrate` 改为推进显式 `Vel` 并在末尾拍下 `PreSolveVel` 快照；让 `solve_pos` 把碰撞对 `(entity_a, entity_b, n)` 记入 `Contacts`（未改动的内层距离检测代码已默认折叠，点击代码块右上角 `👁️` 图标可随时展开完整函数）：

**📄 文件：`my_xpbd/src/lib.rs`（替换 `fn integrate`，备份碰撞前速度 `PreSolveVel`）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn integrate" -->
```rust
/// 阶段 ①：保存起点 PrevPos，由显式 Vel 叠加重力推进试探位置 Pos，并拍下 PreSolveVel 快照
fn integrate(
    mut query: Query<(&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass)>,
    gravity: Res<Gravity>,
) {
    for (mut pos, mut prev_pos, mut vel, mut pre_solve_vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * DELTA_TIME;
        pos.0 += vel.0 * DELTA_TIME;
        pre_solve_vel.0 = vel.0; // <-- 新增: 在 solve_pos 改位置前备份入射速度！
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换 `fn solve_pos`，记录接触对与法线 `Contacts`）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn solve_pos" -->
```rust
/// 阶段 ②：消除几何重叠，并把接触对与法线记入 Contacts
fn solve_pos(
    mut query: Query<(Entity, &mut Pos, &CircleCollider, &Mass)>, // <-- 新增 Entity
    mut contacts: ResMut<Contacts>,                               // <-- 新增
) {
    contacts.0.clear(); // <-- 新增: 每步重新收集接触对
    let mut iter = query.iter_combinations_mut();
    while let Some(
        [(entity_a, mut pos_a, circle_a, mass_a), (entity_b, mut pos_b, circle_b, mass_b)],
    ) = iter.fetch_next()
    {
        # let w_a = mass_a.inv();
        # let w_b = mass_b.inv();
        # let w_sum = w_a + w_b;
        # if w_sum <= 0.0 {
        #     continue;
        # }
        #
        # let ab = pos_b.0 - pos_a.0;
        # let combined_radius = circle_a.radius + circle_b.radius;
        # let dist_sq = ab.length_squared();
        # if dist_sq >= combined_radius * combined_radius {
        #     continue;
        # }
        #
        # let (n, depth) = if dist_sq > 1e-12 {
        #     let dist = dist_sq.sqrt();
        #     (ab / dist, combined_radius - dist)
        # } else {
        #     (Vec2::Y, combined_radius)
        # };
        #
        // （上方双圆距离与重合保护与第 2 步一致，点击右上角 👁️ 可展开查看）
        // 法向位置冲量乘子 Δλ_n = depth / w_sum（第 07 章算摩擦时我们将回头保存它！）
        let delta_lambda_n = depth / w_sum;
        pos_a.0 -= n * (w_a * delta_lambda_n);
        pos_b.0 += n * (w_b * delta_lambda_n);
        contacts.0.push((entity_a, entity_b, n)); // <-- 新增: 留给阶段 ④ 做速度反射
    }
}
```

#### 3. 新增阶段 ③ `update_vel`、阶段 ④ `solve_vel` 并串联插件

**📄 文件：`my_xpbd/src/lib.rs`（在 `fn solve_pos` 下方插入 `update_vel` 与 `solve_vel`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="fn solve_pos" -->
```rust
/// <-- 新增 阶段 ③：根据位置修正后的真实位移反推隐式速度
fn update_vel(mut query: Query<(&Pos, &PrevPos, &mut Vel, &Mass)>) {
    for (pos, prev_pos, mut vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) / DELTA_TIME;
    }
}

/// <-- 新增 阶段 ④：遍历 Contacts，对照 PreSolveVel 施加动量守恒的弹性恢复速度冲量
fn solve_vel(
    mut query: Query<(&mut Vel, &PreSolveVel, &Mass, &Restitution)>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
) {
    // 微弹跳抑制阈值（Müller et al. 2020 Eq. 30）：无重力时自动为 0
    let bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME;

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([(mut vel_a, pre_vel_a, mass_a, rest_a), (mut vel_b, pre_vel_b, mass_b, rest_b)]) =
            query.get_many_mut([entity_a, entity_b])
        else {
            continue;
        };

        let w_a = mass_a.inv();
        let w_b = mass_b.inv();
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let pre_normal_vel = (pre_vel_a.0 - pre_vel_b.0).dot(n);
        let normal_vel = (vel_a.0 - vel_b.0).dot(n);

        let mut e = Restitution::combine(*rest_a, *rest_b);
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
            vel_a.0 += w_a * impulse;
            vel_b.0 -= w_b * impulse;
        }
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换文件末尾的 `impl Plugin for NewtonPlugin`，串联完整四阶段循环）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<Contacts>() // <-- 新增
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(
                FixedUpdate,
                // <-- 新增: 升级为完整四阶段 XPBD 循环 + 渲染同步
                (integrate, solve_pos, update_vel, solve_vel, sync_transforms).chain(),
            );
    }
}
```

### 逐行拆解 `solve_vel` 中的两个精妙细节

1. **为什么这里换成了 `query.get_many_mut([entity_a, entity_b])`？**
   在 `solve_pos` 里我们要遍历所有可能的配对，所以用 `iter_combinations_mut()`；而在 `solve_vel` 里，手里已经拿到了确切的碰撞名单 `&contacts.0`（存着两个 `Entity` ID）。Bevy `0.20` 的 `query.get_many_mut([entity_a, entity_b])` 会在运行期先校验 `entity_a != entity_b`，校验通过后安全地同时返回两份互不重叠的可变组件元组。在 [Johan Helsing 2022 年的第 1 篇原版教程](https://johanhelsing.studio/posts/physics-01-balls)（基于旧版 Bevy `0.6`）里，这一步必须手写 `unsafe { query.get_unchecked(...) }`，如今一行 `let Ok([a, b]) = ...` 就彻底消灭了 `unsafe`。
2. **`bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME` 有什么用？**
   下一章装上地板并打开重力后，一颗停在地面上的球每步开头都会被 `integrate` 往下拉出一段微小的重力速度 $|\mathbf{g}|\Delta t$。如果不把低于 `2 |g| dt` 的微弱蠕动强制设成 `e = 0.0`，地面上的球就会永远不停地高频哆嗦。而在当前无重力的台球桌场景下，`gravity.0.length() == 0.0`，门槛自动归零，哪怕慢如蜗牛的台球擦碰也能保持 100% 弹性！

### 升级三轨道对比实验室（`examples/balls.rs`）

把 `examples/balls.rs` 的 `setup` 升级为上、中、下三条平行实验轨道，一次性同屏检验三种经典碰撞（`main` 与相机初始化代码与第 1 步一致，点击右上角 `👁️` 可展开完整文件）：

**📄 文件：`my_xpbd/examples/balls.rs`（用三轨道对比实验场景替换 `examples/balls.rs`）**
<!-- @step file="examples/balls.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;
#
# fn main() {
#     App::new()
#         .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.13)))
#         .add_plugins((DefaultPlugins, NewtonPlugin))
#         .insert_resource(Gravity(Vec2::ZERO))
#         .add_systems(Startup, setup)
#         .run();
# }

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    # commands.spawn((
    #     Camera2d,
    #     Projection::Orthographic(OrthographicProjection {
    #         scale: 0.02,
    #         ..OrthographicProjection::default_2d()
    #     }),
    # ));
    #
    let small = meshes.add(Circle::new(0.5));
    let heavy = meshes.add(Circle::new(0.75));
    let cyan = materials.add(Color::srgb(0.20, 0.78, 0.96));
    let amber = materials.add(Color::srgb(0.98, 0.68, 0.22));
    let coral = materials.add(Color::srgb(0.96, 0.38, 0.44));
    let mint = materials.add(Color::srgb(0.32, 0.88, 0.62));

    // 上轨道 (y = +3.0)：等质量 (1 kg vs 1 kg)，完全弹性 (e = 1.0) —— 速度干净互换
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(cyan.clone()),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(amber),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 3.0), Vec2::new(-2.5, 0.0))
        },
    ));

    // 中轨道 (y = 0.0)：重球撞轻球 (3 kg vs 1 kg)，完全弹性 (e = 1.0) —— 轻球高速弹飞
    commands.spawn((
        Mesh2d(heavy),
        MeshMaterial2d(coral),
        ParticleBundle {
            mass: Mass(3.0),
            collider: CircleCollider::new(0.75),
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 0.0), Vec2::new(2.2, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(cyan),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 0.0), Vec2::new(-2.2, 0.0))
        },
    ));

    // 下轨道 (y = -3.0)：完全非弹性 (e = 0.0) —— 碰撞后贴合共速滑行，零反弹
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(mint.clone()),
        ParticleBundle {
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, -3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small),
        MeshMaterial2d(mint),
        ParticleBundle {
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, -3.0), Vec2::new(-1.5, 0.0))
        },
    ));
}
```

现在运行 `cargo run --example balls`：

- **上轨道**：两颗 $1\,\text{kg}$ 球清脆对撞，原速反向弹回（$\pm 2.5\,\text{m/s} \to \mp 2.5\,\text{m/s}$）；
- **中轨道**：$3\,\text{kg}$ 珊瑚色重球撞上 $1\,\text{kg}$ 青色轻球，重球几乎定在原地，轻球像炮弹一样高速倒飞出去；
- **下轨道**：两颗 $e = 0$ 的薄荷绿小球撞在一起后啪地黏住，带着残余总动量（$(2.5 - 1.5) / 2 = +0.5\,\text{m/s}$）并肩向右滑行！

---

## 第 4 步：完整数值验算——手算 $2\,\text{kg}$ 对 $1\,\text{kg}$ 四阶段全过程

为了确认刚才敲进去的每一行代码都没有任何隐蔽误差，我们拿纸笔把一组精确数字从阶段 ① 跟踪到阶段 ④。

设无重力桌面上有两颗半径 $r_1 = r_2 = 0.5\,\text{m}$ 的小球沿 $x$ 轴正碰（取便于口算的单步步长 $h = 0.1\,\text{s}$）：

- **左球 1（重球）**：$m_1 = 2.0\,\text{kg}$；步初位于 $x_{1,\text{prev}} = -0.4\,\text{m}$，初速度 $u_1 = +4.0\,\text{m/s}$。
- **右球 2（轻球）**：$m_2 = 1.0\,\text{kg}$；步初位于 $x_{2,\text{prev}} = +0.9\,\text{m}$，初速度 $u_2 = -2.0\,\text{m/s}$。

步初两球圆心相距 $0.9 - (-0.4) = 1.3\,\text{m} > 1.0\,\text{m}$（表面间还有 $0.3\,\text{m}$ 空隙）。撞前总动量 $p = 2(4) + 1(-2) = +6.0\,\text{kg}\cdot\text{m/s}$，总动能 $E_k = \frac{1}{2}(2)(16) + \frac{1}{2}(1)(4) = 18.0\,\text{J}$。

1. **阶段 ① `integrate`**：
   `PrevPos` 记下 $(-0.4, +0.9)$，`PreSolveVel` 记下 $(+4.0, -2.0)$，向前推进 $0.1\,\text{s}$ 得到试探位置：

$$
x_1 = -0.4 + 4.0 \times 0.1 = 0.0\,\text{m}, \qquad x_2 = +0.9 + (-2.0) \times 0.1 = +0.7\,\text{m}
$$

2. **阶段 ② `solve_pos`**：
   中心距 $ab = 0.7 - 0.0 = 0.7\,\text{m} < 1.0\,\text{m}$，穿透深度 $d = 1.0 - 0.7 = 0.3\,\text{m}$，法线 $n = +1.0$。逆质量 $w_1 = 0.5\,\text{kg}^{-1}, w_2 = 1.0\,\text{kg}^{-1}, w_1 + w_2 = 1.5\,\text{kg}^{-1}$。重球退 $\frac{0.5}{1.5} = \frac{1}{3}$，轻球退 $\frac{1.0}{1.5} = \frac{2}{3}$：

$$
x_{1,\text{solved}} = 0.0 - \frac{1}{3}(0.3) = -0.1\,\text{m}, \qquad x_{2,\text{solved}} = 0.7 + \frac{2}{3}(0.3) = +0.9\,\text{m}
$$

   推开后间距 $0.9 - (-0.1) = 1.0\,\text{m}$，重叠归零！`Contacts` 记下 `(球 1, 球 2, n = +1)`。

3. **阶段 ③ `update_vel`**：

$$
v_1 = \frac{-0.1 - (-0.4)}{0.1} = +3.0\,\text{m/s}, \qquad v_2 = \frac{+0.9 - (+0.9)}{0.1} = 0.0\,\text{m/s}
$$

   注意看！因为两球是在 $0.1\,\text{s}$ 的**半途**（$t = 0.05\,\text{s}$ 空隙闭合时）才撞上的，位置推开只撤回了后半步的重叠，此时 $v_n = 3.0 - 0.0 = +3.0\,\text{m/s} > 0$，重球仍在往轻球身上挤！

4. **阶段 ④ `solve_vel`**：
   读取 `PreSolveVel` 得撞前接近速度 $v_{n,\text{pre}} = 4.0 - (-2.0) = +6.0\,\text{m/s}$，当前 $v_n = +3.0\,\text{m/s}$：
   - **完全弹性（$e = 1.0$）**：$v_{n,\text{target}} = -6.0$，$\Delta v_n = \min(-6.0 - 3.0, 0) = -9.0$，冲量 $J_v = \frac{-9.0}{1.5} = -6.0$。最终 $v_1' = 3.0 + 0.5(-6.0) = 0.0\,\text{m/s}$（重球当场刹停！），$v_2' = 0.0 - 1.0(-6.0) = +6.0\,\text{m/s}$。核验末动量 $2(0)+1(6)=+6.0$，末动能 $\frac{1}{2}(1)(36)=18.0\,\text{J}$——**动量与动能 100% 精确守恒！**
   - **半弹性（$e = 0.5$）**：$v_{n,\text{target}} = -3.0$，$\Delta v_n = -6.0$，$J_v = -4.0 \implies v_1' = +1.0\,\text{m/s}, v_2' = +4.0\,\text{m/s}$。
   - **完全非弹性（$e = 0.0$）**：$v_{n,\text{target}} = 0.0$，$\Delta v_n = -3.0$，$J_v = -2.0 \implies v_1' = v_2' = +2.0\,\text{m/s}$（两球以共同质心速度 $6.0 / 3.0 = +2.0\,\text{m/s}$ 贴合滑行）。

![2 kg 重球与 1 kg 轻球对撞三阶段速度演化对比（e = 1.0 与 e = 0.0）](images/svg/ch01-restitution-velocity-pass.svg)

````admonish note title="本章成品代码与对照验证"
- **本章完整可运行工程**：[**`chapters/ch01_ball_collisions`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch01_ball_collisions)（包含手敲成型的 [`src/lib.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch01_ball_collisions/src/lib.rs) 与三轨道实验场景 [`examples/balls.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch01_ball_collisions/examples/balls.rs)）。
- **自动化手敲重放与动量守恒校验**：在配套仓库 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 根目录运行以下命令，即可从第 00 章一路自动重放至本章末尾，并对完全弹性与完全非弹性碰撞执行无头动量/动能守恒测试（或运行成品模块化引擎的对应示例 `part1_ball_collisions`）：

```bash
python3 book/scripts/verify_chapters.py --from 0 --upto 1
cargo run --example part1_ball_collisions
```

在配套仓库的模块化结构中，本章的四阶段代码按职责对应到：`src/components.rs`（状态与碰撞体组件）、`src/integrator.rs`（`integrate` / `update_velocities` / `sync_transforms`）、`src/collision.rs`（`collide_circle_circle`）与 `src/solver.rs`（`solve_positions` / `solve_velocities`）。
````

---

## 延伸视野：主流物理引擎是怎么处理时间步、速度与微弹跳的？

自己的台球碰撞已经稳稳跑起来了，现在我们把引擎盖打开得更大一点，看看商业引擎围绕本章这三个核心环节有哪些通用规范与不同取舍。

### 1. 自由度（DoF）与 Glenn Fiedler 的固定时间步累加器（*Fix Your Timestep!*）

本章的小球只跟踪 $(x, y)$ 两个数字——物理上叫 **2 自由度（2 Degrees of Freedom, 2 DoF）质点**。等到第 04～05 章引入有棱角的木箱和旋转角 $\theta$，就升级成了 **3 自由度（3 DoF）二维刚体** $(x, y, \theta)$；而在 [`Jolt`](https://github.com/jrouwe/JoltPhysics)、[`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX)、[`Rapier3D`](https://rapier.rs/)、[`Avian3D`](https://github.com/Jondolf/avian) 等三维引擎里，刚体拥有 3 个平移轴加 3 个旋转轴，共 **6 自由度（6 DoF）**。

不管几个自由度，所有物理引擎都有一条不可逾越的铁律：**绝不能用渲染帧的变步长 `time.delta_secs()` 直接驱动物理！** 网络物理先驱 Glenn Fiedler 在名篇 [*Fix Your Timestep!*](https://gafferongames.com/post/fix_your_timestep/) 中总结过变步长物理的三大罪状：

- **帧率不同跳得不一样高**：144 Hz 电竞屏（步长 $6.94\,\text{ms}$）和掉帧到 25 FPS 的老机器（步长 $40\,\text{ms}$）跑同一套欧拉积分，阶梯近似误差不同，玩家按同一个跳跃键跳上的平台高度竟然不一样！
- **拖窗口瞬间的单帧穿墙爆炸**：鼠标按住窗口标题栏停顿半秒，`delta_secs()` 突然变成 `0.5 秒`，高速小球一步瞬移五米直接穿墙而过。
- **录像回放与联机同步报废**：显卡帧耗时每帧都在微秒级抖动，同样一套按键输入跑两遍结果完全对不上。

因此全行业统一采用**时间蓄水桶累加器（Fixed-Timestep Accumulator）**：渲染器每帧把流逝的真实时间 `frame_dt` 倒进蓄水桶 `accumulator += frame_dt`（并设一个 $250\,\text{ms}$ 封顶上限，防止严重卡顿时物理连跑几十步越追越卡，即**死亡螺旋 Spiral of Death**）；只要桶里的水够一杯固定刻度 `FIXED_DT`，就舀出一杯跑一步确定性的物理更新；桶底剩下的零头比例 $\alpha \in [0, 1)$ 可用于渲染层线性插值 $\operatorname{lerp}(\mathbf{x}_{\text{prev}}, \mathbf{x}_{\text{curr}}, \alpha)$。

- [**Unity**](https://unity.com/)：渲染走 `Update()`，物理走 **`FixedUpdate()`**（`Time.fixedDeltaTime`，默认 `0.02 s` / 50 Hz）；
- [**Godot**](https://godotengine.org/)：渲染走 `_process(delta)`，物理走 **`_physics_process(delta)`**（默认 60 Hz）；
- [**Unreal Engine（Chaos）**](https://www.unrealengine.com/)：支持开启 **Physics Sub-stepping** 或独立的 **Async Physics Tick** 固定步长线程；
- [**Bevy `0.20`**](https://bevyengine.org/)：正是我们刚刚手敲的 **`FixedUpdate`** + **`Time<Fixed>`**（内置累加器、死亡螺旋封顶与 `overstep_fraction()`）。

![可变帧率跳跃失真与全行业通用的固定时间步累加器时间线](images/svg/ch01-fixed-vs-variable-timestep.svg)

### 2. 显式速度（`Box2D` / `Rapier`）对比隐式差分速度（`Verlet` / `XPBD`）

- **[`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/)、[`Jolt`](https://github.com/jrouwe/JoltPhysics)（速度主导）**：`Vel` 是唯一权威，求解器改完 `Vel` 后在帧末执行 `pos += vel * dt`。游戏脚本改速度只需写 `vel.y = 8.0`；代价是残余速度误差会让箱子缓慢陷进地面，需要额外位置补偿。
- **[`Avian`](https://github.com/Jondolf/avian) 与我们刚敲的 XPBD（位置主导）**：先推开 `Pos` 彻底消灭下陷，再用 `(Pos - PrevPos) / dt` 覆盖 `Vel`。代价是必须用 `PreSolveVel` 备份撞前速度；同时因为我们的 `integrate` 每步开头都从 `Vel` 出发重置 `prev_pos = pos`，游戏逻辑在两帧之间照样可以直接修改 `Vel` 组件给角色加冲刺！

### 3. 各大引擎的静止微弹跳门槛（Resting Bounce Threshold）

- **固定速度死线（[`Box2D`](https://box2d.org/) / [`Rapier`](https://rapier.rs/) / [`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX)）**：`Box2D`（`b2_velocityThreshold`）与 `Rapier` 默认把低于 **`1.0 m/s`** 的撞击一律当成 $e = 0$ 处理，`PhysX` 默认甚至设在 **`2.0 m/s`**。这能在 60 Hz 大步长下强力压住堆叠颤动，但做台球游戏时必须手动调小，否则慢速台球碰到库边会像吸铁石一样粘住不弹。
- **自适应重力步长门槛（XPBD）**：我们敲的 `2.0 * |g| * dt` 在无重力台球下自动变为 `0.0`，到了第 03 章开启 12 子步（$h = \frac{1}{720}\,\text{s}$）后地球重力下门槛也只有 $\approx 0.027\,\text{m/s}$，细腻小弹跳与彻底静止兼得。

---

## 动手实验

1. **复现台球“定杆（Stop Shot）”**：在你手敲的 `examples/balls.rs` 上轨道中，把右球初速度改为 `Vec2::ZERO`（静止在原点），左球从 `(-4.0, 3.0)` 以 `(5.0, 0.0)` 正中心水平撞击（等质量 $1\,\text{kg}$，$e = 1.0$）。运行验证左球撞击后是否纹丝不动地钉在原地，右球是否精确接过 $+5.0\,\text{m/s}$ 飞出！
2. **斜撞 $90^\circ$ 分离角定律**：保持上轨道右球静止在 `(0.0, 3.0)`，把左球的初始 $y$ 坐标稍微往上偏一点点（改成 `Vec2::new(-4.0, 3.4)`）。运行观察两球撞开后的夹角——经典力学证明两颗等质量光滑完全弹性球斜撞静止球后，飞出方向永远呈 **$90^\circ$ 直角**！
3. **引出下一章的危机**：把 `examples/balls.rs` 里的 `.insert_resource(Gravity(Vec2::ZERO))` 删掉，恢复默认地球重力。运行一下——六颗球半秒钟就全掉进屏幕底下的虚空里了！

下一章，我们就继续在 `my_xpbd` 上手敲推不动的静态刚体（`StaticBody`）和轴对齐矩形（`BoxCollider`），用地板和交错挡板接住漫天倾泻的彩色弹珠。
