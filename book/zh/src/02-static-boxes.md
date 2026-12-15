# 静态刚体、AABB 与弹珠倾泻

<!-- toc -->

![弹珠沿交错静态挡板倾泻而下](images/ch02-marble-pour.png)

上一章我们为了测试台球对撞，特意把全局重力关成了 `Gravity(Vec2::ZERO)`。只要把地球重力 `-9.81 m/s²` 重新打开，往屏幕上撒五十颗小球，不到半秒钟画面就会变得空空如也——所有小球一股脑掉进了屏幕下方的无底深渊。

要搭出一个能盛住物体的物理场景，我们需要两样新东西：

1. **推不动的静态刚体（`StaticBody`）**：能像地面、围墙和挡板那样把撞上来的动态小球弹回去，但自己既不受重力牵引下落，也不会在被球砸中时往后退缩半步。
2. **平直的矩形几何体（`BoxCollider`）**：固然可以像早期原型那样在屏幕底下放一颗半径 100 米的大圆球冒充地面，但弧面终究不是平地，也没法拼出干净利落的台阶、漏斗与矩形围栏。

这一章我们就把这两块拼图补齐，并亲手搭出物理引擎教程中最解压的经典实验场景——**弹珠倾泻（Marble Pour）**。

---

## 为什么静态墙壁应该用逆质量 $w = 0$，而不是 `f32::INFINITY`？

面对“推不动的墙壁”，很多初学者第一反应是给墙壁挂一个无限大的质量：`Mass(f32::INFINITY)`，或者干脆填一个极其夸张的大数字 `Mass(1e12)`。

在 IEEE-754 浮点数算术里，这两个念头都会埋下深坑：

- **`f32::INFINITY` 是 `NaN` 制造机**：一旦积分器里出现 `mass * gravity` 而某处重力恰好为 `0.0`，`f32::INFINITY * 0.0` 的结果不是 `0.0`，而是 **`NaN`**！更糟的是，如果两块静态墙壁的包围盒挨在一起进了碰撞求解器，权重公式 $\frac{m_b}{m_a + m_b}$ 会变成 `INFINITY / INFINITY`，同样当场爆出 **`NaN`**。
- **“假装很重”的 `1e12` 会暗中漂移**：如果给地板设 `Mass(1e12)` 并让它照常跑重力积分，地板依然会以 $-9.81\,\text{m/s}^2$ 加速往下掉！就算你单独关掉它的重力，几百颗弹珠持续砸在上面，单精度浮点数的有效尾数只有 24 位，$10^{12}$ 与 $1.0$ 相加会直接吞掉小数的精度，久而久之地板要么缓慢下沉，要么算出失真的反弹冲量。

真正的解法其实在第一章的公式里已经埋好伏笔了——**忘掉质量 $m$，直接把静态物体的逆质量（Inverse Mass）定义为 $w = 0$**。

回头看我们在第一章推导出的双体位置修正与速度冲量公式：

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

$$
\mathbf{v}_a' = \mathbf{v}_a + \frac{w_a}{w_a + w_b} \Delta v_n \mathbf{n}, \qquad \mathbf{v}_b' = \mathbf{v}_b - \frac{w_b}{w_a + w_b} \Delta v_n \mathbf{n}
$$

现在令球 $A$ 为正常动态刚体（$w_a = 1 / m_a > 0$），墙壁 $B$ 为静态刚体（$w_b = 0$），直接代入上面两式：

$$
\frac{w_a}{w_a + 0} = 1, \qquad \frac{0}{w_a + 0} = 0
$$

结果干净得令人愉悦：

1. 动态小球 $A$ 自动承担 $100\%$ 的退让位移（$\Delta \mathbf{p}_a = -d \mathbf{n}$）与全部反弹速度跳变（$\Delta \mathbf{v}_a = \Delta v_n \mathbf{n}$）；
2. 静态墙壁 $B$ 的位移修正量与速度改变量恒为严格的 `0.0`，没有任何浮点除法近似，更不可能出现 `INFINITY`；
3. 如果两个静态物体碰在一起（$w_a + w_b = 0$），宽相收集与窄相求解直接一行 `if inv_mass_a + inv_mass_b <= 0.0 { continue; }` 跳过即可。

```admonish tip title="告别组合爆炸：一套求解器通吃动态与静态碰撞"
在 Johan Helsing 2022 年的原版第 2 篇博客里，为了处理静态球和静态矩形，曾临时拆出过 `Contacts` 与 `StaticContacts` 两个资源，并分别写了 `solve_pos`、`solve_pos_statics`、`solve_pos_static_boxes`、`solve_vel`、`solve_vel_statics` 五个高度重复的系统。原作者当时在文末感叹：一旦再加动态矩形，系统数量马上要翻倍爆炸。

在 `bevy_newton` 中，我们通过 `StaticBody` 标记组件直接令有效逆质量 $w = 0$，并在积分器查询上加 `Without<StaticBody>` 过滤掉静态物体（不存多余的 `Vel`、`PrevPos`、`PreSolveVel`），同时在 `StaticBody` 上保留 `Restitution` 和 `Friction` 组件（这样你照样可以做出高弹橡胶墙或吸能沙坑）。结果整个引擎从头到尾只需要**一个** `solve_positions` 和**一个** `solve_velocities`！
```

看一眼 `src/components.rs` 中 `StaticBody` 与 `BoxCollider` 的定义：

```rust
/// 矩形碰撞体，size.x 为全宽，size.y 为全高（单位：米 m）
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct BoxCollider {
    pub size: Vec2,
}

impl BoxCollider {
    #[inline]
    pub const fn new(width: f32, height: f32) -> Self {
        Self {
            size: Vec2::new(width, height),
        }
    }

    #[inline]
    pub const fn from_size(size: Vec2) -> Self {
        Self { size }
    }

    /// 返回半宽高向量 (width / 2, height / 2)
    #[inline]
    pub fn half_extents(self) -> Vec2 {
        self.size * 0.5
    }
}

/// 不可移动的静态刚体标记（有效逆质量 w = 0，逆转动惯量 I⁻¹ = 0）
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(
    Transform,
    Visibility,
    Pos,
    Rot,
    Restitution,
    Friction,
    Compliance,
    Aabb
)]
pub struct StaticBody;
```

---

## 所有物理引擎通用的三大刚体原型与碰撞形状家族

趁着刚刚用逆质量 $w = 0$ 定义了 `StaticBody`，我们不妨把视野拉高一步，揭开所有商业引擎面板上最常见的两套基础菜单背后的秘密。

### 1. 动态（Dynamic）、静态（Static）与运动学（Kinematic）刚体的底层真相

只要你打开过 Unity、Unreal、Godot、`Box2D` 或 `Rapier` 的刚体属性面板，第一眼看到的一定是一个三选一下拉框：**Dynamic**、**Static** 和 **Kinematic**。很多新手背下了它们的用途，却不知道在物理求解器内部，这三种刚体其实是由**同一套逆质量 $w$ 与速度规则**统一驱动的：

| 刚体类型 | 逆质量 $w = 1/m$ | 速度 $\mathbf{v}$ 来源 | 典型游戏对象 | 引擎底层特殊优化 |
| :--- | :--- | :--- | :--- | :--- |
| **动态刚体（Dynamic）** | $w > 0$（有限正质量） | 受重力/外力积分，受碰撞冲量推挤 | 弹珠、木箱、布娃娃、炮弹 | 静止超阈值后归入休眠岛（Sleeping）省算力 |
| **静态刚体（Static）** | $w = 0$（无限等效质量） | 恒为 $\mathbf{0}$，永不积分 | 地面、墙壁、山体地形 | 放进独立的静态空间树（BVH），无需每帧重建 |
| **运动学刚体（Kinematic）** | $w = 0$（无限等效质量） | 由动画或游戏脚本直接给定 $\mathbf{v}_{\text{kin}}(t)$ | 升降电梯、移动火车平台、旋转机关门 | 单向施力“霸王体”：能推着玩家走，玩家绝撞不动它 |

这里最妙的就是第三种——**运动学刚体（Kinematic Body）**。想象游戏里有一部按固定速度 $+2.0\,\text{m/s}$ 匀速上升的电梯，上面突然砸下来一口 $500\,\text{kg}$ 的大铁箱：你既希望电梯稳稳把铁箱托上楼，又绝不希望电梯被铁箱砸得往下塌半毫米或偏离预设轨道。

引擎是怎么做到的？答案简单得惊人：**给电梯设逆质量 $w_{\text{elevator}} = 0$（和静态墙壁一样“绝对推不动”），关掉它的重力，但允许脚本每步直接赋予它非零速度 $\mathbf{v}_{\text{kin}} = (0, +2.0)$ 并推进位置 $\mathbf{p} \mathrel{+}= \mathbf{v}_{\text{kin}} h$**！代回第一章的双体公式一看就全通了：因为 $w_{\text{elevator}} = 0$，电梯自己的位移修正和速度修正全是 `0`（纹丝不偏）；而在算相对速度 $\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{crate}} - \mathbf{v}_{\text{elevator}}$ 时，电梯那 $+2.0\,\text{m/s}$ 的向上速度会原封不动地传给铁箱，把铁箱稳稳托着一起往上升！一条逆质量公式，就把三类刚体全部串起来了。

### 2. 碰撞体形状动物园与著名的“拼接地板卡脚（Ghost Collision）”惨案

除了刚体类型，工业级物理引擎（如 `Box2D`、`Rapier` 底层的几何库 `Parry`、`Jolt` 与 `PhysX`）还会提供一套按计算开销从轻到重排列的**碰撞体形状家族（Collider Shape Zoo）**：

1. **球体 / 圆形（Sphere / Circle）**：只需存圆心与半径。旋转怎么转都一样，碰撞检测只需算一次中心距，是全宇宙最快的碰撞形状。
2. **胶囊体（Capsule）**：一条线段向四周外扩半径 $r$ 扫出的形状（2D 里是矩形两端拼两个半圆，3D 里是圆柱两端拼两个半球）。检测开销只比圆贵一点点（点到线段最近距离 $< r$），浑身上下没有一处尖锐棱角。
3. **轴对齐矩形与有向矩形（AABB / OBB Box）**：存中心、半宽高与朝向。最适合箱子、砖块、墙壁和平台。
4. **凸多边形 / 凸包（Convex Polygon / Convex Hull）**：没有任何凹陷缺口的封闭多边形（顶点数通常限制在 $8 \sim 64$ 个以内），用于碎石、斜面楔子、车壳。
5. **高度图与三角网格 / 折线链（Heightfield & TriMesh / Chain）**：由成千上万个三角形或折线段拼成的大型静态地形。注意几乎所有引擎都**禁止把零厚度的空心网格（Raw TriMesh）挂在动态刚体上**——因为一张没有体积的薄皮一旦在高速碰撞中被刺穿，求解器根本分不清哪边是“里面”、哪边是“外面”！
6. **有向距离场（Signed Distance Field, SDF）**：给定空间任意一点 $\mathbf{x}$，直接返回它到物体表面的带符号最近距离 $d(\mathbf{x})$（外部为正、内部为负，梯度 $\nabla d$ 直接就是推开法线）。其实我们在下一节推导的“圆对矩形碰撞”，在数学上就是精确求出了**矩形的二维有向距离场**！

了解这些形状之后，讲一个困扰过无数横版动作游戏开发者的真实惨案——**拼接地板内边幽灵碰撞（Internal-Edge Ghost Collision）**：

假设你用十块完全对齐、顶面高度同为 $y = 1.0000\,\text{m}$ 的 `1m × 1m` 静态正方形地砖（`StaticBox`）拼出了一条水平走廊，然后让一个挂着**矩形碰撞框（`BoxCollider`）**的玩家角色贴着地面向右滑跑。按常理说，走廊平得像镜面一样，角色应该一路顺滑溜过去对吧？

真跑起来你会崩溃地发现：**角色每隔几块砖，就会在毫无凸起的接缝处突然像踢到隐形铁门槛一样猛烈绊脚、弹起甚至原地卡死！**

为什么平地上会长出隐形墙？把镜头放大一万倍看单步时序就破案了：在 `integrate` 阶段，重力先把滑行中的玩家矩形往下拉了微不足道的 $0.2\,\text{mm}$（底边落到 $y = 0.9998\,\text{m}$），恰好此时玩家右下角刚刚跨过接缝滑进第 $k+1$ 块地砖左边缘 $0.05\,\text{mm}$。如果求解器遍历时**先检查第 $k+1$ 块砖、后检查第 $k$ 块砖**，窄相算法对比玩家右下角与第 $k+1$ 块砖左上角的重叠量：竖直重叠 $0.2\,\text{mm}$，水平重叠只有 $0.05\,\text{mm}$！最浅穿透轴逻辑一看“$0.05 < 0.2$，往左推最近！”，当场朝玩家小腿迎面拍出一记**水平向左（`-X`）的墙壁法线冲量**，把向右冲刺的玩家生生撞停！

工业界对付这个“内边幽灵”有两条铁律：

- **角色控制器几乎清一色改用胶囊体（Capsule）或圆底组合体**：哪怕地面接缝没处理好，圆润的胶囊底弧撞上地砖左上角时，从角点指向圆心的径向夹紧法线 $(\mathbf{c} - \mathbf{q}) / \|\mathbf{c} - \mathbf{q}\|$ 依然几乎笔直朝上（`+Y`），顶多把角色轻轻往上托回 $0.2\,\text{mm}$，绝不会迎面拍出水平撞墙冲量！
- **引擎底层做内边焊接消除（Internal Edge Welding）**：**`Box2D`** 专门设计了带“幽灵邻接顶点（Ghost Vertices）”的 `b2ChainShape` 折线地形，禁止内部接缝产生背离相邻法线的侧向冲量；**`Jolt Physics`** 提供了 `EnhancedInternalEdgeRemoval`；**`PhysX`** 与 **`Rapier`（`Parry` 的 `TriMeshFlags::FIX_INTERNAL_EDGES`）**也会在烘焙网格时预先标记并屏蔽所有平坦内边。在 `bevy_newton` 搭平台时，记住优先用一整块长条 `StaticBox` 代替十块碎砖拼接！

![三种通用刚体类型（动态、静态、运动学）与拼接地板内边幽灵碰撞对比](images/svg/ch02-body-types-and-capsule-seams.svg)

---

## 圆与矩形（Circle vs. Box）窄相几何推导

有了 `BoxCollider`，核心几何问题来了：给定圆 $A$（圆心 $\mathbf{p}_{\text{circle}}$，半径 $r$）与矩形 $B$（中心 $\mathbf{p}_{\text{box}}$，半宽高 $\mathbf{h} = (h_x, h_y) = \frac{1}{2}\text{size}$），怎样快速算出它们有没有重叠，以及接触点、穿透深度 $d$ 和法线 $\mathbf{n}$？

先做一步极其划算的坐标变换：把圆心转换到以矩形中心为原点的**局部坐标系**下：

$$
\mathbf{c} = R_{\text{box}}^{-1} \big(\mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}\big)
$$

对于不旋转的水平/竖直轴对齐矩形（AABB，`Rot::ZERO`），旋转逆变换 $R_{\text{box}}^{-1}$ 就是恒等变换，$\mathbf{c} = \mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}$；顺手写上这步局部坐标变换的好处是，哪怕把静态挡板歪过来摆成 $-14^\circ$ 的滑梯，在它自己的局部坐标系里，这个矩形依然是规规矩矩的轴对齐区间 $[-h_x, +h_x] \times [-h_y, +h_y]$！

现在问题简化成了教科书级的纯粹几何：**在局部坐标系下，已知原点处的轴对齐实心矩形 $[-h_x, +h_x] \times [-h_y, +h_y]$，求它与圆心在 $\mathbf{c} = (c_x, c_y)$、半径为 $r$ 的圆之间的穿透关系。**

这个问题必须分**圆心在矩形外**和**圆心已穿入矩形内**两种情况讨论——漏掉第二种情况，是手写 2D 碰撞检测最经典的翻车现场。

![圆心在矩形外夹紧与圆心穿入矩形内浅轴推出对比](images/svg/circle-aabb-clamp.svg)

### 情况一：圆心在矩形外部——区间夹紧（Clamping）找最近点

当圆心 $\mathbf{c}$ 落在矩形外部时，圆如果与矩形相交，必然先碰上矩形表面上**离圆心 $\mathbf{c}$ 最近的那一个点 $\mathbf{q}$**。

在一个轴对齐矩形 $[-h_x, +h_x] \times [-h_y, +h_y]$ 上找离 $\mathbf{c} = (c_x, c_y)$ 欧氏距离最近的点 $\mathbf{q} = (q_x, q_y)$，需要分上下左右和四个角写八个 `if-else` 分支吗？完全不需要！因为欧氏距离平方 $(c_x - q_x)^2 + (c_y - q_y)^2$ 的 $x$ 项和 $y$ 项彼此独立，只要把 $c_x$ 和 $c_y$ 各自**夹紧（Clamp）**到 $[-h_x, +h_x]$ 和 $[-h_y, +h_y]$ 区间内，就能一步到位拿到最近点 $\mathbf{q}$：

$$
\mathbf{q} = \operatorname{clamp}(\mathbf{c}, -\mathbf{h}, +\mathbf{h}) = \Big(\operatorname{clamp}(c_x, -h_x, +h_x),\; \operatorname{clamp}(c_y, -h_y, +h_y)\Big)
$$

不妨验证一下这个一行公式是如何自动覆盖边与角两类区域的：

- **正对某条平直边**（例如圆在顶边正上方，$|c_x| \le h_x$ 且 $c_y > h_y$）：$x$ 坐标在区间内原样保留 $q_x = c_x$，$y$ 坐标被卡在顶边 $q_y = h_y$。从最近点指向圆心的偏移向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0,\; c_y - h_y)$ 笔直朝上，法线垂直于顶边！
- **斜对某个矩形顶角**（例如圆在右上角外侧，$c_x > h_x$ 且 $c_y > h_y$）：$x$ 和 $y$ 同时触顶，$\mathbf{q} = (h_x, h_y)$ 死死钉在右上角顶点上！此时偏移向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (c_x - h_x,\; c_y - h_y)$ 沿着角点向圆心辐射，使小球在擦过桌角时沿着丝滑的圆弧方向弹开，绝不会出现生硬的直角突变。

![矩形外部九宫格 Voronoi 区域划分：四条边正交法线与四个顶角径向夹紧](images/svg/circle-outside-voronoi-regions.svg)

拿到偏移向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ 后，先算平方距离 $\|\boldsymbol{\delta}\|^2$：

- 若 $\|\boldsymbol{\delta}\|^2 \ge r^2$，说明最近点离圆心都超过了半径，圆与矩形没有接触，直接返回 `None`；
- 若 $0 < \|\boldsymbol{\delta}\|^2 < r^2$，说明圆边缘已经切入矩形，距离 $\text{dist} = \|\boldsymbol{\delta}\|$，穿透深度为：

$$
d = r - \|\boldsymbol{\delta}\|
$$

千万看清法线符号！在我们的全局约定中，**法线 $\mathbf{n}$ 必须从刚体 $A$（圆）指向刚体 $B$（矩形）**。而 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ 是从矩形表面指向圆心（即 $B \to A$），因此局部接触法线必须取反：

$$
\mathbf{n}_{\text{local}} = -\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|}
$$

这样在 `solve_positions` 执行 `pos_circle -= inv_mass * d * n` 时，负负得正，圆心就会沿着 $+\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|}$ 被干脆地推离矩形表面！

### 情况二：高速隧穿导致圆心落入矩形内部——浅轴逃逸

```admonish warning title="隐蔽深坑：当圆心已经穿进矩形内部时，clamp 会彻底失灵！"
如果一颗弹珠从高处加速砸向一块薄挡板（比如挡板厚度只有 $0.45\,\text{m}$），某一帧预测积分后，圆心 $\mathbf{c}$ 有可能直接跨过挡板表面，落进了 $[-h_x, +h_x] \times [-h_y, +h_y]$ **内部**！

此时再算 $\mathbf{q} = \operatorname{clamp}(\mathbf{c}, -\mathbf{h}, +\mathbf{h})$ 会发生什么？因为 $\mathbf{c}$ 的 $x, y$ 已经在区间里面了，`clamp` 会原封不动地返回 $\mathbf{q} = \mathbf{c}$！结果 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0, 0)$，距离为零！如果你的代码只写了情况一，要么除零爆出 `NaN`，要么误判穿透为零把弹珠永远卡死在挡板肚子里。
```

当检测到 $\|\boldsymbol{\delta}\|^2 \le 10^{-12}$（圆心已在矩形内部或恰好压在边界线上）时，我们需要找出**把圆心推出矩形所需代价最小的那条面（最浅穿透轴）**。

计算圆心 $\mathbf{c}$ 距离左右竖直壁面（$x = \pm h_x$）和上下水平壁面（$y = \pm h_y$）的剩余深度：

$$
d_x = h_x - |c_x| \ge 0, \qquad d_y = h_y - |c_y| \ge 0
$$

- **若 $d_x < d_y$**（离左壁或右壁更近）：说明弹珠大概率是从侧面撞进来的。令逃逸方向符号 $s_x = \operatorname{sign}(c_x)$（当 $c_x \ge 0$ 取 $+1$，向右壁逃逸；否则取 $-1$，向左壁逃逸）。要把整颗半径为 $r$ 的圆彻底推到外壁面之外相切，圆心不仅要走完到壁面的距离 $d_x$，还得再多走一个半径 $r$：
  $$d = r + d_x, \qquad \mathbf{n}_{\text{local}} = (-s_x,\; 0), \qquad \mathbf{q}_{\text{local}} = (s_x h_x,\; c_y)$$
- **若 $d_y \le d_x$**（离顶面或底面更近，这正是薄水平挡板最常见的情况）：令 $s_y = \operatorname{sign}(c_y)$，沿竖直轴将圆推出去：
  $$d = r + d_y, \qquad \mathbf{n}_{\text{local}} = (0,\; -s_y), \qquad \mathbf{q}_{\text{local}} = (c_x,\; s_y h_y)$$

![圆心深入矩形内部时的四壁距离比较与最浅逃逸轴选择](images/svg/circle-inside-shallowest-rescue.svg)

最后，用矩形的朝向 $R_{\text{box}}$ 把局部法线和矩形表面接触点转回世界坐标系：$\mathbf{n} = R_{\text{box}} \mathbf{n}_{\text{local}}$，$\mathbf{p}_{\text{box, surf}} = \mathbf{p}_{\text{box}} + R_{\text{box}} \mathbf{q}_{\text{local}}$，再取圆 $A$ 表面点（$\mathbf{p}_{\text{box, surf}} + d\mathbf{n}$）与矩形 $B$ 表面点的中点 $\mathbf{p}_{\text{contact}} = \mathbf{p}_{\text{box, surf}} + \frac{1}{2} d \mathbf{n}$ 作为接触点（与双圆碰撞的接触中点定义完全一致）。

打开 `src/collision.rs`，对照阅读这段一气呵成的 `collide_circle_box` 实现：

```rust
/// 窄相碰撞检测：圆 (刚体 A) vs. 有向矩形 (刚体 B)
///
/// 同时覆盖圆心在矩形外（区间夹紧）与圆心深入矩形内（最浅轴推出）两类几何情形。
/// 返回的法线 `normal` 始终由圆 (A) 指向矩形 (B)。
pub fn collide_circle_box(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_rot: Rot,
    box_size: Vec2,
) -> Option<ContactManifold> {
    let half = box_size * 0.5;
    let local_c = box_rot.inv().rotate_vec(circle_pos - box_pos);
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    let (local_normal, penetration, local_point) = if dist_sq > 1e-12 {
        // 情况一：圆心在矩形外部
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        // delta 由矩形最近点指向圆心，因此 A -> B 法线为 -delta / dist
        (-delta / dist, circle_radius - dist, clamped)
    } else {
        // 情况二：圆心已进入矩形内部（或压在边界上），沿最浅壁面推出
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            (
                Vec2::new(-out_x, 0.0),
                circle_radius + dx,
                Vec2::new(out_x * half.x, local_c.y),
            )
        } else {
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            (
                Vec2::new(0.0, -out_y),
                circle_radius + dy,
                Vec2::new(local_c.x, out_y * half.y),
            )
        }
    };

    let normal = box_rot.rotate_vec(local_normal);
    let box_surface_point = box_pos + box_rot.rotate_vec(local_point);
    // 取圆 A 表面点 (`box_surface_point + d * n`) 与矩形 B 表面点的中点作为世界接触点
    let point = box_surface_point + normal * (0.5 * penetration);

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - circle_pos,
            r_b: point - box_pos,
            penetration,
        }],
    })
}
```

如果宽相收集器传进来的顺序恰好反过来——刚体 $A$ 是矩形、刚体 $B$ 是圆怎么办？不需要把函数重写一遍！统一分发函数 `collide_shapes` 只需把参数调换调用 `collide_circle_box`，再把返回的 `manifold.normal` 取反并交换力臂 `r_a`、`r_b` 即可：

```mermaid
flowchart LR
    Broad["宽相 AABB 筛选<br/>跳过双静态对<br/>输出候选对 (A, B)"] --> Dispatch{"collide_shapes<br/>(shape_a, shape_b)"}
    Dispatch -- "Circle, Circle" --> CC["collide_circle_circle(A, B)<br/>法线 A → B"]
    Dispatch -- "Circle, Box" --> CB["collide_circle_box(A, B)<br/>法线 Circle → Box"]
    Dispatch -- "Box, Circle" --> BC["collide_circle_box(B, A)<br/>翻转 -n，交换 r_a ↔ r_b"]
    Dispatch -- "Box, Box" --> BB["collide_box_box(A, B)<br/>第 04 章 4 轴 SAT"]
    CC & CB & BC & BB --> Solver["统一求解器<br/>solve_positions &<br/>solve_velocities<br/>(w > 0 移动, w = 0 不动)"]
```

---

## 完整数值算例：手算外部撞角与内部穿模两类情形

我们用一组精确的坐标数字，把 `collide_circle_box` 的两条分支各走一遍。

设在世界原点 $\mathbf{p}_{\text{box}} = (0.0, 0.0)$ 处固定着一块水平静态矩形平台（`Rot::ZERO`，逆质量 $w_{\text{box}} = 0$），尺寸为 `size = (4.0, 2.0)`，即半宽高 $\mathbf{h} = (2.0, 1.0)$，占据区间 $[-2.0, +2.0] \times [-1.0, +1.0]$。一颗半径 $r = 0.50\,\text{m}$ 的动态弹珠（质量 $m = 1.0\,\text{kg} \implies w_{\text{circle}} = 1.0\,\text{kg}^{-1}$）撞向该平台。

### 算例 A：圆心在矩形外侧，斜撞右上顶角

设某步预测后，弹珠圆心位于右上角外侧 $\mathbf{p}_{\text{circle}} = (2.18,\; 1.24)$：

1. **转换局部坐标与区间夹紧**：
   因平台位于原点且无旋转，$\mathbf{c} = (2.18,\; 1.24)$。对 $[-2.0, +2.0]$ 与 $[-1.0, +1.0]$ 独立夹紧：

$$
\mathbf{q} = \big(\operatorname{clamp}(2.18, -2.0, 2.0),\; \operatorname{clamp}(1.24, -1.0, 1.0)\big) = (2.00,\; 1.00)
$$

   最近点精准锁定在矩形右上角顶点 $(2.00, 1.00)$。

2. **距离与重叠判定**：
   偏移向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (2.18 - 2.00,\; 1.24 - 1.00) = (0.18,\; 0.24)$。这恰好构成一个 $3:4:5$ 直角三角形：

$$
\|\boldsymbol{\delta}\| = \sqrt{0.18^2 + 0.24^2} = \sqrt{0.0324 + 0.0576} = \sqrt{0.09} = 0.30\,\text{m} < r = 0.50\,\text{m}
$$

   圆边缘已切入顶角！穿透深度为：

$$
d = r - \|\boldsymbol{\delta}\| = 0.50 - 0.30 = 0.20\,\text{m}
$$

3. **法线与位置推开**：
   由圆 $A$ 指向矩形 $B$ 的单位法线为：

$$
\mathbf{n} = -\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|} = -\frac{(0.18,\; 0.24)}{0.30} = (-0.60,\; -0.80)
$$

   因为静态矩形逆质量 $w_{\text{box}} = 0$，弹珠承担全部修正量 $\Delta \mathbf{p}_{\text{circle}} = -d \mathbf{n} = +0.20 \times (0.60,\; 0.80) = (+0.12,\; +0.16)$：

$$
\mathbf{p}_{\text{circle, solved}} = (2.18 + 0.12,\; 1.24 + 0.16) = (2.30,\; 1.40)
$$

   **几何核验**：新圆心 $(2.30, 1.40)$ 到矩形顶角 $(2.00, 1.00)$ 的距离为 $\sqrt{0.30^2 + 0.40^2} = 0.50\,\text{m} = r$，恰好与角点外切！

### 算例 B：弹珠高速下落，圆心已穿入矩形内部

假设弹珠从极高处砸下，单步预测后圆心直接落到了矩形内部 $\mathbf{p}_{\text{circle}} = (1.20,\; 0.70)$：

1. **触发内部保护分支**：
   $\mathbf{q} = \operatorname{clamp}\big((1.20, 0.70),\; (-2.0, -1.0),\; (2.0, 1.0)\big) = (1.20,\; 0.70)$，于是 $\boldsymbol{\delta} = (0.0, 0.0)$，$\|\boldsymbol{\delta}\|^2 = 0 \le 10^{-12}$，自动切入内部浅轴分支！

2. **比较四壁剩余距离**：
   - 到右侧竖直壁面（$x = +2.00$）的距离：$d_x = h_x - |c_x| = 2.00 - 1.20 = 0.80\,\text{m}$
   - 到顶部水平壁面（$y = +1.00$）的距离：$d_y = h_y - |c_y| = 1.00 - 0.70 = 0.30\,\text{m}$

   显然 $d_y = 0.30\,\text{m} < d_x = 0.80\,\text{m}$，向上方顶面逃逸路径最短（`out_y = +1.0`）。

3. **法线、总穿透深度与推出坐标**：
   - $A \to B$ 法线指向矩形下方内部：$\mathbf{n} = (0.0,\; -1.0)$
   - 总穿透深度等于“圆心到顶面距离 + 圆半径”：$d = r + d_y = 0.50 + 0.30 = 0.80\,\text{m}$
   - 修正后的圆心位置：

$$
\mathbf{p}_{\text{circle, solved}} = (1.20,\; 0.70) - 0.80 \times (0.0,\; -1.0) = (1.20,\; 1.50)
$$

   **几何核验**：新圆心位于 $y = 1.50\,\text{m}$，减去半径 $r = 0.50\,\text{m}$，圆底恰好稳稳贴在矩形顶面 $y = 1.00\,\text{m}$ 上，深层穿模被一把救回！

![算例 A（3:4:5 外部撞角夹紧）与算例 B（圆心穿入内部浅轴推出）坐标网格图解](images/svg/ch02-worked-corner-and-inside-rescue.svg)

---

## 当“圆心在内部”也救不回来时：子弹穿纸与连续碰撞检测（CCD）前瞻

算例 B 的浅轴逃逸能把“圆心已经一脚踏进挡板肚子里”的高速弹珠一把捞回来，但前提是：**这一步结束拍快照时，弹珠和挡板至少还有一部分重叠在一起**。

如果速度再快十倍呢？想象一颗直径 $0.02\,\text{m}$ 的步枪子弹以 $300\,\text{m/s}$ 射向一扇厚 $0.20\,\text{m}$ 的木门。按每秒 60 帧计算，子弹单帧飞行的步幅高达 $300 \times \frac{1}{60} = 5.0\,\text{m}$！第 $k$ 帧它还在木门前方 $2.0\,\text{m}$ 处，第 $k+1$ 帧它已经瞬移到了木门后方 $2.8\,\text{m}$ 处——**在前后两帧的离散快照里，子弹连木门的边儿都没沾过！** 这就是物理引擎里大名鼎鼎的**“子弹穿纸”隧穿效应（Discrete Tunneling）**。

现实中的游戏物理引擎靠三道防线由浅入深地堵截隧穿：

1. **足够厚的墙体 + 高频子步切分（`bevy_newton`、`Avian`、`PhysX 5 TGS`）**
   这是性价比最高的第一道防线。把 60 Hz 切分为 $N = 12$ 个子步（$h = \frac{1}{720}\,\text{s}$）后，单步位移瞬间缩小为原来的 $\frac{1}{12}$。对于咱们弹珠场景里厚 $0.45\,\text{m}$ 的挡板和半径 $0.22\,\text{m}$ 的弹珠（有效拦截厚度 $0.45 + 0.44 = 0.89\,\text{m}$），弹珠速度得飙到夸张的 $0.89 \times 720 \approx 640\,\text{m/s}$（接近两倍音速！）才有可能一步跨过去。对绝大多数常规刚体来说，子步化直接把穿模隐患掐灭在了摇篮里。
2. **预测性接触（Speculative Contacts，见于 `Box2D v3`、`PhysX`、Unity）**
   在积分移动**之前**，顺着速度方向把物体的宽相包围盒拉长，提前搜出前方的墙壁，预先生出一条带正间隙距离（$C > 0$）的“防撞刹车约束”送进求解器——哪怕当前还没碰上，求解器也会算出刚好能防止下一步穿透墙面的减速冲量。优点是不需要打断时间轴回滚，非常适合多线程并行；小瑕疵是斜着高速擦过桌角上方的飞球，偶尔会被过于谨慎的预测框误拦一下（俗称幽灵擦碰）。
3. **扫掠碰撞时间连续检测（Swept TOI CCD，见于 `Rapier`、`Jolt`、`Bullet`、`Box2D` Bullet 模式）**
   对真正快如闪电的狙击子弹，引擎会把圆从本步起点 $\mathbf{p}_0$ 到终点 $\mathbf{p}_1$ 的整段轨迹扫掠拉成一根**时空胶囊体（Swept Volume）**，用**保守推进法（Conservative Advancement）**或形状射线投射（Shape Cast）二分求出两个表面**第一次刚好相切的精确碰撞时刻** $t^* \in [0, 1]$（**Time of Impact, TOI**），先把子弹精准推到 $t^*$ 时刻反弹，再模拟剩下的 $1 - t^*$ 时间。精度滴水不漏，但计算代价昂贵，所以各大引擎默认都只对显式勾选了 `ccd_enabled = true`（或 `is_bullet`）的高速弹体按需开启。我们在第 08 章架构演进中还会回看它与宽相树的配合。

---

## 搭建“弹珠倾泻（Marble Pour）”场景

万事俱备，来看 `examples/part2_static_boxes.rs` 是如何把静态矩形、倾斜挡板和源源不断的彩色弹珠组装成一个完整场景的。

我们先用 `StaticBoxBundle` 摆出一个底部接球盆（一块宽底板加左右两道高墙），再在半空中交错架设三块带有倾角（$-14^\circ$、$+14^\circ$、$-10^\circ$）的静态导流板：

```rust
// 接球盆底板 + 左右侧墙 + 三级交错倾斜挡板：(中心位置, 宽高尺寸, 倾角角度)
let static_boxes = [
    (Vec2::new(0.0, -5.2), Vec2::new(14.0, 0.8), 0.0),
    (Vec2::new(-6.8, -1.8), Vec2::new(0.7, 7.6), 0.0),
    (Vec2::new(6.8, -1.8), Vec2::new(0.7, 7.6), 0.0),
    (Vec2::new(-2.4, 2.2), Vec2::new(5.5, 0.45), -14.0),
    (Vec2::new(2.4, -0.4), Vec2::new(5.5, 0.45), 14.0),
    (Vec2::new(-2.0, -2.7), Vec2::new(4.8, 0.45), -10.0),
];

for (pos, size, angle_deg) in static_boxes {
    let rot = Rot::from_degrees(angle_deg);
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
        MeshMaterial2d(shelf_mat.clone()),
        Transform {
            translation: pos.extend(0.0),
            rotation: Quat::from(rot),
            ..default()
        },
        StaticBoxBundle {
            pos: Pos(pos),
            rot,
            collider: BoxCollider::from_size(size),
            restitution: Restitution(0.45),
            friction: Friction::coefficient(0.2),
            ..default()
        },
    ));
}
```

接着在 `Update` 调度中挂上定时喷射系统 `pour_marbles`（每隔 `0.07` 秒在左上方喷出一颗带有轻微随机抖动的彩色弹珠，上限 220 颗）以及越界清理系统 `despawn_fallen_marbles`：

```rust
fn pour_marbles(
    mut commands: Commands,
    time: Res<Time>,
    mut spawner: ResMut<MarbleSpawner>,
    marbles: Query<Entity, With<DynamicBody>>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || marbles.iter().count() >= 220 {
        return;
    }

    let rx = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let ry = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let color_idx =
        (next_unit_f32(&mut spawner.rng_state) * spawner.palette.len() as f32) as usize
            % spawner.palette.len();

    let pos = Vec2::new(-3.6 + rx * 0.8, 5.4 + ry * 0.3);
    let vel = Vec2::new(1.1 + rx * 0.5, -0.5);
    let r = spawner.radius;

    commands.spawn((
        Mesh2d(spawner.mesh.clone()),
        MeshMaterial2d(spawner.palette[color_idx].clone()),
        Transform::from_translation(pos.extend(0.0)),
        ParticleBundle {
            collider: CircleCollider::new(r),
            restitution: Restitution(0.45),
            friction: Friction::coefficient(0.15),
            ..ParticleBundle::new_with_pos_and_vel(pos, vel)
        },
    ));
}
```

立刻运行这个示例欣赏弹珠瀑布：

```bash
cargo run --release --example part2_static_boxes
```

你会看到四色弹珠顺着三级倾斜挡板欢快地弹跳分流，撞过挡板末端圆润的边角，最终哗啦啦汇入底部的接球盆里堆积成厚厚几层。

---

## 动手实验：亲手引爆下一章的“高塔堆叠危机”

`part2_static_boxes` 之所以在接球盆里堆上两百颗弹珠依然稳稳当当，是因为 `NewtonPlugin` 默认已经在底层开启了 12 个子步（`DEFAULT_SUBSTEPS = 12`）。现在做三个小实验，亲眼看看如果没有子步会发生什么：

1. **把子步砍回单步（`SubstepCount(1)`）**：在 `examples/part2_static_boxes.rs` 的 `App::new()` 链中加上 `.insert_resource(SubstepCount(1))`，让引擎退回到每帧只跑一次 60 Hz 大步长的原始状态。重新运行，仔细观察底部接球盆最下面一排弹珠——当上面压了五六层弹珠后，最底下的弹珠是不是开始明显陷进地板、甚至像沸水一样不停抖动弹跳？
2. **薄板高速穿模压力测试**：保持 `SubstepCount(1)`，把第一块挡板的厚度 `0.45` 改成极薄的 `0.08`，同时把弹珠初始下落速度改成 `Vec2::new(1.0, -18.0)`。观察哪些弹珠触发了“圆心落入矩形内部”的浅轴逃逸分支，哪些弹珠因为单步位移直接跨过了整块薄板而发生了离散隧穿（Tunneling）？再把 `SubstepCount` 恢复为 `12`，看看隧穿是不是立刻消失了？
3. **高低弹性分拣器**：把第一级挡板的恢复系数改成 `Restitution(0.95)`（高弹跳板），第二级改成 `Restitution::ZERO`（吸能死板），观察弹珠流在两级挡板上的轨迹差异。

为什么单步 60 Hz 求解器在面对多层堆叠时会压扁塔底、剧烈抽搐？为什么把步长切碎成 12 个子步比单纯把位置求解循环多跑 12 遍有效得多？下一章，我们正面拆解物理引擎最著名的硬骨头——**堆叠稳定性与子步求解**。
