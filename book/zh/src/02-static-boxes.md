# 静态刚体、AABB 与弹珠倾泻

<!-- toc -->

![弹珠沿交错静态挡板倾泻而下](images/ch02-marble-pour.png)

如果你做完了第 01 章末尾的最后一个实验——把 `my_xpbd` 示例里的 `.insert_resource(Gravity(Vec2::ZERO))` 删掉——你已经亲眼看到了尴尬的一幕：重力刚一打开，所有小球在半秒钟之内就一股脑坠出了窗口底边。

要造出一个能接住万物的物理沙盒，我们接下来要在第 01 章 170 行 `my_xpbd` 代码的基础上，继续亲手敲入两样新武器：**推不动的静态刚体（`StaticBody`）**，以及**平直的轴对齐矩形碰撞体（`BoxCollider`）**。

### 本章手敲路线图

1. **第 1 步（用逆质量 $w = 0$ 定义静态刚体与矩形）**：搞清楚为什么静态墙壁绝不能填 `Mass(f32::INFINITY)`，在 `my_xpbd/src/lib.rs` 中敲入 `StaticBody`、`BoxCollider` 与 `StaticBoxBundle`。
2. **第 2 步（逐行推导并手敲 `collide_circle_aabb`）**：一步步攻克圆对矩形碰撞的两大分支——圆心在矩形外时的**区间夹紧（Clamping）**，以及圆心高速穿入矩形内部时的**最浅壁面逃逸（Shallowest-Face Escape）**；逐行拆解每一处正负号，并用两组精确坐标手算验算撞角与内部救回。
3. **第 3 步（接入统一速度求解器，手敲“弹珠倾泻”瀑布）**：把圆对静态矩形的位置纠偏接入 `NewtonPlugin`，用同一个 `solve_vel` 统一处理球—球与球—墙反弹，然后新建 `examples/marble_pour.rs` 倒下 180 颗彩色弹珠！
4. **第 4 步（总结碰撞分发管线与工业界视野）**：看清双路径窄相汇入单一 `solve_vel` 的全局数据流与配套仓库 `bevy_newton` 对照，再拆解商业引擎的三大刚体原型（含运动学电梯）、拼接地板“内边卡脚”惨案以及三层连续碰撞检测（CCD）防线。

本章手敲完成后，你的 `my_xpbd/` 工程目录结构演进如下：

```text
my_xpbd/
├── Cargo.toml
├── src/
│   └── lib.rs                # <-- 修改：新增 StaticBody、BoxCollider、collide_circle_aabb 与统一 solve_vel
└── examples/
    ├── ball.rs               # （保留自序章）
    ├── balls.rs              # （保留自第 01 章）
    └── marble_pour.rs        # <-- 新建：180 颗四色弹珠交错挡板瀑布与 U 形接球盆
```

---

## 第 1 步：为什么静态墙壁用逆质量 $w = 0$，而不是 `f32::INFINITY`？

想造一面砸不动的墙，很多新手的第一反应是写 `Mass(f32::INFINITY)`，或者干脆填个天文数字 `Mass(1e12)`。在 IEEE-754 浮点数算术里，这两个念头都是定时炸弹：

- **`f32::INFINITY` 是 `NaN` 制造机**：只要某处算出 `f32::INFINITY * 0.0`（例如无限质量乘零重力），结果不是 `0.0` 而是 **`NaN`**；两堵静态墙挨在一起算质量比 `INFINITY / INFINITY`，同样当场爆出 **`NaN`**。
- **“假装很重”的 `1e12` 会偷偷下沉**：`1e12 kg` 的地板如果照常进 `integrate`，照样以 `-9.81 m/s²` 往下掉；就算跳过重力，`f32` 只有 24 位有效尾数，$10^{12}$ 与 $1.0$ 相加会直接吞掉小数精度，几百颗球持续砸上去，地板就会发生肉眼可见的漂移。

回头看我们在第 01 章敲进 `Mass::inv()`、`solve_pos` 和 `solve_vel` 的逆质量权重设计，**全书第一次跨章红利（前后印证）就在这里直接兑现了**！因为我们在第 01 章没有直接拿 `mass.0` 做除法，而是全程按**逆质量 $w = 1 / m$** 加权（且 `Mass::inv()` 对非正质量返回 `0.0`），现在只需**把静态物体的逆质量定义为 $w = 0$**，连一行 `if is_static` 特殊物理公式都不用改：

$$
\Delta \mathbf{p}_a = -\frac{w_a}{w_a + w_b} d \mathbf{n}, \qquad \Delta \mathbf{p}_b = +\frac{w_b}{w_a + w_b} d \mathbf{n}
$$

令动态小球 $A$ 的逆质量 $w_a = 1 / m_a > 0$，静态墙壁 $B$ 的逆质量 $w_b = 0$，代进去一看：

$$
\frac{w_a}{w_a + 0} = 1, \qquad \frac{0}{w_a + 0} = 0
$$

动态小球 $A$ 自动独自承担 **$100\%$** 的退让位移（$\Delta \mathbf{p}_a = -d\mathbf{n}$）与全部反弹冲量；静态墙壁 $B$ 分到的位移与速度改变量是**绝对精确的 `0.0`**！

更省心的是，静态墙壁根本不会动，因此不需要挂 `PrevPos`、`Vel` 和 `PreSolveVel` 浪费内存；但我们**保留它的 `Restitution` 组件**——这样把地板设成 `Restitution(0.8)` 就是高弹蹦床，设成 `Restitution::ZERO` 就是吸能沙坑！

打开第 01 章写好的 `my_xpbd/src/lib.rs`，按对应位置依次补入 `Mass::STATIC`、`StaticBody` 标记、`BoxCollider`（存全宽 `size.x` 与全高 `size.y`）以及 `StaticBoxBundle`：

**📄 文件：`my_xpbd/src/lib.rs`（替换原有的 `impl Mass`，新增静态质量常量 `Mass::STATIC`）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Mass" -->
```rust
impl Mass {
    pub const STATIC: Self = Self(0.0); // <-- 新增: 静态质量常量，inv() 自动返回 0.0

    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（在 `impl Default for Mass` 下方插入 `StaticBody` 标记组件）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for Mass" -->
```rust
/// <-- 新增: 静态刚体标记组件（不受重力积分，碰撞中等效逆质量 w = 0）
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct StaticBody;
```

**📄 文件：`my_xpbd/src/lib.rs`（在 `impl Default for CircleCollider` 下方插入轴对齐矩形碰撞体 `BoxCollider`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl Default for CircleCollider" -->
```rust
/// <-- 新增: 轴对齐矩形碰撞体（size.x 为全宽，size.y 为全高，单位：米）
#[derive(Component, Debug, Clone, Copy)]
pub struct BoxCollider {
    pub size: Vec2,
}

impl BoxCollider {
    pub const fn new(width: f32, height: f32) -> Self {
        Self {
            size: Vec2::new(width, height),
        }
    }

    pub const fn from_size(size: Vec2) -> Self {
        Self { size }
    }

    /// 返回半宽高向量 (width / 2, height / 2)
    pub fn half_extents(self) -> Vec2 {
        self.size * 0.5
    }
}

impl Default for BoxCollider {
    fn default() -> Self {
        Self { size: Vec2::ONE }
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（在 `impl ParticleBundle` 下方插入静态矩形组件包 `StaticBoxBundle`）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="impl ParticleBundle" check="compile" -->
```rust
/// <-- 新增: 静态矩形组件包（只需位置、碰撞盒与恢复系数，无需速度组件）
#[derive(Bundle, Default)]
pub struct StaticBoxBundle {
    pub marker: StaticBody,
    pub pos: Pos,
    pub collider: BoxCollider,
    pub restitution: Restitution,
}
```

---

## 第 2 步：推导并逐行手敲 `collide_circle_aabb`

现在进入本章最核心的几何硬仗：已知圆 $A$（圆心 $\mathbf{p}_{\text{circle}}$，半径 $r$）与轴对齐矩形 $B$（中心 $\mathbf{p}_{\text{box}}$，全宽高 `box_size`），怎么算出它们有没有撞上，以及**从圆 $A$ 指向矩形 $B$ 的单位法线 $\mathbf{n}$** 和**穿透深度 $d$**？

先把坐标原点平移到矩形中心，算出圆心相对于矩形中心的**局部坐标** $\mathbf{c}$ 与矩形的**半宽高** $\mathbf{h} = (h_x, h_y)$：

$$
\mathbf{h} = \frac{1}{2}\text{box\_size}, \qquad \mathbf{c} = \mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}
$$

这一步平移之后，无论矩形原本在屏幕哪个角落，在局部坐标系里它都变成了一块中心在原点 $(0, 0)$、横跨区间 $[-h_x, +h_x] \times [-h_y, +h_y]$ 的标准实心方块！（**留个心眼记住这行局部偏移变换 $\mathbf{c} = \mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}}$**：本章我们先彻底屏蔽旋转概念，只做 $0^\circ$ 水平/竖直的轴对齐矩形；等到**第 05 章**引入二维旋转时，只需在这行偏移上多套一层逆旋转，就能把下面整套 `clamp` 与浅轴逃逸代码一字不改地直接升级为任意倾斜矩形碰撞！）

接下来**必须分两种几何情况处理**——无数初学者手写 2D 碰撞时只写了第一种，结果高速小球一砸上薄板就当场爆 `NaN` 或永远卡死在板子肚子里。

![圆心在矩形外夹紧与圆心穿入矩形内浅轴推出对比](images/svg/circle-aabb-clamp.svg)

### 情况一：圆心在矩形外部——用一行 `clamp` 通吃四条边与四个角

当圆心 $\mathbf{c} = (c_x, c_y)$ 在矩形外部时，圆与矩形相交，当且仅当**矩形上离圆心 $\mathbf{c}$ 最近的那一点 $\mathbf{q}$** 到 $\mathbf{c}$ 的距离小于半径 $r$。

怎么在 $[-h_x, +h_x] \times [-h_y, +h_y]$ 上找离 $(c_x, c_y)$ 最近的点 $\mathbf{q} = (q_x, q_y)$？很多新手会分上下左右四条边加左上、左下、右上、右下四个角写八个 `if-else`！其实完全不必：因为欧氏距离平方 $(c_x - q_x)^2 + (c_y - q_y)^2$ 的 $x$ 项与 $y$ 项互不干扰，只需把 $c_x$ 独立限制（Clamp）在 $[-h_x, +h_x]$ 内、把 $c_y$ 独立限制在 $[-h_y, +h_y]$ 内，一行代码就能通吃外围全部 8 个区域：

$$
\mathbf{q} = \operatorname{clamp}(\mathbf{c}, -\mathbf{h}, +\mathbf{h}) = \Big(\operatorname{clamp}(c_x, -h_x, +h_x),\; \operatorname{clamp}(c_y, -h_y, +h_y)\Big)
$$

看这行 `clamp` 有多聪明：

- **圆在顶边正上方**（$|c_x| \le h_x, c_y > h_y$）：$c_x$ 原样保留，$c_y$ 被卡在 $h_y$，最近点 $\mathbf{q} = (c_x, h_y)$ 就在正下方顶边上，差向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q} = (0, c_y - h_y)$ 笔直朝上！
- **圆在右上角斜外侧**（$c_x > h_x, c_y > h_y$）：$x, y$ 同时触顶，最近点 $\mathbf{q} = (h_x, h_y)$ 自动钉死在右上角顶点！差向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ 沿着角点向圆心呈扇形辐射，弹珠滚过桌角时会沿着圆润的弧线滑开。

![矩形外部九宫格 Voronoi 区域划分：四条边正交法线与四个顶角径向夹紧](images/svg/circle-outside-voronoi-regions.svg)

算出从最近点指向圆心的差向量 $\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ 后：

- 若 $\|\boldsymbol{\delta}\|^2 \ge r^2$：没碰着，返回 `None`；
- 若 $0 < \|\boldsymbol{\delta}\|^2 < r^2$：撞上了！穿透深度 $d = r - \|\boldsymbol{\delta}\|$。**特别留神法线符号**：$\boldsymbol{\delta} = \mathbf{c} - \mathbf{q}$ 是从矩形指向圆（$B \to A$），而我们的全局约定要求**法线 $\mathbf{n}$ 从圆 $A$ 指向矩形 $B$**，所以必须加负号：

$$
\mathbf{n} = -\frac{\boldsymbol{\delta}}{\|\boldsymbol{\delta}\|}
$$

### 情况二：圆心已穿入矩形内部——最浅壁面逃逸

```admonish warning title="为什么只写 clamp 会在深层穿模时彻底崩溃？"
假设一颗高速下落的弹珠砸向一块薄挡板，某一步 `integrate` 迈得太深，导致圆心 $\mathbf{c}$ 直接落进了 $[-h_x, +h_x] \times [-h_y, +h_y]$ **内部**！

此时再调 `local_c.clamp(-half, half)`，因为 `local_c` 本来就在区间里，`clamp` 会原封不动返回 `clamped == local_c`！于是 `delta = local_c - clamped = (0.0, 0.0)`，`dist = 0.0`！如果你直接除 `delta / dist` 就会爆出 `NaN`；如果你看到 `dist == 0` 就跳过，弹珠就会永远困在挡板肚子里出不来！
```

当检测到 `dist_sq <= 1e-12`（圆心已在矩形内部或压在边线上）时，最合理的物理恢复方式是**找离圆心最近的那面墙，走最短路径把整颗球推出去**：

1. 算圆心离最近竖直侧墙（$x = \pm h_x$）和最近水平顶/底墙（$y = \pm h_y$）还剩多少距离：

$$
d_x = h_x - |c_x| \ge 0, \qquad d_y = h_y - |c_y| \ge 0
$$

2. 谁更小就往哪边逃！比如 $d_y \le d_x$（离顶面或底面更近）：若 $c_y \ge 0$ 就往顶面 $+Y$ 推出（`out_y = +1.0`），若 $c_y < 0$ 就往底面 $-Y$ 推出（`out_y = -1.0`）。
3. **穿透深度为什么变成了 `r + dy`（加号）而不是 `r - dist`（减号）？**
   想一想：现在圆心在墙面**里面**深 $d_y$ 米处。先把圆心挪 $d_y$ 米，圆心才刚刚踩到墙面上（此时半颗球还在墙里！）；必须**再多往外挪一个整半径 $r$**，圆的外边缘才能刚好与墙面相切！所以总推出深度是 $d = r + d_y$，而从圆 $A$ 指向矩形内部 $B$ 的法线则是 `(0.0, -out_y)`。

![圆心深入矩形内部时的四壁距离比较与最浅逃逸轴选择](images/svg/circle-inside-shallowest-rescue.svg)

### 敲入 `collide_circle_aabb` 并逐行对照

把下面这个函数插进 `my_xpbd/src/lib.rs` 的 `struct Contacts` 下方，每一行都跟上面的两段几何推导严丝合缝：

**📄 文件：`my_xpbd/src/lib.rs`（在 `pub struct Contacts` 下方插入 `collide_circle_aabb` 函数）**
<!-- @step file="src/lib.rs" action="insert_after_item" item="struct Contacts" check="compile" -->
```rust
/// 圆 (刚体 A) 对轴对齐矩形 (刚体 B) 的窄相碰撞检测。
/// 返回 `Some((normal, penetration))`，其中 `normal` 始终从圆 A 指向矩形 B。
pub fn collide_circle_aabb(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_size: Vec2,
) -> Option<(Vec2, f32)> {
    let half = box_size * 0.5;
    let local_c = circle_pos - box_pos;
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    if dist_sq > 1e-12 {
        // 分支 1：圆心在矩形外部
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        // delta 由矩形表面指向圆心 (B -> A)，取负号得到 A -> B 法线
        Some((-delta / dist, circle_radius - dist))
    } else {
        // 分支 2：圆心已穿入矩形内部（clamped == local_c），找最浅壁面推出
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            // 离左/右竖直壁面更近：out_x 为外部逃逸方向 (+1 向右，-1 向左)
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            // A -> B 法线指向逃逸反方向 (-out_x, 0)，总推出深度 = 半径 + 到壁面距离 dx
            Some((Vec2::new(-out_x, 0.0), circle_radius + dx))
        } else {
            // 离上/下水平壁面更近：out_y 为外部逃逸方向 (+1 向上，-1 向下)
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            Some((Vec2::new(0.0, -out_y), circle_radius + dy))
        }
    }
}
```

### 用两组真实坐标手算检验两条分支

设原点 $\mathbf{p}_{\text{box}} = (0, 0)$ 处固定着一块 `size = (4.0, 2.0)` 的静态平台（半宽高 $\mathbf{h} = (2.0, 1.0)$），一颗半径 $r = 0.50\,\text{m}$ 的弹珠撞上来：

- **算例 A（圆心在外侧斜撞右上角）**：设弹珠圆心在 $\mathbf{c} = (2.18, 1.24)$。
  1. `clamp` 把最近点钉在右上角顶点 $\mathbf{q} = (2.00, 1.00)$，差向量 $\boldsymbol{\delta} = (0.18, 0.24)$。
  2. 距离 $\|\boldsymbol{\delta}\| = \sqrt{0.18^2 + 0.24^2} = \sqrt{0.09} = 0.30\,\text{m} < 0.50\,\text{m}$（$3:4:5$ 直角三角形！）。
  3. 穿透深度 $d = 0.50 - 0.30 = 0.20\,\text{m}$，法线 $\mathbf{n} = -(0.18, 0.24)/0.30 = (-0.60, -0.80)$。
  4. 推开弹珠：`pos_a -= n * d` $= (2.18, 1.24) - (-0.60, -0.80) \times 0.20 = (2.30, 1.40)$。新圆心到顶角 $(2.00, 1.00)$ 距离为 $\sqrt{0.30^2 + 0.40^2} = 0.50\,\text{m}$，分毫不差外切于桌角！
- **算例 B（高速下落圆心已穿入内部）**：设弹珠圆心直接穿到了矩形内部 $\mathbf{c} = (1.20, 0.70)$。
  1. `clamped == (1.20, 0.70)`，`dist_sq == 0.0 <= 1e-12`，进入内部救回分支！
  2. 到右墙距离 $d_x = 2.00 - 1.20 = 0.80\,\text{m}$，到顶面距离 $d_y = 1.00 - 0.70 = 0.30\,\text{m}$。
  3. 因 $d_y < d_x$，选顶面向上逃逸（`out_y = +1.0`）：法线 $\mathbf{n} = (0.0, -1.0)$，总推出深度 $d = 0.50 + 0.30 = 0.80\,\text{m}$。
  4. 推开弹珠：`pos_a -= (0.0, -1.0) * 0.80` $= (1.20, 1.50)$——圆底 $1.50 - 0.50 = 1.00\,\text{m}$ 稳稳停回平台顶面上！

![算例 A（3:4:5 外部撞角夹紧）与算例 B（圆心穿入内部浅轴推出）坐标网格图解](images/svg/ch02-worked-corner-and-inside-rescue.svg)

---

## 第 3 步：接入统一求解管线，手敲“弹珠倾泻”场景

几何求交函数 `collide_circle_aabb` 已经能精准返回法线和穿透深度了，但它现在还只是一个孤立的工具函数——如果直接把它塞进第 01 章的系统链，马上会撞上两处架构冲突：第一，第 01 章的 `solve_pos` 开头每次都会 `contacts.0.clear()`，再加第二个碰撞系统就会把前一个系统攒下的接触表冲掉；第二，第 01 章的 `solve_vel` 硬性查询 `(&mut Vel, &PreSolveVel, &Mass, &Restitution)`，而我们的 `StaticBoxBundle` 根本没挂速度和质量组件，`get_many_mut` 会直接报错跳过，导致静态地板丧失全部弹性！

我们只需对 `my_xpbd/src/lib.rs` 做三处干净的小升级，就能把这两个冲突彻底化解：

1. **给动态系统的查询加上 `Without<StaticBody>` 过滤器**：确保 `integrate`、`update_vel` 和双球互撞的 `solve_pos_balls` 绝不会把静态盒子误当成动态球处理。
2. **把 `contacts.0.clear()` 拆成独立的 `clear_contacts` 系统**：排在 `solve_pos_balls`（球撞球）和 `solve_pos_static_boxes`（球撞静态盒）之前统一清空一次，让两路窄相都能往同一个 `Contacts` 里追加记录。
3. **用 `Option<...>` 与 `Has<StaticBody>` 让同一个 `solve_vel` 通吃动静态反弹！**
   在 [Johan Helsing 2022 年的第 2 篇原版教程](https://johanhelsing.studio/posts/physics-02-static-boxes)里，作者曾为静态碰撞单独复制了一套 `StaticContacts` 和 `solve_vel_statics`。其实只要在 `solve_vel` 的查询里把速度和质量包进 `Option<...>` 并查一下 `Has<StaticBody>`（静态体逆质量取 `w = 0.0`、速度缺省取 `Vec2::ZERO`），**同一个 `solve_vel` 函数一字不改就能同时算出球与球的动量交换、以及球撞静态地板的弹性反弹**！

把 `my_xpbd/src/lib.rs` 下半部分的系统与 `NewtonPlugin` 按职责逐项更新如下（`sync_transforms` 原样保留无需改动，注意 `<-- 新增` 标注的迭代升级点）：

**📄 文件：`my_xpbd/src/lib.rs`（替换 `fn integrate`，在查询中加入 `Without<StaticBody>` 过滤）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn integrate" -->
```rust
fn integrate(
    mut query: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass),
        Without<StaticBody>, // <-- 新增: 排除静态刚体
    >,
    gravity: Res<Gravity>,
) {
    for (mut pos, mut prev_pos, mut vel, mut pre_solve_vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * DELTA_TIME;
        pos.0 += vel.0 * DELTA_TIME;
        pre_solve_vel.0 = vel.0;
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（将原有的 `fn solve_pos` 替换为 `clear_contacts`、`solve_pos_balls` 与 `solve_pos_static_boxes`）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn solve_pos" -->
```rust
/// <-- 新增: 在两个位置求解系统运行前统一清空一次 Contacts
fn clear_contacts(mut contacts: ResMut<Contacts>) {
    contacts.0.clear();
}

/// 位置求解 A：动态球 vs 动态球（由原来的 solve_pos 重命名并加上 Without<StaticBody>）
fn solve_pos_balls(
    mut query: Query<(Entity, &mut Pos, &CircleCollider, &Mass), Without<StaticBody>>, // <-- 新增过滤
    mut contacts: ResMut<Contacts>,
) {
    // （内部双圆距离检测与推开逻辑与第 01 章完全一致，点击右上角 👁️ 可展开完整代码）
    # let mut iter = query.iter_combinations_mut();
    # while let Some(
    #     [(entity_a, mut pos_a, circle_a, mass_a), (entity_b, mut pos_b, circle_b, mass_b)],
    # ) = iter.fetch_next()
    # {
    #     let w_a = mass_a.inv();
    #     let w_b = mass_b.inv();
    #     let w_sum = w_a + w_b;
    #     if w_sum <= 0.0 {
    #         continue;
    #     }
    #
    #     let ab = pos_b.0 - pos_a.0;
    #     let combined_radius = circle_a.radius + circle_b.radius;
    #     let dist_sq = ab.length_squared();
    #     if dist_sq >= combined_radius * combined_radius {
    #         continue;
    #     }
    #
    #     let (n, depth) = if dist_sq > 1e-12 {
    #         let dist = dist_sq.sqrt();
    #         (ab / dist, combined_radius - dist)
    #     } else {
    #         (Vec2::Y, combined_radius)
    #     };
    #
    #     let delta_lambda_n = depth / w_sum;
    #     pos_a.0 -= n * (w_a * delta_lambda_n);
    #     pos_b.0 += n * (w_b * delta_lambda_n);
    #     contacts.0.push((entity_a, entity_b, n));
    # }
}

/// <-- 新增 位置求解 B：动态球 (A) vs 静态矩形 (B, w_b = 0)
fn solve_pos_static_boxes(
    mut balls: Query<(Entity, &mut Pos, &CircleCollider, &Mass), Without<StaticBody>>,
    boxes: Query<(Entity, &Pos, &BoxCollider), With<StaticBody>>,
    mut contacts: ResMut<Contacts>,
) {
    for (entity_a, mut pos_a, circle_a, mass_a) in &mut balls {
        if mass_a.inv() == 0.0 {
            continue;
        }
        for (entity_b, pos_b, box_b) in &boxes {
            if let Some((n, depth)) =
                collide_circle_aabb(pos_a.0, circle_a.radius, pos_b.0, box_b.size)
            {
                // 静态盒逆质量 w_b = 0，因此动态球 A 独自承担 100% 的推出位移 -n * depth
                pos_a.0 -= n * depth;
                contacts.0.push((entity_a, entity_b, n));
            }
        }
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换 `fn update_vel`，加入 `Without<StaticBody>` 过滤）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn update_vel" -->
```rust
// <-- 新增: 在查询中加入 Without<StaticBody> 过滤
fn update_vel(mut query: Query<(&Pos, &PrevPos, &mut Vel, &Mass), Without<StaticBody>>) {
    for (pos, prev_pos, mut vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) / DELTA_TIME;
    }
}
```

**📄 文件：`my_xpbd/src/lib.rs`（替换 `fn solve_vel`，用 `Option` 与 `Has<StaticBody>` 统一动静态反弹）**
<!-- @step file="src/lib.rs" action="replace_item" item="fn solve_vel" -->
```rust
/// 统一速度求解：利用 Option 与 Has<StaticBody> 同时处理球-球与球-静态盒反弹！
#[allow(clippy::type_complexity)]
fn solve_vel(
    mut query: Query<(
        Option<&mut Vel>,         // <-- 新增: 静态体没有 Vel，用 Option 兼容
        Option<&PreSolveVel>,     // <-- 新增
        Option<&Mass>,            // <-- 新增
        Option<&Restitution>,     // <-- 新增
        Has<StaticBody>,          // <-- 新增: 直接判定是否为静态体 (w = 0)
    )>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME;

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([mut a, mut b]) = query.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        // 若实体带有 StaticBody 标记，逆质量直接取 0.0
        let w_a = if a.4 { 0.0 } else { a.2.map_or(0.0, |m| m.inv()) };
        let w_b = if b.4 { 0.0 } else { b.2.map_or(0.0, |m| m.inv()) };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        // 静态体没有 Vel / PreSolveVel 组件，unwrap_or 为零向量
        let vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
        let pre_vel_b = b.1.map_or(vel_b, |v| v.0);

        let pre_normal_vel = (pre_vel_a - pre_vel_b).dot(n);
        let normal_vel = (vel_a - vel_b).dot(n);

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

**📄 文件：`my_xpbd/src/lib.rs`（替换文件末尾的 `impl Plugin for NewtonPlugin`，接入完整七步系统链）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(
                FixedUpdate,
                (
                    integrate,
                    clear_contacts,         // <-- 新增
                    solve_pos_balls,        // <-- 新增 (原 solve_pos)
                    solve_pos_static_boxes, // <-- 新增
                    update_vel,
                    solve_vel,
                    sync_transforms,
                )
                    .chain(),
            );
    }
}
```

注意看 `solve_pos_static_boxes` 为什么不用 `iter_combinations_mut()` 而可以直接写两层 `for` 循环：因为外层查询带了 `Without<StaticBody>`，内层查询带了 `With<StaticBody>`，[Bevy](https://bevyengine.org/) 在编译/初始化期就能证明这两个查询集合**绝对不相交**，绝无可能撞上同一个实体！

### 手敲经典“弹珠倾泻”场景（`examples/marble_pour.rs`）

新建 `my_xpbd/examples/marble_pour.rs`：用 6 块 `StaticBoxBundle` 搭出一个底部 U 形接球盆和三级交错台阶，手写一个 5 行的确定性伪随机数函数 `next_unit_f32`（无需外部 `rand` 依赖），每隔 `0.07` 秒从左上方喷出一颗彩色弹珠（相机与越界清理样板已默认折叠，点击 `👁️` 可展开完整文件）：

**📄 文件：`my_xpbd/examples/marble_pour.rs`（新建弹珠倾泻瀑布场景文件）**
<!-- @step file="examples/marble_pour.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

#[derive(Resource)]
struct MarbleSpawner {
    timer: Timer,
    rng_state: u64,
    palette: Vec<Handle<ColorMaterial>>,
    mesh: Handle<Mesh>,
    radius: f32,
}

/// 极简确定性伪随机数生成器，返回 [0.0, 1.0) 之间的浮点数，无需引入外部 rand 库
fn next_unit_f32(state: &mut u64) -> f32 {
    *state = state
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    ((*state >> 40) as u32) as f32 / ((1u32 << 24) as f32)
}

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .add_systems(Update, (pour_marbles, despawn_fallen_marbles))
        .run();
}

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
    let shelf_mat = materials.add(Color::srgb(0.24, 0.30, 0.40));
    // U 形接球盆（底板 + 左右围墙）+ 三级交错水平挡板：(中心位置, 宽高尺寸)
    let static_boxes = [
        (Vec2::new(0.0, -5.2), Vec2::new(14.0, 0.8)),
        (Vec2::new(-6.8, -1.8), Vec2::new(0.7, 7.6)),
        (Vec2::new(6.8, -1.8), Vec2::new(0.7, 7.6)),
        (Vec2::new(-2.4, 2.2), Vec2::new(5.5, 0.45)),
        (Vec2::new(2.4, -0.4), Vec2::new(5.5, 0.45)),
        (Vec2::new(-2.0, -2.7), Vec2::new(4.8, 0.45)),
    ];

    for (pos, size) in static_boxes {
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(shelf_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            StaticBoxBundle {
                pos: Pos(pos),
                collider: BoxCollider::from_size(size),
                restitution: Restitution(0.45),
                ..default()
            },
        ));
    }

    let radius = 0.22;
    let palette = vec![
        materials.add(Color::srgb(0.22, 0.80, 0.96)),
        materials.add(Color::srgb(0.98, 0.65, 0.24)),
        materials.add(Color::srgb(0.96, 0.40, 0.50)),
        materials.add(Color::srgb(0.36, 0.90, 0.66)),
    ];

    commands.insert_resource(MarbleSpawner {
        timer: Timer::from_seconds(0.07, TimerMode::Repeating),
        rng_state: 0xBEEF_CAFE_1234_5678,
        palette,
        mesh: meshes.add(Circle::new(radius)),
        radius,
    });
}

fn pour_marbles(
    mut commands: Commands,
    time: Res<Time>,
    mut spawner: ResMut<MarbleSpawner>,
    marbles: Query<Entity, (With<Pos>, Without<StaticBody>)>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || marbles.iter().count() >= 180 {
        return;
    }

    let rx = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let ry = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let color_idx =
        (next_unit_f32(&mut spawner.rng_state) * spawner.palette.len() as f32) as usize
            % spawner.palette.len();

    let pos = Vec2::new(-3.6 + rx * 0.8, 5.4 + ry * 0.3);
    let vel = Vec2::new(2.2 + rx * 0.8, -0.5);

    commands.spawn((
        Mesh2d(spawner.mesh.clone()),
        MeshMaterial2d(spawner.palette[color_idx].clone()),
        Transform::from_translation(pos.extend(0.0)),
        ParticleBundle {
            collider: CircleCollider::new(spawner.radius),
            restitution: Restitution(0.45),
            ..ParticleBundle::new_with_pos_and_vel(pos, vel)
        },
    ));
}
#
# fn despawn_fallen_marbles(
#     mut commands: Commands,
#     query: Query<(Entity, &Pos), Without<StaticBody>>,
# ) {
#     for (entity, pos) in &query {
#         if pos.0.y < -15.0 {
#             commands.entity(entity).despawn();
#         }
#     }
# }
```

立刻运行你亲手敲出来的弹珠瀑布：

```bash
cargo run --release --example marble_pour
```

看着四色弹珠在三级挡板之间弹跳分流、顺着挡板边缘圆润的夹紧角滑落、最后铺满整个底部接球盆，物理引擎最迷人的生命力已经在你的编辑器里活过来了！

---

## 第 4 步：碰撞分发流水线小结与 `bevy_newton` 对照

回头看我们刚刚跑通的第 02 章流水线：两条独立的窄相位置路径（双球 `solve_pos_balls` 与圆盒双分支 `solve_pos_static_boxes`）把所有接触统一塞进 `Contacts(Entity, Entity, n)`，最终交由**同一个基于逆质量的 `solve_vel`** 一次性处理完所有弹性反射：

```mermaid
flowchart LR
    Clear["clear_contacts<br/>清空本步接触表"] --> Balls["solve_pos_balls<br/>动态球 vs 动态球<br/>按 w_a / (w_a + w_b) 推开"]
    Clear --> Boxes{"solve_pos_static_boxes<br/>collide_circle_aabb<br/>local_c = circle - box"}
    Boxes -- "dist_sq > 1e-12" --> Ext["外部 clamp 分支<br/>4 边正交 / 4 角径向<br/>d = r - dist"]
    Boxes -- "dist_sq <= 1e-12" --> Int["内部浅轴逃逸分支<br/>比对 dx 与 dy<br/>d = r + min(dx, dy)"]
    Balls & Ext & Int --> CList["Contacts(A, B, n)<br/>update_vel → 统一 solve_vel<br/>(Has&lt;StaticBody&gt; ⇒ w = 0)"]
```

````admonish note title="本章成品代码与对照验证"
- **本章完整可运行工程**：[**`chapters/ch02_static_boxes`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch02_static_boxes)（包含手敲成型的 [`src/lib.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch02_static_boxes/src/lib.rs) 与弹珠瀑布示例 [`examples/marble_pour.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch02_static_boxes/examples/marble_pour.rs)）。
- **自动化手敲重放与穿模救回校验**：在配套仓库 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 根目录运行以下命令，即可从第 00 章一路自动重放至本章末尾，并对静态平台弹性反弹及圆心深层穿模浅轴逃逸执行无头物理断言（或运行带倾斜滑梯挡板的成品演示 `part2_static_boxes`）：

```bash
python3 book/scripts/verify_chapters.py --from 0 --upto 2
cargo run --release --example part2_static_boxes
```

在配套仓库中，本章对应模块为：`src/components.rs`（`StaticBody`、`BoxCollider`、`Mass::STATIC`）、`src/collision.rs`（包含相同的 `clamp` 与 `dx / dy` 浅轴逃逸，外加第 04 章的统一形状分发与第 05 章三行局部旋转实现的倾斜挡板）以及 `src/solver.rs`（统一逆质量位置与速度求解）。
````

---

## 延伸视野：主流物理引擎的刚体原型、形状家族、地板接缝与 CCD

### 1. 动态（Dynamic）、静态（Static）与运动学（Kinematic）刚体的底层统一表

打开 [Unity](https://unity.com/)、[Unreal Engine](https://www.unrealengine.com/)、[Godot](https://godotengine.org/)、[`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/) 或 [`Jolt Physics`](https://github.com/jrouwe/JoltPhysics) 的刚体面板，永远是这三个单选钮。现在你已经看穿了它们在求解器内部的统一数学本质——全靠**逆质量 $w$** 与**速度来源**区分：

| 刚体类型 | 逆质量 $w = 1/m$ | 速度 $\mathbf{v}$ 来源 | 典型游戏对象 | 引擎底层特殊优化 |
| :--- | :--- | :--- | :--- | :--- |
| **动态刚体（Dynamic）** | $w > 0$（有限正质量） | 受重力/外力积分，受碰撞冲量推挤 | 弹珠、木箱、布娃娃、炮弹 | 静止超阈值后归入休眠岛（Sleeping）省算力 |
| **静态刚体（Static）** | $w = 0$（无限等效质量） | 恒为 $\mathbf{0}$，永不积分 | 地面、墙壁、山体地形 | 放进独立的静态空间树（BVH），无需每帧重建 |
| **运动学刚体（Kinematic）** | $w = 0$（无限等效质量） | 由动画或游戏脚本直接给定 $\mathbf{v}_{\text{kin}}(t)$ | 升降电梯、移动火车平台、旋转机关门 | 单向施力“霸王体”：能推着玩家走，玩家绝撞不动它 |

想想一部以 $+2.0\,\text{m/s}$ 匀速上升的电梯托起一口 $500\,\text{kg}$ 大铁箱：引擎只需给电梯设 $w_{\text{elevator}} = 0$（关掉重力，撞击下纹丝不塌），同时每步按脚本速度推进 `pos += vel_kin * dt`！代进我们刚敲的 `solve_vel`，电梯自己的速度修正量为 `0`，而 `pre_normal_vel = (pre_vel_a - pre_vel_b).dot(n)` 会自动把电梯那 $+2.0\,\text{m/s}$ 的速度传给铁箱，稳稳把铁箱托上楼！

### 2. 碰撞体形状动物园与著名的“拼接地板内边卡脚（Ghost Collision）”惨案

商业物理引擎（[`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/) / [`Parry`](https://parry.rs/)、[`Jolt`](https://github.com/jrouwe/JoltPhysics)、[`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX)）按计算开销从轻到重提供六类标准形状：

1. **球体 / 圆形（Sphere / Circle）**：中心 + 半径，旋转不变，全宇宙最快。
2. **胶囊体（Capsule）**：线段外扩半径 $r$（2D 矩形两端拼半圆，3D 圆柱两端拼半球），几乎跟圆一样快且全身无棱角。
3. **矩形盒（AABB / OBB Box）**：中心 + 半宽高（+ 旋转），适合箱子、墙壁、平台。
4. **凸多边形 / 凸包（Convex Hull）**：无凹陷缺口的封闭多边形（常限 $8 \sim 64$ 顶点），用于碎石与车壳。
5. **高度图与静态三角网格（Heightfield & TriMesh / Chain）**：成千上万三角形拼成的大型静态地形（动态刚体严禁挂零厚度空心网格，一旦刺穿分不清内外！）。
6. **有向距离场（Signed Distance Field, SDF）**：返回空间任意点到表面的带符号最近距离（外正内负，梯度即法线）——我们刚敲的 `collide_circle_aabb` 本质上就是求出了**矩形的精确二维 SDF**！

知道了这些形状，就能秒懂横版游戏开发最著名的坑——**拼接地板内边幽灵碰撞（Internal-Edge Ghost Collision）**：

假如你用十块顶面齐平（$y = 1.0000\,\text{m}$）的 `1m × 1m` `StaticBox` 地砖拼成平坦走廊，让一个挂着**矩形碰撞框**的玩家贴地向右滑跑。跑着跑着，玩家每隔几块砖就会在平坦接缝处像踢到隐形门槛一样突然绊脚弹起甚至原地卡死！原因就在我们刚写的浅轴逻辑里：`integrate` 的重力先把玩家往下拉了微不足道的 $0.2\,\text{mm}$，恰逢玩家右下角跨过接缝 $0.05\,\text{mm}$ 进入下一块砖；求解器若先测下一块砖，发现水平重叠 $0.05\,\text{mm} <$ 竖直重叠 $0.2\,\text{mm}$，当场朝玩家小腿拍出一记**水平向左（`-X`）的墙壁法线冲量**！

工业界对付内边幽灵靠两招：

- **角色控制器几乎清一色采用胶囊体（Capsule）或圆底**：圆弧底擦过接缝角点时，`clamp` 算出的径向法线依然笔直朝上（`+Y`），顺滑溜过绝不卡脚；
- **引擎底层内边焊接消除**：[`Box2D`](https://box2d.org/) 用带幽灵邻接顶点的 `b2ChainShape` 屏蔽内边侧向法线，[`Jolt`](https://github.com/jrouwe/JoltPhysics) 提供 `EnhancedInternalEdgeRemoval`，[`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX) 与 [`Rapier`](https://rapier.rs/)（`TriMeshFlags::FIX_INTERNAL_EDGES`）在烘焙网格时预先标记屏蔽平坦内边。平时搭平坦长地面时，优先用一整块长条 `StaticBox` 代替碎砖拼接！

![三种通用刚体类型（动态、静态、运动学）与拼接地板内边幽灵碰撞对比](images/svg/ch02-body-types-and-capsule-seams.svg)

### 3. “子弹穿纸”离散隧穿与连续碰撞检测（CCD）三道防线

我们敲的内部浅轴逃逸能救回“步末圆心落在挡板里”的高速球；但如果一颗 $0.02\,\text{m}$ 的步枪子弹以 $300\,\text{m/s}$ 飞行，60 Hz 单帧步幅高达 $5.0\,\text{m}$——前一帧还在 $0.2\,\text{m}$ 木门前两米，下一帧直接瞬移到门后近三米，前后两帧快照连门边都没碰着！主流引擎用三道防线拦截这种**离散隧穿（Tunneling）**：

1. **墙体厚度 + 高频子步切分（[`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)、[`Avian`](https://github.com/Jondolf/avian)、[`PhysX 5 TGS`](https://github.com/NVIDIA-Omniverse/PhysX)）**：如 Macklin 等人在 [*Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf) 中所论证，下一章把 60 Hz 切成 12 个子步（$h = \frac{1}{720}\,\text{s}$）后，单步位移缩小 12 倍，常规刚体穿模直接绝迹。
2. **预测性接触（Speculative Contacts，[`Box2D v3`](https://box2d.org/posts/2024/02/solver2d/)、[`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX)、[Unity](https://unity.com/)）**：移动前沿速度拉长包围盒，提前生成带正间隙（$C > 0$）的防撞刹车约束，不回滚时间轴、易于多线程并行。
3. **扫掠碰撞时间连续检测（Swept TOI CCD，[`Rapier`](https://rapier.rs/)、[`Jolt`](https://github.com/jrouwe/JoltPhysics)、[`Bullet`](https://github.com/bulletphysics/bullet3)、[`Box2D`](https://box2d.org/) Bullet 模式）**：把本步起点到终点的圆扫掠拉成一根时空胶囊，用保守推进法求出首次相切的精确碰撞时刻 $t^* \in [0, 1]$（Time of Impact），先推到 $t^*$ 反弹再走完剩余时间——滴水不漏但算力昂贵，通常只对勾选 `ccd_enabled` 的高速弹体开启。

---

## 动手实验：亲眼见证下一章的“60 Hz 堆叠压扁危机”

1. **垂直叠一列 10 颗小球，亲眼见证“60 Hz 塔底压扁与抖动”！**
   因为目前我们的 `my_xpbd` 每帧只跑 **1 次** `1/60 s` 的大步长（还没有子步！），先盯紧 `marble_pour` 接球盆最底下那一排弹珠——你会发现它们明显陷进了底板里一截，而且整盆弹珠轻微沸腾颤动。想要看得更触目惊心，可以在 `setup` 里注释掉喷球器，改用 `for i in 0..10` 在底板正上方 `Vec2::new(0.0, -4.3 + i as f32 * 0.85)` 垂直叠起一列 10 颗半径 `0.4 m` 的小球：运行后，上面 9 颗球的重力压下来，**最底下的两三颗球会被活生生挤进灰蓝色底板里并剧烈抽搐坍塌**！
2. **把弹珠上限调到 300 颗再看挤压恶化**：把 `examples/marble_pour.rs` 里的 `marbles.iter().count() >= 180` 改成 `300`，观察压在盆底的弹珠下陷和抽搐是不是更严重了？
3. **测试薄板高速隧穿极限**：把第一块挡板厚度从 `0.45` 改成极薄的 `0.06`，同时在 `pour_marbles` 里把初速度 `vel` 改成猛烈向下砸的 `Vec2::new(1.5, -20.0)`。看看在当前 60 Hz 单步下，有多少颗弹珠直接一步跨过了 `0.06 m` 薄板？

为什么单步 60 Hz 求解器连五六层弹珠都托不稳？为什么把每一帧切碎成 12 个微小子步（Substepping）能同时治好“塔底压扁沸腾”和“薄板高速穿模”两大顽疾？保留好你的 `my_xpbd` 代码，翻开第 03 章，我们亲手给引擎装上子步涡轮增压器！
