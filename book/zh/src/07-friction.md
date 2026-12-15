# 库仑静摩擦与动摩擦求解

<!-- toc -->

打开上一章刚敲好的调试沙盒 `part6_debugging`，用鼠标左键斜着往地面发射一颗圆球，或者把一块木箱扔到那块 `-16°` 的倾斜挡板上，盯住我们新画出来的绿色线框看两秒钟，一个违和的现象立刻暴露无遗：整个物理世界像抹了一层工业润滑油！木箱落在缓坡上像冰壶一样一路滑到底，叠歪的箱塔慢慢横向漂移散架，而圆球内部的**绿色旋转辐条线**更是端端正正地指着水平方向——球只是在地板上“溜冰平移”，压根没有滚起来！

原因很清楚：到第 6 章为止，我们的碰撞求解器只会沿接触法线 $\mathbf{n}$ 把重叠的刚体推开、反弹，却没有任何沿接触切线 $\mathbf{t}$ 抵抗滑移的力。没有切向摩擦力，斜坡就锁不住静止的木块，地面也无法拽住球体底部边缘施加力矩让它滚动。

在 [Johan Helsing](https://johanhelsing.studio/) [原版教程](https://johanhelsing.studio/posts/bevy-xpbd/)的[第 7 篇未完草稿](https://johanhelsing.studio/posts/physics-07-friction)中，他只写了一个“把切向位移无条件清零”的无限摩擦雏形——那会让木块像粘了强力魔术贴一样死死贴在 $89^\circ$ 的悬崖上不掉下来。本章我们将参照 [Matthias Müller 等人（2020）的刚体 XPBD 论文](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)，一步步手敲出真实的**库仑静摩擦与动摩擦求解器**。

### 本章手敲路线图

我们将分 4 步把摩擦力织进现有的引擎管线：
1. **Step 1 — 库仑摩擦锥与 `Friction` 组件**：从微观咬合直觉建立库仑摩擦锥（$|F_t| \le \mu_s F_n$），在 `src/components.rs` 中敲入 `Friction` 组件与材质合成方法 `Friction::combine`；
2. **Step 2 — 位置空间静摩擦：从“魔术贴无限摩擦 v1”迭代到“库仑静摩擦锥 v2”**：新建 `src/friction.rs`，先手敲无条件拉回滑移的 v1 原型并亲眼看到“$85^\circ$ 悬崖吸住木箱”的缺陷，再找回第 1、5 章丢弃的法向冲量 `dl`（升级 `SolvedContact::normal_lambda`），重构出零蠕变的 `solve_static_friction`；
3. **Step 3 — 速度空间动摩擦 `solve_dynamic_friction`（v3）与求解器接入**：解决破锥后“金属坡滑得和冰面一样快”的半成品问题，手敲滑动阻尼冲量接入 `src/solver.rs`，并用真实数字手算 $30^\circ$ 斜坡上的滑块与滚球；
4. **Step 4 — 手敲三坡道对比实验室（`examples/part7_friction.rs`）**：同屏跑通冰面（$\mu = 0.0$）、金属坡（$\mu = 0.25$）与高抓地橡胶坡（$\mu = 0.80$ 双层倾斜堆叠），并为第 8 章的柔性约束埋下伏笔！

![库仑摩擦：光滑冰面、拉丝金属与高摩擦橡胶斜面的滑动对比](images/ch07-coulomb-friction.png)

---

## Step 1：从库仑摩擦锥到手敲 `Friction` 组件（`src/components.rs`）

如果把放大镜贴到两块木板接触的缝隙上，静摩擦与动摩擦的切换其实非常直观：看似平整的木板表面布满了锯齿状微观山峰。静止叠放时，上下表面的山峰嵌进彼此的山谷里互相卡住；一旦外部推力大到把山峰顶起，木板开始贴着峰顶“冲浪”滑行，山峰来不及重新落回山谷咬死，阻力便从较高的静摩擦上限跌落到较低的动摩擦平台。

设接触面之间的法向正压力为 $F_n \ge 0$，中学物理里的库仑干摩擦定律给出了两条清晰的边界：
1. **静摩擦阶段（无相对滑动）**：切向阻力精确抵消外力趋势，上限为 $|F_t| \le \mu_s F_n$；
2. **动摩擦阶段（正在相对滑动）**：表面咬合断裂，产生与相对滑行速度相反的恒定阻力 $|F_t| = \mu_d F_n$（日常材料通常满足 $\mu_s \ge \mu_d$）。

把接触总反力 $\mathbf{F} = F_n \mathbf{n} + F_t \mathbf{t}$ 画在接触点上，允许的合力方向就构成了一个半顶角为 $\arctan \mu_s$ 的扇形锥域——即**库仑摩擦锥（Coulomb Friction Cone）**。XPBD 解静摩擦有两大天然优势：一是在**位置空间**直接把未破锥的接触点钉回原位，彻底根除传统速度阻尼器在斜坡上的“缓慢下滑蠕变（Creep）”；二是法向碰撞刚刚解出的拉格朗日乘子 $\lambda_n$，本身就是现成的正压力标尺！

![库仑摩擦锥与静/动摩擦几何](images/svg/coulomb-friction-cone.svg)

现在打开 `src/components.rs`，敲入 `Friction` 组件（把 `Friction` 加进 `DynamicBody` 与 `StaticBody` 的 `#[require(..., Friction, ...)]` 列表里，使所有刚体默认带上 $\mu_s = 0.5, \mu_d = 0.4$；顺手给上一章 `src/debug.rs` 的 `BodySnapshot` 补上 `pub friction: Friction` 字段，让 `K`/`L` 快照也能记住摩擦系数）：

```rust
/// 库仑静摩擦系数（`μ_s`）与动摩擦系数（`μ_d`）。
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Friction {
    pub static_coeff: f32,
    pub dynamic_coeff: f32,
}

impl Friction {
    /// 无摩擦理想光滑表面（`μ_s = 0`，`μ_d = 0`）。
    pub const ZERO: Self = Self {
        static_coeff: 0.0,
        dynamic_coeff: 0.0,
    };

    #[inline]
    pub const fn new(static_coeff: f32, dynamic_coeff: f32) -> Self {
        Self {
            static_coeff,
            dynamic_coeff,
        }
    }

    /// 将静摩擦与动摩擦设为相同系数（`μ_s = μ_d = mu`）。
    #[inline]
    pub const fn coefficient(mu: f32) -> Self {
        Self {
            static_coeff: mu,
            dynamic_coeff: mu,
        }
    }

    /// 取算术平均值合成一对接触表面的摩擦系数。
    #[inline]
    pub fn combine(a: Self, b: Self) -> Self {
        Self {
            static_coeff: (0.5 * (a.static_coeff + b.static_coeff)).max(0.0),
            dynamic_coeff: (0.5 * (a.dynamic_coeff + b.dynamic_coeff)).max(0.0),
        }
    }
}

impl Default for Friction {
    fn default() -> Self {
        Self {
            static_coeff: 0.5,
            dynamic_coeff: 0.4,
        }
    }
}
```

摩擦力由一对接触表面共同决定，我们在 `Friction::combine(a, b)` 中先采用最简洁的非负算术平均值（本章末尾的“延伸视野”会进一步探讨冰面与橡胶相撞时各主流引擎的进阶合成规则）。

---

## Step 2：手敲位置空间静摩擦 `solve_static_friction`（`src/friction.rs`）

静摩擦发生在子步的位置修正阶段（`solve_positions`）：**法向穿透刚刚推开之后，我们检查这两个接触点在当前子步内沿切线滑移了多远；只要拉回这段滑移所需的冲量还在静摩擦锥以内，就当场把两个接触点拉回对齐！**

### 1. 几何推导：如何算出旋转刚体接触点的真实滑移 $\Delta \mathbf{p}_t$？

对于不旋转的质点，子步位移差就是 $(\mathbf{p}_a - \mathbf{p}_{a,\text{prev}}) - (\mathbf{p}_b - \mathbf{p}_{b,\text{prev}})$。但对于会旋转的刚体，**质心不动绝不等于接触点没滑移**！想象一个悬空原地飞转的车轮落到地板上：车轮中心 $\mathbf{p}_a = \mathbf{p}_{a,\text{prev}}$ 纹丝未动，但车轮底部的橡胶边缘却在狠狠刮擦地板！

怎么知道接触点那颗“橡胶微粒”在当前子步开始时位于哪儿？分两步“倒带”即可：
1. 设当前法向求解后，从刚体 $A$ 质心指向接触点的世界空间力臂为 $\mathbf{r}_a$，当前姿态旋量为 $\mathbf{q}_a$（`Rot`）。先用逆旋转 $\mathbf{q}_a^{-1}$ 把它转回刚体 $A$ 自己的局部坐标系：
   $$\mathbf{r}_{a,\text{local}} = \mathbf{q}_a^{-1} \mathbf{r}_a$$
2. 刚体不会变形，这颗微粒在子步起点的局部坐标同样是 $\mathbf{r}_{a,\text{local}}$！用子步起点的历史位置 $\mathbf{p}_{a,\text{prev}}$（`PrevPos`）和历史旋量 $\mathbf{q}_{a,\text{prev}}$（`PrevRot`）把它重新转回世界空间，就拿到了它在子步起点的世界坐标：
   $$\mathbf{c}_{a,\text{prev}} = \mathbf{p}_{a,\text{prev}} + \mathbf{q}_{a,\text{prev}} \mathbf{r}_{a,\text{local}}, \qquad \mathbf{c}_a = \mathbf{p}_a + \mathbf{r}_a$$

对刚体 $B$ 做同样还原，两接触点在当前子步内的真实相对位移及其切向滑移分量 $\Delta \mathbf{p}_t$ 就是：
$$\Delta \mathbf{p} = (\mathbf{c}_a - \mathbf{c}_{a,\text{prev}}) - (\mathbf{c}_b - \mathbf{c}_{b,\text{prev}}), \qquad \Delta \mathbf{p}_t = \Delta \mathbf{p} - (\Delta \mathbf{p} \cdot \mathbf{n})\,\mathbf{n}$$

![旋转刚体物质点历史位置还原与切向滑移分解](images/svg/ch07-material-point-slip.svg)

若滑移长度 $s = \|\Delta \mathbf{p}_t\| > 10^{-8}\,\text{m}$，令单位滑移切线 $\mathbf{t} = \Delta \mathbf{p}_t / s$。沿切线方向拉动偏心力臂同样会引发转动，因此两物体沿 $\mathbf{t}$ 的广义逆质量分别为：
$$w_{a,t} = m_a^{-1} + I_a^{-1} (\mathbf{r}_a \times \mathbf{t})^2, \qquad w_{b,t} = m_b^{-1} + I_b^{-1} (\mathbf{r}_b \times \mathbf{t})^2$$

要把滑移 $s$ 彻底抹平归零，所需的切向拉格朗日乘子为 $\Delta \lambda_t = \frac{s}{w_{a,t} + w_{b,t}}$。

### 2. 第一版尝试（v1）：像 Johan 原版草稿一样“无条件抹平切向滑移”

先别急着一步到位写复杂判据！新建 `src/friction.rs`（并在 `src/lib.rs` 中导出 `pub mod friction; pub use friction::*;`），我们先把二维辅助函数敲进去，并写出一个仅有十几行核心逻辑的**第一版无限静摩擦原型 `solve_infinite_friction_v1`**——只要检测到切向滑移 $s > 0$，就不问青红皂白把两个接触点拉回对齐：

```rust
use bevy::prelude::*;
use crate::rotation::Rot;

/// 二维标量叉积：`a × b = a_x b_y - a_y b_x`。
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// 刚体在接触力臂 `r = c - p` 处的世界空间速度：`v_c = v + ω r⊥`。
#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

/// 二维刚体沿单位方向 `dir` 的广义逆质量，
/// 计算公式：`w_eff = m⁻¹ + I⁻¹ (r × dir)²`。
#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}

/// 传入位置级静摩擦求解器的单个刚体状态切片。
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyPos {
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

/// 第一版尝试（v1）：无条件把切向滑移拉回零（Johan 原版第 7 篇草稿的“无限摩擦”模型）。
pub fn solve_infinite_friction_v1(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
) {
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);
    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);

    let delta_p = ((body_a.pos + r_a) - prev_contact_a) - ((body_b.pos + r_b) - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return;
    }

    let tangent = delta_p_tangent / slip_len;
    let w_sum = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent)
        + generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    if w_sum <= 1e-12 {
        return;
    }

    // 缺陷：不管法向正压力有多微弱，无条件施加全额拉回位移！
    let impulse = (slip_len / w_sum) * tangent;
    body_a.pos -= body_a.inv_mass * impulse;
    body_b.pos += body_b.inv_mass * impulse;
    if body_a.inv_inertia > 0.0 {
        body_a.rot = body_a.rot.mul(Rot::from_angle(-body_a.inv_inertia * cross_2d(r_a, impulse))).normalize();
    }
    if body_b.inv_inertia > 0.0 {
        body_b.rot = body_b.rot.mul(Rot::from_angle(body_b.inv_inertia * cross_2d(r_b, impulse))).normalize();
    }
}
```

把 `solve_infinite_friction_v1` 挂进 `solve_positions` 跑一下试试：好消息是，$-16^\circ$ 斜挡板上的木箱终于纹丝不动地停住了，平地上的圆球绿色辐条线也欢快地转了起来！**坏消息是**：把斜挡板立到近乎垂直的 **$-85^\circ$ 悬崖**，用鼠标右键把一块木箱贴着崖壁放下——只要木箱擦到崖壁产生哪怕 $0.001\,\text{N}$ 的微弱法向接触，`v1` 就会像涂了强力魔术贴一样**把木箱死死吸在 $85^\circ$ 的峭壁半空中掉不下来**！

### 3. 前后印证与重构（v2）：找回被丢弃的法向冲量 `dl`，升级库仑静摩擦锥

问题出在哪儿？真实的静摩擦上限必须正比于法向正压力 $|F_t| \le \mu_s F_n$！可我们上哪儿找正压力 $F_n$，难道要重新跑一遍碰撞检测吗？

**翻回第 1 章与第 5 章的 `solve_positions` 看看**——其实答案一直躺在我们的代码里，只是之前被随手丢掉了！在解每一个法向接触穿透时，我们早就写过这两行：

```rust
let dl = depth / (w_a + w_b);
let impulse = dl * normal;
```

在前 6 章里，用 `dl * normal` 推开两个重叠刚体之后，局部变量 `dl` 就直接丢弃了。但在 XPBD 中，累计的法向位置拉格朗日乘子 $\lambda_n = \sum \text{dl}$（单位 $\text{kg}\cdot\text{m} = \text{N}\cdot\text{s}^2$）与真实法向支持力满足 $F_n = \lambda_n / \Delta t_{\text{sub}}^2$！将 $|F_t| \le \mu_s F_n$ 两边同乘 $\Delta t_{\text{sub}}^2$，步长平方直接约掉，库仑静摩擦锥判据化简为极简形式：
$$\Delta \lambda_t \le \mu_s \lambda_n$$

一分钱额外计算都不用花！我们先打开 `src/solver.rs`，给第 6 章的 `SolvedContact` 补上保存法向与切向乘子的两个字段（顺手加上 `Serialize, Deserialize` 方便调试器检视）：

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
    pub normal_lambda: f32,   // <-- Ch 07 新增：把之前随手丢弃的法向冲量存下来！
    /// `solve_positions` 阶段施加的切向静摩擦拉格朗日乘子 `λ_t`。
    pub tangent_lambda: f32,  // <-- Ch 07 新增：记录已消耗的静摩擦预算
}
```

接着把 `src/friction.rs` 中的 `v1` 重构为正式版 **`solve_static_friction`（v2）**——注意看，核心改动仅仅是传入静摩擦预算 `max_static_impulse`（即 $\mu_s \lambda_n$）并套上一道 `if` 闸门：

```rust
#[inline]
pub fn solve_static_friction(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    max_static_impulse: f32, // <-- Ch 07 v2 新增：静摩擦锥上限 μ_s * λ_n
) -> f32 {
    if max_static_impulse <= 0.0 {
        return 0.0;
    }

    // 1. 倒带还原当前接触物质点在本次子步起点时的世界空间坐标。
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);

    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let curr_contact_a = body_a.pos + r_a;

    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);
    let curr_contact_b = body_b.pos + r_b;

    // 2. 提取纯切向相对滑移向量 Δp_t
    let delta_p = (curr_contact_a - prev_contact_a) - (curr_contact_b - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return 0.0;
    }

    // 3. 计算沿滑移切线方向的广义逆质量与所需锁死乘子 Δλ_t
    let tangent = delta_p_tangent / slip_len;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return 0.0;
    }

    let delta_lambda_t = slip_len / w_sum;

    // 4. <-- Ch 07 v2 新增：库仑静摩擦锥判据，仅在预算内才在位置空间锁死！
    if delta_lambda_t <= max_static_impulse {
        let impulse = delta_lambda_t * tangent;
        body_a.pos -= body_a.inv_mass * impulse;
        body_b.pos += body_b.inv_mass * impulse;

        if body_a.inv_inertia > 0.0 {
            let dtheta_a = -body_a.inv_inertia * cross_2d(r_a, impulse);
            body_a.rot = body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
        }
        if body_b.inv_inertia > 0.0 {
            let dtheta_b = body_b.inv_inertia * cross_2d(r_b, impulse);
            body_b.rot = body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
        }
        delta_lambda_t
    } else {
        0.0
    }
}
```

### 逐行拆解 `solve_static_friction` 中最容易看晕的四处细节

这段函数是整章的核心，我们把每一处非直觉的写法拆开揉碎：

1. **`body_a.rot.inv().rotate_vec(r_a)` 再接 `body_a.prev_rot.rotate_vec(local_ra)`**：
   假设圆球半径 $0.5\,\text{m}$，在当前子步结束时转到了 $30^\circ$，底部接触地面，世界力臂 `r_a = (0, -0.5)`。如果不转回局部空间，直接拿 `prev_pos + r_a` 当作子步起点，就等于假装圆球在这一步里根本没转过！先乘 `rot.inv()`（$-30^\circ$）算出球体局部点 `local_ra`，再乘子步开始时的角度 `prev_rot`（比如 $28^\circ$），两者的微小角度差 $2^\circ$ 就会精确转化成水平弧长位移 $0.5 \times \Delta\theta$，分毫不差地捕捉到边缘刮擦！
2. **为什么用 `delta_p - delta_p.dot(normal) * normal` 而不是 `normal.perp()`？**
   用 `.perp()` 取垂直切线时，你总得小心翼翼地区分左转 $90^\circ$ 还是右转 $90^\circ$ 的正负号；而用总位移减去它在法线上的投影（格拉姆-施密特正交投影），**算出来的 `delta_p_tangent` 天然指向刚体 $A$ 相对于刚体 $B$ 滑出去的方向**，而且这套向量写法以后搬到 3D 物理引擎里连一个字符都不用改！
3. **为什么 `body_a.pos -= ...` 是减号，`body_b.pos += ...` 是加号？**
   因为 `delta_p = move_a - move_b`，单位向量 `tangent` 指向的是 **$A$ 相对 $B$ 溜走的方向**。要把溜走的 $A$ 拽回来，当然要给 $A$ 施加反向位移 `-impulse`（同时给力臂施加反向扭矩 `-cross_2d(r_a, impulse)`），而对下方的 $B$ 施加作用与反作用力方向的 `+impulse`！每次增量旋转后顺手调一次 `.normalize()`，还能防止长年累月乘法带来的单位圆模长漂移。
4. **最关键的 `else { 0.0 }`——为什么破锥时不截断成 `max_static_impulse`？**

```admonish warning title="为什么冲破静摩擦锥时必须在位置层直接返回 0.0？"
很多新手会顺手写成 `let clamped = delta_lambda_t.min(max_static_impulse)` 在位置层拉一半，接着到 `solve_velocities` 里又跑一遍动摩擦。

算一笔账就会发现这会把摩擦力**翻倍重算**！因为位置层结束后的下一步就是 `update_velocities`：$\mathbf{v} = (\mathbf{p} - \mathbf{p}_{\text{prev}}) / h$。如果你在位置层已经往回拉了 $\mu_s \lambda_n$，导出的滑行速度就已经被扣掉了 $\mu_s \lambda_n / h$ 对应的冲量；紧接着 `solve_velocities` 再按动摩擦扣掉一次 $\mu_d \lambda_n / h$，木块实际承受的摩擦系数就变成了荒唐的 $\mu_s + \mu_d$！

严格遵循 [Müller 等人（2020）](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)的“全或无”分工：**未破锥时在位置层 100% 钉死（零蠕变），一旦破锥进入滑动，位置层立刻放手返回 `0.0`，全权交给 Step 3 的速度层按 $\mu_d$ 施加精确动摩擦**。
```

不过，如果你现在只接上 `v2` 的 `solve_static_friction` 就直接运行场景，会立刻看到一个有趣的“半成品”现象：在 $85^\circ$ 峭壁上，木箱终于不再悬空粘死、干脆利落地脱钩下落了；但在中等摩擦的金属坡（比如坡角 $25^\circ$、$\mu_s = 0.25 < \tan 25^\circ \approx 0.466$）上，**木箱一旦冲破静摩擦锥走了 `else { 0.0 }` 分支，滑下山坡的速度竟然跟 $\mu = 0.0$ 的冰面一模一样快**！

原因不言自明：位置层放手之后，滑动途中的持续动摩擦阻尼还没上岗呢。我们马上进入 Step 3 完成第三版拼图！

---

## Step 3：补齐第三块拼图（v3）——速度空间动摩擦 `solve_dynamic_friction` 与求解器接线

当木块冲破静摩擦阈值在斜坡上滑行、或者圆球带着高速砸上地板时，子步穿过 `update_velocities` 来到 `solve_velocities`。此时我们要用动摩擦系数 $\mu_d$ 对切向滑行速度做阻尼。

### 1. 推导并手敲 `solve_dynamic_friction`

两刚体在接触点处的瞬时切向相对速度为：
$$\mathbf{v}_{\text{rel}} = (\mathbf{v}_a + \omega_a \mathbf{r}_a^\perp) - (\mathbf{v}_b + \omega_b \mathbf{r}_b^\perp), \qquad \mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \mathbf{n})\,\mathbf{n}$$

注意单位换算：位置求解器算出的 $\lambda_n = F_n h^2$ 是位置乘子（$\text{N}\cdot\text{s}^2$），而速度冲量 $j_n = F_n h$ 的单位是 $\text{N}\cdot\text{s}$，所以**法向速度冲量等于 $j_n = \frac{\lambda_n}{h}$**！库仑动摩擦允许的最大速度冲量上限是 $\mu_d \frac{\lambda_n}{h}$，而把当前切向滑行彻底刹停所需的冲量是 $\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}$。摩擦力绝不能把向右滑的箱子反推向左方，因此取两者的较小值：
$$j_t = \min\!\left(\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}, \; \mu_d \frac{\lambda_n}{h}\right)$$

把这段逻辑继续敲进 `src/friction.rs` 下半部分：

```rust
/// 传入速度级动摩擦求解器的单个刚体速度状态切片。
#[derive(Debug, Clone, Copy)]
pub struct FrictionBodyVel {
    pub vel: Vec2,
    pub ang_vel: f32,
    pub inv_mass: f32,
    pub inv_inertia: f32,
}

#[inline]
pub fn solve_dynamic_friction(
    body_a: &mut FrictionBodyVel,
    body_b: &mut FrictionBodyVel,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    dynamic_coeff: f32,
    normal_lambda: f32,
    sub_dt: f32,
) {
    if dynamic_coeff <= 0.0 || normal_lambda <= 0.0 || sub_dt <= 0.0 {
        return;
    }

    let v_rel = contact_velocity(body_a.vel, body_a.ang_vel, r_a)
        - contact_velocity(body_b.vel, body_b.ang_vel, r_b);
    let v_tangent = v_rel - v_rel.dot(normal) * normal;
    let vt_speed = v_tangent.length();
    if vt_speed <= 1e-7 {
        return;
    }

    let tangent = v_tangent / vt_speed;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return;
    }

    let normal_vel_impulse = normal_lambda / sub_dt;
    let max_friction_impulse = dynamic_coeff * normal_vel_impulse;
    let stop_impulse = vt_speed / w_sum;
    let jt = stop_impulse.min(max_friction_impulse);

    let impulse = jt * tangent;
    body_a.vel -= body_a.inv_mass * impulse;
    body_b.vel += body_b.inv_mass * impulse;
    body_a.ang_vel -= body_a.inv_inertia * cross_2d(r_a, impulse);
    body_b.ang_vel += body_b.inv_inertia * cross_2d(r_b, impulse);
}
```

盯住最后两行 `ang_vel` 更新：当一颗原本不转（$\omega_a = 0$）的圆球向右滑过地板时，`r_a = (0, -r)`，`tangent = (1, 0)`，叉积 `cross_2d(r_a, impulse) = r * jt > 0`；于是 `body_a.ang_vel -= ...` 立刻给圆球注入负向（顺时针）角速度！球一边减速一边越转越快，直到 `contact_velocity` 算出的底部边缘滑移速率 `vt_speed` 降为零，圆球顺滑进入纯滚动！

### 2. 把静摩擦与动摩擦接入 `src/solver.rs`

现在打开 `src/solver.rs` 完成最后两处接线：
- **在 `solve_positions` 中**：解完当前接触流形的法向乘子 `point_normal_lambdas`（总和 `total_normal_lambda`）后，我们按法向载荷权重算出接触质心锚点 `weighted_lra` / `weighted_lrb`（这样平放的对称木箱两个底角受力相等时，静摩擦作用在正中心，绝不会歪斜偏转！），调用 `solve_static_friction` 并把每个接触点的 `normal_lambda` 存入 `SolvedContact`：

```rust
            // 在流形的法向载荷加权接触中心施加位置级静摩擦，保持平底堆叠严格左右对称
            if combined_friction.static_coeff > 0.0 && total_normal_lambda > 0.0 {
                let remaining_cone = (combined_friction.static_coeff * total_normal_lambda
                    - total_tangent_lambda)
                    .max(0.0);
                if remaining_cone > 0.0 {
                    let mut weighted_lra = Vec2::ZERO;
                    let mut weighted_lrb = Vec2::ZERO;
                    for (idx, &(lra, lrb, _)) in local_anchors.iter().enumerate() {
                        let w = point_normal_lambdas[idx] / total_normal_lambda;
                        weighted_lra += lra * w;
                        weighted_lrb += lrb * w;
                    }
                    let r_a_now = f_body_a.rot.rotate_vec(weighted_lra);
                    let r_b_now = f_body_b.rot.rotate_vec(weighted_lrb);
                    let applied = solve_static_friction(
                        &mut f_body_a,
                        &mut f_body_b,
                        r_a_now,
                        r_b_now,
                        normal,
                        remaining_cone,
                    );
                    total_tangent_lambda += applied;
                }
            }
```

- **在 `solve_velocities` 中**：遍历 `contacts.0`，先用 `contact.normal_lambda` 和 `combined_friction.dynamic_coeff` 调用 `solve_dynamic_friction` 刹减切向滑速，紧接着再做法向弹性恢复（`Restitution`）。整个子步的两阶段协作流程一目了然：

```mermaid
flowchart TB
    subgraph PosStage["① 位置空间阶段 (integrate -> solve_positions)"]
        direction LR
        A["integrate<br/>存 PrevPos / PrevRot"] --> B["法向求解 λ_n<br/>与力臂 r_a, r_b"]
        B --> D["还原物质点滑移<br/>切向分量 Δp_t"]
        D --> E{"Δλ_t <= μ_s λ_n?"}
        E -- "是" --> F["位置层回拉 Pos/Rot<br/>(零蠕变静摩擦)"]
        E -- "否" --> G["位置层返回 0.0<br/>(避免重复扣减)"]
    end
    subgraph VelStage["② 速度空间阶段 (update_velocities -> solve_velocities)"]
        direction LR
        H["update_velocities<br/>位移转角差导速度"] --> I["求接触点<br/>切向速度 v_t"]
        I --> J["截断动摩擦冲量<br/>min(|v_t|/w_t, μ_d λ_n/h)"]
        J --> K["法向弹性恢复<br/>Restitution"]
    end
    PosStage --> VelStage
```

---

### 手算数值追踪：$30^\circ$ 斜坡上的 $2\,\text{kg}$ 滑块 vs $2\,\text{kg}$ 滚球

把真实数字代进我们刚敲的代码跑一个子步（$h = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}$，$h^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$），亲眼验证代码算出的每一个小数位：

![30° 斜坡上的平底滑块 vs 滚动实心球冲量对比](images/svg/ch07-inclined-ramp-block-vs-ball.svg)

设静态斜坡倾角 $\theta = 30^\circ$（$\sin 30^\circ = 0.5, \cos 30^\circ \approx 0.866025, \tan 30^\circ \approx 0.577350$），外法线 $\mathbf{n} = (-0.5, 0.866025)$，沿坡向下切线 $\mathbf{t}_{\text{down}} = (-0.866025, -0.5)$，重力 $\mathbf{g} = (0, -9.81)\,\text{m/s}^2$：

1. **$2\,\text{kg}$ 平底木块（$w = 0.5\,\text{kg}^{-1}$，从静止释放）**：
   - `integrate` 重力下落 $\Delta \mathbf{p}_{\text{grav}} = (0, -9.81 h^2) = (0, -1.89236 \times 10^{-5})\,\text{m}$；
   - 法向刺入深度 $d = 9.81 \cos 30^\circ h^2 \approx 1.63883 \times 10^{-5}\,\text{m}$，解出法向乘子 $\lambda_n = \frac{d}{0.5} \approx 3.27767 \times 10^{-5}\,\text{kg}\cdot\text{m}$；
   - 沿坡向下切向滑移 $s = 9.81 \sin 30^\circ h^2 \approx 9.46181 \times 10^{-6}\,\text{m}$，完全锁死所需乘子 $\Delta \lambda_t = \frac{s}{0.5} \approx 1.89236 \times 10^{-5}\,\text{kg}\cdot\text{m}$。两者比值 $\frac{\Delta \lambda_t}{\lambda_n} = 0.577350 = \tan 30^\circ$！
   - **当 $\mu_s = 0.7 > \tan 30^\circ$**：预算 $\mu_s \lambda_n \approx 2.29437 \times 10^{-5} \ge \Delta \lambda_t$，`solve_static_friction` 原地拉回，导出速度严格为 `0.000000 m/s`！
   - **当 $\mu_s = \mu_d = 0.3 < \tan 30^\circ$**：位置层破锥返回 `0.0`，`update_velocities` 算出下滑初速 $v_t = s / h = 6.81250 \times 10^{-3}\,\text{m/s}$；随后 `solve_dynamic_friction` 算出法向速度冲量 $j_n = \lambda_n / h \approx 2.35992 \times 10^{-2}\,\text{N}\cdot\text{s}$，截断冲量 $j_t = 0.3 j_n \approx 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$，扣减后速度 $v_{t,\text{after}} = 3.27262 \times 10^{-3}\,\text{m/s}$，对应加速度 $a_{\text{eff}} = v_{t,\text{after}} / h = \mathbf{2.3563\,\text{m/s}^2}$——与牛顿解析解 $g(\sin 30^\circ - 0.3\cos 30^\circ) = 2.3563\,\text{m/s}^2$ 四位小数全等！
2. **换成同质量 $2\,\text{kg}$、半径 $r = 0.5\,\text{m}$ 的实心圆球（放在同一个 $\mu_s = 0.3$ 斜坡上！）**：
   - 圆盘转动惯量 $I = \frac{1}{2} m r^2 = 0.25\,\text{kg}\cdot\text{m}^2$（$I^{-1} = 4.0$），接触力臂叉积 $|\mathbf{r}_1 \times \mathbf{t}_{\text{down}}| = 0.5\,\text{m}$；
   - 切向广义逆质量暴涨 3 倍：$w_t = m^{-1} + I^{-1} r^2 = 0.5 + 4.0 \times 0.25 = \mathbf{1.5\,\text{kg}^{-1}}$！
   - 锁死接触点纯滚动所需乘子骤降为 $\Delta \lambda_{t,\text{roll}} = \frac{s}{1.5} \approx 6.30787 \times 10^{-6}\,\text{kg}\cdot\text{m}$，与 $\lambda_n$ 之比仅为 $\frac{1}{3}\tan 30^\circ \approx \mathbf{0.19245} < 0.3$！于是在木块打滑的同一条金属坡上，圆球底部稳稳锁在静摩擦锥内，以 $\frac{2}{3} g \sin 30^\circ = 3.2700\,\text{m/s}^2$ 欢快地纯滚动下坡！

---

## Step 4：手敲三坡道对比实验室（`examples/part7_friction.rs`）

现在创建 `examples/part7_friction.rs`，并排摆出三条 $-25^\circ$ 倾角（$\tan 25^\circ \approx 0.466$）的平行斜坡，分别赋予 $\mu = 0.0$、$\mu = 0.25$ 与 $\mu = 0.80$：

```rust
    let slope_deg = -25.0f32;
    let rot = Rot::from_degrees(slope_deg);
    let normal = rot.rotate_vec(Vec2::Y);
    let tangent = rot.rotate_vec(Vec2::X);
    let ramp_size = Vec2::new(11.0, 0.5);
    let block_size = Vec2::new(0.95, 0.55);

    // 三条平行测试跑道：(中心 Y 坐标, 摩擦系数 μ, 坡道颜色, 刚体颜色)
    for (center_y, mu, ramp_color, body_color) in lanes {
        let ramp_center = Vec2::new(-0.5, center_y);
        // 1. 生成倾斜静态坡道
        commands.spawn((
            Mesh2d(ramp_mesh.clone()),
            MeshMaterial2d(materials.add(ramp_color)),
            Transform { translation: ramp_center.extend(0.0), rotation: Quat::from(rot), ..default() },
            StaticBoxBuilder::new(ramp_size).pos(ramp_center).rot(rot).restitution(0.0).friction_coeff(mu).build(),
        ));

        // 2. 沿斜坡法线贴面放置测试木块
        let block_pos = ramp_center - tangent * 3.2 + normal * (ramp_size.y * 0.5 + block_size.y * 0.5);
        commands.spawn((
            Mesh2d(block_mesh.clone()),
            MeshMaterial2d(materials.add(body_color)),
            Transform { translation: block_pos.extend(0.0), rotation: Quat::from(rot), ..default() },
            DynamicBoxBuilder::new(block_size).pos(block_pos).rot(rot).restitution(0.0).friction_coeff(mu).build(),
        ));
        // (当 mu >= 0.7 时在木块上方再叠第二层倾斜木箱；否则在前方放一颗测试圆球)
    }
```

运行对比实验：

```bash
cargo run --example part7_friction
```

画面一跑起来，三种物理状态同屏对照清晰无比：
- **顶层冰面坡（$\mu = 0.0$）**：木块与圆球飞速滑落；如果你在 `.add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))` 里挂上调试器，会看到冰面圆球里的绿色辐条线始终水平不转！
- **中层金属坡（$\mu = 0.25 < \tan 25^\circ$）**：木块受动摩擦阻尼缓慢滑下，前方的圆球则被底部切向力矩拧着飞快旋转滚落。
- **底层橡胶坡（$\mu = 0.80 > \tan 25^\circ$）**：静摩擦锥稳稳锁死了**双层倾斜木箱堆**，哪怕挂机十分钟也零蠕变！

### 埋下第 8 章的线索：为什么我们的世界只有“钢铁硬块”，造不出弹簧与吊桥？

回顾第 1 章到第 7 章，我们的物理引擎已经五脏俱全：宽相包围盒、旋转多边形 SAT、单步快照调试器、以及刚跑通的库仑静/动摩擦。但不知道你有没有发现一个奇怪的事实——**我们嘴上说了七章的 XPBD，其实到现在写的全都是传统 PBD（Position-Based Dynamics），名字里最核心的那个字母 “X”（eXtended）还没有出场！**

因为在我们的引擎里，迄今所有碰撞和约束都是**绝对刚性**的钢铁硬块。假如你想在游戏里造一座踩上去会微微下沉晃动的木板吊桥，或者给赛车装一套刚度系数为 $k = 500\,\text{N/m}$ 的胡克弹簧避震器，该怎么办？如果你用老式 PBD 的土办法——“每次只修正位置误差的 `10%`”——只要玩家把显示器帧率从 60 Hz 切到 144 Hz（或者把子步数从 `12` 改成 `24`），原本软绵绵的弹簧瞬间就会硬得像钢筋！

下一章（也是全书的收官之章），我们只需要在第 1、5 章的位置乘子公式里**加上唯一一项物理柔度 $\tilde{\alpha} = \alpha / h^2$**，就能把刚体连杆与胡克弹簧彻底统一进与帧率无关的真正 **XPBD** 方程！

```admonish note title="对照 bevy_newton 仓库完整源码"
- [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 摩擦系数与合成组件：`src/components.rs`（`Friction`）
- 位置级静摩擦与速度级动摩擦：`src/friction.rs`（`solve_static_friction`、`solve_dynamic_friction`）及 `src/solver.rs` 调用处
- 三坡道对比示例：`examples/part7_friction.rs`（运行 `cargo run --example part7_friction`）
```

---

## 延伸视野：主流物理引擎如何处理三维摩擦锥、材质合成、斜坡抗蠕变与滚动阻力？

亲手跑通二维库仑摩擦后，我们来看看 [**`Box2D`**](https://box2d.org/)、[**`Rapier`**](https://rapier.rs/)、[**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics)、[**`PhysX`**](https://github.com/NVIDIA-Omniverse/PhysX) 与 [**`MuJoCo`**](https://mujoco.org/) 在真实游戏与机器人场景中还会遇到哪些进阶摩擦难题。

### 1. 三维圆锥截断 vs 老牌引擎的“四棱摩擦金字塔”
在二维世界里，切线只有一条直线，摩擦锥退化为区间 $[-\mu F_n, +\mu F_n]$。但进入三维仓库地面后，木箱可以朝水平 $360^\circ$ 任意方向打滑，真实库仑定律要求两条正交切线上的合力满足圆锥方程 $\sqrt{F_{t,1}^2 + F_{t,2}^2} \le \mu F_n$。早年的三维引擎（[**Bullet**](https://github.com/bulletphysics/bullet3) 与早期 [**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)）采用**线性互补问题求解器**（LCP，Linear Complementarity Problem——只接受平直线性不等式、算不了平方根圆周的代数求解器），被迫把圆锥近似削成**四棱摩擦金字塔**（在 $\mathbf{t}_1, \mathbf{t}_2$ 上各自独立截断 $|F_{t,1}| \le \mu F_n$ 和 $|F_{t,2}| \le \mu F_n$）。结果当赛车沿 $45^\circ$ 对角线漂移时，正方形顶角上限变成 $\sqrt{2}\,\mu F_n \approx 1.414\,\mu F_n$，**斜着滑居然比正北滑多出 $41\%$ 的抓地力**（各向异性）！现代迭代求解器（[**Jolt**](https://github.com/jrouwe/JoltPhysics)、[**Rapier**](https://rapier.rs/)、[**Avian3D**](https://github.com/Jondolf/avian)）都改用和我们 `solve_dynamic_friction` 完全一致的径向向量模长截断（$\|\mathbf{j}_t\| \le \mu j_n$），彻底恢复了 $360^\circ$ 各向同性。

### 2. 湿冰块滑上橡胶轮胎：四种材质合成规则（Combine Rules）
如果把湿冰块（$\mu = 0.02$）放到高抓地橡胶坡（$\mu = 0.98$）上，算术平均 `(0.02 + 0.98) / 2 = 0.50` 会让冰块粘在坡上不滑！因为现实中冰面薄水膜决定了接触上限，商业引擎提供了两类更聪明的规则：
- **[Box2D](https://box2d.org/) 的几何平均（$\mu = \sqrt{\mu_a \mu_b}$）**：相同材质保持原值（$\sqrt{0.6 \times 0.6} = 0.6$），而一旦任一方是零摩擦冰面（$\mu_a = 0$），$\sqrt{0 \times 0.98} = 0$ 自动变成绝对光滑！
- **[PhysX](https://github.com/NVIDIA-Omniverse/PhysX) / [Unity](https://unity.com/) / [Rapier](https://rapier.rs/) / [Jolt](https://github.com/jrouwe/JoltPhysics) / [Avian](https://github.com/Jondolf/avian) 的四档优先级规则**：允许每块碰撞体指定 `Average`、`Min`（冰面/油污专用，取最滑一方）、`Multiply` 或 `Max`（魔术贴/史莱姆陷阱专用，取最粘一方），冲突时按 `Max > Multiply > Min > Average` 裁决。

### 3. Box2D / Rapier 等纯速度引擎是怎么防斜坡蠕变的？
既然纯速度阻尼会蠕变，为什么 `Box2D`、`Rapier` 和 `Jolt` 这些不在位置空间解静摩擦的速度脉冲引擎也能在斜坡上停稳箱子？靠的是 [Erin Catto](https://box2d.org/publications/) 发明的**持久化接触锚点 + 跨帧热启动切向累积冲量**（Warm-Started Persistent Tangent Impulses）：引擎给接触点打上几何特征身份证（Contact Feature ID），跨帧记住初次接触锚点，把上一帧解出的切向冲量 $\lambda_t$ 直接带入下一帧开头累加并截断 $|\lambda_t + \Delta j_t| \le \mu j_n$——相当于在锚点挂了一根隐形切向硬弹簧顶住重力。代价是需要维护复杂的跨帧特征匹配缓存，而 XPBD 仅凭子步内的 `(Pos, PrevPos)` 就能无状态实现零蠕变锁死。

### 4. 为什么理想刚体球在平地上永远滚不停？滚动摩擦与角阻尼
试想把一颗保龄球水平推上**无限长水平橡胶地板**（$\mu_s = 1.0$）：前一瞬滑行减速并拧起自转，可一旦达到纯滚动 $v = \omega r$，**底部接触点相对地面的瞬时滑速就变成了严格的 $v_t = 0$**！水平面上又没有重力切向分力，库仑摩擦瞬间归零，所有纯刚体引擎（包括默认配置的 `Box2D`、`Rapier`、`PhysX` 和 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)）里的圆球都会匀速滚到世界尽头！现实中球会停，是因为接触斑前端受压大于后端回弹，使法向支持力 $F_n$ 向前偏移了微小距离 $e_{\text{roll}}$，产生对抗转动的**滚动摩阻力矩** $\tau_{\text{roll}} = -e_{\text{roll}} F_n$。工程上通常用两种方式模拟：一是极简的全局**角阻尼 `AngularDamping`**（每步衰减 $\omega \leftarrow \frac{\omega}{1 + c h}$，通过静摩擦顺带刹停平动）；二是 [**MuJoCo**](https://mujoco.org/) / [**Bullet**](https://github.com/bulletphysics/bullet3)（`m_rollingFriction`）的接触滚动摩擦（仅在压紧地面 $\lambda_n > 0$ 时施加反向角冲量，不影响空中飞盘自转）。

---

## 动手实验与练习

1. **实测静摩擦临界角**：
   在 `examples/part7_friction.rs` 中挂上 `NewtonDebugPlugin`，把某条跑道的 `mu` 改为 `0.57735`（对应 $\tan 30^\circ$）。分别将 `slope_deg` 设为 `-29.8` 与 `-30.2`，按 `Space` + `S` 单步观察双层木箱在 $29.8^\circ$ 下的彻底锁死与 $30.2^\circ$ 下的破锥起滑。
2. **伽利略斜坡竞速：冰面滑块 vs 粗糙滚球**：
   并排摆两条 $25^\circ$ 斜坡：一条设 $\mu = 0$ 放滑块，另一条设 $\mu = 0.5$ 放圆球，同时释放。谁先到底？用球心纯滚动加速度 $\frac{2}{3} g \sin 25^\circ$ 与冰面滑块加速度 $g \sin 25^\circ$ 解释胜负。
3. **抗侧推高塔测试**：
   在平地上叠一座 8 层木箱高塔（挂载 `NewtonDebugPlugin`），用**鼠标左键拖拽**从侧面轻轻弹射一颗小球擦撞第 4 层木箱。对比 `Friction::ZERO` 与 `Friction::new(0.7, 0.5)` 下高塔的反应：观察库仑剪切力如何让上层木箱跟着下层一起微小平移再停稳，而不是像涂油积木一样原地散架。
