# 库仑静摩擦与动摩擦求解

<!-- toc -->

把前几章做出来的刚体放进场景里跑上一会儿，你会发现整个世界像涂了一层工业润滑油：叠好的木箱只要稍微歪一点，就会慢悠悠地向两侧横向漂移，直到整座塔散架；把方块轻轻放在仅有 $5^\circ$ 倾角的斜坡上，它会像冰壶一样一路滑到底，根本停不下来；更别提圆球了——斜着砸向地面后，它只会傻乎乎地贴地平移（Gliding），球体本身纹丝不转。

缺少摩擦力，刚体之间就只有沿接触法线 $\mathbf{n}$ 的“推斥”与“反弹”，而没有沿接触切线 $\mathbf{t}$ 的“咬合”与“阻尼”。没有切向力，地面就无法对圆球边缘施加力矩让它滚动起来，斜坡也无法锁住静止的物块。

![库仑摩擦：光滑冰面、拉丝金属与高摩擦橡胶斜面的滑动对比](images/ch07-coulomb-friction.png)

在 Johan Helsing 原版 `bevy_xpbd` 教程的第 7 篇草稿中，他只来得及写下一个“无限摩擦（Infinite Friction）”的雏形——把接触点之间的切向相对位移强行清零——文章便戛然而止。无限摩擦虽然实现只需五六行代码，但物理表现却像在所有物体表面贴满了强力魔术贴：哪怕斜坡竖到 $89^\circ$，木块也会死死粘在坡面上不往下掉。

真实世界的表面遵循**库仑摩擦定律（Coulomb's Law of Friction）**：切向摩擦力存在一个由法向正压力决定的上限。本章我们将按照 Matthias Müller 等人在 2020 年论文 *Detailed Rigid Body Simulation with Extended Position Based Dynamics* 中提出的刚体摩擦框架，在 `bevy_newton` 中实现完整的**位置级静摩擦（Static Friction）**与**速度级动摩擦（Dynamic Friction）**。

---

## 为什么“无限摩擦”不够用？从库仑摩擦锥说起

先回顾中学物理里最熟悉的两条经验规律。假设木块压在桌面上，接触面之间的法向正压力大小为 $F_n$：

1. **静摩擦阶段（无相对滑动）**：只要外力试图拉动物块的切向力不超过最大静摩擦力 $\mu_s F_n$，接触面之间的微观凸起就会互相咬死，切向摩擦力精确抵消外力，相对位移严格为零：
   $$|F_t| \le \mu_s F_n$$
2. **动摩擦阶段（发生相对滑动）**：一旦外力冲破阈值 $\mu_s F_n$，表面咬合断裂，物块开始滑动。此时接触面提供与相对滑动速度方向相反的动摩擦力，大小恒为：
   $$|F_t| = \mu_d F_n$$

日常材料通常满足 $\mu_s \ge \mu_d$——把重箱子从静止推起来所需的那一下猛劲，往往比推起来之后维持匀速滑动的力更大。如果把三维或二维接触力向量 $\mathbf{F} = F_n \mathbf{n} + F_t \mathbf{t}$ 画在接触点上，允许的合力方向恰好构成一个半顶角为 $\arctan \mu_s$ 的锥体，也就是物理引擎中常说的**库仑摩擦锥（Coulomb Friction Cone）**。

![库仑摩擦锥与静/动摩擦几何](images/svg/coulomb-friction-cone.svg)

如果把放大镜贴到两块木板接触的缝隙上，静摩擦与动摩擦的切换其实非常直观：看似平整的木板表面布满了肉眼看不见的锯齿状微观山峰。静止叠放时，上下两面的小山峰嵌进彼此的山谷里互相卡死——外力推不动它，不是因为有个神秘的主动力在往回拉，而是山峰在发生微小弹性形变抵抗剪切；一旦推力大到把山峰尖端掰断或顶起，上层木板开始贴着山峰顶部“冲浪”滑行，山峰来不及重新落入山谷咬死，阻力自然就从较高的静摩擦峰值 $\mu_s F_n$ 跌落到了较低的动摩擦平台 $\mu_d F_n$。

在传统的基于力（Force-based）求解器里，静摩擦是个臭名昭著的硬骨头：如果只用速度阻尼去迎合静摩擦，斜坡上的木块永远要靠“先往下滑出一点速度、才能换来一点阻力”，挂在坡上几分钟后就会肉眼可见地往下“蠕变（Creep）”。而 XPBD 直接在**位置空间**操作约束，天然拥有把接触点直接钉死在原地的能力——而且法向碰撞求解刚刚算出来的拉格朗日乘子 $\lambda_n$，本身就是现成的正压力标尺！

### 从二维线段到三维圆锥：圆锥截断 vs 四棱摩擦金字塔

在我们的二维世界（`bevy_newton` 与 `Box2D`）里，接触面的切线方向只有沿着坡面“向左”或“向右”一条直线，因此摩擦锥的横截面退化成了一条简单的一维线段：$F_t \in [-\mu F_n, +\mu F_n]$。

但当你以后迈入三维物理引擎（想象一只木箱在水平的仓库水泥地上滑行），切平面变成了整张二维水平面（由两条互相垂直的切线轴 $\mathbf{t}_1, \mathbf{t}_2$ 张成），木箱可以朝 $360^\circ$ 任意方向打滑！此时真正的库仑摩擦定律要求两个切向分力的**平方和开根号**不超过阈值：
$$\sqrt{F_{t,1}^2 + F_{t,2}^2} \le \mu F_n$$

这个二次根号画出来是一个正圆（连同法向轴 $F_n$ 一起构成真正的**圆锥**）。早年的三维引擎（如经典的 **Bullet** 与早期 **PhysX**）内部采用的是**线性互补问题求解器（LCP，Linear Complementarity Problem）**——所谓“线性”，通俗讲就是求解器只认平直的切面不等式，处理不了带平方根的弯曲圆周。为了硬塞进线性方程组，工程师们想出了一个折中办法：把圆锥削成**四棱摩擦金字塔（4-Sided Friction Pyramid）**，也就是沿着 $\mathbf{t}_1$ 和 $\mathbf{t}_2$ 两个方向各自独立截断 $|F_{t,1}| \le \mu F_n$ 与 $|F_{t,2}| \le \mu F_n$。

这会带来一个老玩家可能遇到过的搞笑物理怪象：当木箱或赛车沿着与坐标轴成 $45^\circ$ 斜对角漂移时，正方形四个角的允许合力上限变成了 $\sqrt{(\mu F_n)^2 + (\mu F_n)^2} = \sqrt{2}\,\mu F_n \approx 1.414\,\mu F_n$——**斜着滑居然比正北、正东滑多出了 $41\%$ 的摩擦力（各向异性，Anisotropy）**！而在现代逐对迭代求解器（如 **Jolt Physics**、**Rapier**、**Box2D v3** 以及三维 XPBD / **Avian3D**）中，我们直接在每次迭代里沿真实滑移方向做向量模长径向截断（$\|\mathbf{j}_t\| \le \mu j_n$），只多花一次平方根运算，就彻底保住了 $360^\circ$ 各向同性的真实圆锥手感。

---

## 表面摩擦系数建模与组合策略

在动手推导公式前，我们先看 `src/components.rs` 中表示材质摩擦属性的 `Friction` 组件：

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
```

摩擦力不是单个物体的固有属性，而是**一对接触表面**共同决定的相互作用。当一个摩擦系数为 `a` 的物体碰上摩擦系数为 `b` 的地板时，`bevy_newton` 通过 `Friction::combine(a, b)` 取两者的算术平均值（并截断为非负数）。默认情况下，`DynamicBody` 和 `StaticBody` 通过 Bevy 0.20 的 `#[require(..., Friction, ...)]` 自动挂载 `Friction::default()`（即 $\mu_s = 0.5, \mu_d = 0.4$）。

### 湿冰块滑上赛车轮胎该取平均吗？主流引擎的材质合成规则

停下来想一个极端场景：假如游戏里有一块表面融化打滑的湿冰块（$\mu_{\text{ice}} = 0.02$），掉到了高抓地力的橡胶赛道（$\mu_{\text{rubber}} = 0.98$）上。如果死板地按算术平均 `(0.02 + 0.98) / 2 = 0.50` 计算，这块湿冰居然能在 $26^\circ$ 的橡胶斜坡上像干木头一样稳稳刹住！这显然违背常识——现实中冰面那层薄水膜会彻底隔开橡胶凸起，接触面的抓地力取决于**最滑的那一方**。

为了兼顾普通材质与冰面、粘液等特殊关卡机关，商业物理引擎普遍采用以下两类合成策略：

1. **Box2D 的几何平均数技巧（$\mu = \sqrt{\mu_a \mu_b}$）**：
   Erin Catto 在 **Box2D** 中默认把两个摩擦系数相乘再开方。妙处在于：当两个相同木块相撞时，$\sqrt{0.6 \times 0.6} = 0.6$ 保持原值不变；而一旦其中一方是理想冰面（$\mu_a = 0$），不管另一方橡胶摩擦系数设得多高，$\sqrt{0 \times 0.98} = 0$ 都会自动让接触面变成绝对光滑，完全不需要额外写特殊分支！
2. **PhysX / Unity / Rapier / Jolt / Avian 的四档优先级合成模式（Combine Rule）**：
   在 **NVIDIA PhysX**、Unity 的 `PhysicsMaterialCombine` 以及 **Rapier** 的 `CoefficientCombineRule` 中，每块材质除了存数值外，还可以单独指定一条合成枚举规则（当两物体规则不同时，按 `Max > Multiply > Min > Average` 的优先级胜出）：
   - `Average`（$\frac{\mu_a + \mu_b}{2}$）：默认档，适合木头、砖石、金属等常规道具之间的过渡；
   - `Min`（$\min(\mu_a, \mu_b)$）：专为冰面、油污涂层设计——只要给冰块绑上 `Min`，任何踩上冰面的靴子都会强制降为冰面摩擦；
   - `Multiply`（$\mu_a \cdot \mu_b$）：适合按比例削弱抓地力的潮湿路面；
   - `Max`（$\max(\mu_a, \mu_b)$）：专为游戏里的魔术贴、史莱姆粘液陷阱或攀岩吸盘靴设计，碰上谁都能强行粘住。

如果你在自己的游戏里做冰雪关卡，只需把 `Friction::combine` 里的 `0.5 * (a + b)` 改成 `a.min(b)` 或 `(a * b).sqrt()`，立刻就能获得纯正的溜冰手感。

---

## 第一阶段：位置空间中的静摩擦推导（`solve_positions`）

静摩擦的目标非常明确：**在当前子步（Substep）内，如果两个接触点沿切线方向发生了微小错动，只要拉回它们所需的切向冲量还在静摩擦锥以内，就把这段切向错动彻底抹平。**

### 1. 还原旋转刚体接触点的真实切向位移 $\Delta \mathbf{p}_t$

如果是没有旋转的质点，计算子步内的相对位移只需 $(\mathbf{p}_a - \mathbf{p}_{a,\text{prev}}) - (\mathbf{p}_b - \mathbf{p}_{b,\text{prev}})$。但对于会旋转的二维刚体，**质心不动绝不代表接触点不动**！想象一个悬空原地高速自转的车轮突然落到地面上：车轮质心没有水平位移，但车轮底部的边缘正在疯狂刮擦地面。

因此，我们必须追踪**接触点处的物质点（Material Point）在当前子步开始时位于世界坐标系的哪个位置**。

设窄相碰撞检测给出的世界空间接触点满足：
$$\mathbf{c}_a = \mathbf{p}_a + \mathbf{r}_a, \qquad \mathbf{c}_b = \mathbf{p}_b + \mathbf{r}_b$$
其中 $\mathbf{r}_a, \mathbf{r}_b$ 是当前时刻从各自质心指向接触点的力臂向量，而当前姿态旋量为 $\mathbf{q}_a, \mathbf{q}_b$（即 `Rot { cos, sin }`）。

先把世界空间力臂 $\mathbf{r}_a$ 逆旋转回刚体 $A$ 自身的局部坐标系：
$$\mathbf{r}_{a,\text{local}} = \mathbf{q}_a^{-1} \mathbf{r}_a$$
刚体本身的形状不会变形，因此在这一个子步开始时，同一个物质点在局部坐标系下依然是 $\mathbf{r}_{a,\text{local}}$。用子步开始时的历史位置 $\mathbf{p}_{a,\text{prev}}$（`PrevPos`）和历史朝向 $\mathbf{q}_{a,\text{prev}}$（`PrevRot`）把它变换回世界空间，就得到了该接触点在子步起点的世界坐标：
$$\mathbf{c}_{a,\text{prev}} = \mathbf{p}_{a,\text{prev}} + \mathbf{q}_{a,\text{prev}} \mathbf{r}_{a,\text{local}}$$
对刚体 $B$ 做完全相同的还原：
$$\mathbf{r}_{b,\text{local}} = \mathbf{q}_b^{-1} \mathbf{r}_b, \qquad \mathbf{c}_{b,\text{prev}} = \mathbf{p}_{b,\text{prev}} + \mathbf{q}_{b,\text{prev}} \mathbf{r}_{b,\text{local}}$$

于是，在当前子步中，刚体 $A$ 相对于刚体 $B$ 在接触点处的真实总位移为：
$$\Delta \mathbf{p} = (\mathbf{c}_a - \mathbf{c}_{a,\text{prev}}) - (\mathbf{c}_b - \mathbf{c}_{b,\text{prev}})$$

减去沿接触法线 $\mathbf{n}$ 的分量，剩下的就是纯粹沿接触面滑移的**切向相对位移** $\Delta \mathbf{p}_t$：
$$\Delta \mathbf{p}_t = \Delta \mathbf{p} - (\Delta \mathbf{p} \cdot \mathbf{n})\,\mathbf{n}$$

记滑移距离为 $s = \|\Delta \mathbf{p}_t\|$。如果 $s \le 10^{-8}\,\text{m}$，说明没有发生切向滑移，直接跳过；否则定义单位切向滑移方向：
$$\mathbf{t} = \frac{\Delta \mathbf{p}_t}{\|\Delta \mathbf{p}_t\|}$$

![旋转刚体物质点历史位置还原与切向滑移分解](images/svg/ch07-material-point-slip.svg)

### 2. 切向广义逆质量与静摩擦锥判据

和第 5 章沿法线 $\mathbf{n}$ 施加位置冲量一模一样，现在我们要沿单位切线 $\mathbf{t}$ 施加强度为 $\Delta \lambda_t$ 的反向修正冲量，把这段滑移 $s$ 拉回零。由于力作用在偏离质心的力臂 $\mathbf{r}_a, \mathbf{r}_b$ 上，拉动接触点不仅会改变质心位置，还会扭转刚体朝向。两物体沿切线方向 $\mathbf{t}$ 的**广义逆质量（Generalized Inverse Mass）**分别为：
$$w_{a,t} = m_a^{-1} + I_a^{-1} (\mathbf{r}_a \times \mathbf{t})^2, \qquad w_{b,t} = m_b^{-1} + I_b^{-1} (\mathbf{r}_b \times \mathbf{t})^2$$
其中二维标量叉积定义为 $\mathbf{r} \times \mathbf{t} = r_x t_y - r_y t_x$。

要将滑移量 $s = \|\Delta \mathbf{p}_t\|$ 完全归零（柔度 $\alpha = 0$，即刚性静摩擦锁死），所需的切向拉格朗日乘子增量为：
$$\Delta \lambda_t = \frac{\|\Delta \mathbf{p}_t\|}{w_{a,t} + w_{b,t}}$$

现在到了最关键的一步：**接触面撑得住这么大的切向拉回冲量吗？**

在 XPBD 中，拉格朗日乘子 $\lambda$ 与真实约束力 $F$ 的换算关系是 $F = \lambda / \Delta t_{\text{sub}}^2$。在同一子步的法向穿透修正中，求解器已经算出了法向拉格朗日乘子 $\lambda_n \ge 0$（对应法向正压力 $F_n = \lambda_n / \Delta t_{\text{sub}}^2$）。把库仑静摩擦定律 $|F_t| \le \mu_s F_n$ 两边同时乘以 $\Delta t_{\text{sub}}^2$，时间步长的平方直接约掉：
$$\Delta \lambda_t \le \mu_s \lambda_n$$

看到这个式子有多干净了吗？连 $\Delta t_{\text{sub}}$ 都不需要出现！法向位置乘子 $\lambda_n$ 与切向位置乘子 $\Delta \lambda_t$ 量纲完全一致（均为 $\text{kg}\cdot\text{m}$），直接比较即可：

- **若 $\Delta \lambda_t \le \mu_s \lambda_n$（处于静摩擦锥内）**：静摩擦锁死生效！令位置冲量向量 $\mathbf{P}_t = \Delta \lambda_t \mathbf{t}$，同时修正两刚体的位置与旋转角：
  $$\mathbf{p}_a \leftarrow \mathbf{p}_a - m_a^{-1} \mathbf{P}_t, \qquad \mathbf{p}_b \leftarrow \mathbf{p}_b + m_b^{-1} \mathbf{P}_t$$
  $$\theta_a \leftarrow \theta_a - I_a^{-1} (\mathbf{r}_a \times \mathbf{P}_t), \qquad \theta_b \leftarrow \theta_b + I_b^{-1} (\mathbf{r}_b \times \mathbf{P}_t)$$
- **若 $\Delta \lambda_t > \mu_s \lambda_n$（冲破静摩擦锥）**：静摩擦断裂，**位置阶段不做任何切向修正**（返回 `0.0`），把滑动交给稍后的速度求解阶段（`solve_velocities`）按动摩擦系数 $\mu_d$ 处理！

```admonish warning title="为什么冲破静摩擦锥时不在位置阶段截断（Clamp），而是直接返回 0？"
初学者写 XPBD 摩擦时最容易踩的一个坑，是在 `solve_positions` 里写成 `let clamped = delta_lambda_t.min(mu_s * lambda_n)`，然后接着在 `solve_velocities` 里又跑一遍动摩擦。

仔细算一笔账就会发现这会把摩擦力**重复计算两遍**！因为 XPBD 在位置求解之后会立刻执行 `update_velocities`：$\mathbf{v} = (\mathbf{p} - \mathbf{p}_{\text{prev}}) / \Delta t_{\text{sub}}$。如果你在位置阶段已经施加了 $\mu_s \lambda_n$ 的位移回拉，导出速度时切向速度就已经被扣掉了 $\mu_s \lambda_n / \Delta t_{\text{sub}}$ 对应的冲量；紧接着 `solve_velocities` 再扣掉一次 $\mu_d \lambda_n / \Delta t_{\text{sub}}$，物体实际承受的摩擦系数就变成了 $\mu_s + \mu_d$！

遵循 Müller 等人（2020）的分工原则：**未破锥时在位置层 100% 锁死（消灭斜坡蠕变），破锥后位置层完全放行、交由速度层精确施加 $\mu_d$ 动摩擦冲量**，静摩擦与动摩擦职责分明，绝不重算。
```

---

## 第二阶段：速度空间中的动摩擦推导（`solve_velocities`）

当物块冲破静摩擦阈值、或者原本就带着高速贴着地面滑行时，子步进入 `update_velocities` 之后的 `solve_velocities` 阶段。此时我们需要用动摩擦系数 $\mu_d$ 对接触点的切向相对滑行速度施加阻力冲量。

首先，根据线速度 $\mathbf{v}$ 和角速度 $\omega$ 计算两个刚体在接触点处的瞬时速度（利用二维正交向量 $\mathbf{r}^\perp = (-r_y, r_x)$）：
$$\mathbf{v}_{c,a} = \mathbf{v}_a + \omega_a \mathbf{r}_a^\perp, \qquad \mathbf{v}_{c,b} = \mathbf{v}_b + \omega_b \mathbf{r}_b^\perp$$

求相对速度并剔除法向分量，得到切向相对滑行速度 $\mathbf{v}_t$：
$$\mathbf{v}_{\text{rel}} = \mathbf{v}_{c,a} - \mathbf{v}_{c,b}, \qquad \mathbf{v}_t = \mathbf{v}_{\text{rel}} - (\mathbf{v}_{\text{rel}} \cdot \mathbf{n})\,\mathbf{n}$$

若滑行速率 $v_t = \|\mathbf{v}_t\| \le 10^{-7}\,\text{m/s}$（例如刚刚已经被位置级静摩擦锁死了），则无需任何操作。否则取切向速度单位向量 $\mathbf{t}_v = \mathbf{v}_t / v_t$，重新计算沿 $\mathbf{t}_v$ 的广义逆质量之和 $w_{\Sigma} = w_{a,t} + w_{b,t}$。

接下来要把位置空间的法向乘子 $\lambda_n$ 换算到速度冲量空间：
- 位置乘子与力的关系是 $\lambda_n = F_n \Delta t_{\text{sub}}^2$；
- 速度冲量（单位 $\text{N}\cdot\text{s}$）与力的关系是 $j_n = F_n \Delta t_{\text{sub}}$；
- 因此，法向速度冲量正是 $j_n = \frac{\lambda_n}{\Delta t_{\text{sub}}}$！

根据库仑动摩擦定律，当前子步允许的最大动摩擦速度冲量为：
$$j_{t,\max} = \mu_d \, j_n = \mu_d \frac{\lambda_n}{\Delta t_{\text{sub}}}$$

与此同时，彻底刹停当前切向相对滑动所需的冲量上限为：
$$j_{t,\text{stop}} = \frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}$$

摩擦力只能消耗动能、阻碍相对运动，**绝不能把正在向右滑的木块反向推向左方**！因此实际施加的动摩擦冲量大小必须取两者的较小值：
$$j_t = \min\!\left(\frac{\|\mathbf{v}_t\|}{w_{a,t} + w_{b,t}}, \; \mu_d \frac{\lambda_n}{\Delta t_{\text{sub}}}\right)$$

最后，将反向速度冲量 $-j_t \mathbf{t}_v$ 与 $+j_t \mathbf{t}_v$ 分别作用到刚体 $A$ 和 $B$ 的线速度与角速度上：
$$\mathbf{v}_a \leftarrow \mathbf{v}_a - m_a^{-1} (j_t \mathbf{t}_v), \qquad \mathbf{v}_b \leftarrow \mathbf{v}_b + m_b^{-1} (j_t \mathbf{t}_v)$$
$$\omega_a \leftarrow \omega_a - I_a^{-1} (\mathbf{r}_a \times j_t \mathbf{t}_v), \qquad \omega_b \leftarrow \omega_b + I_b^{-1} (\mathbf{r}_b \times j_t \mathbf{t}_v)$$

注意最后两行角速度更新：当一个不转的圆球贴着粗糙地板滑行时，$\mathbf{r}_a \times \mathbf{t}_v \neq 0$，动摩擦冲量在刹慢球心平移速度的同时，持续向球体注入角速度 $\omega_a$，直到边缘线速度与球心速度匹配（$\mathbf{v}_t = \mathbf{0}$），圆球自然过渡为纯滚动！

我们可以用一张流程图串起单个子步内法向求解、位置级静摩擦与速度级动摩擦的完整协作关系：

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

### 横向对比：Box2D / Rapier 等速度脉冲引擎是怎么防斜坡蠕变的？

读到这里，爱动脑筋的读者可能会冒出一个疑问：**“既然在速度层做阻尼会有残余蠕变，那像 `Box2D`、`Rapier`、`Jolt Physics` 这些纯粹在速度空间解冲量的主流引擎，为什么也能让木箱稳稳停在斜坡上？”**

它们靠的是一套叫作**持久化接触锚点与跨帧累积切向冲量（Warm-Started Persistent Tangent Impulses）**的精巧机制：
- 如果速度求解器每帧都把切向冲量从零算起，那确实挡不住极微小的数值下滑；
- 但 `Box2D` 与 `Rapier` 会给每个接触点分配唯一的几何特征身份证（Contact Feature ID，例如“木箱 A 的第 2 号底角贴在斜坡 B 的第 1 号顶边上”），跨帧记住第一次接触时的局部锚点，并把上一帧算出来的切向静摩擦冲量 $\lambda_t$ **直接继承到下一帧开头（热启动 Warm Starting）**，在迭代中对**跨帧总累积冲量**做截断：$|\lambda_t + \Delta j_t| \le \mu j_n$。
- 直观理解，这就像在初始接触点挂了一根极硬的隐形切向小弹簧，每一帧还没等重力把木箱拉动，上一帧存下来的反推冲量就已经提前顶住了下滑趋势；只有当累积拉力冲破 $\mu j_n$ 时，锚点才会像崩断卡扣一样滑向新位置。

对比之下就能看清两条技术路线的取舍：`Box2D` / `Rapier` 需要维护一套复杂的跨帧接触特征匹配缓存（Feature Cache），换取在较大步长下也能稳住静止堆叠；而 XPBD 借助每个子步自带的 `(Pos, PrevPos)` 历史锚点，**不需要任何跨帧接触 ID 缓存**，仅凭单个子步的位置回拉就能做到零蠕变锁死，代码量只有前者的零头。

---

## 手算数值演练：$30^\circ$ 斜坡上的 $2\,\text{kg}$ 物块与圆球

光看符号容易飘，我们拿真实数字从头到尾算一个子步，看看公式是如何自动还原中学物理斜坡临界角 $\tan \theta$，又是如何让圆球滚起来的。

![30° 斜坡上的平底滑块 vs 滚动实心球冲量对比](images/svg/ch07-inclined-ramp-block-vs-ball.svg)

### 场景参数设定

- 静态斜坡倾角 $\theta = 30^\circ$（向右上方倾斜），取 $\sin 30^\circ = 0.5$，$\cos 30^\circ \approx 0.866025$，$\tan 30^\circ \approx 0.577350$。
  - 斜坡外法线方向：$\mathbf{n} = (-\sin 30^\circ, \cos 30^\circ) = (-0.5, 0.866025)$；
  - 沿斜面向下的切线方向：$\mathbf{t}_{\text{down}} = (-\cos 30^\circ, -\sin 30^\circ) = (-0.866025, -0.5)$。
- 重力加速度 $\mathbf{g} = (0, -9.81)\,\text{m/s}^2$。
- 固定主步长 $\Delta t = 1/60\,\text{s}$，子步数 $N = 12$，因此单个子步时长：
  $$h = \Delta t_{\text{sub}} = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}, \qquad h^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$$
- 斜坡为 `StaticBody`（$m_{\text{ramp}}^{-1} = 0, I_{\text{ramp}}^{-1} = 0$）。

### 情形 A：$2\,\text{kg}$ 方块在斜坡上的静止锁死 vs 加速下滑

将一个质量 $m = 2\,\text{kg}$（逆质量 $w = 0.5\,\text{kg}^{-1}$）的平底木块从静止（$\mathbf{v} = \mathbf{0}, \omega = 0$）轻放在斜坡上（为聚焦平移与摩擦锥核心算术，先考察平贴坡面、无翻转力矩时的单接触等效质心约束）：

1. **重力预测步（`integrate`）**：
   从静止出发经过一个子步 $h$，重力使木块产生竖直向下的位移：
   $$\Delta \mathbf{p}_{\text{grav}} = \mathbf{g} h^2 = (0,\; -9.81 \times 1.92901 \times 10^{-6}) = (0,\; -1.89236 \times 10^{-5})\,\text{m}$$

2. **法向穿透求解（`solve_positions` 法向步）**：
   将重力位移投影到斜坡法线 $\mathbf{n}$ 上，木块刺入斜坡的深度为：
   $$d = -\Delta \mathbf{p}_{\text{grav}} \cdot \mathbf{n} = 9.81 \cos 30^\circ \, h^2 = 9.81 \times 0.866025 \times 1.92901 \times 10^{-6} \approx 1.63883 \times 10^{-5}\,\text{m}$$
   斜坡不动（$w_{\text{ramp}} = 0$），法向拉格朗日乘子为：
   $$\lambda_n = \frac{d}{w} = \frac{1.63883 \times 10^{-5}}{0.5} \approx 3.27767 \times 10^{-5}\,\text{kg}\cdot\text{m}$$
   法向修正将木块沿 $\mathbf{n}$ 推回坡面，消除穿透。

3. **切向滑移量与完全锁死所需乘子**：
   重力位移在沿坡向下方向 $\mathbf{t}_{\text{down}}$ 上的投影滑移量为：
   $$\|\Delta \mathbf{p}_t\| = \Delta \mathbf{p}_{\text{grav}} \cdot \mathbf{t}_{\text{down}} = 9.81 \sin 30^\circ \, h^2 = 9.81 \times 0.5 \times 1.92901 \times 10^{-6} \approx 9.46181 \times 10^{-6}\,\text{m}$$
   若要把这段下滑位移完全拉回原地，所需的切向乘子为：
   $$\Delta \lambda_t = \frac{\|\Delta \mathbf{p}_t\|}{w} = \frac{9.46181 \times 10^{-6}}{0.5} \approx 1.89236 \times 10^{-5}\,\text{kg}\cdot\text{m}$$
   算一下它和法向乘子 $\lambda_n$ 的比值：
   $$\frac{\Delta \lambda_t}{\lambda_n} = \frac{1.89236 \times 10^{-5}}{3.27767 \times 10^{-5}} = 0.577350 = \tan 30^\circ$$
   分毫不差，正好等于斜面倾角的正切值！

4. **对比两种摩擦系数**：
   - **高摩擦橡胶坡面（$\mu_s = 0.7 > \tan 30^\circ \approx 0.5774$）**：
     静摩擦锥上限为 $\mu_s \lambda_n = 0.7 \times 3.27767 \times 10^{-5} \approx 2.29437 \times 10^{-5}\,\text{kg}\cdot\text{m}$。
     由于 $\Delta \lambda_t = 1.89236 \times 10^{-5} \le 2.29437 \times 10^{-5}$，判据通过！`solve_static_friction` 沿坡向上回拉 $w \Delta \lambda_t = 9.46181 \times 10^{-6}\,\text{m}$，木块最终坐标与 `prev_pos` 完全重合。随后 `update_velocities` 算出 $\mathbf{v} = (\mathbf{0}) / h = \mathbf{0}$。哪怕挂机运行一整天，木块位移也是严格的 `0.000000 m`。
   - **光滑金属坡面（$\mu_s = 0.3, \mu_d = 0.3 < \tan 30^\circ$）**：
     静摩擦锥上限仅为 $\mu_s \lambda_n = 0.3 \times 3.27767 \times 10^{-5} \approx 9.83300 \times 10^{-6}\,\text{kg}\cdot\text{m} < \Delta \lambda_t$。
     静摩擦破锥，`solve_static_friction` 返回 `0.0`。进入 `update_velocities` 后，木块获得沿坡向下的初始滑行速率：
     $$v_t = \frac{\|\Delta \mathbf{p}_t\|}{h} = \frac{9.46181 \times 10^{-6}}{1/720} = 6.81250 \times 10^{-3}\,\text{m/s}$$
     随后进入 `solve_velocities` 中的 `solve_dynamic_friction`：
     - 法向速度冲量：$j_n = \frac{\lambda_n}{h} = 3.27767 \times 10^{-5} \times 720 \approx 2.35992 \times 10^{-2}\,\text{N}\cdot\text{s}$；
     - 动摩擦冲量上限：$j_{t,\max} = \mu_d j_n = 0.3 \times 2.35992 \times 10^{-2} \approx 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$；
     - 刹停所需冲量：$j_{t,\text{stop}} = \frac{v_t}{w} = \frac{6.81250 \times 10^{-3}}{0.5} = 1.36250 \times 10^{-2}\,\text{N}\cdot\text{s}$；
     - 取较小值 $j_t = 7.07976 \times 10^{-3}\,\text{N}\cdot\text{s}$，扣减速度后剩余下滑速率为：
       $$v_{t,\text{after}} = 6.81250 \times 10^{-3} - 0.5 \times 7.07976 \times 10^{-3} = 3.27262 \times 10^{-3}\,\text{m/s}$$
     换算成有效下滑加速度：
     $$a_{\text{eff}} = \frac{v_{t,\text{after}}}{h} = 3.27262 \times 10^{-3} \times 720 = 2.3563\,\text{m/s}^2$$
     拿牛顿第二定律解析解核对一下：$g(\sin 30^\circ - \mu_d \cos 30^\circ) = 9.81 \times (0.5 - 0.3 \times 0.866025) = 2.3563\,\text{m/s}^2$——小数点后四位完全一致！

### 情形 B：换成同质量的圆球，为什么在 $\mu_s = 0.3$ 的斜坡上反而能纯滚动？

现在把 $m = 2\,\text{kg}$ 的方块换成同质量、半径 $r = 0.5\,\text{m}$ 的实心圆球，同样放在 $\mu_s = 0.3$ 的金属斜坡上！
- 实心圆盘转动惯量：$I = \frac{1}{2} m r^2 = 0.5 \times 2 \times 0.5^2 = 0.25\,\text{kg}\cdot\text{m}^2$（逆转动惯量 $I^{-1} = 4.0\,\text{kg}^{-1}\cdot\text{m}^{-2}$）。
- 从球心指向坡面接触点的力臂为 $\mathbf{r}_1 = -r \mathbf{n}$，因此力臂与切线 $\mathbf{t}_{\text{down}}$ 的叉积大小为 $|\mathbf{r}_1 \times \mathbf{t}_{\text{down}}| = r = 0.5\,\text{m}$。
- 沿切线方向的**广义逆质量**变成了：
  $$w_t = m^{-1} + I^{-1} r^2 = 0.5 + 4.0 \times 0.25 = 1.5\,\text{kg}^{-1}$$
  注意！因为拉动球体边缘可以让球转起来，$w_t = 1.5\,\text{kg}^{-1}$ 是纯平动物块（$w = 0.5\,\text{kg}^{-1}$）的 **3 倍**！
- 因此，锁死接触点实现纯滚动（无滑动）所需的切向乘子降到了原来的三分之一：
  $$\Delta \lambda_{t,\text{roll}} = \frac{\|\Delta \mathbf{p}_t\|}{w_t} = \frac{9.46181 \times 10^{-6}}{1.5} \approx 6.30787 \times 10^{-6}\,\text{kg}\cdot\text{m}$$
- 它与法向乘子 $\lambda_n$ 的比值仅为 $\frac{1}{3} \tan 30^\circ \approx 0.19245 < \mu_s = 0.3$！
- 结果妙极了：在同一个 $\mu_s = 0.3$ 的斜坡上，平底木块会破锥打滑，而圆球的接触点却稳稳处在静摩擦锥内！静摩擦冲量一边略微托住球心（球心沿坡向下加速度变为 $\frac{2}{3} g \sin 30^\circ = 3.2700\,\text{m/s}^2$），一边通过力臂给圆球施加角位移增量 $\Delta \theta = I^{-1} r \Delta \lambda_{t,\text{roll}} \approx 1.26157 \times 10^{-5}\,\text{rad}$（对应角加速度 $\alpha = 6.5400\,\text{rad/s}^2$，恰满足纯滚动条件 $\alpha r = 3.2700\,\text{m/s}^2$），让球体顺畅地滚下斜坡！

---

## 为什么理想刚体球在水平地面上永远停不下来？滚动摩擦与角阻尼

在进入代码实现前，不妨先猜一个几乎所有物理引擎新手都会答错的脑筋急转弯：

> 在一块**完全水平**、无限长的高摩擦橡胶地板（$\mu_s = 1.0, \mu_d = 0.8$）上，把一颗不转的保龄球以 $5\,\text{m/s}$ 水平推出去。保龄球最终会停下来吗？

在包括 `Box2D`、`Rapier`、`PhysX` 和 `bevy_newton` 在内的所有**纯理想刚体库仑摩擦模型**中，答案居然是：**永远不会停！**

仔细追踪全过程就明白了：刚脱手的前半秒，球只平移不转动，底部接触点相对地面疯狂向后刮擦（$v_t \neq 0$），动摩擦一边给球心减速、一边拧动球体加速旋转；可一旦球心速度降到与边缘旋转线速度相等（$v = \omega r$，大约为初速度的 $\frac{5}{7}$），**底部接触点相对地面的瞬时滑移速度就变成了严格的 $v_t = 0$**！在水平地面上又没有重力切向分量去打破平衡，库仑摩擦力瞬间降为 $F_t = 0$——从这一刻起，这颗理想刚体球就会保持匀速纯滚动，一直滚到宇宙尽头！

那为什么现实中的保龄球、台球和汽车轮胎最终都会滚停？因为现实世界不存在“绝对不变形的刚体”：沉重的球压在地板或轮胎橡胶上时，底部会压出一小块扁平的接触斑；球往前滚时，前半侧正在被不断挤压（反弹力大），后半侧正在缓慢回弹（支撑力小），导致地面的总法向支持力 $F_n$ 不再正对着球心，而是向前偏移了一小段距离 $e_{\text{roll}}$，产生了一个专门对抗滚动的**滚动摩阻力矩（Rolling Resistance Torque）** $\tau_{\text{roll}} = -e_{\text{roll}} F_n$。

在游戏与机器人物理引擎中，通常用两种实用手段补上这块拼图：
1. **全局角阻尼（`AngularDamping` —— `Box2D` / `Rapier` / `Avian` 常用方案）**：
   每个时间步直接按比例衰减角速度：$\omega \leftarrow \frac{\omega}{1 + c_{\text{damp}} h}$。只要球心通过静摩擦与转速绑定（$v = \omega r$），角速度一衰减，静摩擦就会顺带把球心线速度一起刹停！这种写法只需一行代码、开销为零，唯一的副作用是物体飞在半空中自转时也会慢慢停转。
2. **接触滚动摩擦力矩（Contact Rolling Friction —— `MuJoCo` / `Bullet` 方案）**：
   机器人仿真器 **MuJoCo**（支持完整的五维/六维接触摩擦锥，包含抗扭转与抗滚动分量）以及 **Bullet**（`m_rollingFriction`）只在物体**真正压在接触面上（$\lambda_n > 0$）**时，才在 `solve_velocities` 中额外施加一个以 $\mu_{\text{roll}} \lambda_n / h$ 为上限的反向角冲量。这样抛在空中的旋转飞盘不会无故掉转速，而落在草地或沙坑里的台球则会干脆利落地滚停。

---

## 在 `bevy_newton` 中实现摩擦模块（`src/friction.rs`）

理解了每一项的物理来历后，`src/friction.rs` 中的核心代码读起来就非常直白了。我们先定义三个几何与动力学辅助函数：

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

/// 二维刚体沿单位方向 `dir` 的广义逆质量：
/// `w_eff = m⁻¹ + I⁻¹ (r × dir)²`。
#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}
```

接着是位置级静摩擦求解器 `solve_static_friction`。注意它如何通过 `rot.inv().rotate_vec(r_a)` 和 `prev_rot.rotate_vec(local_ra)` 还原接触物质点在子步起点的坐标，并在冲破 `max_static_impulse` 时干净地返回 `0.0`：

```rust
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

#[inline]
pub fn solve_static_friction(
    body_a: &mut FrictionBodyPos,
    body_b: &mut FrictionBodyPos,
    r_a: Vec2,
    r_b: Vec2,
    normal: Vec2,
    max_static_impulse: f32,
) -> f32 {
    if max_static_impulse <= 0.0 {
        return 0.0;
    }

    // 还原当前接触物质点在本次子步起点时的世界空间坐标。
    let local_ra = body_a.rot.inv().rotate_vec(r_a);
    let local_rb = body_b.rot.inv().rotate_vec(r_b);

    let prev_contact_a = body_a.prev_pos + body_a.prev_rot.rotate_vec(local_ra);
    let curr_contact_a = body_a.pos + r_a;

    let prev_contact_b = body_b.prev_pos + body_b.prev_rot.rotate_vec(local_rb);
    let curr_contact_b = body_b.pos + r_b;

    let delta_p = (curr_contact_a - prev_contact_a) - (curr_contact_b - prev_contact_b);
    let delta_p_tangent = delta_p - delta_p.dot(normal) * normal;
    let slip_len = delta_p_tangent.length();
    if slip_len <= 1e-8 {
        return 0.0;
    }

    let tangent = delta_p_tangent / slip_len;
    let w_a = generalized_inverse_mass(body_a.inv_mass, body_a.inv_inertia, r_a, tangent);
    let w_b = generalized_inverse_mass(body_b.inv_mass, body_b.inv_inertia, r_b, tangent);
    let w_sum = w_a + w_b;
    if w_sum <= 1e-12 {
        return 0.0;
    }

    let delta_lambda_t = slip_len / w_sum;

    // 库仑静摩擦锥判据：仅在未超出最大静摩擦阈值时在位置空间直接锁死！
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

最后是速度级动摩擦求解器 `solve_dynamic_friction`，在 `solve_velocities` 中对每个已求解接触点（`SolvedContact`，记录了位置步产出的 `normal_lambda`）调用：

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

```admonish tip title="每次增量旋转后别忘了 .normalize()"
注意 `solve_static_friction` 两个角位移更新分支末尾的 `.normalize()`！虽然 `Rot::from_angle(dtheta)` 本身位于单位圆上，但每帧 60 次主步 $\times$ 12 次子步 $\times$ 多个接触点的高频浮点数乘法，会在几分钟后累积出 $10^{-5}$ 量级的模长漂移（$\cos^2\theta + \sin^2\theta \neq 1$）。一旦 `Rot` 模长偏离 $1$，`rotate_vec` 就会悄悄放大或缩小碰撞盒力臂。每次复合微小转角后顺手做一次平方根倒数归一化，就能彻底杜绝旋转漂移。
```

---

## 运行斜坡与堆叠对比示例：`part7_friction`

运行第 7 章配套的对比演示场景：

```bash
cargo run --example part7_friction
```

在 `examples/part7_friction.rs` 中，你会同时看到三条倾角均为 $25^\circ$（$\tan 25^\circ \approx 0.466$）的平行坡道：
1. **顶层冰面坡道（$\mu = 0.0$）**：方块与圆球毫无阻力地以 $g \sin 25^\circ$ 加速滑落，圆球不产生任何转动。
2. **中层拉丝金属坡道（$\mu = 0.25$）**：方块克服摩擦以 $g(\sin 25^\circ - \mu \cos 25^\circ)$ 缓慢滑下，而前方的圆球被切向摩擦力矩带动，一边加速一边顺畅滚落。
3. **底层高摩擦橡胶坡道（$\mu = 0.80 > \tan 25^\circ$）**：坡度低于静摩擦临界角，库仑静摩擦锥不仅把底层木块稳稳锁在斜坡半途，甚至让叠在它正上方的**双层倾斜木箱**也纹丝不动，零蠕变！

如果你想观察接触法线、圆球旋转辐条线或逐帧单步推进，只需把 `examples/part7_friction.rs` 中的 `.add_plugins((DefaultPlugins, NewtonPlugin))` 加上第 6 章的 `NewtonDebugPlugin`：

```rust
.add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
```

加上后即可随时按 `Space` 暂停、按 `S` 单步推进，或用鼠标左/右键拖拽向斜坡发射新的圆球与木箱。

---

## 动手实验与练习

1. **精确测出静摩擦临界角**：
   打开 `examples/part7_friction.rs`，把 `NewtonDebugPlugin` 挂上，再将某条斜坡与木块的 `mu` 改为 `0.57735`（对应 $\tan 30^\circ$）。分别把 `slope_deg` 改为 `-29.8` 和 `-30.2`，按下 `Space` + `S` 单步观察：在 $29.8^\circ$ 下双层木箱是否彻底静止？在 $30.2^\circ$ 下是否立刻破锥起滑？
2. **伽利略斜坡竞速：滑块 vs 实心球**：
   把两条倾角均为 $25^\circ$ 的斜坡并排放置：第一条设为无摩擦冰面（$\mu = 0$），放上方块；第二条设为粗糙坡面（$\mu = 0.5$），放上圆球。同时释放它们，谁先到达坡底？用前文推导的纯滚动球心加速度 $a_{\text{ball}} = \frac{2}{3} g \sin 25^\circ$ 与无摩擦滑块加速度 $a_{\text{block}} = g \sin 25^\circ$ 解释你看到的现象。
3. **抗侧推高塔测试**：
   在平地上叠起一座 8 层木箱高塔（挂载 `NewtonDebugPlugin`），用鼠标左键拖拽从侧面轻轻弹射一颗小球擦撞第 4 层木箱。对比 `Friction::ZERO` 与 `Friction::new(0.7, 0.5)` 下高塔的反应：为什么有了库仑摩擦后，上层木箱能跟着下层一起微小平移再停稳，而不是像抽积木一样原地散架？
