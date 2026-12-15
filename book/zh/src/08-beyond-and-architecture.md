# 柔度约束（Compliance）与引擎架构演进

<!-- toc -->

走到第 7 章，我们的 `bevy_newton` 已经能稳稳托住多层木箱高塔、处理任意角度的旋转碰撞、在斜坡上区分静摩擦锁死与动摩擦滚落，还配齐了可视化单步调试器与 JSON 快照。但细心的读者一定会问一个问题：

**我们的引擎名叫 XPBD（Extended Position-Based Dynamics），可前七章解碰撞约束时都是把穿透直接推回零——那个代表“Extended（扩展）”的字母 X，究竟藏在哪儿？**

答案只有两个字：**柔度（Compliance，$\alpha$）**。

只要把这一块拼图放进位置求解器的分母里，我们不仅能彻底告别传统位置动力学（PBD）里“改一下帧率或子步数，弹簧软硬就跟着乱变”的顽疾，还能用同一套公式把绝对刚性的铁链关节与真实物理标定（以牛顿每米 $\text{N/m}$ 为单位）的胡克弹簧统一起来。本章前半部分我们将推导并跑通 `bevy_newton` 中的柔度距离关节（`Compliance` 与 `DistanceJoint`），后半部分则站在全局视角审视：如果把场景规模从 100 个刚体推向 10,000 个刚体，还需要补齐哪些工业级架构模块，以及 Johan Helsing 的这篇教程是如何一步步催生出当今 Bevy 生态主力物理引擎 **Avian**（`avian2d` / `avian3d`）的。

![XPBD 柔度悬索桥、刚性链摆与物理引擎架构演进](images/ch08-avian-evolution.png)

---

## 把“X”放回 XPBD：为什么传统 PBD 做不好软约束？

在 2007 年 Matthias Müller 等人提出经典 PBD（Position-Based Dynamics）时，位置约束都是按“无限刚性”推导的：比如两质点之间的距离约束 $C(\mathbf{p}_a, \mathbf{p}_b) = \|\mathbf{p}_b - \mathbf{p}_a\| - L_0 = 0$，一旦算出拉长了 $0.10\,\text{m}$，就直接按逆质量比例把两质点拉近 $0.10\,\text{m}$。

那如果想做一根有弹性的绳索或汽车悬挂弹簧怎么办？经典 PBD 的做法非常朴素：给位置修正量乘上一个无量纲的“刚度系数” $s \in (0, 1]$：
$$\Delta \mathbf{p}_{\text{PBD}} = s \cdot \Delta \mathbf{p}_{\text{rigid}}$$

这个写法看似直观，一进真实游戏循环就会变成灾难。假设你把一根弹簧调成 $s = 0.2$，每次求解消除 $20\%$ 的伸长量、保留 $80\%$：
- 如果每帧只跑 **1 个子步**，一帧结束后残余伸长比例是 $(1 - 0.2)^1 = 0.80$，手感软绵绵的，很像橡皮筋；
- 后来为了稳住场景另一头的一摞木箱，你把 `SubstepCount` 从 `1` 调到了 `12`——结果这根弹簧在一帧之内被连乘了 12 次，残余伸长比例暴跌到 $(1 - 0.2)^{12} \approx 0.0687$！原本软弹的悬索桥瞬间绷成了死硬的钢筋！
- 更头疼的是，玩家把游戏帧率或物理步长从 60 Hz 改成 120 Hz，全游戏的弹簧、布料和软体硬度又会整体大变样，策划永远调不出一套跨帧率一致的物理参数。

2016 年，Miles Macklin、Matthias Müller 与 Nuttapong Chentanez 发表了里程碑论文 *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*，从弹性势能与隐式欧拉方程出发，只用一个小巧的标量 $\tilde{\alpha}$ 就根治了这个历史难题。

### 从胡克定律推导 XPBD 柔度更新公式

考虑任意标量约束函数 $C(\mathbf{x})$（例如两点距离偏差 $C = \|\mathbf{x}_b - \mathbf{x}_a\| - L_0$）。在经典力学中，刚度为 $k$（单位 $\text{N/m}$）的胡克弹簧具有弹性势能：
$$U(\mathbf{x}) = \frac{1}{2} k \, C(\mathbf{x})^2$$

物理引擎里直接存刚度 $k$ 有个麻烦：当我们要表示“绝对不许拉伸的刚性铁杆”时，$k \to \infty$，浮点数直接溢出成 `f32::INFINITY` 并把乘除法污染成 `NaN`。因此 XPBD 改存刚度的倒数——**柔度（Compliance）** $\alpha$：
$$\alpha = \frac{1}{k} \qquad (\text{单位: }\text{m/N})$$
- **完全刚性约束（铁杆、刚体不穿透）**：$\alpha = 0$，就是干干净净的普通浮点数 `0.0`！
- **软弹簧约束**：刚度 $k = 500\,\text{N/m}$ 的弹簧，对应 $\alpha = 1 / 500 = 0.002\,\text{m/N}$；越软的弹簧，$\alpha$ 越大。

弹性势能对坐标求负梯度，就得到弹簧施加在物体上的真实物理恢复力：
$$\mathbf{F}_c = -\nabla U^T = -k \, C(\mathbf{x}) \nabla C^T = -\frac{1}{\alpha} C(\mathbf{x}) \nabla C^T$$

另一方面，在时间步长为 $h = \Delta t_{\text{sub}}$ 的隐式位置积分中，拉格朗日乘子 $\lambda$ 所代表的约束力大小满足 $\mathbf{F}_c = \frac{\lambda}{h^2} \nabla C^T$。令两式相等，消去梯度方向 $\nabla C^T$，立刻得到核心耦合方程：
$$\frac{\lambda}{h^2} = -\frac{1}{\alpha} C(\mathbf{x}) \quad \Longrightarrow \quad C(\mathbf{x}) + \frac{\alpha}{h^2} \lambda = 0$$

把经过时间步长平方归一化后的柔度记为 $\tilde{\alpha}$：
$$\tilde{\alpha} = \frac{\alpha}{\Delta t_{\text{sub}}^2} \qquad (\text{单位: }\text{kg}^{-1}\text{，与逆质量 } w \text{ 量纲完全相同！})$$

在当前子步内，设该约束已经累积的乘子为 $\lambda$（每个子步开始时重置为 $\lambda = 0$；单子步单次迭代时初始 $\lambda = 0$）。我们要寻找乘子增量 $\Delta \lambda$ 及对应的位置/姿态修正 $\Delta \mathbf{x}$，使得更新后的状态满足 $C(\mathbf{x} + \Delta \mathbf{x}) + \tilde{\alpha}(\lambda + \Delta \lambda) = 0$。对 $C(\mathbf{x} + \Delta \mathbf{x})$ 做一阶泰勒展开：
$$C(\mathbf{x}) + \nabla C \, \Delta \mathbf{x} + \tilde{\alpha} \lambda + \tilde{\alpha} \Delta \lambda \approx 0$$

代入广义逆质量加权的位置/转角修正关系 $\nabla C \, \Delta \mathbf{x} = (w_a + w_b) \Delta \lambda = w_{\text{eff}} \Delta \lambda$，移项即解出大名鼎鼎的 **XPBD 核心方程**：
$$\Delta \lambda = \frac{-C(\mathbf{x}) - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}, \qquad \lambda \leftarrow \lambda + \Delta \lambda$$

花十秒钟欣赏一下这个分式：
1. **当 $\alpha = 0$（刚性极限）**：$\tilde{\alpha} = 0$，公式瞬间退化为 $\Delta \lambda = \frac{-C}{w_a + w_b}$，分毫不差地回到我们前七章一直在用的硬约束投影公式！
2. **当 $\alpha = 1/k > 0$（物理弹簧）**：一旦你把子步数加倍（$h \to h/2$），$\tilde{\alpha} = \alpha / h^2$ 会自动放大 **4 倍**，把单次子步的位移拉回量缩小，使得换算回物理世界的等效恢复力 $F = \lambda / h^2$ 始终锚定在真实的 $-k C$ 上，彻底挣脱了子步数与帧率的绑架！

![朴素 PBD 刚度陷阱 vs XPBD 柔度帧率无关性与距离关节几何](images/svg/ch08-pbd-vs-xpbd-invariance.svg)

---

## 手算数值演练：$k = 500\,\text{N/m}$ 弹簧在不同帧率与子步数下的表现

我们亲手算一遍真实数字，验证 $\tilde{\alpha} = \alpha / \Delta t_{\text{sub}}^2$ 到底能不能跨帧率、跨子步数保持物理刚度恒定。

### 参数设定

- 弹簧物理刚度 $k = 500\,\text{N/m}$，因此柔度 $\alpha = \frac{1}{500} = 0.002\,\text{m/N}$；
- 上端挂在静态锚点（$w_a = 0$），下端挂一个质量 $m = 2.0\,\text{kg}$ 的重球（逆质量 $w_b = 0.5\,\text{kg}^{-1}$，连接在球心故无力臂旋转项，$w_{\text{eff}} = 0.5\,\text{kg}^{-1}$）；
- 弹簧原长 $L_0 = 1.00\,\text{m}$，当前被拉长到 $L = 1.10\,\text{m}$，即约束偏差 $C = L - L_0 = +0.10\,\text{m}$；
- 按照胡克定律解析解，此时弹簧应当对重球施加向上的精确拉力：
  $$F_{\text{exact}} = -k C = -500 \times 0.10 = -50.0\,\text{N} \quad \Longrightarrow \quad a_{\text{exact}} = \frac{F_{\text{exact}}}{m} = -25.0\,\text{m/s}^2$$

现在我们在子步起点（$\lambda = 0$）分别代入三种截然不同的时间离散配置：

1. **配置一：60 Hz 主频，12 个子步（`bevy_newton` 默认配置）**
   - 子步时长 $h = \frac{1}{60 \times 12} = \frac{1}{720}\,\text{s} \approx 1.38889 \times 10^{-3}\,\text{s}$，$h^2 = \frac{1}{518{,}400}\,\text{s}^2 \approx 1.92901 \times 10^{-6}\,\text{s}^2$；
   - 归一化柔度：
     $$\tilde{\alpha} = \frac{0.002}{1 / 518{,}400} = 0.002 \times 518{,}400 = 1036.80\,\text{kg}^{-1}$$
   - 乘子增量：
     $$\Delta \lambda = \frac{-0.10 - 0}{0.5 + 1036.80} = \frac{-0.10}{1037.30} \approx -9.64041 \times 10^{-5}\,\text{kg}\cdot\text{m}$$
   - 该子步重球向上回缩位移 $\Delta y = -w_b \Delta \lambda \approx +4.82021 \times 10^{-5}\,\text{m}$；
   - 换算等效弹簧恢复力与瞬时加速度：
     $$F_{\text{eff}} = \frac{\Delta \lambda}{h^2} = -9.64041 \times 10^{-5} \times 518{,}400 = -49.9759\,\text{N}, \qquad a_{\text{eff}} = -24.988\,\text{m/s}^2$$
     与解析解 $-50.0\,\text{N}$ 的误差不到 **$0.05\%$**！（那微乎其微的 $0.024\,\text{N}$ 差值也不是 Bug，而是无条件稳定隐式欧拉积分自带的二阶数值阻尼因子 $\frac{1}{1 + w_{\text{eff}} / \tilde{\alpha}} = \frac{1}{1 + k h^2 / m}$！）

2. **配置二：120 Hz 高刷主频，12 个子步（总子步频率翻倍至 1440 Hz）**
   - 子步时长减半为 $h = \frac{1}{1440}\,\text{s}$，$h^2 = \frac{1}{2{,}073{,}600}\,\text{s}^2$；
   - $\tilde{\alpha}$ 自动翻了 4 倍：$\tilde{\alpha} = 0.002 \times 2{,}073{,}600 = 4147.20\,\text{kg}^{-1}$；
   - 乘子增量自动缩小约 4 倍：$\Delta \lambda = \frac{-0.10}{0.5 + 4147.20} \approx -2.41098 \times 10^{-5}\,\text{kg}\cdot\text{m}$；
   - 等效恢复力：
     $$F_{\text{eff}} = \frac{\Delta \lambda}{h^2} = -2.41098 \times 10^{-5} \times 2{,}073{,}600 = -49.9940\,\text{N}, \qquad a_{\text{eff}} = -24.997\,\text{m/s}^2$$

3. **配置三：60 Hz 主频，仅 1 个子步（极端大步长 $h = 1/60\,\text{s}$）**
   - $\tilde{\alpha} = 0.002 \times 3600 = 7.20\,\text{kg}^{-1}$，$\Delta \lambda = \frac{-0.10}{0.5 + 7.20} \approx -1.29870 \times 10^{-2}\,\text{kg}\cdot\text{m}$；
   - 等效恢复力 $F_{\text{eff}} = \Delta \lambda \times 3600 = -46.7532\,\text{N}$——即便在步长放大 12 倍的粗糙单步下，依然稳稳维持在同一量级，绝不会像传统 PBD 那样刚度崩塌 12 倍！而且当重球在地球重力 $g = 9.81\,\text{m/s}^2$ 下静止平衡时，无论在上述哪一种帧率和子步配置下，平衡伸长量都精确收敛于：
     $$\Delta y_{\text{eq}} = \frac{m g}{k} = \frac{2.0 \times 9.81}{500} = 0.03924\,\text{m} = 3.924\,\text{cm}$$

---

## 横向视野：XPBD 柔度 $\alpha$ vs 谐振子频域调参（赫兹频率与阻尼比）

用胡克刚度 $k$（单位 $\text{N/m}$）或柔度 $\alpha = 1/k$ 写代码对物理程序员很直观，但在大型游戏工作室里，关卡策划调参数时经常会撞上一个头疼的问题：**刚度 $k$ 和物体的质量绑得太死了！**

打个比方：策划给一辆 $10\,\text{kg}$ 的遥控卡丁车调了一组手感极佳的悬挂弹簧 $k = 500\,\text{N/m}$，落地时每秒轻快地回弹约一次；第二天他把同一套悬挂组件原封不动地复制到一辆 $2{,}000\,\text{kg}$ 的重型装甲车上——结果车体一落地就往下塌陷了 $\Delta y = mg/k = 39.2\,\text{m}$，直接瘫在地上起不来！每次换个模型质量，策划就得拿计算器重新把 $k$ 放大几百倍。

为了把策划从质量换算里解放出来，Erin Catto 在 GDC 2011 经典演讲 *Soft Constraints: Reinventing the Spring*（以及最新的 **Box2D v3 `TGS Soft`** 求解器、**Rapier** 的 `SpringParameters` 和 **Avian**）中，引入了经典力学**阻尼谐振子（Damped Harmonic Oscillator）**的两个与质量无关的感知旋钮：

1. **固有频率 $f_{\text{Hz}}$（Natural Frequency，单位：赫兹 $\text{Hz}$，即每秒自由往复振动多少次）**：
   - `1.5 ~ 2.5 Hz`：像豪华轿车一样柔和起伏的软悬挂；
   - `6.0 ~ 10.0 Hz`：像硬派跑车底盘或紧绷肌肉一样的干脆回弹；
   - `30.0 Hz` 以上：肉眼几乎看不出形变的准刚性连接——**不管挂上去的是 $1\,\text{kg}$ 的木板还是 $5{,}000\,\text{kg}$ 的坦克，引擎内部都会乘上有效质量自动算出对应的 $k$，视觉回弹节奏完全一致！**
2. **阻尼比 $\zeta$（Damping Ratio，无量纲比例）**：
   - $\zeta = 0$：无阻尼，永远上下弹跳；
   - $0 < \zeta < 1$（欠阻尼）：弹跳几次后逐渐收敛（例如 $\zeta = 0.3$ 很有果冻感）；
   - $\zeta = 1.0$（**临界阻尼 Critical Damping**）：最受游戏开发喜爱的黄金档位——以物理允许的最快速度一步回到平衡位置，**绝不产生任何过冲反弹**！

其实，这套风靡脉冲引擎的 `(f_Hz, ζ)` 旋钮与我们 XPBD 的柔度 $\alpha$ 在数学上是**同一个物理方程的两种写法**！给定连接两刚体的等效折合质量 $m_{\text{eff}} = (w_a + w_b)^{-1}$ 以及角频率 $\omega_n = 2\pi f_{\text{Hz}}$，只需一行公式就能直接换算：
$$k = m_{\text{eff}} \omega_n^2 = \frac{(2\pi f_{\text{Hz}})^2}{w_a + w_b} \quad \Longrightarrow \quad \alpha = \frac{1}{k} = \frac{w_a + w_b}{(2\pi f_{\text{Hz}})^2}, \qquad c_{\text{damp}} = 2 \zeta m_{\text{eff}} \omega_n$$

拿我们刚才手算的 $m = 2.0\,\text{kg}$（$w_a + w_b = 0.5\,\text{kg}^{-1}$）、$k = 500\,\text{N/m}$ 核对一下：$\omega_n = \sqrt{500 / 2.0} \approx 15.811\,\text{rad/s}$，除以 $2\pi$ 正好对应固有频率 $f_{\text{Hz}} \approx 2.516\,\text{Hz}$！看懂了这层桥梁，无论你以后在 **Box2D v3 / Rapier** 里调 `hertz` 和 `damping_ratio`，还是在 **XPBD / Avian** 里设 `Compliance`，心里装的都是同一幅振荡曲线。

![朴素 PBD 刚度漂移与 XPBD 柔度阻尼振荡响应曲线对比](images/svg/xpbd-spring-response-curves.svg)

---

## 代码实战：距离关节（`DistanceJoint`）与悬索桥演示

在 `bevy_newton` 中，我们不仅给刚体接触求解加上了 `Compliance` 支持，还专门实现了一个连接任意两个刚体局部锚点的双向约束组件 `DistanceJoint`。

先看 `src/components.rs` 中的 `Compliance` 与 `DistanceJoint` 定义：

```rust
/// XPBD 约束柔度 `α`（刚度的倒数 `1 / k`，单位 `m/N`）。
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Compliance(pub f32);

impl Compliance {
    pub const RIGID: Self = Self(0.0);

    /// 将胡克弹簧刚度 `k`（单位 `N/m`）换算为柔度 `α = 1 / k`。
    #[inline]
    pub fn from_stiffness(stiffness: f32) -> Self {
        if stiffness > 0.0 && stiffness.is_finite() {
            Self(1.0 / stiffness)
        } else {
            Self(0.0)
        }
    }
}

/// 采用 XPBD 柔度（`α̃ = α / Δt_sub²`）求解的双刚体距离 / 弹簧关节约束。
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Compliance)]
pub struct DistanceJoint {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    /// 沿关节轴向的相对速度阻尼系数（`0.0` 表示无阻尼）。
    pub damping: f32,
    /// 当前子步内累积的 XPBD 拉格朗日乘子。
    pub lambda: f32,
}
```

注意 Bevy 0.20 的 `#[require(Compliance)]`：当你 `commands.spawn(DistanceJoint::new(a, b, len))` 时，如果不显式附加 `Compliance`，它会自动挂载默认的 `Compliance(0.0)`（刚性连杆）；如果你同时插入 `Compliance::from_stiffness(450.0)`，同一套关节立刻变身为 $k = 450\,\text{N/m}$ 的物理弹簧！

在每个子步开头的 `integrate`（`src/integrator.rs`）中，我们将所有关节的当步累积乘子清零（`joint.lambda = 0.0`）；随后在 `SubstepSet::SolvePositions` 阶段，`solve_distance_joints`（`src/solver.rs`）严格按刚刚推导的公式求解双体锚点位置与力矩旋转：

```rust
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
        Option<&RigidBody>,
    )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for (mut joint, compliance) in &mut joints {
        if joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };

        let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
        let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.4, a.5, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.5, b.2, b.3, b.1.is_some());

        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let world_a = a.0.0 + r_a;
        let world_b = b.0.0 + r_b;

        let diff = world_b - world_a;
        let len = diff.length();
        let dir = if len > 1e-8 { diff / len } else { Vec2::Y };

        let c = len - joint.rest_length;
        let alpha = compliance.map_or(0.0, |comp| comp.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;

        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let denom = w_a + w_b + alpha_tilde;
        if denom <= 1e-12 {
            continue;
        }

        let delta_lambda = (-c - alpha_tilde * joint.lambda) / denom;
        joint.lambda += delta_lambda;

        // 梯度方向满足 `∇_{p_a} C = -dir`、`∇_{p_b} C = +dir`，因此 `Δp_a = -w_a Δλ dir`、`Δp_b = +w_b Δλ dir`。
        let impulse = delta_lambda * dir;
        a.0.0 -= inv_mass_a * impulse;
        b.0.0 += inv_mass_b * impulse;

        if inv_inertia_a > 0.0 {
            let dtheta_a = -inv_inertia_a * cross_2d(r_a, impulse);
            rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
            if let Some(ref mut rot_comp) = a.1 {
                **rot_comp = rot_a;
            }
        }
        if inv_inertia_b > 0.0 {
            let dtheta_b = inv_inertia_b * cross_2d(r_b, impulse);
            rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
            if let Some(ref mut rot_comp) = b.1 {
                **rot_comp = rot_b;
            }
        }
    }
}
```

看到 `local_anchor_a` 和 `local_anchor_b` 的妙处了吗？当我们把关节锚点绑在每块桥板左右两端的边缘（`Vec2::new(-half_w, 0.0)` 与 `Vec2::new(half_w, 0.0)`）时，`cross_2d(r_a, impulse)` 会自动给桥板施加扭矩，让每块木板顺着悬链线自然倾斜承重！

```admonish warning title="千万别漏掉每个子步开头的 joint.lambda = 0.0 重置！"
在 XPBD 公式 $\Delta \lambda = \frac{-C - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}$ 中，$\lambda$ 累积的是**当前子步内**多轮高斯-赛德尔迭代的总拉格朗日乘子，而不是跨子步永久累加的历史总和！

如果忘记在每个子步起点的 `integrate`（`src/integrator.rs`）中将 `joint.lambda` 清零，上一子步的 $\lambda$ 会作为 $-\tilde{\alpha}\lambda$ 负反馈带入下一子步，导致弹簧在平衡位置附近像失控的活塞一样剧烈自激震荡。记住口诀：**同一子步内多轮迭代累加 `joint.lambda += delta_lambda`，进入新子步前一律归零**。
```

运行第 8 章配套演示程序体验这一幕：

```bash
cargo run --example part8_joints_compliance
```

窗口左侧是一条三节刚性铁链混沌摆（`Compliance::RIGID`，$\alpha = 0$），连杆长度锁死在 `1.45 m` 绝不拉伸；窗口右侧是由 7 块动态木板通过弹簧关节（`Compliance::from_stiffness(450.0)`，$\alpha = 1/450\,\text{m/N}$）串联在两侧石墩之间的悬索桥。当上方两颗 $2.4\,\text{kg}$ 的重球砸上桥面时，整座桥面会真实地下沉缓冲、把冲击波向两端桥墩传导，并在重球滚稳后弹性回弹至平衡弧线。金色关节连线由 `NewtonDebugPlugin` 实时绘制，你可以随时用鼠标左/右键向桥面投掷更多重物测试桥梁承重极限！

---

## 物理引擎的“关节动物园”与广义约化坐标（Featherstone 算法）

很多刚入门物理引擎的同学看到商业引擎文档里列着七八种关节（Revolute、Prismatic、Fixed、Spherical……）容易发怵。其实捅破窗户纸后，**所有关节做的都是同一件事：从自由刚体身上拿走若干个“自由度（Degrees of Freedom, DoF）”**！

在二维平面里，一个不受任何束缚的刚体拥有 **3 个自由度**（水平平移 $x$、竖直平移 $y$、平面旋转 $\theta$；三维空间则是 **6 个自由度**）。不同关节无非是把不同的几何误差函数 $C(\mathbf{x}) = 0$ 塞进你刚刚学会的同一个 XPBD 公式 $\Delta \lambda = \frac{-C - \tilde{\alpha}\lambda}{w_{\text{eff}} + \tilde{\alpha}}$ 里：

- **距离关节（`DistanceJoint`）—— 锁死 1 个自由度**：要求两锚点距离 $\|\mathbf{c}_b - \mathbf{c}_a\| - L_0 = 0$，保留绕锚点摆动和自转；
- **旋转铰链（Revolute / Hinge Joint，如房门合页、车轮轴、布娃娃手肘）—— 二维锁死 2 个自由度（三维锁 5 个）**：要求两个局部锚点在世界空间完全重合（$\mathbf{c}_b - \mathbf{c}_a = \mathbf{0}$，相当于 $x, y$ 两个方向的 `rest_length = 0`！），只留 **1 个相对旋转自由度**。商业引擎通常还会顺手给铰链加上**角度限位（Angle Limits，$\theta_{\min} \le \theta_b - \theta_a \le \theta_{\max}$，防止布娃娃膝盖反折）**和**马达（Motor，以不超过最大扭矩 $\tau_{\max}$ 的冲量驱动关节转向目标角速度）**；
- **滑轨 / 棱柱关节（Prismatic / Slider Joint，如液压活塞、电梯导轨、弹珠台发射杆）—— 二维锁死 2 个自由度**：锁死两物体的相对转角 $\theta_b - \theta_a = 0$，并禁止垂直于导轨方向的侧向偏移，只留沿导轨方向的 **1 个平移自由度**；
- **固定 / 焊接关节（Fixed / Weld Joint，如可破坏战车上用螺栓拼起来的装甲板）—— 锁死全部 3 个自由度（三维锁 6 个）**：同时锁死锚点重合与相对转角，平时像一整块刚体一样运动，一旦关节乘子换算出的内力 $|\lambda| / h^2$ 超过阈值就销毁关节，实现真实的受力崩裂效果！

### 最大坐标（Maximal Coordinates） vs 约化广义坐标（Featherstone 多体树）

不过，如果你用上面这种“每个零件各自存 $(x, y, \theta)$、再靠迭代求解器一轮轮把脱臼的铰链拉回来”的方式（学术上称为**最大坐标法 Maximal Coordinates**，也是 `bevy_newton`、`Box2D`、`Avian`、`Jolt` 的默认方式）去做一台 **7 自由度工业机械臂**——机械臂末端用 $0.5\,\text{kg}$ 的轻巧手腕抓起一块 $500\,\text{kg}$ 的巨石——就会遇到第 3 章提过的**大质量比软化难题**：除非把子步数拉到极高，否则手腕处的旋转铰链会被重物硬生生扯出肉眼可见的脱臼缝隙！

为了彻底消灭关节拉伸，机器人与高精度工业引擎（如 **MuJoCo**、**NVIDIA PhysX** 的 `PxArticulationReducedCoordinate`、**Bullet** 的 `btMultiBody` 以及 **Rapier** 的 `MultibodyJoint`）提供了另一套截然不同的底层表示——**约化坐标法（Reduced / Generalized Coordinates）与 Roy Featherstone 的铰接体算法（Articulated-Body Algorithm, ABA）**：
- 既然整条 7 节机械臂焊死在底座上，每节连杆只能绕上一节的转轴转动，那它总共就只有 **7 个自由度**！
- 引擎干脆不再存 7 节连杆各自的 21 个世界坐标，而是只存 **7 个关节转角 $(q_1, q_2, \dots, q_7)$**，在 $O(N_{\text{links}})$ 线性时间内直接精确解出整棵骨骼树的耦合动力学！
- 因为这套坐标系里压根不存在“关节脱臼”这个变量，**哪怕 $1\,\text{kg}$ 手腕吊起十吨重物，铰链间距也是数学上绝对精确的零误差**！代价则是单棵骨骼树的矩阵递推计算更重，且遇到像我们悬索桥那样“两端都钉死在石墩上的闭环结构（Closed Kinematic Loop）”时，仍需退回拉格朗日乘子软约束来闭合环路。

---

## 从 100 个刚体到 10,000 个刚体：工业级物理引擎的三大架构升级

`bevy_newton` 用大约一千五百行安全、清晰的 Rust 代码五脏俱全地跑通了二维刚体动力学。如果在你的独立游戏里同屏活跃刚体在 100 到 300 个左右，现在的架构在现代 CPU 上每帧耗时还不到 1 毫秒。

但如果你想制作《Noita》或《愤怒的小鸟》超大型城堡破坏场景，同屏放进 **10,000 个动态刚体**，性能瓶颈会出现在哪儿？我们打开 `src/collision.rs` 看看目前的宽相收集系统 `collect_collision_pairs`：

```rust
    for i in 0..bodies.len() {
        let (ent_a, aabb_a, static_a) = bodies[i];
        for &(ent_b, aabb_b, static_b) in &bodies[(i + 1)..] {
            if static_a && static_b {
                continue;
            }
            if aabb_a.intersects(&aabb_b) {
                pairs.0.push((ent_a, ent_b));
            }
        }
    }
```

我们在 `update_aabbs` 中已经做了一个很聪明的优化：给每个动态刚体的 AABB 额外扩充了一圈与速度成正比的安全裕度（Speculative Margin），因此每帧只需在 12 个子步外做 **1 次**宽相配对，无需每个子步重扫全场。但上面这层双重循环的时间复杂度仍然是 $O(N^2)$：
- 当 $N = 100$ 时，只需检查 $\frac{100 \times 99}{2} = 4{,}950$ 对 AABB，CPU 眨眼即过；
- 当 $N = 10{,}000$ 时，配对数暴涨到 $\frac{10{,}000 \times 9{,}999}{2} = 49{,}995{,}000$（近五千万次比较/帧，每秒三十亿次），单这一步就会吃满整帧预算！

从教学引擎迈向万人同屏的工业级物理引擎，核心要跨越以下三座架构台阶：

![XPBD 柔度弹簧与空间哈希宽相加速网格](images/svg/xpbd-compliance-broadphase.svg)

### 1. 空间加速宽相（Spatial Hashing 与动态 BVH 树）
位于屏幕左上角的子弹绝不可能撞上右下角的木箱，根本没必要替它们做 `aabb_a.intersects(&aabb_b)`（回忆一下：**AABB** 即 Axis-Aligned Bounding Box，轴对齐包围盒——永远不旋转、四条边严格平行于屏幕 $X/Y$ 轴的外接矩形框，只需 4 次大小比较就能极速判交）。工业引擎会用两类空间数据结构把 $O(N^2)$ 降到接近 $O(N)$：
- **均匀空间哈希网格（Spatial Hash Grid）**：把二维平面划成边长为 $CellSize$（通常取平均刚体直径的 2 倍）的方格，把每个 AABB 覆盖到的网格坐标 `(gx, gy)` 插入哈希表。只有落入同一个格子的实体才需要测试 AABB 相交。当刚体尺寸比较均匀（例如弹幕、粒子流体、碎石）时，五六十行代码就能带来百倍提速。
- **动态层次包围盒树（Dynamic BVH，Bounding Volume Hierarchy）与扫掠裁剪（SAP，Sweep and Prune）**：当场景里既有 $0.1\,\text{m}$ 的小弹珠、又有横跨 $200\,\text{m}$ 的巨型飞船时，固定网格会让大物体占满成千上万个格子。**BVH** 把所有刚体组织成一棵“大盒子套中盒子、中盒子套小刚体”的二叉树——只要两个大区的父包围盒不相交，底下成百上千个子刚体一刀直接剪枝！（而 **SAP** 则把所有包围盒投影到坐标轴上维护有序区间列表，利用帧间物体位置变化很小的特性做近乎 $O(N)$ 的插入排序。）动态 BVH 在刚体微移时只局部更新带余量的“胖包围盒（Fat AABB）”，还能顺带提供 $O(\log N)$ 的极速射线检测（Raycasting）。

![旋转刚体世界空间胖 AABB 包络与宽相-窄相两级裁剪管线](images/svg/aabb-broadphase-pruning.svg)

### 2. 连通岛屿与休眠机制（Simulation Islands & Sleeping）
在一座由 5,000 块砖头砌成的城堡里，如果炮弹只砸中了左侧城门，右侧 4,500 块静止不动的砖头其实根本不需要每帧跑 12 遍重力积分和法向/摩擦求解！
- 引擎每帧以刚体为顶点、以活跃接触和关节为边构建无向图，利用并查集（Union-Find）或广度优先搜索切分出互不相连的**模拟岛屿（Islands）**。
- 一旦某个岛屿内所有刚体的线速度 $\|\mathbf{v}\|$ 和角速度 $|\omega|$ 连续 $0.5$ 秒低于休眠阈值，就给整座岛贴上 `Sleeping` 组件，从积分与求解查询中直接跳过（CPU 开销降为 **0**）！直到某颗飞来的活跃炮弹的 AABB 闯入沉睡刚体的包围盒，才把整座岛瞬间唤醒。同时，互不相连的活跃岛屿之间没有任何共享数据，天然可以丢进多线程任务池并行求解。对于数千块砖挤在一起的超大单岛，工业引擎还会对约束图做**图着色（Graph Coloring）**——就像给地图涂色一样，把“不共用任何一个刚体”的独立接触归为同一种颜色，再用 CPU 的 **SIMD 指令集（Single Instruction, Multiple Data，单指令多数据流——一条硬件指令同时打包计算 4 组或 8 组浮点数碰撞）**并行猛算而绝不会发生内存读写冲突！

### 3. 连续碰撞检测（Continuous Collision Detection, CCD）
尽管 12 个子步已经把时间片切细到了 $1/720\,\text{s}$，但如果一把狙击枪射出半径仅 $0.02\,\text{m}$、初速度高达 $800\,\text{m/s}$ 的子弹，单个子步它依然会飞出 $1.11\,\text{m}$，足以穿透薄墙壁。工业引擎会为标记了 `SweptCcd` 的高速刚体启用**扫掠连续碰撞检测（Swept CCD）**：不再只看子步终点的离散位置，而是把圆形或胶囊体沿着整条位移线段 $[\mathbf{p}_{\text{prev}}, \mathbf{p}]$ 拉出一道连续运动轨迹做几何求交，精确算出最早**撞击时刻（TOI，Time of Impact，$\text{TOI} \in [0, 1]$）**并把刚体拉回撞击表面；或者提前在障碍物表面生成**推测性接触约束（Speculative Contacts）**，在穿透发生之前就把高速子弹稳稳拦下。

下面这张架构全景图展示了 `bevy_newton` 现有核心管线与工业级扩展模块之间的演进脉络：

```mermaid
flowchart TB
    subgraph Core["bevy_newton 核心管线 (FixedUpdate + 12 子步 XPBD 闭环)"]
        direction LR
        BP["宽相胖 AABB<br/>collect_pairs"] --> INT["子步×12: integrate<br/>外力预测与历史"] --> POS["solve_pos + joints<br/>SAT / 柔度 α̃ / 静摩擦"] --> VVEL["update + solve_vel<br/>动摩擦 + 弹性恢复"] --> SYNC["sync_transforms<br/>Gizmos / JSON 快照"]
    end
    subgraph Scale["万人同屏工业级架构演进 (Avian 方向)"]
        direction LR
        S1["宽相替换双重循环:<br/>动态 BVH / 空间哈希"] --> S2["求解器跳过静止与并行:<br/>连通岛 Sleeping + SIMD"] --> S3["积分层拦截高速子弹:<br/>扫掠 Swept CCD 与射线"]
    end
    Core -. "从百体沙盒迈向万体引擎" .-> Scale
```

---

## 架构回望：从 Johan Helsing 的 `bevy_xpbd` 到 Avian

合上代码前，不妨回头看看我们脚下这条技术路线在开源社区里的真实生长轨迹。

2022 年初，独立开发者 **Johan Helsing** 因为想做一款刚体、软体与流体能够同场交互的太空游戏，受 Matthias Müller 的 *Ten Minute Physics* 与 XPBD 论文启发，在博客上连载了那套未完待续的 7 篇教程，并在 GitHub 上放出了实验原型 `johanhelsing/bevy_xpbd`。他敏锐地抓住了两点核心洞察：**XPBD 扁平的位置组件与 Bevy 的纯 ECS 数据模型天生契合**，以及**用高频小步长子步（Substepping）取代大步长多轮迭代能让刚体堆叠稳如磐石**。

这篇教程发表后不久，芬兰开发者 **Joona Aalto（`Jondolf`）** 以 Johan Helsing 的教程与原型为起点，接过了接力棒，从零打造了面向生产环境的 2D/3D 纯 Bevy ECS 物理引擎（早期同样命名为 `bevy_xpbd`）。随着社区壮大，引擎陆续补齐了基于 `parry` 的任意凸多边形/三角网格碰撞、动态 BVH 宽相、完整的关节族（旋转铰链、滑轨、球铰）、连通岛休眠、扫掠 CCD 以及空间射线/形状投射查询。

再往后，物理仿真界自身也在快速迭代：Erin Catto 在开发 Box2D v3 时系统对比了 XPBD 子步法与**时序高斯-赛德尔软约束脉冲求解器（TGS Soft，Temporal Gauss-Seidel with Soft Constraints——同样把一帧切成多个小时间子步，但在子步内部用带频域软参数的脉冲求解速度）**在超大质量比和长悬臂关节下的表现。Joona Aalto 吸收了这些最新成果，将求解内核进一步升级融合，并把项目正式更名为 **[Avian](https://github.com/Jondolf/avian)**（包含 `avian2d` 与 `avian3d`），如今已成为整个 Bevy 社区生态最繁荣的原生物理引擎。

---

## 实战选型指南：主流物理引擎全景对比与项目决策

走完从零手写物理引擎的全程，你已经看清了物理引擎黑盒里的每一颗齿轮。在实际立项做下一款游戏、机器人仿真或科研原型时，你该如何从当今主流物理引擎中挑出最合适的那一款？下面这张全景对比表浓缩了各大引擎的架构底牌与看家本领：

| 物理引擎 | 语言与生态 | 核心求解器架构 | 看家强项与杀手锏 | 最契合的项目场景 |
| :--- | :--- | :--- | :--- | :--- |
| **`Avian` (`avian2d` / `avian3d`)** | 纯 Rust（原生 Bevy ECS） | 子步化 TGS Soft / XPBD 思想融合 + `Parry` 几何库 | 100% 纯正 Bevy 组件与调度体验，API 极其亲切，内置空间查询、岛休眠与 Gizmos 调试 | **所有使用 Bevy 开发 2D / 3D 独立游戏与原型的首选** |
| **`Rapier` (`rapier2d` / `rapier3d`)** | 纯 Rust（支持 Bevy / JS WASM） | 速度脉冲求解器（Sequential Impulse / TGS）+ 可选 Featherstone 多体关节 | 开启 `enhanced-determinism` 即可获得**严格跨平台（x86/ARM/WASM）比特级确定性**；WASM 体积与性能极佳 | 跨平台联机回滚对战游戏、Web 端物理游戏、需要约化坐标机械臂的 Rust 项目 |
| **`Box2D v3`** | C17（全语言绑定） | 多核图着色 SIMD + `TGS Soft` 子步软约束求解器 | 二维刚体物理二十年黄金标杆；Erin Catto 重写 v3 后在数千 2D 刚体堆叠与稳定性上几乎无可匹敌 | C/C++ 自研 2D 引擎、对 2D 物理手感与高密度堆叠性能要求极致的商业游戏 |
| **`Jolt Physics`** | C++17（Godot 4 默认 3D 物理） | 多核无锁作业图 + 顺序脉冲 + `CROSS_PLATFORM_DETERMINISTIC` | 专为《地平线：西之绝境》打造，16 核以上 CPU 并行扩展性极强，自带神级录像排查器 `JoltViewer` | 大型 3D 开放世界动作游戏、跨主机多核联机游戏、Godot 4 3D 项目 |
| **`NVIDIA PhysX 5`** | C++ / CUDA（Unity & Unreal 底座） | `TGS` 刚体求解 + Featherstone 铰接体 + **GPU XPBD** 柔体/布料/流体 | 业内最成熟的商业级全能巨无霸，支持 GPU 显卡直接加速上百万粒子、布料与有限元软体交互 | Unreal / Unity 3D 商业大作、大规模破坏、刚体与布料/流体同场耦合 |
| **`MuJoCo`** | C / Python（DeepMind 开源） | 广义约化坐标（Generalized Coordinates）+ 凸优化全维摩擦锥 | 关节永远零拉伸，接触力连续可微、支持五维/六维滚动与扭转摩擦，吞吐量极高 | **机器人控制、强化学习（RL）策略训练、生物力学与灵巧手抓取仿真** |
| **自研定制 XPBD（`bevy_newton` 路线）** | 任意语言（~1,500 行代码） | 位置直接投影 + 柔度 $\tilde{\alpha} = \alpha / h^2$ + 高频子步 | 零黑盒、代码极短，想改引力场、做非欧空间传送门、绳索软体或特殊玩法规则随手就能改 | 玩法高度特化的创意独立游戏（如《Noita》式像素物理、软体解谜）、教学与快速算法验证 |

```admonish info title="读完本书后，下一步去哪儿继续深造？"
当你亲手写完并推演过 `bevy_newton` 的每一行公式与系统后，再去读工业引擎源码和前沿论文，会发现它们不再是天书，而是老朋友的升级版：

1. **论文必读三部曲**：
   - Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*（柔度 $\tilde{\alpha}$ 的原始出处）；
   - Miles Macklin et al. (2019), *Small Steps in Physics Simulation*（从数学收敛谱证明为什么子步法全面碾压传统单步多迭代法）；
   - Matthias Müller et al. (2020), *Detailed Rigid Body Simulation with Extended Position Based Dynamics*（本书第 5、7、8 章刚体广义逆质量、静/动摩擦分工与关节阻尼的直接蓝本）。
2. **Erin Catto 的 Box2D v3 求解器笔记（*Solver2D*）**：看看现代脉冲求解器（TGS Soft）与 XPBD 是如何殊途同归、在软约束频域参数（赫兹频率 $\omega$ 与阻尼比 $\zeta$）上走到一起的。
3. **直接翻开 `avian2d` 源码**：去看看它的 `BroadPhasePlugin`、`IslandPlugin` 和约束求解器是如何在纯 Bevy ECS 里组织多核调度的——里面的 `Position`、`Rotation(cos, sin)`、`PreviousPosition`、`SubstepSchedule`，全是你已经亲手造过的老熟人！
```

---

## 毕业动手挑战

1. **亲眼验证“跨子步刚度不变性”**：
   打开 `examples/part8_joints_compliance.rs`，在 `App::new()` 中插入 `.insert_resource(SubstepCount(4))` 运行一次，用 `K` 保存悬索桥承重稳定后的 JSON 快照记录中心第 4 块桥板的最终 `pos.y`；再改成 `.insert_resource(SubstepCount(24))`（子步数相差 **6 倍**！）重新运行——对比两次静止后桥面下垂的高度差是否在毫米级以内！再试着故意把 `solve_distance_joints` 里的 `alpha_tilde = alpha * inv_h2` 改成不除以 $h^2$ 的固定常数，亲眼看看失去 $\Delta t_{\text{sub}}^2$ 缩放后桥面是如何随子步数剧烈变硬的。
2. **打造“超载断裂悬索桥（Breakable Joints）”**：
   XPBD 还有一个免费赠送的超能力——`joint.lambda` 直接告诉你当前这根弹簧或绳索承受了多大的真实物理拉力：$F = \frac{|\text{joint.lambda}|}{\Delta t_{\text{sub}}^2}$（单位：牛顿 $\text{N}$）！在 `solve_distance_joints` 之后加一个短短 10 行的系统：当某根桥索的拉力超过断裂阈值（例如 `180.0 N`）时，直接 `commands.entity(joint_entity).despawn()`。运行示例，用鼠标左键把一颗超重炮弹狠狠砸向桥中心，欣赏悬索桥从中间崩断、两侧桥板挂在石墩上摇晃的物理演出！
3. **50 行代码实现空间哈希宽相**：
   打开 `src/collision.rs` 中的 `collect_collision_pairs`，用 `std::collections::HashMap<(i32, i32), SmallVec<[usize; 8]>>`（或 `Vec<usize>`）按格子尺寸 `cell_size = 2.0` 把每个刚体的 `Aabb` 映射到覆盖的整数格点 `(x_min..=x_max, y_min..=y_max)`，再对同格候选对去重并检测 `aabb_a.intersects(&aabb_b)`。往弹珠倾泻场景里一口气生成 2,000 颗弹珠，对比改造前后的帧率跃升！
