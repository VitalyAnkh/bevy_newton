# 柔度约束（Compliance）与引擎架构演进

<!-- toc -->

到上一章跑通三坡道摩擦实验室为止，我们手敲出来的引擎已经能处理碰撞、堆叠、旋转、单步快照与库仑摩擦。但有一个从序章留到现在的悬念还没揭晓：**我们的引擎名叫 XPBD（Extended Position-Based Dynamics），可前七章解所有碰撞约束时都是把穿透一刀推回零——那个代表“Extended（扩展）”的字母 X，到底体现在哪一行代码里？**

答案只有两个字：**柔度（Compliance，$\alpha$）**。只要给位置求解器的分母添上一项经过子步时长平方缩放的 $\tilde{\alpha} = \alpha / \Delta t_{\text{sub}}^2$，同一套位置约束代码既能模拟绝对不许拉长的刚性铁链（$\alpha = 0$），又能模拟以真实牛顿每米（$\text{N/m}$）标定的胡克弹簧（$\alpha = 1/k$），彻底治好早期位置动力学（PBD）“改一下帧率或子步数，弹簧软硬就跟着乱变”的顽疾。

### 本章手敲路线图

在全书最后一章，我们将先分 3 步亲手敲完引擎的最后一块核心拼图——柔度与双体距离关节，再在 Step 4 站在全局高度看清万人同屏工业引擎的演进全貌：
1. **Step 1 — 推导柔度 $\tilde{\alpha}$ 并手敲 `Compliance`、`DistanceJoint` 与关节快照重映射**：从胡克定律推出 XPBD 统一更新方程（对照第 1、5 章硬约束公式），在 `src/components.rs` 中敲入柔度与关节组件，兑现第 6 章的 `JointSnapshot` 数组下标重映射伏笔，并在 `src/integrator.rs` 中重置每子步 `joint.lambda = 0.0`；
2. **Step 2 — 逐行手敲关节位置求解，并从“平动阻尼爆炸 v1”迭代到“轴向旋转阻尼 v2”**：在 `src/solver.rs` 中敲出 `solve_distance_joints`，再亲历朴素关节阻尼 `v1` 的“单摆泡糖浆 + 细长桥板端头 `4×` 转动过冲炸桥”现场，重构出物理严密的轴向广义逆质量阻尼 `v2`，并手算验证跨帧率刚度不变性；
3. **Step 3 — 手敲混沌铁链摆与七板悬索桥（`examples/part8_joints_compliance.rs`）**：同屏运行刚性三节摆（$\alpha = 0$）与 $k = 450\,\text{N/m}$ 弹性悬索桥承重缓冲实验；
4. **Step 4 — 迈向万人同屏与主流物理引擎生态全景**：剖析宽相空间哈希 / 动态 BVH、连通岛休眠与扫掠 CCD，对比 `(Hz, ζ)` 频域软约束与 Featherstone 约化坐标机械臂，并奉上七大物理引擎实战选型指南。

![XPBD 柔度悬索桥、刚性链摆与物理引擎架构演进](images/ch08-avian-evolution.png)

---

## Step 1：把“X”放进代码 —— 推导柔度并手敲 `Compliance` 与 `DistanceJoint`

### 1. 为什么早期 PBD 调不出跨帧率一致的弹簧？

在 [2007 年经典 PBD](https://matthias-research.github.io/pages/publications/posBasedDyn.pdf) 中，如果想把刚性距离约束 $C(\mathbf{p}_a, \mathbf{p}_b) = \|\mathbf{p}_b - \mathbf{p}_a\| - L_0 = 0$ 变软做成弹簧，做法是给位置拉回量直接乘一个无量纲系数 $s \in (0, 1]$（比如 $s = 0.2$，每次消除 $20\%$ 伸长）：
- 每帧跑 **1 个子步**时，残余伸长保留 $(1 - 0.2)^1 = 80\%$，手感软弹；
- 可一旦为了稳住旁边的木箱塔把 `SubstepCount` 改成 `12`，同一帧内连乘 12 次后残余伸长暴跌到 $(1 - 0.2)^{12} \approx 6.87\%$——软悬索桥瞬间绷成了死硬的钢筋！换台 120 Hz 显示器或改个步长，全游戏的弹簧硬度又得推倒重调。

2016 年，[Macklin 与 Müller](https://mmacklin.com/xpbd.pdf) 从胡克弹性势能 $U(\mathbf{x}) = \frac{1}{2} k C(\mathbf{x})^2$ 出发给出了根治方案。为了避免刚性铁杆（$k \to \infty$）在浮点数里溢出成 `f32::INFINITY` 和 `NaN`，XPBD 改存刚度 $k$ 的倒数——**柔度**（Compliance）$\alpha = \frac{1}{k}$（单位 $\text{m/N}$）：刚性铁杆就是干干净净的 $\alpha = 0.0$，而 $k = 500\,\text{N/m}$ 的弹簧就是 $\alpha = 0.002\,\text{m/N}$。

由弹性恢复力 $\mathbf{F}_c = -\nabla U^T = -\frac{1}{\alpha} C(\mathbf{x}) \nabla C^T$ 与隐式位置积分约束力 $\mathbf{F}_c = \frac{\lambda}{h^2} \nabla C^T$（其中 $h = \Delta t_{\text{sub}}$）相等，立刻得到耦合方程 $C(\mathbf{x}) + \tilde{\alpha} \lambda = 0$，其中**时间步归一化柔度**为：
$$\tilde{\alpha} = \frac{\alpha}{\Delta t_{\text{sub}}^2} \qquad (\text{单位: }\text{kg}^{-1}\text{，与逆质量 } w \text{ 量纲完全一致！})$$

对新状态 $C(\mathbf{x} + \Delta \mathbf{x}) + \tilde{\alpha}(\lambda + \Delta \lambda) = 0$ 做一阶泰勒线性化，代入广义逆质量位移关系 $\nabla C \, \Delta \mathbf{x} = (w_a + w_b) \Delta \lambda$，一行移项即得 **XPBD 核心更新方程**：
$$\Delta \lambda = \frac{-C(\mathbf{x}) - \tilde{\alpha} \lambda}{w_a + w_b + \tilde{\alpha}}, \qquad \lambda \leftarrow \lambda + \Delta \lambda$$

把这行代码跟我们从第 1 章一路写到第 7 章的硬约束代码并排摆在一起，全书前后的大一统豁然开朗：

```rust
// 第 1～7 章的传统硬约束 PBD 公式（无限刚度，α = 0）：
let delta_lambda = -c / (w_a + w_b);

// 第 8 章的完整 XPBD 统一公式（仅多出归一化柔度 α̃ = α / h² 这一项！）：
let delta_lambda = (-c - alpha_tilde * joint.lambda) / (w_a + w_b + alpha_tilde);
```

- 当 $\alpha = 0$ 时 $\tilde{\alpha} = 0$，第二行逐字退化回前七章的硬约束公式 $\Delta \lambda = \frac{-C}{w_a + w_b}$；
- 当 $\alpha > 0$ 且子步变细（$h \to h/2$）时，分母里的 $\tilde{\alpha} = \alpha / h^2$ 自动放大 **4 倍**，把单步拉回量同比例缩小，确保物理恢复力 $F = \lambda / h^2$ 始终锚定在真实的 $-k C$ 上（同一项 `alpha_tilde` 甚至可以直接加进 `solve_positions` 的法向碰撞分母里，把硬地板变成软蹦床）！

![朴素 PBD 刚度陷阱 vs XPBD 柔度帧率无关性与距离关节几何](images/svg/ch08-pbd-vs-xpbd-invariance.svg)

### 2. 在 `src/components.rs` 中手敲 `Compliance` 与 `DistanceJoint`

打开 `src/components.rs`，敲入柔度组件 `Compliance` 与支持任意局部力臂锚点的双体距离关节 `DistanceJoint`：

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

impl DistanceJoint {
    #[inline]
    pub fn new(entity_a: Entity, entity_b: Entity, rest_length: f32) -> Self {
        Self {
            entity_a,
            entity_b,
            local_anchor_a: Vec2::ZERO,
            local_anchor_b: Vec2::ZERO,
            rest_length: rest_length.max(0.0),
            damping: 0.0,
            lambda: 0.0,
        }
    }

    #[inline]
    pub fn with_anchors(mut self, anchor_a: Vec2, anchor_b: Vec2) -> Self {
        self.local_anchor_a = anchor_a;
        self.local_anchor_b = anchor_b;
        self
    }

    #[inline]
    pub fn with_damping(mut self, damping: f32) -> Self {
        self.damping = damping.max(0.0);
        self
    }
}
```

利用 [Bevy 0.20](https://bevyengine.org/) 的 `#[require(Compliance)]`，只生成 `DistanceJoint::new(a, b, 1.45)` 时会自动挂载默认的 `Compliance(0.0)`（刚性铁链）；同时附上 `Compliance::from_stiffness(450.0)` 就立刻变成标定好的物理弹簧！

顺手兑现我们在**第 6 章 Step 3** 埋下的那个快照伏笔：注意看 `DistanceJoint` 里存的是 `entity_a: Entity` 和 `entity_b: Entity`！因为按 `L` 读档时旧实体被销毁、新实体重生后 `(index, generation)` 里的代数已经加 1，打开 `src/debug.rs` 给 `BodySnapshot` 补上第 16 个字段 `pub compliance: f32` 的同时，我们定义一个**把裸 `Entity` 重映射为有序刚体数组下标 `usize`** 的 `JointSnapshot`（并在 `draw_physics_gizmos` 里补上金色关节连线开关 `show_joints`）：

```rust
/// [`DistanceJoint`] 的可序列化快照结构，通过数组下标引用 [`PhysicsSnapshot::bodies`] 中的刚体。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointSnapshot {
    pub body_a: usize, // <-- 兑现 Ch 06 伏笔：存有序 bodies 数组下标，绝不存裸 Entity！
    pub body_b: usize,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
    pub compliance: f32,
}
```

存档 `capture` 时用 `entity_list.iter().position(|(e, _)| *e == joint.entity_a)` 查出下标，读档 `restore` 时再用 `spawned_entities[j.body_a]` 重新挂接——无论按多少次 `K` / `L` 甚至重启进程读档，整座悬索桥的关节连接都不会断掉一根！

### 3. 在 `src/integrator.rs` 中重置每个子步的 `joint.lambda`

打开 `src/integrator.rs`，给 `integrate` 系统加一个 `mut joints: Query<&mut DistanceJoint>` 参数，在每个子步最开头把 `lambda` 清零：

```rust
    // 每个新子步开始时，将当步累积拉格朗日乘子归零！
    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }
```

```admonish warning title="千万别漏掉每个子步开头的 joint.lambda = 0.0 重置！"
公式分子里的 $-\tilde{\alpha} \lambda$ 跟踪的是**当前单个子步之内**多轮求解迭代所累积的总乘子，绝不是跨时间步永久累加的历史总和！如果漏掉这三行清零代码，上一子步的拉力会作为错误负反馈带进下一子步，让整座悬索桥像失控活塞一样剧烈自激震荡。
```

---

## Step 2：手敲关节位置求解与轴向旋转速度阻尼（`src/solver.rs`）

### 1. 手敲 `solve_distance_joints` 并逐行核对符号

打开 `src/solver.rs`（并在 `src/lib.rs` 的 `SubstepSet::SolvePositions` 中将它串在碰撞求解后面：`(solve_positions, solve_distance_joints).chain()`），敲入完整的位置求解函数：

```rust
#[allow(clippy::type_complexity)]
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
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
            effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());

        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        // 1. 将局部锚点旋转到世界空间，求两锚点当前距离 len 与轴向单位向量 dir (A -> B)
        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let world_a = a.0.0 + r_a;
        let world_b = b.0.0 + r_b;

        let diff = world_b - world_a;
        let len = diff.length();
        let dir = if len > 1e-8 { diff / len } else { Vec2::Y };

        // 2. 计算伸长偏差 C = len - L_0 与归一化柔度 α̃ = α / h²
        let c = len - joint.rest_length;
        let alpha = compliance.map_or(0.0, |comp| comp.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;

        // 3. 计入两侧锚点力臂转动效应的广义逆质量 w_a + w_b
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let denom = w_a + w_b + alpha_tilde;
        if denom <= 1e-12 {
            continue;
        }

        let delta_lambda = (-c - alpha_tilde * joint.lambda) / denom;
        joint.lambda += delta_lambda;

        // 4. 梯度满足 ∇_{p_a} C = -dir, ∇_{p_b} C = +dir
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

手推一遍正负号确认绝无反号：
- `diff = world_b - world_a`，所以 `dir` 从 **$A$ 指向 $B$**。
- 当弹簧被拉长时（`len > rest_length`），$c > 0$，算出的 `delta_lambda < 0`，因此 `impulse = delta_lambda * dir` 指向 **$-dir$（即从 $B$ 指回 $A$）**。
- 执行 `a.0.0 -= inv_mass_a * impulse`（负负得正，把 $A$ 拉向 $+dir$ 靠近 $B$！）和 `b.0.0 += inv_mass_b * impulse`（把 $B$ 拉向 $-dir$ 靠近 $A$！）；同理当弹簧被压缩（$c < 0$）时自动把两端往外推开！

### 2. 从“朴素阻尼炸桥（v1）”重构到“轴向旋转速度阻尼（v2）”

理想的胡克弹簧没有能量损耗，重球砸上悬索桥后桥面会没完没了地上下颤动。因此我们要在 `solve_velocities`（`src/solver.rs` 末尾）为 `damping > 0.0` 的关节加上速度阻尼。

几乎所有第一次手写关节阻尼的开发者，都会直觉地敲出下面这 4 行**第一版朴素阻尼代码（`v1`）**——算出两锚点的相对速度向量 `v_rel`，再除以两物体的逆质量之和：

```rust
        // 第一版尝试（v1）：直接阻尼二维相对速度向量，且分母只除以平动逆质量之和
        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_rel * factor) / (inv_mass_a + inv_mass_b); // <-- 两颗物理地雷全藏在这一行！
```

把这段 `v1` 放进引擎运行链摆与悬索桥，屏幕上当场就会爆出**两个诡异至极的物理故障**：

1. **故障现象一（单摆像泡在浓糖浆里）**：左侧刚性三节摆明明设置的是刚性铁链（连杆长度丝毫没有伸缩），只开了微弱的 `damping = 0.2`，摆锤却像沉在水底一样摆两下就停死了！
   - **病根**：摆锤绕锚点做圆周运动时，速度方向**垂直于**连杆轴向 `dir`（轴向伸缩速度其实为 `0`）！`v1` 不分青红皂白把整个二维 `v_rel` 全刹掉了，连垂直于连杆的自由圆周摆动也一起扼杀了。
2. **故障现象二（细长桥板端头 `4×` 转动过冲炸桥！）**：右侧 7 块细长木板搭成的悬索桥，只要阻尼系数调大一点（或子步数调低一点使 `factor > 0.25`），重球一落上桥面，**整座木桥瞬间剧烈抽搐，一秒钟之内原地炸飞上天**！
   - **算笔真账拆穿病根**：设细长桥板宽 $W$、薄厚可忽略，转动惯量 $I \approx \frac{1}{12} m W^2$。桥索绑在木板最右端边缘 $r_x = W/2$，当桥面上下振动（力沿竖直方向 $\mathbf{d} = (0, 1)$）时，$r_a \times \mathbf{d} = W/2$。代入包含转动效应的真实广义逆质量 `generalized_inverse_mass`：
     $$w_a = \frac{1}{m} + \frac{1}{I}\left(\frac{W}{2}\right)^2 = \frac{1}{m} + \frac{12}{m W^2}\cdot\frac{W^2}{4} = \frac{1}{m} + \frac{3}{m} = \mathbf{\frac{4}{m}}$$
     看到了吗？！**拽动细长木板的端头让它翘起来，比平移整块木板容易整整 4 倍（$w_a = 4 m^{-1}$）！** `v1` 的分母只除以平动逆质量 $1/m$，算出来的阻尼冲量比真正把端头刹停所需的冲量**足足大了 4 倍**！一旦 `factor > 0.25`，这一下“四倍重锤”不仅把端头速度刹过零点，还会以最高 **3 倍反向角速度**把木板猛抽回去——每个子步都在凭空往桥里泵入动能！

看清这两颗地雷后，把 `v1` 重构为正式版**轴向旋转速度阻尼**（`v2`）只需精准修正两行：

```rust
    // 位于 solve_velocities 末尾（v2 正式版）：对带有 damping > 0 的距离关节施加轴向旋转速度阻尼
    for joint in &joints {
        if joint.damping <= 0.0 || joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };
        // ... (读取 inv_mass, inv_inertia, pos_a, pos_b, rot_a, rot_b)

        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let diff = (pos_b + r_b) - (pos_a + r_a);
        let len = diff.length();
        if len <= 1e-8 {
            continue;
        }
        let dir = diff / len;

        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        // <-- v2 修复 1：严格投影到关节轴向 dir，绝不干扰垂直方向的单摆自由摆动！
        let v_axial = v_rel.dot(dir);

        // <-- v2 修复 2：分母使用计入力臂转动惯量的广义逆质量 w_a + w_b，根除 4× 转动过冲！
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let w_sum = w_a + w_b;
        if w_sum <= 1e-12 {
            continue;
        }

        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_axial * factor / w_sum) * dir;

        vel_a += inv_mass_a * impulse;
        vel_b -= inv_mass_b * impulse;
        ang_vel_a += inv_inertia_a * cross_2d(r_a, impulse);
        ang_vel_b -= inv_inertia_b * cross_2d(r_b, impulse);
        // ... (写回 vel 与 ang_vel 组件)
    }
```

换上 `v2` 后，单摆在切向自由顺滑甩动，而 7 板悬索桥在任何长宽比与阻尼系数下都稳稳耗散冲击、绝不过冲！

---

### 手算数值验证：$k = 500\,\text{N/m}$ 弹簧跨帧率与子步数的刚度不变性

拿弹簧刚度 $k = 500\,\text{N/m}$（$\alpha = 0.002\,\text{m/N}$）、上端固定（$w_a = 0$）、下端挂 $m = 2.0\,\text{kg}$ 重球（球心连接 $w_b = 0.5\,\text{kg}^{-1}$）、当前拉长 $C = +0.10\,\text{m}$（胡克解析解拉力 $F_{\text{exact}} = -500 \times 0.10 = \mathbf{-50.0\,\text{N}}$）代入 `solve_distance_joints` 核对三种极端步长配置（初态 $\lambda = 0$）：

1. **60 Hz × 12 子步（`bevy_newton` 默认，$h = 1/720\,\text{s}$）**：
   $\tilde{\alpha} = 0.002 \times 720^2 = 1036.80\,\text{kg}^{-1}$，$\Delta \lambda = \frac{-0.10}{0.5 + 1036.80} \approx -9.64041 \times 10^{-5}\,\text{kg}\cdot\text{m}$，换算物理恢复力 $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9759\,\text{N}}$（误差 $< 0.05\%$！）。
2. **120 Hz × 12 子步（高刷屏，$h = 1/1440\,\text{s}$）**：
   $\tilde{\alpha}$ 自动翻 4 倍至 $4147.20\,\text{kg}^{-1}$，$\Delta \lambda \approx -2.41097 \times 10^{-5}\,\text{kg}\cdot\text{m}$，物理恢复力 $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9940\,\text{N}}$！
3. **60 Hz × 1 单子步（粗糙步长放大 12 倍，$h = 1/60\,\text{s}$）**：
   $\tilde{\alpha} = 7.20\,\text{kg}^{-1}$，$F_{\text{eff}} = \mathbf{-46.7532\,\text{N}}$——依然稳锁在同一量级；且在地球重力 $g = 9.81\,\text{m/s}^2$ 下静止时，**三种配置最终平衡下垂量全部精确收敛到 $\Delta y_{\text{eq}} = \frac{mg}{k} = \frac{2 \times 9.81}{500} = 3.924\,\text{cm}$**！

---

## Step 3：手敲铁链摆与七板弹性悬索桥（`examples/part8_joints_compliance.rs`）

现在创建 `examples/part8_joints_compliance.rs`，在窗口左侧挂一条 `Compliance::RIGID`（$\alpha = 0$）三节刚性混沌摆，在右侧用 `Compliance::from_stiffness(450.0)` 把 7 块桥板首尾相连搭在两座静态石墩之间：

```rust
    // 1. 左侧：三节刚性铁链摆 (Compliance::RIGID, α = 0.0)
    for i in 1..=3 {
        let bob_pos = pivot_pos + Vec2::new(link_len * (i as f32), 0.0);
        let bob = commands.spawn((
            Mesh2d(bob_mesh.clone()),
            MeshMaterial2d(pendulum_mat.clone()),
            DynamicCircleBuilder::new(0.28).pos(bob_pos).mass(1.2).restitution(0.4).build(),
        )).id();
        commands.spawn((
            DistanceJoint::new(prev_entity, bob, link_len).with_damping(0.2),
            Compliance::RIGID,
        ));
        prev_entity = bob;
    }

    // 2. 右侧：7 板胡克弹簧悬索桥 (k = 450 N/m, α = 1 / 450 m/N)
    let half_w = plank_size.x * 0.5;
    let spring_compliance = Compliance::from_stiffness(450.0);
    let mut prev_node = left_post;
    let mut prev_right_anchor = Vec2::new(0.25, 0.0);

    for i in 0..7 {
        let p_pos = left_post_pos + Vec2::new(((i + 1) as f32) * step_x, 0.0);
        let plank = commands.spawn((
            Mesh2d(plank_mesh.clone()),
            MeshMaterial2d(plank_mat.clone()),
            DynamicBoxBuilder::new(plank_size).pos(p_pos).mass(0.9).restitution(0.15).friction_coeff(0.7).build(),
        )).id();

        // 将上一节点的右端锚点连到当前桥板的左端锚点 (-half_w, 0)
        commands.spawn((
            DistanceJoint::new(prev_node, plank, gap)
                .with_anchors(prev_right_anchor, Vec2::new(-half_w, 0.0))
                .with_damping(2.5),
            spring_compliance,
        ));
        prev_node = plank;
        prev_right_anchor = Vec2::new(half_w, 0.0);
    }
    // 再补最后一根弹簧连上右侧石墩 right_post，并在桥面上方释放两颗 2.4 kg 重球！
```

运行我们的收官演示：

```bash
cargo run --example part8_joints_compliance
```

看着左侧三节铁链毫无拉伸地狂野甩动，而右侧两颗 $2.4\,\text{kg}$ 的重球砸上悬索桥时，7 块木板顺着金色关节锚点连成的悬链线柔性下沉、耗散震动并托住重球——恭喜你！到这里为止，你已经从零手敲出了一台完整支持刚体碰撞、子步堆叠、SAT 裁剪、二维旋量、单步快照、库仑摩擦与柔度关节的 2D XPBD 物理引擎！

```admonish note title="对照 bevy_newton 仓库完整源码"
- 柔度与距离关节组件：`src/components.rs`（`Compliance`、`DistanceJoint`）及 `src/integrator.rs`（`joint.lambda = 0.0`）
- 关节位置与轴向阻尼求解：`src/solver.rs`（`solve_distance_joints`、`solve_velocities` 第 3 段）
- 链摆与悬索桥演示：`examples/part8_joints_compliance.rs`（运行 `cargo run --example part8_joints_compliance`）
```

---

## Step 4：延伸视野 —— 工业引擎软约束、多体关节、万人同屏架构与实战选型

亲手造完这台千余行代码的麻雀引擎后，我们最后把视野彻底打开，看看商业物理引擎是如何在我们这套骨架上长成参天大树的。

### 1. 工业引擎软约束调参：XPBD 柔度 $\alpha$ vs 谐振子 `(Hz, ζ)`

直接填刚度 $k = 500\,\text{N/m}$ 对策划有个痛点：$k$ 给 $10\,\text{kg}$ 卡丁车当悬挂正好，直接复制到 $2{,}000\,\text{kg}$ 重卡上车体就会下陷 $\Delta y = mg/k = 39.2\,\text{m}$ 瘫在地上！为此，[Erin Catto](https://box2d.org/publications/) 在 [**Box2D v2/v3**](https://box2d.org/)（`TGS Soft`）、[**Rapier**](https://rapier.rs/)（`SpringParameters`）与 [**Avian**](https://github.com/Jondolf/avian) 中改用阻尼谐振子的两个**与质量无关**的旋钮：**固有频率 $f_{\text{Hz}}$**（每秒振动次数，如 `2 Hz` 软轿车、`10 Hz` 硬跑车）与**阻尼比 $\zeta$**（$\zeta = 1.0$ 临界阻尼最快回稳且零过冲）。给定等效质量 $m_{\text{eff}} = (w_a + w_b)^{-1}$ 和 $\omega_n = 2\pi f_{\text{Hz}}$，它与 XPBD 柔度 $\alpha$ 只差一行换算：
$$k = m_{\text{eff}} \omega_n^2 = \frac{(2\pi f_{\text{Hz}})^2}{w_a + w_b} \quad \Longrightarrow \quad \alpha = \frac{1}{k} = \frac{w_a + w_b}{(2\pi f_{\text{Hz}})^2}, \qquad c_{\text{damp}} = 2 \zeta m_{\text{eff}} \omega_n$$
代入刚才手算的 $m_{\text{eff}} = 2\,\text{kg}, k = 500\,\text{N/m}$，正好对应 $f_{\text{Hz}} \approx 2.516\,\text{Hz}$！

![朴素 PBD 刚度漂移与 XPBD 柔度阻尼振荡响应曲线对比](images/svg/xpbd-spring-response-curves.svg)

### 2. 关节动物园与约化广义坐标（Featherstone 多体树）

商业引擎里的十几种关节，本质上都是从二维自由刚体的 **3 个自由度**（DoF：$x, y, \theta$；三维为 6 DoF）中拿走若干自由度：
- **距离关节（`DistanceJoint`）**：锁 1 个自由度（定长 $L_0$）；
- **旋转铰链（Revolute / Hinge，车轮、布娃娃膝盖）**：令两锚点完全重合 $\mathbf{c}_b - \mathbf{c}_a = \mathbf{0}$，二维锁 2 个自由度，只留 1 个相对旋转角（常配防反折的**角度限位 Angle Limits** 与驱动**马达 Motor**）；
- **滑轨关节（Prismatic / Slider，液压杆、电梯）**：锁死相对转角与侧移，只留沿导轨轴向的 1 个平移自由度；
- **焊接关节（Fixed / Weld，可破坏装甲板）**：锁死全部 3 个自由度，内力 $|\lambda| / h^2$ 超标即销毁关节实现受力断裂。

但像 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)、`Box2D`、`Jolt`、`Avian` 这样每个零件独立存 $(x, y, \theta)$ 再靠迭代把脱臼铰链拉回来的**最大坐标法**（Maximal Coordinates），在遇到“$0.5\,\text{kg}$ 机械手腕吊起 $500\,\text{kg}$ 巨石”时仍会出现关节被拉出缝隙。为此，[**MuJoCo**](https://mujoco.org/)、[**PhysX**](https://github.com/NVIDIA-Omniverse/PhysX)（`PxArticulationReducedCoordinate`）、[**Bullet**](https://github.com/bulletphysics/bullet3)（`btMultiBody`）与 [**Rapier**](https://rapier.rs/)（`MultibodyJoint`）引入了 [**Roy Featherstone 铰接体算法**](https://link.springer.com/book/10.1007/978-1-4899-7560-7)（ABA，约化广义坐标 Reduced Coordinates）：7 轴机械臂直接只存 **7 个关节转角 $(q_1, \dots, q_7)$**，在 $O(N_{\text{links}})$ 时间内精确递推整棵骨骼树——坐标系里压根不存在“关节脱臼”这个自由度，因此在任意悬殊质量比下都能做到数学级零拉伸！

### 3. 从 100 刚体扩到 10,000 刚体：三大性能基建

打开 `src/collision.rs` 看 `collect_collision_pairs` 的双重循环：100 个刚体只需比对 $4{,}950$ 次 **AABB**（Axis-Aligned Bounding Box，轴对齐不旋转外接矩形框），但 10,000 个刚体就会暴涨到每帧近 **5,000 万次**！迈向万人同屏需要补齐三块基石：

![XPBD 柔度弹簧与空间哈希宽相加速网格](images/svg/xpbd-compliance-broadphase.svg)

1. **空间加速宽相（Spatial Hash 与动态 BVH / SAP）**：要么把平面划成网格做**空间哈希**，只测同格邻居；要么构建**动态层次包围盒树**（BVH，Bounding Volume Hierarchy——大盒套小盒的二叉树，父盒不交则整棵子树剪枝）或**扫掠裁剪**（SAP，Sweep and Prune——坐标轴有序区间插入排序），把 $O(N^2)$ 压到 $O(N \log N)$ 乃至 $O(N)$，同时顺带加速射线检测。
2. **连通岛休眠（`Sleeping`）与图着色 SIMD 并行**：以活跃接触/关节为边切分连通**模拟岛屿（Islands）**；整座岛静止超 0.5 秒即标记 `Sleeping` 跳过积分与求解（CPU 开销归零），被外物碰触再唤醒。不同活跃岛可多线程并行；超大单岛则通过**图着色**（Graph Coloring）把互不共用刚体的接触分进同色批次，用 **SIMD**（单指令多数据流硬件向量寄存器）一次并行解算 4~8 个接触。
3. **连续碰撞检测（Swept CCD 与 TOI）**：针对 $800\,\text{m/s}$ 的超高速细子弹，沿连续轨迹线段 $[\mathbf{p}_{\text{prev}}, \mathbf{p}]$ 做形状扫掠求最早**撞击时刻（TOI，Time of Impact $\in [0, 1]$）**，或提前注入推测性接触（Speculative Contacts）彻底封死穿墙。

![旋转刚体世界空间胖 AABB 包络与宽相-窄相两级裁剪管线](images/svg/aabb-broadphase-pruning.svg)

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

### 4. 从 Johan Helsing 到 Avian，以及主流物理引擎实战选型表

2022 年初，[**Johan Helsing**](https://johanhelsing.studio/) 受 XPBD 论文启发写下了 [`johanhelsing/bevy_xpbd`](https://johanhelsing.studio/posts/bevy-xpbd/) 博客连载；芬兰开发者 [**Joona Aalto**](https://joonaa.dev/)（`Jondolf`）接过火炬打造了生产级 2D/3D Bevy 物理引擎，并在融合了 Box2D v3 的 **TGS Soft**（时序高斯-赛德尔子步软脉冲）思想后正式更名为 [**Avian**](https://github.com/Jondolf/avian)（`avian2d` / `avian3d`）。

当你开启下一个真实项目时，可按下面这张全景选型表拍板：

| 物理引擎 | 语言与生态 | 核心求解器架构 | 看家强项与杀手锏 | 最契合的项目场景 |
| :--- | :--- | :--- | :--- | :--- |
| [**`Avian`**](https://github.com/Jondolf/avian) (`avian2d` / `avian3d`) | 纯 Rust（原生 [Bevy](https://bevyengine.org/) ECS） | 子步化 TGS Soft / XPBD + [`Parry`](https://parry.rs/) 几何库 | 纯正 Bevy 组件与调度体验，内置空间查询、岛休眠与 Gizmos 调试 | **所有使用 Bevy 开发 2D / 3D 游戏的默认首选** |
| [**`Rapier`**](https://rapier.rs/) (`rapier2d` / `rapier3d`) | 纯 Rust（Bevy / 独立 / WASM） | 顺序脉冲 / TGS + 可选 Featherstone 多体关节 | `enhanced-determinism` 提供**严格跨平台**（x86/ARM/WASM）比特确定性 | 跨平台联机回滚对战、Web 物理游戏、需约化坐标机械臂的 Rust 项目 |
| [**`Box2D v3`**](https://box2d.org/) | C17（全语言绑定） | 多核图着色 SIMD + `TGS Soft` 子步软约束 | 二十年 2D 刚体标杆，数千 2D 刚体高密度堆叠速度与稳定性极强 | C/C++ 自研 2D 引擎、高密度 2D 商业动作与解谜游戏 |
| [**`Jolt Physics`**](https://github.com/jrouwe/JoltPhysics) | C++17（[Godot 4](https://godotengine.org/) 默认 3D） | 多核无锁作业图 + 顺序脉冲 + 跨平台确定性 | 《地平线：西之绝境》底座，16+ 核扩展性极佳，配 [`JoltViewer`](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/Architecture.md) 录像器 | 大型 3D 开放世界、跨主机多核联机游戏、Godot 4 3D 项目 |
| [**`NVIDIA PhysX 5`**](https://github.com/NVIDIA-Omniverse/PhysX) | C++ / CUDA（[Unity](https://unity.com/) & [Unreal](https://www.unrealengine.com/)） | `TGS` 刚体 + Featherstone + **GPU XPBD** 布料/流体 | 成熟商业巨无霸，支持 GPU 直接加速百万粒子、布料与软体耦合 | Unreal / Unity 3D 商业大作、大规模破坏与刚柔流耦合 |
| [**`MuJoCo`**](https://mujoco.org/) | C / Python（DeepMind 开源） | 广义约化坐标 + 凸优化五维/六维摩擦锥 | 关节永远零拉伸，接触可微、原生支持滚动/扭转摩擦，吞吐极高 | **机器人控制、强化学习（RL）训练、生物力学与灵巧手仿真** |
| **自研定制 XPBD**（[`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)） | 任意语言（~1,500 行代码） | 位置直接投影 + $\tilde{\alpha} = \alpha / h^2$ + 高频子步 | 零黑盒、极易魔改引力场、传送门、绳索软体或特化玩法规则 | 物理玩法高度特化的创意独立游戏、教学与快速算法原型 |

```admonish info title="读完本书后，下一步去哪儿继续深造？"
1. **XPBD 必读论文与教程**：[Macklin et al. (2016) *XPBD*](https://mmacklin.com/xpbd.pdf)（柔度 $\tilde{\alpha}$ 原始推导）、[Macklin et al. (2019) *Small Steps in Physics Simulation*](https://mmacklin.com/smallsteps.pdf)（子步收敛谱证明）、[Müller et al. (2020) *Detailed Rigid Body Simulation with XPBD*](https://matthias-research.github.io/pages/publications/PBDBodies.pdf)（本书刚体摩擦与关节直接蓝本）以及 [Matthias Müller 的 *Ten Minute Physics*](https://matthias-research.github.io/pages/tenMinutePhysics/)。
2. **[Erin Catto 的 *Solver2D*](https://box2d.org/posts/2024/02/solver2d/)（Box2D v3 设计笔记）**：精读现代子步脉冲求解器（TGS Soft）与 XPBD 的殊途同归。
3. **直接阅读 [`avian2d`](https://github.com/Jondolf/avian) 源码**：里面的 `Position`、`Rotation(cos, sin)`、`PreviousPosition` 与 `SubstepSchedule`，全是你已经亲手敲出来的老熟人！
```

---

## 毕业动手挑战

1. **实测“跨子步刚度不变性”**：
   在 `examples/part8_joints_compliance.rs` 中分别插入 `SubstepCount(4)` 与 `SubstepCount(24)`（子步相差 6 倍！），用 `K` 存档对比悬索桥稳定后第 4 块中心桥板的最终 `pos.y` 是否相差不到几毫米；再试着故意删掉 `alpha_tilde = alpha * inv_h2` 里的 `* inv_h2`，亲眼看看经典 PBD 随子步数变硬的顽疾。
2. **手敲“超载崩断悬索桥（Breakable Joints）”**：
   每个子步结束时，`joint.lambda` 直接给出了桥索承受的真实物理拉力 $F = |\text{joint.lambda}| / h^2$（单位：牛顿 $\text{N}$）！在 `solve_distance_joints` 之后写一个 10 行的小系统：一旦拉力超过 `180.0 N` 就 `commands.entity(joint_entity).despawn()`。用鼠标左键把重球狠砸向桥心，欣赏悬索桥从中崩断、向两侧石墩摆荡的演出！
3. **50 行代码升级空间哈希宽相**：
   打开 `src/collision.rs` 的 `collect_collision_pairs`，用 `HashMap<(i32, i32), Vec<usize>>` 按 `cell_size = 2.0` 把每个 `Aabb` 装进覆盖的整数格点再做去重判交，往第 2 章弹珠盆里一口气倒进 2,000 颗弹珠体验帧率飞跃！
