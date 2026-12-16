# 柔度约束（Compliance）与引擎架构演进

<!-- toc -->

到上一章跑通三坡道摩擦实验室为止，我们手敲出来的引擎已经能处理碰撞、堆叠、旋转、单步快照与库仑摩擦。但有一个从序章留到现在的悬念还没揭晓：**我们的引擎名叫 XPBD（Extended Position-Based Dynamics），可前七章解所有碰撞约束时都是把穿透一刀推回零——那个代表“Extended（扩展）”的字母 X，到底体现在哪一行代码里？**

答案只有两个字：**柔度（Compliance，$\alpha$）**。只要给位置求解器的分母添上一项经过子步时长平方缩放的 $\tilde{\alpha} = \alpha / \Delta t_{\text{sub}}^2$，同一套位置约束代码既能模拟绝对不许拉长的刚性铁链（$\alpha = 0$），又能模拟以真实牛顿每米（$\text{N/m}$）标定的胡克弹簧（$\alpha = 1/k$），彻底治好早期位置动力学（PBD）“改一下帧率或子步数，弹簧软硬就跟着乱变”的顽疾。

### 本章手敲路线图与目录结构

在全书收官之章，我们将按“先核心物理求解、后快照线框配套、最后架构升华”的脉络分 4 步推进：
1. **Step 1 — 推导柔度 $\tilde{\alpha}$，手敲 `Compliance`、`DistanceJoint` 与每子步乘子清零**：从胡克定律推出 XPBD 统一更新方程（对照第 1、5 章硬约束公式），在 `src/components.rs` 中敲入柔度与双体距离关节组件，并在 `src/integrator.rs` 中重置每子步 `joint.lambda = 0.0`；
2. **Step 2 — 逐行手敲关节位置求解、从“朴素阻尼炸桥 v1”迭代到“轴向旋转阻尼 v2”，并兑现快照重映射伏笔**：在 `src/solver.rs` 中敲出 `solve_distance_joints` 与轴向广义逆质量阻尼 `v2`，手算验证跨帧率刚度不变性，并在 `src/debug.rs` 中用 `JointSnapshot` 数组下标重映射兑现第 6 章的实体代数伏笔；
3. **Step 3 — 手敲混沌铁链摆与七板悬索桥（`examples/part8_joints_compliance.rs`）**：同屏运行刚性三节摆（$\alpha = 0$）与 $k = 450\,\text{N/m}$ 弹性悬索桥承重缓冲实验；
4. **Step 4 — 迈向万人同屏与主流物理引擎生态全景**：剖析宽相空间哈希 / 动态 BVH、连通岛休眠与扫掠 CCD，对比 `(Hz, ζ)` 频域软约束与 Featherstone 约化坐标机械臂，并奉上七大物理引擎实战选型指南。

完成本章后，你的 `my_xpbd/` 最终完整工程目录结构如下：

```text
my_xpbd/
├── Cargo.toml                        # (沿用第 6～7 章)
├── src/
│   ├── lib.rs                        # [本章修改] 注册柔度/关节反射，串联 solve_distance_joints
│   ├── components.rs                 # [本章修改] 新增 Compliance 与 DistanceJoint 组件
│   ├── rotation.rs                   # (沿用第 6～7 章)
│   ├── collision.rs                  # (沿用第 6～7 章)
│   ├── integrator.rs                 # [本章修改] 每个子步重置 joint.lambda = 0.0
│   ├── friction.rs                   # (沿用第 7 章)
│   ├── solver.rs                     # [本章修改] 碰撞柔度、solve_distance_joints 与轴向旋转阻尼
│   ├── builders.rs                   # [本章修改] 构建器新增 .compliance(alpha) 链式方法
│   └── debug.rs                      # [本章修改] JointSnapshot 下标重映射与金色关节 Gizmos
└── examples/
    ├── ball.rs .. part7_friction.rs
    └── part8_joints_compliance.rs    # [本章新增] 三节刚性链摆与七板胡克悬索桥收官演示
```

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

<!-- @step ignore -->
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

打开 `src/components.rs`，先把 `Compliance` 加入 `DynamicBody` 与 `StaticBody` 的 `#[require(...)]` 列表，再在 `StaticBody` 下方敲入柔度组件 `Compliance` 与支持任意局部力臂锚点的双体距离关节 `DistanceJoint`：

**📄 文件：`my_xpbd/src/components.rs`（更新 `pub struct DynamicBody` 的 `#[require(...)]` 列表）**
<!-- @step file="src/components.rs" action="replace_item" item="struct DynamicBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(
    Transform,
    Visibility,
    Pos,
    PrevPos,
    Rot,
    PrevRot,
    Vel,
    PreSolveVel,
    AngVel,
    PreSolveAngVel,
    Mass,
    MomentOfInertia,
    Restitution,
    Friction,
    Compliance,
    Aabb
)]
pub struct DynamicBody;
```

**📄 文件：`my_xpbd/src/components.rs`（更新 `pub struct StaticBody`）**
<!-- @step file="src/components.rs" action="replace_item" item="struct StaticBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Compliance, Aabb)]
pub struct StaticBody;
```

**📄 文件：`my_xpbd/src/components.rs`（紧跟在 `pub struct StaticBody` 下方插入 `Compliance` 与 `DistanceJoint`）**
<!-- @step file="src/components.rs" action="insert_after_item" item="struct StaticBody" -->
```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Compliance(pub f32);

impl Compliance {
    pub const RIGID: Self = Self(0.0);

    #[inline]
    pub fn from_stiffness(stiffness: f32) -> Self {
        if stiffness > 0.0 && stiffness.is_finite() {
            Self(1.0 / stiffness)
        } else {
            Self(0.0)
        }
    }
}

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Compliance)]
pub struct DistanceJoint {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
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

### 3. 在 `src/integrator.rs` 中重置每个子步的 `joint.lambda`

注意 `DistanceJoint` 结构体里的 `pub lambda: f32` 字段。打开 `src/integrator.rs`，给子步系统加上 `mut joints: Query<&mut DistanceJoint>` 参数，把每个子步的累积乘子 `joint.lambda` 归零（未改动的刚体积分循环已折叠，点击右上角 `👁️` 可展开完整文件）：

**📄 文件：`my_xpbd/src/integrator.rs`（导入 `DistanceJoint` 并在每个子步重置 `joint.lambda = 0.0`）**
<!-- @step file="src/integrator.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;

use crate::{
    components::{
        AngVel, DistanceJoint, Gravity, Mass, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        StaticBody, SubstepDt,
        Vel,
    },
    rotation::{PrevRot, Rot},
};

# #[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    // ...（刚体位置/速度查询元组与第 5 章保持一致，点击右上角 👁️ 展开）...
#     mut bodies: Query<
#         (
#             &mut Pos,
#             &mut PrevPos,
#             &mut Vel,
#             Option<&mut PreSolveVel>,
#             Option<(&mut Rot, &mut PrevRot, &mut AngVel, Option<&mut PreSolveAngVel>)>,
#             &Mass,
#         ),
#         Without<StaticBody>,
#     >,
    mut joints: Query<&mut DistanceJoint>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }

    // ...（重力预测与旋量外推保持不变，点击 👁️ 展开）...
#     for (mut pos, mut prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
#         if mass.inv() == 0.0 {
#             continue;
#         }
#
#         prev_pos.0 = pos.0;
#         vel.0 += gravity.0 * h;
#         pos.0 += vel.0 * h;
#         if let Some(mut pre_vel) = pre_solve_vel {
#             pre_vel.0 = vel.0;
#         }
#
#         if let Some((mut rot, mut prev_rot, ang_vel, pre_solve_ang)) = rot_bundle {
#             prev_rot.0 = *rot;
#             if ang_vel.0 != 0.0 {
#                 *rot = rot.mul(Rot::from_angle(ang_vel.0 * h)).normalize();
#             }
#             if let Some(mut pre_ang) = pre_solve_ang {
#                 pre_ang.0 = ang_vel.0;
#             }
#         }
#     }
}

# #[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
#     mut bodies: Query<
#         (
#             &Pos,
#             &PrevPos,
#             &mut Vel,
#             Option<&PreSolveVel>,
#             Option<(&Rot, &PrevRot, &mut AngVel, Option<&PreSolveAngVel>)>,
#             &Mass,
#         ),
#         Without<StaticBody>,
#     >,
    mut joints: Query<&mut DistanceJoint>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }
    // ...（位移/转角差反推速度及 sync_transforms 保持不变，点击 👁️ 展开完整文件）...
#     let inv_h = 1.0 / h;
#
#     for (pos, prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
#         if mass.inv() == 0.0 {
#             continue;
#         }
#
#         if let Some(pre_v) = pre_solve_vel
#             && pos.0 == prev_pos.0 + pre_v.0 * h
#         {
#             vel.0 = pre_v.0;
#         } else {
#             vel.0 = (pos.0 - prev_pos.0) * inv_h;
#         }
#
#         if let Some((rot, prev_rot, mut ang_vel, pre_ang)) = rot_bundle {
#             if let Some(pre_w) = pre_ang
#                 && (pre_w.0 == 0.0 && *rot == prev_rot.0)
#             {
#                 ang_vel.0 = 0.0;
#             } else {
#                 let delta_rot = prev_rot.0.inv().mul(*rot);
#                 ang_vel.0 = delta_rot.as_angle() * inv_h;
#             }
#         }
#     }
# }
#
# pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
#     for (mut transform, pos, rot) in &mut query {
#         transform.translation.x = pos.0.x;
#         transform.translation.y = pos.0.y;
#         if let Some(r) = rot {
#             transform.rotation = Quat::from(*r);
#         }
#     }
# }
```

```admonish warning title="千万别漏掉每个子步开头的 joint.lambda = 0.0 重置！"
公式分子里的 $-\tilde{\alpha} \lambda$ 跟踪的是**当前单个子步之内**多轮求解迭代所累积的总乘子，绝不是跨时间步永久累加的历史总和！如果漏掉清零代码，上一子步的拉力会作为错误负反馈带进下一子步，让整座悬索桥像失控活塞一样剧烈自激震荡。
```

---

## Step 2：手敲关节位置求解、轴向旋转阻尼与快照重映射

组件与子步乘子清零就位后，现在我们进入 `src/solver.rs`，把真正的 XPBD 柔度方程敲进位置求解阶段。

### 1. 手敲 `solve_distance_joints` 并逐行核对符号

打开 `src/solver.rs`，先在顶部导入 `Compliance` 与 `DistanceJoint`，顺手把同一项 `alpha_tilde` 加进 `solve_positions` 的法向接触分母里（让普通碰撞体也能配置软接触柔度！未改动的窄相与摩擦代码已折叠），然后紧跟在 `solve_positions` 下方敲入核心关节位置求解函数 `solve_distance_joints`：

**📄 文件：`my_xpbd/src/solver.rs`（在顶部 `use crate::{ ... };` 中导入 `Compliance` 与 `DistanceJoint`）**
<!-- @step file="src/solver.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Compliance, DistanceJoint, Friction,
        Gravity, Mass, MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel,
        PreSolveVel, PrevPos, Restitution, StaticBody, SubstepCount, SubstepDt, Vel,
    },
    friction::{
        FrictionBodyPos, FrictionBodyVel, contact_velocity, cross_2d, generalized_inverse_mass,
        solve_dynamic_friction, solve_static_friction,
    },
    rotation::{PrevRot, Rot},
};
```

**📄 文件：`my_xpbd/src/solver.rs`（更新 `pub fn solve_positions`，使法向碰撞同样支持 `Compliance` 柔度）**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_positions(
    sub_dt: Res<SubstepDt>,
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        // ...（刚体查询元组新增 Option<&Compliance>，点击 👁️ 展开）...
#         &mut Pos,
#         Option<&PrevPos>,
#         Option<&mut Rot>,
#         Option<&PrevRot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Friction>,
#         Option<&Compliance>,
#         Option<&StaticBody>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
#     )>,
) {
    contacts.0.clear();
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for &(entity_a, entity_b) in &pairs.0 {
        // ...（窄相碰撞检测与逆质量检查不变，点击 👁️ 展开）...
#         if entity_a == entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
#             continue;
#         };
#         let Some(shape_a) = Collider::resolve(a.9, a.10, a.11) else {
#             continue;
#         };
#         let Some(shape_b) = Collider::resolve(b.9, b.10, b.11) else {
#             continue;
#         };
#
#         let rot_a_val = a.2.as_deref().copied().unwrap_or(Rot::ZERO);
#         let rot_b_val = b.2.as_deref().copied().unwrap_or(Rot::ZERO);
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.8, a.4, a.5, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.8, b.4, b.5, b.2.is_some());
#         if inv_mass_a + inv_mass_b <= 0.0 {
#             continue;
#         }
#
#         let Some(manifold) =
#             collide_shapes(a.0.0, rot_a_val, shape_a, b.0.0, rot_b_val, shape_b)
#         else {
#             continue;
#         };
#
        let normal = manifold.normal;
        let alpha = a.7.map_or(0.0, |c| c.0.max(0.0)) + b.7.map_or(0.0, |c| c.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;
        let combined_friction = Friction::combine(
#             a.6.copied().unwrap_or_default(),
#             b.6.copied().unwrap_or_default(),
#         );
#
#         let pt_count = manifold.points.len();
#         let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
#         for cp in &manifold.points {
#             let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
#             let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
#             local_anchors.push((
#                 rot_a_val.inv().rotate_vec(surface_ra),
#                 rot_b_val.inv().rotate_vec(surface_rb),
#                 cp.penetration,
#             ));
#         }
#
#         let mut f_body_a = FrictionBodyPos {
#             pos: a.0.0,
#             prev_pos: a.1.map_or(a.0.0, |p| p.0),
#             rot: rot_a_val,
#             prev_rot: a.3.map_or(rot_a_val, |r| r.0),
#             inv_mass: inv_mass_a,
#             inv_inertia: inv_inertia_a,
#         };
#         let mut f_body_b = FrictionBodyPos {
#             pos: b.0.0,
#             prev_pos: b.1.map_or(b.0.0, |p| p.0),
#             rot: rot_b_val,
#             prev_rot: b.3.map_or(rot_b_val, |r| r.0),
#             inv_mass: inv_mass_b,
#             inv_inertia: inv_inertia_b,
#         };
#
#         let mut point_normal_lambdas = vec![0.0f32; pt_count];
#         let mut point_tangent_lambdas = vec![0.0f32; pt_count];
#         let mut total_normal_lambda = 0.0f32;
#         let mut total_tangent_lambda = 0.0f32;
#
#         let micro_passes = if combined_friction.static_coeff > 0.0 || pt_count > 1 {
#             4
#         } else {
#             1
#         };
#
#         for _ in 0..micro_passes {
#             if pt_count == 2 {
#                 let (lra0, lrb0, _) = local_anchors[0];
#                 let (lra1, lrb1, _) = local_anchors[1];
#                 let ra0 = f_body_a.rot.rotate_vec(lra0);
#                 let rb0 = f_body_b.rot.rotate_vec(lrb0);
#                 let ra1 = f_body_a.rot.rotate_vec(lra1);
#                 let rb1 = f_body_b.rot.rotate_vec(lrb1);
#
                let d0 = ((f_body_a.pos + ra0) - (f_body_b.pos + rb0)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[0];
                let d1 = ((f_body_a.pos + ra1) - (f_body_b.pos + rb1)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[1];

#                 let rn_a0 = cross_2d(ra0, normal);
#                 let rn_b0 = cross_2d(rb0, normal);
#                 let rn_a1 = cross_2d(ra1, normal);
#                 let rn_b1 = cross_2d(rb1, normal);
#
                let k00 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a0 * rn_a0
                    + inv_inertia_b * rn_b0 * rn_b0
                    + alpha_tilde;
                let k11 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a1 * rn_a1
                    + inv_inertia_b * rn_b1 * rn_b1
                    + alpha_tilde;
                // ...（双点块求解与位移写回不变；单点分支同样在分子减 α̃λ、分母加 α̃）...
#                 let k01 = inv_mass_a
#                     + inv_mass_b
#                     + inv_inertia_a * rn_a0 * rn_a1
#                     + inv_inertia_b * rn_b0 * rn_b1;
#
#                 let det = k00 * k11 - k01 * k01;
#                 let mut dl0 = 0.0f32;
#                 let mut dl1 = 0.0f32;
#                 let mut solved_block = false;
#
#                 if d0 > 0.0 && d1 > 0.0 && det > 1e-10 {
#                     let cand0 = (k11 * d0 - k01 * d1) / det;
#                     let cand1 = (k00 * d1 - k01 * d0) / det;
#                     if cand0 >= 0.0 && cand1 >= 0.0 {
#                         dl0 = cand0;
#                         dl1 = cand1;
#                         solved_block = true;
#                     }
#                 }
#                 if !solved_block {
#                     if d0 >= d1 && d0 > 0.0 && k00 > 1e-12 {
#                         dl0 = d0 / k00;
#                     } else if d1 > 0.0 && k11 > 1e-12 {
#                         dl1 = d1 / k11;
#                     }
#                 }
#
#                 let dl_sum = dl0 + dl1;
#                 if dl_sum > 0.0 {
#                     let imp0 = dl0 * normal;
#                     let imp1 = dl1 * normal;
#                     let imp_total = imp0 + imp1;
#
#                     f_body_a.pos -= inv_mass_a * imp_total;
#                     f_body_b.pos += inv_mass_b * imp_total;
#
#                     if inv_inertia_a > 0.0 {
#                         let dtheta_a =
#                             -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                         f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
#                     }
#                     if inv_inertia_b > 0.0 {
#                         let dtheta_b =
#                             inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#                         f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
#                     }
#
#                     point_normal_lambdas[0] += dl0;
#                     point_normal_lambdas[1] += dl1;
#                     total_normal_lambda += dl_sum;
#                 }
            } else if pt_count == 1 {
#                 let (local_ra, local_rb, _) = local_anchors[0];
#                 let curr_ra = f_body_a.rot.rotate_vec(local_ra);
#                 let curr_rb = f_body_b.rot.rotate_vec(local_rb);
                let depth = ((f_body_a.pos + curr_ra) - (f_body_b.pos + curr_rb)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[0];
                if depth > 0.0 {
                    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
                    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
                    let denom = w_a + w_b + alpha_tilde;
                    if denom > 1e-12 {
                    // ...（法向位移应用、第 7 章静摩擦与 SolvedContact 导出保持不变，点击 👁️ 展开）...
#                         let dl = depth / denom;
#                         let impulse = dl * normal;
#                         f_body_a.pos -= inv_mass_a * impulse;
#                         f_body_b.pos += inv_mass_b * impulse;
#                         if inv_inertia_a > 0.0 {
#                             let dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);
#                             f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
#                         }
#                         if inv_inertia_b > 0.0 {
#                             let dtheta_b = inv_inertia_b * cross_2d(curr_rb, impulse);
#                             f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
#                         }
#                         point_normal_lambdas[0] += dl;
#                         total_normal_lambda += dl;
#                     }
#                 }
#             }
#
#             if combined_friction.static_coeff > 0.0 && total_normal_lambda > 0.0 {
#                 let remaining_cone = (combined_friction.static_coeff * total_normal_lambda
#                     - total_tangent_lambda)
#                     .max(0.0);
#                 if remaining_cone > 0.0 {
#                     let mut weighted_lra = Vec2::ZERO;
#                     let mut weighted_lrb = Vec2::ZERO;
#                     for (idx, &(lra, lrb, _)) in local_anchors.iter().enumerate() {
#                         let w = point_normal_lambdas[idx] / total_normal_lambda;
#                         weighted_lra += lra * w;
#                         weighted_lrb += lrb * w;
#                     }
#                     let r_a_now = f_body_a.rot.rotate_vec(weighted_lra);
#                     let r_b_now = f_body_b.rot.rotate_vec(weighted_lrb);
#                     let applied = solve_static_friction(
#                         &mut f_body_a,
#                         &mut f_body_b,
#                         r_a_now,
#                         r_b_now,
#                         normal,
#                         remaining_cone,
#                     );
#                     if applied > 0.0 {
#                         for (idx, ln) in point_normal_lambdas.iter().copied().enumerate() {
#                             point_tangent_lambdas[idx] += applied * (ln / total_normal_lambda);
#                         }
#                         total_tangent_lambda += applied;
#                     }
#                 }
#             }
#         }
#
#         if total_normal_lambda <= 0.0 {
#             continue;
#         }
#
#         for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
#             if point_normal_lambdas[idx] <= 0.0 {
#                 continue;
#             }
#             let r_a_final = f_body_a.rot.rotate_vec(local_ra);
#             let r_b_final = f_body_b.rot.rotate_vec(local_rb);
#             let world_pt = 0.5 * ((f_body_a.pos + r_a_final) + (f_body_b.pos + r_b_final));
#
#             contacts.0.push(SolvedContact {
#                 entity_a,
#                 entity_b,
#                 point: world_pt,
#                 r_a: r_a_final,
#                 r_b: r_b_final,
#                 normal,
#                 penetration: init_depth,
#                 normal_lambda: point_normal_lambdas[idx],
#                 tangent_lambda: point_tangent_lambdas[idx],
#             });
#         }
#
#         a.0.0 = f_body_a.pos;
#         b.0.0 = f_body_b.pos;
#         if let Some(ref mut rot_a_comp) = a.2 {
#             **rot_a_comp = f_body_a.rot;
#         }
#         if let Some(ref mut rot_b_comp) = b.2 {
#             **rot_b_comp = f_body_b.rot;
#         }
#     }
}
```

**📄 文件：`my_xpbd/src/solver.rs`（紧跟在 `pub fn solve_positions` 下方插入 `pub fn solve_distance_joints`）**
<!-- @step file="src/solver.rs" action="insert_after_item" item="fn solve_positions" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        // ...（查询刚体 Pos / Rot / Mass / MomentOfInertia / StaticBody，点击 👁️ 展开）...
#         &mut Pos,
#         Option<&mut Rot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&StaticBody>,
#     )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for (mut joint, compliance) in &mut joints {
#         if joint.entity_a == joint.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
#             continue;
#         };
#
#         let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
#         let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);
#
        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());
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

接着打开 `src/lib.rs`，在 `NewtonPlugin::build` 中注册 `Compliance` 与 `DistanceJoint` 反射，并在 `SubstepSet::SolvePositions` 中把 `(solve_positions, solve_distance_joints).chain()` 串联起来（未改动代码已折叠）：

**📄 文件：`my_xpbd/src/lib.rs`（替换 `impl Plugin for NewtonPlugin`，接入 `solve_distance_joints`）**
<!-- @step file="src/lib.rs" action="replace_item" item="impl Plugin for NewtonPlugin" check="compile" -->
```rust
impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<Pos>()
            // ...（第 6～7 章已注册的刚体组件反射已折叠，点击 👁️ 展开）...
#             .register_type::<PrevPos>()
#             .register_type::<Rot>()
#             .register_type::<PrevRot>()
#             .register_type::<Vel>()
#             .register_type::<PreSolveVel>()
#             .register_type::<AngVel>()
#             .register_type::<PreSolveAngVel>()
#             .register_type::<Mass>()
#             .register_type::<MomentOfInertia>()
#             .register_type::<Restitution>()
#             .register_type::<Friction>()
#             .register_type::<CircleCollider>()
#             .register_type::<BoxCollider>()
#             .register_type::<Collider>()
#             .register_type::<Aabb>()
#             .register_type::<DynamicBody>()
#             .register_type::<StaticBody>()
            .register_type::<Compliance>()
            .register_type::<DistanceJoint>()
#             .register_type::<Gravity>()
#             .register_type::<SubstepCount>()
#             .register_type::<SubstepDt>()
#             .register_type::<PhysicsPaused>()
#             .register_type::<PhysicsStepOnce>();
#
#         app.init_resource::<Gravity>()
#             .init_resource::<SubstepCount>()
#             .init_resource::<SubstepDt>()
#             .init_resource::<PhysicsPaused>()
#             .init_resource::<PhysicsStepOnce>()
#             .init_resource::<CollisionPairs>()
#             .init_resource::<Contacts>()
#             .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));
#
        let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
        substep_schedule.set_build_settings(ScheduleBuildSettings::default());
#         substep_schedule.configure_sets(
#             (
#                 SubstepSet::Integrate,
#                 SubstepSet::SolvePositions,
#                 SubstepSet::UpdateVelocities,
#                 SubstepSet::SolveVelocities,
#             )
#                 .chain(),
#         );
        substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
        substep_schedule.add_systems(
            (solve_positions, solve_distance_joints)
                .chain()
                .in_set(SubstepSet::SolvePositions),
        );
        substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
        substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
        app.add_schedule(substep_schedule);

        // ...（FixedUpdate 宽相 -> 子步 -> 同步门控管线保持不变，点击 👁️ 展开）...
#         app.configure_sets(
#             FixedUpdate,
#             (
#                 PhysicsSet::Broadphase,
#                 PhysicsSet::Substeps,
#                 PhysicsSet::SyncTransforms,
#             )
#                 .chain()
#                 .run_if(physics_should_run),
#         );
#         app.add_systems(
#             FixedUpdate,
#             (update_aabbs, collect_collision_pairs)
#                 .chain()
#                 .in_set(PhysicsSet::Broadphase),
#         );
#         app.add_systems(
#             FixedUpdate,
#             run_substep_schedule.in_set(PhysicsSet::Substeps),
#         );
#         app.add_systems(
#             FixedUpdate,
#             (sync_transforms, consume_step_once)
#                 .chain()
#                 .in_set(PhysicsSet::SyncTransforms),
#         );
    }
}
```

手推一遍 `solve_distance_joints` 的正负号确认绝无反号：
- `diff = world_b - world_a`，所以 `dir` 从 **$A$ 指向 $B$**。
- 当弹簧被拉长时（`len > rest_length`），$c > 0$，算出的 `delta_lambda < 0`，因此 `impulse = delta_lambda * dir` 指向 **$-\text{dir}$（即从 $B$ 指回 $A$）**。
- 执行 `a.0.0 -= inv_mass_a * impulse`（负负得正，把 $A$ 拉向 $+\text{dir}$ 靠近 $B$！）和 `b.0.0 += inv_mass_b * impulse`（把 $B$ 拉向 $-\text{dir}$ 靠近 $A$！）；同理当弹簧被压缩（$c < 0$）时自动把两端往外推开！

### 2. 从“朴素阻尼炸桥（v1）”重构到“轴向旋转速度阻尼（v2）”

理想的胡克弹簧没有能量损耗，重球砸上悬索桥后桥面会没完没了地上下颤动。因此我们要在 `solve_velocities`（`src/solver.rs` 末尾）为 `damping > 0.0` 的关节加上速度阻尼。

几乎所有第一次手写关节阻尼的开发者，都会直觉地敲出下面这 4 行**第一版朴素阻尼代码（`v1`）**——算出两锚点的相对速度向量 `v_rel`，再除以两物体的逆质量之和：

<!-- @step ignore -->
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

看清这两颗地雷后，把 `v1` 重构为正式版**轴向旋转速度阻尼**（`v2`）只需精准修正两行（`let v_axial = v_rel.dot(dir);` 以及用 `generalized_inverse_mass` 求 `w_sum`）。打开 `src/solver.rs`，在 `solve_velocities` 末尾追加 `v2` 关节轴向阻尼循环（前半段第 5/7 章接触恢复与动摩擦循环已折叠）：

**📄 文件：`my_xpbd/src/solver.rs`（替换 `pub fn solve_velocities`，在末尾加入 `v2` 轴向旋转关节速度阻尼）**
<!-- @step file="src/solver.rs" action="replace_item" item="fn solve_velocities" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    joints: Query<&DistanceJoint>,
    mut bodies: Query<(
        // ...（刚体查询元组新增 Option<&Rot> 与 Option<&Pos> 供关节力臂计算，点击 👁️ 展开）...
#         Option<&mut Vel>,
#         Option<&PreSolveVel>,
#         Option<&mut AngVel>,
#         Option<&PreSolveAngVel>,
#         Option<&Rot>,
#         Option<&Mass>,
#         Option<&MomentOfInertia>,
#         Option<&Restitution>,
#         Option<&Friction>,
#         Option<&StaticBody>,
#         Option<&Pos>,
#     )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    // ...（第 7 章接触动摩擦与第 5 章法向弹性恢复循环保持不变，点击右上角 👁️ 展开完整函数）...
#     let bounce_threshold = 2.0 * gravity.0.length() * h;
#
#     let mut ci = 0usize;
#     while ci < contacts.0.len() {
#         let first = contacts.0[ci];
#         let second = contacts.0.get(ci + 1).copied().filter(|c2| {
#             c2.entity_a == first.entity_a
#                 && c2.entity_b == first.entity_b
#                 && (c2.normal - first.normal).length_squared() < 1e-6
#         });
#         ci += if second.is_some() { 2 } else { 1 };
#
#         if first.entity_a == first.entity_b {
#             continue;
#         }
#         let Ok([mut a, mut b]) = bodies.get_many_mut([first.entity_a, first.entity_b]) else {
#             continue;
#         };
#
#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.9, a.5, a.6, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.9, b.5, b.6, b.2.is_some());
#         if inv_mass_a + inv_inertia_a + inv_mass_b + inv_inertia_b <= 0.0 {
#             continue;
#         }
#
#         let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
#         let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
#         let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);
#
#         let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
#         let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
#         let pre_ang_a = a.3.map_or(ang_vel_a, |w| w.0);
#         let pre_ang_b = b.3.map_or(ang_vel_b, |w| w.0);
#
#         let n = first.normal;
#
#         let (total_ln, centroid_ra, centroid_rb) = if let Some(c2) = second {
#             let sum_ln = (first.normal_lambda + c2.normal_lambda).max(1e-12);
#             let w1 = first.normal_lambda / sum_ln;
#             let w2 = c2.normal_lambda / sum_ln;
#             (
#                 first.normal_lambda + c2.normal_lambda,
#                 first.r_a * w1 + c2.r_a * w2,
#                 first.r_b * w1 + c2.r_b * w2,
#             )
#         } else {
#             (first.normal_lambda, first.r_a, first.r_b)
#         };
#
#         let combined_friction = Friction::combine(
#             a.8.copied().unwrap_or_default(),
#             b.8.copied().unwrap_or_default(),
#         );
#         if combined_friction.dynamic_coeff > 0.0 {
#             let mut f_a = FrictionBodyVel {
#                 vel: vel_a,
#                 ang_vel: ang_vel_a,
#                 inv_mass: inv_mass_a,
#                 inv_inertia: inv_inertia_a,
#             };
#             let mut f_b = FrictionBodyVel {
#                 vel: vel_b,
#                 ang_vel: ang_vel_b,
#                 inv_mass: inv_mass_b,
#                 inv_inertia: inv_inertia_b,
#             };
#             solve_dynamic_friction(
#                 &mut f_a,
#                 &mut f_b,
#                 centroid_ra,
#                 centroid_rb,
#                 n,
#                 combined_friction.dynamic_coeff,
#                 total_ln,
#                 h,
#             );
#             vel_a = f_a.vel;
#             ang_vel_a = f_a.ang_vel;
#             vel_b = f_b.vel;
#             ang_vel_b = f_b.ang_vel;
#         }
#
#         let base_e = Restitution::combine(
#             a.7.copied().unwrap_or_default(),
#             b.7.copied().unwrap_or_default(),
#         );
#
#         let compute_target_dvn =
#             |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
#                 let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
#                 let pre_vn = (contact_velocity(pre_vel_a, pre_ang_a, ra)
#                     - contact_velocity(pre_vel_b, pre_ang_b, rb))
#                 .dot(n);
#                 let e = if pre_vn.abs() <= bounce_threshold {
#                     0.0
#                 } else {
#                     base_e
#                 };
#                 let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
#                 (target_vn - vn).min(0.0)
#             };
#
#         if let Some(c2) = second {
#             let (ra0, rb0, ra1, rb1) = (first.r_a, first.r_b, c2.r_a, c2.r_b);
#             let dvn0 = compute_target_dvn(ra0, rb0, vel_a, ang_vel_a, vel_b, ang_vel_b);
#             let dvn1 = compute_target_dvn(ra1, rb1, vel_a, ang_vel_a, vel_b, ang_vel_b);
#
#             let (rn_a0, rn_b0) = (cross_2d(ra0, n), cross_2d(rb0, n));
#             let (rn_a1, rn_b1) = (cross_2d(ra1, n), cross_2d(rb1, n));
#
#             let k00 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a0 * rn_a0
#                 + inv_inertia_b * rn_b0 * rn_b0;
#             let k11 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a1 * rn_a1
#                 + inv_inertia_b * rn_b1 * rn_b1;
#             let k01 = inv_mass_a
#                 + inv_mass_b
#                 + inv_inertia_a * rn_a0 * rn_a1
#                 + inv_inertia_b * rn_b0 * rn_b1;
#
#             let det = k00 * k11 - k01 * k01;
#             let (mut j0, mut j1, mut solved_block) = (0.0f32, 0.0f32, false);
#
#             if dvn0 < 0.0 && dvn1 < 0.0 && det > 1e-10 {
#                 let cand0 = (k11 * dvn0 - k01 * dvn1) / det;
#                 let cand1 = (k00 * dvn1 - k01 * dvn0) / det;
#                 if cand0 <= 0.0 && cand1 <= 0.0 {
#                     j0 = cand0;
#                     j1 = cand1;
#                     solved_block = true;
#                 }
#             }
#             if !solved_block {
#                 if dvn0 <= dvn1 && dvn0 < 0.0 && k00 > 1e-12 {
#                     j0 = dvn0 / k00;
#                 } else if dvn1 < 0.0 && k11 > 1e-12 {
#                     j1 = dvn1 / k11;
#                 }
#             }
#
#             if j0 < 0.0 || j1 < 0.0 {
#                 let (imp0, imp1) = (j0 * n, j1 * n);
#                 let imp_total = imp0 + imp1;
#                 vel_a += inv_mass_a * imp_total;
#                 vel_b -= inv_mass_b * imp_total;
#                 ang_vel_a += inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
#                 ang_vel_b -= inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
#             }
#         } else {
#             let (r_a, r_b) = (first.r_a, first.r_b);
#             let delta_vn = compute_target_dvn(r_a, r_b, vel_a, ang_vel_a, vel_b, ang_vel_b);
#             if delta_vn < 0.0 {
#                 let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, n);
#                 let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, n);
#                 let w_sum = w_a + w_b;
#                 if w_sum > 1e-12 {
#                     let vel_impulse = (delta_vn / w_sum) * n;
#                     vel_a += inv_mass_a * vel_impulse;
#                     vel_b -= inv_mass_b * vel_impulse;
#                     ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);
#                     ang_vel_b -= inv_inertia_b * cross_2d(r_b, vel_impulse);
#                 }
#             }
#         }
#
#         if let Some(ref mut v_a) = a.0 {
#             v_a.0 = vel_a;
#         }
#         if let Some(ref mut v_b) = b.0 {
#             v_b.0 = vel_b;
#         }
#         if let Some(ref mut w_a) = a.2 {
#             w_a.0 = ang_vel_a;
#         }
#         if let Some(ref mut w_b) = b.2 {
#             w_b.0 = ang_vel_b;
#         }
#     }
#
    for joint in &joints {
        if joint.damping <= 0.0 || joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };

#         let (inv_mass_a, inv_inertia_a) =
#             effective_inv_mass_inertia(a.9, a.5, a.6, a.2.is_some());
#         let (inv_mass_b, inv_inertia_b) =
#             effective_inv_mass_inertia(b.9, b.5, b.6, b.2.is_some());
#         if inv_mass_a + inv_mass_b <= 0.0 {
#             continue;
#         }
#
#         let (Some(pos_a), Some(pos_b)) = (a.10.map(|p| p.0), b.10.map(|p| p.0)) else {
#             continue;
#         };

        let rot_a = a.4.copied().unwrap_or(Rot::ZERO);
        let rot_b = b.4.copied().unwrap_or(Rot::ZERO);
        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);

        let diff = (pos_b + r_b) - (pos_a + r_a);
        let len = diff.length();
        if len <= 1e-8 {
            continue;
        }
        let dir = diff / len;

        let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
        let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);

        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        let v_axial = v_rel.dot(dir);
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

#         if let Some(ref mut v_a) = a.0 {
#             v_a.0 = vel_a;
#         }
#         if let Some(ref mut v_b) = b.0 {
#             v_b.0 = vel_b;
#         }
#         if let Some(ref mut w_a) = a.2 {
#             w_a.0 = ang_vel_a;
#         }
#         if let Some(ref mut w_b) = b.2 {
#             w_b.0 = ang_vel_b;
#         }
    }
}
```

换上 `v2` 后，单摆在切向自由顺滑甩动，而 7 板悬索桥在任何长宽比与阻尼系数下都稳稳耗散冲击、绝不过冲！

### 手算数值验证：$k = 500\,\text{N/m}$ 弹簧跨帧率与子步数的刚度不变性

拿弹簧刚度 $k = 500\,\text{N/m}$（$\alpha = 0.002\,\text{m/N}$）、上端固定（$w_a = 0$）、下端挂 $m = 2.0\,\text{kg}$ 重球（球心连接 $w_b = 0.5\,\text{kg}^{-1}$）、当前拉长 $C = +0.10\,\text{m}$（胡克解析解拉力 $F_{\text{exact}} = -500 \times 0.10 = \mathbf{-50.0\,\text{N}}$）代入 `solve_distance_joints` 核对三种极端步长配置（初态 $\lambda = 0$）：

1. **60 Hz × 12 子步（`my_xpbd` 默认，$h = 1/720\,\text{s}$）**：
   $\tilde{\alpha} = 0.002 \times 720^2 = 1036.80\,\text{kg}^{-1}$，$\Delta \lambda = \frac{-0.10}{0.5 + 1036.80} \approx -9.64041 \times 10^{-5}\,\text{kg}\cdot\text{m}$，换算物理恢复力 $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9759\,\text{N}}$（误差 $< 0.05\%$！）。
2. **120 Hz × 12 子步（高刷屏，$h = 1/1440\,\text{s}$）**：
   $\tilde{\alpha}$ 自动翻 4 倍至 $4147.20\,\text{kg}^{-1}$，$\Delta \lambda \approx -2.41097 \times 10^{-5}\,\text{kg}\cdot\text{m}$，物理恢复力 $F_{\text{eff}} = \Delta \lambda / h^2 = \mathbf{-49.9940\,\text{N}}$！
3. **60 Hz × 1 单子步（粗糙步长放大 12 倍，$h = 1/60\,\text{s}$）**：
   $\tilde{\alpha} = 7.20\,\text{kg}^{-1}$，$F_{\text{eff}} = \mathbf{-46.7532\,\text{N}}$——依然稳锁在同一量级；且在地球重力 $g = 9.81\,\text{m/s}^2$ 下静止时，**三种配置最终平衡下垂量全部精确收敛到 $\Delta y_{\text{eq}} = \frac{mg}{k} = \frac{2 \times 9.81}{500} = 3.924\,\text{cm}$**！

### 3. 兑现第 6 章伏笔：关节快照下标重映射与金色 `Gizmos`（`src/debug.rs` & `src/builders.rs`）

在启动悬索桥可视化沙盒之前，别忘了兑现我们在**第 6 章 Step 3** 埋下的那个快照伏笔！注意看 `DistanceJoint` 里存的是 `entity_a: Entity` 和 `entity_b: Entity`：因为按 `L` 读档时旧实体被销毁、新实体重生后 `(index, generation)` 里的代数已经加 1，如果直接把裸 `Entity` 存进 JSON，读档后整座桥的关节都会指向失效的僵尸实体。

打开 `src/debug.rs`，在 `BodySnapshot` 下方定义一个**把裸 `Entity` 重映射为有序刚体数组下标 `usize`** 的 `JointSnapshot`：

**📄 文件：`my_xpbd/src/debug.rs`（紧跟在 `pub struct BodySnapshot` 下方插入 `JointSnapshot`）**
<!-- @step file="src/debug.rs" action="insert_after_item" item="struct BodySnapshot" -->
```rust
/// `DistanceJoint` 的可序列化快照结构，通过有序数组下标引用 `PhysicsSnapshot::bodies` 中的刚体。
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

存档 `capture` 时用 `entity_list.iter().position(|(e, _)| *e == joint.entity_a)` 查出确定性下标，读档 `restore` 时再用 `spawned_entities.get(j.body_a)` 重新挂接——无论按多少次 `K` / `L` 甚至重启进程读档，整座悬索桥的关节连接都不会断掉一根！把构建器 `.compliance(alpha)`、快照重映射与金色关节线框一并同步进 `src/builders.rs` 与 `src/debug.rs`：

````admonish note title="同步更新 src/builders.rs 与 src/debug.rs 支持 Compliance、关节快照与金色 Gizmos（重复样板已折叠）"
先打开 `src/builders.rs`，为刚体 Bundle 与动态 Builder 补上 `compliance: Compliance` 字段与 `.compliance(alpha)` 链式方法（以 `DynamicBoxBuilder` 为代表，点击 `👁️` 可展开完整文件）：

**📄 文件：`my_xpbd/src/builders.rs`（新增 `.compliance(alpha)` 构建器方法）**
<!-- @step file="src/builders.rs" action="write" -->
```rust
use std::f32::consts::PI;

use bevy::prelude::*;

use crate::{
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Compliance, DEFAULT_SUB_DT, DynamicBody,
        Friction, Mass,
        MomentOfInertia, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution, StaticBody, Vel,
    },
    rotation::{PrevRot, Rot},
};

// ...（各刚体 Bundle 与 DynamicCircleBuilder 同样补上 compliance: Compliance 字段与方法，点击 👁️ 展开全部 460 行）...
# #[derive(Bundle, Debug, Clone)]
# pub struct ParticleBundle {
#     pub marker: DynamicBody,
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub rot: Rot,
#     pub prev_rot: PrevRot,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub ang_vel: AngVel,
#     pub pre_solve_ang_vel: PreSolveAngVel,
#     pub mass: Mass,
#     pub inertia: MomentOfInertia,
#     pub collider: CircleCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub compliance: Compliance,
#     pub aabb: Aabb,
# }
#
# impl Default for ParticleBundle {
#     fn default() -> Self {
#         let radius = 0.5;
#         let mass = 1.0;
#         Self {
#             marker: DynamicBody,
#             pos: Pos::default(),
#             prev_pos: PrevPos::default(),
#             rot: Rot::ZERO,
#             prev_rot: PrevRot(Rot::ZERO),
#             vel: Vel::default(),
#             pre_solve_vel: PreSolveVel::default(),
#             ang_vel: AngVel::default(),
#             pre_solve_ang_vel: PreSolveAngVel::default(),
#             mass: Mass(mass),
#             inertia: MomentOfInertia::for_circle(mass, radius),
#             collider: CircleCollider::new(radius),
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# impl ParticleBundle {
#     pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
#         Self {
#             pos: Pos(pos),
#             prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
#             vel: Vel(vel),
#             pre_solve_vel: PreSolveVel(vel),
#             ..Default::default()
#         }
#     }
# }
#
# #[derive(Bundle, Debug, Clone)]
# pub struct DynamicBoxBundle {
#     pub marker: DynamicBody,
#     pub pos: Pos,
#     pub prev_pos: PrevPos,
#     pub rot: Rot,
#     pub prev_rot: PrevRot,
#     pub vel: Vel,
#     pub pre_solve_vel: PreSolveVel,
#     pub ang_vel: AngVel,
#     pub pre_solve_ang_vel: PreSolveAngVel,
#     pub mass: Mass,
#     pub inertia: MomentOfInertia,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub compliance: Compliance,
#     pub aabb: Aabb,
# }
#
# impl Default for DynamicBoxBundle {
#     fn default() -> Self {
#         let size = Vec2::ONE;
#         let mass = 1.0;
#         Self {
#             marker: DynamicBody,
#             pos: Pos::default(),
#             prev_pos: PrevPos::default(),
#             rot: Rot::ZERO,
#             prev_rot: PrevRot(Rot::ZERO),
#             vel: Vel::default(),
#             pre_solve_vel: PreSolveVel::default(),
#             ang_vel: AngVel::default(),
#             pre_solve_ang_vel: PreSolveAngVel::default(),
#             mass: Mass(mass),
#             inertia: MomentOfInertia::for_box(mass, size),
#             collider: BoxCollider::from_size(size),
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# impl DynamicBoxBundle {
#     pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
#         Self {
#             pos: Pos(pos),
#             prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
#             vel: Vel(vel),
#             pre_solve_vel: PreSolveVel(vel),
#             ..Default::default()
#         }
#     }
# }
#
# #[derive(Bundle, Debug, Default, Clone)]
# pub struct StaticBoxBundle {
#     pub marker: StaticBody,
#     pub pos: Pos,
#     pub rot: Rot,
#     pub collider: BoxCollider,
#     pub restitution: Restitution,
#     pub friction: Friction,
#     pub compliance: Compliance,
#     pub aabb: Aabb,
# }
#
# #[derive(Debug, Clone)]
# pub struct DynamicCircleBuilder {
#     radius: f32,
#     pos: Vec2,
#     rot: Rot,
#     vel: Vec2,
#     ang_vel: f32,
#     density: f32,
#     explicit_mass: Option<f32>,
#     explicit_inertia: Option<MomentOfInertia>,
#     restitution: Restitution,
#     friction: Friction,
#     compliance: Compliance,
# }
#
# impl Default for DynamicCircleBuilder {
#     fn default() -> Self {
#         Self::new(0.5)
#     }
# }
#
# impl DynamicCircleBuilder {
#     pub fn new(radius: f32) -> Self {
#         Self {
#             radius: radius.max(1e-4),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             vel: Vec2::ZERO,
#             ang_vel: 0.0,
#             density: 1.0,
#             explicit_mass: None,
#             explicit_inertia: None,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#         }
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn vel(mut self, vel: Vec2) -> Self {
#         self.vel = vel;
#         self
#     }
#
#     pub fn ang_vel(mut self, ang_vel: f32) -> Self {
#         self.ang_vel = ang_vel;
#         self
#     }
#
#     pub fn density(mut self, density: f32) -> Self {
#         self.density = density.max(1e-4);
#         self
#     }
#
#     pub fn mass(mut self, mass: f32) -> Self {
#         self.explicit_mass = Some(mass);
#         self
#     }
#
#     pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
#         self.explicit_inertia = Some(inertia);
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
#     pub fn compliance(mut self, alpha: f32) -> Self {
#         self.compliance = Compliance(alpha);
#         self
#     }
#
#     pub fn build(self) -> ParticleBundle {
#         let mass_val = self
#             .explicit_mass
#             .unwrap_or(PI * self.radius * self.radius * self.density);
#         let inertia = self
#             .explicit_inertia
#             .unwrap_or_else(|| MomentOfInertia::for_circle(mass_val, self.radius));
#         let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
#         let prev_rot = self
#             .rot
#             .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
#             .normalize();
#
#         ParticleBundle {
#             marker: DynamicBody,
#             pos: Pos(self.pos),
#             prev_pos: PrevPos(prev_pos),
#             rot: self.rot,
#             prev_rot: PrevRot(prev_rot),
#             vel: Vel(self.vel),
#             pre_solve_vel: PreSolveVel(self.vel),
#             ang_vel: AngVel(self.ang_vel),
#             pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
#             mass: Mass(mass_val),
#             inertia,
#             collider: CircleCollider::new(self.radius),
#             restitution: self.restitution,
#             friction: self.friction,
#             compliance: self.compliance,
#             aabb: Aabb::default(),
#         }
#     }
# }
#
# #[derive(Debug, Clone)]
pub struct DynamicBoxBuilder {
#     size: Vec2,
#     pos: Vec2,
#     rot: Rot,
#     vel: Vec2,
#     ang_vel: f32,
#     density: f32,
#     explicit_mass: Option<f32>,
#     explicit_inertia: Option<MomentOfInertia>,
#     restitution: Restitution,
#     friction: Friction,
    compliance: Compliance,
}
#
# impl Default for DynamicBoxBuilder {
#     fn default() -> Self {
#         Self::new(Vec2::ONE)
#     }
# }
#
# impl DynamicBoxBuilder {
#     pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             vel: Vec2::ZERO,
#             ang_vel: 0.0,
#             density: 1.0,
#             explicit_mass: None,
#             explicit_inertia: None,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#             compliance: Compliance::RIGID,
#         }
#     }
#
#     pub fn from_wh(width: f32, height: f32) -> Self {
#         Self::new(Vec2::new(width, height))
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn vel(mut self, vel: Vec2) -> Self {
#         self.vel = vel;
#         self
#     }
#
#     pub fn ang_vel(mut self, ang_vel: f32) -> Self {
#         self.ang_vel = ang_vel;
#         self
#     }
#
#     pub fn density(mut self, density: f32) -> Self {
#         self.density = density.max(1e-4);
#         self
#     }
#
#     pub fn mass(mut self, mass: f32) -> Self {
#         self.explicit_mass = Some(mass);
#         self
#     }
#
#     pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
#         self.explicit_inertia = Some(inertia);
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
    pub fn compliance(mut self, alpha: f32) -> Self {
        self.compliance = Compliance(alpha);
        self
    }

    pub fn build(self) -> DynamicBoxBundle {
#         let mass_val = self
#             .explicit_mass
#             .unwrap_or(self.size.x * self.size.y * self.density);
#         let inertia = self
#             .explicit_inertia
#             .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
#         let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
#         let prev_rot = self
#             .rot
#             .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
#             .normalize();
#
#         DynamicBoxBundle {
#             marker: DynamicBody,
#             pos: Pos(self.pos),
#             prev_pos: PrevPos(prev_pos),
#             rot: self.rot,
#             prev_rot: PrevRot(prev_rot),
#             vel: Vel(self.vel),
#             pre_solve_vel: PreSolveVel(self.vel),
#             ang_vel: AngVel(self.ang_vel),
#             pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
#             mass: Mass(mass_val),
#             inertia,
#             collider: BoxCollider::from_size(self.size),
#             restitution: self.restitution,
#             friction: self.friction,
            compliance: self.compliance,
            aabb: Aabb::default(),
        }
    }
}
#
# #[derive(Debug, Clone)]
# pub struct StaticBoxBuilder {
#     size: Vec2,
#     pos: Vec2,
#     rot: Rot,
#     restitution: Restitution,
#     friction: Friction,
# }
#
# impl StaticBoxBuilder {
#     pub fn new(size: Vec2) -> Self {
#         Self {
#             size: size.max(Vec2::splat(1e-4)),
#             pos: Vec2::ZERO,
#             rot: Rot::ZERO,
#             restitution: Restitution::default(),
#             friction: Friction::default(),
#         }
#     }
#
#     pub fn from_wh(width: f32, height: f32) -> Self {
#         Self::new(Vec2::new(width, height))
#     }
#
#     pub fn pos(mut self, pos: Vec2) -> Self {
#         self.pos = pos;
#         self
#     }
#
#     pub fn rot(mut self, rot: Rot) -> Self {
#         self.rot = rot;
#         self
#     }
#
#     pub fn restitution(mut self, e: f32) -> Self {
#         self.restitution = Restitution(e);
#         self
#     }
#
#     pub fn friction(mut self, friction: Friction) -> Self {
#         self.friction = friction;
#         self
#     }
#
#     pub fn friction_coeff(mut self, mu: f32) -> Self {
#         self.friction = Friction::coefficient(mu);
#         self
#     }
#
#
#     pub fn build(self) -> StaticBoxBundle {
#         StaticBoxBundle {
#             marker: StaticBody,
#             pos: Pos(self.pos),
#             rot: self.rot,
#             collider: BoxCollider::from_size(self.size),
#             restitution: self.restitution,
#             friction: self.friction,
#             compliance: Compliance::RIGID,
#             aabb: Aabb::default(),
#         }
#     }
# }
```

再打开 `src/debug.rs`，补齐第 16 个刚体快照字段 `compliance`、`joints: Vec<JointSnapshot>` 的下标重映射存取，以及 `draw_physics_gizmos` 中的金色关节锚点连线（`show_joints`）：

**📄 文件：`my_xpbd/src/debug.rs`（在顶部 `use crate::{ ... };` 中导入 `Compliance` 与 `DistanceJoint`）**
<!-- @step file="src/debug.rs" action="replace_between" start="use crate::{" end="};" -->
```rust
use crate::{
    builders::{DynamicBoxBuilder, DynamicCircleBuilder},
    collision::update_aabbs,
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Collider, Compliance, DistanceJoint,
        DynamicBody, Friction, Gravity, Mass,
        MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        Restitution, StaticBody, SubstepCount, Vel,
    },
    integrator::sync_transforms,
    rotation::{PrevRot, Rot},
    solver::Contacts,
};
```

**📄 文件：`my_xpbd/src/debug.rs`（在 `DebugGizmoConfig` 与 `Default` 中新增 `pub show_joints: bool`）**
<!-- @step file="src/debug.rs" action="replace_item" item="struct DebugGizmoConfig" -->
```rust
#[derive(Resource, Debug, Clone)]
pub struct DebugGizmoConfig {
    pub show_colliders: bool,
    pub show_velocities: bool,
    pub show_contacts: bool,
    pub show_com_axes: bool,
    pub show_aabbs: bool,
    pub show_joints: bool,
    pub velocity_scale: f32,
    pub normal_scale: f32,
    pub enable_controls: bool,
    pub enable_mouse_spawn: bool,
    pub enable_hud: bool,
    pub snapshot_path: PathBuf,
}
```

**📄 文件：`my_xpbd/src/debug.rs`（更新 `impl Default for DebugGizmoConfig`）**
<!-- @step file="src/debug.rs" action="replace_item" item="impl Default for DebugGizmoConfig" -->
```rust
impl Default for DebugGizmoConfig {
    fn default() -> Self {
        Self {
            show_colliders: true,
            show_velocities: true,
            show_contacts: true,
            show_com_axes: true,
            show_aabbs: false,
            show_joints: true,
            velocity_scale: 0.18,
            normal_scale: 0.45,
            enable_controls: true,
            enable_mouse_spawn: true,
            enable_hud: true,
            snapshot_path: PathBuf::from("/tmp/bevy_newton_snapshot.json"),
        }
    }
}
```

**📄 文件：`my_xpbd/src/debug.rs`（升级为完整的 16 字段 `BodySnapshot`）**
<!-- @step file="src/debug.rs" action="replace_item" item="struct BodySnapshot" -->
```rust
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodySnapshot {
    pub is_static: bool,
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub vel: Vec2,
    pub pre_solve_vel: Vec2,
    pub ang_vel: f32,
    pub pre_solve_ang_vel: f32,
    pub mass: f32,
    pub inertia: f32,
    pub restitution: f32,
    pub friction: Friction,
    pub compliance: f32,
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}
```

**📄 文件：`my_xpbd/src/debug.rs`（在 `PhysicsSnapshot` 中加入 `pub joints: Vec<JointSnapshot>`）**
<!-- @step file="src/debug.rs" action="replace_item" item="struct PhysicsSnapshot" -->
```rust
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
    pub joints: Vec<JointSnapshot>,
}
```

**📄 文件：`my_xpbd/src/debug.rs`（更新 `impl PhysicsSnapshot`，实现关节 `usize` 下标捕获与重连还原）**
<!-- @step file="src/debug.rs" action="replace_item" item="impl PhysicsSnapshot" -->
```rust
impl PhysicsSnapshot {
    pub fn capture(world: &mut World) -> Self {
        // ...（第 6～7 章刚体状态采集保持不变，补读 compliance 并按 e.to_bits() 排序）...
#         let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
#         let substeps = world
#             .get_resource::<SubstepCount>()
#             .copied()
#             .unwrap_or_default()
#             .0;
#
#         let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
#         let raw_entities: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, With<Pos>>();
#             q.iter(world).collect()
#         };
#
#         for entity in raw_entities {
#             let col = world.get::<Collider>(entity);
#             let circle = world.get::<CircleCollider>(entity);
#             let rbox = world.get::<BoxCollider>(entity);
#             let Some(collider) = Collider::resolve(col, circle, rbox) else {
#                 continue;
#             };
#
#             let pos = world.get::<Pos>(entity).copied().unwrap_or_default().0;
#             let prev_pos = world.get::<PrevPos>(entity).map_or(pos, |p| p.0);
#             let rot = world.get::<Rot>(entity).copied().unwrap_or(Rot::ZERO);
#             let prev_rot = world.get::<PrevRot>(entity).map_or(rot, |r| r.0);
#             let vel = world.get::<Vel>(entity).map_or(Vec2::ZERO, |v| v.0);
#             let pre_solve_vel = world.get::<PreSolveVel>(entity).map_or(vel, |v| v.0);
#             let ang_vel = world.get::<AngVel>(entity).map_or(0.0, |w| w.0);
#             let pre_solve_ang_vel = world.get::<PreSolveAngVel>(entity).map_or(ang_vel, |w| w.0);
#             let mass_opt = world.get::<Mass>(entity).copied();
#             let is_static =
#                 world.get::<StaticBody>(entity).is_some() || mass_opt.is_none_or(|m| m.inv() == 0.0);
#             let mass = mass_opt.map_or(0.0, |m| m.0);
#             let inertia = world.get::<MomentOfInertia>(entity).map_or(0.0, |i| i.0);
#             let restitution = world
#                 .get::<Restitution>(entity)
#                 .copied()
#                 .unwrap_or_default()
#                 .0;
#             let friction = world
#                 .get::<Friction>(entity)
#                 .copied()
#                 .unwrap_or_default();
#             let compliance = world
#                 .get::<Compliance>(entity)
#                 .copied()
#                 .unwrap_or_default()
#                 .0;
#
#             let color_rgba = world
#                 .get::<MeshMaterial2d<ColorMaterial>>(entity)
#                 .and_then(|mat_handle| {
#                     world
#                         .get_resource::<Assets<ColorMaterial>>()
#                         .and_then(|assets| assets.get(&mat_handle.0))
#                         .map(|mat| mat.color.to_srgba().to_f32_array())
#                 });
#
#             entity_list.push((
#                 entity,
#                 BodySnapshot {
#                     is_static,
#                     pos,
#                     prev_pos,
#                     rot,
#                     prev_rot,
#                     vel,
#                     pre_solve_vel,
#                     ang_vel,
#                     pre_solve_ang_vel,
#                     mass,
#                     inertia,
#                     restitution,
#                     friction,
#                     compliance,
#                     collider,
#                     color_rgba,
#                 },
#             ));
#         }
#
        entity_list.sort_by_key(|(e, _)| e.to_bits());

        let mut joints = Vec::new();
        {
            let mut j_query = world.query::<(&DistanceJoint, Option<&Compliance>)>();
            for (joint, comp) in j_query.iter(world) {
                let idx_a = entity_list.iter().position(|(e, _)| *e == joint.entity_a);
                let idx_b = entity_list.iter().position(|(e, _)| *e == joint.entity_b);
                if let (Some(body_a), Some(body_b)) = (idx_a, idx_b) {
                    joints.push(JointSnapshot {
                        body_a,
                        body_b,
                        local_anchor_a: joint.local_anchor_a,
                        local_anchor_b: joint.local_anchor_b,
                        rest_length: joint.rest_length,
                        damping: joint.damping,
                        lambda: joint.lambda,
                        compliance: comp.map_or(0.0, |c| c.0),
                    });
                }
            }
        }

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
            joints,
        }
    }

    pub fn restore(&self, world: &mut World) {
        // ...（清空旧刚体与旧 DistanceJoint 实体，准备 spawned_entities 映射表）...
#         world.insert_resource(Gravity(self.gravity));
#         world.insert_resource(SubstepCount(self.substeps.max(1)));
#         if let Some(mut contacts) = world.get_resource_mut::<Contacts>() {
#             contacts.0.clear();
#         }
#
#         let to_despawn: Vec<Entity> = {
#             let mut q = world.query_filtered::<Entity, Or<(
#                 With<Pos>,
#                 With<DistanceJoint>,
#                 With<CircleCollider>,
#                 With<BoxCollider>,
#                 With<Collider>,
#             )>>();
#             q.iter(world).collect()
#         };
#         for entity in to_despawn {
#             let _ = world.despawn(entity);
#         }
#
#         let has_render_assets = world.contains_resource::<Assets<Mesh>>()
#             && world.contains_resource::<Assets<ColorMaterial>>();
#
        let mut spawned_entities = Vec::with_capacity(self.bodies.len());

        for b in &self.bodies {
#             let mut entity_mut = if b.is_static {
#                 world.spawn((
#                     StaticBody,
#                     Pos(b.pos),
#                     b.rot,
#                     Restitution(b.restitution),
#                     b.friction,
#                     Compliance(b.compliance),
#                     Aabb::default(),
#                     Transform {
#                         translation: b.pos.extend(0.0),
#                         rotation: Quat::from(b.rot),
#                         ..default()
#                     },
#                 ))
#             } else {
#                 world.spawn((
#                     (
#                         DynamicBody,
#                         Pos(b.pos),
#                         PrevPos(b.prev_pos),
#                         b.rot,
#                         PrevRot(b.prev_rot),
#                         Vel(b.vel),
#                         PreSolveVel(b.pre_solve_vel),
#                     ),
#                     (
#                         AngVel(b.ang_vel),
#                         PreSolveAngVel(b.pre_solve_ang_vel),
#                         Mass(b.mass),
#                         MomentOfInertia(b.inertia),
#                         Restitution(b.restitution),
#                         b.friction,
#                         Compliance(b.compliance),
#                         Aabb::default(),
#                         Transform {
#                             translation: b.pos.extend(0.0),
#                             rotation: Quat::from(b.rot),
#                             ..default()
#                         },
#                     ),
#                 ))
#             };
#
#             match b.collider {
#                 Collider::Circle { radius } => {
#                     entity_mut.insert(CircleCollider::new(radius));
#                 }
#                 Collider::Box { size } => {
#                     entity_mut.insert(BoxCollider::from_size(size));
#                 }
#             }
#
            let entity = entity_mut.id();
            spawned_entities.push(entity);

#             if has_render_assets {
#                 let rgba = b.color_rgba.unwrap_or(if b.is_static {
#                     [0.28, 0.33, 0.42, 1.0]
#                 } else {
#                     [0.22, 0.74, 0.97, 1.0]
#                 });
#                 let mesh_handle = {
#                     let mut meshes = world.resource_mut::<Assets<Mesh>>();
#                     match b.collider {
#                         Collider::Circle { radius } => meshes.add(Circle::new(radius)),
#                         Collider::Box { size } => meshes.add(Rectangle::new(size.x, size.y)),
#                     }
#                 };
#                 let mat_handle = {
#                     let mut mats = world.resource_mut::<Assets<ColorMaterial>>();
#                     mats.add(Color::srgba(rgba[0], rgba[1], rgba[2], rgba[3]))
#                 };
#                 world
#                     .entity_mut(entity)
#                     .insert((Mesh2d(mesh_handle), MeshMaterial2d(mat_handle)));
#             }
#         }

        for j in &self.joints {
            if let (Some(&entity_a), Some(&entity_b)) = (
                spawned_entities.get(j.body_a),
                spawned_entities.get(j.body_b),
            ) {
                world.spawn((
                    DistanceJoint {
                        entity_a,
                        entity_b,
                        local_anchor_a: j.local_anchor_a,
                        local_anchor_b: j.local_anchor_b,
                        rest_length: j.rest_length,
                        damping: j.damping,
                        lambda: j.lambda,
                    },
                    Compliance(j.compliance),
                ));
            }
        }
#
#         let _ = world.run_system_cached(update_aabbs);
#         let _ = world.run_system_cached(sync_transforms);
#     }
#
#     pub fn to_json(&self) -> Result<String, serde_json::Error> {
#         serde_json::to_string_pretty(self)
#     }
#
#     pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
#         serde_json::from_str(json)
#     }
#
#     pub fn save_to_file(&self, path: impl AsRef<Path>) -> std::io::Result<()> {
#         let json = self
#             .to_json()
#             .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
#         std::fs::write(path, json)
#     }
#
#     pub fn load_from_file(path: impl AsRef<Path>) -> std::io::Result<Self> {
#         let json = std::fs::read_to_string(path)?;
#         Self::from_json(&json)
#             .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))
#     }
}
```

**📄 文件：`my_xpbd/src/debug.rs`（更新 `fn draw_physics_gizmos`，绘制金色关节连线与锚点圆环）**
<!-- @step file="src/debug.rs" action="replace_item" item="fn draw_physics_gizmos" check="compile" -->
```rust
# #[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    // ...（刚体查询元组不变，新增 joints 与 positions 查询，点击 👁️ 展开）...
#     bodies: Query<(
#         &Pos,
#         Option<&Rot>,
#         Option<&Vel>,
#         Option<&Aabb>,
#         Option<&StaticBody>,
#         Option<&Mass>,
#         Option<&Collider>,
#         Option<&CircleCollider>,
#         Option<&BoxCollider>,
#     )>,
    joints: Query<&DistanceJoint>,
    positions: Query<(&Pos, Option<&Rot>)>,
) {
    // ...（第 6 章碰撞框、速度箭头与 AABB 绘制保持不变，点击 👁️ 展开）...
#     for (pos, rot, vel, aabb, static_marker, mass, col, circle, rbox) in &bodies {
#         let Some(shape) = Collider::resolve(col, circle, rbox) else {
#             continue;
#         };
#         let r = rot.copied().unwrap_or(Rot::ZERO);
#         let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);
#
#         let outline_color: Color = if is_static {
#             SLATE_GRAY.into()
#         } else {
#             LIME.into()
#         };
#         let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));
#
#         if config.show_colliders {
#             match shape {
#                 Collider::Circle { radius } => {
#                     gizmos.circle_2d(iso, radius, outline_color);
#                     let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);
#                     gizmos.line_2d(pos.0, spoke, outline_color);
#                 }
#                 Collider::Box { size } => {
#                     gizmos.rect_2d(iso, size, outline_color);
#                 }
#             }
#         }
#
#         if config.show_com_axes && !is_static {
#             let axis_len = 0.22;
#             gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::X * axis_len), ORANGE_RED);
#             gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
#         }
#
#         if config.show_velocities
#             && !is_static
#             && let Some(v) = vel
#             && v.0.length_squared() > 1e-4
#         {
#             gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
#         }
#
#         if config.show_aabbs
#             && let Some(box_aabb) = aabb
#         {
#             let center = 0.5 * (box_aabb.min + box_aabb.max);
#             let size = box_aabb.max - box_aabb.min;
#             gizmos.rect_2d(
#                 Isometry2d::from_translation(center),
#                 size,
#                 Color::srgba(1.0, 0.85, 0.2, 0.35),
#             );
#         }
#     }
#
    if config.show_joints {
        for joint in &joints {
            if let (Ok((pa, ra)), Ok((pb, rb))) =
                (positions.get(joint.entity_a), positions.get(joint.entity_b))
            {
                let wa = pa.0 + ra.copied().unwrap_or(Rot::ZERO).rotate_vec(joint.local_anchor_a);
                let wb = pb.0 + rb.copied().unwrap_or(Rot::ZERO).rotate_vec(joint.local_anchor_b);
                gizmos.line_2d(wa, wb, GOLD);
                gizmos.circle_2d(Isometry2d::from_translation(wa), 0.06, GOLD);
                gizmos.circle_2d(Isometry2d::from_translation(wb), 0.06, GOLD);
            }
        }
    }

#     if config.show_contacts {
#         for c in &contacts.0 {
#             gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
#             gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
#         }
#     }
#
#     if let Some(cursor) = slingshot.cursor_world {
#         if let Some(start) = slingshot.left_drag_start {
#             gizmos.circle_2d(Isometry2d::from_translation(start), 0.35, AQUA);
#             gizmos.arrow_2d(start, start + (start - cursor), WHITE);
#         }
#         if let Some(start) = slingshot.right_drag_start {
#             gizmos.rect_2d(
#                 Isometry2d::from_translation(start),
#                 Vec2::new(0.75, 0.55),
#                 GOLD,
#             );
#             gizmos.arrow_2d(start, start + (start - cursor), GOLD);
#         }
#     }
}
```
````

---

## Step 3：手敲铁链摆与七板弹性悬索桥（`examples/part8_joints_compliance.rs`）

现在新建 `examples/part8_joints_compliance.rs`，在窗口左侧挂一条 `Compliance::RIGID`（$\alpha = 0$）三节刚性混沌摆，在右侧用 `Compliance::from_stiffness(450.0)` 把 7 块桥板首尾相连搭在两座静态石墩之间，并从桥面上方投下两颗 $2.4\,\text{kg}$ 的测试重球（相机与静态石墩网格样板已折叠，点击右上角 `👁️` 可展开完整示例）：

**📄 文件：`my_xpbd/examples/part8_joints_compliance.rs`（新建刚性链摆与七板弹性悬索桥收官演示）**
<!-- @step file="examples/part8_joints_compliance.rs" action="write" check="compile" -->
```rust
use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
#         .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
#         .insert_resource(DebugGizmoConfig {
#             show_colliders: false,
#             show_velocities: false,
#             show_contacts: true,
#             show_com_axes: false,
#             show_aabbs: false,
#             show_joints: true,
#             ..default()
#         })
        .add_systems(Startup, setup)
        .run();
}

fn setup(
#     mut commands: Commands,
#     mut meshes: ResMut<Assets<Mesh>>,
#     mut materials: ResMut<Assets<ColorMaterial>>,
) {
    // ...（生成 2D 正交相机与锚点/摆锤/桥板/重球颜色材质，点击 👁️ 展开）...
#     commands.spawn((
#         Camera2d,
#         Projection::Orthographic(OrthographicProjection {
#             scale: 0.022,
#             ..OrthographicProjection::default_2d()
#         }),
#     ));
#
#     let anchor_mat = materials.add(Color::srgb(0.42, 0.48, 0.60));
#     let pendulum_mat = materials.add(Color::srgb(0.22, 0.80, 0.96));
#     let plank_mat = materials.add(Color::srgb(0.96, 0.66, 0.24));
#     let weight_mat = materials.add(Color::srgb(0.96, 0.38, 0.46));
#
#     let pivot_pos = Vec2::new(-6.2, 4.2);
#     let mut prev_entity = commands
#         .spawn((
#             StaticBody,
#             Pos(pivot_pos),
#             CircleCollider::new(0.22),
#             Mesh2d(meshes.add(Circle::new(0.22))),
#             MeshMaterial2d(anchor_mat.clone()),
#             Transform::from_translation(pivot_pos.extend(0.0)),
#         ))
#         .id();
#
    let link_len = 1.45;
#     let bob_mesh = meshes.add(Circle::new(0.28));
    for i in 1..=3 {
        let bob_pos = pivot_pos + Vec2::new(link_len * (i as f32), 0.0);
        let bob = commands
            .spawn((
#                 Mesh2d(bob_mesh.clone()),
#                 MeshMaterial2d(pendulum_mat.clone()),
                DynamicCircleBuilder::new(0.28)
#                     .pos(bob_pos)
#                     .mass(1.2)
#                     .restitution(0.4)
                    .build(),
            ))
            .id();

        commands.spawn((
            DistanceJoint::new(prev_entity, bob, link_len).with_damping(0.2),
            Compliance::RIGID,
        ));
        prev_entity = bob;
    }

#     let left_post_pos = Vec2::new(-1.8, 0.5);
#     let plank_count = 7usize;
#     let plank_size = Vec2::new(1.05, 0.28);
#     let gap = 0.18;
#     let step_x = plank_size.x + gap;
#     let right_post_pos = left_post_pos + Vec2::new((plank_count as f32 + 1.0) * step_x, 0.0);
#
    // ...（生成左右两座静态石墩 left_post 与 right_post，点击 👁️ 展开）...
#     let post_mesh = meshes.add(Rectangle::new(0.5, 0.5));
#     let left_post = commands
#         .spawn((
#             Mesh2d(post_mesh.clone()),
#             MeshMaterial2d(anchor_mat.clone()),
#             StaticBoxBuilder::from_wh(0.5, 0.5)
#                 .pos(left_post_pos)
#                 .build(),
#         ))
#         .id();
#     let right_post = commands
#         .spawn((
#             Mesh2d(post_mesh),
#             MeshMaterial2d(anchor_mat),
#             StaticBoxBuilder::from_wh(0.5, 0.5)
#                 .pos(right_post_pos)
#                 .build(),
#         ))
#         .id();
#
#     let plank_mesh = meshes.add(Rectangle::new(plank_size.x, plank_size.y));
#     let half_w = plank_size.x * 0.5;
    let spring_compliance = Compliance::from_stiffness(450.0);

#     let mut prev_node = left_post;
#     let mut prev_right_anchor = Vec2::new(0.25, 0.0);
#
    for i in 0..plank_count {
        let p_pos = left_post_pos + Vec2::new(((i + 1) as f32) * step_x, 0.0);
        let plank = commands
            .spawn((
#                 Mesh2d(plank_mesh.clone()),
#                 MeshMaterial2d(plank_mat.clone()),
                DynamicBoxBuilder::new(plank_size)
#                     .pos(p_pos)
#                     .mass(0.9)
#                     .restitution(0.15)
#                     .friction_coeff(0.7)
                    .build(),
            ))
            .id();

        commands.spawn((
            DistanceJoint::new(prev_node, plank, gap)
                .with_anchors(prev_right_anchor, Vec2::new(-half_w, 0.0))
                .with_damping(2.5),
            spring_compliance,
        ));

        prev_node = plank;
        prev_right_anchor = Vec2::new(half_w, 0.0);
    }

    commands.spawn((
        DistanceJoint::new(prev_node, right_post, gap)
            .with_anchors(prev_right_anchor, Vec2::new(-0.25, 0.0))
            .with_damping(2.5),
        spring_compliance,
    ));

    // ...（在悬索桥正上方投下两颗 2.4 kg 测试重球，点击右上角 👁️ 展开）...
#     for (x, y, r) in [(2.2, 4.0, 0.42), (4.4, 5.4, 0.50)] {
#         commands.spawn((
#             Mesh2d(meshes.add(Circle::new(r))),
#             MeshMaterial2d(weight_mat.clone()),
#             DynamicCircleBuilder::new(r)
#                 .pos(Vec2::new(x, y))
#                 .mass(2.4)
#                 .restitution(0.25)
#                 .friction_coeff(0.6)
#                 .build(),
#         ));
#     }
}
```

运行我们的收官演示：

```bash
cargo run --example part8_joints_compliance
```

看着左侧三节铁链毫无拉伸地狂野甩动，而右侧两颗 $2.4\,\text{kg}$ 的重球砸上悬索桥时，7 块木板顺着金色关节锚点连成的悬链线柔性下沉、耗散震动并托住重球——恭喜你！到这里为止，你已经从零手敲出了一台完整支持刚体碰撞、子步堆叠、SAT 裁剪、二维旋量、单步快照、库仑摩擦与柔度关节的 2D XPBD 物理引擎！

```admonish note title="本章成品代码与对照验证"
按上面 3 步逐块敲完后，你的本地工程应与仓库中的第 8 章收官成品 crate 100% 一致：
- **本章完整独立工程**：[**`chapters/ch08_compliance_joints`**](https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch08_compliance_joints)（可直接在该目录下运行 `cargo run --example part8_joints_compliance`）
- **核心源码直达**：[`src/solver.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch08_compliance_joints/src/solver.rs) · [`src/debug.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch08_compliance_joints/src/debug.rs) · [`examples/part8_joints_compliance.rs`](https://github.com/VitalyAnkh/bevy_newton/blob/main/chapters/ch08_compliance_joints/examples/part8_joints_compliance.rs)
- **全书自动回放与物理运行时校验**：在仓库根目录执行 `python3 book/scripts/verify_chapters.py`，可一键从第 0 章到第 8 章自动回放验证中英双语全部代码块与无头物理测试！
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
    subgraph Core["my_xpbd 核心管线 (FixedUpdate + 12 子步 XPBD 闭环)"]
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
   在 `solve_distance_joints` 刚结束、进入 `UpdateVelocities` 之前，`joint.lambda` 直接给出了桥索承受的真实物理拉力 $F = |\text{joint.lambda}| / h^2$（单位：牛顿 $\text{N}$）！在 `SubstepSet::SolvePositions` 末尾加一个 10 行的小系统：一旦拉力超过 `180.0 N` 就 `commands.entity(joint_entity).despawn()`。用鼠标左键把重球狠砸向桥心，欣赏悬索桥从中崩断、向两侧石墩摆荡的演出！
3. **50 行代码升级空间哈希宽相**：
   打开 `src/collision.rs` 的 `collect_collision_pairs`，用 `HashMap<(i32, i32), Vec<usize>>` 按 `cell_size = 2.0` 把每个 `Aabb` 装进覆盖的整数格点再做去重判交，往第 2 章弹珠盆里一口气倒进 2,000 颗弹珠体验帧率飞跃！
