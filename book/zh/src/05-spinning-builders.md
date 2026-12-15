# 二维旋转动力学与刚体构造器

<!-- toc -->

在上一章末尾的货架边缘测试里，我们亲眼撞见了一幕滑稽的物理穿帮：把一只动态木箱丢在窄平台边缘，哪怕它右边有 $70\%$ 的身体已经悬空探出悬崖外，整只木箱依然端端正正地悬在半空，像被无形升降机夹住的“冰球砖块”一样绝不低头翻倒；哪怕拿一颗高速圆球狠狠砸向长木梁的最右端，整根木梁也只会水平平移，连一度都不会转。

原因很直白：到上一章为止，我们的刚体只有平面平动的两个自由度 $(x, y)$（`Pos`、`Vel`、`Mass`），而且第 02 章写下的圆与矩形窄相 `collide_circle_aabb` 还只能处理不旋转的正放矩形。今天，我们正式补齐二维刚体的第三个自由度——**朝向角 $\theta$**。

![偏心撞击激活旋转动力学：小球击中悬浮木梁边角引发力矩旋转与轨迹弧线](images/ch05-spinning-bodies.png)

### 本章手敲路线图

我们将分四步在上一章代码的基础上层层迭代，把“冰球砖块”升级为能翻滚、能倾倒、能平稳叠高的完整二维刚体引擎：

1. **第 1 步：手敲单位圆旋子 `Rot { cos, sin }`、`MomentOfInertia` 与 3 行旋转窄相回馈**——从推门把手与花样滑冰建立力矩和转动惯量直觉，实现零三角函数开销的 `Rot`（含无反三角函数的半角转 `Quat` 推导），并见证第 02 章的正放 `collide_circle_aabb` 如何仅凭 3 行 `Rot::inv()` 包装就升级为任意旋转箱体碰撞！
2. **第 2 步：给积分器与速度导出接上旋转闭环**——在 `integrate`、`update_velocities` 和 `sync_transforms` 中演进 `Rot` 与 `PrevRot`，逐行看懂 `prev_rot.0.inv().mul(*rot).as_angle() / h` 如何彻底避开 $\pm\pi$ 角度跳变炸弹。
3. **第 3 步：从单点旋转 XPBD 迭代到 $2\times 2$ Catto 联立块求解器**——推导力臂叉乘 $\mathbf{r} \times \mathbf{n}$、接触点速度 $\mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp$ 与广义逆质量 $w_{\text{eff}}$；先写通单点旋转求解让偏心木梁转起来，再针对平叠双接触点的左右微晃局限，逐行手敲 `2×2` 联立块求解器。
4. **第 4 步：重构 14 组件生成样板（[Bevy `0.20`](https://bevyengine.org/) `#[require(...)]` 与 Builder）、手算验算与 3D 升维**——用 Bevy `0.20` 原生必需组件与链式构造器收拢实体生成代码，逐毫米手算 $1\,\text{kg}$ 小球撞击 $2\,\text{kg}$ 木梁右上角真账，最后看懂 2D 旋子如何一路通向 3D 引擎的四元数、$3\times 3$ 惯性张量与陀螺力矩。

---

## 第 1 步：手敲 `Rot { cos, sin }`、`MomentOfInertia` 与旋转窄相升级

### 1. 三十秒旋转物理直觉：推门把手、花样滑冰与空心铁管

动手敲代码前，用每天手边都在发生的三件小事把旋转的核心物理量钉牢：
- **力臂与力矩（推门合页 vs 推门把手）**：用同样 $20\,\text{N}$ 的力推厚木门，按在离合页 $2\,\text{cm}$ 处门纹丝不动，按在 $80\,\text{cm}$ 外的门把手上轻轻一拨就开（转动杠杆差了 **40 倍**）；如果你顺着门板平面正对合页往轴心里怼（力的延长线穿过转轴），使多大力门都不会转。**力矩**只认“从转轴指向施力点的力臂 $\mathbf{r}$ 与力之间的垂直分量”——这就是稍后二维叉乘 $\mathbf{r} \times \mathbf{n}$ 的全部几何含义。
- **转动惯量（花样滑冰收臂提速）**：冰上旋转的选手把平举的双臂猛地抱回胸前，体重一克没变，转速却飙升三倍！因为抵抗旋转的**转动惯量 $I = \sum m_i r_i^2$** 按质量离转轴距离 $r$ 的**平方**计权——质量越往边缘散开，越难拧转。
- **同质量滚坡（实心圆柱 vs 薄壁空心铁管）**：同样重 $2\,\text{kg}$、外径相同的实心盘和空心管从斜坡松手，永远是实心盘赢：空心管全部质量挤在最外圈（$I = m r^2$），而实心盘一半质量靠内圈（$I = \frac{1}{2} m r^2$），空心管的旋转惯性足足大了一倍！

### 2. 为什么存 `Rot { cos, sin }` 而不是裸 `f32` 弧度？

要在 2D 引擎里加朝向，最直觉的写法是 `struct Rot(pub f32)` 存弧度 $\theta$。但只要放进每秒 720 次的子步内循环，裸弧度的两条软肋立刻暴露：
1. **高频三角函数重复开销**：每次把局部顶点 $(x, y)$ 转到世界空间都要算 $(x\cos\theta - y\sin\theta,\; x\sin\theta + y\cos\theta)$，成百上千次碰撞检测反复调用超越函数 `sin_cos()`；
2. **$\pm\pi$ 分支切口处的 $2\pi$ 跳变灾难**：假设上一子步 $\theta_{\text{prev}} = +3.13\,\text{rad}$，这一子步逆时针微转 $0.03\,\text{rad}$ 跨过 $\pi$ 变成 $\theta = -3.123\,\text{rad}$。直接相减 $(\theta - \theta_{\text{prev}}) / h$ 会算出倒退 $-6.253\,\text{rad}$ 的假象，瞬间炸出 **$-4500\,\text{rad/s}$** 的恐怖伪角速度！

解药与 3D 引擎用单位四元数代替欧拉角如出一辙：在二维平面上，我们直接把单位圆上的坐标 $(\cos\theta, \sin\theta)$ 存进 **`Rot { cos, sin }`**（即二维旋子 / 单位复数 $z = \cos\theta + i\sin\theta$，$\cos^2\theta + \sin^2\theta = 1$）！

![单位圆旋子复数乘法合成旋转与逆旋转变换到箱体局部坐标系](images/svg/rotor-complex-multiplication.svg)

新建旋转模块，手敲 `Rot`、`PrevRot` 以及角速度与转动惯量组件：

```rust
/// 二维单位圆旋子 `(cos θ, sin θ)`：无三角函数完成坐标变换，彻底免疫 2π 角度跳变。
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}

impl Default for Rot {
    fn default() -> Self {
        Self::ZERO
    }
}

impl Rot {
    pub const ZERO: Self = Self { cos: 1.0, sin: 0.0 };

    #[inline]
    pub fn from_angle(radians: f32) -> Self {
        let (sin, cos) = radians.sin_cos();
        Self { cos, sin }
    }

    #[inline]
    pub fn from_degrees(degrees: f32) -> Self {
        Self::from_angle(degrees.to_radians())
    }

    #[inline]
    pub fn as_angle(self) -> f32 {
        self.sin.atan2(self.cos)
    }

    #[inline]
    pub fn cos(self) -> f32 { self.cos }

    #[inline]
    pub fn sin(self) -> f32 { self.sin }

    /// 合成两次旋转（θ_self + θ_rhs）：对应单位复数乘法 (c1 + i s1)(c2 + i s2)。
    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            cos: self.cos * rhs.cos - self.sin * rhs.sin,
            sin: self.sin * rhs.cos + self.cos * rhs.sin,
        }
    }

    /// 逆旋转（-θ）：对应复共轭，仅翻转 sin 符号！
    #[inline]
    pub fn inv(self) -> Self {
        Self { cos: self.cos, sin: -self.sin }
    }

    /// 将二维向量逆时针旋转 θ 角。
    #[inline]
    pub fn rotate_vec(self, vec: Vec2) -> Vec2 {
        Vec2::new(
            vec.x * self.cos - vec.y * self.sin,
            vec.x * self.sin + vec.y * self.cos,
        )
    }

    /// 重新归一化回单位圆，消除上千次子步连乘积累的浮点漂移。
    #[inline]
    pub fn normalize(self) -> Self {
        let len_sq = self.cos * self.cos + self.sin * self.sin;
        if len_sq > 1e-12 {
            let inv_len = len_sq.sqrt().recip();
            Self { cos: self.cos * inv_len, sin: self.sin * inv_len }
        } else {
            Self::ZERO
        }
    }
}

impl From<Rot> for Quat {
    /// 利用半角代数恒等式直接将 (cos θ, sin θ) 转为绕 Z 轴单位四元数，零 atan2 / sin_cos 调用！
    #[inline]
    fn from(rot: Rot) -> Self {
        let rot = rot.normalize();
        if rot.cos >= 0.0 {
            let t = 1.0 + rot.cos;
            let d = (t * 2.0).sqrt().recip();
            Quat::from_xyzw(0.0, 0.0, rot.sin * d, t * d)
        } else {
            let t = 1.0 - rot.cos;
            let d = (t * 2.0).sqrt().recip();
            Quat::from_xyzw(0.0, 0.0, t * d, rot.sin * d)
        }
    }
}

/// 当前子步起点朝向（用于反推隐式角速度）。
#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PrevRot(pub Rot);

/// 角速度（单位 rad/s，逆时针为正）与求解前预测角速度快照。
#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct AngVel(pub f32);

#[derive(Component, Debug, Default, Clone, Copy, PartialEq)]
pub struct PreSolveAngVel(pub f32);

/// 转动惯量 I（单位 kg·m²）：实心圆盘 ½ m r²，实心矩形 (1/12) m (w² + h²)。
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct MomentOfInertia(pub f32);

impl Default for MomentOfInertia {
    fn default() -> Self { Self(1.0) }
}

impl MomentOfInertia {
    pub const LOCKED: Self = Self(0.0);

    #[inline]
    pub fn for_circle(mass: f32, radius: f32) -> Self {
        if mass > 0.0 && mass.is_finite() && radius > 0.0 {
            Self(0.5 * mass * radius * radius)
        } else {
            Self::LOCKED
        }
    }

    #[inline]
    pub fn for_box(mass: f32, size: Vec2) -> Self {
        if mass > 0.0 && mass.is_finite() && size.x > 0.0 && size.y > 0.0 {
            Self((1.0 / 12.0) * mass * size.length_squared())
        } else {
            Self::LOCKED
        }
    }

    #[inline]
    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() { 1.0 / self.0 } else { 0.0 }
    }
}
```

这里有两处极容易跳过去但必须看懂的设计巧思：

1. **逐行推导 `From<Rot> for Quat` 的左右两个分支为什么绝不除零**：
   Bevy 的 3D `Transform.rotation` 需要绕 $Z$ 轴旋转 $\theta$ 的单位四元数 $q = (0, 0, \sin\frac{\theta}{2}, \cos\frac{\theta}{2})$。利用半角恒等式 $1 + \cos\theta = 2\cos^2\frac{\theta}{2}$ 与 $\sin\theta = 2\sin\frac{\theta}{2}\cos\frac{\theta}{2}$：
   - **当 `rot.cos >= 0.0`（角度在 $[-90^\circ, +90^\circ]$ 内）**：$t = 1 + \cos\theta \ge 1.0$，分母 $\sqrt{2t} = 2\cos\frac{\theta}{2} \ge \sqrt{2}$ 远离零点！此时 $w = \frac{t}{\sqrt{2t}} = \cos\frac{\theta}{2}$，$z = \frac{\sin\theta}{\sqrt{2t}} = \sin\frac{\theta}{2}$。
   - **为什么要有 `else` 分支？** 因为当刚体转到接近 $180^\circ$（$\cos\theta \to -1$）时，$1 + \cos\theta \to 0$，第一个分支会出现 $0 / 0$ 精度崩塌！切到 `else` 分支改令 $t = 1 - \cos\theta = 2\sin^2\frac{\theta}{2} > 1.0$，分母 $\sqrt{2t} = 2|\sin\frac{\theta}{2}| \ge \sqrt{2}$ 同样稳如泰山，此时 $z = \frac{t}{\sqrt{2t}}$，$w = \frac{\sin\theta}{\sqrt{2t}}$（四元数 $q$ 与 $-q$ 代表同一个三维旋转）。全程只需一次 `sqrt()`，零反三角函数！
2. **为什么朝向用 `Rot`，而角速度 `AngVel(pub f32)` 必须保持标量 `f32`？**
   单位圆上的点每转一圈就回到原地，根本分不清“每秒转半圈（$\pi\,\text{rad/s}$）”和“每秒转两圈半（$5\pi\,\text{rad/s}$）”！朝向生活在有界圆周 $SO(2)$ 上，而角速度是无界变化率，只要单子步转角 $|\omega h| < \pi$（在 $h = \frac{1}{720}\,\text{s}$ 下允许高达每秒 **360 圈** 的转速！），标量 `f32` 就能无损表达任意快慢的旋转。

### 3. 跨章伏笔兑现：`Rot::inv()` 三行代码打通旋转窄相与包围盒！

现在迎来全书最痛快的一次**跨章设计回馈**！还记得我们在第 02 章手敲的正放矩形与圆球碰撞 `collide_circle_aabb` 吗？当时我们用 `local_c = circle_pos - box_pos` 和 `local_c.clamp(-half, half)` 干净利落地解出了外部最近点与内部最浅轴救援。

现在矩形旋转了任意角度 `box_rot: Rot`，难道我们要推倒重写一套求圆到四条斜线段距离的几何代码吗？**完全不需要！** 站在旋转木箱自己的局部坐标系里看，它自己依然是一块端端正正的 $[-\mathbf{h}, +\mathbf{h}]$ 正放矩形！只需在入口加一行 `box_rot.inv().rotate_vec(...)` 把球心拉进箱体局部空间，出口再用 `box_rot.rotate_vec(...)` 把法线和接触点转回世界空间，第 02 章中间那二十行核心钳制数学**连一个标点都不用改**：

```rust
pub fn collide_circle_box(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_rot: Rot, // <-- 新增：接收木箱的二维旋子朝向
    box_size: Vec2,
) -> Option<ContactManifold> {
    let half = box_size * 0.5;
    // <-- 新增第 1 行：用逆旋转把球心拉进木箱未旋转的局部坐标系！
    let local_c = box_rot.inv().rotate_vec(circle_pos - box_pos);

    // 下面整段 clamp 与圆心深入内部救援逻辑，与第 02 章原封不动！
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    let (local_normal, penetration, local_point) = if dist_sq > 1e-12 {
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        (-delta / dist, circle_radius - dist, clamped)
    } else {
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            (Vec2::new(-out_x, 0.0), circle_radius + dx, Vec2::new(out_x * half.x, local_c.y))
        } else {
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            (Vec2::new(0.0, -out_y), circle_radius + dy, Vec2::new(local_c.x, out_y * half.y))
        }
    };

    // <-- 新增第 2、3 行：把局部法线和表面接触点正向旋转回世界空间！
    let normal = box_rot.rotate_vec(local_normal);
    let box_surface_point = box_pos + box_rot.rotate_vec(local_point);
    let point = box_surface_point + normal * (0.5 * penetration);

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint { point, penetration }],
    })
}
```

与此同时，上一章特意预留局部轴参数的 `collide_box_box` 与第 03 章的 `update_aabbs` 也一并顺理成章接上 `Rot`：
- 在 **`collide_box_box(pos_a, rot_a: Rot, size_a, pos_b, rot_b: Rot, size_b)`** 开头，用四行旋子变换算出两条旋转局部轴：`let u_a = rot_a.rotate_vec(Vec2::X); let v_a = rot_a.rotate_vec(Vec2::Y);`（对 B 同理），后面 80 行 4 轴 SAT 与边裁剪原封不动！
- 在 **`update_aabbs`** 中，防止 $4.0 \times 0.4$ 的长木条竖转 $90^\circ$ 捅出宽相包围盒，直接用 `Rot` 现成的余弦正弦绝对值投影出旋转矩形外包宽高（正是第 04 章投影半径公式在世界 $X, Y$ 轴上的特例！）：
  ```rust
  Collider::Box { size } => {
      let c = rot.cos().abs(); // <-- 新增：零三角函数算出旋转外包框
      let s = rot.sin().abs();
      let w = size.x * c + size.y * s;
      let h = size.x * s + size.y * c;
      Vec2::new(0.5 * w + margin, 0.5 * h + margin)
  }
  ```

---

## 第 2 步：升级积分与隐式角速度导出（告别 $\pm\pi$ 跳变）

接下来把旋转状态并入子步循环的第 1 步（`integrate`）、第 3 步（`update_velocities`）以及外层的 `sync_transforms`：

```rust
#[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    mut bodies: Query<
        (
            &mut Pos,
            &mut PrevPos,
            &mut Vel,
            Option<&mut PreSolveVel>,
            // <-- 新增：可选旋转四件套，让纯质点与刚体同场共存
            Option<(&mut Rot, &mut PrevRot, &mut AngVel, Option<&mut PreSolveAngVel>)>,
            &Mass,
        ),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0;
    if h <= 0.0 { return; }

    for (mut pos, mut prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
        if mass.inv() == 0.0 { continue; }

        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;
        if let Some(mut pre_vel) = pre_solve_vel {
            pre_vel.0 = vel.0;
        }

        // <-- 新增：保存子步起点朝向 PrevRot，按角速度推进预测朝向，并快照 PreSolveAngVel
        if let Some((mut rot, mut prev_rot, ang_vel, pre_solve_ang)) = rot_bundle {
            prev_rot.0 = *rot;
            if ang_vel.0 != 0.0 {
                *rot = rot.mul(Rot::from_angle(ang_vel.0 * h)).normalize();
            }
            if let Some(mut pre_ang) = pre_solve_ang {
                pre_ang.0 = ang_vel.0;
            }
        }
    }
}

#[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<
        (
            &Pos,
            &PrevPos,
            &mut Vel,
            Option<&Rot>,
            Option<&PrevRot>,
            Option<&mut AngVel>,
            &Mass,
        ),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0;
    if h <= 0.0 { return; }
    let inv_h = 1.0 / h;

    for (pos, prev_pos, mut vel, rot, prev_rot, ang_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 { continue; }
        vel.0 = (pos.0 - prev_pos.0) * inv_h;

        // <-- 新增：用逆旋子乘当前旋子求相对转角差 ΔR = R_prev⁻¹ ⊗ R，反推隐式角速度！
        if let (Some(r), Some(pr), Some(mut w)) = (rot, prev_rot, ang_vel) {
            let delta_rot = pr.0.inv().mul(*r);
            w.0 = delta_rot.as_angle() * inv_h;
        }
    }
}

pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
    for (mut transform, pos, rot) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
        if let Some(r) = rot {
            transform.rotation = Quat::from(*r); // <-- 新增：零三角函数同步 2D 朝向到 Bevy Transform
        }
    }
}
```

重点细品 `update_velocities` 里那两行 `let delta_rot = pr.0.inv().mul(*r); w.0 = delta_rot.as_angle() * inv_h;`：
- 回到第 1 步那个让裸弧度崩溃的跨界算例：设上一子步 $\theta_{\text{prev}} = +3.13\,\text{rad}$，本子步逆时针转了 $+0.03\,\text{rad}$ 跨过 $\pi$ 到达 $-3.123\,\text{rad}$。
- `pr.0.inv().mul(*r)` 在单位复数上计算的是旋转角之差 $(-3.123) - 3.13 \equiv +0.03\,\text{rad}$，得到的 `delta_rot` 精确等于 $(\cos 0.03,\; \sin 0.03) \approx (0.99955,\; +0.029995)$！
- 此时对这个微小相对旋子调一次 `atan2`，吐出来的就是干干净净的 `+0.03`，除以 `h` 还原出真实角速度，整个引擎里连一行 `rem_euclid(TAU)` 补丁都不需要！

---

## 第 3 步：从单点旋转 XPBD 迭代到 $2\times 2$ 联立块求解器

现在来到全章最核心的一步：当两个刚体在偏离质心的接触点相撞时，冲量该如何在“推走质心”和“拧转角度”之间精确分配？

### 1. 推导力臂叉乘、接触点速度 $\mathbf{v}_c$ 与广义逆质量 $w_{\text{eff}}$

记刚体质心为 $\mathbf{p}$，表面接触点为 $\mathbf{c}$，从质心指向接触点的**力臂向量**为 $\mathbf{r} = \mathbf{c} - \mathbf{p}$。把二维平面放在三维空间 $z = 0$ 层（角速度 $\boldsymbol{\omega} = (0, 0, \omega)$）：
1. **接触点的真实总速度 $\mathbf{v}_c$**：刚体绕质心自转时，力臂末端扫出的切向线速度是 $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y,\; \omega r_x) = \omega \mathbf{r}^\perp$（其中 $\mathbf{r}^\perp = (-r_y, r_x)$ 即 `glam` 的 `r.perp()`）。加上质心平动速度 $\mathbf{v}$：
   $$
   \mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp
   $$
2. **二维标量叉乘（力矩）**：作用在力臂 $\mathbf{r}$ 处的冲量 $\mathbf{J}$ 绕质心产生的 $Z$ 轴标量力矩为：
   $$
   \mathbf{r} \times \mathbf{J} = r_x J_y - r_y J_x = \mathbf{r}^\perp \cdot \mathbf{J}
   $$

![刚体接触点总速度 v_c = v + ω r⊥ 的平动与转动切向速度矢量合成](images/svg/contact-point-velocity-perp.svg)

现在设刚体 A 与刚体 B 在接触点沿法线 $\mathbf{n}$（A $\to$ B）穿透深度为 $d > 0$。在接触点对 B 施加位置冲量 $+\Delta\lambda_n \mathbf{n}$、对 A 施加 $-\Delta\lambda_n \mathbf{n}$，两刚体的质心平移与角度微转分别为：

$$
\begin{aligned}
\Delta\mathbf{p}_A &= -w_A \Delta\lambda_n \mathbf{n}, &\qquad \Delta\theta_A &= -I_A^{-1}(\mathbf{r}_A \times \mathbf{n})\Delta\lambda_n \\
\Delta\mathbf{p}_B &= +w_B \Delta\lambda_n \mathbf{n}, &\qquad \Delta\theta_B &= +I_B^{-1}(\mathbf{r}_B \times \mathbf{n})\Delta\lambda_n
\end{aligned}
$$

角度微转 $\Delta\theta$ 让接触点额外扫过位移 $\Delta\theta\,\mathbf{r}^\perp$，故两接触点的总位移差沿法线 $\mathbf{n}$ 的投影（利用 $\mathbf{r}^\perp \cdot \mathbf{n} = \mathbf{r} \times \mathbf{n}$）必须恰好抵消穿透 $d$：

$$
(\Delta\mathbf{c}_B - \Delta\mathbf{c}_A) \cdot \mathbf{n} = \Delta\lambda_n \left[ \underbrace{w_A + \frac{(\mathbf{r}_A \times \mathbf{n})^2}{I_A}}_{w_{\text{eff}, A}} + \underbrace{w_B + \frac{(\mathbf{r}_B \times \mathbf{n})^2}{I_B}}_{w_{\text{eff}, B}} \right] = d
$$

![旋子朝向 Rot(cos θ, sin θ)、接触力臂 r、叉乘力矩 r × n 与角度修正 Δθ 几何图解](images/svg/rot-cos-sin-torque.svg)

看看这个结果有多漂亮——**第 01 章质点位置与速度冲量公式 $\Delta\lambda_n = \frac{d}{w_A + w_B}$ 的代数结构丝毫未变！** 我们只是把纯平动逆质量 $w_i$ 升级成了考虑力臂杠杆的**广义逆质量（Generalized Inverse Mass）** $w_{\text{eff}, i} = w_i + I_i^{-1}(\mathbf{r}_i \times \mathbf{n})^2$：
- 正中靶心或撞上圆球（$\mathbf{r} \times \mathbf{n} = 0$）：旋转项归零，自动退化回第 01 章纯平动公式；
- 撞击细木梁末端（$|\mathbf{r} \times \mathbf{n}|$ 很大）：$w_{\text{eff}}$ 显著变大，意味着末端“一碰就顺势转开”，质心平动减小而旋转角位移增大！

先把这三个十行不到的基础算子敲进代码：

```rust
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}
```

### 2. 第 1 版旋转求解：升级力臂字段与单接触点投影

为了把力臂传给位置与速度求解器，我们现在才名正言顺地给上一章的 `ContactPoint` 添上 `r_a, r_b` 两个力臂字段，并把第 01 章沿用至今的三元组 `Contacts(Vec<(Entity, Entity, Vec2)>)` 升级为结构清晰的 `SolvedContact`：

```rust
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoint {
    pub point: Vec2,
    pub r_a: Vec2, // <-- 新增：从刚体 A 质心指向接触点的力臂 (point - pos_a)
    pub r_b: Vec2, // <-- 新增：从刚体 B 质心指向接触点的力臂 (point - pos_b)
    pub penetration: f32,
}

/// 由 solve_positions 写入、供 solve_velocities 计算接触点反弹速度的已解接触记录。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub r_a: Vec2, // <-- 新增：从刚体 A 质心指向接触点的力臂
    pub r_b: Vec2, // <-- 新增：从刚体 B 质心指向接触点的力臂
    pub normal: Vec2,
}

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);
```

```admonish warning title="前后呼应必查：升级 r_a / r_b 后，别漏了 (Box, Circle) 分支里的力臂交换！"
立刻翻回第 04 章第 1 步的 `collide_shapes`！在 `(Collider::Box, Collider::Circle)` 分支里，我们把 `(圆 B, 箱 A)` 颠倒顺序传给了 `collide_circle_box`，因此返回的 `pt.r_a` 存的是**圆 B** 的力臂，`pt.r_b` 存的是**箱 A** 的力臂！
现在必须在翻转法线的正下方补上力臂交换：
`manifold.normal = -manifold.normal;`
`for pt in &mut manifold.points { std::mem::swap(&mut pt.r_a, &mut pt.r_b); }`
漏掉这句 `swap`，箱子长长的边角力臂就会张冠李戴安到圆球头上，撞击瞬间旋转方向彻底错乱！
```

在单接触点（`pt_count == 1`，如球撞木梁边角、或斜木箱尖角戳进平面）下，位置投影与接触点速度反弹写起来一气呵成：
1. 先从流形穿透中点还原两刚体各自真实的**表面锚点局部坐标**：
   `surface_ra = cp.r_a + normal * (0.5 * cp.penetration)`（因为法线从 A 指向 B，A 的刺入外表面比中点更靠 `+normal` 半个穿透深度，B 的刺入表面更靠 `-normal` 半个深度！），用 `rot.inv().rotate_vec(...)` 存为局部锚点；
2. 算出 `dl = depth / (w_a + w_b)` 与 `impulse = dl * normal`，平动更新 `pos_a -= inv_mass_a * impulse; pos_b += inv_mass_b * impulse;`，角度同步更新：
   `dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);`
   `dtheta_b =  inv_inertia_b * cross_2d(curr_rb, impulse);`
3. 在 `solve_velocities` 中，把原本的质心速度差 `(vel_a - vel_b).dot(n)` 升级为**接触点总速度差** `(contact_velocity(vel_a, ang_vel_a, r_a) - contact_velocity(vel_b, ang_vel_b, r_b)).dot(n)`（`pre_vn` 同样计入 `PreSolveAngVel`！），再按同一个 `w_a + w_b` 分配线速度与角速度冲量！

跑一下上一章末尾那个“$70\%$ 悬空在货架边缘的木箱”——**成了！台角支点产生顺时针力矩，悬空木箱立刻低头绕着台角翻滚坠落；拿高速小球偏心砸向悬浮木梁右端，木梁一边后退一边飞速旋转！**

### 3. 发现单点顺序循环的局限，迭代手敲 `2×2` Catto 联立块求解器

但是，试着把 **5 只平放的方形木箱端端正正叠成一座平底塔**，仔细盯着塔身看：为什么原本严丝合缝的平底木箱，开启旋转后反而会出现极其细微的左右跷跷板微晃？

病根一目了然：第 04 章的边裁剪对平贴底面会输出**左右两个对称角点**（点 `0` 左底角，点 `1` 右底角）。如果你用 `for cp in &manifold.points` **先解左角点 `0`、再解右角点 `1`**：
- 解左角点 `0` 时，向上的推力作用在质心左侧，会把原本水平的木箱**人为往右推歪一个小角度**；
- 紧接着解右角点 `1` 时，右角因为刚才那一下倾斜陷得更深，推回来的力与左角不再严格对称！

怎么根除平底双接触点的先后顺序偏心？[`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/) 与 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 用的都是 `Box2D` 作者 [Erin Catto](https://box2d.org/publications/) 给出的工业界标准解法——**$2\times 2$ 联立块求解器（Simultaneous Block Solver）**：既然一张平面最多只有 `0` 和 `1` 两个接触点，我们干脆列一个两元一次方程组，**同时算出左右两角的冲量 $(\Delta\lambda_0, \Delta\lambda_1)$**！

推导只需三行线性代数。同时在点 `0` 施加 $\Delta\lambda_0\mathbf{n}$、在点 `1` 施加 $\Delta\lambda_1\mathbf{n}$，点 `0` 不仅受自身广义逆质量 $k_{00}$ 影响，还会受点 `1` 推力带来的质心平移与刚体转动耦合 $k_{01}$ 影响：

$$
\begin{bmatrix} k_{00} & k_{01} \\ k_{01} & k_{11} \end{bmatrix}
\begin{bmatrix} \Delta\lambda_0 \\ \Delta\lambda_1 \end{bmatrix}
=
\begin{bmatrix} d_0 \\ d_1 \end{bmatrix}
$$

其中对角线是各自独立广义逆质量，非对角线 $k_{01}$ 是两点之间的平动+转动交叉耦合项：

$$
\begin{aligned}
k_{00} &= w_A + w_B + I_A^{-1}(\mathbf{r}_{A0}\times\mathbf{n})^2 + I_B^{-1}(\mathbf{r}_{B0}\times\mathbf{n})^2 \\
k_{11} &= w_A + w_B + I_A^{-1}(\mathbf{r}_{A1}\times\mathbf{n})^2 + I_B^{-1}(\mathbf{r}_{B1}\times\mathbf{n})^2 \\
k_{01} &= w_A + w_B + I_A^{-1}(\mathbf{r}_{A0}\times\mathbf{n})(\mathbf{r}_{A1}\times\mathbf{n}) + I_B^{-1}(\mathbf{r}_{B0}\times\mathbf{n})(\mathbf{r}_{B1}\times\mathbf{n})
\end{aligned}
$$

当左右完全对称（$\mathbf{r}_{A0}\times\mathbf{n} = -\mathbf{r}_{A1}\times\mathbf{n}$ 且 $d_0 = d_1$）时，$2\times 2$ 求逆（克莱姆法则）一步算出严格相等的 $\Delta\lambda_0 \equiv \Delta\lambda_1$，总力矩严格等于 $0.000000$！

把同时支持单点（`pt_count == 1`）与双点联立块求解（`pt_count == 2`）的完整 `solve_positions` 敲入求解器模块：

```rust
#[inline]
fn effective_inv_mass_inertia(
    static_body: Option<&StaticBody>,
    mass: Option<&Mass>,
    inertia: Option<&MomentOfInertia>,
    has_rot: bool,
) -> (f32, f32) {
    if static_body.is_some() { return (0.0, 0.0); }
    let inv_m = mass.map_or(0.0, |m| m.inv());
    if inv_m == 0.0 { return (0.0, 0.0); }
    let inv_i = if has_rot { inertia.map_or(0.0, |i| i.inv()) } else { 0.0 };
    (inv_m, inv_i)
}

#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,             // <-- 新增：可变借用旋子朝向
        Option<&Mass>,
        Option<&MomentOfInertia>,     // <-- 新增：读取转动惯量
        Option<&StaticBody>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        if entity_a == entity_b { continue; }
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else { continue; };
        let Some(shape_a) = Collider::resolve(a.5, a.6, a.7) else { continue; };
        let Some(shape_b) = Collider::resolve(b.5, b.6, b.7) else { continue; };

        let mut pos_a = a.0.0;
        let mut pos_b = b.0.0;
        let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
        let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);

        let (inv_mass_a, inv_inertia_a) = effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) = effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());
        if inv_mass_a + inv_mass_b <= 0.0 { continue; }

        let Some(manifold) = collide_shapes(pos_a, rot_a, shape_a, pos_b, rot_b, shape_b) else {
            continue;
        };

        let normal = manifold.normal;
        let pt_count = manifold.points.len();

        // 从流形中点还原两刚体各自的局部表面锚点，以便微转后实时重算最新力臂与残余穿透
        let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
        for cp in &manifold.points {
            let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
            let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
            local_anchors.push((
                rot_a.inv().rotate_vec(surface_ra),
                rot_b.inv().rotate_vec(surface_rb),
                cp.penetration,
            ));
        }

        let mut point_lambdas = vec![0.0f32; pt_count];
        let mut total_lambda = 0.0f32;
        let micro_passes = if pt_count > 1 { 4 } else { 1 };

        for _ in 0..micro_passes {
            if pt_count == 2 {
                // <-- 新增：2×2 Catto 联立块求解器，保持平底双接触点严格左右对称！
                let (lra0, lrb0, _) = local_anchors[0];
                let (lra1, lrb1, _) = local_anchors[1];
                let (ra0, rb0) = (rot_a.rotate_vec(lra0), rot_b.rotate_vec(lrb0));
                let (ra1, rb1) = (rot_a.rotate_vec(lra1), rot_b.rotate_vec(lrb1));

                let d0 = ((pos_a + ra0) - (pos_b + rb0)).dot(normal);
                let d1 = ((pos_a + ra1) - (pos_b + rb1)).dot(normal);

                let (rn_a0, rn_b0) = (cross_2d(ra0, normal), cross_2d(rb0, normal));
                let (rn_a1, rn_b1) = (cross_2d(ra1, normal), cross_2d(rb1, normal));

                let k00 = inv_mass_a + inv_mass_b + inv_inertia_a * rn_a0 * rn_a0 + inv_inertia_b * rn_b0 * rn_b0;
                let k11 = inv_mass_a + inv_mass_b + inv_inertia_a * rn_a1 * rn_a1 + inv_inertia_b * rn_b1 * rn_b1;
                let k01 = inv_mass_a + inv_mass_b + inv_inertia_a * rn_a0 * rn_a1 + inv_inertia_b * rn_b0 * rn_b1;

                let det = k00 * k11 - k01 * k01;
                let (mut dl0, mut dl1, mut solved_block) = (0.0f32, 0.0f32, false);

                if d0 > 0.0 && d1 > 0.0 && det > 1e-10 {
                    let cand0 = (k11 * d0 - k01 * d1) / det;
                    let cand1 = (k00 * d1 - k01 * d0) / det;
                    // 单向不粘连检验：只有左右两角算出的推力都非负（只推不拉），联立解才物理有效！
                    if cand0 >= 0.0 && cand1 >= 0.0 {
                        dl0 = cand0;
                        dl1 = cand1;
                        solved_block = true;
                    }
                }
                // 若一角即将翘起脱离接触（cand < 0），退化为只推当前穿透更深的那只单角
                if !solved_block {
                    if d0 >= d1 && d0 > 0.0 && k00 > 1e-12 {
                        dl0 = d0 / k00;
                    } else if d1 > 0.0 && k11 > 1e-12 {
                        dl1 = d1 / k11;
                    }
                }

                let dl_sum = dl0 + dl1;
                if dl_sum > 0.0 {
                    let (imp0, imp1) = (dl0 * normal, dl1 * normal);
                    let imp_total = imp0 + imp1;
                    pos_a -= inv_mass_a * imp_total;
                    pos_b += inv_mass_b * imp_total;
                    if inv_inertia_a > 0.0 {
                        let dtheta_a = -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                        rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
                    }
                    if inv_inertia_b > 0.0 {
                        let dtheta_b = inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
                        rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
                    }
                    point_lambdas[0] += dl0;
                    point_lambdas[1] += dl1;
                    total_lambda += dl_sum;
                }
            } else if pt_count == 1 {
                // 单接触点旋转投影分支
                let (local_ra, local_rb, _) = local_anchors[0];
                let (curr_ra, curr_rb) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
                let depth = ((pos_a + curr_ra) - (pos_b + curr_rb)).dot(normal);
                if depth > 0.0 {
                    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
                    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
                    let denom = w_a + w_b;
                    if denom > 1e-12 {
                        let dl = depth / denom;
                        let impulse = dl * normal;
                        pos_a -= inv_mass_a * impulse;
                        pos_b += inv_mass_b * impulse;
                        if inv_inertia_a > 0.0 {
                            rot_a = rot_a.mul(Rot::from_angle(-inv_inertia_a * cross_2d(curr_ra, impulse))).normalize();
                        }
                        if inv_inertia_b > 0.0 {
                            rot_b = rot_b.mul(Rot::from_angle(inv_inertia_b * cross_2d(curr_rb, impulse))).normalize();
                        }
                        point_lambdas[0] += dl;
                        total_lambda += dl;
                    }
                }
            }
        }

        if total_lambda <= 0.0 { continue; }

        for (idx, &(local_ra, local_rb, _init_depth)) in local_anchors.iter().enumerate() {
            if point_lambdas[idx] <= 0.0 { continue; }
            let (r_a_final, r_b_final) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
            contacts.0.push(SolvedContact {
                entity_a, entity_b,
                r_a: r_a_final, r_b: r_b_final, normal,
            });
        }

        a.0.0 = pos_a;
        b.0.0 = pos_b;
        if let Some(ref mut ra_c) = a.1 { **ra_c = rot_a; }
        if let Some(ref mut rb_c) = b.1 { **rb_c = rot_b; }
    }
}
```

逐行消化 `pt_count == 2` 块求解器里最见功力的两处细节：
1. **为什么算出 `cand0` 和 `cand1` 后，还要检查 `if cand0 >= 0.0 && cand1 >= 0.0`？**
   回忆第 03 章讲过的“互补条件（桌面没涂胶水，只推不拉）”！如果一颗重球砸在上方木箱的最左侧悬挑端，上方木箱的右底角其实正要**向上翘起离开下层表面**。如果盲目当成等式方程去解，矩阵求逆会给右底角算出一个负数拉力 `cand1 < 0`（相当于用胶水把右角死死吸在桌面上不准翘起来）！一旦检测到某个 `cand < 0`，说明这一侧已经自然脱开，立刻走下面的 `!solved_block` 回退分支——只给真正压紧的左角施加 `d0 / k00` 的单点推力，让木箱干脆利落地绕左角翘起倾倒！
2. **`solve_velocities` 里的同步升级**：
   速度恢复阶段与上面完全对称——对每个 `SolvedContact` 用闭包计算接触点目标法向速度增量：
   ```rust
   let compute_target_dvn = |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
       let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
       let pre_vn = (contact_velocity(pre_vel_a, pre_ang_a, ra)
           - contact_velocity(pre_vel_b, pre_ang_b, rb)).dot(n);
       let e = if pre_vn.abs() <= bounce_threshold { 0.0 } else { base_e };
       let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
       (target_vn - vn).min(0.0)
   };
   ```
   单接触点直接施加 `vel_impulse = (delta_vn / (w_a + w_b)) * n`，更新 `vel_a += inv_mass_a * vel_impulse; ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);`（B 取反号）；相邻同法线双接触点同样套用上面的 `k00, k11, k01` $2\times 2$ 块求逆（要求冲量 `cand0 <= 0.0 && cand1 <= 0.0`），彻底杜绝木箱平拍落地时任何一角多余的反跳倾斜！

---

## 第 4 步：用 Bevy `0.20` 必需组件与 Builder 收拢生成代码 + 手算验算

### 1. 告别 14 字段巨型样板：`#[require(...)]` 与链式物理构造器

停下来数一数：现在生成一只完整的动态木箱，身上足足挂了 **14 个组件**（`Transform`、`Visibility`、`Pos`、`PrevPos`、`Rot`、`PrevRot`、`Vel`、`PreSolveVel`、`AngVel`、`PreSolveAngVel`、`Mass`、`MomentOfInertia`、`Restitution`、`Aabb` 外加碰撞体）！手写结构体字面量既啰嗦，又极容易改了 `BoxCollider::new(2.4, 0.7)` 却忘了重算 `MomentOfInertia::for_box(...)`。

在现代 **Bevy `0.20`** 中，我们用双轨组合把生成代码变得既清爽又防呆：

```mermaid
flowchart TB
    subgraph Way1["方式一: Bevy 0.20 #[require(...)] 声明式挂载 (适合静态地形与轻量自定义实体)"]
        direction LR
        S["commands.spawn((StaticBody, Pos(p), rot, BoxCollider::new(w, h)))"] --> Auto["Bevy ECS 自动补齐 Transform, Visibility, Restitution, Aabb"]
    end
    subgraph Way2["方式二: DynamicBoxBuilder / DynamicCircleBuilder (自动联动面积质量、转动惯量与子步初值)"]
        direction LR
        B["DynamicBoxBuilder::new(size).pos(p).vel(v).ang_vel(w).build()"] --> Calc["联动算出: Mass = w·h·ρ, I = m(w²+h²)/12, PrevPos = p - v·h, PrevRot = rot·Rot(-w·h)"]
    end
    Way1 ~~~ Way2
```

先把 `#[require(...)]` 挂到 `DynamicBody` 与 `StaticBody` 标记组件上，再写出零外部宏依赖的 `DynamicBoxBuilder`（`DynamicCircleBuilder` 完全同理，仅把面积换成 $\pi r^2$、惯量换成 `for_circle`）：

```rust
#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[require(
    Transform, Visibility, Pos, PrevPos, Rot, PrevRot,
    Vel, PreSolveVel, AngVel, PreSolveAngVel,
    Mass, MomentOfInertia, Restitution, Aabb
)]
pub struct DynamicBody;

#[derive(Component, Debug, Default, Clone, Copy, PartialEq, Eq)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Aabb)]
pub struct StaticBody;

/// 升级第 04 章的动态木箱组件包：补齐旋转朝向、角速度与转动惯量共 14 个组件字段。
#[derive(Bundle, Debug, Default, Clone)]
pub struct DynamicBoxBundle {
    pub marker: DynamicBody,
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub rot: Rot,                         // <-- 新增：二维旋子朝向
    pub prev_rot: PrevRot,                // <-- 新增：子步起点朝向
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub ang_vel: AngVel,                  // <-- 新增：角速度 (rad/s)
    pub pre_solve_ang_vel: PreSolveAngVel, // <-- 新增：碰撞前预测角速度快照
    pub mass: Mass,
    pub inertia: MomentOfInertia,         // <-- 新增：矩形转动惯量 I
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub aabb: Aabb,
}

#[derive(Debug, Clone)]
pub struct DynamicBoxBuilder {
    size: Vec2,
    pos: Vec2,
    rot: Rot,
    vel: Vec2,
    ang_vel: f32,
    density: f32,
    explicit_mass: Option<f32>,
    explicit_inertia: Option<MomentOfInertia>,
    restitution: Restitution,
}

impl DynamicBoxBuilder {
    pub fn new(size: Vec2) -> Self {
        Self {
            size: size.max(Vec2::splat(1e-4)),
            pos: Vec2::ZERO,
            rot: Rot::ZERO,
            vel: Vec2::ZERO,
            ang_vel: 0.0,
            density: 1.0,
            explicit_mass: None,
            explicit_inertia: None,
            restitution: Restitution::default(),
        }
    }

    pub fn pos(mut self, pos: Vec2) -> Self { self.pos = pos; self }
    pub fn rot(mut self, rot: Rot) -> Self { self.rot = rot; self }
    pub fn vel(mut self, vel: Vec2) -> Self { self.vel = vel; self }
    pub fn ang_vel(mut self, ang_vel: f32) -> Self { self.ang_vel = ang_vel; self }
    pub fn mass(mut self, mass: f32) -> Self { self.explicit_mass = Some(mass); self }
    pub fn inertia(mut self, inertia: MomentOfInertia) -> Self { self.explicit_inertia = Some(inertia); self }
    pub fn restitution(mut self, e: f32) -> Self { self.restitution = Restitution(e); self }

    pub fn build(self) -> DynamicBoxBundle {
        // 1. 未显式指定质量时，默认按“面积 × 密度”自动推算，大箱子自然比小木块沉！
        let mass_val = self.explicit_mass.unwrap_or(self.size.x * self.size.y * self.density);
        // 2. 用最终质量与矩形尺寸自动联动算出 I = (1/12) m (w² + h²)
        let inertia = self.explicit_inertia
            .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
        // 3. 按单子步 DEFAULT_SUB_DT 同步逆推 PrevPos 与 PrevRot！
        let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
        let prev_rot = self.rot.mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT)).normalize();

        DynamicBoxBundle {
            marker: DynamicBody,
            pos: Pos(self.pos),
            prev_pos: PrevPos(prev_pos),
            rot: self.rot,
            prev_rot: PrevRot(prev_rot),
            vel: Vel(self.vel),
            pre_solve_vel: PreSolveVel(self.vel),
            ang_vel: AngVel(self.ang_vel),
            pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
            mass: Mass(mass_val),
            inertia,
            collider: BoxCollider::from_size(self.size),
            restitution: self.restitution,
            aabb: Aabb::default(),
        }
    }
}
```

看看这一下省掉了多少坑：静态斜板只需写 `commands.spawn((StaticBody, Pos(pos), rot, BoxCollider::from_size(size)));`，而带初转速的动态木箱只需链式调用 `DynamicBoxBuilder::new(size).pos(pos).rot(rot).ang_vel(spin).build()`，面积质量、转动惯量与单子步 `PrevRot` 联动配平，一个也不会漏！

```admonish note title="对照 bevy_newton 仓库完整源码"
在配套仓库 `bevy_newton` 中，本章手敲的全部旋转动力学与构造器代码对应：
- **`src/rotation.rs`**：`Rot`、`PrevRot` 与无三角函数 `From<Rot> for Quat`；
- **`src/components.rs` & `src/builders.rs`**：`AngVel`、`PreSolveAngVel`、`MomentOfInertia`、`#[require(...)]` 必需组件声明以及 `DynamicBoxBuilder` / `DynamicCircleBuilder`（完整仓库还包含了第 07 章的 `Friction` 与第 08 章的 `Compliance`）；
- **`src/integrator.rs` & `src/solver.rs`**：旋转积分、隐式角速度导出、单点广义逆质量与 `2×2` Catto 联立块求解器（`SolvedContact` 在第 06 章会追加 `point` 与 `penetration` 供 `Gizmos` 绘制调试箭头，在第 07 章还会追加 `normal_lambda` 与 `tangent_lambda` 以支持库仑摩擦）。

立即运行配套示例，观看高速小球偏心轰击悬浮木梁右端与预旋木箱沿阶梯平台翻滚倾倒：
`cargo run --example part5_spinning`

本章对应 [Johan Helsing](https://johanhelsing.studio/) 原版教程第 5 篇 [Physics engine - Part 5: Spinning and body builders](https://johanhelsing.studio/posts/physics-05-rotation)。
```

### 2. 手算验证：$1\,\text{kg}$ 小球偏心撞击悬浮 $2\,\text{kg}$ 木梁右上角

我们把一组真实数字代进刚刚手敲的公式，精确追踪每一毫米穿透是如何被“质心退让”与“顺时针低头旋转”联手消解的！

![数值算例几何图解：1 kg 小球偏心撞击 2 kg 悬浮木梁右上角引发平动与顺时针旋转](images/svg/ch05-corner-impact-worked-example.svg)

- **刚体参数与转动惯量**：
  - **Body A（悬浮水平木梁）**：中心 $\mathbf{p}_A = (0, 0)\,\text{m}$，朝向 $\theta_A = 0$，宽 $w = 2.00\,\text{m}$、高 $h = 1.00\,\text{m}$（右上角位于 $(1.00, 0.50)\,\text{m}$），质量 $m_A = 2.00\,\text{kg} \implies w_A = \mathbf{0.50\,\text{kg}^{-1}}$；转动惯量：
    $$I_A = \frac{1}{12} \times 2.00 \times (2.00^2 + 1.00^2) = \frac{5}{6}\,\text{kg}\cdot\text{m}^2 \implies I_A^{-1} = \mathbf{1.20\,\text{kg}^{-1}\text{m}^{-2}}$$
  - **Body B（撞击圆球）**：球心 $\mathbf{p}_B = (1.246, 0.828)\,\text{m}$，半径 $r_B = 0.50\,\text{m}$，质量 $m_B = 1.00\,\text{kg} \implies w_B = \mathbf{1.00\,\text{kg}^{-1}}$，$I_B = \frac{1}{2}(1.00)(0.50)^2 = \mathbf{0.125\,\text{kg}\cdot\text{m}^2}$。
- **接触几何与力臂叉乘**：
  - 球心钳制到 $[-1.0, +1.0] \times [-0.5, +0.5]$ 落在右上角 $\mathbf{c}_{\text{box}} = (1.000, 0.500)\,\text{m}$；偏移 $\boldsymbol{\delta} = (0.246, 0.328)\,\text{m} = 0.082 \times (3, 4)$，距离 $\|\boldsymbol{\delta}\| = \mathbf{0.41\,\text{m}}$；
  - 穿透深度 $d = 0.50 - 0.41 = \mathbf{0.090\,\text{m}}$，单位法线（A $\to$ B）$\mathbf{n} = \frac{(0.246, 0.328)}{0.41} = \mathbf{(0.60, 0.80)}$；
  - 木梁力臂 $\mathbf{r}_A = (1.00, 0.50)\,\text{m} \implies \mathbf{r}_A \times \mathbf{n} = 1.00(0.80) - 0.50(0.60) = \mathbf{+0.50\,\text{m}}$；
  - 圆球力臂 $\mathbf{r}_B = -0.50\mathbf{n} = (-0.30, -0.40)\,\text{m} \implies \mathbf{r}_B \times \mathbf{n} = (-0.30)(0.80) - (-0.40)(0.60) = \mathbf{0.00\,\text{m}}$（无摩擦法向推力过球心，绝不让球自转！）。
- **广义逆质量、位移与角位移踢动量**：
  - $w_{\text{eff}, A} = 0.50 + 1.20 \times (0.50)^2 = \mathbf{0.80\,\text{kg}^{-1}}$（比正中质心撞击柔顺了 $60\%$！），$w_{\text{eff}, B} = \mathbf{1.00\,\text{kg}^{-1}} \implies w_{\text{eff}} = \mathbf{1.80\,\text{kg}^{-1}}$；
  - 乘子 $\lambda_n = \frac{0.090}{1.80} = \mathbf{0.050\,\text{kg}\cdot\text{m}}$，冲量向量 $\Delta\mathbf{P} = \lambda_n \mathbf{n} = (0.030, 0.040)\,\text{kg}\cdot\text{m}$；
  - **质心平动**：$\Delta\mathbf{p}_A = -0.50(0.030, 0.040) = \mathbf{(-0.015, -0.020)\,\text{m}}$（沿 $-\mathbf{n}$ 退 $0.025\,\text{m}$），$\Delta\mathbf{p}_B = \mathbf{(+0.030, +0.040)\,\text{m}}$（沿 $+\mathbf{n}$ 退 $0.050\,\text{m}$）；
  - **角度踢动**：$\Delta\theta_A = -1.20 \times (0.50 \times 0.050) = \mathbf{-0.030\,\text{rad}} \approx \mathbf{-1.719^\circ}$（顺时针旋转！），$\Delta\theta_B = 0$。
- **闭环验算（消失的 $0.015\,\text{m}$ 去哪了？）**：
  两质心平动之和只有 $0.025 + 0.050 = 0.075\,\text{m}$；而木梁顺时针转过 $-0.030\,\text{rad}$ 让右上角顶点沿 $-\mathbf{n}$ 低头躲开了 $|\Delta\theta_A|(\mathbf{r}_A \times \mathbf{n}) = 0.030 \times 0.50 = \mathbf{0.015\,\text{m}}$：
  $$\underbrace{0.025\,\text{m}}_{\text{木梁质心平动}} + \underbrace{0.015\,\text{m}}_{\text{木梁右上角顺时针低头}} + \underbrace{0.050\,\text{m}}_{\text{圆球平动弹开}} = \mathbf{0.090\,\text{m}} = d$$
  分毫不差！紧接着 `update_velocities`（$h = \frac{1}{720}\,\text{s}$）将 $-0.030\,\text{rad}$ 导出为 $\omega_A = -0.030 \times 720 = -21.6\,\text{rad/s}$，悬浮木梁被一击抽旋起来！

---

## 延伸视野：主流引擎是怎么存旋转的？从 2D 旋子走向 3D 四元数与惯性张量

你刚刚手敲的 `Rot { cos, sin }` 和广义逆质量，绝不只是教学玩具——它正是通往所有工业级 2D 与 3D 物理引擎的正统桥梁：

![从 2D 单位圆旋子与标量转动惯量到 3D 单位四元数与 3×3 惯性张量的升维映射](images/svg/ch05-2d-rotor-to-3d-quaternion.svg)

### 1. 工业级 2D 引擎的不约而同：`b2Rot` 与 `UnitComplex`

为什么不存 4 个浮点数的 $2\times 2$ 旋转矩阵？因为不仅多占一倍内存，几千次浮点矩阵连乘后正交性漂移还会把矩形拉歪成平行四边形。因此 **`Box2D`（v2 与 v3）** 的核心旋转结构正是 `typedef struct b2Rot { float c, s; } b2Rot;`，Rust 生态的 [**`Rapier2D`**](https://rapier.rs/)（[`nalgebra::UnitComplex<f32>`](https://docs.rs/nalgebra/latest/nalgebra/geometry/type.UnitComplex.html)）与 [**`Avian2D`**](https://github.com/Jondolf/avian)（`Rotation { cos, sin }`）也清一色采用一模一样的双浮点数单位复数旋子。

### 2. 从 2D 到 3D 引擎（`Jolt` / `PhysX 5` / `Rapier3D`）的一一升维表

把二维“只能绕垂直屏幕的 $Z$ 轴转”放开成三维“可绕空间任意轴转”，本章每一个结构都在 3D 引擎里有精准的升维对应物：

| 物理量 | 2D 引擎（[`Box2D`](https://box2d.org/) / [`Rapier2D`](https://rapier.rs/) / [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton)） | 3D 引擎（[`Jolt`](https://github.com/jrouwe/JoltPhysics) / [`PhysX 5`](https://github.com/NVIDIA-Omniverse/PhysX) / [`Rapier3D`](https://rapier.rs/) / [`Avian3D`](https://github.com/Jondolf/avian)） | 为什么 3D 要这样升维？ |
| :--- | :--- | :--- | :--- |
| **刚体朝向** | 2D 单位旋子 `Rot { cos, sin }`（2 个 `f32`，单位圆 $S^1$） | **3D 单位四元数** `Quat(x, y, z, w)`（4 个 `f32`，四维超球面 $S^3$） | 3D 欧拉角在俯仰 $\pm 90^\circ$ 会遭遇**万向节死锁（Gimbal Lock）**；四元数仅 4 个数、无死锁、`.normalize()` 极快。 |
| **角速度** | 标量 `AngVel(f32)`（绕 $Z$ 轴转速 $\omega$） | **三维向量** `AngVel(Vec3)`（$\boldsymbol{\omega} = (\omega_x, \omega_y, \omega_z)$） | 向量方向即瞬时三维转轴，模长 $\|\boldsymbol{\omega}\|$ 即每秒转角弧度。 |
| **转动惯量** | 标量 `MomentOfInertia(f32)`（单个常数 $I$） | **$3\times 3$ 对称矩阵（惯性张量 $\mathbf{I}$）**，每步更新 $\mathbf{I}_w^{-1} = \mathbf{R}\mathbf{I}_{\text{local}}^{-1}\mathbf{R}^T$ | 长铅笔绕长轴搓转极省力，横着翻跟头极费力！3D 绕不同轴惯量不同，且随刚体在世界空间翻滚实时改变朝向。 |
| **广义逆质量** | $w_i + \dfrac{(\mathbf{r}_i \times \mathbf{n})^2}{I_i}$ | $w_i + (\mathbf{r}_i \times \mathbf{n})^T \mathbf{I}_{w,i}^{-1} (\mathbf{r}_i \times \mathbf{n})$ | 物理结构分毫不差：把力矩向量 $\mathbf{r}_i \times \mathbf{n}$ 夹进世界逆惯性张量。 |

```admonish tip title="3D 旋转独有的奇妙彩蛋：陀螺力矩与“网球拍空中自发翻转”"
在 2D 中，不受外力矩的刚体永远匀速自转。但把一把网球拍绕着中等长度的轴旋转着抛向空中，它会在半空中**毫无外力触碰却自己凭空翻转 $180^\circ$**（**贾尼别科夫效应 / 网球拍定理**）！
因为三维欧拉转动方程多了一项非线性**陀螺力矩** $\boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega})$（2D 中两向量共线叉乘恒为零，3D 三轴不等惯量时不再共线）。现代引擎如 **`Jolt Physics`、`PhysX 5`、`Box2D` 作者提出的隐式陀螺求解器与 `Avian3D`** 都在积分步用隐式牛顿迭代求解这一项，让飞旋的橄榄球、飞去来器与高速车轮呈现逼真的进动质感而绝不数值爆炸。
```

---

## 动手实验

1. **正心撞击 vs 极限边角撞击对比**：
   打开 `examples/part5_spinning.rs`，把珊瑚红撞击球的初始横坐标从 `1.05` 改成 `0.0`（正对木梁质心），验证 $\mathbf{r}_A \times \mathbf{n} = 0$ 时木梁只做纯竖直下移、角速度严格为零；再移到 `0.5`、`1.15`，观察力臂变长如何把越来越多的冲击转化为顺时针高速自转。
2. **模拟花样滑冰收臂效应（自定义转动惯量分布）**：
   保持悬浮木梁总质量 `.mass(2.0)` 不变，分别追加 `.inertia(MomentOfInertia(0.15))`（质量集中在中心轴的轻壳飞轮）与 `.inertia(MomentOfInertia(5.0))`（两端包铅的哑铃横梁），对比同一颗小球撞击后的旋转快慢。
3. **零重力太空碰撞沙盒**：
   在 `part5_spinning.rs` 的 `App::new()` 中插入 `.insert_resource(Gravity(Vec2::ZERO))`，观察木梁被撞后在失重太空中一边匀速漂移、一边绕自身质心匀速自转的角动量守恒轨迹。

走到这里，我们的二维刚体引擎已经能跑 12 子步、能裁双点 SAT 流形、还能算旋转力矩了！但你很快就会遇到所有物理引擎程序员的共同抓狂时刻：**当第 142 帧的第 5 个子步里某条法线符号或力臂锚点出了一丁点偏差，60 FPS 的窗口在 $16\,\text{ms}$ 内一闪而过，木箱就已经飞出十万八千里，靠 `println!` 刷屏根本没法查案！**

下一章，我们就给自己的引擎装上“X 光透视眼”和“时间机器”——亲手打造**实时 `Gizmos` 接触向量可视化、空格暂停与逐帧单步、以及确定性 JSON 快照回放**！
