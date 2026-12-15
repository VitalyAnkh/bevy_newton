# 二维旋转动力学与刚体构造器

<!-- toc -->

在上一章末尾的实验里，我们见识了一个让人忍俊不禁的怪象：一旦把动态木箱的转动惯量锁死（`MomentOfInertia::LOCKED`），满屏下落的箱子就像被无形夹具死死端平的冰球砖块——哪怕一颗高速炮弹狠狠砸在长木条的最右端，整根木条也只会水平平移，丝毫不会打转；哪怕上层木箱已经有四分之三的身体悬空探出平台边缘，它也稳稳悬在半空，绝不低头翻落。

质点只有平面平动的两个自由度 $(x, y)$，而真正的二维刚体拥有第三个自由度——**朝向角 $\theta$**。正是“偏离质心的撞击产生力矩，力矩驱动角加速度”这一物理耦合，赋予了刚体翻滚、倾倒、弹跳打旋的生命力。

![偏心撞击激活旋转动力学：小球击中悬浮木梁边角引发力矩旋转与轨迹弧线](images/ch05-spinning-bodies.png)

本章我们将从日常物理直觉出发，补齐二维刚体动力学的核心拼图，并打通通往三维引擎的桥梁：
1. 先从推门把手与花样滑冰建立**力臂、力矩与转动惯量**的零门槛物理直觉；
2. 设计无三角函数开销、无 $2\pi$ 跳变奇异点的二维单位圆旋子 **`Rot { cos, sin }`**，并对比 `Box2D`、`Rapier` 与 3D 引擎（`Jolt`、`PhysX`）的四元数及惯性张量架构；
3. 利用逆旋转 `Rot::inv()` 打通旋转局部空间碰撞与旋转包围盒外扩；
4. 从第一性原理推导**转动惯量 $I$**、**二维标量叉乘 $\mathbf{r} \times \mathbf{n}$**、**广义逆质量 $w_{\text{eff}}$** 与**接触点切向线速度 $\mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp$**；
5. 用 Bevy `0.20` 的**必需组件（Required Components `#[require(...)]`）**与链式刚体构造器（`DynamicBoxBuilder`、`DynamicCircleBuilder`）告别冗长易错的实体生成样板代码。

---

## 零基础读懂旋转物理：推门把手、花样滑冰与空心铁管

哪怕把大学理论力学课本忘得一干二净，你双手每天都在打交道的三件生活小事，已经把刚体旋转的全部秘密演练了一遍：

1. **力臂与力矩（推门合页 vs 推门把手）**：
   试着用同样 $20\,\text{N}$ 的力去推一扇厚实的实木门。如果把手指按在离门轴合页只有 $2\,\text{cm}$ 的门缝边上，你使出吃奶的力气门也只晃动一丝；改按在离门轴 $80\,\text{cm}$ 的门把手上，轻轻一拨门就开了——转动效果足足差了 **40 倍**！更关键的是推的方向：如果你顺着门板平面、正对着合页方向往门轴里猛怼（力的延长线直接穿过转轴），不管花多大力气，门都绝不会转动半分。物理学家把这种“让物体绕轴转动的能力”叫做**力矩（Torque）**：它不仅看力有多大，还严格取决于**从转轴指向施力点的力臂向量 $\mathbf{r}$ 与力 $\mathbf{F}$ 之间的垂直分量**——这正是我们稍后要用二维叉乘 $\mathbf{r} \times \mathbf{F}$ 表达的几何本质。
2. **转动惯量（花样滑冰运动员收臂提速）**：
   平动世界里，惯性只看总质量 $m$：$2\,\text{kg}$ 的铁球和 $2\,\text{kg}$ 的长木棍一样难推走。可到了旋转世界，花样滑冰选手在冰面上平举双臂慢速旋转时，只要猛地把双臂收拢抱回胸前，她的体重连一克都没变，旋转角速度却瞬间飙升两三倍！原因在于，物体抵抗旋转状态改变的“转动笨重度”——即**转动惯量（Moment of Inertia，$I = \sum m_i r_i^2$）**——不仅与质量成正比，还与每一份质量**离转轴距离 $r$ 的平方**成正比。质量越往外边缘铺开，$r^2$ 越大，就越难拧转。
3. **同质量滚坡赛跑（实心保龄球 vs 薄壁空心铁管）**：
   拿一颗重 $2\,\text{kg}$ 的实心圆柱与一截同样重 $2\,\text{kg}$、外径完全相同的薄壁空心铁管，在斜坡顶端同时松手。每一次都是实心圆柱率先冲过终点！因为空心铁管的全部 $2\,\text{kg}$ 质量都挤在最外圈半径 $r$ 上（$I_{\text{pipe}} = m r^2$），而实心圆柱有一半质量分布在靠近圆心的内圈（$I_{\text{disk}} = \frac{1}{2} m r^2$）——同样重、同样粗的两个圆，空心铁管抵抗旋转的惯性整整是实心盘的 **2 倍**！

搞懂了这三条直觉，接下来无论是单位圆旋子还是广义逆质量，都只是把常识翻译成干净的代码。

---

## 为什么用 `Rot { cos, sin }` 而不是裸 `f32` 弧度？

要在 2D 引擎里存一个物体的旋转朝向，十个初学者有九个会不假思索地写下 `struct Rot(pub f32)`——直接存逆时针旋转角 $\theta$（弧度）。Box2D 早期版本也确实存过弧度，但只要深入窄相与子步循环，裸存 `f32` 弧度的三处痛点就会接踵而至：

1. **高频内循环里的三角函数开销**：
   要把箱体局部坐标 $\mathbf{p}_{\text{local}} = (x, y)$ 变换到世界坐标，必须计算：
   $$
   x_{\text{world}} = x_{\text{center}} + x \cos\theta - y \sin\theta, \qquad
   y_{\text{world}} = y_{\text{center}} + x \sin\theta + y \cos\theta
   $$
   在每秒 720 次（60 Hz $\times$ 12 子步）的碰撞与锚点循环里，每次坐标变换都要调用超越函数 `sin()` 和 `cos()`。
2. **$\pm\pi$ 分支切口处的 $2\pi$ 卷绕跳变**：
   角度每转一圈就会在 $+\pi$ 与 $-\pi$ 之间发生跳变。假设某刚体上一子步朝向 $\theta_{\text{prev}} = +3.13\,\text{rad}$，这一子步逆时针微转了 $0.03\,\text{rad}$ 跨过 $\pi$ 变成 $\theta = -3.123\,\text{rad}$。若直接相减 $(\theta - \theta_{\text{prev}}) / h$，算出的角速度会瞬间反向暴增几百倍！你必须在所有角度加减处小心翼翼地打满 `rem_euclid(TAU)` 补丁。
3. **与三维引擎四元数（Quaternion）脱节**：
   在 3D 物理引擎中，没有人用欧拉角做动力学状态，所有人都在用单位四元数 `Quat`。那单位四元数在二维平面 $SO(2)$ 上的正统对应物是什么？正是**单位圆上的二维旋子（2D Rotor）/ 单位复数** $z = \cos\theta + i\sin\theta$！

![单位圆旋子复数乘法合成旋转与逆旋转变换到箱体局部坐标系](images/svg/rotor-complex-multiplication.svg)

直接把 $(\cos\theta, \sin\theta)$ 两个浮点数存进组件 `Rot { cos, sin }`（满足单位圆约束 $\cos^2\theta + \sin^2\theta = 1$），所有几何运算瞬间退化为纯粹的乘加代数：

- **零旋转单位元**：$\theta = 0 \implies (\cos 0, \sin 0) = (1, 0)$；
- **合成两次旋转（$\theta_1 + \theta_2$）**：对应单位复数相乘 $(\cos\theta_1 + i\sin\theta_1)(\cos\theta_2 + i\sin\theta_2)$，只需 4 次乘法与 2 次加减，零三角函数：
  $$
  \cos(\theta_1 + \theta_2) = \cos\theta_1\cos\theta_2 - \sin\theta_1\sin\theta_2, \qquad
  \sin(\theta_1 + \theta_2) = \sin\theta_1\cos\theta_2 + \cos\theta_1\sin\theta_2
  $$
- **求逆旋转（$-\theta$）**：对应复共轭 $\cos(-\theta) = \cos\theta,\; \sin(-\theta) = -\sin\theta$，只需翻转一个符号位！
- **求两朝向的相对转角差**：$\Delta R = R_{\text{prev}}^{-1} \otimes R$，天然落在主值区间 $(-\pi, \pi]$ 内，彻底免疫 $\pm\pi$ 跨界跳变；
- **抑制浮点漂移**：历经成百上千次子步乘法后，调用一次 `normalize()` 把 $(c, s)$ 除以其模长拉回单位圆，做法与 3D 归一化四元数如出一辙。

### `src/rotation.rs` 实现与零反三角函数转 `Quat` 技巧

打开 `src/rotation.rs`，除了直观的 `mul`、`inv`、`rotate_vec` 外，最值得细品的是 `sync_transforms` 把 2D `Rot` 写入 Bevy 3D `Transform.rotation`（`Quat`）时的无超越函数半角转换：

绕 $Z$ 轴旋转 $\theta$ 的三维单位四元数定义为 $q = \left(0,\; 0,\; \sin\frac{\theta}{2},\; \cos\frac{\theta}{2}\right)$。如果先调 `atan2` 还原出 $\theta$ 再调 `sin_cos` 算 $\frac{\theta}{2}$，未免太浪费已有的 $\cos\theta$ 和 $\sin\theta$。利用倍角恒等式 $1 + \cos\theta = 2\cos^2\frac{\theta}{2}$ 与 $\sin\theta = 2\sin\frac{\theta}{2}\cos\frac{\theta}{2}$：
- 当 $\cos\theta \ge 0$ 时，令 $t = 1 + \cos\theta = 2\cos^2\frac{\theta}{2}$，则 $\sqrt{2t} = 2\cos\frac{\theta}{2}$（远离零点，数值极稳），于是：
  $$w = \cos\frac{\theta}{2} = \frac{t}{\sqrt{2t}}, \qquad z = \sin\frac{\theta}{2} = \frac{\sin\theta}{\sqrt{2t}}$$
- 当 $\cos\theta < 0$（接近 $\pm 180^\circ$，此时 $1 + \cos\theta \to 0$）时，改取对称分支 $t = 1 - \cos\theta = 2\sin^2\frac{\theta}{2}$，全程只需一次开方 `sqrt()`，彻底避开除零与反三角函数：

```rust
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct Rot {
    pub cos: f32,
    pub sin: f32,
}

impl Rot {
    pub const ZERO: Self = Self { cos: 1.0, sin: 0.0 };

    #[inline]
    pub fn from_angle(radians: f32) -> Self {
        let (sin, cos) = radians.sin_cos();
        Self { cos, sin }
    }

    #[inline]
    pub fn as_angle(self) -> f32 {
        self.sin.atan2(self.cos)
    }

    /// 合成两次旋转（`θ_self + θ_rhs`）。
    #[inline]
    pub fn mul(self, rhs: Self) -> Self {
        Self {
            cos: self.cos * rhs.cos - self.sin * rhs.sin,
            sin: self.sin * rhs.cos + self.cos * rhs.sin,
        }
    }

    /// 求逆旋转（`-θ`）。
    #[inline]
    pub fn inv(self) -> Self {
        Self {
            cos: self.cos,
            sin: -self.sin,
        }
    }

    /// 将二维向量逆时针旋转 `θ` 角。
    #[inline]
    pub fn rotate_vec(self, vec: Vec2) -> Vec2 {
        Vec2::new(
            vec.x * self.cos - vec.y * self.sin,
            vec.x * self.sin + vec.y * self.cos,
        )
    }
}

impl From<Rot> for Quat {
    /// 基于半角代数恒等式将 `(cos θ, sin θ)` 直接转换为绕 Z 轴的单位四元数，无需调用 `atan2` 或 `sin_cos`。
    #[inline]
    fn from(rot: Rot) -> Self {
        let rot = rot.normalize();
        if rot.cos >= 0.0 {
            let t = 1.0 + rot.cos;
            let d = (t * 2.0).sqrt().recip();
            let z = rot.sin * d;
            let w = t * d;
            Quat::from_xyzw(0.0, 0.0, z, w)
        } else {
            let t = 1.0 - rot.cos;
            let d = (t * 2.0).sqrt().recip();
            let z = t * d;
            let w = rot.sin * d;
            Quat::from_xyzw(0.0, 0.0, z, w)
        }
    }
}
```

```admonish note title="为什么朝向用 Rot { cos, sin }，但角速度 AngVel(pub f32) 必须用标量弧度/秒？"
既然 `Rot` 这么好用，能不能把角速度也存成一个 `Rot`？**绝对不行！**
单位圆上的 $(\cos\theta, \sin\theta)$ 具有 $2\pi$ 周期性——它根本区分不开“每秒转半圈（$\pi\,\text{rad/s}$）”和“每秒转两圈半（$5\pi\,\text{rad/s}$）”！用李群术语讲，刚体朝向生活在紧致旋转群 $SO(2)$ 上（适合用旋子 `Rot` 表示），而角速度 $\omega$ 生活在无界的切空间李代数 $\mathfrak{so}(2) \cong \mathbb{R}$ 上，必须用无界标量 `AngVel(pub f32)`（单位 $\text{rad/s}$，逆时针为正）表示。只要单子步转角 $|\omega h| < \pi$（在 $h = \frac{1}{720}\,\text{s}$ 下对应每秒 $360$ 圈的惊人转速！），`prev_rot.0.inv().mul(*rot).as_angle() / h` 就能精确无歧义地还原角速度。
```

---

## 主流引擎怎么存旋转？从 2D 旋子（`Box2D` / `Rapier`）走向 3D 四元数与惯性张量

初看 `Rot { cos, sin }`，有些读者可能会问：*“为什么不干脆存一个 $2\times 2$ 旋转矩阵？工业界真正的物理引擎也是这么存两个数的吗？如果以后我写 3D 游戏物理，这套思路还管用吗？”*

不仅管用，而且你在本章学到的正是通往现代 2D 与 3D 物理引擎的正统大道：

![从 2D 单位圆旋子与标量转动惯量到 3D 单位四元数与 3×3 惯性张量的升维映射](images/svg/ch05-2d-rotor-to-3d-quaternion.svg)

### 1. 工业级 2D 引擎的不约而同：`b2Rot` 与 `UnitComplex`

在二维空间里，存一个完整的 $2\times 2$ 旋转矩阵 $\begin{bmatrix} c & -s \\ s & c \end{bmatrix}$ 要占 4 个浮点数，其中两个数完全是冗余拷贝；更糟的是，几千次浮点矩阵连乘后，四个元素会出现微小的不一致，把刚体悄悄拉歪成平行四边形（剪切畸变）。因此：
- Erin Catto 在 **`Box2D`（v2 与 v3）** 的核心头文件里定义的二维旋转结构体就是 `typedef struct b2Rot { float c, s; } b2Rot;`——连字段含义都与我们的 `Rot { cos, sin }` 完全一致；
- Rust 社区主流引擎 **`Rapier2D`**（底层基于 `nalgebra::UnitComplex<f32>`）以及 **`Avian2D`**（`Rotation { cos, sin }`）同样采用单位复数旋子作为唯一的刚体朝向存储格式。

### 2. 一张表看懂从 2D 到 3D 引擎（`PhysX` / `Jolt` / `Rapier3D`）的升维映射

很多人一翻开 3D 物理引擎源码，看到四元数（Quaternion）、$3\times 3$ 惯性张量（Inertia Tensor）和陀螺力矩就望而却步。其实只要把平面“只有一根垂直屏幕的 $Z$ 转轴”放开成三维空间“可以绕任意方向转轴旋转”，2D 与 3D 的核心概念是一一对应的：

| 物理量 | 2D 引擎（`Box2D` / `Rapier2D` / `bevy_newton`） | 3D 引擎（`Jolt` / `PhysX 5` / `Rapier3D` / `Avian3D`） | 为什么 3D 必须这样升级？ |
| :--- | :--- | :--- | :--- |
| **刚体朝向** | 2D 单位旋子 `Rot { cos, sin }`（2 个 `f32`，单位圆 $S^1$） | **3D 单位四元数** `Quat(x, y, z, w)`（4 个 `f32`，四维单位超球面 $S^3$） | 3D 欧拉角在俯仰 $90^\circ$ 时会发生**万向节死锁（Gimbal Lock）**丢失自由度；$3\times 3$ 矩阵占 9 个数且难归一化；单位四元数仅 4 个数、无死锁、`.normalize()` 极快。 |
| **角速度** | 标量 `AngVel(f32)`（绕 $Z$ 轴转速 $\omega$） | **三维向量** `AngVel(Vec3)`（$\boldsymbol{\omega} = (\omega_x, \omega_y, \omega_z)$） | 向量方向代表瞬时三维旋转轴，向量长度 $\|\boldsymbol{\omega}\|$ 代表每秒旋转弧度。 |
| **转动惯量** | 标量 `MomentOfInertia(f32)`（单个常数 $I$） | **$3\times 3$ 对称矩阵（惯性张量 $\mathbf{I}$）**，世界空间每步更新 $\mathbf{I}_w^{-1} = \mathbf{R}\mathbf{I}_{\text{local}}^{-1}\mathbf{R}^T$ | 拿一支长铅笔：像搓钻头一样绕长轴转极省力，横着翻跟头却极费力！3D 物体绕不同轴的惯量不同，且随物体在世界空间翻滚实时改变朝向。 |
| **广义逆质量** | $w_i + \dfrac{(\mathbf{r}_i \times \mathbf{n})^2}{I_i}$ | $w_i + (\mathbf{r}_i \times \mathbf{n})^T \mathbf{I}_{w,i}^{-1} (\mathbf{r}_i \times \mathbf{n})$ | 物理含义分毫不差：把力矩向量 $\mathbf{r}_i \times \mathbf{n}$ 塞进逆惯性张量算出角顺应度。 |

```admonish tip title="3D 旋转独有的奇妙物理彩蛋：陀螺力矩与“网球拍翻转定理”"
在 2D 平面中，刚体不受外力矩时角速度 $\omega$ 永远恒定不变。但如果你拿起一把网球拍（或手机），让它绕着“中等长度”那根轴旋转着抛向空中，你会亲眼看到它在半空中**没有任何外力触碰却自己凭空翻转了 $180^\circ$**（著名的**贾尼别科夫效应 / 网球拍定理**）！

这是因为完整的三维欧拉转动方程里多了一项非线性**陀螺力矩** $\boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega})$：在 2D 里 $\boldsymbol{\omega}$ 和 $\mathbf{I}\boldsymbol{\omega}$ 都指向屏幕外，自己叉乘自己恒等于零；而在 3D 里，当长宽高三轴惯量不等时，角速度向量 $\boldsymbol{\omega}$ 与角动量向量 $\mathbf{I}\boldsymbol{\omega}$ 不再共线，叉乘不为零！早期游戏引擎为了省算力直接忽略这一项，结果飞出去的橄榄球和高速车轮显得死板假滑；而现代引擎如 **`Jolt Physics`、`PhysX 5`、`Box2D` 作者提出的隐式陀螺步以及 `Avian3D`** 都在积分阶段用隐式牛顿迭代精准求解陀螺项，既还原了真实的陀螺进动与网球拍翻转，又绝不会因显式积分而能量爆炸。
```

---

## 用 `Rot::inv()` 降维打击：旋转矩形的碰撞与外包 AABB

有了 `Rot::inv()`，给碰撞系统支持任意角度的旋转箱体甚至不需要重写圆与矩形的几何代码。

### 1. 圆 vs 旋转矩形（`collide_circle_box`）

当一颗圆球撞上一块倾斜 $35^\circ$ 的矩形跳板时，在世界坐标系里直接求圆心到四条斜线段的最近点非常繁琐。但如果我们站在**木箱自己的局部坐标系**里看呢？木箱在自己眼里永远是一块端端正正、轴对齐的 $[-\mathbf{h}, +\mathbf{h}]$ 矩形！

只需一行逆旋转变换，把圆心拉进木箱局部空间：

$$
\mathbf{c}_{\text{local}} = R_{\text{box}}^{-1} (\mathbf{p}_{\text{circle}} - \mathbf{p}_{\text{box}})
$$

算完第 02 章那套熟门熟路的 `clamp(-half, half)`（圆心在箱外）或最浅轴推出（圆心深入箱内）后，再用正向旋转 `box_rot.rotate_vec(...)` 把局部法线和表面接触点转回世界空间即可（见 `src/collision.rs`）：

```rust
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

    let normal = box_rot.rotate_vec(local_normal);
    let box_surface_point = box_pos + box_rot.rotate_vec(local_point);
    // 取圆 A 表面（`box_surface_point + d * n`）与矩形 B 表面之间的穿透中点作为流形接触点。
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

### 2. 旋转矩形的宽相 AABB 包络尺寸

别忘了宽相阶段！如果一块宽 $w = 4\,\text{m}$、高 $h = 0.4\,\text{m}$ 的细长木板竖着转了 $90^\circ$，它的世界空间包围盒如果还按未旋转的 $4 \times 0.4$ 计算，上下两端就会直接捅出 `Aabb` 之外，导致宽相漏检。

把矩形四个顶点 $(\pm \frac{w}{2}, \pm \frac{h}{2})$ 旋转 $\theta$ 后取世界 $X, Y$ 极值（对应第 04 章把矩形往世界坐标轴 $(1,0)$ 和 $(0,1)$ 投影），外包轴对齐矩形的精确总宽高为：

$$
W_{\text{aabb}} = w|\cos\theta| + h|\sin\theta|, \qquad H_{\text{aabb}} = w|\sin\theta| + h|\cos\theta|
$$

因为 `Rot` 已经存好了 `cos` 和 `sin`，在 `update_aabbs` 中只需两次取绝对值与四次乘法就能精准包住任意角度的旋转木箱。

---

## 从第一性原理推导二维旋转 XPBD 方程

现在进入全章最核心的物理推导：当两个刚体在偏离各自质心的接触点发生穿透（或相对碰撞速度）时，**冲量应该如何在“平动位移”与“转动角度”之间精确分配？**

### 1. 转动惯量 $I$（`MomentOfInertia`）

在平动动力学中，质量 $m$ 度量物体抵抗线速度改变的惯性（$\Delta \mathbf{v} = m^{-1} \mathbf{J}$）。在平面转动动力学中，**转动惯量（Moment of Inertia）** $I = \iint_A r^2\,\rho\,dA$（单位 $\text{kg}\cdot\text{m}^2$）度量刚体绕质心抵抗角速度改变的惯性（$\Delta \omega = I^{-1} \tau_{\text{imp}}$）。同样质量为 $1\,\text{kg}$，质量越往边缘散开的细长木棍越难拧转（$I$ 越大），质量越聚拢在中心的小铁球越容易滴溜溜转起来（$I$ 越小）。

对密度均匀的两种基本二维截面，面积分给出经典闭式公式：
- **质量为 $m$、半径为 $r$ 的均匀实心圆盘**：
  $$
  I_{\text{circle}} = \frac{1}{2} m r^2
  $$
- **质量为 $m$、宽为 $w$、高为 $h$ 的均匀实心矩形**：
  $$
  I_{\text{box}} = \frac{1}{12} m (w^2 + h^2)
  $$

在 `src/components.rs` 中，`MomentOfInertia` 组件内置了这两个工厂方法，并用 `MomentOfInertia::LOCKED`（存储 `0.0`，`.inv()` 安全返回 `0.0`）代表无穷大转动惯量（锁死旋转或静态刚体）：

```rust
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub struct MomentOfInertia(pub f32);

impl MomentOfInertia {
    /// 锁死旋转（逆转动惯量 `I⁻¹ = 0.0`）。
    pub const LOCKED: Self = Self(0.0);

    /// 均匀实心圆盘的转动惯量：`I = ½ m r²`。
    #[inline]
    pub fn for_circle(mass: f32, radius: f32) -> Self {
        if mass > 0.0 && mass.is_finite() && radius > 0.0 {
            Self(0.5 * mass * radius * radius)
        } else {
            Self::LOCKED
        }
    }

    /// 均匀实心矩形的转动惯量：`I = (1/12) m (w² + h²)`。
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

### 2. 力臂向量 $\mathbf{r}$、二维标量叉乘与接触点速度 $\mathbf{v}_c$

设刚体质心位于 $\mathbf{p}$，表面接触点位于 $\mathbf{c}$，定义**接触力臂向量**为 $\mathbf{r} = \mathbf{c} - \mathbf{p}$。

把二维平面嵌进三维空间 $z = 0$ 平面：角速度向量沿着 $Z$ 轴 $\boldsymbol{\omega} = (0, 0, \omega)$，力臂向量 $\mathbf{r} = (r_x, r_y, 0)$。根据三维叉乘右手定则：
1. **刚体自转在接触点处扫出的切向线速度**为 $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y,\; \omega r_x,\; 0) = \omega \mathbf{r}^\perp$，其中 $\mathbf{r}^\perp = (-r_y, r_x)$ 是把 $\mathbf{r}$ 逆时针旋转 $90^\circ$ 得到的正交向量（对应 `glam::Vec2::perp()`）。叠加质心线速度 $\mathbf{v}$，得到**接触点总速度**：
   $$
   \mathbf{v}_c = \mathbf{v} + \omega \mathbf{r}^\perp
   $$
2. **作用在接触点 $\mathbf{c}$ 上的力或冲量 $\mathbf{J} = (J_x, J_y)$ 对质心产生的力矩（沿 $Z$ 轴标量）**，由**二维标量叉乘**给出：
   $$
   \mathbf{r} \times \mathbf{J} = r_x J_y - r_y J_x = \mathbf{r}^\perp \cdot \mathbf{J}
   $$
   注意上面最后那个等号 $r_x J_y - r_y J_x = (-r_y)J_x + r_x J_y = \mathbf{r}^\perp \cdot \mathbf{J}$——二维叉乘在代数上恰好等于 $\mathbf{r}^\perp$ 与 $\mathbf{J}$ 的点乘！

![刚体接触点总速度 v_c = v + ω r⊥ 的平动与转动切向速度矢量合成](images/svg/contact-point-velocity-perp.svg)

### 3. 广义逆质量 $w_{\text{eff}}$ 与位置/角度同步投影

现在推导最关键的一步：假设 Body A 与 Body B 在接触点处沿法线 $\mathbf{n}$（严格从 A 指向 B）发生了深度为 $d > 0$ 的穿透，即 $(\mathbf{c}_A - \mathbf{c}_B) \cdot \mathbf{n} = d$。

我们要在接触点处施加一对大小相等、方向相反的位置级法向冲量：对 Body B 施加 $+\Delta\mathbf{P} = +\Delta\lambda_n \mathbf{n}$，对 Body A 施加 $-\Delta\mathbf{P} = -\Delta\lambda_n \mathbf{n}$（其中 $\Delta\lambda_n > 0$）。这对冲量同时引起两个刚体的**质心平移**与**绕质心微转**：

$$
\begin{aligned}
\Delta\mathbf{p}_A &= -w_A \Delta\mathbf{P}, &\qquad \Delta\theta_A &= -I_A^{-1} (\mathbf{r}_A \times \Delta\mathbf{P}) = -I_A^{-1} (\mathbf{r}_A \times \mathbf{n}) \Delta\lambda_n \\
\Delta\mathbf{p}_B &= +w_B \Delta\mathbf{P}, &\qquad \Delta\theta_B &= +I_B^{-1} (\mathbf{r}_B \times \Delta\mathbf{P}) = +I_B^{-1} (\mathbf{r}_B \times \mathbf{n}) \Delta\lambda_n
\end{aligned}
$$

在微小转角 $\Delta\theta$ 一阶线性近似下，力臂端点随刚体转动产生的位移为 $\Delta\theta\,\mathbf{r}^\perp$。于是，两个表面接触点 $\mathbf{c}_A$ 和 $\mathbf{c}_B$ 在地球坐标系下的总位移分别为：

$$
\Delta\mathbf{c}_A = \Delta\mathbf{p}_A + \Delta\theta_A \mathbf{r}_A^\perp, \qquad
\Delta\mathbf{c}_B = \Delta\mathbf{p}_B + \Delta\theta_B \mathbf{r}_B^\perp
$$

为了恰好消除法向穿透 $d$，接触点沿法线 $\mathbf{n}$ 的相对退让量 $(\Delta\mathbf{c}_B - \Delta\mathbf{c}_A) \cdot \mathbf{n}$ 必须等于 $d$！把上面四式代入并利用恒等式 $\mathbf{r}^\perp \cdot \mathbf{n} = \mathbf{r} \times \mathbf{n}$：

$$
\begin{aligned}
(\Delta\mathbf{c}_B - \Delta\mathbf{c}_A) \cdot \mathbf{n}
&= \left[ w_B \Delta\lambda_n \mathbf{n} + I_B^{-1}(\mathbf{r}_B \times \mathbf{n})\Delta\lambda_n \mathbf{r}_B^\perp \right] \cdot \mathbf{n}
 + \left[ w_A \Delta\lambda_n \mathbf{n} + I_A^{-1}(\mathbf{r}_A \times \mathbf{n})\Delta\lambda_n \mathbf{r}_A^\perp \right] \cdot \mathbf{n} \\
&= \Delta\lambda_n \left[ w_A + \frac{(\mathbf{r}_A \times \mathbf{n})^2}{I_A} + w_B + \frac{(\mathbf{r}_B \times \mathbf{n})^2}{I_B} \right] = d
\end{aligned}
$$

看括号里自然浮现出来的那四项！我们定义单个刚体在接触点 $\mathbf{r}_i$ 沿方向 $\mathbf{n}$ 的**广义逆质量（Generalized Inverse Mass）**为：

$$
w_{\text{eff}, i}(\mathbf{r}_i, \mathbf{n}) = w_i + \frac{(\mathbf{r}_i \times \mathbf{n})^2}{I_i}
$$

两体总广义逆质量为 $w_{\text{eff}} = w_{\text{eff}, A} + w_{\text{eff}, B}$。计入可选的 XPBD 柔度 $\tilde{\alpha} = \alpha / h^2$（刚性碰撞 $\tilde{\alpha} = 0$），拉格朗日乘子增量一步解出：

$$
\Delta\lambda_n = \frac{d}{w_{\text{eff}} + \tilde{\alpha}} = \frac{d}{w_A + w_B + \dfrac{(\mathbf{r}_A \times \mathbf{n})^2}{I_A} + \dfrac{(\mathbf{r}_B \times \mathbf{n})^2}{I_B} + \tilde{\alpha}}
$$

![旋子朝向 Rot(cos θ, sin θ)、接触力臂 r、叉乘力矩 r × n 与角度修正 Δθ 几何图解](images/svg/rot-cos-sin-torque.svg)

品味一下这个公式的物理直觉：
- **正中靶心（无偏心撞击）**：当冲量方向恰好穿过质心（例如任意圆球的法向碰撞 $\mathbf{r} = -r\mathbf{n}$，或者正对着木箱侧面中心垂直撞击），$\mathbf{r} \times \mathbf{n} = 0$！此时旋转附加项彻底消失，$w_{\text{eff}, i} = w_i$，$\Delta\theta_i = 0$，公式自动退化回第 01 章的纯质点平动公式。
- **偏心擦边撞击**：撞击点越靠近细长木梁的末端，$|\mathbf{r} \times \mathbf{n}|$ 越大，$w_{\text{eff}, i}$ 就比纯平动逆质量 $w_i$ 大得多——意味着木梁末端“一碰就顺势转开”，所以分摊到质心平移上的冲量 $\Delta\lambda_n$ 反而变小了，省下来的那部分位移全由木梁旋转让位补齐！

`src/friction.rs` 将这三个基础算子封装得极为精炼：

```rust
/// 二维标量叉乘 `a × b = a_x b_y - a_y b_x`。
#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// 刚体在接触力臂 `r = c - p` 处的接触点总速度：`v_c = v + ω r⊥`。
#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

/// 二维刚体沿单位方向 `dir` 的广义逆质量：`w_eff = m⁻¹ + I⁻¹ (r × dir)²`。
#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}
```

而在 `src/solver.rs` 的 `solve_positions` 中，求解器先从流形中点还原两个刚体各自的真实表面锚点（`surface_ra = cp.r_a + normal * (0.5 * cp.penetration)`，`surface_rb = cp.r_b - normal * (0.5 * cp.penetration)`），再在单接触点求解分支中同步更新位置与旋子角度：

```rust
let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
let denom = w_a + w_b + alpha_tilde;
if denom > 1e-12 {
    let dl = depth / denom;
    let impulse = dl * normal;
    f_body_a.pos -= inv_mass_a * impulse;
    f_body_b.pos += inv_mass_b * impulse;
    if inv_inertia_a > 0.0 {
        let dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);
        f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
    }
    if inv_inertia_b > 0.0 {
        let dtheta_b = inv_inertia_b * cross_2d(curr_rb, impulse);
        f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
    }
    point_normal_lambdas[0] += dl;
    total_normal_lambda += dl;
}
```

```admonish info title="进阶工程细节：平底双接触点的 2×2 联立块求解器（Block Solver）"
当两个平放的木箱正面平叠时，第 04 章的 Sutherland-Hodgman 裁剪会输出左右对称的 **2 个接触点**。如果先解左角点再解右角点，左角点推一下会让上层木箱微微向右歪，右角点再推回来，高塔容易残留极微小的左右倾斜不对称。
因此 `bevy_newton` 在 `src/solver.rs`（`pt_count == 2` 分支）中实现了 Erin Catto（Box2D 作者）经典的 **$2 \times 2$ 联立块求解器**：构建包含交叉耦合项 $k_{01} = w_A + w_B + I_A^{-1}(\mathbf{r}_{A0}\times\mathbf{n})(\mathbf{r}_{A1}\times\mathbf{n}) + I_B^{-1}(\mathbf{r}_{B0}\times\mathbf{n})(\mathbf{r}_{B1}\times\mathbf{n})$ 的 $2\times 2$ 有效质量矩阵，一步同时解出左右两个接触点的冲量 $(\Delta\lambda_0, \Delta\lambda_1)$，让对称堆叠保持严格的零倾角水平！
```

### 4. 感知旋转的速度恢复求解（`PreSolveAngVel` 与 `solve_velocities`）

如果只改了 `solve_positions` 却忘了把旋转加进 `solve_velocities`，运行画面会非常诡异：木箱斜角落地后会像踩了蹦床一样疯狂打着旋往天上弹！原因在于：当木箱一角触地翻转时，它的质心可能仍在向下走，但触地那个棱角通过旋转已经开始向上弹起了；如果速度求解器还傻乎乎地只看质心速度差 $\mathbf{v}_A - \mathbf{v}_B$，就会重复施加过量的向上反弹冲量。

正确的做法是在 `integrate` 中同时快照碰撞前角速度 `PreSolveAngVel`，并在 `solve_velocities` 中用 `contact_velocity(vel, ang_vel, r)` 计算**接触点处的真实相对法向速度**，再按同一个广义逆质量 $w_{\text{eff}}$ 分配线速度与角速度冲量：

```rust
let compute_target_dvn = |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
    let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
    let pre_vn =
        (contact_velocity(pre_vel_a, pre_ang_a, ra) - contact_velocity(pre_vel_b, pre_ang_b, rb))
            .dot(n);
    let e = if pre_vn.abs() <= bounce_threshold { 0.0 } else { base_e };
    let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
    (target_vn - vn).min(0.0)
};

// 单接触点速度与角速度恢复冲量：
let delta_vn = compute_target_dvn(r_a, r_b, vel_a, ang_vel_a, vel_b, ang_vel_b);
if delta_vn < 0.0 {
    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, n);
    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, n);
    let w_sum = w_a + w_b;
    if w_sum > 1e-12 {
        let vel_impulse = (delta_vn / w_sum) * n;
        vel_a += inv_mass_a * vel_impulse;
        vel_b -= inv_mass_b * vel_impulse;
        ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);
        ang_vel_b -= inv_inertia_b * cross_2d(r_b, vel_impulse);
    }
}
```

---

## 现代 Bevy `0.20` 刚体生成：Required Components 与链式 Builder

随着引擎功能丰满，一个完整动态刚体身上的组件已经涨到了 15 个（`Pos`、`PrevPos`、`Rot`、`PrevRot`、`Vel`、`PreSolveVel`、`AngVel`、`PreSolveAngVel`、`Mass`、`MomentOfInertia`、`Restitution`、`Friction`、`Compliance`、`Aabb` 以及碰撞体）。在原版教程第 5 篇中，Johan 被迫写出了 `new_with_pos_and_vel_and_rot_and_ang_vel` 这样的巨型构造函数，最后不得不引入外部过程宏库 `derive_builder` 和 `derive_more`。

在现代 Bevy `0.20` 中，我们用**原生必需组件（Required Components）**结合**零宏物理构造器（Body Builders）**给出了既清爽又物理严谨的双轨方案：

```mermaid
flowchart TB
    subgraph Way1["方式一: Bevy 0.20 #[require(...)] 声明式挂载 (最适合静态地形与轻量自定义实体)"]
        direction LR
        S["commands.spawn((StaticBody, Pos(p), rot, BoxCollider::new(w, h)))"] --> Auto["Bevy ECS 自动补齐 Transform, Visibility, Restitution, Friction, Compliance, Aabb"]
    end
    subgraph Way2["方式二: DynamicBoxBuilder / DynamicCircleBuilder (自动耦合面积质量、转动惯量与子步初值)"]
        direction LR
        B["DynamicBoxBuilder::new(size).pos(p).vel(v).ang_vel(w).build()"] --> Calc["自动推导: Mass = w·h·ρ, I = m(w²+h²)/12, PrevPos = p - v·h, PrevRot = rot·Rot(-w·h)"]
    end
    Way1 ~~~ Way2
```

### 1. Bevy `0.20` Required Components（`#[require(...)]`）

在 `src/components.rs` 中，`DynamicBody` 与 `StaticBody` 标记组件直接通过 `#[require(...)]` 声明了它们依赖的全部物理与渲染变换组件：

```rust
#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(
    Transform, Visibility, Pos, PrevPos, Rot, PrevRot, Vel, PreSolveVel,
    AngVel, PreSolveAngVel, Mass, MomentOfInertia, Restitution, Friction, Compliance, Aabb
)]
pub struct DynamicBody;

#[derive(Component, Reflect, Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[reflect(Component)]
#[require(Transform, Visibility, Pos, Rot, Restitution, Friction, Compliance, Aabb)]
pub struct StaticBody;
```

这意味着生成一个倾斜的静态平台时，你不再需要展开庞大的 `Bundle` 结构体并写 `..default()`，只需把你真正关心的几个非默认组件放进元组即可，其余必需组件由 Bevy ECS 自动补齐默认值：

```rust
commands.spawn((
    StaticBody,
    Pos(pos),
    rot,
    BoxCollider::from_size(size),
    Restitution(0.25),
    Friction::coefficient(0.5),
));
```

### 2. 自动推导质量与转动惯量的 `DynamicBoxBuilder` / `DynamicCircleBuilder`

为什么除了 `#[require(...)]` 之外，我们还在 `src/builders.rs` 中提供了 `DynamicBoxBuilder` 和 `DynamicCircleBuilder`？

因为 Bevy 的 `#[require(...)]` 只能为每个组件独立填充静态默认值（例如 `Mass(1.0)`、`MomentOfInertia(1.0)`），而动态刚体有三条**跨组件耦合不变量**：
1. 若未显式指定质量，默认质量应与碰撞体面积和密度成正比（矩形 $m = w \cdot h \cdot \rho$，圆盘 $m = \pi r^2 \rho$），这样大木箱自然比小木块沉；
2. 转动惯量 `MomentOfInertia` 必须根据最终质量和形状尺寸用 $\frac{1}{12}m(w^2+h^2)$ 或 $\frac{1}{2}mr^2$ 联动算出，手写极易漏算或算错；
3. 给定初速度 `vel` 和初角速度 `ang_vel` 时，`PrevPos` 和 `PrevRot` 必须同步按 `DEFAULT_SUB_DT` 逆推好初值。

`DynamicBoxBuilder::build`（`src/builders.rs`）把这三条物理耦合封装在一次流畅的链式调用里，零外部宏依赖：

```rust
impl DynamicBoxBuilder {
    pub fn build(self) -> DynamicBoxBundle {
        let mass_val = self
            .explicit_mass
            .unwrap_or(self.size.x * self.size.y * self.density);
        let inertia = self
            .explicit_inertia
            .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
        let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
        let prev_rot = self
            .rot
            .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
            .normalize();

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
            friction: self.friction,
            compliance: self.compliance,
            aabb: Aabb::default(),
        }
    }
}
```

---

## 数值算例：$1\,\text{kg}$ 小球撞击悬浮 $2\,\text{kg}$ 矩形右上角的完整手算

现在把整套旋转 XPBD 公式落到实实在在的数字上。设空中悬浮着一块静止的 $2\,\text{kg}$ 矩形木梁（宽 $2.0\,\text{m} \times$ 高 $1.0\,\text{m}$），一颗 $1\,\text{kg}$ 的圆球斜着撞向它的右上角顶点——我们亲手算出转动惯量 $I$、力臂叉乘 $\mathbf{r} \times \mathbf{n}$、广义逆质量 $w_{\text{eff}}$、乘子 $\lambda_n$、线性位移 $\Delta\mathbf{p}$ 以及角位移踢动量 $\Delta\theta$！

![数值算例几何图解：1 kg 小球偏心撞击 2 kg 悬浮木梁右上角引发平动与顺时针旋转](images/svg/ch05-corner-impact-worked-example.svg)

### 1. 刚体属性与转动惯量

- **Body A（悬浮水平木梁）**：
  - 质心 $\mathbf{p}_A = (0.00, 0.00)\,\text{m}$，朝向 $\theta_A = 0\,\text{rad}$（`Rot { cos: 1.0, sin: 0.0 }`）；
  - 尺寸 $w = 2.00\,\text{m},\; h = 1.00\,\text{m}$（右上角顶点坐标为 $(1.00, 0.50)\,\text{m}$）；
  - 质量 $m_A = 2.00\,\text{kg} \implies$ 平动逆质量 $w_A = \frac{1}{2.00} = \mathbf{0.50\,\text{kg}^{-1}}$；
  - 矩形转动惯量与逆转动惯量：
    $$
    I_A = \frac{1}{12} m_A (w^2 + h^2) = \frac{1}{12} \times 2.00 \times (2.00^2 + 1.00^2) = \frac{10}{12} = \frac{5}{6}\,\text{kg}\cdot\text{m}^2 \approx 0.8333\,\text{kg}\cdot\text{m}^2
    $$
    $$
    I_A^{-1} = \frac{6}{5} = \mathbf{1.20\,\text{kg}^{-1}\text{m}^{-2}}
    $$
- **Body B（撞击圆球）**：
  - 球心 $\mathbf{p}_B = (1.246, 0.828)\,\text{m}$，半径 $r_B = 0.50\,\text{m}$；
  - 质量 $m_B = 1.00\,\text{kg} \implies$ 平动逆质量 $w_B = \mathbf{1.00\,\text{kg}^{-1}}$；
  - 实心圆盘转动惯量：
    $$
    I_B = \frac{1}{2} m_B r_B^2 = \frac{1}{2} \times 1.00 \times 0.50^2 = \mathbf{0.125\,\text{kg}\cdot\text{m}^2} \implies I_B^{-1} = \mathbf{8.00\,\text{kg}^{-1}\text{m}^{-2}}
    $$

### 2. 接触几何与力臂叉乘 $\mathbf{r} \times \mathbf{n}$

1. **最近点钳制与穿透深度**：
   将球心钳制到木梁 $[{-1.0}, {+1.0}] \times [{-0.5}, {+0.5}]$ 范围内，落点恰好是右上角顶点 $\mathbf{c}_{\text{box}} = (1.000, 0.500)\,\text{m}$。
   从角点指向球心的偏移向量为 $\boldsymbol{\delta} = (1.246 - 1.000,\; 0.828 - 0.500) = (0.246, 0.328)\,\text{m}$（恰好是 $3:4:5$ 直角三角形的 $0.082 \times (3, 4)$ 倍！），距离为：
   $$\|\boldsymbol{\delta}\| = \sqrt{0.246^2 + 0.328^2} = \sqrt{0.060516 + 0.107584} = \sqrt{0.1681} = \mathbf{0.41\,\text{m}}$$
   - **穿透深度**：$d = r_B - \|\boldsymbol{\delta}\| = 0.50 - 0.41 = \mathbf{0.090\,\text{m}}$；
   - **单位碰撞法线（A $\to$ B）**：$\mathbf{n} = \frac{(0.246, 0.328)}{0.41} = \mathbf{(0.60, 0.80)}$。
2. **表面接触力臂与标量叉乘**：
   - 木梁表面力臂：$\mathbf{r}_A = \mathbf{c}_{\text{box}} - \mathbf{p}_A = (1.00, 0.50)\,\text{m}$，其法向力矩臂长为：
     $$
     \mathbf{r}_A \times \mathbf{n} = r_{A,x} n_y - r_{A,y} n_x = 1.00 \times 0.80 - 0.50 \times 0.60 = 0.80 - 0.30 = \mathbf{+0.50\,\text{m}}
     $$
   - 圆球表面力臂：$\mathbf{r}_B = -r_B \mathbf{n} = (-0.30, -0.40)\,\text{m}$，其法向力矩臂长为：
     $$
     \mathbf{r}_B \times \mathbf{n} = (-0.30) \times 0.80 - (-0.40) \times 0.60 = -0.24 + 0.24 = \mathbf{0.00\,\text{m}}
     $$
     （再次验证物理常识：无摩擦时，作用在球面上的法向力延长线必过球心，绝对不会把球撞转！）

### 3. 广义逆质量、拉格朗日乘子与位移 / 转角分配

1. **计算广义逆质量 $w_{\text{eff}}$**：
   $$
   \begin{aligned}
   w_{\text{eff}, A} &= w_A + I_A^{-1}(\mathbf{r}_A \times \mathbf{n})^2 = 0.50 + 1.20 \times (0.50)^2 = 0.50 + 0.30 = \mathbf{0.80\,\text{kg}^{-1}} \\
   w_{\text{eff}, B} &= w_B + I_B^{-1}(0.00)^2 = 1.00 + 0 = \mathbf{1.00\,\text{kg}^{-1}} \\
   w_{\text{eff}} &= w_{\text{eff}, A} + w_{\text{eff}, B} = 0.80 + 1.00 = \mathbf{1.80\,\text{kg}^{-1}}
   \end{aligned}
   $$
   注意看 $w_{\text{eff}, A}$：如果这一下正中木梁中心，木梁的平动逆质量只有 $0.50\,\text{kg}^{-1}$；但因为砸在右上角，角点的有效柔顺度涨到了 $0.80\,\text{kg}^{-1}$（灵活了 $60\%$）！
2. **求位置冲量乘子 $\lambda_n$**（刚性接触 $\tilde{\alpha} = 0$）：
   $$
   \lambda_n = \frac{d}{w_{\text{eff}}} = \frac{0.090}{1.80} = \mathbf{0.050\,\text{kg}\cdot\text{m}}, \qquad
   \Delta\mathbf{P} = \lambda_n \mathbf{n} = (0.030,\; 0.040)\,\text{kg}\cdot\text{m}
   $$
3. **质心平动修正 $\Delta\mathbf{p}$**：
   $$
   \begin{aligned}
   \Delta\mathbf{p}_A &= -w_A \Delta\mathbf{P} = -0.50 \times (0.030, 0.040) = \mathbf{(-0.015,\; -0.020)\,\text{m}} \quad (\text{沿 } -\mathbf{n} \text{ 退让 } 0.025\,\text{m}) \\
   \Delta\mathbf{p}_B &= +w_B \Delta\mathbf{P} = +1.00 \times (0.030, 0.040) = \mathbf{(+0.030,\; +0.040)\,\text{m}} \quad (\text{沿 } +\mathbf{n} \text{ 退让 } 0.050\,\text{m})
   \end{aligned}
   $$
4. **角位移踢动量 $\Delta\theta$**：
   $$
   \begin{aligned}
   \Delta\theta_A &= -I_A^{-1} (\mathbf{r}_A \times \Delta\mathbf{P}) = -1.20 \times (0.50 \times 0.050) = \mathbf{-0.030\,\text{rad}} \approx \mathbf{-1.719^\circ} \quad (\text{顺时针旋转!}) \\
   \Delta\theta_B &= +I_B^{-1} (0.00) = \mathbf{0.000\,\text{rad}}
   \end{aligned}
   $$

### 4. 闭环几何验算：消失的 $0.015\,\text{m}$ 去哪儿了？

仔细看平动距离之和：木梁中心退了 $0.025\,\text{m}$，圆球中心退了 $0.050\,\text{m}$，加起来才 $0.075\,\text{m}$——离总穿透深度 $d = 0.090\,\text{m}$ 还差 **$0.015\,\text{m}$**！这 $0.015\,\text{m}$ 去哪儿了？

算一下木梁顺时针微转 $\Delta\theta_A = -0.030\,\text{rad}$ 让右上角顶点 $\mathbf{r}_A = (1.0, 0.5)$ 沿 $-\mathbf{n}$ 方向低头躲开了多少距离：

$$
-(\Delta\theta_A \mathbf{r}_A^\perp) \cdot \mathbf{n} = |\Delta\theta_A| (\mathbf{r}_A \times \mathbf{n}) = 0.030 \times 0.50 = \mathbf{0.015\,\text{m}}
$$

$$
\underbrace{0.025\,\text{m}}_{\text{木梁质心平动}} + \underbrace{0.015\,\text{m}}_{\text{木梁右上角顺时针低头}} + \underbrace{0.050\,\text{m}}_{\text{圆球平动弹开}} = \mathbf{0.090\,\text{m}} = d
$$

分毫不差！在接下来的 `update_velocities` 中（以 $h = \frac{1}{720}\,\text{s}$ 计），这 $-0.030\,\text{rad}$ 的角度退让立即转化为顺时针角速度 $\omega_A = -0.030 \times 720 = -21.6\,\text{rad/s}$——悬浮木梁被这一记偏心撞击漂亮地抽旋起来！

---

## 运行示例：`part5_spinning` 偏心撞击与翻滚木箱

运行本章配套示例 `examples/part5_spinning.rs`，同时检验偏心炮弹撞击木梁、悬崖边缘力矩倾倒，以及 Bevy `0.20` Required Components 与 `DynamicBoxBuilder` 的混搭写法：

```bash
cargo run --example part5_spinning
```

观察 `examples/part5_spinning.rs` 中的两段代表性实体生成代码——静态阶梯平台直接用 `(StaticBody, ...)` 必需组件元组声明，而悬浮木梁、高速撞击球与预旋翻滚木箱则用链式 Builder 自动配平质量与转动惯量：

```rust
    // 静态地板与倾斜阶梯台面（直接使用 Bevy 0.20 在 `StaticBody` 上声明的必需组件！）
    for (pos, size, deg) in [
        (Vec2::new(0.0, -5.2), Vec2::new(18.0, 0.9), 0.0),
        (Vec2::new(-3.6, -1.2), Vec2::new(3.6, 0.4), -12.0),
        (Vec2::new(3.2, -2.4), Vec2::new(3.8, 0.4), 10.0),
    ] {
        let rot = Rot::from_degrees(deg);
        commands.spawn((
            StaticBody,
            Pos(pos),
            rot,
            BoxCollider::from_size(size),
            Restitution(0.25),
            Friction::coefficient(0.5),
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(slate.clone()),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
        ));
    }

    // 悬浮在空中的 2.4m x 0.7m 横梁，等待高速小球偏心撞击其右端
    let beam_size = Vec2::new(2.4, 0.7);
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(beam_size.x, beam_size.y))),
        MeshMaterial2d(amber.clone()),
        DynamicBoxBuilder::new(beam_size)
            .pos(Vec2::new(0.0, 2.8))
            .mass(2.0)
            .restitution(0.75)
            .friction_coeff(0.3)
            .build(),
    ));

    // 瞄准横梁右端（`x = +1.05`）高速射出的 1 kg 撞击球
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.35))),
        MeshMaterial2d(coral),
        DynamicCircleBuilder::new(0.35)
            .pos(Vec2::new(1.05, 5.4))
            .vel(Vec2::new(0.0, -7.5))
            .mass(1.0)
            .restitution(0.8)
            .friction_coeff(0.3)
            .build(),
    ));
```

---

## 动手实验

1. **正心撞击 vs 偏心极限撞击对比**：
   打开 `examples/part5_spinning.rs`，把珊瑚红撞击球的初始横坐标从 `1.05` 改成 `0.0`（正对木梁质心），确认 $\mathbf{r}_A \times \mathbf{n} = 0$ 时木梁只做纯竖直平动下坠、角速度严格为零；再逐步移到 `0.5`、`1.15`，观察力臂增长如何把越来越多的平动动能转化为木梁的高速顺时针旋转。
2. **自定义非均匀质量分布（花样滑冰收臂效应）**：
   在悬浮木梁的 `DynamicBoxBuilder` 上追加 `.inertia(MomentOfInertia(0.15))`（模拟质量全部集中在中心轴的轻壳飞轮），与 `.inertia(MomentOfInertia(5.0))`（模拟两端包铅的哑铃横梁）对比同一颗小球撞击后的旋转角速度差异。
3. **零重力太空台球沙盒**：
   在 `part5_spinning.rs` 的 `App::new()` 链中加入 `.insert_resource(Gravity(Vec2::ZERO))`，观察悬浮木梁被撞旋后在太空中一边匀速平动、一边绕自身质心匀速自转（角动量守恒）的经典刚体自由运动轨迹。

走到这里，我们的 `bevy_newton` 已经拥有了完整的二维刚体骨架：子步调度、统一窄相分发、4 轴 SAT + 边裁剪、以及完整的二维旋转动力学。但随着物理系统越来越复杂，一旦某个法线符号或接触锚点算歪，刚体在 60 FPS 下往往一眨眼就飞出屏幕，只靠 `println!` 根本无从下手。下一章，我们将迈入第三部分工程实战——亲手打造**可视化 Gizmos 物理调试器、帧级单步执行与确定性快照回放**！
