# 动态矩形与分离轴定理（SAT）

<!-- toc -->

在第 02 章的弹珠倾泻场景里，矩形只扮演了固定不动的挡板与墙壁（`StaticBody`），真正能自由下落、相互碰撞的只有圆球。一旦我们把矩形也放开成受重力驱动的**动态木箱（Dynamic Boxes）**，让木箱与圆球、木箱与倾斜挡板、木箱与木箱在半空中混战，两道硬骨头立刻横在面前：

1. **系统组合爆炸与内存借用冲突**：如果沿用“一种形状配一套系统”的笨办法，你就得分别编写 `球—球`、`球—静态球`、`球—静态箱`、`球—动态箱`、`箱—静态箱`、`箱—动态箱` 六套位置求解系统，外加六套速度求解系统！以后每多加一种胶囊体或多边形，系统数量就会按平方级膨胀。更棘手的是，在同一个 `Query` 中同时可变借用两个同类型实体，早期教程往往靠满屏 `unsafe { query.get_unchecked(...) }` 硬绕过去。
2. **有向矩形（OBB）的碰撞法线与多接触点裁剪**：两个圆球相撞只需算一次圆心距；可两个带角度的矩形相撞，可能是“棱角戳进侧面”（单点接触），也可能是“平底稳稳叠在顶面”（双点线段接触）。既要准确找出最短推出方向，又要裁剪出稳定的接触点流形（Contact Manifold），否则平叠的木箱会像踩在针尖上一样左右乱晃。

![动态木箱与圆球混合倾泻：空中碰撞、斜面滑落与棱角火花](images/ch04-dynamic-boxes.png)

本章我们先用统一碰撞体分发与 Bevy `0.20` 的 `get_many_mut` 把代码彻底收敛为**零 `unsafe`、单一求解循环**的清爽架构；接着从零讲清所有物理引擎共通的几何基石——**凸形状与凹形状分解**，横向对比窄相检测的两大流派（**SAT** 与 **GJK + EPA**）；最后手把手推导二维**分离轴定理（SAT）**与 **Sutherland-Hodgman 参考面/入射边裁剪算法**，不依赖任何第三方几何库，用不到百行纯 `Vec2` 向量运算实现工业级有向矩形窄相碰撞。

---

## 告别组合面条代码：统一碰撞分发与零 `unsafe` 双体借用

在动手写 SAT 几何之前，先把架构理顺。仔细观察所有两体碰撞求解流程，无论参与碰撞的是圆球还是木箱、是动态刚体还是静态墙壁，**物理响应的后半段完全一模一样**——拿到法线 $\mathbf{n}$、穿透深度 $d$ 和接触点力臂 $\mathbf{r}_A, \mathbf{r}_B$ 后，按逆质量权重把两个物体推开。唯一随形状变化的，只是“如何从两个几何形状算出接触信息”。

### 1. 兼容独立组件与枚举的 `Collider::resolve`

在 `src/components.rs` 中，用户既可以像前几章那样直观地挂载 `CircleCollider` 或 `BoxCollider`，也可以直接挂载统一的 `Collider` 枚举。`Collider::resolve` 负责在查询出口把三种挂载方式归一成同一个 `Collider` 值：

```rust
/// 统一碰撞体枚举，同时支持圆形与有向矩形。
///
/// 实体可按需挂载 [`CircleCollider`]、[`BoxCollider`] 或 [`Collider`]，引擎内部自动归一处理。
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[reflect(Component)]
pub enum Collider {
    Circle { radius: f32 },
    Box { size: Vec2 },
}

impl Collider {
    #[inline]
    pub fn resolve(
        col: Option<&Collider>,
        circle: Option<&CircleCollider>,
        rbox: Option<&BoxCollider>,
    ) -> Option<Collider> {
        if let Some(c) = col {
            Some(*c)
        } else if let Some(c) = circle {
            Some(Collider::Circle { radius: c.radius })
        } else {
            rbox.map(|b| Collider::Box { size: b.size })
        }
    }
}
```

### 2. 接触流形 `ContactManifold` 与对称窄相分发 `collide_shapes`

窄相碰撞检测的输出不再是一个孤立的穿透标量，而是定义在 `src/collision.rs` 中的接触流形 `ContactManifold`：

```rust
/// [`ContactManifold`] 上的单个接触点。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ContactPoint {
    /// 世界空间接触点坐标。
    pub point: Vec2,
    /// 从刚体 A 质心指向接触点的力臂向量（`point - pos_a`）。
    pub r_a: Vec2,
    /// 从刚体 B 质心指向接触点的力臂向量（`point - pos_b`）。
    pub r_b: Vec2,
    /// 沿法线 `normal` 的正穿透深度。
    pub penetration: f32,
}

/// 刚体 A 与刚体 B 之间的窄相接触流形。
///
/// 约定：**`normal` 永远严格从刚体 A 指向刚体 B**。
/// 消解重叠时，将刚体 A 沿 `-normal` 推开，将刚体 B 沿 `+normal` 推开。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}
```

有了统一的输出结构，四种形状组合就在 `collide_shapes` 一个 `match` 块里全部分发完毕，无需复制任何系统：

```rust
/// 覆盖所有 [`Collider`] 形状组合的统一窄相碰撞分发函数。
///
/// 返回流形的 `normal` 始终从刚体 A 指向刚体 B。
pub fn collide_shapes(
    pos_a: Vec2,
    rot_a: Rot,
    shape_a: Collider,
    pos_b: Vec2,
    rot_b: Rot,
    shape_b: Collider,
) -> Option<ContactManifold> {
    match (shape_a, shape_b) {
        (Collider::Circle { radius: r_a }, Collider::Circle { radius: r_b }) => {
            collide_circle_circle(pos_a, r_a, pos_b, r_b)
        }
        (Collider::Circle { radius }, Collider::Box { size }) => {
            collide_circle_box(pos_a, radius, pos_b, rot_b, size)
        }
        (Collider::Box { size }, Collider::Circle { radius }) => {
            let mut manifold = collide_circle_box(pos_b, radius, pos_a, rot_a, size)?;
            manifold.normal = -manifold.normal;
            for pt in &mut manifold.points {
                std::mem::swap(&mut pt.r_a, &mut pt.r_b);
            }
            Some(manifold)
        }
        (Collider::Box { size: size_a }, Collider::Box { size: size_b }) => {
            collide_box_box(pos_a, rot_a, size_a, pos_b, rot_b, size_b)
        }
    }
}
```

```admonish warning title="物理引擎头号隐形杀手：法线方向反转与力臂未交换"
仔细看上面 `(Collider::Box, Collider::Circle)` 这个分支的三行后处理代码：
当我们把实参顺序颠倒（把圆 B 当作第 1 个参数、箱 A 当作第 2 个参数）喂给 `collide_circle_box` 时，返回的 `manifold.normal` 指向的是 **“圆 B $\to$ 箱 A”**，且 `pt.r_a` 存的是圆心力臂、`pt.r_b` 存的是箱心力臂！
如果忘了执行 `manifold.normal = -manifold.normal` 和 `std::mem::swap(&mut pt.r_a, &mut pt.r_b)`：
1. 位置求解器会把穿透的两个刚体**往彼此肚子里狠狠吸进去**，在 12 个子步内制造出每秒几百米的爆炸伪速度；
2. 旋转求解器（第 05 章）会把箱子的长力臂安到圆球头上，产生完全错乱的旋转力矩。
**铁律：整个引擎中 `normal` 永远严格从 `entity_a` 指向 `entity_b`，消解重叠永远把 A 沿 `-normal` 推、把 B 沿 `+normal` 推。**
```

### 3. 用 `get_many_mut` 彻底消灭 `unsafe` 与动静态重复系统

在 Johan Helsing 2022 年的教程里，为了从同一个 `Query` 取出 `(entity_a, entity_b)` 的可变引用，他不得不编写 `QueryExt::get_pair_mut` 内部调用 `unsafe { self.get_unchecked(a) }`；同时为了区分动态与静态刚体，还拆出了 `solve_pos` 与 `solve_pos_statics` 两套系统。

在现代 Bevy `0.20` 中，这两处包袱一并清零：
- `bodies.get_many_mut([entity_a, entity_b])` 在标准安全 Rust 下自动校验 `entity_a != entity_b` 并同时返回两个实体的可变借用，整个 `bevy_newton` 代码库实现了 **0 行 `unsafe`**；
- 静态刚体（带有 `StaticBody` 或 `Mass::STATIC`）通过 `effective_inv_mass_inertia` 直接算出逆质量 `(0.0, 0.0)`，与动态刚体共用同一个 `solve_positions` 循环——因为 `a.0.0 -= 0.0 * impulse` 天然保持静态墙壁纹丝不动！

---

## 物理引擎的几何前提：凸形状、凹形状与窄相两大流派（SAT vs GJK）

在正式推导矩形碰撞公式之前，我们先退后半步，解答每个刚入门物理引擎的程序员都会问的两个底层问题：**为什么随便翻开哪家商业物理引擎的文档，都会看到“动态多边形必须是凸的（Convex）”这条硬性规定？除了我们马上要写的分离轴定理（SAT），`PhysX`、`Bullet`、`Jolt` 和 `Rapier` 里常听到的 `GJK / EPA` 又是干什么的？**

### 1. 什么是“凸（Convex）”与“凹（Concave）”？游戏里的凹物体怎么撞？

不需要背诵拓扑学定义，用生活里的两个小测试就能一眼分清凸与凹：
- **橡皮筋测试**：沿着图形最外圈的钉子绷上一根橡皮筋。如果橡皮筋紧紧贴住每一条边、中间没有悬空跨过任何凹坑（例如圆、矩形、三角形、正六边形），它就是**凸形状（Convex Shape）**；如果橡皮筋跨过了一处内陷的缺口（例如俄罗斯方块里的 `L` 形、弯月、空心碗、宝剑护手），它就是**凹形状（Concave Shape）**。
- **视线连线测试**：在图形内部任取两个点连一条直线段。如果无论怎么选点，线段永远不会穿出图形外部，它就是凸的；只要能找到两个内部点，它们之间的连线穿过了外部空气（比如 `U` 形磁铁的两个尖端），它就是凹的。

为什么 **`Box2D`、`Rapier`、`PhysX`、`Jolt` 和 `Bullet`** 的核心窄相算法清一色只接受凸形状？因为两个凸形状相交时，它们在任意方向上的投影都是**单一、连续的一段区间**，重叠区域只有一块，永远存在唯一明确的最短推开方向；而一只凹陷的 `U` 形碗扣在一根横梁上时，左右两个碗沿会同时在两处互不相连的地方刺入横梁，投影区间碎成好几截，任何依赖“单区间重叠”或“局部爬山找最近点”的快速几何算法都会当场失灵。

那商业游戏里满地都是凹形状——椅子、汽车底盘、空心圆环、起伏的山谷地形——它们是怎么做碰撞的？业界通用三条流水线：
1. **组合碰撞体（Compound Shapes，动态物体首选）**：把一把凹形的椅子拆成“1 块座板矩形 + 1 块靠背矩形 + 4 根椅腿胶囊体”，把这 6 个基础凸形状绑在同一个刚体实体上共享质心与转动惯量。这也是 Unity、Unreal、Godot、`Jolt` 与 `Rapier` 中设计师最常用、运行速度最快、法线最干净的做法。
2. **离线自动凸分解（`V-HACD`）**：对美术导入的复杂动态 3D/2D 网格（如奇形怪状的碎石或武器），在资源导入阶段运行 **V-HACD（Volumetric Hierarchical Approximate Convex Decomposition，体积层次近似凸分解）** 算法，自动把凹网格切成一簇紧密拼接的近似凸多胞体（Convex Hulls）。
3. **静态三角网格与高度图（`TriMesh` / `Heightfield`）**：对于永远不动的关卡地面与山体，引擎直接保留成千上万个三角形网格——虽然整座山是凹的，但**每一个单独的三角形本身都是凸形状**！动态凸刚体撞向山体时，经空间树筛选后只需同附近几个凸三角形逐一做凸碰撞即可。

### 2. 窄相碰撞的两大支柱：分离轴定理（SAT）与闵可夫斯基差（GJK + EPA）

一旦把基本图元锁定为凸形状，全球主流物理引擎的窄相碰撞主要建立在两大几何支柱之上：

![窄相碰撞两大几何支柱对比：SAT 手电筒投影分离轴 vs GJK 闵可夫斯基差原点包含测试](images/svg/ch04-sat-vs-gjk-minkowski.svg)

1. **分离轴定理（SAT，本章主角）**：
   直觉就像拿平行光手电筒绕着两个物体照影子——挨个检查多边形的边法线方向，只要在某个方向上两道影子之间露出了缝隙，就说明没撞上；如果每个候选方向上影子都重叠，重叠量最小的那条轴就是最短推出方向。对于像二维矩形（仅需测 **4 条轴**）或三维长方体（测 $3 + 3 + 3\times 3 = \mathbf{15}$ 条轴）这样边数极少的规则形状，SAT 只有一串直白的点乘与绝对值，没有任何迭代循环，哪怕发生极深的穿模也能一次性算出精确穿透深度。
2. **闵可夫斯基差与 GJK + EPA 算法（通用凸体之王）**：
   如果场景里既有 24 个顶点的凸宝石、又有圆锥、圆柱和胶囊体，难道要为每两种形状手写一套轴列表吗？1988 年诞生的 **GJK（Gilbert-Johnson-Keerthi）** 算法换了一个绝妙的视角：
   思考一个简单事实——“形状 $A$ 与形状 $B$ 有重叠”，等价于“存在至少一个点 $\mathbf{p}$ 同时属于 $A$ 和 $B$”，也就等价于 **“$\mathbf{p} - \mathbf{p} = (0, 0)$ 原点落在点集 $A \ominus B = \{\mathbf{a} - \mathbf{b} \mid \mathbf{a} \in A, \mathbf{b} \in B\}$ 内部”**！这个把 $A$ 中所有点减去 $B$ 中所有点构成的膨胀新凸体 $A \ominus B$，就叫**闵可夫斯基差（Minkowski Difference）**（几何上相当于把 $B$ 缩成一个质点，同时把 $B$ 的厚度全加到 $A$ 身上）。
   GJK 根本不需要把整个 $A \ominus B$ 算出来——它只需要每种凸形状提供一个短短三行代码的**支撑点函数（Support Function：“告诉我你在方向 $\mathbf{d}$ 上最远的点在哪”）**，就能在 $A \ominus B$ 里每次挑几个顶点围成小三角形（三维里是四面体），像捕兽夹一样朝原点 $(0,0)$ 逼近，通常迭代 3～5 步就能判定原点是否被包在里面！
   不过，当两个刚体**已经发生穿透**（原点在 $A \ominus B$ 内部）时，纯 GJK 只知道“撞上了”，却算不出最短推出法线；此时必须接力运行 **EPA（Expanding Polytope Algorithm，扩展多胞体算法）**，像吹气球一样把内部三角形往外撑大，直到贴住 $A \ominus B$ 离原点最近的那面外墙。

因此，翻开 **`Bullet`、`PhysX`、`Jolt Physics` 以及 `Rapier`（底层几何库 `Parry`）** 的源码，你会发现工业界清一色采用**混合窄相分发（Hybrid Narrowphase Dispatch）**：对游戏中占碰撞总量 $80\%$ 以上的 `球`、`胶囊体` 和 `箱—箱（Box-Box）`，专门编写解析公式与特化 **SAT**（更快、更稳、直接配合平面裁剪产出接触流形）；而对任意顶点凸包（Convex Hull）、圆柱以及连续碰撞扫掠查询，则统一交给通用的 **GJK + EPA** 处理。我们在 `bevy_newton` 中手写 4 轴 SAT，练的正是工业引擎最核心的那块高频基石！

---

## 二维分离轴定理（SAT）：四个投影轴定乾坤

现在聚焦最核心的几何问题：给定世界空间中两个任意位置、任意朝向的矩形 Box A $(\mathbf{p}_A, \theta_A, \mathbf{s}_A)$ 和 Box B $(\mathbf{p}_B, \theta_B, \mathbf{s}_B)$，如何判断它们是否相交，并找出把它们分开所需的**最小平移向量（Minimum Translation Vector, MTV）**？

### 1. 手电筒投影直觉与凸多边形分离轴

想象在黑暗的房间里悬浮着两块凸多边形木板。你拿着一盏平行光手电筒，绕着木板从不同角度往墙上打影子：
- **只要你能找到哪怕一个照射角度，使得两块木板在墙上的影子之间露出一道光缝（两个投影区间不相交）**，这两块木板在三维/二维空间里就绝对没有接触！这条垂直于光线的墙面基准线，就叫做一条**分离轴（Separating Axis）**。
- 反过来，**如果找遍所有候选方向，两个影子在每一条轴上都互相重叠**，那么凸集分离定理保证这两个凸多边形必然相交；而且在所有轴中**重叠长度最小的那条轴**，正是把它们推开所需移动距离最短的方向！

测试“所有方向”听起来像是个无穷循环，但对于二维凸多边形，数学上早已证明：**只需要测试两个多边形每条边的法线方向即可**。而矩形的两组对边相互平行——Box A 只有两条正交局部轴 $(\mathbf{u}_A, \mathbf{v}_A)$，Box B 也只有两条正交局部轴 $(\mathbf{u}_B, \mathbf{v}_B)$。也就是说，**任意两个二维旋转矩形的碰撞检测，永远只需要检查 4 条候选单位轴！**

![二维有向矩形 4 轴 SAT 投影区间与最小穿透轴法线](images/svg/sat-box-box-contact.svg)

### 2. 有向矩形在任意单位轴 $\mathbf{L}$ 上的投影半径公式

设矩形 $X$ 的中心为 $\mathbf{p}_X$，半宽高为 $\mathbf{h}_X = (h_{X,x}, h_{X,y}) = \frac{1}{2}\mathbf{s}_X$，旋转后的局部单位右轴与上轴分别为：

$$
\mathbf{u}_X = (\cos\theta_X,\; \sin\theta_X), \qquad \mathbf{v}_X = (-\sin\theta_X,\; \cos\theta_X)
$$

矩形的四个顶点相对于中心 $\mathbf{p}_X$ 的偏移向量为 $\pm h_{X,x}\mathbf{u}_X \pm h_{X,y}\mathbf{v}_X$。把这四个偏移向量往任意单位候选轴 $\mathbf{L}$（$\|\mathbf{L}\| = 1$）上做点乘投影，要找最远端顶点的投影半宽 $r_X(\mathbf{L})$，显然就是让两项符号都取正：

$$
r_X(\mathbf{L}) = h_{X,x} |\mathbf{u}_X \cdot \mathbf{L}| + h_{X,y} |\mathbf{v}_X \cdot \mathbf{L}|
$$

看这个公式有多漂亮：
- 当测试轴恰好是矩形自己的局部横轴 $\mathbf{L} = \mathbf{u}_X$ 时，$\mathbf{u}_X \cdot \mathbf{u}_X = 1$，$\mathbf{v}_X \cdot \mathbf{u}_X = 0$，投影半径直接退化为它自己的半宽 $r_X(\mathbf{u}_X) = h_{X,x}$；
- 当两个矩形都没有旋转（$\theta_A = \theta_B = 0$）时，4 条轴两两重合为世界坐标轴 $X$ 和 $Y$，上述测试直接退化为最熟悉的 AABB 重叠公式 `(half_a + half_b) - (pos_b - pos_a).abs()`！

记中心连线向量 $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$。两矩形中心在轴 $\mathbf{L}$ 上的投影距离为 $|\mathbf{d} \cdot \mathbf{L}|$，因此该轴上的有符号重叠量（Overlap）为：

$$
\text{overlap}(\mathbf{L}) = r_A(\mathbf{L}) + r_B(\mathbf{L}) - |\mathbf{d} \cdot \mathbf{L}|
$$

依次把 $\mathbf{L} \in \{\mathbf{u}_A, \mathbf{v}_A, \mathbf{u}_B, \mathbf{v}_B\}$ 代入上式：
1. **提前退出（Early Out）**：一旦任意一条轴算出 $\text{overlap}(\mathbf{L}) \le 0$，立即返回 `None`——两箱未碰撞，后续轴和裁剪全免！
2. **锁定最小穿透轴**：若 4 条轴的 $\text{overlap}$ 全部大于 $0$，选出重叠量最小的那条轴作为碰撞法线基准 $\mathbf{L}_{\min}$，最小重叠量即为穿透深度 $d_{\min}$。（在 `bevy_newton` 中，我们给 Box B 的两条轴加了 `1e-5` 的极小一致性偏置 `bias`，防止两箱正面平叠、两条平行轴重叠量浮点完全相等时，参考面在相邻子步间来回跳变。）
3. **统一校准法线朝向（A $\to$ B）**：候选轴 $\mathbf{L}_{\min}$ 本身可能指向 A $\to$ B，也可能指向 B $\to$ A。只需检查它与中心连线 $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$ 的点乘符号：
   $$
   \mathbf{n} = \begin{cases} \mathbf{L}_{\min}, & \text{若 } \mathbf{d} \cdot \mathbf{L}_{\min} \ge 0 \\ -\mathbf{L}_{\min}, & \text{若 } \mathbf{d} \cdot \mathbf{L}_{\min} < 0 \end{cases}
   $$
   这样一步翻转，就能百分之百保证最终法线 $\mathbf{n}$ 从 Box A 指向 Box B。

---

## 接触点流形裁剪：Sutherland-Hodgman 参考面与入射边

光靠 SAT 拿到的只有法线 $\mathbf{n}$ 和最大穿透深度 $d_{\min}$。但在真实刚体物理中，我们还需要知道**碰撞究竟发生在箱体边缘的哪一个点（或哪两个点）**：
- 当一个斜着的木箱**棱角戳进**另一个木箱表面时，流形只有 **1 个接触点**（那个刺入最深的顶点），撞击偏离质心会产生使木箱翻转的力矩（第 05 章）；
- 当一个平放的木箱**底面平贴**在地板或下方木箱顶面时，接触区域是一整条共享线段。如果只取线段中点作为单个接触点，上方木箱就像顶在一根独脚钉上，稍微受一点扰动就会左右摇摆；只有裁剪出共享线段两端的 **2 个接触点**，平叠高塔才能像真实砖墙一样四平八稳！

```admonish info title="为什么 2D 要 2 个接触点、3D 要 4 个点？兼谈特征 ID 与联立块求解"
把一块平砖放在桌面上，如果求解器只生成底面正中央 **1 个接触点**，砖块就像踩在跷跷板支点上，左边稍微重一点就会往左歪，右边推回来又往右歪。在 2D 中，一条直线的两个端点就能完整撑起整段支撑底边，因此平面接触流形最多只需保留 **2 个接触点**。

推而广之，在 **3D 物理引擎（`PhysX`、`Bullet`、`Jolt`、`Rapier3D`）** 中，两个立方体平叠的接触面可能裁剪出多达 8 个顶点的多边形。为了兼顾稳定性与算力，3D 引擎会运行一步**流形约简（Manifold Reduction）**：保留刺入最深的那个点，再挑选能围出**最大四边形支撑面积**的其余 3 个顶点，把每个 3D 接触流形精简为黄金 **4 个接触点**！同时，`Box2D`、`Rapier` 与 `Jolt` 还会记录每个接触点是由哪条参考边与哪个入射顶点裁剪而来的（即第 03 章提到的 **Feature ID**）以匹配跨帧热启动冲量，并用我们将在第 05 章见到的 **$2\times 2$ 联立块求解器（Block Solver）** 同时解出左右两角的支撑力，彻底根除跷跷板式的左右微晃。
```

在原版教程第 5 篇里，Johan Helsing 为了省事直接引入了外部库 `parry2d` + `nalgebra` 来求接触点。而在 `bevy_newton` 中，我们用不到 90 行纯 `Vec2` 代码实现了经典的二维 **Sutherland-Hodgman 参考面/入射边裁剪（Reference / Incident Face Clipping）**，全程零外部几何依赖：

![参考面与入射边选择及 Sutherland-Hodgman 侧平面裁剪生成单点/双点流形](images/svg/sutherland-hodgman-clipping.svg)

整套裁剪算法分为清晰固定的四步：

1. **确定参考面（Reference Face）**：
   哪一个箱子贡献了刚才胜出的 SAT 最小穿透轴，哪一个箱子就是**参考箱（Reference Box）**，另一个就是**入射箱（Incident Box）**。在参考箱上选出外法线与推开方向一致的那条边作为参考面，记其外法线为 $\mathbf{n}_{\text{face}}$、面中心为 $\mathbf{c}_{\text{face}}$、沿边切向的单位向量为 $\mathbf{t}_{\text{side}}$、半边长为 $e_{\text{side}}$。
2. **寻找入射边（Incident Edge）**：
   在入射箱的四条边中，哪一条边是“迎头撞向”参考面的？答案是**外法线与 $\mathbf{n}_{\text{face}}$ 最接近反向平行（点乘最负）**的那条边！代码只需比较 $|\mathbf{u}_{\text{inc}} \cdot \mathbf{n}_{\text{face}}|$ 与 $|\mathbf{v}_{\text{inc}} \cdot \mathbf{n}_{\text{face}}|$ 哪个更大，再按点乘正负号取反，就能一步算出入射边的两个世界空间端点 $[\mathbf{v}_0, \mathbf{v}_1]$。
3. **两侧平面裁剪（Side-Plane Clipping）**：
   参考面左右两端各有一堵垂直于它的边界墙（即半空间约束 $\mathbf{p} \cdot \mathbf{t}_{\text{side}} \le \mathbf{p}_{\text{ref}} \cdot \mathbf{t}_{\text{side}} + e_{\text{side}}$ 与 $\mathbf{p} \cdot (-\mathbf{t}_{\text{side}}) \le \mathbf{p}_{\text{ref}} \cdot (-\mathbf{t}_{\text{side}}) + e_{\text{side}}$）。调用两次一维线段裁剪函数 `clip_segment_to_line`，把入射边超出参考面左右宽度的多余部分齐根切掉。
4. **正面深度过滤（Front-Plane Depth Filter）**：
   裁剪剩下的 2 个端点中，只有真正穿过了参考面正平面（即深度 $\text{depth} = (\mathbf{c}_{\text{face}} - \mathbf{v}) \cdot \mathbf{n}_{\text{face}} \ge 0$）的端点才是有效接触点！对于棱角刺入的情况，一个端点深度为正、另一个在参考面外侧（深度为负被剔除），自然留下 **1 个接触点**；对于平底叠放的情况，两个端点深度均为正，自然保留 **2 个接触点**！

用一张决策流程图把 `collide_box_box` 从输入到输出串起来：

```mermaid
flowchart TD
    subgraph SAT["阶段一：4 轴分离轴检测 (SAT 最小穿透轴)"]
        direction LR
        Axes["提取 4 条单位轴<br/>u_a, v_a, u_b, v_b"] --> Loop["逐轴计算重叠量<br/>r_A + r_B - |d·L|"]
        Loop -->|"任一 <= 0"| Miss["存在分离轴<br/>返回 None"]
        Loop -->|"全部 > 0"| Flip["取最小重叠轴<br/>校准法线 A -> B"]
    end
    subgraph Clip["阶段二：Sutherland-Hodgman 参考面与入射边裁剪"]
        direction LR
        RefInc["选定参考面与<br/>最反向平行入射边"] --> Side["两次侧平面裁剪<br/>±side_dir 边界"]
        Side --> Depth["正面深度过滤<br/>保留 depth >= 0"]
        Depth --> Out["ContactManifold<br/>1 或 2 个接触点"]
    end
    SAT --> Clip
```

打开 `src/collision.rs`，对照阅读这段干净利落的完整代码实现：

```rust
/// 将二维线段 `[v0, v1]` 针对半空间 `p · plane_normal <= max_offset` 进行裁剪。
fn clip_segment_to_line(
    segment: [Vec2; 2],
    plane_normal: Vec2,
    max_offset: f32,
) -> ([Vec2; 2], usize) {
    let mut out = [Vec2::ZERO; 2];
    let mut count = 0;

    let d0 = segment[0].dot(plane_normal) - max_offset;
    let d1 = segment[1].dot(plane_normal) - max_offset;

    if d0 <= 0.0 {
        out[count] = segment[0];
        count += 1;
    }
    if d1 <= 0.0 {
        out[count] = segment[1];
        count += 1;
    }

    if d0 * d1 < 0.0 && count < 2 {
        let t = d0 / (d0 - d1);
        out[count] = segment[0] + (segment[1] - segment[0]) * t;
        count += 1;
    }

    (out, count)
}

/// 基于 4 轴分离轴定理（SAT）与 Sutherland-Hodgman 参考面/入射边裁剪的有向矩形窄相碰撞检测（输出 1 或 2 个接触点）。
///
/// 返回的 `normal` 始终从刚体 A 指向刚体 B。
pub fn collide_box_box(
    pos_a: Vec2,
    rot_a: Rot,
    size_a: Vec2,
    pos_b: Vec2,
    rot_b: Rot,
    size_b: Vec2,
) -> Option<ContactManifold> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;

    let u_a = rot_a.rotate_vec(Vec2::X);
    let v_a = rot_a.rotate_vec(Vec2::Y);
    let u_b = rot_b.rotate_vec(Vec2::X);
    let v_b = rot_b.rotate_vec(Vec2::Y);

    let d = pos_b - pos_a;

    // 测试全部 4 条候选分离轴：矩形 A 的 2 条局部轴与矩形 B 的 2 条局部轴。
    let axes = [
        (u_a, true, 0usize),
        (v_a, true, 1usize),
        (u_b, false, 0usize),
        (v_b, false, 1usize),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;
    let mut ref_is_a = true;
    let mut best_local_idx = 0usize;

    for (axis, is_a, local_idx) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        if overlap <= 0.0 {
            return None;
        }

        // 微小的一致性偏置（`1e-5`），避免对称平面叠放时参考轴在相邻子步间来回跳变。
        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
            ref_is_a = is_a;
            best_local_idx = local_idx;
        }
    }

    // 统一校准法线方向，使其始终从刚体 A 指向刚体 B。
    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    // 选定参考箱的参考面与入射箱的入射边。
    let (ref_pos, ref_u, ref_v, ref_half, ref_outward_dir, inc_pos, inc_u, inc_v, inc_half) =
        if ref_is_a {
            (pos_a, u_a, v_a, half_a, normal, pos_b, u_b, v_b, half_b)
        } else {
            (pos_b, u_b, v_b, half_b, -normal, pos_a, u_a, v_a, half_a)
        };

    let (face_normal, face_center, side_dir, side_extent) = if best_local_idx == 0 {
        let sign = if ref_u.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_u * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.x, ref_v, ref_half.y)
    } else {
        let sign = if ref_v.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_v * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.y, ref_u, ref_half.x)
    };

    // 在入射箱上找出外法线与 `face_normal` 最接近反向平行的那条入射边。
    let du = inc_u.dot(face_normal);
    let dv = inc_v.dot(face_normal);
    let incident_edge = if du.abs() >= dv.abs() {
        let s = if du > 0.0 { -1.0 } else { 1.0 };
        let c = inc_pos + inc_u * (s * inc_half.x);
        [c - inc_v * inc_half.y, c + inc_v * inc_half.y]
    } else {
        let s = if dv > 0.0 { -1.0 } else { 1.0 };
        let c = inc_pos + inc_v * (s * inc_half.y);
        [c - inc_u * inc_half.x, c + inc_u * inc_half.x]
    };

    // 用参考面左右两侧边界平面裁剪入射边。
    let max_pos_side = ref_pos.dot(side_dir) + side_extent;
    let (clipped1, count1) = clip_segment_to_line(incident_edge, side_dir, max_pos_side);
    if count1 < 2 {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        return Some(ContactManifold {
            normal,
            points: vec![ContactPoint {
                point: fallback_pt,
                r_a: fallback_pt - pos_a,
                r_b: fallback_pt - pos_b,
                penetration: min_overlap,
            }],
        });
    }

    let max_neg_side = ref_pos.dot(-side_dir) + side_extent;
    let (clipped2, count2) = clip_segment_to_line(clipped1, -side_dir, max_neg_side);

    let front_offset = face_center.dot(face_normal);
    let mut points = Vec::with_capacity(2);
    for v in clipped2.iter().take(count2) {
        let depth = front_offset - v.dot(face_normal);
        if depth >= -1e-6 {
            let clamped_depth = depth.max(0.0);
            let contact_pt = *v + face_normal * (0.5 * clamped_depth);
            points.push(ContactPoint {
                point: contact_pt,
                r_a: contact_pt - pos_a,
                r_b: contact_pt - pos_b,
                penetration: if clamped_depth > 0.0 { clamped_depth } else { min_overlap },
            });
        }
    }
    // ...
    Some(ContactManifold { normal, points })
}
```

---

## 数值算例：手算两块重叠旋转矩形的 4 轴 SAT、边裁剪与位置修正

我们选一组带真实旋转角度的具体坐标（利用经典的 $3:4:5$ 直角三角形旋转角 $\cos\theta = 0.8,\; \sin\theta = 0.6$，每一个点乘与裁剪插值都是**精确有限小数**，没有任何根号近似！），完整走一遍 `collide_box_box` 与平移位置求解。

### 场景给定参数

- **Box A（水平重木箱）**：
  - 中心 $\mathbf{p}_A = (0.00, 0.00)\,\text{m}$，尺寸 $\mathbf{s}_A = (2.00, 1.00)\,\text{m} \implies$ 半尺寸 $\mathbf{h}_A = (1.00, 0.50)\,\text{m}$；
  - 旋转角 $\theta_A = 0^\circ \implies \mathbf{u}_A = (1.0, 0.0),\; \mathbf{v}_A = (0.0, 1.0)$；
  - 质量 $m_A = 3.0\,\text{kg} \implies$ 逆质量 $w_A = \frac{1}{3}\,\text{kg}^{-1}$。
- **Box B（倾斜轻木箱）**：
  - 中心 $\mathbf{p}_B = (1.50, 0.30)\,\text{m}$，尺寸 $\mathbf{s}_B = (1.60, 1.00)\,\text{m} \implies$ 半尺寸 $\mathbf{h}_B = (0.80, 0.50)\,\text{m}$；
  - 旋转角满足 $\cos\theta_B = 0.8,\; \sin\theta_B = 0.6$（$\theta_B \approx 36.87^\circ$）$\implies \mathbf{u}_B = (0.8, 0.6),\; \mathbf{v}_B = (-0.6, 0.8)$；
  - 质量 $m_B = 1.0\,\text{kg} \implies$ 逆质量 $w_B = 1.0\,\text{kg}^{-1}$。
- **中心连线**：$\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A = (1.50, 0.30)\,\text{m}$。

---

### 第 1 步：依次投影全部 4 条候选分离轴

1. **轴 1：$\mathbf{L}_1 = \mathbf{u}_A = (1.0, 0.0)$**
   - $r_A = 1.00 \times 1 + 0.50 \times 0 = 1.00\,\text{m}$
   - $r_B = 0.80 \times |0.8| + 0.50 \times |-0.6| = 0.64 + 0.30 = 0.94\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_A| = |1.50| = 1.50\,\text{m}$
   - $\text{overlap}(\mathbf{u}_A) = (1.00 + 0.94) - 1.50 = \mathbf{0.44\,\text{m}} > 0$
2. **轴 2：$\mathbf{L}_2 = \mathbf{v}_A = (0.0, 1.0)$**
   - $r_A = 0.50\,\text{m}$
   - $r_B = 0.80 \times |0.6| + 0.50 \times |0.8| = 0.48 + 0.40 = 0.88\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{v}_A| = |0.30| = 0.30\,\text{m}$
   - $\text{overlap}(\mathbf{v}_A) = (0.50 + 0.88) - 0.30 = \mathbf{1.08\,\text{m}} > 0$
3. **轴 3：$\mathbf{L}_3 = \mathbf{u}_B = (0.8, 0.6)$**
   - $r_A = 1.00 \times |0.8| + 0.50 \times |0.6| = 0.80 + 0.30 = 1.10\,\text{m}$
   - $r_B = 0.80\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_B| = |1.50 \times 0.8 + 0.30 \times 0.6| = |1.20 + 0.18| = 1.38\,\text{m}$
   - $\text{overlap}(\mathbf{u}_B) = (1.10 + 0.80) - 1.38 = \mathbf{0.52\,\text{m}} > 0$
4. **轴 4：$\mathbf{L}_4 = \mathbf{v}_B = (-0.6, 0.8)$**
   - $r_A = 1.00 \times |-0.6| + 0.50 \times |0.8| = 0.60 + 0.40 = 1.00\,\text{m}$
   - $r_B = 0.50\,\text{m}$
   - 注意点乘原始符号：$\mathbf{d} \cdot \mathbf{v}_B = 1.50 \times (-0.6) + 0.30 \times 0.8 = -0.90 + 0.24 = \mathbf{-0.66}$（负号说明 $\mathbf{v}_B$ 指向了 B $\to$ A！取绝对值 $|\mathbf{d} \cdot \mathbf{v}_B| = 0.66\,\text{m}$）
   - $\text{overlap}(\mathbf{v}_B) = (1.00 + 0.50) - 0.66 = \mathbf{0.84\,\text{m}} > 0$

汇总四轴竞选表：

| 候选分离轴 $\mathbf{L}$ | $r_A(\mathbf{L})$ | $r_B(\mathbf{L})$ | $|\mathbf{d} \cdot \mathbf{L}|$ | 重叠量 $\text{overlap}$ | 结论 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **$\mathbf{u}_A = (1.0, 0.0)$** | $1.00\,\text{m}$ | $0.94\,\text{m}$ | $1.50\,\text{m}$ | **$0.44\,\text{m}$** | **最小正重叠（胜出！）** |
| $\mathbf{v}_A = (0.0, 1.0)$ | $0.50\,\text{m}$ | $0.88\,\text{m}$ | $0.30\,\text{m}$ | $1.08\,\text{m}$ | 重叠更深 |
| $\mathbf{u}_B = (0.8, 0.6)$ | $1.10\,\text{m}$ | $0.80\,\text{m}$ | $1.38\,\text{m}$ | $0.52\,\text{m}$ | 次小（差 $0.08\,\text{m}$） |
| $\mathbf{v}_B = (-0.6, 0.8)$ | $1.00\,\text{m}$ | $0.50\,\text{m}$ | $0.66\,\text{m}$ | $0.84\,\text{m}$ | 重叠更深（若胜出需翻转为 $(0.6, -0.8)$） |

### 第 2 步：确定碰撞法线与参考面 / 入射边裁剪

- **最小穿透深度与法线校准**：胜出轴为 $\mathbf{u}_A = (1.0, 0.0)$，$d_{\min} = 0.44\,\text{m}$。检验 $\mathbf{d} \cdot \mathbf{u}_A = +1.50 > 0$，无需翻转，故接触法线 $\mathbf{n} = (+1.0, 0.0)$（从 A 指向 B）。
- **参考面（Box A 右侧面）**：外法线 $\mathbf{n}_{\text{face}} = (1, 0)$，面中心 $\mathbf{c}_{\text{face}} = (1.00, 0.00)$，侧切向 $\mathbf{t}_{\text{side}} = (0, 1)$，上下边界为 $y \in [-0.50, +0.50]$。
- **入射边（Box B 最朝左的那条边）**：
  计算 $\mathbf{u}_B \cdot \mathbf{n}_{\text{face}} = 0.80$，$\mathbf{v}_B \cdot \mathbf{n}_{\text{face}} = -0.60$。因 $|0.80| \ge |-0.60|$ 且 $0.80 > 0$，取 $-\mathbf{u}_B$ 侧边！
  该边中心为 $\mathbf{p}_B - 0.80\mathbf{u}_B = (1.50, 0.30) - (0.64, 0.48) = (0.86, -0.18)$，沿 $\pm 0.50\mathbf{v}_B = \pm(-0.30, 0.40)$ 展开得到两个世界端点：
  $$
  \mathbf{v}_0 = (1.16, -0.58), \qquad \mathbf{v}_1 = (0.56, 0.22)
  $$
- **两次侧平面裁剪**：
  1. 上边界 $y \le +0.50$：$-0.58$ 与 $0.22$ 均满足，完整保留 $[\mathbf{v}_0, \mathbf{v}_1]$；
  2. 下边界 $y \ge -0.50$（即 $-y \le 0.50$）：$\mathbf{v}_0$ 的 $d_0 = 0.58 - 0.50 = +0.08 > 0$（越界），$\mathbf{v}_1$ 的 $d_1 = -0.22 - 0.50 = -0.72 \le 0$（界内）。线性插值系数：
     $$t = \frac{d_0}{d_0 - d_1} = \frac{0.08}{0.08 - (-0.72)} = \frac{0.08}{0.80} = 0.10$$
     切出下边界交点 $\mathbf{v}_0' = (1.16, -0.58) + 0.10 \times (-0.60, 0.80) = \mathbf{(1.10, -0.50)}$！
- **正面深度过滤（$x \le 1.00$）**：
  - 顶点 $\mathbf{v}_1 = (0.56, 0.22)$：刺入深度 $\text{depth} = 1.00 - 0.56 = \mathbf{+0.44\,\text{m}} \ge 0$ —— **保留**！正是 Box B 左上角顶点刺穿 Box A 右侧面 $0.44\,\text{m}$，接触点取穿透中点 $\mathbf{c} = (0.56 + 0.22,\; 0.22) = \mathbf{(0.78, 0.22)\,\text{m}}$；
  - 交点 $\mathbf{v}_0' = (1.10, -0.50)$：深度 $\text{depth} = 1.00 - 1.10 = -0.10\,\text{m} < 0$（尚在 Box A 右侧面外部）—— **剔除**！

### 第 3 步：纯平动位置修正验证（忽略旋转时）

若仅做平动投影（对应本章无角速度旋转锁死情形，$I^{-1} = 0$），总逆质量 $w_A + w_B = \frac{1}{3} + 1 = \frac{4}{3}\,\text{kg}^{-1}$，质量分配权重分别为 $\frac{w_A}{w_A + w_B} = 0.25$ 与 $\frac{w_B}{w_A + w_B} = 0.75$：

$$
\begin{aligned}
\Delta \mathbf{p}_A &= -0.25 \times 0.44 \times (1.0, 0.0) = \mathbf{(-0.11, 0.00)\,\text{m}} \\
\Delta \mathbf{p}_B &= +0.75 \times 0.44 \times (1.0, 0.0) = \mathbf{(+0.33, 0.00)\,\text{m}}
\end{aligned}
$$

几何验算：修正后 Box A 的右侧面从 $x = 1.00$ 左移到 $x = 0.89\,\text{m}$；Box B 最靠左的刺入顶点从 $x = 0.56$ 右移到 $0.56 + 0.33 = \mathbf{0.89\,\text{m}}$——两箱恰好严丝合缝贴在 $x = 0.89\,\text{m}$ 平面上，重叠清零！

---

## 运行示例：`part4_dynamic_boxes` 混合倾泻与遗留悬念

运行本章配套的动态木箱与弹珠混合倾泻示例 `examples/part4_dynamic_boxes.rs`：

```bash
cargo run --example part4_dynamic_boxes
```

每隔 $0.14\,\text{s}$，生成器在漏斗上方交替抛下圆球（`ParticleBundle`）与方形木箱（`DynamicBoxBundle`），它们撞上两块 $\pm 18^\circ$ 倾斜的静态导流板后汇入底部水槽，同时触发 `Circle-Circle`、`Circle-Box` 与 `Box-Box` 三路窄相碰撞：

```rust
    if spawner.count.is_multiple_of(2) {
        commands.spawn((
            Mesh2d(spawner.box_mesh.clone()),
            MeshMaterial2d(spawner.box_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            DynamicBoxBundle {
                collider: BoxCollider::new(0.65, 0.65),
                restitution: Restitution(0.2),
                friction: Friction::coefficient(0.45),
                ..DynamicBoxBundle::new_with_pos_and_vel(pos, vel)
            },
        ));
    } else {
        commands.spawn((
            Mesh2d(spawner.ball_mesh.clone()),
            MeshMaterial2d(spawner.ball_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            ParticleBundle {
                collider: CircleCollider::new(0.32),
                restitution: Restitution(0.4),
                friction: Friction::coefficient(0.3),
                ..ParticleBundle::new_with_pos_and_vel(pos, vel)
            },
        ));
    }
```

````admonish tip title="观察一个耐人寻味的现象：如果锁死转动惯量，木箱为什么像冰球砖块？"
在 `part4_dynamic_boxes.rs` 中，因为 `DynamicBoxBundle::default()` 已经接入了完整的引擎转动惯量，你会看到木箱砸中斜面边缘后自然翻滚。
如果你想亲眼看看 Johan Helsing 原版第 4 篇结尾那个滑稽的“幽灵悬空砖块”现象，只需在上面的 `DynamicBoxBundle` 里加一行：
```rust
inertia: MomentOfInertia::LOCKED,
```
再次运行！你会发现所有木箱无论怎么撞击斜坡，都死死保持水平朝向平移滑行——甚至当上方木箱超过四分之三的身体已经悬空探出下方木箱边缘时，它依然像被隐形胶水端平的冰球砖块一样悬在半空，绝不低头翻倒！这正是缺少**力矩与角动量**的直观铁证。
````

---

## 动手实验

1. **体验“无旋转冰球砖块”与正常翻滚的戏剧性反差**：
   按上方提示在 `examples/part4_dynamic_boxes.rs` 的 `DynamicBoxBundle` 中临时加入 `inertia: MomentOfInertia::LOCKED`，观察木箱在 $\pm 18^\circ$ 斜坡上僵硬平移与悬空不倒的违和感；再删掉该行恢复转动，对比接触点力臂给画面注入的生命力。
2. **极端长条木板混战测试**：
   把 `box_mesh` 和 `BoxCollider::new(0.65, 0.65)` 改成细长木条 `1.60 x 0.25`，观察细长矩形在狭窄漏斗口处发生交叉架桥（Jamming / Arching）的真实颗粒物理现象，验证 4 轴 SAT + 双接触点裁剪在高长宽比下的几何稳健性。
3. **验证 SAT 法线符号翻转的重要性**：
   阅读 `src/collision.rs` 中 `collide_box_box` 校准法线方向的那句 `if d.dot(normal) < 0.0 { normal = -normal; }`。试着在脑海中（或在单元测试里）把它注释掉，推演当 Box B 位于 Box A **左侧**（$\mathbf{p}_B = (-1.5, 0.0)$，$\mathbf{d} \cdot \mathbf{u}_A = -1.5 < 0$）时，未翻转的 $\mathbf{n} = (+1, 0)$ 会如何把左边的 Box B 往右推、把右边的 Box A 往左推，让两箱在一帧之内互相吞噬！

碰撞几何的拼图已经全部严丝合缝，刚才 `ContactPoint` 里精心算出来的那对力臂向量 `r_a` 和 `r_b` 也已经就位。下一章，我们正式放开二维刚体的第三个自由度——推导**二维旋转动力学、单位圆旋子 `Rot { cos, sin }`、广义逆质量与现代 Bevy 刚体构造器**！
