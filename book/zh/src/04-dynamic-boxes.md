# 动态矩形与分离轴定理（SAT）

<!-- toc -->

翻回上一章 `solve_positions` 的末尾，我们在碰撞形状匹配的最后一行留下了一个显眼的占位分支：`_ => None // 箱—箱（Box-Box）留待下一章用 SAT 补齐！`。在前三章里，`BoxCollider` 只挂在固定不动的地板与挡板（`StaticBody`）身上；一旦我们摘掉 `StaticBody` 标签、生成受重力下落的**动态木箱（Dynamic Boxes）**，两个问题立刻迎面撞来：第一，木箱一碰到静态地板或其他木箱就会触发 `_ => None` 直接穿模坠入深渊；第二，如果沿用“一种配对写一套系统”的笨办法，你就得把 `球—球`、`球—静态箱`、`球—动态箱`、`箱—静态箱`、`箱—动态箱` 拆成十几个重复系统，代码瞬间炸成一团面条。

![动态木箱与圆球混合倾泻：空中碰撞、斜面滑落与棱角火花](images/ch04-dynamic-boxes.png)

### 本章手敲路线图

本章我们继续在上一章 12 子步引擎的基础上迭代演进，集中全部精力攻克**统一形状分发**与**二维矩形碰撞几何**（暂不引入旋转力矩与角速度，先把纯平动下的箱体窄相彻底打穿）：

1. **第 1 步：统一形状分发与 `DynamicBoxBundle`**——用 `Collider` 枚举把所有形状组合收拢进单一入口 `collide_shapes`，逐行拆解 `(Box, Circle)` 颠倒参数时的法线取反铁律。
2. **第 2 步：手敲第 1 版矩形窄相（4 轴分离轴定理 SAT）**——从手电筒照影子的直觉推导出有向矩形投影半径公式，写出 35 行 4 轴 SAT 检测，让动态木箱第一次稳稳落在地板上并相互弹开。
3. **第 3 步：迭代升级为接触点流形（Sutherland-Hodgman 边裁剪）**——发现“只有推出方向、不知道撞在哪个点”的局限，先单独写通 22 行线段半空间裁剪器 `clip_segment_to_line`，再拼上参考面/入射边裁剪，输出精确的单点或双点 `ContactManifold`，并在货架边缘亲眼目睹悬空不倒的“冰球砖块”奇观。
4. **第 4 步：手算 $3:4:5$ 旋转矩形真账与工业界视野**——逐项手算两块重叠矩形的 4 轴投影、边裁剪插值与位置修正，再延伸探讨主流引擎如何处理凹形状（组合碰撞体、[`V-HACD`](https://github.com/kmammou/v-hacd)）以及 **SAT 与 GJK + EPA（闵可夫斯基差）** 的分工。

---

## 第 1 步：统一碰撞体分发与 `DynamicBoxBundle`

先观察一个关键事实：无论相撞的是两颗圆球、圆球与木箱，还是两只木箱，**一旦几何检测交出了单位法线 `normal`（从 A 指向 B）和穿透深度 `depth`，后面的逆质量位置推开代码一模一样**！随形状变化的只有“窄相几何计算”这一小步。

### 1. 手敲统一枚举 `Collider` 与 `DynamicBoxBundle`

为了让实体既能继续挂载第 01、02 章直观的 `CircleCollider` / `BoxCollider`，也能直接挂载统一的 `Collider` 枚举，我们在组件模块里新增 `Collider::resolve` 归一辅助函数，并仿照 `ParticleBundle` 添上动态木箱包 `DynamicBoxBundle`：

```rust
/// 统一碰撞体枚举：既可直接作为组件挂载，也可由 CircleCollider / BoxCollider 自动归一转换。
#[derive(Component, Debug, Clone, Copy, PartialEq)]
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

/// 动态木箱标记与组件包（注意：本章暂不引入旋转组件，木箱只有 (x, y) 两个平动自由度！）。
#[derive(Component, Debug, Default, Clone, Copy)]
pub struct DynamicBody;

#[derive(Bundle, Debug, Default, Clone)]
pub struct DynamicBoxBundle {
    pub marker: DynamicBody,
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub mass: Mass,
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub aabb: Aabb,
}

impl DynamicBoxBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            // 延续第 03 章子步铁律：按单子步步长 DEFAULT_SUB_DT 回推 PrevPos！
            prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..Default::default()
        }
    }
}
```

别忘了同步把上一章 `update_aabbs` 和 `collect_collision_pairs` 里的形状判断换成 `Collider::resolve(col, circle, rbox)`，这样直接挂载 `Collider::Box { size }` 的实体也能自动生成包围盒。

### 2. 第 1 版统一分发入口 `collide_shapes_v1` 与法线符号铁律

先把所有形状两两配对收拢到一个纯几何函数 `collide_shapes` 里。在第一版中，我们让它继续返回最朴素的 `Option<(Vec2, f32)>`（单位法线 `normal` 与穿透深度 `depth`）：

```rust
/// 第 1 版统一窄相分发：返回的法线 `normal` 永远严格从刚体 A 指向刚体 B！
pub fn collide_shapes(
    pos_a: Vec2,
    shape_a: Collider,
    pos_b: Vec2,
    shape_b: Collider,
) -> Option<(Vec2, f32)> {
    match (shape_a, shape_b) {
        (Collider::Circle { radius: rad_a }, Collider::Circle { radius: rad_b }) => {
            collide_circle_circle(pos_a, rad_a, pos_b, rad_b)
        }
        (Collider::Circle { radius }, Collider::Box { size }) => {
            collide_circle_aabb(pos_a, radius, pos_b, size)
        }
        (Collider::Box { size }, Collider::Circle { radius }) => {
            // <-- 关键细节：颠倒实参顺序复用 collide_circle_aabb，必须把返回的法线取反！
            let (normal_b_to_a, depth) = collide_circle_aabb(pos_b, radius, pos_a, size)?;
            Some((-normal_b_to_a, depth))
        }
        (Collider::Box { size: size_a }, Collider::Box { size: size_b }) => {
            // <-- 新增：马上在第 2 步手敲实现的 4 轴 SAT 矩形碰撞！
            collide_box_box(
                pos_a, Vec2::X, Vec2::Y, size_a,
                pos_b, Vec2::X, Vec2::Y, size_b,
            )
        }
    }
}
```

```admonish warning title="物理引擎头号隐形杀手：复用函数时忘了翻转法线方向"
死死盯住上面 `(Collider::Box, Collider::Circle)` 分支里的 `-normal_b_to_a`！
`collide_circle_aabb(circle_pos, radius, box_pos, size)` 默认把第 1 个参数（圆）当作 A、第 2 个参数（箱）当作 B。当实体 A 是木箱、实体 B 是圆球时，我们把 `(pos_b, ..., pos_a, ...)` 颠倒传进去，算出来的法线指向的是 **“圆 B $\to$ 箱 A”**！
在 `solve_positions` 中，我们固定写的是 `a.pos -= w_a * impulse; b.pos += w_b * impulse;`。如果漏掉那个负号 `-normal_b_to_a`，求解器就会在 12 个子步里把重叠的木箱和圆球**往彼此肚子里狠狠吸进去**，一帧之内炸出每秒几百米的伪速度！
**全局铁律：`normal` 永远严格从 `entity_a` 指向 `entity_b`。**
```

注意看最后一个分支：虽然当前木箱在世界里还是正放的（局部横轴 `Vec2::X`、纵轴 `Vec2::Y`），但我们特意让 `collide_box_box` 直接接收任意两组正交单位局部轴 `(u_a, v_a)` 与 `(u_b, v_b)`。这样我们现在一次性写好的 4 轴 SAT 几何内核，到了下一章接入任意旋转角时**一行算法都不用重写**！

---

## 第 2 步：手敲第 1 版 `collide_box_box`——4 轴分离轴定理（SAT）

现在来填平最核心的空白：给定两个中心位于 $\mathbf{p}_A, \mathbf{p}_B$、局部正交单位轴分别为 $(\mathbf{u}_A, \mathbf{v}_A)$ 与 $(\mathbf{u}_B, \mathbf{v}_B)$、宽高为 $\mathbf{s}_A, \mathbf{s}_B$ 的二维矩形，怎么用几十行向量点乘判断它们是否相交，并找出把它们分开的最短推出向量？

### 1. 凸形状与手电筒照影子的物理直觉

为什么矩形和圆这么好算？因为它们都是**凸形状（Convex Shape）**：拿一根橡皮筋套在矩形最外圈，橡皮筋会严丝合缝贴住四条边，没有任何向内凹陷的缺口（反过来，像俄罗斯方块里的 `L` 形或 `U` 形磁铁那样有内陷缺口的就叫**凹形状**）。

两个凸多边形在任意方向上投出的影子，永远是一条**完整连续的线段区间**。想象你在暗室里拿一盏平行光手电筒，绕着两块悬浮的矩形木板往墙上照影子：
- **只要你能找到哪怕一个角度，让墙上的两道影子之间露出一丝光缝（两个区间不重叠）**，这两块木板就绝对没有碰上！这面接影子的墙面方向，就叫一条**分离轴（Separating Axis）**。
- **反过来，如果在所有候选方向上两道影子全都互相重叠**，凸集分离定理保证两块木板必定相交；而且**影子重叠量最小的那条轴**，正是把两块木板推开所需移动距离最短的方向！

平面上有无穷多个方向，难道要转 $360^\circ$ 挨个试吗？不用！凸多边形几何给出了一条极简定理：**只需测试两个多边形所有边的法线方向**。矩形有四条边，但两组对边两两平行——Box A 只有两条正交轴 $(\mathbf{u}_A, \mathbf{v}_A)$，Box B 也只有两条正交轴 $(\mathbf{u}_B, \mathbf{v}_B)$。**任意两个二维旋转矩形相撞，永远只需检查这 4 条单位轴！**

![二维有向矩形 4 轴 SAT 投影区间与最小穿透轴法线](images/svg/sat-box-box-contact.svg)

### 2. 三行式子推导出任意轴上的影子重叠量

设矩形 $X$ 的半宽、半高为 $\mathbf{h}_X = (h_{X,x}, h_{X,y}) = \frac{1}{2}\mathbf{s}_X$。它的四个角点相对于中心 $\mathbf{p}_X$ 的偏移向量是 $\pm h_{X,x}\mathbf{u}_X \pm h_{X,y}\mathbf{v}_X$。

把这四个角点往任意单位候选轴 $\mathbf{L}$（$\|\mathbf{L}\| = 1$）上做点乘投影，哪个角点伸得最远？当然是两项都取正号的时候！因此矩形 $X$ 在轴 $\mathbf{L}$ 上的**投影半宽**（影子半径）为：

$$
r_X(\mathbf{L}) = h_{X,x} |\mathbf{u}_X \cdot \mathbf{L}| + h_{X,y} |\mathbf{v}_X \cdot \mathbf{L}|
$$

用两个特例一眼就能验出这个式子对不对：
- 当候选轴恰好是矩形自己的横轴 $\mathbf{L} = \mathbf{u}_X$ 时，$|\mathbf{u}_X \cdot \mathbf{u}_X| = 1$，$|\mathbf{v}_X \cdot \mathbf{u}_X| = 0$，影子半径直接等于半宽 $h_{X,x}$；
- 当两只木箱都没旋转（$\mathbf{u} = (1,0),\; \mathbf{v} = (0,1)$）时，4 条轴退化成世界 $X$ 轴和 $Y$ 轴，投影测试直接退化为我们最熟悉的 AABB 重叠判断！

记中心连线 $\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$。两箱中心在轴 $\mathbf{L}$ 上的投影距离为 $|\mathbf{d} \cdot \mathbf{L}|$，两道影子的有符号重叠量就是“两半径之和减去中心距”：

$$
\text{overlap}(\mathbf{L}) = r_A(\mathbf{L}) + r_B(\mathbf{L}) - |\mathbf{d} \cdot \mathbf{L}|
$$

### 3. 手敲并逐行拆解第 1 版 `collide_box_box`（仅 4 轴 SAT）

把上面两条公式直接敲进碰撞模块：

```rust
/// 第 1 版有向矩形窄相碰撞：仅运行 4 轴 SAT，返回 `(normal, min_overlap)`。
pub fn collide_box_box(
    pos_a: Vec2,
    u_a: Vec2,
    v_a: Vec2,
    size_a: Vec2,
    pos_b: Vec2,
    u_b: Vec2,
    v_b: Vec2,
    size_b: Vec2,
) -> Option<(Vec2, f32)> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;
    let d = pos_b - pos_a;

    // 4 条候选分离轴：(单位轴向量, 是否属于刚体 A)
    let axes = [
        (u_a, true),
        (v_a, true),
        (u_b, false),
        (v_b, false),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;

    for (axis, is_a) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        // 只要任意一条轴上露出缝隙（overlap <= 0），两矩形必定不相交，立刻退出！
        if overlap <= 0.0 {
            return None;
        }

        // 一致性偏置（1e-5）：对称平叠时优先保持刚体 A 的轴胜出，防止相邻子步来回跳变
        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
        }
    }

    // 校准法线方向：确保 normal 严格从刚体 A 指向刚体 B
    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    Some((normal, min_overlap))
}
```

这段 35 行代码里有**三处关键细节**决定了求解器稳不稳，我们逐行掰开看：

1. **为什么 `if overlap <= 0.0 { return None; }` 能直接提前返回？**
   在宽相包围盒重叠但窄相未碰上的斜向擦肩场景里，往往测第 1 或第 2 条轴就会发现 `overlap <= 0.0`，函数当场短路返回 `None`，连剩下两条轴的点乘都省了。
2. **那行 `let bias = if is_a { 0.0 } else { 1e-5 };` 是防什么 Bug 的？**
   想一想两只正放的木箱上下平叠时：`v_a = (0, 1)` 和 `v_b = (0, 1)` 是完全平行的同一条竖轴，算出来的 `overlap` 在数学上严格相等！但在浮点数里，受微小舍入误差影响，可能第 1 子步 `v_b` 比 `v_a` 小 `1e-7`，第 2 子步又反过来 `v_a` 比 `v_b` 小 `1e-7`。给 B 的轴设一道 `1e-5`（十微米）的门槛——“除非 B 的轴明显比 A 浅 `1e-5` 以上，否则一律让 A 胜出”——能让紧贴叠放的参考轴死死锁住不抖动，这也是第 3 步选参考面时不跳变的关键伏笔。
3. **末尾为什么要做 `if d.dot(normal) < 0.0 { normal = -normal; }`？**
   局部轴 `u_a = (1, 0)` 永远朝右。当 Box B 从右边撞 Box A 时，$\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A$ 朝右（`d.dot(normal) > 0`），`normal = (+1, 0)` 恰好是 A $\to$ B；**可一旦 Box B 从左边撞过来**，$\mathbf{d}$ 朝左（`d.dot(normal) < 0`），此时如果不把 `normal` 翻成 `(-1, 0)`，两只箱子就会像上一节警告的那样瞬间互相吞噬！

现在把 `collide_shapes` 接进 `solve_positions`，生成几只 `DynamicBoxBundle` 扔到静态地板上运行——**成了！动态木箱稳稳砸在地板上弹跳堆叠，和圆球撞成一片，再也不会穿模掉出屏幕！**

### 4. 发现第 1 版的局限：只知道“往哪推”，不知道“撞在哪”

既然木箱已经能撞了，为什么我们还要继续往下迭代第 2 版？

仔细看第 1 版 `collide_box_box` 的返回值 `(normal, min_overlap)`：它只告诉了我们“沿什么方向推开多远”，却**完全丢掉了碰撞发生在箱体边缘哪个点的位置信息**！
- 当一只斜着的木箱**尖角戳进**另一只木箱侧面时，接触其实只发生在**那 1 个刺入顶点**上；偏离质心的撞击点正是下一章产生旋转力矩的支点——没有接触点坐标，木箱永远不知道该顺时针转还是逆时针转！
- 当一只平放的木箱**平底叠在**另一只木箱顶面时，接触是一整条共享底边线段，应该由线段左右两端的 **2 个接触角点**共同撑住。如果只拿中心单点硬撑，一旦下一章开启旋转，平放的木箱就会像踩在针尖上的盘子一样左右摇晃！

趁热打铁，我们立刻把窄相输出从 `(Vec2, f32)` 升级为携带 1 或 2 个精确接触点的接触流形 **`ContactManifold`**！

---

## 第 3 步：迭代升级为接触流形——手敲 Sutherland-Hodgman 边裁剪

先把升级后的窄相输出结构敲进碰撞模块（遵循知识屏蔽原则，这里只存当前真正用到的世界接触点 `point` 与该点穿透深度 `penetration`，绝不提前塞入下一章才登场的力臂字段）：

```rust
/// 接触流形上的单个接触点（第 1 版：仅包含世界坐标与法向穿透深度）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoint {
    pub point: Vec2,
    pub penetration: f32,
}

/// 刚体 A 与刚体 B 之间的窄相接触流形（`normal` 严格从 A 指向 B，含 1 或 2 个接触点）。
#[derive(Debug, Clone, PartialEq)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}

impl ContactManifold {
    /// 取出穿透最深的接触点（供本章纯平动位置求解一步消除最大重叠）。
    #[inline]
    pub fn deepest(&self) -> ContactPoint {
        self.points
            .iter()
            .copied()
            .max_by(|a, b| a.penetration.total_cmp(&b.penetration))
            .expect("ContactManifold 至少包含一个接触点")
    }
}
```

把 `collide_circle_circle` 与 `collide_circle_aabb` 的返回值顺手包进 `ContactManifold` 非常轻松（圆与圆接触点在两球表面穿透中点 `pos_a + n * (radius_a - 0.5 * depth)`；圆与矩形接触点在箱体表面最近点往外半个穿透处 `box_surface_point + normal * (0.5 * penetration)`）。真正的重头戏是：**怎么用纯 `Vec2` 向量运算求出两只矩形相交的那 1 个或 2 个接触点？**

工业界标准答案是经典的二维 **Sutherland-Hodgman 参考面/入射边裁剪（Reference / Incident Face Clipping）**。我们不要一口气吞下一百行代码，把它拆成 **3a（22 行线段裁剪小工具）** 和 **3b（参考面与入射边装配）** 两小步手敲。

![参考面与入射边选择及 Sutherland-Hodgman 侧平面裁剪生成单点/双点流形](images/svg/sutherland-hodgman-clipping.svg)

### 第 3a 小步：手敲并逐行推演 22 行线段裁剪器 `clip_segment_to_line`

想象桌面上画了一条竖直边界线 $x \le 1.0$（写成通用向量半空间就是：**所有满足 $\mathbf{p} \cdot \mathbf{n}_{\text{plane}} \le \text{max\_offset}$ 的点 $\mathbf{p}$ 都在界内**，大于 $\text{max\_offset}$ 的点都在界外）。现在给你一条由两个端点 `segment = [v0, v1]` 组成的线段，怎么把伸出界外的那截齐根切掉？

先写下这 22 行纯几何小函数，再逐行验算：

```rust
/// 将二维线段 `[v0, v1]` 针对半空间 `p · plane_normal <= max_offset` 进行裁剪，
/// 返回保留下来的端点数组（最多 2 个点）以及有效点数 `count`（0、1 或 2）。
fn clip_segment_to_line(
    segment: [Vec2; 2],
    plane_normal: Vec2,
    max_offset: f32,
) -> ([Vec2; 2], usize) {
    let mut out = [Vec2::ZERO; 2];
    let mut count = 0;

    // 1. 计算两个端点到边界直线的有符号距离（<= 0 代表在界内，> 0 代表越界）
    let d0 = segment[0].dot(plane_normal) - max_offset;
    let d1 = segment[1].dot(plane_normal) - max_offset;

    // 2. 任何原本就在界内（含恰好压在边界线上）的端点，直接保留
    if d0 <= 0.0 {
        out[count] = segment[0];
        count += 1;
    }
    if d1 <= 0.0 {
        out[count] = segment[1];
        count += 1;
    }

    // 3. 若一端在界内、另一端在界外（d0 与 d1 异号），用相似三角形线性插值切出精确交点！
    if d0 * d1 < 0.0 && count < 2 {
        let t = d0 / (d0 - d1);
        out[count] = segment[0] + (segment[1] - segment[0]) * t;
        count += 1;
    }

    (out, count)
}
```

看清里面最精妙的两行数学：
- **为什么 `d0 * d1 < 0.0` 能精准抓出“跨界线段”？**
  - 如果两个端点都在界内（$d_0 \le 0,\; d_1 \le 0$），前面两个 `if` 已经把两个点都收进 `out`（`count == 2`），整条线段完好无损；
  - 如果两个端点都在界外（$d_0 > 0,\; d_1 > 0$），前面两个 `if` 一个没进，且 $d_0 \cdot d_1 > 0$，函数直接返回 `count == 0`（整条线段被切光）；
  - 唯独**一端在界内、另一端在界外**（分别 $< 0$ 与 $> 0$）时，乘积严格小于零 $d_0 \cdot d_1 < 0$！此时我们需要在边界线上补切出一个新端点，凑齐裁剪后的线段。
- **插值比例 `let t = d0 / (d0 - d1);` 是怎么来的？**
  沿着线段从 `v0` 走到 `v1`，任一点 $\mathbf{p}(t) = \mathbf{v}_0 + t(\mathbf{v}_1 - \mathbf{v}_0)$（$t \in [0, 1]$）到边界线的有符号距离是线性变化的：$d(t) = d_0 + t(d_1 - d_0)$。我们要找恰好压在边界线上的交点，令 $d(t) = 0$：
  $$
  d_0 + t(d_1 - d_0) = 0 \implies t(d_0 - d_1) = d_0 \implies t = \frac{d_0}{d_0 - d_1}
  $$
  拿数字一试便知：设边界是 $x \le 1.0$，`v0` 在界内 $x = 0.6$（$d_0 = -0.4$），`v1` 在界外 $x = 1.4$（$d_1 = +0.4$）。代入得 $t = \frac{-0.4}{-0.4 - 0.4} = \frac{-0.4}{-0.8} = 0.5$，交点正是中点 $x = 1.0$！无论 `v0` 在内还是 `v1` 在内，同一个式子全自动算出处于 $(0, 1)$ 之间的精确交点。

### 第 3b 小步：在 `collide_box_box` 末尾接上参考面与入射边裁剪

有了 `clip_segment_to_line` 这把剪刀，我们在第 2 步的 4 轴 SAT 后面顺着接上四步流水线：

```mermaid
flowchart TD
    subgraph SAT["阶段一：4 轴分离轴检测 (第 2 步已完成)"]
        direction LR
        Axes["① 提取 4 条轴<br/>u_a, v_a, u_b, v_b"] --> Loop["② 逐轴算重叠<br/>r_A + r_B - |d·L|"]
        Loop -->|"任一 <= 0"| Miss["存在分离轴<br/>返回 None"]
        Loop -->|"全部 > 0"| Flip["③ 取最小重叠轴<br/>校准法线 A -> B"]
    end
    subgraph Clip["阶段二：Sutherland-Hodgman 裁剪 (第 3b 步新增)"]
        direction LR
        RefInc["① 选定参考面与<br/>最反向平行入射边"] --> Side["② 两次侧平面裁剪<br/>±side_dir 切齐宽度"]
        Side --> Depth["③ 正面深度过滤<br/>保留 depth >= 0"]
        Depth --> Out["④ 输出流形<br/>1 或 2 个接触点"]
    end
    SAT --> Clip
```

把完整的第 2 版 `collide_box_box` 敲入碰撞模块（注意看 `// <-- 新增` 标记处是如何在第 1 版 SAT 基础上丝滑生长出来的）：

```rust
pub fn collide_box_box(
    pos_a: Vec2,
    u_a: Vec2,
    v_a: Vec2,
    size_a: Vec2,
    pos_b: Vec2,
    u_b: Vec2,
    v_b: Vec2,
    size_b: Vec2,
) -> Option<ContactManifold> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;
    let d = pos_b - pos_a;

    // <-- 新增第三个元组字段 local_idx (0 代表局部 u 轴，1 代表局部 v 轴)
    let axes = [
        (u_a, true, 0usize),
        (v_a, true, 1usize),
        (u_b, false, 0usize),
        (v_b, false, 1usize),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;
    let mut ref_is_a = true;       // <-- 新增：记录胜出轴属于 A 还是 B
    let mut best_local_idx = 0usize; // <-- 新增：记录胜出的是该箱的 u 轴还是 v 轴

    for (axis, is_a, local_idx) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        if overlap <= 0.0 {
            return None;
        }

        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
            ref_is_a = is_a;
            best_local_idx = local_idx;
        }
    }

    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    // ==================== 以下为第 3b 步新增的边裁剪流水线 ====================

    // ① 分清“参考箱（贡献胜出轴的那只）”与“入射箱（另一只）”
    // 注意 ref_outward_dir：若 A 是参考箱，朝向对方 B 的方向是 +normal；若 B 是参考箱，朝向对方 A 的方向是 -normal！
    let (ref_pos, ref_u, ref_v, ref_half, ref_outward_dir, inc_pos, inc_u, inc_v, inc_half) =
        if ref_is_a {
            (pos_a, u_a, v_a, half_a, normal, pos_b, u_b, v_b, half_b)
        } else {
            (pos_b, u_b, v_b, half_b, -normal, pos_a, u_a, v_a, half_a)
        };

    // 取出参考箱上朝向对方的那条“参考面”：外法线 face_normal、面中心 face_center、沿边切向 side_dir、半边长 side_extent
    let (face_normal, face_center, side_dir, side_extent) = if best_local_idx == 0 {
        let sign = if ref_u.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_u * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.x, ref_v, ref_half.y)
    } else {
        let sign = if ref_v.dot(ref_outward_dir) >= 0.0 { 1.0 } else { -1.0 };
        let fn_vec = ref_v * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.y, ref_u, ref_half.x)
    };

    // ② 在入射箱的 4 条边里，挑出外法线与 face_normal 最“迎头相对（反向平行，点乘最负）”的那条入射边 [v0, v1]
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

    // ③ 用参考面左右两堵侧墙（+side_dir 与 -side_dir）把入射边超宽的部分切掉
    let max_pos_side = ref_pos.dot(side_dir) + side_extent;
    let (clipped1, count1) = clip_segment_to_line(incident_edge, side_dir, max_pos_side);
    if count1 < 2 {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        return Some(ContactManifold {
            normal,
            points: vec![ContactPoint { point: fallback_pt, penetration: min_overlap }],
        });
    }

    let max_neg_side = ref_pos.dot(-side_dir) + side_extent;
    let (clipped2, count2) = clip_segment_to_line(clipped1, -side_dir, max_neg_side);

    // ④ 正面深度过滤：只保留真正刺入参考面内部（depth >= 0）的端点！
    let front_offset = face_center.dot(face_normal);
    let mut points = Vec::with_capacity(2);
    for v in clipped2.iter().take(count2) {
        let depth = front_offset - v.dot(face_normal);
        if depth >= -1e-6 {
            let clamped_depth = depth.max(0.0);
            // 取刺入顶点 *v 与参考面之间的穿透中点作为世界接触点
            let contact_pt = *v + face_normal * (0.5 * clamped_depth);
            points.push(ContactPoint {
                point: contact_pt,
                penetration: if clamped_depth > 0.0 { clamped_depth } else { min_overlap },
            });
        }
    }

    if points.is_empty() {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        points.push(ContactPoint { point: fallback_pt, penetration: min_overlap });
    }

    Some(ContactManifold { normal, points })
}
```

把上面这段裁剪里的**三个易惑几何点**彻底吃透，你就掌握了所有 2D/3D 多面体窄相引擎的共同母语：

1. **步骤 ② 里找入射边的 `let s = if du > 0.0 { -1.0 } else { 1.0 };` 为什么正负号反着取？**
   参考面的外法线 `face_normal` 指向入射箱。我们要找的是入射箱上**迎面撞向参考面**的那条边——它的外法线必须**背对** `face_normal`（点乘为负）！如果 `inc_u.dot(face_normal) > 0.0`，说明 `+inc_u` 那条边背朝外侧，真正迎头撞上来的一定是对面的 `-inc_u` 边，所以乘 `s = -1.0` 走到 `-inc_u * inc_half.x` 那条边的中心 `c`，再沿另一根轴 `±inc_v * inc_half.y` 展开成两个端点！
2. **步骤 ③ 的两堵侧墙偏移量 `ref_pos.dot(side_dir) + side_extent` 为什么用的是侧墙，而不是参考面本身？**
   画个“大桌子上放小砖块”或“小柱子上盖大木板”就秒懂了：如果上方木板比下方柱子宽，木板底边的左右两头悬在半空中，真正压在柱子顶面上的只有柱子左右宽度 `[center - side_extent, center + side_extent]` 以内的那一段！两次调用 `clip_segment_to_line` 切的是**左右两堵垂直侧墙**，绝对不是参考面正表面！
3. **步骤 ④ 的正面深度 `let depth = front_offset - v.dot(face_normal);` 是怎么自动区分“单点棱角刺入”和“双点平底接触”的？**
   `front_offset = face_center.dot(face_normal)` 是参考面正表面所在的位置。
   - 若端点 `v` 已经刺穿了参考面往里扎，`v.dot(face_normal)` 比 `front_offset` 更小，相减得到的 `depth > 0`！
   - 当斜木箱一个角戳进来时，入射边一头刺在面内（`depth > 0`，保留），另一头还翘在参考面外面的空气里（`depth < 0`，直接过滤掉）——天然只输出 **1 个接触点**！
   - 当平木箱稳稳压在顶面时，切齐宽度后的左右两个端点都在面内（两个 `depth >= 0` 全保留）——天然输出 **2 个对称支撑点**！

### 更新 `solve_positions` 并跑通混合倾泻场景

最后更新 `collide_shapes` 的返回类型为 `Option<ContactManifold>`，并在 `solve_positions` 中调用 `manifold.deepest()` 完成位置推开：

```rust
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&Mass>,
        Option<&StaticBody>,
        Option<&Collider>,       // <-- 新增：支持统一 Collider 枚举
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };
        let Some(shape_a) = Collider::resolve(a.3, a.4, a.5) else { continue; };
        let Some(shape_b) = Collider::resolve(b.3, b.4, b.5) else { continue; };

        let w_a = if a.2.is_some() { 0.0 } else { a.1.map_or(0.0, |m| m.inv()) };
        let w_b = if b.2.is_some() { 0.0 } else { b.1.map_or(0.0, |m| m.inv()) };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        // <-- 新增：一行统一处理 Circle-Circle、Circle-Box、Box-Circle、Box-Box 四种组合！
        let Some(manifold) = collide_shapes(a.0.0, shape_a, b.0.0, shape_b) else {
            continue;
        };

        // 本章尚无旋转：取穿透最深点的深度一次性沿法线平动推开（避免双接触点把纯平动推两次！）
        let deepest = manifold.deepest();
        let impulse = (deepest.penetration / w_sum) * manifold.normal;
        a.0.0 -= w_a * impulse;
        b.0.0 += w_b * impulse;

        contacts.0.push((entity_a, entity_b, manifold.normal));
    }
}
```

注意代码注释里点出的细节：**为什么纯平动阶段要用 `manifold.deepest()` 推一次，而不能对 `manifold.points` 循环推两次？** 因为平放的木箱左右两角同时陷入地板 $1\,\text{mm}$ 时，整体只需往上平移 $1\,\text{mm}$ 两角就同时归零了；如果无脑对两个点各平移 $1\,\text{mm}$，就会过冲成 $2\,\text{mm}$！

现在在你的测试场景里摆一块静态窄平台（比如宽 `3.0`、中心在 `x = 0.0`），然后从正上方 `x = 1.7` 处丢下一只宽 `1.0` 的 `DynamicBoxBundle`——让木箱只有左边缘 $0.3\,\text{m}$ 搭在台面上，右边整整 $70\%$ 的身体悬空探出悬崖外！

按下 `cargo run`，你会看到一幕极具喜剧效果的画面：**木箱左底角磕在平台边缘后，整只箱子居然纹丝不动地端平悬在半空，像被无形升降机托住的“冰球砖块”一样绝不低头翻倒；就算再往右挪一点滑下台面，它也是笔直竖着平移坠落，连一度都不会歪！**

原因再清楚不过了：我们的木箱目前只有 $(x, y)$ 两个平动自由度，完全不会旋转！而我们刚刚在 `ContactManifold` 里千辛万苦裁剪出来的精确世界接触点 `point`，正是下一章算出力臂与旋转力矩、让这只悬空木箱顺着台角翻滚坠落的钥匙！

```admonish note title="对照 bevy_newton 仓库完整源码"
在配套完整仓库 [`bevy_newton`](https://github.com/VitalyAnkh/bevy_newton) 中，本章手敲的几何与分发代码对应：
- **`src/components.rs`**：`Collider` 与 `Collider::resolve`；
- **`src/collision.rs`**：`ContactPoint`、`ContactManifold`、`clip_segment_to_line`、`collide_box_box` 与 `collide_shapes`（完整仓库已包含下一章马上加上的 `Rot` 旋转参数与 `r_a, r_b` 力臂字段）。

运行配套示例即可观看动态木箱与圆球在 $\pm 18^\circ$ 漏斗斜板上的混合倾泻大混战（完整仓库已开启旋转；若想在配套示例中复现本章末尾滑稽的“悬空冰球砖块”，只需给 `DynamicBoxBundle` 加上 `inertia: MomentOfInertia::LOCKED`）：
`cargo run --example part4_dynamic_boxes`

本章对应 [Johan Helsing](https://johanhelsing.studio/) 原版教程第 4 篇 [Physics engine - Part 4: Dynamic boxes](https://johanhelsing.studio/posts/physics-04-dynamic-boxes)；原文借助外部几何库求接触点，本书改为手写 4 轴 SAT 与边裁剪。
```

---

## 第 4 步：手算验证——两块重叠旋转矩形的 4 轴 SAT、边裁剪与位置修正

为了确保你对 `collide_box_box` 里的每一行点乘和裁剪插值都胸有成竹，我们选一组利用经典 $3:4:5$ 直角三角形旋转角（$\cos\theta = 0.8,\; \sin\theta = 0.6$）的具体坐标——**全流程每一个中间数都是精确的两位有限小数，零根号近似**——从头到尾手算一遍！

### 场景给定参数

- **Box A（水平重木箱）**：
  - 中心 $\mathbf{p}_A = (0.00, 0.00)\,\text{m}$，尺寸 $\mathbf{s}_A = (2.00, 1.00)\,\text{m} \implies$ 半尺寸 $\mathbf{h}_A = (1.00, 0.50)\,\text{m}$；
  - 局部轴 $\mathbf{u}_A = (1.0, 0.0),\; \mathbf{v}_A = (0.0, 1.0)$；质量 $m_A = 3.0\,\text{kg} \implies w_A = \frac{1}{3}\,\text{kg}^{-1}$。
- **Box B（倾斜轻木箱）**：
  - 中心 $\mathbf{p}_B = (1.50, 0.30)\,\text{m}$，尺寸 $\mathbf{s}_B = (1.60, 1.00)\,\text{m} \implies$ 半尺寸 $\mathbf{h}_B = (0.80, 0.50)\,\text{m}$；
  - 旋转约 $36.87^\circ$，局部轴 $\mathbf{u}_B = (0.8, 0.6),\; \mathbf{v}_B = (-0.6, 0.8)$；质量 $m_B = 1.0\,\text{kg} \implies w_B = 1.0\,\text{kg}^{-1}$。
- **中心连线**：$\mathbf{d} = \mathbf{p}_B - \mathbf{p}_A = (1.50, 0.30)\,\text{m}$。

### 1. 依次投影全部 4 条候选分离轴

1. **轴 1：$\mathbf{L}_1 = \mathbf{u}_A = (1.0, 0.0)$**
   - $r_A = 1.00 \times 1 + 0.50 \times 0 = 1.00\,\text{m}$，$r_B = 0.80 \times |0.8| + 0.50 \times |-0.6| = 0.64 + 0.30 = 0.94\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_A| = 1.50\,\text{m} \implies \text{overlap}(\mathbf{u}_A) = (1.00 + 0.94) - 1.50 = \mathbf{0.44\,\text{m}} > 0$
2. **轴 2：$\mathbf{L}_2 = \mathbf{v}_A = (0.0, 1.0)$**
   - $r_A = 0.50\,\text{m}$，$r_B = 0.80 \times |0.6| + 0.50 \times |0.8| = 0.48 + 0.40 = 0.88\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{v}_A| = 0.30\,\text{m} \implies \text{overlap}(\mathbf{v}_A) = (0.50 + 0.88) - 0.30 = \mathbf{1.08\,\text{m}} > 0$
3. **轴 3：$\mathbf{L}_3 = \mathbf{u}_B = (0.8, 0.6)$**
   - $r_A = 1.00 \times |0.8| + 0.50 \times |0.6| = 1.10\,\text{m}$，$r_B = 0.80\,\text{m}$
   - $|\mathbf{d} \cdot \mathbf{u}_B| = |1.50 \times 0.8 + 0.30 \times 0.6| = 1.38\,\text{m} \implies \text{overlap}(\mathbf{u}_B) = (1.10 + 0.80) - 1.38 = \mathbf{0.52\,\text{m}} > 0$
4. **轴 4：$\mathbf{L}_4 = \mathbf{v}_B = (-0.6, 0.8)$**
   - $r_A = 1.00 \times |-0.6| + 0.50 \times |0.8| = 1.00\,\text{m}$，$r_B = 0.50\,\text{m}$
   - 原始点乘 $\mathbf{d} \cdot \mathbf{v}_B = 1.50 \times (-0.6) + 0.30 \times 0.8 = \mathbf{-0.66}$（负号说明 $\mathbf{v}_B$ 指向 B $\to$ A！），$\text{overlap}(\mathbf{v}_B) = 1.50 - 0.66 = \mathbf{0.84\,\text{m}} > 0$

| 候选分离轴 $\mathbf{L}$ | $r_A(\mathbf{L})$ | $r_B(\mathbf{L})$ | $|\mathbf{d} \cdot \mathbf{L}|$ | 重叠量 $\text{overlap}$ | 竞选结果 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **$\mathbf{u}_A = (1.0, 0.0)$** | $1.00\,\text{m}$ | $0.94\,\text{m}$ | $1.50\,\text{m}$ | **$0.44\,\text{m}$** | **最小正重叠（胜出！）** |
| $\mathbf{v}_A = (0.0, 1.0)$ | $0.50\,\text{m}$ | $0.88\,\text{m}$ | $0.30\,\text{m}$ | $1.08\,\text{m}$ | 重叠更深 |
| $\mathbf{u}_B = (0.8, 0.6)$ | $1.10\,\text{m}$ | $0.80\,\text{m}$ | $1.38\,\text{m}$ | $0.52\,\text{m}$ | 次小（多 $0.08\,\text{m}$） |
| $\mathbf{v}_B = (-0.6, 0.8)$ | $1.00\,\text{m}$ | $0.50\,\text{m}$ | $0.66\,\text{m}$ | $0.84\,\text{m}$ | 重叠更深（若胜出需翻转为 $(0.6, -0.8)$） |

### 2. 参考面 / 入射边裁剪与纯平动位置修正

- **法线与参考面**：$\mathbf{u}_A = (1.0, 0.0)$ 胜出，$d_{\min} = 0.44\,\text{m}$，$\mathbf{d} \cdot \mathbf{u}_A = +1.50 > 0 \implies \mathbf{n} = (+1.0, 0.0)$。参考面为 **Box A 右侧面**：$\mathbf{n}_{\text{face}} = (1, 0)$，面中心 $\mathbf{c}_{\text{face}} = (1.00, 0.00)$，侧切向 $\mathbf{t}_{\text{side}} = (0, 1)$，上下界 $y \in [-0.50, +0.50]$。
- **选入射边**：$\mathbf{u}_B \cdot \mathbf{n}_{\text{face}} = +0.80$，$\mathbf{v}_B \cdot \mathbf{n}_{\text{face}} = -0.60$。因 $|0.80| \ge |-0.60|$ 且 $0.80 > 0$，取 `s = -1.0`（Box B 的 $-\mathbf{u}_B$ 左侧边），边中心 $(1.50, 0.30) - 0.80(0.8, 0.6) = (0.86, -0.18)$，加减 $0.50\mathbf{v}_B = (-0.30, 0.40)$ 得两端点：
  $$\mathbf{v}_0 = (1.16, -0.58), \qquad \mathbf{v}_1 = (0.56, 0.22)$$
- **两次侧平面裁剪**：
  1. 上侧墙 $y \le +0.50$：两端点均在界内，原样保留；
  2. 下侧墙 $-y \le +0.50$（即 $y \ge -0.50$）：$\mathbf{v}_0$ 的 $d_0 = 0.58 - 0.50 = +0.08 > 0$（越出下界），$\mathbf{v}_1$ 的 $d_1 = -0.22 - 0.50 = -0.72 \le 0$（界内）。代入 `clip_segment_to_line` 插值公式：
     $$t = \frac{d_0}{d_0 - d_1} = \frac{0.08}{0.08 - (-0.72)} = \frac{0.08}{0.80} = 0.10 \implies \mathbf{v}_0' = (1.16, -0.58) + 0.10(-0.60, 0.80) = \mathbf{(1.10, -0.50)}$$
- **正面深度过滤（$x \le 1.00$）**：
  - $\mathbf{v}_1 = (0.56, 0.22)$：深度 $\text{depth} = 1.00 - 0.56 = \mathbf{+0.44\,\text{m}} \ge 0$ —— **保留**！穿透中点接触坐标为 $\mathbf{c} = (0.56 + 0.22,\; 0.22) = \mathbf{(0.78, 0.22)\,\text{m}}$；
  - $\mathbf{v}_0' = (1.10, -0.50)$：深度 $\text{depth} = 1.00 - 1.10 = -0.10\,\text{m} < 0$（还在 Box A 外侧空气中）—— **剔除**！
- **纯平动位置修正**：总逆质量 $w_A + w_B = \frac{1}{3} + 1 = \frac{4}{3}\,\text{kg}^{-1}$，分配比例 $0.25 : 0.75$：
  $$\Delta \mathbf{p}_A = -0.25 \times 0.44 \times (1, 0) = \mathbf{(-0.11, 0.00)\,\text{m}}, \qquad \Delta \mathbf{p}_B = +0.75 \times 0.44 \times (1, 0) = \mathbf{(+0.33, 0.00)\,\text{m}}$$
  修正后 Box A 右侧面移至 $x = 0.89\,\text{m}$，Box B 最左刺入角点移至 $0.56 + 0.33 = \mathbf{0.89\,\text{m}}$——严丝合缝贴合！

---

## 延伸视野：主流物理引擎是怎么做窄相几何的？

亲手写完 4 轴 SAT 与边裁剪后，我们来看看商业引擎（[`Box2D`](https://box2d.org/)、[`Rapier`](https://rapier.rs/)、[`PhysX`](https://github.com/NVIDIA-Omniverse/PhysX)、[`Jolt`](https://github.com/jrouwe/JoltPhysics)、[`Bullet`](https://github.com/bulletphysics/bullet3)）在面对更复杂的游戏几何时是如何扩展这套思路的。

### 1. 游戏里的凹形状（椅子、圆环、山谷地形）怎么碰撞？

前面提到，几乎所有物理引擎的底层窄相函数都硬性要求输入必须是**凸形状**——因为一只凹陷的 `U` 形碗扣在木梁上会同时在左右两处刺入，单区间投影假设会当场失效。那真实游戏里满地都是凹形状，工业界怎么破？通用三条流水线：
1. **组合碰撞体（Compound Shapes，动态物体首选）**：把一把凹形椅子拆成“1 块座板矩形 + 1 块靠背矩形 + 4 根椅腿胶囊体”，绑在同一个刚体实体上共享质心。[Unity](https://unity.com/)、[Unreal](https://www.unrealengine.com/)、[Godot](https://godotengine.org/)、`Jolt` 与 `Rapier` 中设计师最爱这套做法，既快又能给出极其干净的接触法线。
2. **离线自动凸分解（`V-HACD`）**：对美术导入的复杂动态网格（如碎石块或异形武器），在资产导入管线运行 **V-HACD（体积层次近似凸分解）** 算法，自动把凹网格切成一簇紧密拼接的凸多胞体（Convex Hulls）。
3. **静态三角网格与高度图（`TriMesh` / `Heightfield`）**：对于永远不动的山体地形，引擎用空间树（`BVH`）直接管理成千上万个三角形——整座山虽然是凹的，但**每一个单独的三角形都是凸的**！动态刚体只需同附近筛出的两三个凸三角形逐一做凸碰撞即可。

### 2. 窄相两大几何支柱：SAT vs 闵可夫斯基差（GJK + EPA）

在凸形状内部，除了我们刚写的 SAT，`Bullet`、`PhysX`、`Jolt` 与 `Rapier`（底层几何库 [`Parry`](https://parry.rs/)）源码里还常驻着另一套大名鼎鼎的组合拳——**GJK + EPA**：

![窄相碰撞两大几何支柱对比：SAT 手电筒投影分离轴 vs GJK 闵可夫斯基差原点包含测试](images/svg/ch04-sat-vs-gjk-minkowski.svg)

- **分离轴定理（SAT）**：对二维矩形（**4 条轴**）或三维长方体（$3 + 3 + 3\times 3 = \mathbf{15}$ 条轴）这类边数极少的高频图元，SAT 是一串无循环的直线型点乘，哪怕发生极深穿模也能一步算出精确法线，配合边裁剪直接产出饱满的双点/四点接触面。
- **闵可夫斯基差与 GJK + EPA（通用凸体之王）**：当 3D 引擎同时包含圆锥、圆柱与 64 顶点任意凸包时，两两手写分离轴就不现实了。1988 年提出的 [**GJK（Gilbert-Johnson-Keerthi）**](https://doi.org/10.1109/56.2083) 算法抓住了一个等价关系：“形状 $A$ 与 $B$ 有公共点 $\mathbf{p}$” $\iff$ **“原点 $(0, 0) = \mathbf{p} - \mathbf{p}$ 落在点集差 $A \ominus B = \{\mathbf{a} - \mathbf{b} \mid \mathbf{a} \in A, \mathbf{b} \in B\}$（闵可夫斯基差）内部”**！GJK 甚至不需要算出整个 $A \ominus B$，只需每种形状提供一个三行代码的**支撑点函数（Support Function：“返回你在方向 $\mathbf{d}$ 上最远的点”）**，就能在 $A \ominus B$ 里迭代 3～5 步围出逼近原点的单纯形（三角形/四面体）。一旦判定已穿透（原点在 $A \ominus B$ 内部），再接力运行 **EPA（扩展多胞体算法）** 把内部单纯形往外撑大，找到离原点最近的外壁作为推出法线。

因此在真实工业引擎中，**混合窄相分发（Hybrid Dispatch）** 是绝对主流：占游戏碰撞总量 $80\%$ 以上的 `球`、`胶囊体` 与 `箱—箱（Box-Box）` 走解析公式与特化 **SAT**，其余高阶凸包与扫掠查询交给 **GJK + EPA**。

```admonish info title="从 2D 双点流形到 3D 四点流形约简（Manifold Reduction）"
我们在 2D 边裁剪中最多保留 **2 个端点**，因为两个端点足以撑起整条平面接触线段。而在 **3D 物理引擎（`PhysX`、`Bullet`、`Jolt`、`Rapier3D`）** 中，两个立方体面面相贴最多可裁剪出 8 边形接触面；为了节省求解算力，3D 引擎会运行一步**流形约简**：保留刺入最深的 1 个点，再挑出能张成**最大四边形支撑面积**的另外 3 个点，把所有 3D 接触面精简为黄金 **4 点流形**！同时记录裁剪边的 **Feature ID** 用于第 03 章讲过的跨帧热启动。
```

---

## 动手实验

1. **亲手触发“悬空冰球砖块”与漏斗混战**：
   运行 `cargo run --example part4_dynamic_boxes` 观看木箱与弹珠混合倾泻；接着打开 `examples/part4_dynamic_boxes.rs`，在 `DynamicBoxBundle` 初始化里临时加一行 `inertia: MomentOfInertia::LOCKED`，亲眼对比“只有平动、不会翻倒的冰球砖块”与正常翻滚之间的巨大反差！
2. **细长木条漏斗架桥实验（`1.60 × 0.25`）**：
   把 `part4_dynamic_boxes.rs` 中的矩形网格和 `BoxCollider::new(0.65, 0.65)` 改成细长木板 `1.60, 0.25`，观察多根长木条在漏斗窄口处互相卡死形成拱桥（颗粒物理中的 Jamming / Arching 现象），检验 4 轴 SAT + 双接触点裁剪在极端长宽比下的稳定性。
3. **故意注释掉法线校准，目击“一帧吞噬”**：
   在自己的手敲代码（或 `src/collision.rs` 的 `collide_box_box`）里，试着临时注释掉 `if d.dot(normal) < 0.0 { normal = -normal; }`，让一只木箱从**左侧**撞向另一只木箱，观察反向法线如何在单帧 12 个子步内把两只木箱吸进彼此体内并弹飞出屏幕（测完记得恢复！）。

现在，我们的 `ContactManifold` 已经能精准算出每一次碰撞的世界接触点 `point`。下一章，我们正式放开二维刚体的第三个自由度——手敲**单位圆旋子 `Rot { cos, sin }`、转动惯量、广义逆质量与现代 [Bevy `0.20`](https://bevyengine.org/) 刚体构造器**，让那只悬在货架边缘的木箱真正翻滚起来！
