# 序章：为什么要从零手写物理引擎？

<!-- toc -->

![bevy_newton XPBD 物理引擎沙盒](images/hero-xpbd-engine.png)

往 2D 屏幕上扔二十个刚体小球，让它们按每秒 60 帧的节奏砸向地板、互相弹开、最后稳稳叠成一摞——单看中学物理课本，这件事似乎只靠牛顿第二定律 $\mathbf{F} = m\mathbf{a}$ 就能搞定。可一旦真正动手写代码，怪事往往在第三帧就冒出来了：小球要么直接穿进地板，要么像踩中地雷一样以十倍初速度炸飞到屏幕外；好不容易调稳了单个球，往上叠五个箱子，底下的箱子又开始疯狂抽搐、互相挤压，整座塔在几秒钟内轰然坍塌。

Rust 社区里并不缺现成的物理引擎。你可以直接引入 `rapier2d` 或 `avian2d`，挂几个组件就能跑起复杂的刚体场景。但只要做过稍微深入一点的物理玩法——比如需要精确控制堆叠刚度、绳索柔度、斜面静摩擦锁死，或者想把刚体与布料、软体耦合进同一套求解器——把物理引擎当成黑盒调参就会变成一场噩梦：你不知道为什么调大质量比会让关节拉裂，也不明白为什么改小时间步比单纯增加迭代次数管用得多。

本书的目标有两层：**第一，以零物理引擎背景为起点，带你彻底看懂现代实时游戏物理引擎（从 `Box2D`、`Rapier`、`Bullet` 到 `Jolt Physics`、`PhysX 5` 和 `Avian`）底层的通用原理与工程取舍；第二，基于 Bevy `0.20`，亲手从零写出一个一千余行、完全不依赖 `unsafe` 的 2D 扩展位置动力学（Extended Position-Based Dynamics, XPBD）刚体引擎 `bevy_newton`，把它当作你的私人物理实验室。**

这套实战代码最初受 Johan Helsing 2022 年博客系列 *Making a physics engine with Bevy* 启发（那个系列后来演化成了 Bevy 社区著名的 `bevy_xpbd` 与 **Avian**）。四年间 Bevy 的调度系统、组件模型和 2D 渲染管线已经彻底换代，工业界物理求解器也经历了 `PhysX 5` 和 `Box2D v3` 向子步化演进的新浪潮。我们用最新 Bevy `0.20` 从头搭建 `bevy_newton`，但眼光不会局限于这一个库——每写一个模块，我们都会横向拆解主流商业引擎遇到同一个物理难题时是怎么解的，各自付出了什么代价。

---

## 拆开黑盒：任何游戏物理引擎在 16.67 毫秒里到底做了什么？

如果你以前从来没碰过物理引擎源码，只调过 Unity、Unreal、Godot 或 `Rapier` 的 API，物理引擎看上去就像魔法：给木箱挂上刚体和碰撞框，按下播放键，木箱就自己掉下来摔在地上翻滚了。

其实你把任何一款主流物理引擎——不管是撑起《愤怒的小鸟》和《空洞骑士》的 **`Box2D`**、撑起《地平线：西之绝境》的 **`Jolt Physics`**、显卡大厂打磨二十年的 **NVIDIA `PhysX`**，还是 Rust 生态里的 **`Rapier`** 与 **`Avian`**——拆开外壳看主循环，它们在每秒 60 次（每次约 $16.67\,\text{ms}$）的心跳里干的都是**同一条四步流水线**：

1. **世界状态与数值积分（World State & Numerical Integrator）**
   引擎先用一组最朴素的数字记住世界里每个物体的状态：它在哪儿（位置 $\mathbf{x}$）、朝哪边歪（旋转角 $\theta$）、跑多快（速度 $\mathbf{v}$、角速度 $\omega$）、有多重（质量 $m$ 与转动惯量 $I$）。每一步开头，**积分器**先把重力、推力这些外力作用在物体上，假设前方没有任何障碍物，大胆往前迈出 $16.67\,\text{ms}$（或更细的子步），算出每个物体的“试探新位置”。
2. **碰撞检测：宽相粗筛 + 窄相精测（Collision Detection: Broadphase & Narrowphase）**
   往前迈这一步之后，很多物体在几何上撞到一块儿甚至互相重叠了。可如果屏幕上有 $1{,}000$ 个箱子，两两配对一共有 $\frac{1000 \times 999}{2} = 499{,}500$ 对，挨个做精细的多边形几何求交会把 CPU 当场算趴下。因此所有引擎都把碰撞检测拆成两级漏斗：
   - **宽相（Broadphase）**：先给每个形状套一个宽松的轴对齐外接矩形框（**AABB**, Axis-Aligned Bounding Box，即边永远平行于 $X/Y$ 轴的包络盒），用极快的坐标区间比较或空间网格树筛掉 $99\%$ 根本挨不着的远邻，只留下真正靠在一起的候选对。
   - **窄相（Narrowphase）**：只对漏下来的少量候选对动用精确几何数学（圆与圆、圆与矩形、凸多边形分离轴），算出三个关键数据：**接触点在哪儿**、**沿着哪个方向能最快把它们推开（接触法线 $\mathbf{n}$）**、以及**互相嵌进去了多深（穿透深度 $d$）**。
3. **约束与接触求解器（Constraint & Contact Solver）**
   这是整台物理引擎的心脏，也是各大流派分道扬镳的地方。拿到几百个重叠接触点和关节（铰链、绳索、弹簧）后，**求解器**必须算出该给每个物体多大的冲量或位移修正，好让硬物互不穿模、台球按弹性系数反弹、斜坡上的木箱被摩擦力拉住、高塔稳稳立住。
4. **场景查询与渲染同步（Scene Queries & Render Sync）**
   物理世界自己不画一张像素。每帧算完定稿的位置和旋转角后，引擎把结果同步拷贝给图形渲染器的 `Transform` 去画图，同时顺手回答游戏逻辑发来的空间提问——比如射线检测（Raycast，“玩家射出的激光先打中哪堵墙？”）或区域触发器（Trigger，“角色踩进陷阱区了吗？”）。

记住这四步，以后无论翻开哪家几万行的工业引擎仓库，你都能一眼认出每个文件夹坐在流水线的哪一格。接下来我们从第一步开始问一个新手最常困惑的基础问题。

---

## 第一块基石：为什么电脑不能直接套中学物理公式？（数值积分入门）

中学物理课上算自由落体，我们有一条一步到位的解析公式：$y(t) = y_0 + v_0 t + \frac{1}{2} g t^2$。不少刚写游戏的程序员会纳闷：**既然有精确公式，直接把当前时间 $t = 3.5\,\text{s}$ 代进去算坐标不就完了吗？为什么要一帧一帧累加？**

答案是：中学公式只在**外力恒定不变、且中途没有任何突发互动**的真空乌托邦里才成立。在真实游戏里，力每毫秒都在剧烈变化——玩家第 $1.02$ 秒按下了喷气背包，第 $1.15$ 秒撞上了弹簧垫，第 $1.18$ 秒又被侧风吹偏并擦碰了墙角。加速度 $\mathbf{a}(t) = \mathbf{F}(t) / m$ 是一个随时由玩家输入和碰撞现场决定的未知函数，根本不存在能一步跳到未来的解析闭合公式。

电脑唯一的办法，就是把连续流逝的时间切成一个个极短的小步长 $\Delta t$（比如 $\frac{1}{60}\,\text{s}$），在每一小步里暂时假定加速度近似不变，像走楼梯一样一步步往前推演：

$$
\frac{d\mathbf{x}}{dt} = \mathbf{v}, \qquad \frac{d\mathbf{v}}{dt} = \mathbf{a}(\mathbf{x}, \mathbf{v}, t)
$$

这套“怎么用当前状态迈向下一小步”的计算配方，就叫**数值积分器（Numerical Integrator）**。别看只是两行加减乘除的顺序差别，选错积分器会直接毁掉整台引擎的能量守恒。我们拿一颗系在弹簧上做圆周轨道运动（或单摆摆动）的小球做试金石，对比物理文献里最常碰到的五种积分方法：

### 1. 显式欧拉法（Explicit / Forward Euler）—— 越转越疯的“能量印钞机”

按微积分定义最直白的写法是：**用这一步开头的旧速度 $\mathbf{v}_n$ 去推新位置，同时用旧加速度去推新速度**：

$$
\mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_n \Delta t, \qquad \mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n) \Delta t
$$

代码好写极了，可惜在物理模拟里它是个彻头彻尾的灾难。想象小球正绕着圆心做匀速圆周运动：每一步沿着旧切线方向直直迈出一小段，落点必定偏到真实圆轨道的**外侧**一丁点儿！下一帧半径变大了，一步接一步往外偏，轨道就会画出一道向外发散的螺旋线。表现在弹簧或钟摆上，就是没人推它、振幅却越来越大，凭空印出无穷无尽的虚假机械能，直到炸出屏幕。**任何正经物理引擎都绝不会用显式欧拉法。**

### 2. 隐式欧拉法（Implicit / Backward Euler）—— 永不爆炸但昂贵发闷

既然用“旧状态”往外飘，反过来**用下一步终点处的未知未来加速度 $\mathbf{a}(\mathbf{x}_{n+1})$ 和未来速度 $\mathbf{v}_{n+1}$ 来倒推**呢？

$$
\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_{n+1}) \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t
$$

隐式欧拉法在数学上**无条件稳定**——不管时间步 $\Delta t$ 迈多大、弹簧多硬，它绝对不会炸飞！它的误差方向正好相反：每一步都往圆轨道**内侧**缩一点，表现为人为消耗系统能量（数值阻尼，弹簧晃两下自己就停了）。但它有一个致命的实时性能代价：等号右边出现了还没算出来的未知数 $\mathbf{x}_{n+1}$，当几百个物体互相连接时，每一帧都得联立求解庞大的非线性方程组矩阵。因此它常见于电影离线特效的布料与有限元（FEM）仿真，对 60 帧的刚体游戏来说太重了。

### 3. 辛欧拉 / 半隐式欧拉法（Symplectic / Semi-Implicit Euler）—— 刚体引擎的黄金主力

仔细看下面这两行公式，它跟灾难般的显式欧拉法**仅仅调换了一行代码的先后顺序**：

$$
\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}(\mathbf{x}_n) \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t
$$

先用当前力算出**新速度 $\mathbf{v}_{n+1}$**，立刻拿这个刚出炉的**新速度**去推进位置 $\mathbf{x}_{n+1}$！

就这么轻轻一换，奇迹发生了：它在几何力学上变成了一种**辛积分器（Symplectic Integrator，保相空间面积积分器）**。小球绕轨道旋转时，虽然轨道形状会轻微变成椭圆呼吸波动，但它既不向外螺旋发散，也不向内坍缩归零，长期总能量死死锁在真实值附近上下微幅震荡——而且计算开销跟显式欧拉一样只有两次乘加，零矩阵求逆！**`Box2D`、`Rapier`、`Bullet` 和 `Jolt Physics` 的速度推进全部建立在辛欧拉法之上。**

### 4. 韦尔莱积分与位置差分（Verlet & PBD / XPBD）

另一条同样具备“辛守恒”优良血统的路线，是不把速度当成独立推进的主变量，而是记住**当前位置 $\mathbf{x}_n$** 和**上一步位置 $\mathbf{x}_{n-1}$**。`bevy_newton` 所用的 XPBD 正是它的现代演进版：先用辛欧拉法预测试探位置 $\tilde{\mathbf{x}}_{n+1}$，在位置空间直接把重叠和关节修好得到 $\mathbf{x}_{n+1}$，再由 $(\mathbf{x}_{n+1} - \mathbf{x}_n) / \Delta t$ 反推速度。它在自由飞行时完全等价于辛欧拉法，而在撞上硬约束时又天然具备类似隐式欧拉的抗爆炸阻尼特性。

### 5. 为什么游戏物理引擎几乎不用高阶 RK4（四阶龙格-库塔法）？

学过大学《数值分析》的读者十有八九会追问：**“教科书上明明说四阶龙格-库塔法（RK4）精度高达 $O(\Delta t^4)$，比一阶欧拉法准得多，为什么商业游戏物理引擎不用 RK4？”**

这是一个极好的工程问题。RK4 之所以准，是因为它在每一步 $\Delta t$ 内部要试探采样 **4 次**不同中点处的力，再用加权平均拼出高阶泰勒展开——这套数学推导有一个死前提：**力函数 $\mathbf{F}(\mathbf{x})$ 必须是光滑连续、至少四阶可导的**（比如天体引力场或空气动力学曲线）。

而刚体碰撞恰恰是全宇宙最**不光滑**的突变悬崖：小球离钢板还有 $0.0001\,\text{m}$ 时接触力是 $0$，下一微秒碰到钢板，排斥力瞬间跳到无穷大！让 RK4 跨过这道“撞墙悬崖”去做四点采样平均，不仅高阶精度瞬间退化成一阶，还会为了 4 次试探采样付出 **4 倍碰撞检测**的昂贵开销。在实时刚体物理里，把同样的算力拿去跑 **4 个辛欧拉或 XPBD 小子步**，比跑 1 步昂贵的 RK4 既快又稳得多。

![显式欧拉、隐式欧拉与辛欧拉/XPBD 的相空间能量轨迹对比](images/svg/ch00-euler-energy-drift.svg)

---

## 三代接触求解流派与工业界引擎版图

搞懂了无碰撞时的积分推进，接下来就是最核心的第三步：**当窄相报告“两个刚体已经互相嵌进去了 $d$ 米”时，求解器怎么把它们分开？** 游戏工业界在过去三十年里演化出了三代求解流派。

### 1. 基于力的罚函数弹簧法（Force-Based / Penalty Method）

最朴素的想法是：真实世界里没有绝对刚体，两个球撞在一起之所以会弹开，是因为接触面发生了微小形变，产生了排斥力。于是我们允许刚体在代码里稍微重叠一点点，设穿透深度为 $d > 0$，然后按胡克定律施加一个把它们推开的弹簧罚力（Penalty Force）：

$$
F = k \cdot d
$$

其中 $k$ 是弹簧刚度系数（单位 $\text{N/m}$）。拿到力之后，除以质量算出加速度 $a = F / m$，再按时间步长 $\Delta t$ 更新速度和位置。

听起来顺理成章？我们来算一笔真账。

#### 数值算例：为什么 60 Hz 下的硬弹簧一撞就炸？

假设一个质量 $m = 1.0\,\text{kg}$ 的小球以 $v_{\text{in}} = -2.0\,\text{m/s}$ 的速度竖直落向 $y = 0$ 的刚性地板，模拟帧率为 60 Hz，即单步时间 $\Delta t = \frac{1}{60}\,\text{s} \approx 16.67\,\text{ms}$。

为了让小球静止在地板上时肉眼看不出“陷进地面”，弹簧必须足够硬。我们选一个工程上很常见的刚度 $k = 54{,}000\,\text{N/m}$（在 $9.81\,\text{N}$ 重力下静态下陷量约为 $0.18\,\text{mm}$，看起来确实像硬地板）。

现在，某一步积分结束时，小球恰好向下穿入地板 $d = 0.02\,\text{m}$（仅仅 $2\,\text{cm}$ 的离散帧间穿透）。看看接下来这一帧会发生什么：

1. **计算排斥罚力**：

$$
F = k \cdot d = 54{,}000 \times 0.02 = 1080\,\text{N}
$$

2. **计算瞬时加速度**（忽略重力 $9.81\,\text{m/s}^2$ 的微小修正，或直接计入，结果量级完全一致）：

$$
a = \frac{F}{m} = \frac{1080}{1.0} = 1080\,\text{m/s}^2
$$

3. **按半隐式欧拉法更新单帧速度**：

$$
v_{\text{out}} = v_{\text{in}} + a \cdot \Delta t = -2.0 + 1080 \times \frac{1}{60} = -2.0 + 18.0 = +16.0\,\text{m/s}
$$

算完这个数字，灾难已经跃然纸上了：小球以 $2.0\,\text{m/s}$ 落地（初动能 $E_k = \frac{1}{2} \times 1.0 \times (-2.0)^2 = 2.0\,\text{J}$），仅仅因为离散采样导致它踏进地板 $2\,\text{cm}$，弹簧就在 $\frac{1}{60}\,\text{s}$ 内一直按满额的 $1080\,\text{N}$ 猛推它，结果小球以 **$+16.0\,\text{m/s}$** 倒飞上天，末动能暴涨到 $128.0\,\text{J}$——**单帧凭空制造了 64 倍的能量爆炸！**

从数值分析角度看，简谐振子的固有角频率为 $\omega = \sqrt{k / m} = \sqrt{54{,}000} \approx 232.38\,\text{rad/s}$。显式/半隐式欧拉积分保持稳定的临界步长上限是：

$$
\Delta t_{\text{crit}} = \frac{2}{\omega} \approx 8.61\,\text{ms}
$$

只要固定帧步长 $16.67\,\text{ms} > 8.61\,\text{ms}$，系统在数学上就必定发散振荡。如果你为了不炸飞而把 $k$ 砍小十倍，地板又会软得像海绵垫。这就是罚函数法在实时游戏帧率下进退两难的死结。

![60 Hz 罚函数硬弹簧过冲爆炸与 XPBD 位置直接投影对比](images/svg/ch00-penalty-spring-overshoot.svg)

### 2. 基于冲量的速度求解器（Sequential Impulses：`Box2D`、`Rapier`、`Bullet`、`Jolt`）

既然“先算弹簧力、再乘时间改速度”在 $16.67\,\text{ms}$ 的粗糙步长下兜不住硬碰撞，2005 年前后，**Erin Catto** 在开发 **`Box2D`** 时在 GDC 大会上推广了一套影响深远的方案——**顺序冲量法（Sequential Impulses, SI）**，后来成了 **`Bullet`**、**`Rapier`** 和 **`Jolt Physics`** 等主流刚体引擎的标准底座。

它的核心思路是：**彻底跳过“力 $\times$ 时间”的过程，直接把碰撞看作瞬间的速度跳变，在速度层面上施加冲量（Impulse，$j$）** $\Delta \mathbf{v} = \frac{j}{m}\mathbf{n}$。

在这套框架下，“两个物体不能互相穿透”这个几何条件被求导翻译成了**速度约束**：“接触点沿着法线方向不能再继续往一块儿挤（法向分离速度 $v_n \ge 0$）”。求解器在一帧之内循环遍历所有接触点十来遍（数学上等价于**投影高斯-赛德尔迭代，Projected Gauss-Seidel / PGS**），一轮轮微调各个刚体的速度，直到所有接触点都不再往里挤，最后再用辛欧拉法统一更新位置 $\mathbf{x} \mathrel{+}= \mathbf{v}\Delta t$。

顺序冲量法彻底治好了硬弹簧的过冲爆炸，统治了工业界二十年。但它有一个先天的软肋——**位置漂移（Positional Drift）**。打个生活里的比方：一辆汽车的保险杠已经撞进车库墙里 $2\,\text{cm}$ 了，这时候交警跑过来只管**速度**，严格勒令汽车速度清零（$v_n = 0$）。车确实不再往深处撞了，**可那嵌在墙里的 $2\,\text{cm}$ 保险杠并没有退出来！** 一帧攒 $0.5\,\text{mm}$ 的残差，叠在一起的十个木箱过几秒就会肉眼可见地互相陷进彼此肚子里。

为了把陷进去的部分顶出来，冲量引擎不得不额外打两类补丁：

- **鲍姆加特位置稳定项（Baumgarte Stabilization）**：在目标分离速度里偷偷掺入一小截正比于当前穿透深度 $d$ 的回推速度偏置 $v_{\text{bias}} = \frac{\beta}{\Delta t} d$（系数 $\beta$ 通常取 $0.1 \sim 0.2$），强迫速度求解器顺带把重叠顶出去。缺点很明显：这股回推速度会变成真实的动量留在刚体身上，$\beta$ 调小了箱子还是下沉，调大了静止的箱子又会无缘无故弹跳抽搐。
- **分裂冲量 / 伪速度求解（Split Impulse，见于 `Bullet`、`PhysX`、`Rapier`）**：专门额外维护一套不计入真实动量的“影子伪速度”，单独跑第二遍位置纠偏循环——稳定了，但求解器代码和雅可比矩阵的状态管理也随之膨胀了一倍。

### 3. 基于位置的动力学（PBD / XPBD）与现代引擎的殊途同归（`TGS`）

2006 年，Matthias Müller 等人提出了**基于位置的动力学（Position-Based Dynamics, PBD）**，直接把传统刚体引擎的主次顺序倒了过来：

- **位置才是第一公民**：每一帧先按重力大胆预测试探位置 $\tilde{\mathbf{x}}$；一旦发现保险杠陷进墙里 $2\,\text{cm}$，不绕弯算弹簧力，也不靠速度偏置慢慢顶，**当场在位置空间按质量反比把两个物体推开，让重叠瞬间归零**。
- **速度由位置反推**：所有重叠和关节都在位置上摆平之后，用真实到达的位置减去本步起点位置除以步长，直接算出隐式速度：

$$
\mathbf{v} = \frac{\mathbf{x}_{\text{solved}} - \mathbf{x}_{\text{prev}}}{\Delta t}
$$

直接改位置从根源上消灭了“越叠越陷”的位置漂移，也绝不会像罚函数弹簧那样过冲爆炸，尤其适合布料、绳索、软体与刚体同台互动（NVIDIA **`PhysX`** 的粒子/布料模块与影视特效软件 **Houdini Vellum** 都是 PBD 家族的代表）。

早期初代 PBD 有两个短板：一是弹簧刚度会随帧率和迭代次数漂移（60 帧调好的软弹簧切到 144 帧突然变硬了）；二是纯改位置没法精确控制恢复系数（弹性反弹）和动摩擦。2016 至 2020 年间，Miles Macklin 与 Matthias Müller 提出 **XPBD** 与**子步刚体求解**，把这两块短板彻底补齐：

1. **物理柔度 $\alpha = 1 / k$（Compliance）**：引入时间步平方缩放项 $\tilde{\alpha} = \alpha / \Delta t^2$，把绝对刚性碰撞（$\alpha = 0$）和具备精确国际单位制刚度 $k$（$\text{N/m}$）的软关节统一进同一条公式，彻底解耦帧率与子步数。
2. **位置 + 速度双阶段求解**：`solve_positions` 消除几何穿透并锁死静摩擦，紧接着在 `update_velocities` 之后运行独立的 `solve_velocities`，对照碰撞前快照 `PreSolveVel` 做出精确守恒动量的弹性反弹与动摩擦耗散。Bevy 生态的旗舰物理引擎 **`Avian`**（`avian2d` / `avian3d`）以及本书的 **`bevy_newton`** 采用的正是这套现代 XPBD 架构。

更有意思的是，把视野拉到 2020 年代的最新工业界，你会发现**冲量派和位置派正在殊途同归**：NVIDIA 在 **`PhysX 5`** 中全面转向了 **TGS（Temporal Gauss-Seidel，时域高斯-赛德尔求解器）**，Erin Catto 在 2024 年彻底重写的 **`Box2D v3`**（及其著名的 *Solver2D* 评测对比）中也同样拥抱了 **TGS + 软约束子步化**——不再守着 $\frac{1}{60}\,\text{s}$ 的大步长死磕几十次迭代，而是把一帧切碎成多个微小子步，在每个子步里同步推进位置并温和松弛约束。理解了本书的 XPBD 子步求解器，你离看懂 `Box2D v3`、`PhysX 5` 和 `Avian` 的内核就只剩一层窗户纸了。

| 维度 | 罚函数弹簧法（Penalty） | 经典顺序冲量（`Box2D v2` / `Rapier` / `Jolt`） | 现代子步 XPBD（`Avian` / `bevy_newton`） |
| :--- | :--- | :--- | :--- |
| **核心状态量** | 力 $\mathbf{F} \to$ 加速度 $\mathbf{a}$ | 速度 $\mathbf{v}$ 与累积冲量 $j$ | 位置 $\mathbf{x}$、姿态 $\theta$ 与拉格朗日乘子 $\lambda$ |
| **穿透消除方式** | 靠下一帧大弹簧力往回顶 | 靠 Baumgarte 速度偏置或 Split Impulse 伪速度 | 当步直接在位置空间按逆质量投影推开 |
| **大步长稳定性** | 极差（刚度稍高即过冲爆炸） | 良好（Baumgarte 过大时有残余弹跳） | 极佳（隐式速度反推，天然抑制能量发散） |
| **物理刚度标定** | 直接对应胡克系数 $k$ | 软约束通常用固有频率 $\text{Hz}$ 与阻尼比标定 | 柔度 $\alpha = 1/k$（$\tilde{\alpha} = \alpha / h^2$），与帧率/子步数解耦 |
| **实现复杂度** | 极简但无法用于硬刚体 | 较重（雅可比矩阵、热启动缓存、分裂冲量） | 直观（几何投影 + 动量守恒速度反射） |

```admonish note title="XPBD 的两篇奠基文献"
如果你想对照学术原著阅读本书的代码，最核心的参考资料只有两篇，且数学符号非常平易近人：
1. Miles Macklin, Matthias Müller, Nuttapong Chentanez (2016), *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*（提出柔度 $\tilde{\alpha} = \alpha / \Delta t^2$，解决刚度依赖帧率的问题）。
2. Matthias Müller et al. (2020), *Detailed Rigid Body Simulation with Extended Position Based Dynamics*（把刚体旋转、子步循环、`solve_positions` 与 `solve_velocities` 双阶段刚体碰撞完整落地；`bevy_newton` 的主循环正是这篇论文的 2D 实现）。
```

---

## 为什么 XPBD 天生契合 Bevy 的 ECS 架构？

很多面向对象风格的物理引擎会把所有数据塞进一个庞大的 `RigidBody` 类：位置、线速度、角速度、碰撞形状指针、材质、岛标记、接触链表全挂在同一个堆分配对象上。求解器遍历时指针满天飞，CPU 缓存命中率惨不忍睹。

而在 XPBD 里，整个模拟步被拆成了几段职责极其纯粹的数据流水线——有的阶段只读写位置和速度，有的阶段只读碰撞几何生成接触点，有的阶段只根据接触法线修正速度。这恰恰就是 **ECS（Entity-Component-System，实体-组件-系统）** 最擅长表达的结构：

- **实体（Entity）** 只是一个轻量级整数 ID；
- **组件（Component）** 是扁平的纯数据切片：`Pos(Vec2)`、`PrevPos(Vec2)`、`Rot`、`Vel(Vec2)`、`Mass(f32)`、`Restitution(f32)` 各自连续排列在 Bevy 的 Archetype 内存表里；
- **系统（System）** 是按严格顺序执行的函数，只向调度器声明自己需要访问的那三四个组件切片。

![ECS 与 XPBD 固定时间步流水线](images/svg/ecs-xpbd-pipeline.svg)

在 `bevy_newton` 中，我们把这套流水线挂载在 Bevy 的 **`FixedUpdate`** 固定时间步调度器上（默认 `DELTA_TIME = 1.0 / 60.0` 秒），并在每个固定帧内部驱动一个专用的子步调度器 `PhysicsSubstepSchedule` 循环执行 `N` 次（默认 `DEFAULT_SUBSTEPS = 12`，即单子步时长 $\Delta t_{\text{sub}} = \frac{1}{720}\,\text{s}$）：

```mermaid
flowchart TD
    subgraph Frame["FixedUpdate 固定帧流水线 (dt = 1/60 s, 门控: physics_should_run)"]
        direction LR
        Broad["PhysicsSet::Broadphase<br/>update_aabbs →<br/>collect_collision_pairs"] --> SubLoop["PhysicsSet::Substeps<br/>run_substep_schedule<br/>(循环 N 次)"] --> Sync["PhysicsSet::SyncTransforms<br/>sync_transforms &<br/>consume_step_once"]
    end

    subgraph Substep["PhysicsSubstepSchedule (单次子步 sub_dt = dt / N)"]
        direction LR
        S1["① integrate<br/>预测 Pos<br/>存 PreSolveVel"] --> S2["② solve_positions →<br/>solve_distance_joints<br/>消穿透 + 静摩擦 + 关节"] --> S3["③ update_velocities<br/>(Pos - PrevPos) / sub_dt<br/>隐式速度反推"] --> S4["④ solve_velocities<br/>弹性恢复反弹<br/>+ 动摩擦阻尼"]
    end

    Frame -. "每帧循环执行 N 个子步" .-> Substep
```

看一眼这张流程图，整个引擎的骨架就已经一目了然了：

1. **物理状态与渲染 `Transform` 彻底解耦**：物理计算全程在紧凑的 2D 组件 `Pos(Vec2)` 和 `Rot { cos, sin }` 上跑，完全不碰 Bevy 渲染层庞大的 3D `Transform`（含 `Vec3` 位移、`Quat` 四元数和 `Vec3` 缩放）。直到 12 个子步全部算完，`sync_transforms` 才一次性把最终的 2D 坐标和朝向写回 `Transform`。这不仅省掉了大量无谓的 3D 数学开销，将来如果想做高刷新率屏幕的帧间插值渲染，也只需要改 `sync_transforms` 一个系统。
2. **宽相收集在帧级、窄相求解在子步级**：每帧开头算一次扩张包络盒 `Aabb` 并筛出潜在碰撞对 `CollisionPairs`，随后 12 个微小子步只在这批候选对上高速迭代 `integrate -> solve_positions -> update_velocities -> solve_velocities`。

---

## 从 Bevy 0.6/0.7 到 Bevy 0.20：现代架构迁移对照

如果你之前读过 Johan Helsing 2022 年的原版文章，并尝试在今天的 Rust 工具链上照着敲代码，编译器大概会在前十行就报出一屏幕错误。四年来 Bevy 经历了数次脱胎换骨的 API 演进，`bevy_newton` 直接建立在最新的 **Bevy `0.20`（Rust 2024 Edition）** 之上。

下面这张对照表列出了最关键的五处现代化改造，方便老读者迅速对齐坐标：

| 模块功能 | 2022 原版教程（Bevy 0.6 / 0.7） | 本书 `bevy_newton`（Bevy 0.20） | 演进带来的实际收益 |
| :--- | :--- | :--- | :--- |
| **固定时间步与子步** | 手写 `SystemStage::parallel()` + `FixedTimestep` 运行条件 | 原生 `FixedUpdate` + `Time::<Fixed>` + 自定义 `#[derive(ScheduleLabel)] PhysicsSubstepSchedule` | 帧率累积器由引擎内核接管，子步本身也是标准 Bevy Schedule，系统解耦清晰 |
| **实体生成与组件依赖** | `.spawn_bundle(PbrBundle { .. }).insert_bundle(ParticleBundle { .. })` | 元组直接 `commands.spawn((..))` + **Required Components** `#[require(Pos, PrevPos, Mass, ..)]` | 挂一个 `DynamicBody` 自动补齐全部物理状态组件，告别漏挂组件导致的静默失效 |
| **成对实体可变查询** | `unsafe { query.get_unchecked(a) }` 手写裸断言 | 100% 安全 Rust：`query.get_many_mut([entity_a, entity_b])` | 编译期与运行期双重保证无别名可变借用，**全库零 `unsafe` 代码块** |
| **2D 图形渲染** | 借用 3D `PbrBundle` + `Icosphere` + 无光照 `StandardMaterial` 凑合画圆 | 原生 2D 管线：`Camera2d` + `Mesh2d(meshes.add(Circle::new(r)))` + `MeshMaterial2d` | 真正的正交 2D 渲染，无需生成 3D 法线切线，启动与渲染开销大幅降低 |
| **调试器与状态检视** | 依赖第三方 `bevy_editor_pls`（常因版本滞后无法编译） | 原生 `Gizmos` 矢量线框/法线箭头 + `serde_json` 确定性场景快照存取（`NewtonDebugPlugin`） | 零外部编辑器依赖，随时按空格暂停、`S` 单步推进、`K`/`L` 存档读档复现任意碰撞帧 |

```admonish tip title="同时支持 Required Components、Builder 与 Bundle"
Bevy `0.20` 的 `#[require(...)]`（必需组件）机制非常适合定制实体：只要给实体插入 `DynamicBody` 和 `CircleCollider::new(0.5)`，Bevy 会自动为你补上默认初始化的 `Pos`、`PrevPos`、`Vel`、`Mass`、`Restitution`、`Friction` 等全套底层组件。而在需要指定初速度并自动换算 `PrevPos`、或者按几何尺寸自动计算转动惯量 `MomentOfInertia` 时，`bevy_newton` 也提供了链式构造器（`DynamicCircleBuilder`、`DynamicBoxBuilder`）和经典 `ParticleBundle`，我们在第 01 章和第 05 章会分别体会它们的手感。
```

![Bevy 0.20 扁平 ECS 组件表内存布局与 Required Components 自动展开示意](images/svg/ecs-component-storage.svg)

---

## 全书八章路线图：每一步解决一个真实的物理故障

我们不会在第一章就把所有最终组件一股脑倒给你，而是严格按照“先跑通最简闭环 $\to$ 暴露物理缺陷 $\to$ 推导数学补丁 $\to$ 升级代码”的节奏推进。每一章都有对应的独立可运行示例（位于 `examples/` 目录）：

1. **第 01 章：小球碰撞与 XPBD 核心循环**（`part1_ball_collisions`）
   从单个受重力下落的质点出发，搭建 `Pos` / `PrevPos` 预测—修正闭环；推导双球重叠检测、按逆质量 $w_i = 1/m_i$ 分配位移，以及为什么必须用 `PreSolveVel` 单独跑一遍速度求解才能做出守恒动量的弹性碰撞。
2. **第 02 章：静态刚体、AABB 与弹珠倾泻**（`part2_static_boxes`）
   为什么墙壁和地板应该用逆质量 $w = 0$（`StaticBody`）而不是 `f32::INFINITY`？一步步推导圆形对轴对齐矩形（`BoxCollider`）的边界夹紧（Clamping）几何，重点攻克圆心高速穿入矩形内部时的浅轴逃逸算法，并搭出经典的“弹珠倾泻（Marble Pour）”场景。
3. **第 03 章：堆叠稳定性与子步求解**（`part3_stacking`）
   把十个球竖着叠成高塔，60 Hz 单步求解下塔底立刻被压扁抖动。深入剖析高斯-赛德尔逐对求解的信息传播延迟，用 `PhysicsSubstepSchedule` 将单帧切分为 12 个微小子步，让高塔稳如磐石。
4. **第 04 章：动态矩形与分离轴定理（SAT）**（`part4_dynamic_boxes`）
   让箱子也动起来！推导二维分离轴定理（SAT）的 4 轴投影重叠检测与 Sutherland-Hodgman 接触边裁剪，统一处理圆—圆、圆—箱、箱—箱三类碰撞对。
5. **第 05 章：二维旋转动力学与刚体构造器**（`part5_spinning`）
   不会旋转的箱子撞击边角时像冰球一样平移，假得一眼就能看穿。引入二维单位旋量 `Rot { cos, sin }`、转动惯量 $I$、力臂叉乘 $\mathbf{r} \times \mathbf{n}$ 与广义逆质量，让偏心撞击自然激发旋转翻滚。
6. **第 06 章：物理调试器、单步执行与快照回放**（`part6_debugging`）
   60 帧一闪而过的法线符号 bug 靠 `println!` 根本抓不住。用 Bevy 原生 `Gizmos` 画出碰撞框、速度矢量与接触法线，结合运行条件实现暂停、逐帧单步、鼠标拖拽发射刚体与 JSON 现场快照存取。
7. **第 07 章：库仑静摩擦与动摩擦求解**（`part7_friction`）
   没有摩擦力的世界像涂满了润滑油，斜坡上的木块永远停不住。在位置阶段引入受库仑摩擦锥 $|\Delta \lambda_t| \le \mu_s \lambda_n$ 约束的切向纠偏实现零滑移静摩擦锁死，在速度阶段补上动摩擦冲量衰减。
8. **第 08 章：柔度约束（Compliance）与引擎架构演进**（`part8_joints_compliance`）
   亮出 **X**PBD 中那个 `X` 的真正威力：用 $\tilde{\alpha} = \alpha / \Delta t^2$ 实现帧率无关的软硬距离关节（悬索桥与钟摆），并展望空间哈希宽相加速、休眠岛（Island Sleeping）、连续碰撞检测（CCD）以及通往工业级引擎 **Avian** 的演进之路。

---

## 动手热身：跑通工作区与最小示例

进入第一章推导之前，先确认本地工具链能顺利编译运行 `bevy_newton`。进入项目根目录执行测试与最简示例：

```bash
# 运行全部无头物理集成测试（自由落体、动量守恒、堆叠、旋转、静摩擦等）
cargo test

# 启动 30 行极简快速上手窗口
cargo run --example simple
```

打开 `examples/simple.rs`，可以看到在 Bevy `0.20` 中挂载 `NewtonPlugin`、搭一块静态底板并扔下一颗弹性小球只需不到四十行代码：

```rust
use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    commands.spawn((
        Camera2d,
        Projection::Orthographic(OrthographicProjection {
            scale: 0.02,
            ..OrthographicProjection::default_2d()
        }),
    ));

    // 静态地板 (w = 0)
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(14.0, 0.8))),
        MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
        StaticBoxBuilder::from_wh(14.0, 0.8)
            .pos(Vec2::new(0.0, -3.5))
            .build(),
    ));

    // 受重力下落并弹跳的小球
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.5))),
        MeshMaterial2d(materials.add(Color::srgb(0.22, 0.78, 0.96))),
        DynamicCircleBuilder::new(0.5)
            .pos(Vec2::new(-1.5, 3.0))
            .vel(Vec2::new(1.2, 0.0))
            .restitution(0.75)
            .build(),
    ));
}
```

```admonish warning title="建议开启编译优化（特别是 Debug 模式运行多刚体场景时）"
物理模拟与 Bevy 渲染对浮点运算吞吐量比较敏感。如果在后续弹珠倾泻或高塔堆叠示例中觉得纯 Debug 构建帧率偏低，可以加上 `--release` 运行（例如 `cargo run --release --example part2_static_boxes`），或者在 `Cargo.toml` 中为依赖项配置 `[profile.dev.package."*"] opt-level = 3`。
```

### 课后思考与小实验

1. **手算临界刚度**：回到前面的罚函数弹簧算例。如果我们坚持不用子步、保持 $\Delta t = \frac{1}{60}\,\text{s}$ 不变，为了满足稳定性上限 $\Delta t < \frac{2}{\sqrt{k/m}}$（取 $m = 1.0\,\text{kg}$），弹簧刚度 $k$ 最大不能超过多少 $\text{N/m}$？在这个最大安全刚度下，一个 $10\,\text{kg}$ 的重球静止放在地板上，会往下陷多少毫米？
2. **观察固定时间步与渲染帧率的分离**：打开 `examples/simple.rs`，在 `.add_plugins((DefaultPlugins, NewtonPlugin))` 后面补上一行 `.insert_resource(Time::<Fixed>::from_seconds(1.0 / 10.0))`（覆盖 `NewtonPlugin` 内部默认注册的 `1.0 / 60.0`，让物理每秒只跑 10 步，而渲染窗口仍保持 60+ FPS）。观察画面中小球的运动为什么会出现“阶梯状跳动”？进一步思考：在默认 `SubstepCount(12)` 下，`PrevPos` 存的是**第 12 个子步**的起点而非整帧起点——如果想用 `Time::<Fixed>::overstep_fraction()` 在 `sync_transforms` 里做完整的帧间平滑插值，除了把子步设为 `SubstepCount(1)` 之外，在开启多子步时应该在 `run_substep_schedule` 之前额外保存一个什么样的帧级位置快照组件（例如 `FramePrevPos`）？

带着这两个问题，我们翻开第一章，亲手把第一对碰撞小球写出来。
