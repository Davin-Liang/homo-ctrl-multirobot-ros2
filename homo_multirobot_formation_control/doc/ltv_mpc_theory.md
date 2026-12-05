# 输入延迟与航向耦合下全向机器人编队的时变模型预测控制

> **说明**：本文为 LTV-MPC 方法的论文风格总结稿。理论推导与仓库中独立数值仿真
> [`../ltv_mpc_sim/`](../ltv_mpc_sim/)（模型契约见 [`../ltv_mpc_sim/MODEL.md`](../ltv_mpc_sim/MODEL.md)，
> 结果见 [`../ltv_mpc_sim/RESULTS.md`](../ltv_mpc_sim/RESULTS.md)）以及 ROS 2 工程实现
> [`../src/body_ltv_mpc_6d.cpp`](../src/body_ltv_mpc_6d.cpp)、
> [`../src/formation_control_node_6d_ltv_mpc.cpp`](../src/formation_control_node_6d_ltv_mpc.cpp) 保持一致。
> 文中数值结果用于说明方法的控制效果与求解可行性，不构成严格闭环稳定性证明。

## 摘要

针对全向移动机器人 Leader–Follower 编队中，车体旋转引起的平移耦合与命令输入时延共同导致
跟踪性能退化的问题，本文研究一类带输入时延的航向耦合时变模型预测控制（linear time-varying
model predictive control, LTV-MPC）方法。首先建立以 map 系位置与偏航角、body 系速度为状态的
6D 混合非线性模型，显式刻画旋转投影 $\dot p=R(\theta)v^{\mathrm{b}}$ 引入的航向耦合项
$R(\theta)Jv^{\mathrm{b}}$；其次将纯输入时延通过命令队列增广为 27 维增广状态，并在每个预测步沿
名义轨迹做复步离散线性化，把时变偏差模型凝聚为凸二次规划（quadratic program, QP），交由
OSQP 求解器求解。与忽略航向耦合的解耦 map 系线性 MPC 相比，LTV-MPC 在 Leader 持续切向转向
场景下将位置平均绝对误差降低约 36.8%、速度平均绝对误差降低约 31.9%，且单周期平均求解时间约
38 ms，满足 20 Hz 控制周期需求。文中同时给出数值仿真与 ROS 2 工程实现的一致框架，并明确区分
模型实现正确性、数值控制效果与严格闭环稳定性三者之间的界限。

**关键词：** 模型预测控制；时变线性化；输入延迟；航向耦合；全向移动机器人；编队控制

## 1 引言

多机器人编队通过空间协同提升巡检、搬运与室内服务等任务的效率。与差速或阿克曼底盘相比，
全向移动机器人可在不改变车体朝向的条件下产生平面任意方向速度，适合狭窄空间内的协同运动；
但这一优势同时带来了建模上的困难——车体的位置运动由 body 系速度经旋转矩阵投影得到，
平移与偏航两个通道在几何上耦合，而非线性独立的双积分链。当 Follower 需要沿圆周持续转向以保持
编队时，忽略该耦合的线性模型会低估姿态变化对平移的影响，进而产生可观的跟踪误差。

另一方面，实际 `cmd_vel` 接口存在由命令传输、底层驱动与速度闭环引入的输入时延：控制器发布的
速度命令并非立即作用于底盘，而是先经过一段纯传输死区与一阶速度响应滞后。若控制器仍按无时延
模型设计，误差反馈与实际运动之间将产生相位差，导致超调增大、收敛变慢甚至失稳。速度与轮速约束
进一步限制了可行的控制动作，使得约束处理能力成为设计中的显式需求。

模型预测控制以其显式处理约束与预测优化的能力，被广泛用于全向机器人的轨迹跟踪 [1,2]。然而，
直接求解非线性模型预测控制（NMPC）在 20 Hz 的嵌入式控制周期内代价过高；而将模型完全线性化为
解耦的 map 系线性模型，虽能保持问题为凸 QP 并显著降低计算量，却丢失了航向耦合信息，在持续
转向工况下引入明显的模型失配。如何在“非线性精度”与“凸 QP 的实时可解性”之间取得平衡，是
本文关注的核心问题。

针对上述矛盾，本文采用**沿名义轨迹逐点线性化**的时变模型预测控制路线：在每个预测步用复步微分
求取非线性离散模型的局部 Jacobian，得到时变线性系统；将输入时延通过命令队列显式增广进状态；
再把整条时变预测凝聚成二次规划，保留所有输入约束，交给 OSQP 求解。该方法一方面在名义模型上
保留了航向耦合项 $R(\theta)Jv^{\mathrm{b}}$，另一方面始终保持问题的凸性，从而兼顾了建模精度与
实时求解。本文的主要工作如下：

1. 建立全向机器人 6D 混合状态模型，显式推导航向耦合 Jacobian 与一阶执行器/输入时延结构，并给出
   解析离散化与复步离散 Jacobian 的完整构造；
2. 提出“名义轨迹滚动 + 逐步线性化 + 时延增广 + 凝聚 QP”的 LTV-MPC 求解框架，明确偏差变量、
   仿射恢复与失败回退的工程语义；
3. 在独立数值仿真与 ROS 2 工程实现中统一实现上述框架，通过固定航向与切向变航向两组对照实验，
   定量验证航向耦合项对持续转向跟踪的改善，并报告求解耗时与硬实时边界。

本文其余部分组织如下：第 2 节建立问题模型；第 3 节给出 LTV-MPC 的控制器设计；第 4 节说明参考
轨迹与编队点生成；第 5 节报告数值仿真结果；第 6 节给出 ROS 2 工程实现；第 7 节总结并讨论局限。

## 2 问题描述与系统建模

### 2.1 6D 混合状态模型

考虑由 Leader 与 Follower 组成的两机器人编队。Follower 的状态取**混合表示**：位置与偏航角定义在
map 系，速度定义在 body 系，

```math
x = \bigl[p_x,\ p_y,\ \theta,\ v_x^{\mathrm{b}},\ v_y^{\mathrm{b}},\ \omega\bigr]^{\top}
  \in \mathbb R^6,
```

其中 $(p_x,p_y)$ 为 map 系位置，$\theta$ 为偏航角，$(v_x^{\mathrm{b}}, v_y^{\mathrm{b}})$ 为 body 系
线速度，$\omega$ 为角速度。控制输入为 body 系速度命令，与 `cmd_vel` 语义一致：

```math
u = \bigl[v_x^{\mathrm{c}},\ v_y^{\mathrm{c}},\ \omega^{\mathrm{c}}\bigr]^{\top} \in \mathbb R^3.
```

为书写方便，记速度向量 $\nu=[v_x^{\mathrm{b}},v_y^{\mathrm{b}},\omega]^{\top}$，其中第三分量即为
$\dot\theta$。旋转矩阵与平面旋转生成元分别记为

```math
R(\theta)=\begin{bmatrix}\cos\theta & -\sin\theta\\ \sin\theta & \cos\theta\end{bmatrix},
\qquad
J=\begin{bmatrix}0 & -1\\ 1 & 0\end{bmatrix},
\qquad
\frac{\mathrm d R(\theta)}{\mathrm d\theta}=R(\theta)J.
```

### 2.2 连续动力学与航向耦合

底盘的连续动力学由位置投影、偏航积分与一阶执行器响应组成：

```math
\dot p = R(\theta)\,v^{\mathrm{b}},
\qquad
\dot\theta = \omega,
\qquad
\dot\nu = -T^{-1}\nu + T^{-1}u_{\mathrm{d}},
\tag{1}
```

其中 $p=[p_x,p_y]^{\top}$、$v^{\mathrm{b}}=[v_x^{\mathrm{b}},v_y^{\mathrm{b}}]^{\top}$，
$T=\mathrm{diag}(\tau_x,\tau_y,\tau_\omega)$ 为各通道的一阶时间常数对角阵，
$u_{\mathrm{d}}$ 为经过纯传输时延 $T_d$ 后的实际作用命令。

式 (1) 的关键在于位置通道对偏航角的依赖：

```math
\frac{\partial \dot p}{\partial \theta}=R(\theta)\,J\,v^{\mathrm{b}},
\tag{2}
```

这一项刻画了“保持 body 速度不变、仅转动车身方向”时，map 系平移速度方向随之旋转的效应，是本文
LTV 模型与解耦 map 系线性模型之间**唯一且本质**的差异。若把 $v^{\mathrm{b}}$ 直接当作 map 系速度
处理，则式 (2) 被省略，模型仅在 $\theta$ 近似常值的工况下成立；当 Leader 沿圆周切向持续转向时，
该省略导致的失配将直接转化为平移与速度跟踪误差。第 5 节的对照实验正是围绕这一点展开。

### 2.3 连续 Jacobian 与线性化基础

在进入控制器设计之前，需要先交代 LTV-MPC 赖以工作的一个基本工具——Jacobian。所谓“时变线性化”，
就是把非线性模型 (1) 在一条名义轨迹的每个点上作一阶 Taylor 展开，用局部线性系统近似其局部行为；
而这一阶展开的系数矩阵，正是模型关于状态与输入的偏导（即 Jacobian）。因此 Jacobian 的计算精度
直接决定 LTV 预测的可靠性，是第 3 节全部推导的前提。

本节先在连续模型上给出解析 Jacobian，原因有二：其一，把式 (2) 的航向耦合项显式放进线性化框架，
直观展示“偏航角变化如何影响平移”这一耦合在矩阵中的位置；其二，作为解析基准，为第 3.1 节的离散
Jacobian 提供推导起点与校验参照——离散映射因含数值求积，其 Jacobian 需改用数值微分计算，必须有
一个独立、可解析的对象与之互验。

对式 (1) 关于状态与输入求偏导，可得连续 Jacobian 的非零块：

```math
\frac{\partial\dot p}{\partial\theta}=R(\theta)J v^{\mathrm{b}},\quad
\frac{\partial\dot p}{\partial v^{\mathrm{b}}}=R(\theta),\quad
\frac{\partial\dot\theta}{\partial\omega}=1,\quad
\frac{\partial\dot\nu}{\partial\nu}=-T^{-1},\quad
\frac{\partial\dot\nu}{\partial u}=T^{-1}.
\tag{3}
```

写成矩阵形式：

```math
A_c=\frac{\partial f}{\partial x}
=\begin{bmatrix}
0 & 0 & R(\theta)J v^{\mathrm{b}} & R(\theta) & 0\\
0 & 0 & 0 & 0 & 1\\
0 & 0 & 0 & -T^{-1} & 0
\end{bmatrix},\qquad
B_c=\frac{\partial f}{\partial u}
=\begin{bmatrix}0\\0\\T^{-1}\end{bmatrix}.
```

式 (3) 为解析结果，可直接对连续模型作中心有限差分互验。在此基础上，第 3.1 节将给出离散化后的
离散 Jacobian：由于离散映射含数值求积，其 Jacobian 改用复步微分计算，并独立以中心有限差分逐元素
验证，从而保证数值实现与本节解析推导的一致性。

## 3 LTV-MPC 控制器设计

连续模型无法直接用于数字控制，本节按“离散化 → 时延增广 → 名义滚动与线性化 → 凝聚 QP”的顺序
构造控制器，各步骤之间以统一的偏差变量衔接。

### 3.1 离散化

设采样周期 $dt=1/\mathrm{control\_rate}$（默认 20 Hz，$dt=0.05$ s），并假定一个采样区间内队首命令
保持常值（零阶保持，ZOH）。由于一阶响应是线性的，速度与偏航通道存在解析 ZOH 解：

```math
\nu(t+s) = u_{\mathrm{d}} + e^{-sT^{-1}}\bigl(\nu_k - u_{\mathrm{d}}\bigr),
\tag{4a}
```

```math
\theta(t+s) = \theta_k + u_{\mathrm{d},\omega}\,s
             + \tau_\omega\bigl(\omega_k - u_{\mathrm{d},\omega}\bigr)\bigl(1-e^{-s/\tau_\omega}\bigr),
\tag{4b}
```

其中 $u_{\mathrm{d},\omega}$ 为队首命令的角速度分量。位置通道的积分

```math
p_{k+1}=p_k+\int_0^{dt} R\bigl(\theta(t+s)\bigr)\,v^{\mathrm{b}}(t+s)\,\mathrm ds
```

因被积函数含旋转矩阵与指数衰减的乘积而无闭式初等表达式，故采用 5 点 Gauss–Legendre 求积数值计算。
因此，整个非线性离散映射 $f_d(x,u_{\mathrm{d}})$ 中，只有速度、角速度与偏航积分是解析更新，映射
本身不称为“精确 ZOH”。离散映射内部不折卷（wrap）偏航角，以保持连续可微性；仅在构造误差与输出
指标时执行 $\mathrm{wrap\_to\_pi}$。

离散 Jacobian $A_d\in\mathbb R^{6\times6}$、$B_d\in\mathbb R^{6\times3}$ 用复步微分求取，复步长取
$h=10^{-20}$：

```math
A_d[:,j]=\frac{\operatorname{Im}\bigl(f_d(x+ih e_j, u_{\mathrm{d}})\bigr)}{h},\qquad
B_d[:,j]=\frac{\operatorname{Im}\bigl(f_d(x, u_{\mathrm{d}}+ih e_j)\bigr)}{h}.
\tag{5}
```

复步微分不存在有限差分的减性对消，精度接近机器精度，从而保证时变线性化模型的 Jacobian 可靠。

### 3.2 输入时延增广

记名义纯时延为 $T_d$、名义步数 $d=\mathrm{round}(T_d/dt)$。默认 $T_d=0.35$ s、$dt=0.05$ s，故
$d=7$。控制器维护一个“已发布 body 命令”队列，按最旧到最新排列：

```math
h_k = \bigl[u[k-d],\ u[k-d+1],\ \dots,\ u[k-1]\bigr] \in \mathbb R^{3d}.
```

其语义为：区间 $[k,k+1)$ 使用队首 $h_k[0]$ 作用，区间结束后左移队列并将新命令 $u[k]$ 追加至队尾。
由此，$u[k]$ 首次在 $[k+d,k+d+1)$ 作用，并首次反映在状态 $x[k+d+1]$ 中。需要强调的是，该队列仅
维护“已发布命令”；物理对象（真实底盘或仿真延迟节点）拥有独立队列，两者不复用状态，控制器预测
的增广状态绝不回写真实对象。

将队列并入状态，得到增广状态 $z=[x;\,h]\in\mathbb R^{6+3d}=\mathbb R^{27}$。结合式 (5) 的离散
Jacobian，增广递推可写为

```math
z_{k+1} =
\begin{bmatrix}
A_d & [B_d\ \ 0\ \cdots\ 0]\\
0   & S
\end{bmatrix} z_k
+
\begin{bmatrix}0\\ \vdots \\ 0\\ I_3\end{bmatrix} u_k,
\qquad
S=
\begin{bmatrix}
0 & I_3 & & & \\
  & 0 & I_3 & & \\
  &   & \ddots & \ddots & \\
  &   &        & 0 & I_3\\
  &   &        &   & 0
\end{bmatrix},
\tag{6}
```

即状态 $x$ 受队首 $h[0]$ 驱动（$B_d$ 置于 $A_z$ 的 $(0,6)$ 块），队列整体左移（$S$），新命令 $u_k$
进入队尾（$B_z$ 底块为 $I_3$）。当 $d=0$ 时退化为 $A_z=A_d,\ B_z=B_d$。

### 3.3 名义轨迹滚动与逐步线性化

在每个采样周期，控制器先构造名义命令序列：首次求解时用前馈命令初始化；后续周期将上一周期最优
序列左移一项，末端追加前馈命令。随后从**当前实测状态 $x_k$ 与实测队列 $h_k$** 出发，用非线性离散
模型滚动 $N$ 步（默认 $N=20$），得到一条与当前真实状态严格对齐的名义轨迹
$\{\bar x_j,\bar h_j,\bar u_j\}_{j=0}^{N}$。这一步使名义轨迹不随预测逐步漂移累积。

在每个名义点 $(\bar x_j,\bar u_j)$ 用式 (5) 求离散 Jacobian 并按式 (6) 增广，得到时变序列
$A_z[j],B_z[j]$。定义偏差变量

```math
\delta z_j = z_j-\bar z_j,\qquad \delta u_j = u_j-\bar u_j,
```

则由局部线性化得 **LTV 偏差递推**

```math
\delta z_{j+1} = A_z[j]\,\delta z_j + B_z[j]\,\delta u_j,
\qquad \delta z_0 = 0,
\tag{7}
```

其中 $\delta z_0=0$ 是因为当前名义增广状态等于当前真实增广状态。代价与约束中的绝对量一律由
“名义 + 偏差”恢复，从而既不遗漏仿射项，也不把偏差方程误作绝对状态方程。本文采用**单次轨迹
线性化**而非迭代线性化：只有实验显示开环多步预测误差明显超过容差时，才将迭代线性化（NMPC）
列为后续工作。

### 3.4 凝聚与时变 QP

把式 (7) 沿时域展开并凝聚，得到关于初始增广状态与控制序列的线性映射：

```math
X = \Phi\,z_0 + \Gamma\,U,
\qquad
X=[x_1;\dots;x_N]\in\mathbb R^{6N},\quad
U=[u_0;\dots;u_{N-1}]\in\mathbb R^{3N}.
\tag{8}
```

由于 $\delta z_0=0$，预测偏差满足 $\delta X=\Gamma\,\delta U$，绝对预测由
$x_j=\bar x_j+\delta x_j$、$u_j=\bar u_j+\delta u_j$ 恢复。

取二次型代价：

```math
\begin{aligned}
J=\ &\sum_{j=1}^{N-1}\bigl\|x_j-x_{\mathrm{ref},j}\bigr\|_Q^2
+\bigl\|x_N-x_{\mathrm{ref},N}\bigr\|_{Q_f}^2\\
&+\sum_{j=0}^{N-1}\bigl\|u_j-u_{\mathrm{ref},j}\bigr\|_R^2
+\sum_{j=0}^{N-1}\bigl\|u_j-u_{j-1}\bigr\|_{R_\delta}^2,
\end{aligned}
\tag{9}
```

其中 $u_{-1}$ 取上一周期实际发布的 body 命令，$x_{\mathrm{ref},j},u_{\mathrm{ref},j}$ 为第 4 节生成
的参考轨迹与前馈命令。约束方面，body 命令幅值约束始终作为硬约束：

```math
\bigl|u_{\mathrm{body},j}\bigr|\le u_{\max},
\tag{10}
```

相邻命令变化率约束与实际速度变化率约束作为可选硬约束，可由开关独立启用。将式 (8)–(10) 代入，
整理为标准凸 QP：

```math
\min_{\delta U}\ \tfrac12\,\delta U^{\top}H\,\delta U + g^{\top}\delta U
\qquad\text{s.t.}\quad l \le C\,\delta U \le r,
\tag{11}
```

其中 Hessian 与线性项分别为

```math
H=2\bigl(\Gamma^{\top}\bar Q\,\Gamma+\bar R+D^{\top}\bar R_\delta D\bigr),
\qquad
g=2\bigl(\Gamma^{\top}\bar Q\,\delta x_{\mathrm{err}}+\bar R\,\delta u_{\mathrm{err}}
+D^{\top}\bar R_\delta\,s_{\mathrm{off}}\bigr),
```

$D$ 为一阶差分矩阵，$\delta x_{\mathrm{err}}=\bar x-x_{\mathrm{ref}}$、
$\delta u_{\mathrm{err}}=\bar u-u_{\mathrm{ref}}$，$\bar Q,\bar R,\bar R_\delta$ 为分块对角权矩阵，
末步状态权重取 $Q_f$。

### 3.5 求解与失败回退

式 (11) 由 OSQP 求解器求解，每个预测周期复用固定的稀疏结构，仅更新 Hessian（上三角）、线性代价与
边界，并以上一周期的最优偏差 `last_delta` 作 warm start。收敛判据为：状态码为 SOLVED 或
SOLVED_INACCURATE、解全有限、且最大约束违反不超过 $10\,\epsilon_{\mathrm{abs}}$。

值得注意的是，前 $d$ 个预测区间的实际作用命令已由历史队列决定，当前新命令无法回溯修正；若历史段
使硬约束不可行或求解失败，控制器发布**上一条合法 body 命令**并标记回退，避免输出非法或发散命令。
初始化命令为零，上一条合法命令始终满足幅值约束，因此回退命令总是可行。

## 4 参考轨迹与编队点生成

Follower 的编队目标为 Leader 位置叠加一个 map 系固定偏移 $o_{\mathrm{map}}$：

```math
p_{\mathrm{ref}}=p_{\mathrm{leader}}+o_{\mathrm{map}}.
```

候选 $o_{\mathrm{map}}$ 取 Leader 周围半径 $r$（默认 1.0 m）圆上的 $m_p=4$ 个离散多边形顶点，由
切换逻辑按容差 $tol$ 迟滞在线选择，避免频繁跳变。数值仿真中，试次开始时选定离初始 Follower 最近的
候选点并在整个试次内固定，以保证指标口径一致。

参考域由 Leader 状态常速度外推得到。对 $k=0,\dots,N$，记 $t=k\,dt$，则

```math
\theta_{\mathrm{ref},k}=\theta_{\mathrm{leader}}+\omega_{\mathrm{leader}}\,t,
\qquad
p_{\mathrm{ref},k}=p_{\mathrm{leader}}+v_{\mathrm{map,leader}}\,t+o_{\mathrm{map}},
```

body 系速度参考为 $v_{\mathrm{body,ref},k}=R(\theta_{\mathrm{ref},k})^{\top}v_{\mathrm{map,leader}}$，
角速度参考为 $\omega_{\mathrm{ref},k}=\omega_{\mathrm{leader}}$。航向参考始终在名义连续航向附近展开
（$\mathrm{align\_angle}$），以避免 $\pm\pi$ 跳变。

前馈命令进一步按一阶响应与纯时延对齐：将前馈序列提前 $T_d$ 秒（仅当输入时延建模开启时），即

```math
u_{\mathrm{ff},k}=\bigl(R(\theta_{\mathrm{ref}}(t_k+T_d))^{\top}v_{\mathrm{map,leader}},\
\omega_{\mathrm{leader}}\bigr),\qquad t_k=k\,dt.
```

前馈只作为式 (9) 中的软代价参考 $u_{\mathrm{ref}}$，硬约束仍由 QP 保证，不宣称
$u_{\mathrm{ref}}=\nu_{\mathrm{ref}}$ 为精确关系。

## 5 数值仿真验证

为量化航向耦合项的价值，本文在独立 Python 数值仿真（不依赖 ROS 2/Gazebo）中，将上述 body 系
LTV-MPC 与一个**解耦 map 系线性 Delay-Aware MPC** 基准置于同一个非线性 body 系延迟对象上公平
对比。基准模型为

```math
\dot q = \nu^{\mathrm{map}},
\qquad
\dot\nu^{\mathrm{map}} = -T^{-1}\nu^{\mathrm{map}} + T^{-1}u^{\mathrm{map}}(t-T_d),
```

它与 LTV 使用相同的 7 步时延、权重结构、预测域与 OSQP 求解，但位置模型不含航向耦合。每个候选 map
命令按名义发布航向线性转换为 body 命令以施加统一的 body 幅值约束；首条最优命令按当前真实航向转为
body `cmd_vel` 后进入统一真实对象。延迟后航向变化造成的 map 运动误差即基准模型的真实失配，也是
LTV 模型要消除的误差来源。

实验场景为：Leader 沿半径 2 m、速度 0.45 m/s 的圆周运动；Follower 初态 $(3.8,-0.5,-0.5,0,0,0)$；
固定 map 偏移 $[-1,0]$ m；命令上限 $[1.0,1.0,0.8]$；$\tau=0.43$ s、$T_d=0.35$ s；仿真时长 60 s；
为与既有 Artstein 控制条件对齐，公平对比关闭额外变化率硬约束。数值结果如表 1 所示。

**表 1　固定航向与切向变航向场景下的闭环跟踪指标**

| 场景 | 控制器 | 位置 MAE (m) | 航向 RMS (rad) | map 速度 MAE (m/s) | 末 10 s 位置 MAE (m) |
| --- | --- | ---: | ---: | ---: | ---: |
| 固定航向 | map 基准 | 0.1307 | 0.0600 | 0.0561 | 0.0000447 |
| 固定航向 | body LTV-MPC | 0.1309 | 0.0598 | 0.0537 | 0.0000446 |
| 切向变航向 | map 基准 | 0.2106 | 0.4084 | 0.0809 | 0.0639 |
| 切向变航向 | body LTV-MPC | 0.1331 | 0.4084 | 0.0551 | 约数值零 |

由表 1 可见：在固定航向场景下，两控制器性能几乎一致（位置 MAE 0.1307 与 0.1309），说明航向近似
不变时耦合项贡献甚微，这与此前对式 (2) 的分析一致；而在 Leader 沿圆周切向持续转向的变航向场景下，
LTV-MPC 的位置 MAE 较 map 基准降低约 36.8%、map 速度 MAE 降低约 31.9%，位置、航向与速度误差在
约 7.2 s 后同时保持在 0.02 阈值内。该差异直接归因于 LTV 模型保留的 $R(\theta)Jv^{\mathrm{b}}$ 项，
定量印证了航向耦合对持续转向跟踪的重要性。

计算开销方面，$N=20$ 时 LTV-MPC 的 OSQP 平均求解时间约 0.45 ms，单周期总时间均值约 38 ms、最大约
70–98 ms，1200 个周期中约 19–21 个超过 50 ms；map 基准因模型线性固定、矩阵可缓存，总周期均值仅约
3.28 ms。这表明 Python 实现的 LTV-MPC 平均满足 20 Hz 预算，但尚未达到最坏情况硬实时要求。

## 6 ROS 2 工程实现

为验证上述方法在真实数据链路下的可行性，本文在 ROS 2 中实现了无 ROS 依赖的核心类 `BodyLtvMpc`
（[`../include/homo_multirobot_formation_control/body_ltv_mpc_6d.hpp`](../include/homo_multirobot_formation_control/body_ltv_mpc_6d.hpp)、
[`../src/body_ltv_mpc_6d.cpp`](../src/body_ltv_mpc_6d.cpp)），它与数值仿真中的控制器一一对应，并由
独立单元测试 `test_body_ltv_mpc_6d` 验证。控制节点
[`formation_control_node_6d_ltv_mpc`](../src/formation_control_node_6d_ltv_mpc.cpp) 负责状态采集、
参考生成与命令后处理。

节点按 20 Hz 定时器周期执行：先经状态源采集 Leader/Follower 的 6D 状态（支持 `ekf_tf`、`mocap`、
`sim_odom` 三种），选择离散编队点，再由第 4 节的方法生成参考域，随后调用 `BodyLtvMpc::solve` 求解
QP。QP 输出的 body 系命令在发布前依次经过幅值外限幅、最小命令速度修正与三轮全向逆运动学轮速缩放
（轮半径 0.03 m、底盘半径 0.11 m、单轮 $\omega_{\max}=20$ rad/s）。需要强调，**缩放后的实际发布命令
必须回写延迟历史**（`push_applied_command`），否则控制器内部队列与实际执行命令不一致，将引入隐藏的
模型失配。

仿真模式下，`use_motor_delay:=true` 使控制器发布到 `cmd_vel_raw`，由延迟节点注入一阶滞后与纯传输
时延后转发到 `cmd_vel`。控制器模型假设的 $\tau,\tau_{\mathrm{yaw}},T_d$ 必须与延迟节点的
`motor_tau/transport_delay` 保持一致，否则即为模型失配。节点按秒输出 `LTV_DIAG`（求解耗时、迭代数、
命令、轮速缩放系数、约束违反量）与 `DIAG`（实际控制频率、Leader/EKF 数据新鲜度）两级诊断。

## 7 结论与展望

本文针对全向机器人 Leader–Follower 编队中的航向耦合与输入时延问题，提出并实现了带输入时延的
航向耦合 LTV-MPC。该方法通过 6D 混合状态建模显式保留旋转投影耦合项，通过命令队列增广显式刻画
纯输入时延，通过名义轨迹滚动与复步离散线性化将非线性预测问题凝聚为时变凸 QP。数值结果表明，在
Leader 持续切向转向场景下，LTV-MPC 相对解耦 map 系基准显著降低位置与速度跟踪误差，且单周期求解
耗时满足 20 Hz 平均预算。

必须指出，本文结论应严格区分三个层面：模型与实现的正确性通过单元测试与解析对照验证；数值控制效果
由第 5 节实验给出；而严格闭环稳定性尚需进一步证明。当前工作亦未覆盖单轮约束写入 QP、力矩/完整
动力学、Tube MPC 鲁棒化、外部扰动与状态估计误差等，也未实现迭代线性化（NMPC）。此外，Python 实现
尚未满足最坏情况硬实时要求，需结合 C++ 工程实现（其线性化与凝聚结构已与数值仿真对齐）进一步评估
嵌入式部署下的最坏执行时间。上述问题构成后续工作的方向。

## 参考文献

[1] C. Wang, X. Liu, X. Yang, F. Hu, A. Jiang and C. Yang, “Trajectory Tracking of an
Omni-Directional Wheeled Mobile Robot Using a Model Predictive Control Strategy,” *Applied
Sciences*, vol. 8, no. 2, 231, 2018. DOI: 10.3390/app8020231.

[2] Z. Zeng, H. Lu and Z. Zheng, “High-speed trajectory tracking based on model predictive
control for omni-directional mobile robots,” in *Proc. Chinese Control and Decision Conference
(CCDC)*, 2013. DOI: 10.1109/CCDC.2013.6561493.
