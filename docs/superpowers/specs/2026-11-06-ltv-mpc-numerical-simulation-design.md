# 航向耦合 Delay-Aware LTV-MPC 数值仿真设计

## 1. 目标与边界

在 `homo_multirobot_formation_control/ltv_mpc_sim/` 新建独立 Python 数值仿真，比较：

1. 现有思路对应的 map 系解耦 Delay-Aware MPC；
2. 显式包含 body/map 航向耦合的 Delay-Aware LTV-MPC。

两者必须使用相同的非线性 Follower 被控对象、解析 Leader 轨迹、固定 map 系编队点、初始状态、body 命令约束、输入延迟、一阶响应和评价函数。现有 `mpc_sim/`、ROS 2 控制节点、Gazebo、HPC/Artstein/HOCBF、轮速模型及当前实验结果不修改。

本阶段验证数学模型、软件实现、数值控制效果和 50 ms 周期内的求解可行性，不给出严格闭环稳定性保证，不开发 NMPC、Tube MPC、单轮约束或完整动力学。

## 2. 现有实现审阅结论

仓库中可复用和需要区分的内容如下：

- `mpc_sim/` 已提供 Python map 系线性误差对象、CVXPY/OSQP 控制器、场景、报告和测试，但默认 `Td=0.30 s`、`d=6`，且平移与偏航完全解耦。
- C++ `DelayAwareMpc6D` 使用 map 系 6D 一阶模型、直接 OSQP、`Td=0.35 s`、`d=7`、`N=20`，并缓存固定预测矩阵。它不包含航向耦合。
- 现有 `MapPolygonTargetSelector` 可在线切换候选点；本仿真只在试次初始化时选择一次并保持固定。
- 当前控制器参数提供初值：`dt=0.05 s`、`Td=0.35 s`、`tau=[0.43,0.43,0.43] s`、`N=20`、body 命令上限 `[0.45,0.45,0.8]`、每周期命令增量上限 `[0.1,0.1,0.1]`。实际通道变化率约束 `[0.6,0.6,1.0]` 明确标记为独立数值仿真初值，并通过专项约束实验评估。
- 当前工作树权重初值为 `Q=[80,80,16,8,8,4]`、`Qf=[400,400,60,14,14,7]`、`R=[0.18,0.18,0.10]`、`R_delta=[1.8,1.8,0.7]`。这些值是数值仿真起点，不预设为最终最优整定。
- 现有论文指标代码按全程和末 10 s 统计位置 MAE、航向 RMS 和 map 速度差 MAE。本仿真沿用该口径，但位置误差始终针对初始化选定的固定候选点，禁止逐时刻重新选择最近点。

## 3. 目录与模块边界

```text
homo_multirobot_formation_control/ltv_mpc_sim/
├── config/default.yaml       # 唯一默认实验配置
├── config.py                 # 配置加载、校验和快照
├── transforms.py             # 旋转、角度展开与误差归一化
├── dynamics.py               # 连续模型、离散对象和高精度参考积分
├── delay.py                  # 整数/分数时延队列
├── linearization.py          # 连续与离散 Jacobian
├── prediction.py             # 增广模型和凝聚预测
├── qp.py                     # 直接 OSQP 工作区与计时
├── controllers.py            # map 基准和 body LTV-MPC
├── reference.py              # Leader、固定编队点和前馈参考
├── simulation.py             # 独立真实对象闭环时序
├── reporting.py              # 指标、CSV、Markdown 和绘图
├── run_experiments.py        # 单命令实验入口
├── MODEL.md                  # 数学模型、索引和局限
├── README.md                 # 安装、测试和运行方法
└── tests/                    # 自动化正确性测试
```

控制器、被控对象、参考生成和评价互不共享可变状态。两种控制器分别运行独立试次，但使用同一套不可变场景和对象配置。

## 4. 非线性对象与离散化

状态与命令为

```text
x = [px, py, theta, vx_body, vy_body, omega]
u = [vx_cmd_body, vy_cmd_body, omega_cmd]
```

连续模型为

```text
p_dot     = R(theta) v_body
theta_dot = omega
nu_dot    = -T^-1 nu + T^-1 u_delayed
```

连续状态 Jacobian 的非零块为

```text
d(p_dot)/d(theta) = R(theta) J v_body
d(p_dot)/d(v_body) = R(theta)
d(theta_dot)/d(omega) = 1
d(nu_dot)/d(nu) = -T^-1
```

输入 Jacobian 的速度块为 `T^-1`。

一个采样区间内队首命令 `u_d` 保持常值。速度与航向使用解析式：

```text
nu(t+s) = u_d + exp(-s T^-1) (nu_k - u_d)
theta(t+s) = theta_k + u_d,w s
             + tau_w (omega_k-u_d,w) (1-exp(-s/tau_w))
```

位置更新计算

```text
integral_0^dt R(theta(t+s)) v_body(t+s) ds
```

并采用固定节点 Gauss–Legendre 求积。只有速度响应、角速度和航向积分是解析更新；整个非线性离散系统不称为“精确 ZOH”。测试中使用高容差 `solve_ivp` 作为独立参考。

离散映射 `f_d(x,u_d)` 不在内部 wrap 航向，保持连续航向以支持求导。离散 Jacobian `A_d`、`B_d` 使用复步微分计算，并以中心有限差分逐元素验证。跟踪误差和输出指标才执行 `wrap_to_pi`。

## 5. 输入时延语义

名义延迟为 `Td=0.35 s`、`dt=0.05 s`、`d=7`。控制器求解前的实际 body 命令队列按最旧到最新排列：

```text
h_k = [u[k-7], u[k-6], ..., u[k-1]]
```

区间 `[k,k+1)` 使用 `h_k[0]`，区间结束后左移并把新发布的 `u[k]` 追加到队尾。因此 `u[k]` 在 `[k+7,k+8)` 首次作用，并首次反映在 `x[k+8]`。

增广状态 `z=[x;h]` 为 27 维。LTV 增广矩阵由 `A_d`、`B_d` 和精确队列移位块组成。真实对象拥有独立队列，绝不复用控制器预测的增广状态。

模型失配实验中的非整数时延不强制取整。若 `Td=d*dt+rho`，真实 ZOH 命令信号在一个采样区间内可能切换一次；对象按切换时刻把该区间分为两个子区间连续推进。控制器仍使用名义 7 步整数延迟。

## 6. 名义轨迹与 LTV 预测

首次求解使用可行前馈序列初始化。后续周期将上一周期最优 body 命令序列左移一项，末端追加前馈命令；随后从当前真实 `x_k` 和实际 `h_k` 出发，用非线性离散模型重新滚动，得到一致的名义 `x_bar`、`h_bar` 和 `u_bar`。

使用偏差变量

```text
delta_z = z - z_bar
delta_u = u - u_bar
delta_z[j+1] = Az[j] delta_z[j] + Bz[j] delta_u[j]
```

当前名义增广状态等于当前真实增广状态，故 `delta_z[0]=0`。代价和约束中的绝对量由名义量与偏差恢复，不把偏差方程误作绝对状态方程，也不遗漏仿射项。

采用单次轨迹线性化。只有实验显示其开环多步预测误差明显大于设定容差时，才把迭代线性化列为后续工作；本阶段不实现 NMPC。

## 7. Leader、编队点和输入参考

基础实验使用解析 Leader 轨迹直接提供完整预测域参考，避免 Leader 预测误差污染模型验证。候选编队点为半径 `1.0 m` 的 4 个 map 系固定点；试次开始时选择离初始 Follower 最近的候选点并保存索引，之后不再切换。

Follower 参考为

```text
p_ref = p_leader + offset_map
theta_ref = theta_leader
v_body_ref = R(theta_ref)^T v_map_leader
omega_ref = omega_leader
```

若参考速度时变，则命令前馈按纯时延和一阶响应对齐：发布时刻 `t` 的初始候选为

```text
u_ref(t) = nu_ref(t+Td) + T d(nu_ref)/dt (t+Td)
```

前馈序列必须检查幅值、变化率和实际速度变化率可行性。不可行前馈只作为软代价参考，硬约束仍由 QP 保证；报告中记录前馈不可行比例，不把 `u_ref=nu_ref` 宣称为精确关系。

主要 Leader 场景包括：

- 半径约 `0.6 m`、平移速度约 `0.25 m/s`、航向固定的圆周；
- 相同圆周平移但航向沿切向持续变化的耦合场景；
- 静止、直线、原地旋转和一般平移加旋转开环工况。

默认重点 fixed-heading 场景参考既有 Artstein 数值仿真：Leader 圆半径 `2 m`、速度 `0.45 m/s`，Follower 初态 `(3.8,-0.5,-0.5,0,0,0)`，固定 map 偏移 `[-1,0] m`，仿真时长 `60 s`。`tau=0.43 s`，但 `Td` 按当前项目要求保持 `0.35 s`，不改为 Artstein 的 `0.22 s`。

## 8. map 系线性基准

基准模型保持现有方法的 map 系独立通道：

```text
q_dot = nu_map
nu_map_dot = -T^-1 nu_map + T^-1 u_map(t-Td)
```

它使用相同的 7 步延迟、权重结构、预测域和直接 OSQP 求解。优化变量仍是 map 命令；每个候选 map 命令按已知名义发布航向线性转换为 body 命令以施加统一的 body 幅值和变化率约束。首条最优命令按当前真实 Follower 航向转换为实际 body `cmd_vel`，再进入统一的真实 body 延迟对象。

基准控制器保留其 map 命令意图用于内部预测，同时真实执行队列始终只保存实际发布的 body 命令及发布航向。延迟后航向发生变化造成的 map 运动误差是基准模型的真实模型失配，不在对象侧人为消除。

基准的实际 body 速度通道变化率约束使用独立的延迟一阶 body 执行器线性预测；它接收基准经名义发布航向转换后的 body 命令，但不参与 map 位置预测。这样两套控制器使用相同的物理速度通道约束，同时不把航向耦合加入基准的位置模型。真实对象仍独立统计违反量。

## 9. 目标函数、凝聚 QP 与 OSQP

两套控制器使用同一形式：

```text
sum(j=1..N-1) ||x[j]-x_ref[j]||_Q^2
+ ||x[N]-x_ref[N]||_Qf^2
+ sum(j=0..N-1) ||u[j]-u_ref[j]||_R^2
+ sum(j=0..N-1) ||u[j]-u[j-1]||_Rdelta^2
```

第一项命令变化相对于上一周期实际发布的 body 命令。航向参考在当前连续航向附近展开，避免 `±pi` 跳变。

预测模型凝聚为

```text
X = Phi z0 + Gamma U + eta
min 0.5 U^T H U + g^T U
s.t. l <= C U <= r
```

默认 `N=20` 时保留完整 60 维控制序列。最后 7 个命令不影响域内状态，但仍受正定 `R`、slew 代价和输入约束，因此不是无约束自由变量。程序显式计算并报告每个控制块对预测状态的首次作用索引以及 `Gamma` 的零列区间，防止误解其作用。

直接使用 Python `osqp`。每个 horizon 建立固定的稀疏结构，LTV 周期只更新 `P/A/q/l/u` 数值并 warm-start；完整上三角 Hessian 和约束矩阵预留固定模式。分别记录：

- 非线性名义滚动和 Jacobian 时间；
- 凝聚矩阵及 QP 数值构造时间；
- OSQP 更新/设置时间；
- OSQP `solve()` 时间和迭代数；
- 单周期总时间、最大时间和超过 50 ms 次数。

测试检查 Hessian 对称性和最小特征值容差。只有 OSQP solved/solved inaccurate 且解为有限值时才接受命令。

## 10. 约束与失败回退

约束功能支持：

```text
|u_body| <= [1.0, 1.0, 0.8]
|Delta u_body|/dt <= configured command_rate
|Delta nu_body|/dt <= configured actual_velocity_rate
```

第一组在 fixed-heading 对比中始终启用。为匹配 Artstein 控制条件，额外 command slew 与实际速度变化率 QP硬约束默认关闭，但实现和专项实验保留；后续研究真实机器人约束时可分别启用，不能混称为同一种“加速度”。

实际速度变化率由预测状态的仿射表达直接写入 QP。前 7 个区间由历史队列决定，可能无法通过当前新命令修正。求解前先检查固定历史段并分类记录；若硬约束不可行或 OSQP 失败，发布上一条合法 body 命令，记录失败原因、回退命令和不可修正历史事件。初始化命令为零，上一条合法命令始终满足幅值与命令 slew 约束。

标称对象不再额外执行优化器外部缩放或限幅。专项模型失配实验可以启用对象侧额外限幅，但必须单独标记，不能混入标称公平对比。

body 速度通道变化率不等于 map 系真实平移加速度。报告另行计算

```text
a_map = R(theta) (v_body_dot + omega J v_body)
```

作为观测指标，但第一阶段不把它加入 QP 硬约束。

## 11. 仿真实验

按以下顺序执行：

1. **离散模型与线性化**：固定航向直线、原地旋转、`vx_body+omega`、`vx_body+vy_body+omega`，比较非线性对象、单次 LTV 和 map 固定线性模型的单步及多步误差。
2. **7 步延迟**：阶跃命令证明 `u[k]` 在第 7 个延迟区间开始执行、首次影响 `x[k+8]`，并核对解析一阶响应。
3. **固定航向圆周编队**：map 基准与 body LTV-MPC 使用相同对象和参考。
4. **切向变航向圆周编队**：重点比较航向耦合下的预测和跟踪表现，不预设胜负。
5. **预测域**：`N=20,30,40`，分析延迟、响应和计算量。
6. **约束**：正常、速度饱和、命令/实际变化率激活、历史队列导致紧张或不可行。
7. **参数失配**：控制器固定 `Td=0.35 s, tau=0.43 s`，对象改变整数/非整数延迟和各通道时间常数。

基础闭环实验是确定性的单次试验，不伪造标准差。只有显式启用噪声或随机参数的多次独立试验才报告均值与样本标准差，并保存固定随机种子。

## 12. 指标与结果

每个试次保存完整配置快照、随机种子、Git commit、Python/NumPy/SciPy/OSQP 版本、选中候选点和求解器设置。

主要指标同时给出全程与末 10 s：

- 固定编队点位置误差 MAE；
- wrap 后相对航向 RMS；
- map 系速度差 MAE；
- 开环模型位置、航向和速度预测误差；
- body 命令总变化量；
- 三类约束的违反次数和最大违反幅度；
- QP 成功率、回退次数、OSQP 迭代数；
- 构造、求解、总周期平均/最大时间和 50 ms 超时次数。

CSV 保存全部原始状态、参考、命令、队列作用输入、约束余量、预测误差和计时。Markdown/CSV 汇总 map 基准与 LTV-MPC。至少生成 XY、位置误差、航向误差、map 速度差、body 命令与实际响应、命令变化率、实际速度变化率和求解时间图，统一使用英文图例及 SI 单位。

## 13. 自动化测试与验收

测试必须覆盖：

1. body/map 旋转互逆和典型航向；
2. 连续运动学典型工况；
3. 连续解析 Jacobian 与有限差分；
4. 离散模型与 `solve_ivp`；
5. 复步离散 Jacobian 与中心有限差分；
6. 精确一阶响应；
7. 7 步队列及 `x[k+8]` 首次影响；
8. 27 维增广矩阵结构；
9. 零时延、零速度和连续航向特殊情况；
10. 凝聚预测与逐步 LTV 递推一致；
11. Hessian 对称、半正定；
12. 输入、slew 和实际速度变化率约束激活；
13. 历史导致不可行时的分类和回退；
14. 固定候选点、角度展开和误差计算；
15. 两种控制器调用同一真实对象类型且对象队列彼此独立；
16. 短闭环端到端运行、CSV/图表/元数据生成。

主运行命令为：

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --suite main
```

测试命令为：

```bash
python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests -v
```

验收时明确分开三种结论：模型和实现通过测试、数值实验控制效果、严格闭环稳定性。前两者不替代第三者。

## 14. 可复现性与交付

默认输出位于 `ltv_mpc_sim/results/<timestamp>/`，不混入 `robot_traj/`。每次运行复制实际配置并生成 `manifest.yaml`、逐试次 CSV/PNG、总指标 CSV 和对比报告。代表性主实验结论写入 `MODEL.md` 或独立报告，但不提交体积过大的中间缓存。

最终交付包括独立代码、默认配置、模型推导、测试、单命令实验入口、原始结果、图表、对比表、计算时间与约束分析，以及尚未考虑的轮速、动力学、外扰、状态估计误差、通信误差和严格稳定性问题。
