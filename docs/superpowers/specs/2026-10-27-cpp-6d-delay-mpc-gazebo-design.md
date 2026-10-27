# C++ 6D 延迟感知 MPC Gazebo 编队控制设计

## 目标

在 `homo_multirobot_formation_control` 中新增独立的 C++ ROS 2 节点，实现用于 Gazebo 的 6D 延迟感知 MPC 编队控制。节点以 `formation_control_node_6d_map_hpc_artstein` 为工程模板，但用 OSQP-MPC 替换其 HPC、Artstein 和前向预测控制内核。首版支持 Gazebo 的 EKF/TF 状态链路，并保留动捕状态接口以便后续切换。

`formation_control_node_6d_map_hpc_artstein`、其 YAML、launch 和控制行为均不修改。

## 复用边界

新节点从旧 map-HPC-Artstein 节点复制其工程壳层并做局部替换，而不重构或改动旧节点。保留以下行为和接口：

- `state_source:=ekf_tf|mocap`；
- `ekf_tf` 下从 `/<ns>/odometry/filtered` 和 `map → <ns>_odom` TF 构造 map 系状态；
- `mocap` 下订阅 `/<ns>/mocap/pose` 和 `/<ns>/mocap/twist`；
- 状态超时后的零速度发布和控制器重初始化；
- map/body 坐标旋转、`KinematicConstraint` 三轮等比例限速、诊断日志；
- YAML 默认值 + launch 参数 + `ros2 launch key:=value` 覆盖；
- `cmd_vel_raw → sim_motor_delay.py → cmd_vel → Gazebo` 的延迟注入拓扑。

不复制旧节点的 `MapHpcController6DArtstein`、`ArtsteinPredictorNd`、`enable_artstein_compensation`、`enable_forward_prediction` 或 Leader 命令前馈。它们是旧 HPC 控制律的补偿层；若与 MPC 内部的时延/电机模型同时使用，会重复补偿。

## 状态、编队参考与预测模型

节点将当前 Leader 和 Follower 归一化为 map 系 6D 状态：

```text
x = [p_x, p_y, theta, v_x_map, v_y_map, omega]^T
```

Leader 不使用 `/cmd_vel` 前馈。预测域内以最新测得的 map 系平移速度与角速度恒定外推，形成目标状态序列。

编队参考沿用 map-HPC-Artstein 的 map 系离散多边形语义：`m_p` 个半径为 `radius` 的候选 `offset_map` 固定在 map 坐标系，按现有 `tol` 切换准则选择最近候选点。Leader 自转不会旋转候选点。每个预测步的 Follower 状态参考为 Leader 外推状态加当前选中 `offset_map`，速度/角速度参考取 Leader 外推值。

MPC 的对象为三个解耦的一阶速度通道：

```text
q_dot = v
v_dot = -T^-1 v + T^-1 u_f(t - Td)
```

其中 `q=[p_x,p_y,theta]`，`v=[v_x_map,v_y_map,omega]`，`T=[tau,tau,tau_yaw]`。默认 `control_rate=20 Hz`，`tau=tau_yaw=motor_tau=0.43 s`，`Td=transport_delay=0.35 s`。因此 `Td/dt=7`，延迟通过精确 7 项、从最旧到最新排列的输入队列进入增广离散模型，无需分数时延近似。

## MPC、约束与命令历史

预测域默认 `N=20`。优化变量是预测域内的 Follower map 系命令 `u_f=[v_x_map,v_y_map,omega]`；代价包括 6D 误差、控制量和相邻命令变化率。使用精确 ZOH 离散化和延迟增广状态。

每个预测步施加：

- `vx/vy/omega` 的上下界；
- 相邻 `u_f` 的线/角 slew 上下界；首步相对于上一个实际发布并换回 map 系的命令；
- 初始延迟队列等于实际已经发出的最终 map 系命令历史。

OSQP 使用 ROS 已安装的 `osqp_vendor` 和 C API。节点在初始化时构建固定维度、固定稀疏结构的 QP；每个控制周期仅更新数值项、边界和 warm start，禁止在定时器内重新分配问题结构。只有 `OSQP_SOLVED` 或 `OSQP_SOLVED_INACCURATE` 可驱动命令；其余状态发布零速度、清空命令历史并等待状态恢复。

OSQP 原始 map 系命令依次经过 map→body 旋转、既有 `KinematicConstraint` 轮速等比例缩放，再发布。缩放后的 body 命令必须重新转换为 map 系，并作为下一周期的 slew 基准及 7 步时延队列的新项；MPC 不得把未经缩放的解写入历史。

## Launch、参数与延迟节点

新增专用 YAML 和 launch，默认参数为：

```text
leader_ns=/robot1, follower_ns=/robot2
state_source=ekf_tf, use_sim_time=true
m_p=4, radius=2.0, tol=0.1
control_rate=20.0, horizon=20
Td=0.35, tau=0.43, tau_yaw=0.43
use_motor_delay=true, motor_tau=0.43, transport_delay=0.35
```

YAML 还包括完整的 Q/Q-terminal/R/R-slew 权重、速度与 slew 限制、轮半径/底盘半径/最大轮速、状态超时与 OSQP 容差/迭代限制。launch 必须加载 YAML，并为全部常用参数声明同名 LaunchArgument，允许命令行覆盖。

延迟节点增加可选 `max_angular_accel` 参数。未提供时退回既有 `max_accel`，保持旧 launch 行为不变；新 MPC launch 显式传入它，使延迟节点的线/角速率限制分别与 MPC slew 上界匹配。

## 安全、诊断与验证

当任一状态源不可用、动捕消息超时、TF 查询失败、QP 不可接受或连续求解耗时超过控制周期时，节点发布零速度、清空历史并在有效状态恢复后重新初始化。每秒输出 QP 状态、求解耗时、目标索引、6D 误差、原始/最终命令、轮速缩放系数；每 5 秒输出实际频率、平均 Leader/Follower 状态年龄和求解耗时统计。

验证分四层：

1. 独立 C++ 单元测试覆盖精确 ZOH、7 步队列时序、命令幅值/slew 约束、固定 map 多边形候选点与轮速缩放后历史回写；
2. `colcon build --packages-select homo_multirobot_formation_control --symlink-install --cmake-args -DBUILD_TESTING=OFF` 从 workspace 根目录成功；
3. launch 级检查确认 MPC 节点和 `sim_motor_delay.py` 同时启动，且话题链为 `/robot2/cmd_vel_raw → /robot2/cmd_vel`；
4. Gazebo 双机实测确认控制频率、7 步延迟、QP 状态、轮速缩放、离散目标切换与超时零速逻辑。动捕后续验证仅切换 `state_source:=mocap use_sim_time:=false`，不替换 MPC 内核。

## 非目标

首版不将三轮轮速约束写进 QP，不实现 NMPC/随 yaw 线性化，不增加 Leader 轨迹节点，不使用 Leader 命令前馈，不加入障碍物/HOCBF，也不改动旧 map-HPC-Artstein 控制器。
