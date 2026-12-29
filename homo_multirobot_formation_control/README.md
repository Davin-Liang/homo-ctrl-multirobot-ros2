# homo_multirobot_formation_control

基于**齐次控制（Homogeneous Control）** 的 Leader-Follower 编队算法（C++ / Eigen），
适配项目的 slam_toolbox / AMCL + EKF 定位体系。

提供九套控制器：**4D 质点模型**（原版论文算法）、**4D Artstein-预测补偿**、
**6D 运动学模型**（考虑车身朝向 + 全向轮约束 + 边界投影编队）、
**6D Disc 离散多边形编队**（6D 模型 + 离散多边形策略）、
**6D Artstein Disc**（map 系平移预测 + yaw 预测 + 6D Disc HPC 核心）、
**6D+OA 运动学 + 避障模型**（在 6D 基础上集成 QP 避障融合）、
以及 **4D Artstein-LQR** 对照控制器。

## 控制器版本

| 版本                                   | Launch 文件                                                    | 可执行文件                                        | 状态模型                                                           | 编队策略                      | yaw 控制                           |
| -------------------------------------- | -------------------------------------------------------------- | ------------------------------------------------- | ------------------------------------------------------------------ | ----------------------------- | ---------------------------------- |
| **6D Map HPC（无补偿）** | `formation_single_follower_6d_map_hpc.launch.py` | `formation_control_node_6d_map_hpc` | map 系固定偏移 + 当前测量 6D 状态 | 单一固定 `offset_map` | 初始化时计算 6D `k_lin`，无延迟补偿或前向预测 |
| **6D Map HPC Artstein** | `formation_single_follower_6d_map_hpc_artstein.launch.py` | `formation_control_node_6d_map_hpc_artstein` | map 系固定偏移 + 平移/yaw Artstein 预测 | 单一固定 `offset_map` | 初始化时计算 6D `k_lin`，并以 `lpc2hpc_nd` 同步构建 HPC |
| **6D Delay-Aware MPC** | `formation_single_follower_6d_delay_mpc.launch.py` | `formation_control_node_6d_delay_mpc` | map 系 6D 一阶滞后 + 7 步输入延迟预测 | map 系离散多边形 + `tol` 切换 | OSQP 约束 QP，map→body 后轮速缩放 |
| **6D LTV-MPC（body 系航向耦合）** | `formation_single_follower_6d_ltv_mpc.launch.py` | `formation_control_node_6d_ltv_mpc` | body 系 6D 非线性（含 R(θ)J·v 航向耦合）+ 7 步输入延迟 | map 系离散多边形 + `tol` 切换 | OSQP 凝聚时变 QP（复步 Jacobian + 常速度 Leader 外推），body 命令 + 轮速缩放 |
| **6D Artstein Disc + HOCBF**     | `formation_single_follower_6d_artstein_disc_hocbf.launch.py` | `formation_control_node_6d_artstein_disc_hocbf` | 同 6D Artstein Disc；预测 map 平移状态进入多圆柱 HOCBF-QP          | 离散多边形 + 局部切向通行偏置 | 保留 Artstein yaw 输出             |

4D、4D Artstein、4D Artstein-LQR、6D、6D+OA、6D Disc 与 6D Artstein Disc 的版本说明、算法和启动示例见
[doc/controller_variants.md](doc/controller_variants.md)。

## 编译

从 **colcon 工作空间根目录**编译（不要在包源码目录内直接 `colcon build`，否则会在源码仓库里生成独立的 `build/`、`install/`、`log/`）：

```bash
cd ~/ros-projects/homo_multirobot_ws
source /opt/ros/humble/setup.bash

# 默认：只编译 6d_map_hpc_artstein 与 6d_ltv_mpc 两个控制器
colcon build --packages-select homo_multirobot_formation_control \
  --symlink-install --cmake-args -DBUILD_TESTING=OFF
```

其余旧控制器（原版 4D、4D Artstein、6D Map HPC、6D Delay-Aware MPC、6D Artstein Disc 等）由 `BUILD_LEGACY_CONTROLLERS` 控制，默认 `OFF`。需要时显式打开：

```bash
colcon build --packages-select homo_multirobot_formation_control \
  --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF -DBUILD_LEGACY_CONTROLLERS=ON
```

构建产物在 `install/homo_multirobot_formation_control/lib/homo_multirobot_formation_control/`：

- 默认：`formation_control_node_6d_map_hpc_artstein`、`formation_control_node_6d_ltv_mpc`
- 加 `-DBUILD_LEGACY_CONTROLLERS=ON`：额外产出 `formation_control_node`、`formation_control_node_4d_artstein`、`formation_control_node_6d_map_hpc`、`formation_control_node_6d_delay_mpc`、`formation_control_node_6d_artstein_disc`

### 编译并运行测试

```bash
colcon build --packages-select homo_multirobot_formation_control \
  --symlink-install --cmake-args -DBUILD_TESTING=ON -DBUILD_LEGACY_CONTROLLERS=OFF
colcon test --packages-select homo_multirobot_formation_control
# LTV-MPC 核心库单测可直接跑：
./build/homo_multirobot_formation_control/test_body_ltv_mpc_6d
```

### 实车 ARM 单线程编译

ARM 内存有限时用单线程，避免模板实例化 OOM：

```bash
rm -rf ~/ros-projects/homo_multirobot_ws/build/homo_multirobot_formation_control
cd ~/ros-projects/homo_multirobot_ws
MAKEFLAGS="-j1" colcon build --packages-select homo_multirobot_formation_control \
  --symlink-install --executor sequential --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-O2" -DBUILD_TESTING=OFF
```

## 启动参数配置文件（launch_defaults）

`config/` 下的 `*.launch.yaml` 是"launch 默认值"文件：对应 launch 在启动时从
`homo_multirobot_formation_control` 的 share 目录读取它，把 `launch_defaults` 映射里的值作为
`DeclareLaunchArgument` 默认值。命令行 `参数:=值` 仍然优先。

目前有四份：

| 配置文件 | 被哪个 launch 读取 | 位置参数命名 |
|---|---|---|
| `sim_two_robots.launch.yaml` | `homo_multirobot_gazebo/sim_two_robots.launch.py` | `robot1_x` / `robot2_x` / `robot1_yaw` … |
| `sim_rf2o_ekf_two_robots.launch.yaml` | `homo_multirobot_localization/sim_rf2o_ekf_two_robots.launch.py` | `x1` / `x2` / `yaw1` / `yaw2` … |
| `slam_toolbox_loc_two_robots.launch.yaml` | `homo_multirobot_nav/slam_toolbox_loc_two_robots.launch.py` | `x1` / `x2` / `yaw1` / `yaw2` … |
| `leader_circle_closed_loop.launch.yaml` | `homo_multirobot_formation_control/leader_circle_closed_loop.launch.py` | —（本包 launch） |

### 通过 localization 组合启动时的覆盖规则

`sim_rf2o_ekf_two_robots.launch.py` 会 include `sim_two_robots.launch.py`，并显式传入 22 个参数
（值来自 `sim_rf2o_ekf_two_robots.launch.yaml`）。include 的显式参数**优先于**
`sim_two_robots.launch.yaml`，因此：

- **位置、命名空间、odom 开关等以 localization 的 YAML 为准**；
- 只有 `use_ros2_control`、`robot1_name`、`robot2_name` 三个参数会回退到
  `sim_two_robots.launch.yaml`；
- 位置参数在 localization 层叫 **`x1`/`x2`/`y1`/`y2`/`yaw1`/`yaw2`**，不是 `robot1_x`。

优先级：

```text
命令行（localization 层，如 x2:=5.0）
  > sim_rf2o_ekf_two_robots.launch.yaml
  > sim_two_robots.launch.yaml
```

直接启动 Gazebo 时用 `robot*_x` 命名，经过 localization 组合启动时用 `x1/x2` 命名：

```bash
# 直接 Gazebo（读 sim_two_robots.launch.yaml）
ros2 launch homo_multirobot_gazebo sim_two_robots.launch.py robot2_x:=2.5

# localization 组合（读 sim_rf2o_ekf_two_robots.launch.yaml，覆盖 Gazebo 配置）
ros2 launch homo_multirobot_localization sim_rf2o_ekf_two_robots.launch.py x2:=2.5
```

> 注意：`robot2_x:=...` 在 localization 层不会被识别，也不会传递到被 include 的
> `sim_two_robots.launch.py`；必须用 `x2:=...`。

## 算法原理 (6D Artstein Disc + HOCBF)

该版本以 6D Artstein Disc 为名义编队控制器，并在最终平移命令发布前增加 map 系 predictor-HOCBF 安全滤波：

```text
EKF/TF -> 6D Artstein 平移/yaw 预测 -> 6D Disc HPC nominal body cmd
/scan -> 连续点聚类 -> 静态圆柱最小二乘拟合 -> map 系保守圆盘
预测 [p_x,p_y,v_x,v_y] + 多圆盘 -> HOCBF 硬 QP -> safe map cmd
safe map cmd -> follower body cmd_vel -> 全向轮/加速度约束 -> 实际命令回写 Artstein 历史
```

控制器**不接收障碍物真值位置或半径**。拟合圆柱半径会膨胀为：

\[
R_{\mathrm{filter}}=r_{\mathrm{fit}}+r_{\mathrm{follower}}
+d_{\mathrm{clearance}}+\epsilon_{\mathrm{perception}}.
\]

所有已识别圆柱同时形成 QP 硬约束。圆柱正挡名义轨迹时，纯 HOCBF 会选择制动；因此该实现仅在最近圆柱附近给 QP 参考命令加入小切向偏置，首次进入时选定并保持左/右绕行侧，离开释放半径后自动回到纯 Artstein 跟踪。偏置只改善通行性，不能突破 HOCBF 安全约束。

### 启动（6D Artstein Disc + HOCBF）

```bash
ros2 launch homo_multirobot_formation_control \
  formation_single_follower_6d_artstein_disc_hocbf.launch.py
```

该 launch 从 `config/formation_single_follower_6d_artstein_disc_hocbf.yaml` 读取默认参数；可在命令行以 `参数名:=值` 覆盖。它只启动 follower 控制器；leader 速度由单独的 leader 轨迹节点设置，不能传入 `leader_speed`。重要避障参数：

- `cluster_tolerance`、`min_cluster_points`、`max_fit_residual`：激光簇及圆柱拟合质量；
- `min_cylinder_radius`、`max_cylinder_radius`：接受的圆柱尺寸范围；
- `perception_margin`：量测、TF、采样及离散实现的保守裕量；
- `use_latest_tf_fallback`：scan 时间戳 TF 缺失时是否使用最新 TF；开启时必须保留足够 `perception_margin`；
- `passage_gain`、`passage_activation_margin`、`passage_release_margin`：局部切向绕行强度、激活距离与释放滞回距离。

| 常用命令行参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `leader_ns` / `follower_ns` | `/robot1` / `/robot2` | Leader 与 Follower 命名空间 |
| `radius` / `m_p` / `tol` | 2.0 / 4 / 0.1 | 编队圆半径、离散点数与切换迟滞 |
| `tau` / `tau_yaw` / `Td` | 0.43 / 0.43 / 0.22 | 平移/偏航执行器时间常数与纯输入延迟（s） |
| `control_rate` / `use_hpc` | 20.0 / `true` | 控制频率（Hz）与齐次控制开关 |
| `max_linear_vel` / `max_angular_vel` | 1.0 / 0.5 | 线速度与角速度上限 |
| `max_linear_accel` / `max_angular_accel` | 2.0 / 4.0 | 线加速度与角加速度上限 |
| `follower_radius` / `clearance` / `perception_margin` | 0.15 / 0.10 / 0.15 | 机器人半径、安全间隙与感知保守裕度（m） |
| `scan_topic` / `scan_timeout` | `scan` / 0.30 | 激光话题与数据超时阈值（s） |
| `passage_gain` | 0.25 | 窄通道切向引导增益 |
| `cluster_tolerance` / `min_cluster_points` | 0.10 / 5 | 激光聚类距离阈值（m）与最小点数 |

当前阶段仅支持 scan 可见的静态圆柱。墙面、凹形障碍、动态障碍和死胡同仍需要更高层感知/规划；20 Hz 实现是连续 predictor-HOCBF 理论的工程离散化，不应表述为严格离散时间不变性证明。

约束和齐次控制基础模块：
三套控制器共享以下模块（不修改原 4D/6D 代码）：

- `kinematic_constraint.hpp` — 全向轮轮速/加速度约束
- `types_nd.hpp`, `hnorm_nd.hpp`, `lpc2hpc_nd.hpp` — N-D 泛化齐次控制工具库

论文写作与课题规划参考：

- `doc/thesis_structure_recommendation.md` — 硕士论文推荐章节结构、参考文献、创新性定位、算法对比矩阵和风险表述。

## 数据输入

本包通过以下通道获取机器人状态：

| 数据   | 来源                                       | 4D 坐标系  | 6D 坐标系        |
| ------ | ------------------------------------------ | ---------- | ---------------- |
| 位置   | TF `map → <prefix>_base_footprint`      | map        | map              |
| 偏航角 | TF `map → <prefix>_base_footprint` 旋转 | map        | map              |
| 线速度 | EKF `odometry/filtered`                  | 旋转到 map | 车体系（不旋转） |
| 角速度 | EKF `odometry/filtered`                  | body       | body             |

> 6D 版本中车体系速度直接取自 EKF 消息 `twist.twist.linear.x/y`，不做旋转，
> 消除了 4D 版本中 map 系速度与 `cmd_vel` 车体系语义不匹配的问题。

## 参数详解

### 启动（6D 延迟感知 MPC）

该节点使用 OSQP 求解 map 系 6D 延迟感知 MPC。Follower 命令先发布至
`cmd_vel_raw`，再由 `sim_motor_delay.py` 注入一阶执行器滞后与纯传输延迟后转发到
`cmd_vel`。默认 `control_rate:=20.0`、`Td:=transport_delay:=0.35`，即精确 7 步
输入延迟。

```bash
# 前提：已启动双机 Gazebo + EKF 定位链路
ros2 launch homo_multirobot_localization sim_rf2o_ekf_two_robots.launch.py

# 启动 MPC 与 Follower 延迟节点
ros2 launch homo_multirobot_formation_control \
  formation_single_follower_6d_delay_mpc.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 \
  use_motor_delay:=true Td:=0.35 transport_delay:=0.35
```

默认值位于 `config/formation_single_follower_6d_delay_mpc.yaml`，支持以
`参数名:=值` 覆盖。控制器每秒输出：

```text
MPC_DIAG status=... solve=...ms target=... scale=... cmd=(...)
```

其中 `status` 为 OSQP 状态，`solve` 为单次求解耗时，`target` 为当前离散编队点，
`scale<1` 表示三轮轮速保护进行了等比例缩放。

### 启动（6D LTV-MPC，body 系航向耦合）

该节点复现 `ltv_mpc_sim` 的 `BodyLtvMpc`：body 系 6D 状态
`[px,py,yaw,vx_body,vy_body,omega]`，非线性离散模型显式包含航向耦合项
`R(θ)J·v`，输入时延经 7 步命令队列增广为 27 维，每个 horizon 步用复步微分求离散
Jacobian 并凝聚成时变 QP，交给 OSQP 求解。Leader 参考域由实测状态做常速度外推。
Follower 命令先发布至 `cmd_vel_raw`，再由 `sim_motor_delay.py` 注入一阶执行器
滞后与纯传输延迟后转发到 `cmd_vel`。

```bash
# 前提：已启动双机 Gazebo + EKF 定位链路
ros2 launch homo_multirobot_localization sim_rf2o_ekf_two_robots.launch.py

# 启动 LTV-MPC 与 Follower 延迟节点
ros2 launch homo_multirobot_formation_control \
  formation_single_follower_6d_ltv_mpc.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 \
  use_motor_delay:=true Td:=0.35 transport_delay:=0.35
```

默认值位于 `config/formation_single_follower_6d_ltv_mpc.yaml`，支持以 `参数名:=值`
覆盖。控制器每秒输出：

```text
LTV_DIAG solve=...ms iter=... cmd=(...) scale=... target=... viol=...
```

其中 `solve` 为单次求解总耗时（含名义滚动、Jacobian、凝聚与 OSQP），`iter` 为
OSQP 迭代次数，`scale<1` 表示三轮轮速保护进行了等比例缩放，`viol` 为 QP 硬约束
最大违反量。

| 常用命令行参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `leader_ns` / `follower_ns` | `/robot1` / `/robot2` | Leader 与 Follower 命名空间 |
| `state_source` / `mocap_state_timeout` | `ekf_tf` / 0.10 | 状态来源（`ekf_tf`/`mocap`/`sim_odom`）与动捕超时（s） |
| `odom_topic` | `odom` | `sim_odom` 模式订阅的 odom 话题（相对 `<ns>`） |
| `radius` / `m_p` / `tol` | 1.0 / 4 / 0.1 | map 系编队半径、候选点数与切换迟滞 |
| `control_rate` / `horizon` | 20.0 / 20 | 控制频率（Hz）与 MPC 预测步数 |
| `tau` / `tau_yaw` / `Td` | 0.43 / 0.43 / 0.35 | body 系平移/偏航时间常数与纯输入延迟（s） |
| `enable_input_delay` | `true` | 是否在 MPC 模型中考虑输入时延（仅 `Td`）；`false` 时 `delay_steps=0` 且前馈无 `Td` 前瞻 |
| `q_pos` / `q_yaw` / `q_vel` / `q_omega` | 4.0 / 80.0 / 2.0 / 10.0 | 位置/偏航/body 速度/角速度阶段代价权重 |
| `qf_pos` / `qf_yaw` / `qf_vel` / `qf_omega` | 20.0 / 400.0 / 8.0 / 40.0 | 终端代价权重 |
| `r_linear` / `r_omega` | 0.1 / 0.1 | body 命令幅值代价权重 |
| `r_slew_linear` / `r_slew_omega` | 0.2 / 0.2 | body 命令相邻步变化量代价权重 |
| `max_linear_vel` / `max_angular_vel` | 0.45 / 0.8 | body 命令幅值硬约束（QP + 发布端外限幅） |
| `enforce_command_slew` | `false` | 是否把相邻命令变化量从软代价升级为硬约束 |
| `slew_linear` / `slew_omega` | 2.0 / 1.6 | 每采样步 body 命令最大增量（仅硬约束开启时生效） |
| `osqp_eps_abs` / `osqp_eps_rel` / `osqp_max_iter` | 1e-5 / 1e-5 / 4000 | OSQP 收敛容差与最大迭代数 |
| `wheel_radius` / `base_radius` / `wheel_max_omega` | 0.03 / 0.11 / 20.0 | 全向轮几何与单轮最大角速度（rad/s） |
| `max_linear_accel` / `max_angular_accel` | 0.6 / 1.0 | 发布端线/角加速度约束 |
| `use_motor_delay` | `true` | 是否启动仿真电机延迟节点 |
| `motor_tau` / `transport_delay` / `delay_max_accel` | 0.43 / 0.35 / 0.6 | 延迟节点一阶滞后、传输延迟（s）与线加速度上限 |

> 注意：`tau`/`tau_yaw`/`Td` 是控制器内部模型假设，应与 `motor_tau`/
> `transport_delay`（仿真或实物执行器）保持一致，否则存在模型失配。

### 启动（6D Map HPC，无补偿基线）

该节点直接将当前测得的 Leader/Follower 6D 状态送入 map-frame HPC，不使用 Artstein
输入延迟补偿、Follower 电机前向预测、Leader 状态外推或 Leader 命令前馈。它适合作为
实物对照组：请和 Artstein 版本保持相同的定位链路、控制频率、速度和加速度限幅。
该 launch 不接受 `tau`、`tau_yaw` 或 `Td` 参数。
`motor_tau` 与 `transport_delay` 仅在 `use_motor_delay:=true` 时传给
`sim_motor_delay.py` 注入仿真执行器延迟，不参与该控制器的状态预测或补偿。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_map_hpc.launch.py
```

默认值来自 `config/formation_single_follower_6d_map_hpc.yaml`，可通过 `参数名:=值` 在命令行覆盖。

| 常用命令行参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `leader_ns` / `follower_ns` | `/robot1` / `/robot2` | Leader 与 Follower 命名空间 |
| `state_source` / `mocap_state_timeout` | `ekf_tf` / 0.10 | 状态来源与动捕状态超时急停阈值（s） |
| `radius` / `m_p` / `tol` | 2.0 / 4 / 0.2 | 固定 map 系编队半径、候选点数与切换收益阈值 |
| `mass` / `I` / `use_hpc` | 2.0 / 1.0 / `true` | 调参质量、偏航惯量与齐次控制开关 |
| `control_rate` / `hpc_c_min` | 20.0 / 0.5 | 控制频率（Hz）与齐次范数下界 |
| `initial_min_lambda` / `switch_min_lambda` | 2.0 / 4.0 | 初始与切换后 LPC 极点下界 |
| `max_linear_vel` / `max_angular_vel` | 0.45 / 0.8 | 线速度与角速度上限 |
| `max_linear_accel` / `max_angular_accel` | 0.6 / 1.0 | 线加速度与角加速度上限 |
| `use_motor_delay` | `false` | 是否启动仿真电机延迟节点 |
| `motor_tau` / `transport_delay` / `delay_max_accel` | 0.43 / 0.22 / 0.6 | 延迟节点一阶滞后、传输延迟（s）和加速度上限 |

### 启动（6D Map HPC Artstein，固定 map 编队偏移）

该节点与数值 map-frame 模型一致：Follower 目标为 `p_leader + offset_map`。
候选 `offset_map` 是固定在 map 系的离散多边形顶点；Leader 原地自转时，Follower
只跟随 yaw，不绕 Leader 旋转。`k_lin`、`P`、`Gd` 和 `nu` 在控制器初始化及离散
编队点切换时同步计算。

首次初始化使用 `initial_min_lambda`；离散编队点切换时以
`switch_min_lambda` 重建 `K_lin`、`P`、`Gd` 和 `nu`，使切换后的闭环带宽可独立配置。
默认时 `nu` 自动使用 `lpc2hpc_nd()` 给出的理论下界 `nu_min`。研究不同齐次度时，可设置
`use_hpc_nu_override:=true hpc_nu_override:=<value>`；每次初始化及目标切换都会将该值与
自动计算的闭区间 `[nu_min, nu_max]` 校验，越界或非有限值会令控制器拒绝初始化。日志会输出
`nu_mode`、`nu_used` 和实际可行区间，便于记录实验条件。
可选的 `enable_leader_cmd_feedforward` 默认关闭；开启后仅将 Leader `/cmd_vel`
线速度变化的一次性增量叠加到 map 系平移命令，增量由
`leader_cmd_delta_lpf_tau` 低通且在 `leader_cmd_timeout` 后失效。Leader 的角速度
命令不会绕过 6D Artstein/HPC yaw 通道。
`enable_artstein_compensation` 默认开启；设为 `false` 时，Follower 不再执行 Artstein
命令历史积分或 `Td` 外推，Leader 也不再外推 `Td`。`enable_forward_prediction` 与其
独立：开启时仍从当前状态执行 `tau/tau_yaw` 前向预测，关闭时不执行该预测。
`enable_leader_prediction` 只控制 Leader 参考位姿的外推，默认开启；设为 `false` 时
Leader 直接使用当前实测位姿作为 Follower 参考，不再沿速度方向外推，而 Follower
自身的 Artstein 补偿与前向预测（由上面两个开关控制）保持不变。该开关适合做 A/B
对比，判断「Follower 轨迹外扩」是否由 Leader 外推造成。启动日志会打印实际生效状态：
`Prediction: leader_prediction=1 artstein=1 forward=1 ...`。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_map_hpc_artstein.launch.py
```

默认值来自 `config/formation_single_follower_6d_map_hpc_artstein.yaml`，可通过 `参数名:=值` 在命令行覆盖。延迟注入测试时，应使 `motor_tau`、`transport_delay` 与 `tau`、`tau_yaw`、`Td` 的模型假设一致。

| 常用命令行参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `leader_ns` / `follower_ns` | `/robot1` / `/robot2` | Leader 与 Follower 命名空间 |
| `state_source` / `odom_topic` | `ekf_tf` / `odom` | 状态来源（`ekf_tf` / `mocap` / `sim_odom`）；`sim_odom` 订阅 `<ns>/<odom_topic>`，pose 直接用、twist 按 body 系 |
| `mocap_state_timeout` | 0.10 | 动捕状态超时急停阈值（s） |
| `radius` / `m_p` / `tol` | 1.0 / 4 / 0.2 | 固定 map 系编队半径、候选点数与切换收益阈值 |
| `tau` / `tau_yaw` / `Td` | 0.43 / 0.43 / 0.35 | 平移/偏航预测时间常数与纯输入延迟（s） |
| `enable_artstein_compensation` / `enable_forward_prediction` | `true` / `true` | Artstein 延迟补偿与前向预测开关 |
| `enable_leader_prediction` | `true` | 是否外推 Leader 参考位姿（不影响 Follower 补偿） |
| `leader_prediction_horizon_mode` | `auto` | Leader 外推时长：`auto`（按补偿/前向叠加）/ `forward`（只用 `forward_prediction_horizon`）/ `td`（只用 `Td`）/ `td_forward`（`Td + forward_prediction_horizon`） |
| `forward_prediction_horizon` | 0.3 | 额外前向预测时域（s） |
| `initial_min_lambda` / `switch_min_lambda` | 2.0 / 4.0 | 初始与切换后 LPC 极点下界 |
| `max_linear_vel` / `max_angular_vel` | 0.45 / 0.8 | 线速度与角速度上限 |
| `max_linear_accel` / `max_angular_accel` | 0.6 / 1.0 | 线加速度与角加速度上限 |
| `enable_leader_cmd_feedforward` | `false` | 是否叠加 Leader 命令差分的线速度前馈 |
| `use_motor_delay` | `false` | 是否启动仿真电机延迟节点 |
| `motor_tau` / `transport_delay` / `delay_max_accel` | 0.43 / 0.22 / 0.6 | 延迟节点一阶滞后、传输延迟（s）和加速度上限 |
| `max_linear_accel`   | 2.0  | 控制器侧 body x/y 分量加速度约束                                      |
| `max_angular_accel`  | 4.0  | 控制器侧 yaw 加速度约束                                               |
| `delay_max_accel`    | 2.0  | 仿真延迟节点侧分量加速度约束，仅 `use_motor_delay:=true` 时生效     |

调参时先让 `max_linear_vel/max_angular_vel` 满足 leader 速度和目标圆半径所需的稳态速度，再用
`max_linear_accel/max_angular_accel` 对齐实物能力；`delay_max_accel` 只用于模拟底盘响应，不会限制控制器内部命令。
若实物加速度约为 0.25-0.30 m/s²，leader 速度 0.5 m/s 会明显受约束影响，建议优先增大轨迹半径、降低 yaw 角速度需求，或降低闭环带宽。
控制器日志中的 `|v_raw|/|v_clamped|/|v_final|` 分别表示 6D Artstein 核心输出、速度分量限幅后、
以及轮速/加速度约束后的线速度模长；`YAW_DIAG` 用于判断 yaw 通道是否正在主导轮速缩放或角速度饱和。

## 闭环领航轨迹

### leader_circle_closed_loop — 统一闭环圆轨迹（ekf_tf / mocap / sim_odom）

统一节点为 `leader_circle_closed_loop_map.py`，通过 `state_source` 选择状态源：

- `ekf_tf`（默认，等价 `odom_tf`）：订阅 `odometry/filtered` 并查 `map -> <robot>_odom` TF；
- `mocap`：订阅 `mocap/pose` 与 `mocap/twist`（`frame_id` 必须为 `map`）；
- `sim_odom`：直接订阅 `<ns>/odom`（Gazebo `planar_move`），不查 TF，不需要 EKF/slam。

统一 launch 的默认值来自 `config/leader_circle_closed_loop.launch.yaml`：

```bash
# ekf_tf（默认）
ros2 launch homo_multirobot_formation_control leader_circle_closed_loop.launch.py \
  namespace:=robot1 state_source:=ekf_tf radius:=2.0 speed:=0.2

# mocap
ros2 launch homo_multirobot_formation_control leader_circle_closed_loop.launch.py \
  namespace:=robot1 state_source:=mocap

# sim_odom：只要 Gazebo（两车发布 /robot*/odom）
ros2 launch homo_multirobot_formation_control leader_circle_closed_loop.launch.py \
  namespace:=robot1 state_source:=sim_odom
```

| 常用命令行参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `namespace` / `state_source` | `robot1` / `ekf_tf` | Leader 命名空间与状态源（`ekf_tf`/`mocap`/`sim_odom`） |
| `radius` / `speed` / `heading` | 2.0 / 0.2 / 0.0 | 圆半径、参考速度与固定航向 |
| `heading_mode` / `start_side` / `direction` | `fixed` / `top` / `ccw` | 航向模式（`fixed`/`tangent`）、起始端点与方向 |
| `Td` / `tau_v` | 0.22 / 0.43 | 输入死区与平移速度响应时间常数（s） |
| `map_frame` / `mocap_state_timeout` | `map` / 0.10 | 地图帧与动捕超时（s） |
| `wait_for_experiment_start` / `trial_id` | `false` / `trial_01` | 统一实验事件门控 |

旧的 `leader_circle_closed_loop_map.launch.py`（默认 `state_source:=mocap`）仍保留兼容；`leader_circle_closed_loop.py` 仍可用 `ros2 run` 直接启动（仅 `odometry/filtered`，无 TF/动捕）。

### leader_eight_closed_loop_map — Map 系闭环 8 字轨迹

该节点支持 `odom_tf` 与 `mocap` 两种状态源，并跟踪以第一帧有效 map 位姿为交点的 8 字轨迹。

```bash
ros2 launch homo_multirobot_formation_control leader_eight_closed_loop_map.launch.py \
  namespace:=robot1 state_source:=odom_tf \
  amplitude_x:=2.0 amplitude_y:=1.0 speed:=0.2 heading:=0.0
```

| 常用命令行参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `amplitude_x` / `amplitude_y` / `speed` | 2.0 / 1.0 / 0.2 | 轨迹半幅与沿曲线参考速度 |
| `state_source` | `odom_tf` | `odom_tf` 或 `mocap` 状态源 |
| `mocap_pose_topic` / `mocap_twist_topic` | `mocap/pose` / `mocap/twist` | map 系动捕状态话题 |
| `Td` / `tau_v` | 0.22 / 0.43 | 输入死区与平移速度响应时间常数（s） |

使用 `state_source:=mocap` 时，两个动捕话题的 `header.frame_id` 必须为 `map`。

### record_trajectory — 轨迹记录与画图

```bash
# 使用包内默认 YAML（自动读控制器参数生成标签，无需手动指定 tag）
ros2 run homo_multirobot_formation_control record_trajectory.py \
  --ros-args

# 使用自定义 YAML；命令行参数会覆盖 YAML 中的同名值
ros2 run homo_multirobot_formation_control record_trajectory.py \
  --ros-args -p config_file:=/abs/path/record_trajectory.yaml -p duration:=60.0

# 实物 + 自定义标签
ros2 run homo_multirobot_formation_control record_trajectory.py \
  --ros-args -p mode:=real -p tag:=hpc_mass8_r2 \
  -p trial_id:=trial_01 -p controller:=artstein_hpc \
  -p leader_ns:=/virtual_leader -p follower_ns:=/robot2 \
  -p radius:=2.0 -p duration:=30.0

# 动捕状态：先启动动捕适配器和动捕版控制器，再直接记录 map 系 pose/twist
ros2 launch homo_multirobot_localization mocap_two_robots.launch.py
# 动捕控制器启动命令见 doc/controller_variants.md
ros2 run homo_multirobot_formation_control record_trajectory.py \
  --ros-args -p state_source:=mocap
```

默认配置文件是 `config/record_trajectory.yaml`，采用与编队控制器一致的 ROS 2 参数格式
`/**: ros__parameters:`。`config_file` 为空时加载该文件；指定 `config_file` 可切换实验配置，
且显式 `-p` 参数优先于 YAML。

`controller_node_name` 非空时，记录器会在创建状态订阅前无限等待该控制器的参数服务
就绪并成功返回一次参数，因此可以先启动记录器、再启动控制算法；按 Ctrl-C 可停止等待。
留空则跳过控制器参数采集，立即开始记录，但 `metadata.yaml` 的 `controller_parameters` 将为空。

| 参数              | 默认值           | 说明                                                 |
| ----------------- | ---------------- | ---------------------------------------------------- |
| `leader_ns`     | /robot1          | Leader 命名空间                                      |
| `follower_ns`   | /robot2          | Follower 命名空间                                    |
| `duration`      | 30.0             | 记录时长 (s)                                         |
| `mode`          | sim              | `sim` 或 `real`，决定输出子目录                  |
| `tag`           | 自动生成         | 文件名标签，留空则从控制器参数自动生成               |
| `radius`        | 0.0              | 编队理想半径，>0 时在距离图上画参考虚线              |
| `out_dir`       | 包内 robot_traj/ | 输出根目录                                           |
| `trial_id`      | `trial_01`     | 重复实验编号                                         |
| `controller`    | 控制器节点名     | 控制器标签，如 `original_4d_hpc`、`artstein_hpc` |
| `state_source`  | `ekf_tf`         | `ekf_tf`：EKF 里程计经 TF 转 map；`mocap`：直接订阅 `/mocap/pose` 和 `/mocap/twist`；`sim_odom`：直接订阅 `<ns>/<odom_topic>`（Gazebo 原生 odom） |
| `odom_topic`    | `odom`           | `sim_odom` 模式订阅的 odom 话题（相对 `<ns>`） |

`state_source:=mocap` 直接使用 `mocap_two_robots.launch.py` 适配器发布的 map 系状态；仅当
Leader 和 Follower 都已收到 pose 与 twist 后，记录器才开始计时和写入样本。

**输出**：
每次运行创建一个独立目录 `{out_dir}/{mode}/{tag}_{timestamp}/`，其中包括：

- `check.png` — 六子图（XY轨迹、Leader-Follower距离、Vx/Vy、速度模长、X-t、Y-t）
- `raw.csv` — MATLAB 可直接 `readtable` 的原始数据
- `metadata.yaml` — 与本次数据对应的实验元数据

**自动参数读取**：如果不指定 `tag`，脚本从 follower 命名空间下的控制器节点
自动读取 `mass, radius, control_rate, m_p, Kp_yaw, K_ff, Kd_yaw, tol`，
以及适用时的 `hpc_c_min, initial_min_lambda, switch_min_lambda`，并：

- 生成实验目录标签（如 `m8_r2_f35_20260818_143000/`）
- 在图上方黄框中显示完整参数组合

CSV 包含时间、Leader/Follower 的 map 系位置、实际速度分量、实际速度模长和
Leader-Follower 距离字段，以 follower 时间为基准对齐 leader 数据点，可直接使用
MATLAB 的 `readtable` 读取。

YAML 元数据包含实验编号、重复试验编号、平台、控制器、记录话题、控制器参数、
Gazebo 延迟参数以及对应的 CSV/PNG 文件名。`target_index` 和期望 Follower 位置
当前写为 `null`，因为记录器不读取控制器内部的编队点切换状态；使用 `m_p:=1` 时，
可在 MATLAB 后处理中根据固定编队偏置计算期望位置。

## 诊断工具脚本

### measure_mocap_velocity_model — 动捕速度模型测试

使用动捕全局速度做重复阶跃实验，并比较一阶滞后和固定加速度模型。测试前请清空场地，确认仅待测机器人可运动。

```bash
# 平移：使用 sqrt(vx_map^2 + vy_map^2) 作为响应速度
ros2 run homo_multirobot_formation_control measure_mocap_velocity_model.py \
  --mode move --target 0.15 --trials 5

# 偏航：使用动捕 angular.z 作为响应速度
ros2 run homo_multirobot_formation_control measure_mocap_velocity_model.py \
  --mode turn --target 0.30 --trials 5
```

默认读 `/robot2/mocap/twist`、向 `/robot2/cmd_vel` 发布；可用 `--namespace /robot1` 切换。每次运行写入 `robot_traj/real/model_identification/<timestamp>/` 下的 `samples.csv`、`fit_summary.csv`、`metadata.json` 和 `comparison.png`。`--target` 必填；动捕超时、异常和脚本结束都会发布零速度。

### measure_mocap_step_latency — 动捕速度阶梯时延测试

测试前清空场地，确认仅待测机器人可运动。脚本按 `0 → 0.3 → 0.6 → 0.3 → 0 m/s`
的阶梯速度循环发送 `/robot2/cmd_vel`，每个台阶保持 3 s，每轮前先零速稳定 2 s，
默认重复 5 轮。每次 `cmd_vel` 发布都会记录时间，每个台阶的首次发布标记为
`is_edge=true`。时延定义为该首次发布到动捕速度首次越过“命令前实测初速 → 目标速度”
阶跃的 10% / 90% 的时刻；测量使用本机接收动捕消息的时间，因此包含动捕、DDS 和
本机处理时延。

```bash
# 默认序列 0 -> 0.3 -> 0.6 -> 0.3 -> 0，重复 5 轮
ros2 run homo_multirobot_formation_control measure_mocap_step_latency.py \
  --namespace /robot2

# 自定义序列与参数
ros2 run homo_multirobot_formation_control measure_mocap_step_latency.py \
  --namespace /robot2 --sequence "0,0.3,0.6,0.3,0" \
  --trials 3 --hold-seconds 3.0 --settle-seconds 2.0
```

默认读 `/robot2/mocap/twist`、向 `/robot2/cmd_vel` 发布；`--sequence` 支持逗号或空格
分隔的非负前进速度（末尾非零时会自动补一个 0 台阶）。`--cmd-rate` 控制指令重发频率
（默认 20 Hz），`--onset-fraction` / `--target-fraction` 控制 10% / 90% 阈值，
`--baseline-window` 控制命令前实测初速的取窗口中位数，`--mocap-timeout` 超时会报错并
停车。运行结束或异常时都会发布零速度。

每次运行写入 `robot_traj/real/step_latency/<timestamp>/`：

- `commands.csv` — 每次 `cmd_vel` 的发送时刻（`elapsed_s` 为轮内相对时间，`is_edge` 标记台阶首条命令）
- `samples.csv` — 动捕速度样本（`elapsed_s` 与命令时刻使用同一单调时钟）
- `latency_trials.csv` / `latency_summary.csv` — 每轮每次换速的 10%/90% 时延与统计
- `sequence.png` — 指令阶梯、动捕速度及每次换速命令的发送时刻
- `step_latency.png` — 各速度变化相对命令时刻的响应曲线与 10%/90% 阈值线
- `latency_summary.png` — 各速度变化的时延均值柱状图
- `metadata.json` — 本次运行的参数与时延定义

时延阈值以命令发布前 0.2 s 内的动捕速度中位数作为初速，目标取命令值。若某个台阶在
保持时间内无法达到目标比例（例如认为 0.6 m/s 实际达不到），该项记为缺失；可用
`--target-fraction` 降低比例或增大 `--hold-seconds` 后重测。

### 实物实验自动归位与同步录制

先启动动捕和两台实车 bringup。编辑仓库内的
`config/formation_real_auto_trial.yaml`，填写 Leader/Follower 的
`*_start_x/y/yaw`，确认场地清空且急停可用后，将
`targets_configured` 改为 `true`。随后直接执行（不带参数即读取仓库内该文件）：

```bash
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  trial_id:=trial_01
```

如需每轮实验各用一份参数快照，可另存为 `/绝对路径/experiment_real.yaml` 再显式传入
`experiment_config:=...`；`experiment_config` 接受绝对路径，省略时默认使用
`share/homo_multirobot_formation_control/config/formation_real_auto_trial.yaml`
（`--symlink-install` 下软链回仓库源码里的同名文件）。`targets_configured` 仍为
`false` 时 launch 会报 "experiment_config is locked" 并拒绝启动。

协调节点依次归位 Leader、Follower，稳定后用统一事件启动 Leader 绕圈、
6D Map-HPC Artstein Follower 和记录器；记录器以该事件为 `t=0`。实验结束后统一停车并
保存。下一轮仅更换 `trial_id`；输出目录仍为 `{tag}_{timestamp}`，不包含 trial ID。
定位过期、归位超时、READY 丢失或车间距过小都会中止并发布零速度。自动归位不提供
避障，禁止在未清空场地时使用。

#### 状态源与仿真模式（`state_source` / `use_sim_time` / `record_mode`）

默认 `state_source:=mocap`（实车 + 动捕）。三种状态源都支持，同一组 launch 参数会同时
下发给协调器、Leader、Follower 和记录器：

```bash
# 实车 + 动捕（默认）
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  state_source:=mocap use_sim_time:=false

# 仿真 + EKF（需要 map→<ns>_odom TF）
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  state_source:=ekf_tf use_sim_time:=true

# 仿真 + Gazebo 原生 odom（无需 EKF/slam）
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  state_source:=sim_odom use_sim_time:=true odom_topic:=odom
```

`use_sim_time` 与 `record_mode` 也可写在实验 YAML 中（launch 参数默认 `auto` 时采用 YAML 值，
命令行可覆盖）。`record_mode` 为 `auto` 时跟随 `use_sim_time`：`true` → 记录到 `robot_traj/sim/`，
`false` → `robot_traj/real/`；也可显式传 `record_mode:=sim` / `record_mode:=real` 覆盖。

`trial_id` 同样以实验 YAML 为准（launch 参数默认 `auto`）：修改
`formation_real_auto_trial.yaml` 的 `trial_id` 会同步下发给协调器/Leader/Follower/记录器，
并**覆盖** `record_trajectory.yaml` 里的 `trial_id`；命令行 `trial_id:=...` 仍可覆盖。

#### 电机延迟模拟（`use_motor_delay`）

默认关闭。实验 YAML 打开后，Follower 控制器输出改到 `cmd_vel_raw`，由 `sim_motor_delay`
节点模拟电机一阶滞后 + 纯传输延迟后再转发到 `cmd_vel`。延迟节点在 `/experiment/start`
之前不发布，避免与协调器的归位指令抢 `cmd_vel`。

```yaml
use_motor_delay: true
motor_tau: 0.43        # 一阶滞后时间常数（s），应与控制器 tau 一致
transport_delay: 0.35  # 纯传输延迟（s），应与控制器 Td 一致
delay_max_accel: 0.6
delay_max_angular_accel: 1.0
```

打开后 metadata 的 `delay_parameters` 会记录这些值（`transport_delay` 等）。

`follower_executable` 可选择 Follower 控制器（默认 `formation_control_node_6d_map_hpc_artstein`，
可换成 `formation_control_node_6d_ltv_mpc`）；`controller_config` 指定对应的控制器参数 YAML。
记录器的 `controller_node_name` 会自动跟随 `follower_executable`。
这两个参数也可写在实验 YAML 的 `follower_executable` / `controller_config` 中（launch 参数为默认
`auto` 时采用 YAML 值，命令行可覆盖）；`controller_config` 可写相对 `config/` 的文件名
（如 `formation_single_follower_6d_ltv_mpc.yaml`）或绝对路径，留空则使用 launch 内置默认路径。

#### 分阶段开关（`enable_leader_trajectory` / `enable_follower_control` / `enable_recording`）

三个开关决定归位稳定后是否启动对应节点，默认值都在
`config/formation_real_auto_trial.yaml` 中，默认全为 `false`：

| 开关 | 为 `false` 时 | 为 `true` 时 |
|------|---------------|--------------|
| `enable_leader_trajectory` | 不启动 `leader_circle_closed_loop_map.py`，Leader 归位后保持停车 | 归位稳定后启动 Leader 绕圈 |
| `enable_follower_control` | 不启动 `formation_control_node_6d_map_hpc_artstein`，Follower 归位后保持停车 | 归位稳定后启动编队控制器 |
| `enable_recording` | 不启动 `record_trajectory.py`，不产生 CSV/PNG | 随 `start` 事件开始录制 |

launch 参数同名，默认 `auto` 表示读取 YAML；也可在命令行直接覆盖。协调节点只等待
**已启用**节点的 READY 心跳，未启用组件不会造成 READY 超时。三个开关全为 `false`
时，两车归位稳定后协调节点发布停车、进入 `FINISHED` 并退出，因此可以单独验证自动
归位是否准确：

```bash
# 只验证自动归位：不跑 Leader 绕圈、不跑 Follower 编队、不录制
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  experiment_config:=/绝对路径/experiment_real.yaml \
  enable_leader_trajectory:=false \
  enable_follower_control:=false \
  enable_recording:=false

# 只开 Follower 编队（Leader 静止，验证控制器跟随静止目标）
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  experiment_config:=/绝对路径/experiment_real.yaml \
  enable_follower_control:=true

# 全部启用（等价于三个开关都为 auto 且 YAML 中为 true）
ros2 launch homo_multirobot_formation_control formation_real_auto_trial.launch.py \
  experiment_config:=/绝对路径/experiment_real.yaml \
  enable_leader_trajectory:=true \
  enable_follower_control:=true \
  enable_recording:=true
```

只关闭部分组件时，`/experiment/context` 中会记录 `enabled_components`，便于事后
区分该轮实验是否真的跑了对应环节。

## 完整联调

### 标准双机联调（robot1=Leader 仿真, robot2=Follower 仿真）

```bash
# 1. Gazebo 双机仿真 + 里程计链路 (rf2o + EKF)
ros2 launch homo_multirobot_localization sim_rf2o_ekf_two_robots.launch.py \
  use_rviz:=false

# 2. 地图 + slam_toolbox 定位
ros2 launch homo_multirobot_nav slam_toolbox_loc_two_robots.launch.py \
  x1:=0.0 y1:=0.0 yaw1:=0.0 \
  x2:=2.0 y2:=0.0 yaw2:=0.0

# 4. 键盘遥控领航者
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/robot1/cmd_vel
```

控制器变体的双机启动参数见 [doc/controller_variants.md](doc/controller_variants.md)。

### 虚拟 Leader 联调（只跑 Follower 仿真/实车，Leader 由程序虚拟）

```bash
# ===== 终端 1：只启动 Follower 的 Gazebo 仿真 + 定位链路 =====
ros2 launch homo_multirobot_localization sim_rf2o_ekf_single_robot.launch.py \
  robot_namespace:=/robot2 robot_prefix:=robot2_ \
  robot_x:=2.0 robot_y:=0.0 robot_yaw:=0.0

# ===== 终端 2：Follower 已知地图定位 =====
ros2 launch homo_multirobot_nav slam_toolbox_loc_single_robot.launch.py \
  namespace:=/robot2 prefix:=robot2_ \
  map_name:=sim_room1_map \
  map_start_x:=2.0 map_start_y:=0.0 map_start_yaw:=0.0

# ===== 终端 3：虚拟 Leader 绕圈 =====
# 启动命令见 doc/controller_variants.md 的“虚拟 Leader”章节

```

控制器变体跟随 `/virtual_leader` 的命令见 [doc/controller_variants.md](doc/controller_variants.md)。

## 验证

```bash
# 检查 cmd_vel 连续发布
ros2 topic hz /robot2/cmd_vel

# 查看 TF 树
ros2 run tf2_tools view_frames

# 验证 map → base_footprint TF
ros2 run tf2_ros tf2_echo map robot2_base_footprint
```
