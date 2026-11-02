# 控制器变体

本文档收录 4D 与 6D 控制器变体的算法说明和启动示例。4D 使用 map 系双积分器状态
`[p_x,p_y,v_x,v_y]`；6D 使用混合系状态 `[p_x,p_y,theta,v_x^b,v_y^b,omega]`，位置和航向在 map 系、速度在车体系。

## 版本概览

| 版本 | Launch 文件 | 可执行文件 | 编队策略 |
| --- | --- | --- | --- |
| 4D | `formation_single_follower.launch.py` | `formation_control_node` | 离散多边形 + `tol` 切换 |
| 4D Artstein | `formation_single_follower_4d_artstein.launch.py` | `formation_control_node_4d_artstein` | 离散多边形 + 延迟/电机预测 |
| 4D Artstein-LQR | `formation_single_follower_4d_artstein_lqr.launch.py` | `formation_control_node_4d_artstein_lqr` | Artstein 预测后的 DARE-LQR |
| 6D（边界投影） | `formation_single_follower_6d.launch.py` | `formation_control_node_6d` | 连续边界投影 |
| 6D+OA | `formation_single_follower_6d_oa.launch.py` | `formation_control_node_6d_oa` | 连续边界投影 + QP 避障 |
| 6D Disc | `formation_single_follower_6d_disc.launch.py` | `formation_control_node_6d_disc` | 离散多边形 + `tol` 切换 |
| 6D Artstein Disc | `formation_single_follower_6d_artstein_disc.launch.py` | `formation_control_node_6d_artstein_disc` | 离散多边形 + 平移/yaw 延迟预测 |

> 这些 launch 是否可直接运行取决于相应可执行文件是否已在 `CMakeLists.txt` 中启用并完成构建。

## 4D

4D 将机器人建模为 map 系双积分器。线性反馈经 `lpc2hpc` 齐次升级；运行时以齐次范数计算非线性 warping。`m_p` 个安全编队点均匀分布在以 Leader 为中心、`radius` 为半径的圆上，Follower 选择最近点，并用 `tol` 防止频繁切换；yaw 使用独立比例加前馈控制。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 \
  mass:=2.0 control_rate:=20.0 \
  hpc_c_min:=0.1 initial_min_lambda:=1.0 switch_min_lambda:=4.0
```

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `mass` | 2.0 | 双积分器等效质量 |
| `m_p` | 4 | 安全编队点数量 |
| `radius` | 2.0 | 编队圆半径（m） |
| `tol` | 0.1 | 编队点切换容差（m） |
| `hpc_c_min` | 0.1 | HPC 齐次范数下界 |
| `initial_min_lambda` | 1.0 | 初始反馈极点尺度下界 |
| `switch_min_lambda` | 4.0 | 编队点切换后反馈极点尺度下界 |

## 4D Artstein 与 LQR 对照

4D Artstein 在进入原始 4D HPC 前执行输入延迟补偿 `Td` 和一阶电机前向预测 `tau`；它不将电机极点增广进 HPC 系统矩阵，因此仍保持双积分器与 `A_h^2=0` 的结构。严格消融时，除设置 `tau:=0.0 Td:=0.0` 外，还应同步关闭仿真延迟注入参数。

```bash
# Gazebo：预测模型与延迟注入参数对齐
ros2 launch homo_multirobot_formation_control formation_single_follower_4d_artstein.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 \
  tau:=0.43 Td:=0.22 control_rate:=20.0 mass:=2.0 hpc_c_min:=0.1 \
  initial_min_lambda:=1.5 switch_min_lambda:=4.0 min_cmd_vel:=0.0 \
  max_linear_accel:=0.4 use_motor_delay:=true \
  motor_tau:=0.43 transport_delay:=0.22 delay_max_accel:=0.4 \
  leader_vel_lpf_tau:=0.0 enable_radial_safety:=true

# DARE-LQR 对照组
ros2 launch homo_multirobot_formation_control formation_single_follower_4d_artstein_lqr.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 \
  tau:=0.43 Td:=0.22 control_rate:=20.0 mass:=2.0 radius:=2.0 \
  max_linear_vel:=0.5 max_linear_accel:=0.4 min_cmd_vel:=0.0 \
  q_px:=40.0 q_py:=40.0 q_vx:=1.0 q_vy:=1.0 r_ux:=0.02 r_uy:=0.02
```

`enable_radial_safety` 默认开启。它使用相对 Leader 的实际径向速度和保守制动能力，限制仍会让 Follower 向圆心靠近的速度分量，为延迟链路留出刹停距离；关闭仅建议用于对照实验。实物或外部执行器使用时，`Td`、`tau` 与 `max_linear_accel` 应取实测的保守值。

## 纯动捕 4D

先启动 `mocap_two_robots.launch.py`。下列控制器直接读取 `/robotN/mocap/pose` 与 `/robotN/mocap/twist` 的 map 系状态；不依赖 `map -> robotN_odom` TF。任一状态超过 `0.10 s` 未更新时，控制器发布零 `/robot2/cmd_vel` 并重置内部初始化。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_mocap.launch.py
ros2 launch homo_multirobot_formation_control formation_single_follower_4d_artstein_mocap.launch.py
```

## 6D

详细数学推导见 [kinematic_homogeneous_control.md](kinematic_homogeneous_control.md)。核心要点：

1. 位置/航向在 map 系、速度在车体系，输出天然对应 `cmd_vel`。
2. 误差在 Leader 车体系下计算；Follower 速度按相对航向旋转后求差，控制力再转回 Follower 车体系。
3. 边界投影编队使用
   $d=r_s(p_f-p_l)/\|p_f-p_l\|$，连续光滑且没有离散切换。
4. 含 Leader 速度耦合项的时变 `A_l` 每周期更新；Leader 速度或相对 yaw 变化超过阈值时重算 HPC 参数。
5. yaw 控制集成于 3×6 增益的第三通道。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_6d.launch.py

# 参数示例
ros2 launch homo_multirobot_formation_control formation_single_follower_6d.launch.py \
  radius:=1.0 mass:=8.0 I:=1.0 wheel_max_omega:=10.0

# LPC 消融对照
ros2 launch homo_multirobot_formation_control formation_single_follower_6d.launch.py \
  use_hpc:=false
```

## 6D+OA

6D+OA 在 6D HPC 的候选速度后插入基于 `/scan` 的 QP 避障融合：

```text
HPC 期望力 -> 坐标系旋转 -> 前向欧拉积分 -> 候选速度 v_hpc
                                             ↓
/scan -> 点云滤波 -> 欧几里得聚类 -> 障碍物列表 -> QP 融合 -> 运动学约束 -> cmd_vel
```

它滤除无效激光点、按相邻点间距聚类、取每簇最近点作为障碍物位置，并通过多帧匹配估计速度。
决策变量为车体系命令 $v=[v_x,v_y,omega]$，目标是尽量接近 `v_hpc`，同时以软约束限制向障碍物接近的速度；求解使用 Eigen 内的投影梯度下降与 Armijo 回溯。

适用于圆柱体、球体等光滑曲面障碍物；不适用于正方体、长方体等多面体，后者会导致最近点在表面间跳变。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_oa.launch.py

ros2 launch homo_multirobot_formation_control formation_single_follower_6d_oa.launch.py \
  safety_distance:=0.6 radius:=1.0 obstacle_weight:=1.5
```

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `scan_topic` | `scan` | Follower 命名空间下的 LaserScan 话题 |
| `safety_distance` | 0.5 | 进入该距离后要求主动后退 |
| `obstacle_weight` | 1.0 | 避障代价权重 |
| `time_horizon` | 0.5 | 碰撞预测时域（s） |
| `max_obstacles` | 10 | 最大考虑障碍物数 |
| `cluster_tolerance` | 0.1 | 聚类距离阈值（m） |
| `min_cluster_size` | 5 | 每簇最少激光点数 |

## 6D Disc

6D Disc 将 `m_p` 个编队点均匀放在安全圆上，并用 `tol` 形成切换迟滞；相对连续边界投影版本，它可避免小半径圆轨迹下的投影震荡。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_disc.launch.py

ros2 launch homo_multirobot_formation_control formation_single_follower_6d_disc.launch.py \
  radius:=1.0 m_p:=4 tol:=0.1 \
  mass:=1.5 I:=0.3 omega_d:=0.8 omega_d_theta:=0.8
```

## 6D Artstein Disc

该版本不把 `R(theta)` 引入全局常值 6×3 Artstein kernel，而是在进入 6D Disc HPC 前分别做 map 系平移 4D Artstein 预测与 yaw 2D Artstein 预测；预测 map 速度再按预测 yaw 转回车体系，得到预测 6D 状态。

```text
measured follower [p_map, theta, v_body, omega]
    -> v_body 转 map 系
    -> map-frame 4D Artstein 平移预测 + 2D Artstein yaw 预测
    -> 预测速度按预测 yaw 转回 body 系
    -> predicted 6D Disc state
    -> 6D Disc HPC -> 轮速/速度/加速度约束 -> cmd_vel
```

Leader 按当前 body twist 外推 `Td+tau`，从而与预测后的 Follower 状态对齐。`initial_min_lambda` 与 `switch_min_lambda` 直接表示闭环极点尺度下界；HPC 参数只在初始化、编队点切换或 Leader twist/相对 yaw 触发重建时更新。

Artstein 预测只补偿模型内输入延迟和一阶执行器滞后，不能突破速度、轮速或加速度饱和。`delay_max_accel` 仅约束 `sim_motor_delay.py`，控制器约束应使用 `max_linear_accel` 和 `max_angular_accel`。详细理论见 [6d_artstein_disc_theory.md](6d_artstein_disc_theory.md)。

```bash
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_artstein_disc.launch.py

# Gazebo：预测模型与延迟注入参数对齐
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_artstein_disc.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 \
  use_motor_delay:=true motor_tau:=0.43 transport_delay:=0.22 delay_max_accel:=0.5 \
  radius:=2.5 mass:=2.0 I:=1.0 m_p:=4 tol:=0.1 \
  tau:=0.43 tau_yaw:=0.43 Td:=0.22 control_rate:=20.0 hpc_c_min:=0.7 \
  initial_min_lambda:=1.0 switch_min_lambda:=2.5 \
  max_linear_vel:=0.5 max_angular_vel:=0.3 \
  max_linear_accel:=0.5 max_angular_accel:=0.5

# LPC 消融：关闭齐次升级，但保留预测层
ros2 launch homo_multirobot_formation_control formation_single_follower_6d_artstein_disc.launch.py \
  leader_ns:=/robot1 follower_ns:=/robot2 use_motor_delay:=true use_hpc:=false
```

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `tau` | 0.43 | 平移通道一阶执行器预测时间常数 |
| `tau_yaw` | 0.43 | yaw 通道一阶执行器预测时间常数 |
| `Td` | 0.22 | 纯输入/传输延迟补偿时间 |
| `hpc_c_min` | 0.5 | HPC 齐次范数下界 |
| `initial_min_lambda` | 1.0 | 初始目标点最小线性闭环带宽 |
| `switch_min_lambda` | 4.0 | 编队点切换后的临时最小闭环带宽 |
| `hpc_vel_threshold` | 0.3 | 触发 HPC 重算的 Leader twist 变化阈值 |
| `hpc_yaw_threshold` | 0.3 | 触发 HPC 重算的相对 yaw 变化阈值 |
| `stability_margin` | 0.01 | `A+B*K` Hurwitz 检查裕度 |

## 虚拟 Leader 联调

```bash
# Follower 仿真与定位、虚拟 Leader 启动后
ros2 launch homo_multirobot_formation_control formation_single_follower_6d.launch.py \
  leader_ns:=/virtual_leader follower_ns:=/robot2
```

## 领航者轨迹脚本

以下脚本没有独立 YAML 参数文件，因此示例显式给出常用参数；未列出的高级参数以脚本的 ROS 2 参数声明为准。

### 开环圆与 8 字

```bash
ros2 run homo_multirobot_formation_control leader_circle.py --ros-args -r __ns:=/robot1 \
  -p radius:=1.0 -p speed:=0.3 -p heading:=0.0 -p direction:=ccw -p rate:=20.0

ros2 run homo_multirobot_formation_control leader_eight.py --ros-args -r __ns:=/robot1 \
  -p amplitude_x:=2.0 -p amplitude_y:=1.0 -p period:=10.0 -p heading:=0.0 -p rate:=20.0
```

| 脚本 | 常用参数 | 默认值 | 作用 |
| --- | --- | --- | --- |
| `leader_circle.py` | `radius` / `speed` | 1.0 / 0.3 | 圆半径（m）与切向速度（m/s） |
| `leader_circle.py` | `heading` / `direction` / `rate` | 0.0 / `ccw` / 20.0 | 固定航向（deg）、转向与发布频率（Hz） |
| `leader_eight.py` | `amplitude_x` / `amplitude_y` / `period` | 2.0 / 1.0 / 10.0 | 8 字 X/Y 半幅（m）与指令周期（s） |
| `leader_eight.py` | `heading` / `rate` | 0.0 / 20.0 | 固定航向（deg）与发布频率（Hz） |

两者均为开环 `cmd_vel` 指令，不使用位置反馈；`leader_eight.py` 的 Y 通道频率为 X 通道的两倍。

### 虚拟 Leader

虚拟 Leader 不依赖仿真或实车，直接发布 `<ns>/odometry/filtered` 和 `map -> <prefix>_odom` 静态 TF。

```bash
ros2 run homo_multirobot_formation_control virtual_leader_circle.py \
  --ros-args -r __ns:=/virtual_leader \
  -p center_x:=0.0 -p center_y:=0.0 -p radius:=2.0 -p speed:=0.5 \
  -p direction:=ccw -p rate:=50.0
```

| 常用参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `center_x` / `center_y` | 0.0 / 0.0 | map 系圆心坐标（m） |
| `radius` / `speed` | 2.0 / 0.5 | 圆半径（m）与切向速度（m/s） |
| `direction` / `rate` | `ccw` / 50.0 | 方向与发布频率（Hz） |

## 延迟诊断

### measure_motor_latency

测量 `cmd_vel` 发出到车轮实际转动的响应延迟：

```bash
# 实物：同时对比 raw odom 与 EKF 延迟
python3 measure_motor_latency.py --ns /robot2 --raw-odom-topic /odom --trials 10

# 仿真：仅测 EKF 链路
python3 measure_motor_latency.py --ns /robot1 --trials 5
```

每轮执行静止检测、阶跃命令、odom 阈值检测和倒车复位；`/odom` 与 `/odometry/filtered` 的延迟差即 EKF 滤波开销。

### measure_cross_machine_delay

在 Follower 侧测量 Wi-Fi 下 Leader 话题端到端延迟：

```bash
python3 measure_cross_machine_delay.py \
  --topic /robot1/odometry/filtered --duration 60 --csv /tmp/delay.csv
```

输出 avg/P50/P95/P99 延迟统计。测量前必须用 chrony 同步两台机器时钟，否则 `header.stamp` 与接收时刻不在同一时间基准。

### 延迟链路

```text
实物: 编码器 -> STM32(20Hz) -> 串口 -> /odom(20Hz) -> EKF -> /odometry/filtered -> 控制器(20Hz)
                                                                                         -> cmd_vel -> STM32 -> 电机
Leader: /odometry/filtered -> DDS/Wi-Fi -> Follower 回调 -> 控制器
```

| 延迟段 | 测量工具 | 仿真典型值 | 实物 |
| --- | --- | --- | --- |
| 网络（Leader→Follower） | `ros2 topic delay` + `avg_leader_age` | ~7 ms | 待测 |
| 电机响应（cmd_vel→轮转） | `measure_motor_latency.py` | ~80–100 ms（rf2o） | 待测 |
| EKF 滤波 | raw 与 EKF 延迟差 | ~14 ms | 待测 |
| 数据源频率上限 | `ros2 topic hz /odom` | ~10 Hz（rf2o） | 20 Hz（STM32 固件） |

实物 `/odom` 为 20 Hz；EKF 与控制频率不应超过此测量更新上限。
