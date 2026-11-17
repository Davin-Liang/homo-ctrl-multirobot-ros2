# 实物编队实验自动归位与同步录制设计

## 背景

当前实物实验依次在不同终端启动轨迹记录器、Leader 绕圈节点和 Follower
编队控制器。记录器收到第一条状态消息便开始计时，而两台机器人在上一轮实验结束后
停留于不同位置，因此不同 trial 的 Follower 录制起点和三个节点的启动时刻均不一致。

本设计增加一条命令完成两车归位、稳定性检查、节点同步触发、定时停止和轨迹保存，
使每轮实验从近似相同的绝对 `map` 位姿开始。

## 目标

- Leader 和 Follower 在正式实验前自动低速移动到配置的固定
  `(map_x, map_y, map_yaw)`。
- 归位时只有一个节点拥有两车运动命令的发布权，避免 `/cmd_vel` 多发布者冲突。
- Leader 圆轨迹、Follower 编队控制和轨迹记录由同一个事件同步开始。
- Follower 在开始事件处清空 Artstein 历史、前馈状态并重新初始化控制器。
- 实验到时后统一停止两车并保存数据；异常路径始终停车。
- 保留现有手动 launch 和脚本行为，自动流程由独立 launch 显式启用。

## 非目标

- 不负责启动动捕系统、实车硬件 bringup 或网络基础设施。
- 不增加全局路径规划或动态避障；归位场地必须提前清空。
- 不扩展到其他 Follower 控制器变体。本次只支持
  `formation_control_node_6d_map_hpc_artstein`。
- 不改变现有轨迹输出目录的 `{tag}_{timestamp}` 命名规则。

## 总体架构

新增 `experiment_trial_coordinator.py` 作为实验状态机，并新增
`formation_real_auto_trial.launch.py` 一次性启动以下节点：

- 实验协调节点；
- 等待触发的 `leader_circle_closed_loop_map.py`；
- 等待触发的 `formation_control_node_6d_map_hpc_artstein`；
- 等待触发的 `record_trajectory.py`。

各节点启动后先订阅状态并周期发布 READY，但在统一开始事件之前完全不向
`/cmd_vel` 发布消息，记录器也不写入正式轨迹。协调节点在归位阶段独占 Leader 和
Follower 的 `/cmd_vel`。

## 状态机

协调节点按以下状态运行：

```text
WAIT_STATE
  -> POSITION_LEADER
  -> POSITION_FOLLOWER
  -> SETTLE
  -> WAIT_READY
  -> RUNNING
  -> WAIT_RECORDING_DONE
  -> FINISHED
```

任意运行状态均可因定位过期、归位超时、节点未就绪、车间距过小或进程关闭进入
`ABORT`。

### WAIT_STATE

等待 Leader 和 Follower 的有效 `map` 位姿、线速度与角速度。实物默认读取动捕
`mocap/pose` 和 `mocap/twist`。状态超过 `state_timeout` 未更新时不得进入归位。

### POSITION_LEADER

Follower 持续接收零命令，Leader 低速移动到固定目标位姿。Leader 连续满足位置、
航向、线速度和角速度容差达到 `stable_duration` 后进入下一状态。

### POSITION_FOLLOWER

Leader 持续接收零命令，Follower 低速移动到固定目标位姿。Follower 连续稳定后进入
`SETTLE`。顺序归位避免两车同时沿直线路径移动。

### SETTLE

两车均发布零速度，并再次检查两台车同时处于目标容差、速度容差和最小安全间距内。
连续稳定达到 `stable_duration` 后进入 `WAIT_READY`。

### WAIT_READY

等待 Leader、Follower 控制器和记录器均发布新鲜的 READY 心跳。三者就绪后，协调
节点发布最后一组零速度，停止作为运动命令发布者，等待一个所有权交接间隔，再发布带
本次 `trial_id` 的持久化开始事件。

### RUNNING

协调节点从开始事件计时。到达 `duration` 后发布停止事件，并进入
`WAIT_RECORDING_DONE`。

### WAIT_RECORDING_DONE

两车保持零速度，协调节点等待与当前 `trial_id` 匹配的 `recording_done`。超过保存超时
仍未收到确认时进入 `ABORT`，收到确认后进入 `FINISHED`。

### FINISHED 与 ABORT

`FINISHED` 在记录器确认保存后触发 launch 关闭。`ABORT` 连续发布两车零速度，发布
中止原因，并通知记录器将已有内容标记为无效诊断 trial；默认保留诊断数据。

## 归位控制

协调节点在 `map` 系计算位置误差，在当前机器人航向下将平移命令转换为车体系：

```text
e_map = target_position - measured_position
v_map = saturate(kp_position * e_map, max_linear_vel)
v_body = R(-yaw) * v_map
w = saturate(kp_yaw * wrap(target_yaw - yaw), max_angular_vel)
```

平移与角速度均施加每周期变化率限制。进入位置容差后仍继续修正航向；只有位置、航向、
线速度和角速度同时满足要求时才累计稳定时间。

建议默认值：

```yaml
max_linear_vel: 0.08
max_angular_vel: 0.25
position_tolerance: 0.03
yaw_tolerance: 0.05
speed_tolerance: 0.02
yaw_rate_tolerance: 0.05
stable_duration: 1.0
state_timeout: 0.15
positioning_timeout: 60.0
minimum_separation: 0.40
command_handoff_duration: 0.10
ready_timeout: 1.0
recording_done_timeout: 30.0
```

目标位姿没有安全默认值，必须在实验配置中显式提供且为有限数值。配置缺失或非法时，
协调节点在发布任何非零命令前失败退出。

## 同步协议

同步事件携带 `trial_id`，并采用 transient-local QoS，保证节点重连时仍能识别当前
trial。逻辑话题包括：

```text
/experiment/start
/experiment/stop
/experiment/abort
/experiment/context
/experiment/leader_ready
/experiment/follower_ready
/experiment/recorder_ready
/experiment/recording_done
```

开始、停止、READY 和保存完成事件使用 `std_msgs/msg/String`，其 `data` 为精确的
`trial_id`；中止事件同样使用字符串，格式固定为 `<trial_id>\t<reason>`，仅在第一个
制表符处分隔。`context` 使用 `std_msgs/msg/String` 携带 JSON，包含 trial ID、目标与
实测初始位姿、初始误差、归位耗时和稳定时长；协调节点进入 `WAIT_READY` 时先发布
transient-local context，记录器收到匹配 context 后才可发布 READY。READY 在暂停阶段
周期发布，协调节点只接受 `ready_timeout` 内收到的
心跳。每个节点只处理与当前 `trial_id` 匹配且尚未消费的事件，忽略重复事件。
`trial_id` 只写入元数据和关联同步事件，不加入输出目录名，也不影响控制算法。

## 节点行为

### Leader 圆轨迹节点

新增 `wait_for_experiment_start` 参数，默认 `false`。自动 launch 将其设为 `true`。

等待阶段订阅并校验状态，但完全不发布 `cmd_vel`。收到开始事件时：

- 将归位后的当前位置重新保存为圆轨迹参考 `p0`；
- 重置 `start_time`、命令历史、上一周期命令和加速度限制状态；
- 从既有 `start_side` 对应的固定圆轨迹初相位开始；
- 下一控制周期才发布第一条运动命令。

收到停止或中止事件时持续发布零速度并回到暂停状态。

### Follower 编队控制器

新增 `wait_for_experiment_start` 参数，默认 `false`。等待阶段保持状态订阅和新鲜度
检查，但不执行目标点选择、不初始化 HPC，也完全不发布 `cmd_vel`。

收到开始事件时：

- 设置 `controller_initialized_ = false`；
- 清空平移和偏航 Artstein 命令历史；
- 将上一命令初始化为最新实测速度；
- 清空 Leader 命令前馈的序列、低通与消费状态；
- 使用触发时最新的 Leader/Follower 状态重新选择编队点并初始化 HPC；
- 下一控制周期开始发布命令。

收到停止或中止事件时发布零速度、清空历史并回到暂停状态。若使用仿真延迟节点，停止
流程同时清空其延迟队列，避免旧命令在停止事件后继续输出。

### 轨迹记录器

新增触发式录制参数，现有自动起录行为保持为默认。自动 launch 启用触发式模式。

触发前记录器完成以下准备工作：

- 查询控制器和延迟节点参数；
- 创建全部状态订阅；
- 确认 Leader/Follower 都有完整且新鲜的状态；
- 已收到与当前 trial 匹配的 `/experiment/context`；
- 确认输出根目录可写；
- 发布 `recorder_ready`。

收到开始事件时清空所有轨迹数组，将该事件时刻设为统一 `t=0`，并从下一组状态消息
开始记录。收到停止事件后停止追加数据、保存 CSV/图表/元数据并发布
`recording_done`。不再以第一条状态消息到达时间隐式开始自动实验。

## 配置与启动

新增独立实验配置模板。目标位姿由用户依据固定动捕 `map` 坐标填写：

```yaml
experiment_coordinator:
  ros__parameters:
    targets_configured: false
    leader_start_x: 0.0
    leader_start_y: 0.0
    leader_start_yaw: 0.0
    follower_start_x: 2.0
    follower_start_y: 0.0
    follower_start_yaw: 0.0
    duration: 30.0
    position_tolerance: 0.03
    yaw_tolerance: 0.05
    stable_duration: 1.0
    max_linear_vel: 0.08
    max_angular_vel: 0.25
    minimum_separation: 0.40
```

模板中的坐标只是格式示例，并以 `targets_configured: false` 锁止。用户确认并填写目标
位姿后必须显式改为 `true`；否则协调节点在创建命令发布器前失败退出。

在动捕和两台实车 bringup 已启动后，每轮实验执行：

```bash
ros2 launch homo_multirobot_formation_control \
  formation_real_auto_trial.launch.py \
  experiment_config:=/absolute/path/to/experiment_real.yaml \
  trial_id:=trial_01
```

完成保存后本次实验节点自动退出。下一轮修改 `trial_id` 并重新运行同一命令。输出目录
继续使用既有 `{tag}_{timestamp}` 规则。

## 元数据

除现有字段外，`metadata.yaml` 增加：

- `trial_id`；
- Leader/Follower 目标初始位姿；
- 开始事件处的实测初始位姿及误差；
- READY、开始、停止和保存完成时刻；
- 归位耗时与稳定保持时长；
- 实验结果状态：`completed` 或 `aborted`；
- 中止原因（若有）。

## 错误与安全处理

- 所有异常、SIGINT 和 launch 关闭路径均发布两车零速度。
- 状态过期时立即停止当前运动，不使用旧位姿继续控制。
- 任一机器人超过归位超时则中止，不自动放宽容差。
- 两车间距小于 `minimum_separation` 时立即中止。
- 归位控制不提供障碍物避障；运行前仍需清空场地。
- 协调节点退出归位状态前确认控制器处于暂停，进入 RUNNING 前停止自身命令发布，避免
  `/cmd_vel` 所有权重叠。
- READY 心跳超过 `ready_timeout` 或任一实验进程退出时，中止实验而不是继续部分运行。

## 向后兼容

- 新的等待触发参数默认关闭。
- 现有 Leader、Follower 和记录器命令保持原有立即运行语义。
- 现有记录器输出目录规则不变。
- 自动功能集中在新 launch 中，不改变其他控制器变体。

## 测试

### 单元测试

- map 位置误差到 body 速度命令的坐标转换；
- 航向角环绕、速度饱和与变化率限制；
- 位姿/速度容差及连续稳定时间判断；
- 状态机合法转移、超时和最小间距中止；
- 重复同步事件只处理一次；
- READY 心跳过期时不能开始实验；
- Leader 开始事件重置参考、计时与历史；
- Follower 开始事件清空 Artstein 和前馈状态；
- 记录器触发前不记录，触发后从零时刻记录；
- stop/abort 路径始终产生零速度；
- 元数据包含目标、实测初始位姿和实验状态。

### 集成验证

- 使用模拟状态源验证完整状态机可从归位运行到保存完成；
- 验证开始事件后记录器先获得初始静止样本，运动命令随后出现；
- 验证 READY 缺失、状态超时和归位超时均不会启动正式实验；
- 实车低速空场测试两轮，核对两轮开始位置误差均在 `0.03 m` 内、航向误差均在
  `0.05 rad` 内；
- 核对现有手动 launch 未启用等待参数时行为不变。

## 验收标准

- 单条 launch 命令完成归位、同步开始、定时停止和保存。
- 每轮正式记录的首个 Follower 位姿均在配置目标的容差内。
- 记录时间零点不再取决于人工打开终端的先后顺序。
- Leader 与 Follower 控制器不会在归位阶段和协调节点同时发布运动命令。
- Follower 每轮均从清空后的 Artstein 历史和重新初始化的 HPC 状态开始。
- 任意异常路径不会留下非零速度命令。
