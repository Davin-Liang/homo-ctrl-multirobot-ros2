# C++ 6D 延迟感知 MPC Gazebo 编队控制 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 新增 C++/OSQP 6D 延迟感知 MPC 节点，在 Gazebo 中以 7 步纯时延和一阶执行器模型控制 Follower，并保留动捕状态接口。

**Architecture:** 复制 `formation_control_node_6d_map_hpc_artstein` 的 ROS 壳层，但不修改旧节点。`DelayAwareMpc6D` 使用凝聚式 QP：OSQP 稀疏结构只初始化一次；控制周期仅更新线性项、上下界和 warm start。

**Tech Stack:** ROS 2 Humble、C++17、Eigen 3、`osqp_vendor` C API、rclcpp、tf2、Python `unittest`/CTest。

## Global Constraints

- 不修改旧 map-HPC-Artstein 节点、YAML、launch 或行为。
- 默认 `control_rate=20.0`、`Td=transport_delay=0.35`、`tau=tau_yaw=motor_tau=0.43`；时延队列严格为 7 项。
- 参考为 map 系固定离散多边形：`m_p=4`、`radius=2.0`、`tol=0.1`；Leader 自转不旋转候选点。
- 不使用 Artstein、额外前向预测或 Leader `/cmd_vel` 前馈；Leader 在预测域内保持测得的 map twist。
- QP 约束 map 系命令和 slew；轮速缩放、控制器侧限速后的最终命令要转换回 map 系再写入队列。
- 默认 launch 同时启动 `sim_motor_delay.py`，链路为 `cmd_vel_raw → cmd_vel`；支持 `ekf_tf` 和 `mocap`。

---

### Task 1: 实现可测试的延迟模型、目标选择器和 OSQP 内核

**Files:**
- Create: `homo_multirobot_formation_control/include/homo_multirobot_formation_control/delay_aware_mpc_6d.hpp`
- Create: `homo_multirobot_formation_control/src/delay_aware_mpc_6d.cpp`
- Create: `homo_multirobot_formation_control/test/test_delay_aware_mpc_6d.cpp`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`
- Modify: `homo_multirobot_formation_control/package.xml`

**Interfaces:**
- Produces `DelayAwareMpc6D::Config`, `DelayAwareMpc6D::reset(const Eigen::Vector3d&)`, `push_applied_command(const Eigen::Vector3d&)`, `solve(follower, leader, target_offset_map)`, `delay_steps()`, `oldest_delayed_command()`.
- Produces `MapPolygonTargetSelector(int m_p, double radius, double tol)`, `select(leader, follower)`, `offset()`.
- Consumes `<osqp/osqp.h>`, `find_package(osqp_vendor REQUIRED)`, `${osqp_vendor_LIBRARIES}`.

- [ ] **Step 1: 写失败的队列与 map 多边形测试**

  创建 `test_delay_aware_mpc_6d.cpp`：

  ```cpp
  #include <cassert>
  #include "homo_multirobot_formation_control/delay_aware_mpc_6d.hpp"
  int main() {
    formation_control::DelayAwareMpc6D::Config cfg;
    cfg.dt = 0.05; cfg.delay_steps = 7; cfg.horizon = 20;
    formation_control::DelayAwareMpc6D mpc(cfg);
    assert(mpc.delay_steps() == 7);
    mpc.reset(Eigen::Vector3d::Zero());
    for (int i = 0; i < 7; ++i) mpc.push_applied_command(Eigen::Vector3d::Constant(i));
    assert(mpc.oldest_delayed_command()(0) == 0.0);
    formation_control::MapPolygonTargetSelector s(4, 2.0, 0.1);
    Eigen::Matrix<double,6,1> leader = Eigen::Matrix<double,6,1>::Zero();
    Eigen::Matrix<double,6,1> follower = Eigen::Matrix<double,6,1>::Zero();
    follower(0) = -1.9; s.select(leader, follower);
    assert((s.offset() - Eigen::Vector3d(-2.0,0.0,0.0)).norm() < 1e-12);
  }
  ```

- [ ] **Step 2: 注册测试并确认它因缺失内核失败**

  在 `CMakeLists.txt` 添加：

  ```cmake
  find_package(osqp_vendor REQUIRED)
  if(BUILD_TESTING)
    add_executable(test_delay_aware_mpc_6d test/test_delay_aware_mpc_6d.cpp src/delay_aware_mpc_6d.cpp)
    target_include_directories(test_delay_aware_mpc_6d PRIVATE include)
    target_link_libraries(test_delay_aware_mpc_6d Eigen3::Eigen ${osqp_vendor_LIBRARIES})
    add_test(NAME test_delay_aware_mpc_6d COMMAND test_delay_aware_mpc_6d)
  endif()
  ```

  在 `package.xml` 添加 `<depend>osqp_vendor</depend>`。

  Run: `cd ../.. && source /opt/ros/humble/setup.bash && colcon build --packages-select homo_multirobot_formation_control --symlink-install --cmake-args -DBUILD_TESTING=ON`

  Expected: 编译失败，提示缺少 `delay_aware_mpc_6d.hpp`。

- [ ] **Step 3: 实现最小的公共数据结构、候选点与 7 步队列**

  `Config` 必须含 `dt`、`tau(3)`、`delay_steps`、`horizon`、`q(6)`、`q_terminal(6)`、`r(3)`、`r_slew(3)`、`input_min/max(3)`、`slew_max(3)` 和 OSQP 容差/最大迭代数。构造函数验证正时间常数、正预测域和非交叉界。

  选择器构造候选 `offset_i=[radius*cos(2*pi*i/m_p), radius*sin(2*pi*i/m_p), 0]`；`select()` 比较 map 系 `follower.head<2>()-(leader.head<2>()+offset_i.head<2>())`，仅当新距离比当前小至少 `tol` 时切换。`reset()` 将队列和上一命令填为最终 map 命令；`push_applied_command()` 从最旧到最新推进。

- [ ] **Step 4: 实现固定结构凝聚式 QP**

  建立三通道精确 ZOH 块：

  ```cpp
  const double e = std::exp(-cfg_.dt / cfg_.tau(i));
  Ad_(i,i)=1.0; Ad_(i,i+3)=cfg_.tau(i)*(1.0-e); Ad_(i+3,i+3)=e;
  Bd_(i,i)=cfg_.dt-cfg_.tau(i)*(1.0-e); Bd_(i+3,i)=1.0-e;
  ```

  用 `nz=6+3*delay_steps` 建立队列增广 `Az/Bz`，首步使用最旧队列输入、队列左移、新决策追加。预计算 lift 矩阵 `Sx[k]=Az^k`、`Su[k,j]=Az^(k-1-j)Bz`。决策为 `U=[u_0,...,u_(N-1)]`，约束矩阵固定为 `[I;D]`：`I` 限制输入，`D` 限制 `u_0-u_previous` 和 `u_k-u_(k-1)`。

  每周期以当前增广 Follower 状态、当前选中 map 偏移和恒定 map-twist Leader 生成参考；yaw 差使用 `atan2(sin(delta),cos(delta))`。预建 `P`、`A` 和 OSQP 工作区；每周期仅 `osqp_update_lin_cost()`、`osqp_update_bounds()`、`osqp_warm_start_x()`、`osqp_solve()`。仅 `OSQP_SOLVED`、`OSQP_SOLVED_INACCURATE` 返回 `u_0`；否则返回上一命令和不可接受状态。

- [ ] **Step 5: 验证内核通过**

  Run: `cd ../.. && source /opt/ros/humble/setup.bash && colcon build --packages-select homo_multirobot_formation_control --symlink-install && ctest --test-dir build/homo_multirobot_formation_control -R test_delay_aware_mpc_6d --output-on-failure`

  Expected: CTest 通过，确认 7 步队列和固定 map 多边形选择。

- [ ] **Step 6: 提交内核**

  ```bash
  git add homo_multirobot_formation_control/include/homo_multirobot_formation_control/delay_aware_mpc_6d.hpp homo_multirobot_formation_control/src/delay_aware_mpc_6d.cpp homo_multirobot_formation_control/test/test_delay_aware_mpc_6d.cpp homo_multirobot_formation_control/CMakeLists.txt homo_multirobot_formation_control/package.xml
  git commit -m "新增C++六维延迟感知MPC内核"
  ```

### Task 2: 复制 map-HPC-Artstein 壳层为独立 MPC ROS 节点

**Files:**
- Create: `homo_multirobot_formation_control/include/homo_multirobot_formation_control/formation_control_node_6d_delay_mpc.hpp`
- Create: `homo_multirobot_formation_control/src/formation_control_node_6d_delay_mpc.cpp`
- Create: `homo_multirobot_formation_control/src/main_6d_delay_mpc.cpp`
- Create: `homo_multirobot_formation_control/test/test_6d_delay_mpc_interface.py`
- Modify: `homo_multirobot_formation_control/CMakeLists.txt`

**Interfaces:**
- Produces executable `formation_control_node_6d_delay_mpc`，发布私有 `cmd_vel`，按 `state_source` 订阅状态。
- Consumes `DelayAwareMpc6D`、`MapPolygonTargetSelector`、`KinematicConstraint` 及旧 map-HPC-Artstein 的状态获取模式。

- [ ] **Step 1: 写失败的节点接口测试**

  创建：

  ```python
  import unittest
  from pathlib import Path
  source = (Path(__file__).resolve().parents[1] / "src" / "formation_control_node_6d_delay_mpc.cpp").read_text()
  class TestDelayMpcInterface(unittest.TestCase):
      def test_mpc_shell_has_both_state_sources_without_artstein(self):
          self.assertIn('declare_parameter("state_source", "ekf_tf")', source)
          self.assertIn('"/odometry/filtered"', source)
          self.assertIn('"/mocap/pose"', source)
          self.assertIn('DelayAwareMpc6D', source)
          self.assertIn('KinematicConstraint', source)
          self.assertNotIn('ArtsteinPredictorNd', source)
          self.assertNotIn('enable_artstein_compensation', source)
  if __name__ == "__main__": unittest.main()
  ```

- [ ] **Step 2: 运行测试并确认新节点尚不存在**

  Run: `python3 homo_multirobot_formation_control/test/test_6d_delay_mpc_interface.py`

  Expected: `FileNotFoundError`。

- [ ] **Step 3: 从旧节点复制壳层并替换控制核**

  复制 `formation_control_node_6d_map_hpc_artstein` 的 `State6D`、`odom_to_state()`、mocap 订阅、`body_to_map()`、`map_to_body()`、状态年龄诊断和零速度恢复路径；不要复制其 HPC、Artstein 或 Leader 命令前馈成员。

  定时器的控制路径必须是：

  ```cpp
  selector_.select(leader.x, follower.x);
  auto result = mpc_->solve(follower_map, leader_map, selector_.offset());
  if (!result.acceptable()) { publish_stop_and_reset(); return; }
  const auto body = map_to_body(follower.x(2), result.command_map.head<2>());
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x=body(0); cmd.linear.y=body(1); cmd.angular.z=result.command_map(2);
  constraint_.apply(cmd.linear.x, cmd.linear.y, cmd.angular.z, 1.0/control_rate_);
  const auto final_map=body_to_map(follower.x(2), {cmd.linear.x,cmd.linear.y});
  mpc_->push_applied_command({final_map(0),final_map(1),cmd.angular.z});
  cmd_pub_->publish(cmd);
  ```

  `publish_stop_and_reset()` 发布零 Twist、清空 MPC 历史并撤销初始化；下一份有效状态重新初始化队列。`main_6d_delay_mpc.cpp` 遵循现有 rclcpp init/spin/shutdown 模式。

- [ ] **Step 4: 注册可执行文件并构建**

  添加：

  ```cmake
  add_executable(formation_control_node_6d_delay_mpc src/main_6d_delay_mpc.cpp src/formation_control_node_6d_delay_mpc.cpp src/delay_aware_mpc_6d.cpp)
  target_include_directories(formation_control_node_6d_delay_mpc PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  ament_target_dependencies(formation_control_node_6d_delay_mpc rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs)
  target_link_libraries(formation_control_node_6d_delay_mpc Eigen3::Eigen ${osqp_vendor_LIBRARIES})
  install(TARGETS formation_control_node_6d_delay_mpc DESTINATION lib/${PROJECT_NAME})
  add_test(NAME test_6d_delay_mpc_interface COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_6d_delay_mpc_interface.py)
  ```

  Run: `cd ../.. && source /opt/ros/humble/setup.bash && colcon build --packages-select homo_multirobot_formation_control --symlink-install --cmake-args -DBUILD_TESTING=OFF`

  Expected: install 目录含 `formation_control_node_6d_delay_mpc`。

- [ ] **Step 5: 运行节点/内核接口测试**

  Run: `python3 homo_multirobot_formation_control/test/test_6d_delay_mpc_interface.py && cd ../.. && ctest --test-dir build/homo_multirobot_formation_control -R 'test_delay_aware_mpc_6d|test_6d_delay_mpc_interface' --output-on-failure`

  Expected: 两项通过。

- [ ] **Step 6: 提交 ROS 节点**

  ```bash
  git add homo_multirobot_formation_control/include/homo_multirobot_formation_control/formation_control_node_6d_delay_mpc.hpp homo_multirobot_formation_control/src/formation_control_node_6d_delay_mpc.cpp homo_multirobot_formation_control/src/main_6d_delay_mpc.cpp homo_multirobot_formation_control/test/test_6d_delay_mpc_interface.py homo_multirobot_formation_control/CMakeLists.txt
  git commit -m "新增六维延迟感知MPC控制节点"
  ```

### Task 3: 添加 YAML/launch，并扩展延迟节点的角 slew

**Files:**
- Create: `homo_multirobot_formation_control/config/formation_single_follower_6d_delay_mpc.yaml`
- Create: `homo_multirobot_formation_control/launch/formation_single_follower_6d_delay_mpc.launch.py`
- Create: `homo_multirobot_formation_control/test/test_6d_delay_mpc_launch.py`
- Modify: `homo_multirobot_formation_control/scripts/sim_motor_delay.py`
- Modify: `homo_multirobot_formation_control/test/test_launch_yaml_defaults.py`

**Interfaces:**
- Produces launch `formation_single_follower_6d_delay_mpc.launch.py`，同时控制新节点与条件延迟节点。
- Extends `sim_motor_delay.py` parameter `max_angular_accel`; `0.0` 时保持旧 `max_accel` 行为。

- [ ] **Step 1: 写失败的 YAML/launch 测试**

  创建：

  ```python
  import unittest, yaml
  from pathlib import Path
  package=Path(__file__).resolve().parents[1]
  class TestDelayMpcLaunch(unittest.TestCase):
      def test_defaults_start_mpc_and_delay_with_same_pure_delay(self):
          cfg=package/"config"/"formation_single_follower_6d_delay_mpc.yaml"
          launch=package/"launch"/"formation_single_follower_6d_delay_mpc.launch.py"
          p=yaml.safe_load(cfg.read_text())["/**"]["ros__parameters"]
          text=launch.read_text()
          self.assertEqual(p["Td"],0.35); self.assertEqual(p["transport_delay"],0.35)
          self.assertTrue(p["use_motor_delay"])
          self.assertIn('executable="formation_control_node_6d_delay_mpc"',text)
          self.assertIn('executable="sim_motor_delay.py"',text)
          self.assertIn('"input_topic": "cmd_vel_raw"',text)
          self.assertIn('"max_angular_accel": delay_max_angular_accel',text)
  if __name__ == "__main__": unittest.main()
  ```

- [ ] **Step 2: 运行测试并确认它因新 YAML 缺失失败**

  Run: `python3 homo_multirobot_formation_control/test/test_6d_delay_mpc_launch.py`

  Expected: `FileNotFoundError`。

- [ ] **Step 3: 实现参数文件、launch 和向后兼容延迟节点参数**

  YAML 至少包含：`leader_ns`、`follower_ns`、`use_sim_time`、`state_source`、`mocap_state_timeout`、`m_p`、`radius`、`tol`、`control_rate:20.0`、`horizon:20`、`Td:0.35`、`tau:0.43`、`tau_yaw:0.43`、所有 Q/R 权重、输入/线角 slew 限制、轮参数、OSQP 容差、`use_motor_delay:true`、`motor_tau:0.43`、`transport_delay:0.35`、`delay_max_accel`、`delay_max_angular_accel`。

  launch 按旧 map-HPC-Artstein 的 YAML 加载和同名 launch 覆盖模式实现，并将 `cmd_vel` 重映射为 `cmd_vel_raw`。延迟节点参数必须是：

  ```python
  "input_topic": "cmd_vel_raw", "output_topic": "cmd_vel",
  "motor_tau": motor_tau, "transport_delay": transport_delay,
  "max_accel": delay_max_accel,
  "max_angular_accel": delay_max_angular_accel, "rate": 100.0,
  ```

  在 `sim_motor_delay.py` 添加：

  ```python
  self.declare_parameter('max_angular_accel', 0.0)
  self.max_angular_accel=self.get_parameter('max_angular_accel').value
  angular_accel=self.max_angular_accel or self.max_accel
  omega=clamp_rate(omega_raw,self.omega_f,angular_accel*self.dt)
  ```

- [ ] **Step 4: 注册通用 YAML 测试并验证**

  向 `LAUNCH_TO_YAML` 加入：

  ```python
  "formation_single_follower_6d_delay_mpc.launch.py": "formation_single_follower_6d_delay_mpc.yaml",
  ```

  Run: `python3 homo_multirobot_formation_control/test/test_6d_delay_mpc_launch.py && python3 homo_multirobot_formation_control/test/test_launch_yaml_defaults.py`

  Expected: 两项通过。

- [ ] **Step 5: 构建并检查 launch 参数**

  Run: `cd ../.. && source /opt/ros/humble/setup.bash && colcon build --packages-select homo_multirobot_formation_control --symlink-install --cmake-args -DBUILD_TESTING=OFF && source install/setup.bash && ros2 launch homo_multirobot_formation_control formation_single_follower_6d_delay_mpc.launch.py --show-args`

  Expected: 参数含 `Td`、`horizon`、`state_source`、`use_motor_delay`、`transport_delay`、`delay_max_angular_accel`。

- [ ] **Step 6: 提交启动配置**

  ```bash
  git add homo_multirobot_formation_control/config/formation_single_follower_6d_delay_mpc.yaml homo_multirobot_formation_control/launch/formation_single_follower_6d_delay_mpc.launch.py homo_multirobot_formation_control/scripts/sim_motor_delay.py homo_multirobot_formation_control/test/test_6d_delay_mpc_launch.py homo_multirobot_formation_control/test/test_launch_yaml_defaults.py
  git commit -m "增加延迟感知MPC仿真启动配置"
  ```

### Task 4: 文档、完整自动验证与 Gazebo 验收

**Files:**
- Modify: `homo_multirobot_formation_control/README.md`
- Create: `homo_multirobot_formation_control/test/test_6d_delay_mpc_readme.py`

**Interfaces:**
- Produces documented Gazebo and mocap launch commands.

- [ ] **Step 1: 写失败的 README 命令测试**

  ```python
  import unittest
  from pathlib import Path
  text=(Path(__file__).resolve().parents[1]/"README.md").read_text(encoding="utf-8")
  class TestDelayMpcReadme(unittest.TestCase):
      def test_readme_documents_gazebo_and_mocap_entrypoints(self):
          self.assertIn("formation_single_follower_6d_delay_mpc.launch.py",text)
          self.assertIn("use_motor_delay:=true",text)
          self.assertIn("Td:=0.35",text)
          self.assertIn("state_source:=mocap",text)
  if __name__ == "__main__": unittest.main()
  ```

- [ ] **Step 2: 运行测试并确认 README 尚未包含新入口**

  Run: `python3 homo_multirobot_formation_control/test/test_6d_delay_mpc_readme.py`

  Expected: `AssertionError`。

- [ ] **Step 3: 添加最小使用和验证文档**

  添加：

  ```bash
  ros2 launch homo_multirobot_formation_control formation_single_follower_6d_delay_mpc.launch.py \
    leader_ns:=/robot1 follower_ns:=/robot2 use_motor_delay:=true Td:=0.35 transport_delay:=0.35
  ros2 topic hz /robot2/cmd_vel_raw
  ros2 topic echo /robot2/cmd_vel --once
  ros2 launch homo_multirobot_formation_control formation_single_follower_6d_delay_mpc.launch.py \
    state_source:=mocap use_sim_time:=false use_motor_delay:=false
  ```

- [ ] **Step 4: 完整构建与自动验证**

  Run: `cd ../.. && source /opt/ros/humble/setup.bash && colcon build --packages-select homo_multirobot_formation_control --symlink-install && ctest --test-dir build/homo_multirobot_formation_control --output-on-failure && cd src/homo-ctrl-multirobot-ros2 && python3 homo_multirobot_formation_control/test/test_6d_delay_mpc_readme.py`

  Expected: 构建成功、全部 CTest 和 README 测试通过。

- [ ] **Step 5: Gazebo 人工验收**

  启动双机定位链路、外部 Leader 控制源和新 launch，执行：

  ```bash
  ros2 node list | rg 'formation_control_node_6d_delay_mpc|sim_motor_delay'
  ros2 topic list | rg 'robot2/(cmd_vel_raw|cmd_vel|odometry/filtered)'
  ros2 topic hz /robot2/cmd_vel_raw
  ros2 topic echo /robot2/cmd_vel --once
  ```

  Expected: 两节点和两段命令话题均存在；节点诊断显示 7 步队列、可接受 OSQP 状态与 20 Hz。轮速缩放发生时，日志 `scale<1`，且后续历史使用缩放后的 map 命令。

- [ ] **Step 6: 提交文档**

  ```bash
  git add homo_multirobot_formation_control/README.md homo_multirobot_formation_control/test/test_6d_delay_mpc_readme.py
  git commit -m "补充六维延迟感知MPC使用说明"
  ```
