# MPC 圆周轨迹叠加独立自转数值实验 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 为延迟感知 Leader--Follower MPC 数值模块新增“圆周移动同时独立自转”的公平普通/延迟感知对照实验。

**Architecture:** 在 `scenarios.py` 新增一个纯场景工厂，复用现有 `Scenario`、对象、控制器和 reporting 接口。实验入口仅导入该工厂并注册两条与既有 circle 一致的普通/延迟感知 case；约束、模型和既有 case 均不改变。

**Tech Stack:** Python 3、NumPy、CVXPY/OSQP、pytest。

## Global Constraints

- Leader 位置为 map 系半径 2.0 m、角速度 0.25 rad/s 的逆时针圆周；独立 yaw 命令恒为 `+0.50 rad/s`。
- Follower 期望 map 系偏移为 `[-1.0, 0.0, 0.0]`，默认时长 32.0 s，初始误差为 `[1.0, -0.6, 0.45, 0.0, 0.0, 0.0]`。
- 仅新增 `circle_spin_ordinary_mpc`（内部 0 步、真实 6 步）和 `circle_spin_delay_aware`（内部 6 步、真实 6 步）。
- 不引入 body-frame 耦合、轮速逆运动学约束、障碍物、ROS 2 集成或对现有 case 的重构。
- Follower 指令仍必须满足 `SimulationConfig` 的幅值与 slew 硬约束；仅 `optimal` 或 `optimal_inaccurate` 为可接受求解状态。

---

### Task 1: 新增圆周叠加自转的场景工厂与单位验证

**Files:**
- Modify: `homo_multirobot_formation_control/mpc_sim/scenarios.py:61-86`
- Modify: `homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py:12-36`

**Interfaces:**
- Consumes: `Scenario(name: str, duration: float, initial_error: np.ndarray, offset_map: np.ndarray, leader_command_at: Callable[[float], np.ndarray])`。
- Produces: `make_circle_spin_scenario(duration: float = 32.0) -> Scenario`，供实验入口和闭环测试调用。

- [ ] **Step 1: 写出失败的场景定义测试**

  在 `test_simulation.py` 的 `mpc_sim.scenarios` 导入列表加入 `make_circle_spin_scenario`，并在已有 `test_circle_scenario_uses_configured_map_frame_tangential_command` 后插入：

  ```python
  def test_circle_spin_scenario_combines_circle_translation_and_independent_yaw_spin():
      scenario = make_circle_spin_scenario()
      assert scenario.name == "circle_spin"
      assert scenario.duration == 32.0
      assert_allclose(scenario.offset_map, [-1.0, 0.0, 0.0])
      assert_allclose(scenario.initial_error, [1.0, -0.6, 0.45, 0.0, 0.0, 0.0])
      assert_allclose(scenario.leader_command_at(0.0), [0.0, 0.5, 0.5])
      assert_allclose(
          scenario.leader_command_at(2.0 * np.pi), [-0.5, 0.0, 0.5], atol=1e-12
      )
  ```

- [ ] **Step 2: 运行测试并确认因缺少工厂函数而失败**

  Run: `python3 -m pytest homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py -k circle_spin -v`

  Expected: collection fails with `ImportError`，提示不能从 `mpc_sim.scenarios` 导入 `make_circle_spin_scenario`。

- [ ] **Step 3: 以最小实现新增场景工厂**

  在 `scenarios.py` 中紧接 `make_circle_scenario` 后加入：

  ```python
  def make_circle_spin_scenario(duration: float = 32.0) -> Scenario:
      """Leader circles in map while yawing independently at 0.50 rad/s."""
      radius, circle_omega, spin_omega = 2.0, 0.25, 0.50

      def command(time: float) -> np.ndarray:
          phase = circle_omega * time
          return np.array(
              [
                  -radius * circle_omega * np.sin(phase),
                  radius * circle_omega * np.cos(phase),
                  spin_omega,
              ]
          )

      return Scenario(
          "circle_spin",
          duration,
          np.array([1.0, -0.6, 0.45, 0.0, 0.0, 0.0]),
          np.array([-1.0, 0.0, 0.0]),
          command,
      )
  ```

- [ ] **Step 4: 运行场景测试并确认通过**

  Run: `python3 -m pytest homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py -k circle_spin -v`

  Expected: `1 passed`。

- [ ] **Step 5: 提交场景实现和测试**

  ```bash
  git add homo_multirobot_formation_control/mpc_sim/scenarios.py homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py
  git commit -m "新增圆周自转Leader场景"
  ```

### Task 2: 注册公平 MPC 对照并验证闭环约束与结果产物

**Files:**
- Modify: `homo_multirobot_formation_control/mpc_sim/run_experiments.py:13-15,29-40`
- Modify: `homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py:12-15,67-74`

**Interfaces:**
- Consumes: `make_circle_spin_scenario(duration: float = 32.0) -> Scenario`、`run_case(scenario, controller_delay_steps, plant_delay_steps, config) -> SimulationLog`。
- Produces: `run_all()` 结果目录下的 `circle_spin_ordinary_mpc/` 和 `circle_spin_delay_aware/`；二者均由既有 `write_case_results()` 写出 CSV、PNG 和指标。

- [ ] **Step 1: 写出失败的短时闭环与实验注册测试**

  在 `test_simulation.py` 的导入区加入：

  ```python
  from mpc_sim.run_experiments import run_all
  ```

  在 `test_recorded_sent_follower_commands_obey_amplitude_and_slew_limits` 后加入：

  ```python
  def test_circle_spin_closed_loops_keep_constraints_and_are_registered(tmp_path):
      scenario = make_circle_spin_scenario(duration=2.0)
      for controller_delay_steps in (0, 6):
          log = run_case(
              scenario,
              controller_delay_steps=controller_delay_steps,
              plant_delay_steps=6,
              config=default_config(),
          )
          assert np.all(log.sent_follower <= log.input_max + 1e-8)
          assert np.all(log.sent_follower >= log.input_min - 1e-8)
          assert np.all(np.abs(np.diff(log.sent_follower, axis=0)) <= log.slew_max + 1e-8)
          assert set(log.statuses) <= {"optimal", "optimal_inaccurate"}

      output = run_all(tmp_path / "circle_spin", duration_scale=0.01)
      assert (output / "circle_spin_ordinary_mpc" / "metrics.csv").is_file()
      assert (output / "circle_spin_delay_aware" / "metrics.csv").is_file()
      summary = (output / "experiment_summary.md").read_text()
      assert "| circle_spin_ordinary_mpc | 0 | 6 |" in summary
      assert "| circle_spin_delay_aware | 6 | 6 |" in summary
  ```

- [ ] **Step 2: 运行测试并确认因实验入口尚未注册而失败**

  Run: `python3 -m pytest homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py -k circle_spin_closed_loops -v`

  Expected: 测试在检查 `circle_spin_ordinary_mpc/metrics.csv` 时失败；闭环命令约束和求解状态断言已经通过，失败原因仅为入口尚未生成两组新结果。

- [ ] **Step 3: 在实验入口导入并注册两条 case**

  在 `run_experiments.py` 的场景导入列表加入：

  ```python
      make_circle_spin_scenario,
  ```

  在 `cases` 列表中紧接两个 `circle_*` 条目后加入：

  ```python
          ("circle_spin_ordinary_mpc", make_circle_spin_scenario(duration=32.0 * duration_scale), 0, 6, base),
          ("circle_spin_delay_aware", make_circle_spin_scenario(duration=32.0 * duration_scale), 6, 6, base),
  ```

- [ ] **Step 4: 执行完整测试套件**

  Run: `python3 -m pytest homo_multirobot_formation_control/mpc_sim/tests -v`

  Expected: 所有测试通过，包含新场景定义和两种内部时延下的短时闭环约束测试。

- [ ] **Step 5: 运行缩短版实验并检查新产物**

  Run: `python3 homo_multirobot_formation_control/mpc_sim/run_experiments.py --output-dir /tmp/mpc_circle_spin_smoke --duration-scale 0.1 && find /tmp/mpc_circle_spin_smoke -maxdepth 1 -type d -printf '%f\n' | sort && rg -n 'circle_spin_(ordinary_mpc|delay_aware)' /tmp/mpc_circle_spin_smoke/experiment_summary.md`

  Expected: 目录清单含 `circle_spin_ordinary_mpc`、`circle_spin_delay_aware`；汇总表含这两行，普通 MPC 的时延列为 `0 | 6`，延迟感知 MPC 的时延列为 `6 | 6`。

- [ ] **Step 6: 运行完整数值实验并记录新场景结果**

  Run: `python3 homo_multirobot_formation_control/mpc_sim/run_experiments.py --output-dir homo_multirobot_formation_control/mpc_sim/results/circle_spin_20261027 && rg -n 'circle_spin_(ordinary_mpc|delay_aware)' homo_multirobot_formation_control/mpc_sim/results/circle_spin_20261027/experiment_summary.md`

  Expected: 完整结果目录保留两种 circle-spin case 的时序 CSV、指标、三张图和统一汇总行。该结果目录遵循既有 `results/` 的 Git 忽略策略，不纳入代码提交。

- [ ] **Step 7: 提交入口、测试和验证后的实现**

  ```bash
  git add homo_multirobot_formation_control/mpc_sim/run_experiments.py homo_multirobot_formation_control/mpc_sim/tests/test_simulation.py
  git commit -m "增加圆周自转Leader的MPC对照实验"
  ```
