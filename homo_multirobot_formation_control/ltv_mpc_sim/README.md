# 航向耦合 LTV-MPC 独立数值仿真

本目录不依赖 ROS 2 或 Gazebo。它在相同非线性 body 系延迟对象上比较 map 系线性 Delay-Aware MPC 与 body 系 LTV-MPC。

默认核心场景中，Leader 从 `(0.6, 0)` 出发，Follower 从 `(-9.4, 0)` 出发，初始中心距为 `10 m`；期望固定 map 编队距离仍为 `1 m`。默认仿真时长为 `60 s`。

## 测试

```bash
python3 -m pytest homo_multirobot_formation_control/ltv_mpc_sim/tests -v
```

## 实验

核心效果验证（推荐）：

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --suite core
```

该套件运行固定/变航向公平对比和四个约束专项，不重复预测域与参数失配扫描。

启动超调消融（独立保留原近距离初态，不受默认10 m场景影响）：

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_transient_ablation.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --duration 8.0
```

快速冒烟：

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --suite smoke --duration-scale 0.01
```

完整实验：

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/run_experiments.py \
  --config homo_multirobot_formation_control/ltv_mpc_sim/config/default.yaml \
  --suite main
```

默认输出位于 `homo_multirobot_formation_control/ltv_mpc_sim/results/<timestamp>/`，不会写入 `robot_traj/`。每次运行保存 `config_used.yaml`、`manifest.yaml`、逐试次 `timeseries.csv`、`metrics.csv`、`solver_statistics.csv`、PNG 图和总对比表。

审计最新结果：

```bash
python3 homo_multirobot_formation_control/ltv_mpc_sim/verify_results.py --latest
```

模型、Jacobian、7步索引、QP 和结论边界见 [MODEL.md](MODEL.md)，核心数值结论见 [RESULTS.md](RESULTS.md)。默认确定性实验只报告单次结果，不生成虚假标准差。
