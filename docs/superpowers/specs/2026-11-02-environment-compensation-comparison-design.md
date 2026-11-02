# 环境与补偿对比绘图设计

## 目标

扩展 `homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m`，在保留既有齐次度统计的前提下，新增三组环境/补偿试验的轨迹与六项编队指标对比。

## 数据组

每组均由三次试验组成，六项指标对三次试验分别计算，再报告均值与样本标准差（`mean ± std`）。

1. 理想 Gazebo、无补偿：`robot_traj/sim/6d_map_hpc_20261102_095712`、`..._100800`、`..._101115`。
2. 动捕、无补偿：`robot_traj/real/6d_map_artstein(no_artstein_no_forward)_20260928_152026`、`..._152839`、`..._153438`。
3. 动捕、Artstein 加前向预测联合补偿：`robot_traj/real/6d_artstein_no_forw_vs_forw_20260922_112130`、`..._112637`、`..._113126`。

轨迹图仅展示每组一个代表 trial，避免 18 条 Leader/Follower 轨迹造成遮挡：Gazebo 组取第 3 次 `..._101115`；两个实物组取各自第 1 次。

## 输出和口径

在 `robot_traj/real/` 生成一张三组 XY 对比图。每种组色一致，虚线为 Leader、实线为 Follower，坐标等比例。导出 PNG；Windows MATLAB 额外导出 EMF。

同时打印并导出 CSV/XLSX 表格，指标沿用既有定义：全程/末 10 s 位置 MAE、相对航向 RMS、速度差 MAE。位置误差是相对位置到半径 1 m、4 个候选编队点的最小欧氏距离。新代码将按每个组指定的根目录读取 `raw.csv`，以支持同时处理 `sim/` 和 `real/`。

## 验证

运行 MATLAB/Octave 脚本，确认九个输入 CSV 均可读、轨迹图和两种表格导出存在，并核对三行、六列的控制台结果。不会修改输入 trial 数据和已有齐次度统计输出。
