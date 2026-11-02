# Environment Compensation Comparison Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Extend the homogeneity MATLAB report with a three-condition environment/compensation XY figure and a six-metric summary table.

**Architecture:** Keep the existing homogeneity calculation unchanged. Add a self-contained comparison block in the same MATLAB script that describes each condition by label, trial root, three CSV directories, and one representative-trial index; reuse one generalized CSV reader/metric routine for both `real/` and `sim/` directories.

**Tech Stack:** MATLAB (`readtable`, `exportgraphics`, `writecell`), CSV trial logs.

## Global Constraints

- Modify only `homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m` for product behavior.
- Do not change any input `raw.csv`, launch/configuration file, or existing homogeneity summary output.
- The six metrics and their formulas remain exactly those already used by the script.
- Statistics use all three trials in each group and display `mean ± sample standard deviation`.
- The Gazebo trajectory representative is trial 3 (`6d_map_hpc_20261102_101115`); both real-environment representatives are trial 1.

---

### Task 1: Add the environment/compensation comparison report

**Files:**
- Modify: `homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m`

**Interfaces:**
- Consumes: `read_trial_metrics(trial_root, trial_dir, group_label, formation_radius_m, formation_point_count, steady_window_s)` and `read_trial_data(trial_root, trial_dir, group_label)`.
- Produces: `environment_compensation_metrics_table.csv`, `environment_compensation_metrics_table.xlsx`, and `environment_compensation_xy.png` under `robot_traj/real/` (plus `environment_compensation_xy.emf` on Windows MATLAB).

- [ ] **Step 1: Add an integration assertion before the implementation block**

Append this command sequence to the planned validation notes and run it before changing the script; it must fail because the outputs do not yet exist:

```bash
test -f homo_multirobot_formation_control/robot_traj/real/environment_compensation_metrics_table.csv
```

Expected: non-zero exit status.

- [ ] **Step 2: Add the comparison group definitions and call the new report function**

Immediately after the existing `writecell` calls, add these definitions and invocation:

```matlab
workspace_traj_dir = fileparts(script_dir);
comparison_groups = struct( ...
    'label', {'Ideal Gazebo, no compensation', ...
              'Motion capture, no compensation', ...
              'Motion capture, Artstein + forward prediction'}, ...
    'trial_root', {fullfile(workspace_traj_dir, 'sim'), script_dir, script_dir}, ...
    'trials', {{ ...
        '6d_map_hpc_20261102_095712', ...
        '6d_map_hpc_20261102_100800', ...
        '6d_map_hpc_20261102_101115'}, { ...
        '6d_map_artstein(no_artstein_no_forward)_20260928_152026', ...
        '6d_map_artstein(no_artstein_no_forward)_20260928_152839', ...
        '6d_map_artstein(no_artstein_no_forward)_20260928_153438'}, { ...
        '6d_artstein_no_forw_vs_forw_20260922_112130', ...
        '6d_artstein_no_forw_vs_forw_20260922_112637', ...
        '6d_artstein_no_forw_vs_forw_20260922_113126'}}, ...
    'representative_trial_index', {3, 1, 1});
plot_environment_compensation_comparison(comparison_groups, script_dir, ...
    formation_radius_m, formation_point_count, steady_window_s, metric_names);
```

- [ ] **Step 3: Implement the generalized trial-data reader and adapt the metric reader**

Replace the current `read_trial_metrics` signature with:

```matlab
function metrics = read_trial_metrics(trial_root, trial_dir, group_label, ...
    formation_radius_m, formation_point_count, steady_window_s)
trial = read_trial_data(trial_root, trial_dir, group_label);
```

Keep the existing metric calculations after the new first line. Add this reusable reader before `nearest_formation_position_error`:

```matlab
function trial = read_trial_data(trial_root, trial_dir, group_label)
csv_path = fullfile(trial_root, trial_dir, 'raw.csv');
if ~isfile(csv_path)
    error('plot_homogeneity_metrics_table:MissingCsv', ...
        '%s 找不到文件: %s', group_label, csv_path);
end
trial = readtable(csv_path);
required_columns = {'time_s', 'leader_x_m', 'leader_y_m', ...
    'follower_x_m', 'follower_y_m', 'leader_vx_map_ms', ...
    'leader_vy_map_ms', 'follower_vx_map_ms', 'follower_vy_map_ms', ...
    'leader_yaw_rad', 'follower_yaw_rad'};
missing_columns = required_columns(~ismember(required_columns, ...
    trial.Properties.VariableNames));
if ~isempty(missing_columns) || height(trial) == 0
    error('plot_homogeneity_metrics_table:InvalidTrial', ...
        '%s 的 raw.csv 缺少必需列或没有数据: %s', group_label, csv_path);
end
for column_index = 1:numel(required_columns)
    values = trial.(required_columns{column_index});
    if ~isnumeric(values) || any(~isfinite(values))
        error('plot_homogeneity_metrics_table:InvalidData', ...
            '%s 的列 %s 含非有限数值: %s', group_label, ...
            required_columns{column_index}, csv_path);
    end
end
if any(diff(trial.time_s) < 0)
    error('plot_homogeneity_metrics_table:InvalidTime', ...
        '%s 的 time_s 未单调递增: %s', group_label, csv_path);
end
end
```

Update the existing homogeneity loop call to pass `script_dir` as the first argument:

```matlab
values(trial_index, :) = read_trial_metrics(script_dir, ...
    group.trials{trial_index}, sprintf('nu=%.1f', group.nu), ...
    formation_radius_m, formation_point_count, steady_window_s);
```

- [ ] **Step 4: Implement the group summary, exports, and XY figure helper**

Add `plot_environment_compensation_comparison` before `read_trial_metrics`. It must: validate exactly three trials per group; calculate a `3 x 6` metric matrix using `read_trial_metrics`; format each metric as `%.4f ± %.4f`; print an `array2table` with group labels as row names; write CSV/XLSX with English and Chinese metric-name rows; load each representative using `read_trial_data`; and draw Leader as dashed/Follower as solid using group colors `[0.00 0.45 0.74]`, `[0.85 0.33 0.10]`, and `[0.47 0.67 0.19]`.

Use the following export block at the end of the helper:

```matlab
exportgraphics(fig, fullfile(output_dir, 'environment_compensation_xy.png'), ...
    'Resolution', 300);
if ispc
    exportgraphics(fig, fullfile(output_dir, 'environment_compensation_xy.emf'), ...
        'ContentType', 'vector');
end
writecell(export_cells, fullfile(output_dir, ...
    'environment_compensation_metrics_table.xlsx'));
writecell(export_cells, fullfile(output_dir, ...
    'environment_compensation_metrics_table.csv'), 'Encoding', 'UTF-8');
```

- [ ] **Step 5: Run the script and verify output artifacts**

From MATLAB, run:

```matlab
run('homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m')
```

Then run:

```bash
test -s homo_multirobot_formation_control/robot_traj/real/environment_compensation_metrics_table.csv
test -s homo_multirobot_formation_control/robot_traj/real/environment_compensation_metrics_table.xlsx
test -s homo_multirobot_formation_control/robot_traj/real/environment_compensation_xy.png
```

Expected: all three commands exit 0; MATLAB displays a three-row by six-column comparison table.

- [ ] **Step 6: Inspect the generated CSV shape and source diff**

```bash
sed -n '1,5p' homo_multirobot_formation_control/robot_traj/real/environment_compensation_metrics_table.csv
git diff --check -- homo_multirobot_formation_control/robot_traj/real/plot_homogeneity_metrics_table.m
```

Expected: CSV has one header row, one Chinese-name row, and three group rows; `git diff --check` produces no output.
