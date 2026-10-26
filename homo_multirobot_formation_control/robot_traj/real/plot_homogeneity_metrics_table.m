% 汇总不同齐次度实物试验的六项编队指标，并导出可编辑表格。
formation_radius_m = 1.0;
formation_point_count = 4;
steady_window_s = 10.0;
script_dir = fileparts(mfilename('fullpath'));

nu_values = [-1.0, -0.9, -0.8, -0.7, -0.6, -0.5, -0.4, -0.3, -0.2, -0.1, 0.0];
trial_groups = {
    {'6d_artstein_no_forw_vs_forw_20260922_112130', '6d_artstein_no_forw_vs_forw_20260922_112637', '6d_artstein_no_forw_vs_forw_20260922_113126'};
    {'6d_artstein_nu-0.9(no_fora)_20260922_161938', '6d_artstein_nu-0.9(no_fora)_20260922_162215', '6d_artstein_nu-0.9(no_fora)_20260922_162535'};
    {'6d_artstein_nu-0.8(no_fora)_20260922_162911', '6d_artstein_nu-0.8(no_fora)_20260922_163147', '6d_artstein_nu-0.8(no_fora)_20260922_163348'};
    {'6d_artstein_nu-0.7(no_fora)_20260922_163733', '6d_artstein_nu-0.7(no_fora)_20260922_164127', '6d_artstein_nu-0.7(no_fora)_20260922_164349'};
    {'6d_artstein_nu-0.6(no_fora)_20260922_165110', '6d_artstein_nu-0.6(no_fora)_20260922_165453', '6d_artstein_nu-0.6(no_fora)_20260922_165759'};
    {'6d_artstein_nu-0.5(no_fora)_20260922_170125', '6d_artstein_nu-0.5(no_fora)_20260922_170509', '6d_artstein_nu-0.5(no_fora)_20260922_170816'};
    {'6d_artstein_no_forward_nu-0.4_20260928_171712', '6d_artstein_no_forward_nu-0.4_20260928_171938', '6d_artstein_no_forward_nu-0.4_20260928_172243'};
    {'6d_artstein_no_forward_nu-0.3_20260928_172716', '6d_artstein_no_forward_nu-0.3_20260928_172953', '6d_artstein_no_forward_nu-0.3_20260928_173238'};
    {'6d_artstein_no_forward_nu-0.2_20260928_201610', '6d_artstein_no_forward_nu-0.2_20260928_201956', '6d_artstein_no_forward_nu-0.2_20260928_202222'};
    {'6d_artstein_no_forward_nu-0.1_20260928_202437', '6d_artstein_no_forward_nu-0.1_20260928_202638', '6d_artstein_no_forward_nu-0.1_20260928_202854'};
    {'6d_artstein_no_forward_nu-0_20260928_203052', '6d_artstein_no_forward_nu-0_20260928_203325', '6d_artstein_no_forward_nu-0_20260928_203536'};
};
homogeneity_groups = repmat(struct('nu', 0.0, 'trials', {{}}), ...
    1, numel(nu_values));
for group_index = 1:numel(nu_values)
    homogeneity_groups(group_index).nu = nu_values(group_index);
    homogeneity_groups(group_index).trials = trial_groups{group_index};
end

metric_names = {'full_position_mae', 'steady_position_mae', ...
    'full_yaw_rms', 'steady_yaw_rms', ...
    'full_velocity_mae', 'steady_velocity_mae'};

row_names = cell(numel(homogeneity_groups), 1);
summary_values = strings(numel(homogeneity_groups), numel(metric_names));
for group_index = 1:numel(homogeneity_groups)
    group = homogeneity_groups(group_index);
    if numel(group.trials) ~= 3
        error('plot_homogeneity_metrics_table:TrialCount', ...
            'nu=%.1f 必须配置三次试验。', group.nu);
    end

    values = zeros(3, numel(metric_names));
    for trial_index = 1:3
        values(trial_index, :) = read_trial_metrics(script_dir, ...
            group.trials{trial_index}, group.nu, formation_radius_m, ...
            formation_point_count, steady_window_s);
    end
    means = mean(values, 1);
    deviations = std(values, 0, 1);
    for metric_index = 1:numel(metric_names)
        summary_values(group_index, metric_index) = ...
            sprintf('%.4f ± %.4f', means(metric_index), deviations(metric_index));
    end
    row_names{group_index} = sprintf('nu = %.1f', group.nu);
end

summary_table = array2table(summary_values, 'VariableNames', metric_names, ...
    'RowNames', row_names);
disp(summary_table);
chinese_metric_names = {'全程位置误差 MAE (m)', '末 10 s 位置误差 MAE (m)', ...
    '全程相对航向 RMS (rad)', '末 10 s 相对航向 RMS (rad)', ...
    '全程速度差 MAE (m/s)', '末 10 s 速度差 MAE (m/s)'};
export_cells = [ ...
    [{'nu'}, metric_names];
    [{'中文指标'}, chinese_metric_names];
    [num2cell(nu_values'), cellstr(summary_values)] ...
];
xlsx_path = fullfile(script_dir, 'homogeneity_metrics_table.xlsx');
csv_path = fullfile(script_dir, 'homogeneity_metrics_table.csv');
writecell(export_cells, xlsx_path);
writecell(export_cells, csv_path, 'Encoding', 'UTF-8');


function metrics = read_trial_metrics(script_dir, trial_dir, group_nu, ...
    formation_radius_m, formation_point_count, steady_window_s)
csv_path = fullfile(script_dir, trial_dir, 'raw.csv');
if ~isfile(csv_path)
    error('plot_homogeneity_metrics_table:MissingCsv', ...
        'nu=%.1f 找不到文件: %s', group_nu, csv_path);
end

trial = readtable(csv_path);
required_columns = {'time_s', 'leader_x_m', 'leader_y_m', ...
    'follower_x_m', 'follower_y_m', ...
    'leader_vx_map_ms', 'leader_vy_map_ms', ...
    'follower_vx_map_ms', 'follower_vy_map_ms', ...
    'leader_yaw_rad', 'follower_yaw_rad'};
missing_columns = required_columns(~ismember(required_columns, ...
    trial.Properties.VariableNames));
if ~isempty(missing_columns)
    error('plot_homogeneity_metrics_table:MissingColumn', ...
        'nu=%.1f 文件 %s 缺少列: %s', group_nu, csv_path, ...
        strjoin(missing_columns, ', '));
end
if height(trial) == 0
    error('plot_homogeneity_metrics_table:EmptyCsv', ...
        'nu=%.1f 文件没有数据行: %s', group_nu, csv_path);
end
for column_index = 1:numel(required_columns)
    values = trial.(required_columns{column_index});
    if ~isnumeric(values) || any(~isfinite(values))
        error('plot_homogeneity_metrics_table:InvalidData', ...
            'nu=%.1f 文件 %s 的列 %s 含非有限数值。', group_nu, ...
            csv_path, required_columns{column_index});
    end
end
if any(diff(trial.time_s) < 0)
    error('plot_homogeneity_metrics_table:InvalidTime', ...
        'nu=%.1f 文件 %s 的 time_s 未单调递增。', group_nu, csv_path);
end

position_error = nearest_formation_position_error( ...
    trial.leader_x_m, trial.leader_y_m, ...
    trial.follower_x_m, trial.follower_y_m, ...
    formation_radius_m, formation_point_count);
yaw_error = wrap_to_pi(trial.follower_yaw_rad - trial.leader_yaw_rad);
velocity_error = hypot( ...
    trial.follower_vx_map_ms - trial.leader_vx_map_ms, ...
    trial.follower_vy_map_ms - trial.leader_vy_map_ms);
steady_mask = trial.time_s >= trial.time_s(end) - steady_window_s;
if ~any(steady_mask)
    steady_mask = true(height(trial), 1);
end

metrics = [mean(position_error), mean(position_error(steady_mask)), ...
    sqrt(mean(yaw_error .^ 2)), sqrt(mean(yaw_error(steady_mask) .^ 2)), ...
    mean(velocity_error), mean(velocity_error(steady_mask))];
end


function position_error = nearest_formation_position_error( ...
    leader_x, leader_y, follower_x, follower_y, radius, m_p)
angles = 2.0 * pi * (0:m_p - 1) / m_p;
candidate_offsets = radius * [cos(angles); sin(angles)];
relative_position = [follower_x - leader_x, follower_y - leader_y];
candidate_errors = zeros(numel(leader_x), m_p);
for target_index = 1:m_p
    residual = relative_position - candidate_offsets(:, target_index)';
    candidate_errors(:, target_index) = hypot(residual(:, 1), residual(:, 2));
end
position_error = min(candidate_errors, [], 2);
end


function wrapped = wrap_to_pi(angle)
wrapped = atan2(sin(angle), cos(angle));
end
