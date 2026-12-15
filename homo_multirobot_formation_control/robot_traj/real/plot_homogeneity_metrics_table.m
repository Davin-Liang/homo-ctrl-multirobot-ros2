% 汇总不同齐次度实物试验的六项编队指标，并导出可编辑表格。
formation_radius_m = 1.0;
formation_point_count = 4;
steady_window_s = 10.0;
script_dir = fileparts(mfilename('fullpath'));

nu_values = [-1.0, -0.9, -0.8, -0.7, -0.6, -0.5, -0.4, -0.3, -0.2, -0.1];
trial_groups = {
    {'6d_map_hpc_artstein(homo)_20261211_194431', '6d_map_hpc_artstein(homo)_20261211_194730', '6d_map_hpc_artstein(homo)_20261211_195023'};
    {'6d_map_hpc_artstein(nu0.9)_20261211_202831', '6d_map_hpc_artstein(nu0.9)_20261211_203058', '6d_map_hpc_artstein(nu0.9)_20261211_203221'};
    {'6d_map_hpc_artstein(nu0.8)_20261211_203422', '6d_map_hpc_artstein(nu0.8)_20261211_204124', '6d_map_hpc_artstein(nu0.8)_20261211_204251'};
    {'6d_map_hpc_artstein(nu0.7)_20261211_204426', '6d_map_hpc_artstein(nu0.7)_20261211_204721', '6d_map_hpc_artstein(nu0.7)_20261211_204837'};
    {'6d_map_hpc_artstein(nu0.6)_20261211_205124', '6d_map_hpc_artstein(nu0.6)_20261211_205546', '6d_map_hpc_artstein(nu0.6)_20261211_210046'};
    {'6d_map_hpc_artstein(nu0.5)_20261211_210239', '6d_map_hpc_artstein(nu0.5)_20261211_210510', '6d_map_hpc_artstein(nu0.5)_20261211_210630'};
    {'6d_map_hpc_artstein(nu0.4)_20261211_210817', '6d_map_hpc_artstein(nu0.4)_20261211_211033', '6d_map_hpc_artstein(nu0.4)_20261211_211209'};
    {'6d_map_hpc_artstein(nu0.3)_20261211_211455', '6d_map_hpc_artstein(nu0.3)_20261211_211702', '6d_map_hpc_artstein(nu0.3)_20261211_211824'};
    {'6d_map_hpc_artstein(nu0.2)_20261211_212135', '6d_map_hpc_artstein(nu0.2)_20261211_212253', '6d_map_hpc_artstein(nu0.2)_20261211_212427'};
    {'6d_map_hpc_artstein(nu0.1)_20261211_212603', '6d_map_hpc_artstein(nu0.1)_20261211_212846', '6d_map_hpc_artstein(nu0.1)_20261211_213042'};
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
            group.trials{trial_index}, sprintf('nu=%.1f', group.nu), ...
            formation_radius_m, ...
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


% 三种环境/补偿条件：六项指标统计各三次试验，轨迹图只显示指定代表试验。
trajectory_root_dir = fileparts(script_dir);
comparison_groups = struct( ...
    'label', {'Ideal Gazebo, no compensation', ...
              'Motion capture, no compensation', ...
              'Motion capture, Artstein + forward prediction'}, ...
    'trial_root', {fullfile(trajectory_root_dir, 'sim'), script_dir, script_dir}, ...
    'trials', {{ ...
        '6d_map_hpc_artstein(no_art_no_fora)_20261215_164940', ...
        '6d_map_hpc_artstein(no_art_no_fora)_20261215_165420', ...
        '6d_map_hpc_artstein(no_art_no_fora)_20261215_165916'}, { ...
        '6d_map_hpc_artstein(no_art_no_fora)_20261211_195550', ...
        '6d_map_hpc_artstein(no_art_no_fora)_20261211_195752', ...
        '6d_map_hpc_artstein(no_art_no_fora)_20261211_200032'}, { ...
        '6d_map_hpc_artstein(homo)_20261211_194431', ...
        '6d_map_hpc_artstein(homo)_20261211_194730', ...
        '6d_map_hpc_artstein(homo)_20261211_195023'}}, ...
    'label_cn', {'仿真 无补偿', ...
                 '实车 无补偿', ...
                 '实车 Artstein + 前向预测'}, ...
    'source', {'sim', 'real', 'real'}, ...
    'representative_trial_index', {1, 1, 1});
plot_environment_compensation_comparison(comparison_groups, script_dir, ...
    formation_radius_m, formation_point_count, steady_window_s, metric_names, ...
    chinese_metric_names);


function plot_environment_compensation_comparison(groups, output_dir, ...
    formation_radius_m, formation_point_count, steady_window_s, metric_names, ...
    chinese_metric_names)
if isempty(groups)
    error('plot_homogeneity_metrics_table:EmptyComparisonGroups', ...
        '环境与补偿对比至少需要一个试验组。');
end

group_count = numel(groups);
summary_values = strings(group_count, numel(metric_names));
row_names = cell(group_count, 1);
representative_trials = cell(group_count, 1);
for group_index = 1:group_count
    group = groups(group_index);
    if numel(group.trials) ~= 3
        error('plot_homogeneity_metrics_table:TrialCount', ...
            '%s 必须配置三次试验。', group.label);
    end
    if ~isscalar(group.representative_trial_index) || ...
            group.representative_trial_index < 1 || ...
            group.representative_trial_index > numel(group.trials) || ...
            group.representative_trial_index ~= floor(group.representative_trial_index)
        error('plot_homogeneity_metrics_table:RepresentativeTrial', ...
            '%s 的代表试验索引无效。', group.label);
    end

    values = zeros(3, numel(metric_names));
    for trial_index = 1:3
        values(trial_index, :) = read_trial_metrics(group.trial_root, ...
            group.trials{trial_index}, group.label, formation_radius_m, ...
            formation_point_count, steady_window_s);
    end
    means = mean(values, 1);
    deviations = std(values, 0, 1);
    for metric_index = 1:numel(metric_names)
        summary_values(group_index, metric_index) = ...
            sprintf('%.4f ± %.4f', means(metric_index), deviations(metric_index));
    end
    row_names{group_index} = group.label;
    representative_trials{group_index} = read_trial_data(group.trial_root, ...
        group.trials{group.representative_trial_index}, group.label);
end

summary_table = array2table(summary_values, 'VariableNames', metric_names, ...
    'RowNames', row_names);
disp(summary_table);
export_cells = [ ...
    [{'condition'}, metric_names];
    [{'中文指标'}, chinese_metric_names];
    [row_names, cellstr(summary_values)] ...
];
writecell(export_cells, fullfile(output_dir, ...
    'environment_compensation_metrics_table.xlsx'));
writecell(export_cells, fullfile(output_dir, ...
    'environment_compensation_metrics_table.csv'), 'Encoding', 'UTF-8');

colors = [0.00, 0.45, 0.74; ...
          0.85, 0.33, 0.10; ...
          0.47, 0.67, 0.19];
font_name = 'SimSun';
font_size = 12;
line_width = 1.6;

% 仿真与实车各画一张图，每张含 XY 轨迹、位置误差、速度误差三个子图。
figure_defs = { ...
    'real', 'environment_compensation_real', '实车'; ...
    'sim',  'environment_compensation_sim',  '仿真'};
for def_index = 1:size(figure_defs, 1)
    kind = figure_defs{def_index, 1};
    base_name = figure_defs{def_index, 2};
    kind_label = figure_defs{def_index, 3};
    selected = find(strcmp({groups.source}, kind));
    if isempty(selected)
        continue;
    end

    fig = figure('Color', 'w', 'Position', [100, 100, 1500, 470]);

    % (a) XY 轨迹
    subplot(1, 3, 1);
    hold on;
    legend_entries = {};
    for k = 1:numel(selected)
        gi = selected(k);
        trial = representative_trials{gi};
        plot(trial.leader_x_m, trial.leader_y_m, '--', ...
            'Color', colors(gi, :), 'LineWidth', line_width);
        plot(trial.follower_x_m, trial.follower_y_m, '-', ...
            'Color', colors(gi, :), 'LineWidth', line_width);
        legend_entries{end + 1} = [groups(gi).label_cn, ' 领导者'];
        legend_entries{end + 1} = [groups(gi).label_cn, ' 跟随者'];
    end
    axis equal;
    box on;
    grid on;
    xlabel('x 坐标 (m)');
    ylabel('y 坐标 (m)');
    title([kind_label '：XY 轨迹']);
    legend_handle = legend(legend_entries, 'Location', 'best');
    set(legend_handle, 'Box', 'off', 'FontName', font_name, ...
        'FontSize', font_size - 1);
    set(gca, 'FontName', font_name, 'FontSize', font_size, ...
        'LineWidth', 1, 'XColor', 'k', 'YColor', 'k');

    % (b) 位置误差
    subplot(1, 3, 2);
    hold on;
    for k = 1:numel(selected)
        gi = selected(k);
        trial = representative_trials{gi};
        position_error = nearest_formation_position_error( ...
            trial.leader_x_m, trial.leader_y_m, ...
            trial.follower_x_m, trial.follower_y_m, ...
            formation_radius_m, formation_point_count);
        plot(trial.time_s, position_error, '-', ...
            'Color', colors(gi, :), 'LineWidth', line_width);
    end
    box on;
    grid on;
    xlabel('时间 (s)');
    ylabel('位置误差 (m)');
    title([kind_label '：位置误差']);
    legend_handle = legend({groups(selected).label_cn}, 'Location', 'best');
    set(legend_handle, 'Box', 'off', 'FontName', font_name, ...
        'FontSize', font_size - 1);
    set(gca, 'FontName', font_name, 'FontSize', font_size, ...
        'LineWidth', 1, 'XColor', 'k', 'YColor', 'k');

    % (c) 速度误差
    subplot(1, 3, 3);
    hold on;
    for k = 1:numel(selected)
        gi = selected(k);
        trial = representative_trials{gi};
        velocity_error = hypot( ...
            trial.follower_vx_map_ms - trial.leader_vx_map_ms, ...
            trial.follower_vy_map_ms - trial.leader_vy_map_ms);
        plot(trial.time_s, velocity_error, '-', ...
            'Color', colors(gi, :), 'LineWidth', line_width);
    end
    box on;
    grid on;
    xlabel('时间 (s)');
    ylabel('速度误差 (m/s)');
    title([kind_label '：速度误差']);
    legend_handle = legend({groups(selected).label_cn}, 'Location', 'best');
    set(legend_handle, 'Box', 'off', 'FontName', font_name, ...
        'FontSize', font_size - 1);
    set(gca, 'FontName', font_name, 'FontSize', font_size, ...
        'LineWidth', 1, 'XColor', 'k', 'YColor', 'k');

    exportgraphics(fig, fullfile(output_dir, [base_name, '.png']), ...
        'Resolution', 300);
    if ispc
        exportgraphics(fig, fullfile(output_dir, [base_name, '.emf']), ...
            'ContentType', 'vector');
    end
    close(fig);
end
end


function metrics = read_trial_metrics(trial_root, trial_dir, group_label, ...
    formation_radius_m, formation_point_count, steady_window_s)
trial = read_trial_data(trial_root, trial_dir, group_label);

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


function trial = read_trial_data(trial_root, trial_dir, group_label)
csv_path = fullfile(trial_root, trial_dir, 'raw.csv');
if ~isfile(csv_path)
    error('plot_homogeneity_metrics_table:MissingCsv', ...
        '%s 找不到文件: %s', group_label, csv_path);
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
        '%s 文件 %s 缺少列: %s', group_label, csv_path, ...
        strjoin(missing_columns, ', '));
end
if height(trial) == 0
    error('plot_homogeneity_metrics_table:EmptyCsv', ...
        '%s 文件没有数据行: %s', group_label, csv_path);
end
for column_index = 1:numel(required_columns)
    values = trial.(required_columns{column_index});
    if ~isnumeric(values) || any(~isfinite(values))
        error('plot_homogeneity_metrics_table:InvalidData', ...
            '%s 文件 %s 的列 %s 含非有限数值。', group_label, ...
            csv_path, required_columns{column_index});
    end
end
% 12-08 及更早的试验由旧版记录器保存，time_s 用系统墙钟，被 NTP 回拨过 1~2 次，
% 会出现 0.4~1.4 s 的倒退。这里按标称采样周期把倒退那一步补回，只修时间轴，
% 不改动任何测量值；修复后“末 10 s”窗口才落在真正的最后 10 s 上。
raw_steps = diff(trial.time_s);
regressed = raw_steps < 0;
if any(regressed)
    nominal_step = median(raw_steps(raw_steps > 0));
    if ~isfinite(nominal_step)
        nominal_step = 0.0;
    end
    raw_steps(regressed) = nominal_step;
    trial.time_s = trial.time_s(1) + [0; cumsum(raw_steps)];
    warning('plot_homogeneity_metrics_table:RepairedTime', ...
        '%s: time_s 有 %d 处回拨，已按标称采样周期 %.4f s 补回。', ...
        trial_dir, nnz(regressed), nominal_step);
end
if any(diff(trial.time_s) < 0)
    error('plot_homogeneity_metrics_table:InvalidTime', ...
        '%s 文件 %s 的 time_s 未单调递增。', group_label, csv_path);
end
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
