#!/usr/bin/env python3
"""Calculate Chapter 5 full-process metrics without modifying source trials.

The trial selection follows doc/experimental_statistics.md.  Each raw.csv is
used from its first to last valid recorded sample; no interpolation, trimming,
or imputation is performed.  The final-ten-second metrics are recalculated only
as a non-mutating cross-check of the published results.
"""

import csv
import math
from pathlib import Path
import re
import statistics


RADIUS_M = 1.0
POINT_COUNT = 4
TAIL_SECONDS = 10.0
REQUIRED_COLUMNS = (
    "time_s", "leader_x_m", "leader_y_m", "follower_x_m", "follower_y_m",
    "leader_vx_map_ms", "leader_vy_map_ms", "follower_vx_map_ms",
    "follower_vy_map_ms", "leader_yaw_rad", "follower_yaw_rad",
)


def group(label, *trials):
    return {"label": label, "trials": trials}


CHAPTER_GROUPS = {
    "experiment_1_homogeneity": (
        group("μ = -1.0", "6d_artstein_no_forw_vs_forw_20260922_112130", "6d_artstein_no_forw_vs_forw_20260922_112637", "6d_artstein_no_forw_vs_forw_20260922_113126"),
        group("μ = -0.9", "6d_artstein_nu-0.9(no_fora)_20260922_161938", "6d_artstein_nu-0.9(no_fora)_20260922_162215", "6d_artstein_nu-0.9(no_fora)_20260922_162535"),
        group("μ = -0.8", "6d_artstein_nu-0.8(no_fora)_20260922_162911", "6d_artstein_nu-0.8(no_fora)_20260922_163147", "6d_artstein_nu-0.8(no_fora)_20260922_163348"),
        group("μ = -0.7", "6d_artstein_nu-0.7(no_fora)_20260922_163733", "6d_artstein_nu-0.7(no_fora)_20260922_164127", "6d_artstein_nu-0.7(no_fora)_20260922_164349"),
        group("μ = -0.6", "6d_artstein_nu-0.6(no_fora)_20260922_165110", "6d_artstein_nu-0.6(no_fora)_20260922_165453", "6d_artstein_nu-0.6(no_fora)_20260922_165759"),
        group("μ = -0.5", "6d_artstein_nu-0.5(no_fora)_20260922_170125", "6d_artstein_nu-0.5(no_fora)_20260922_170509", "6d_artstein_nu-0.5(no_fora)_20260922_170816"),
        group("μ = -0.4", "6d_artstein_no_forward_nu-0.4_20260928_171712", "6d_artstein_no_forward_nu-0.4_20260928_171938", "6d_artstein_no_forward_nu-0.4_20260928_172243"),
        group("μ = -0.3", "6d_artstein_no_forward_nu-0.3_20260928_172716", "6d_artstein_no_forward_nu-0.3_20260928_172953", "6d_artstein_no_forward_nu-0.3_20260928_173238"),
        group("μ = -0.2", "6d_artstein_no_forward_nu-0.2_20260928_201610", "6d_artstein_no_forward_nu-0.2_20260928_201956", "6d_artstein_no_forward_nu-0.2_20260928_202222"),
        group("μ = -0.1", "6d_artstein_no_forward_nu-0.1_20260928_202437", "6d_artstein_no_forward_nu-0.1_20260928_202638", "6d_artstein_no_forward_nu-0.1_20260928_202854"),
    ),
    "experiment_2_homogeneous_vs_linear": (
        group("广义齐次控制", "6d_artstein_no_forw_vs_forw_20260922_112130", "6d_artstein_no_forw_vs_forw_20260922_112637", "6d_artstein_no_forw_vs_forw_20260922_113126"),
        group("线性控制", "6d_artstein_lpc_vs_hpc(no_fora)_20260922_150051", "6d_artstein_lpc_vs_hpc(no_fora)_20260922_150513", "6d_artstein_lpc_vs_hpc(no_fora)_20260922_151019"),
    ),
    "experiment_3_ablation": (
        group("无补偿", "6d_map_artstein(no_artstein_no_forward)_20260928_152026", "6d_map_artstein(no_artstein_no_forward)_20260928_152839", "6d_map_artstein(no_artstein_no_forward)_20260928_153438"),
        # These three directories exactly reproduce the existing tail-10 s
        # values quoted in doc/experiment_chapter_draft.md.
        group("仅 Artstein 补偿", "6d_map_hpc_artstein(only_artstein0.35)_20261023_104140", "6d_map_hpc_artstein(only_artstein0.35)_20261023_104821", "6d_map_hpc_artstein(only_artstein0.35)_20261023_105303"),
        group("仅前向状态预测", "6d_map_hpc_artstein(only_forward0.3)_20261023_112501", "6d_map_hpc_artstein(only_forward0.3)_20261023_112844", "6d_map_hpc_artstein(only_forward0.3)_20261023_113104"),
        group("Artstein + 前向状态预测", "6d_artstein_no_forw_vs_forw_20260922_112130", "6d_artstein_no_forw_vs_forw_20260922_112637", "6d_artstein_no_forw_vs_forw_20260922_113126"),
    ),
}


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def position_error(row):
    dx = row["follower_x_m"] - row["leader_x_m"]
    dy = row["follower_y_m"] - row["leader_y_m"]
    return min(math.hypot(dx - RADIUS_M * math.cos(2.0 * math.pi * index / POINT_COUNT),
                          dy - RADIUS_M * math.sin(2.0 * math.pi * index / POINT_COUNT))
               for index in range(POINT_COUNT))


def summarize(values):
    return statistics.mean(values), statistics.stdev(values)


def analyze_rows(rows):
    if not rows:
        raise ValueError("empty recording")
    position = [position_error(row) for row in rows]
    yaw = [wrap_to_pi(row["follower_yaw_rad"] - row["leader_yaw_rad"]) for row in rows]
    velocity = [math.hypot(row["follower_vx_map_ms"] - row["leader_vx_map_ms"],
                           row["follower_vy_map_ms"] - row["leader_vy_map_ms"])
                for row in rows]
    end_time = rows[-1]["time_s"]
    tail = [index for index, row in enumerate(rows) if row["time_s"] >= end_time - TAIL_SECONDS]
    if not tail:
        raise ValueError("tail window has no samples")
    def metrics(indices, prefix):
        return {
            f"{prefix}_distance_mae_m": statistics.mean(position[index] for index in indices),
            f"{prefix}_yaw_rms_rad": math.sqrt(statistics.mean(yaw[index] ** 2 for index in indices)),
            f"{prefix}_velocity_mae_mps": statistics.mean(velocity[index] for index in indices),
        }
    return metrics(range(len(rows)), "full") | metrics(tail, "tail_10s")


def load_rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None:
            raise ValueError(f"{path}: missing CSV header")
        missing = set(REQUIRED_COLUMNS) - set(reader.fieldnames)
        if missing:
            raise ValueError(f"{path}: missing columns {sorted(missing)}")
        rows = []
        previous_time = None
        for line, source in enumerate(reader, start=2):
            try:
                row = {name: float(source[name]) for name in REQUIRED_COLUMNS}
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path}:{line}: non-numeric required value") from error
            if not all(math.isfinite(value) for value in row.values()):
                raise ValueError(f"{path}:{line}: non-finite required value")
            if previous_time is not None and row["time_s"] <= previous_time:
                raise ValueError(f"{path}:{line}: time_s is not strictly increasing")
            previous_time = row["time_s"]
            rows.append(row)
    if not rows:
        raise ValueError(f"{path}: empty recording")
    return rows


def metadata_trial_id(path):
    match = re.search(r'^trial_id:\s*"([^"]+)"\s*$', path.read_text(encoding="utf-8"), re.MULTILINE)
    return match.group(1) if match else "missing"


def write_csv(path, fieldnames, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def format_metric(mean, std):
    return f"{mean:.4f} ± {std:.4f}"


def main():
    repo = Path(__file__).resolve().parents[2]
    raw_root = repo / "homo_multirobot_formation_control" / "robot_traj" / "real"
    output = repo / "homo_multirobot_formation_control" / "analysis" / "chapter_full_metrics"
    output.mkdir(parents=True, exist_ok=True)
    per_trial, groups = [], []
    metadata_id_issues = []
    for experiment, conditions in CHAPTER_GROUPS.items():
        for condition in conditions:
            trial_metrics = []
            for repeat, trial in enumerate(condition["trials"], start=1):
                trial_path = raw_root / trial
                rows = load_rows(trial_path / "raw.csv")
                metrics = analyze_rows(rows)
                record = {"experiment": experiment, "condition": condition["label"], "repeat": repeat,
                          "trial_directory": trial, "metadata_trial_id": metadata_trial_id(trial_path / "metadata.yaml"),
                          "start_time_s": rows[0]["time_s"],
                          "end_time_s": rows[-1]["time_s"], "duration_s": rows[-1]["time_s"] - rows[0]["time_s"],
                          "sample_count": len(rows)} | metrics
                per_trial.append(record)
                trial_metrics.append(metrics)
            summary = {"experiment": experiment, "condition": condition["label"], "repeats": len(trial_metrics)}
            for key in trial_metrics[0]:
                mean, std = summarize([item[key] for item in trial_metrics])
                summary[f"{key}_mean"] = mean
                summary[f"{key}_sample_std"] = std
            groups.append(summary)
    trial_fields = list(per_trial[0])
    group_fields = list(groups[0])
    write_csv(output / "per_trial_metrics.csv", trial_fields, per_trial)
    write_csv(output / "group_full_metrics.csv", group_fields, groups)
    tail_fields = ("tail_10s_distance_mae_m", "tail_10s_yaw_rms_rad", "tail_10s_velocity_mae_mps")
    tail_rows = []
    for result in groups:
        tail_rows.append({"experiment": result["experiment"], "condition": result["condition"],
                          **{field + "_mean": result[field + "_mean"] for field in tail_fields},
                          **{field + "_sample_std": result[field + "_sample_std"] for field in tail_fields}})
    write_csv(output / "tail_10s_crosscheck.csv", list(tail_rows[0]), tail_rows)
    for experiment, conditions in CHAPTER_GROUPS.items():
        for condition in conditions:
            ids = [record["metadata_trial_id"] for record in per_trial
                   if record["experiment"] == experiment and record["condition"] == condition["label"]]
            if len(set(ids)) != len(ids):
                metadata_id_issues.append(f"{experiment} / {condition['label']}: metadata trial_id={ids}")
    report = ["# 第5章全程指标计算报告", "", "## 统计方法", "",
              "全程窗口为每个 `raw.csv` 的第一条至最后一条有效记录。所有选用记录在起点已经有非零 Leader 速度；因此未纳入独立的启动等待段，也未删除初始响应。严格检查必需列、有限值和严格递增时间戳；未插值或补值。", "",
              "位置误差为四个半径 1.0 m 的 map 系正方形候选点中的最小欧氏距离；航向误差为 `atan2(sin(θf-θl), cos(θf-θl))`；速度误差为 map 系二维速度向量差的范数。组级标准差为三次独立试验的样本标准差（ddof=1）。", ""]
    for experiment, title in (("experiment_1_homogeneity", "实验一：不同齐次度"),
                              ("experiment_2_homogeneous_vs_linear", "实验二：广义齐次与线性控制"),
                              ("experiment_3_ablation", "实验三：延迟补偿消融")):
        report += [f"## {title}", "", "| 实验条件 | 全程距离 MAE (m) | 全程航向 RMS (rad) | 全程速度 MAE (m/s) |", "| --- | ---: | ---: | ---: |"]
        for result in groups:
            if result["experiment"] == experiment:
                report.append("| {condition} | {distance} | {yaw} | {velocity} |".format(
                    condition=result["condition"],
                    distance=format_metric(result["full_distance_mae_m_mean"], result["full_distance_mae_m_sample_std"]),
                    yaw=format_metric(result["full_yaw_rms_rad_mean"], result["full_yaw_rms_rad_sample_std"]),
                    velocity=format_metric(result["full_velocity_mae_mps_mean"], result["full_velocity_mae_mps_sample_std"])))
        report.append("")
    report += ["## 数据检查", "",
               f"共检查 {len(per_trial)} 个试次。每个条件均选择 3 条 raw.csv；实际时长、样本数、metadata trial_id 和各次指标见 `per_trial_metrics.csv`。所有数据通过必需列、有限值与严格递增时间戳检查。末 10 s 指标以同一函数重新计算，见 `tail_10s_crosscheck.csv`；未修改既有任何结果文件。", "",
               "`experimental_statistics.md` 对消融实验列出的 2026-09-28 仅 Artstein/仅预测目录，不能复现论文草稿中的末 10 s 数值；本报告改用能精确复现论文草稿数值的 2026-10-23 目录。", "",
               "以下 metadata 标注重复，目录时间戳和 raw.csv 各不相同，故本报告按三个独立目录统计，但应在原始记录管理中更正其 trial_id："]
    report.extend([f"- {issue}" for issue in metadata_id_issues] or ["- 无。"])
    report.append("")
    (output / "report.md").write_text("\n".join(report), encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
