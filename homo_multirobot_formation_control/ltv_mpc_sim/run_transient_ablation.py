#!/usr/bin/env python3
"""Targeted startup-transient ablation for the body LTV-MPC."""

import argparse
import csv
import sys
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path

PACKAGE_PARENT = Path(__file__).resolve().parents[1]
if str(PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_PARENT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ltv_mpc_sim.config import SimulationConfig
from ltv_mpc_sim.reference import CircleLeader
from ltv_mpc_sim.reporting import compute_metrics, write_case_results
from ltv_mpc_sim.simulation import Scenario, run_case


TRANSIENT_INITIAL_STATE = np.array([-0.2, -0.6, 0.4, 0.0, 0.0, 0.0])


@dataclass(frozen=True)
class Variant:
    config: SimulationConfig
    prefill_history: bool = False


def build_variants(config):
    smooth = replace(config.mpc, r_delta=2.0 * config.mpc.r_delta)
    soft = replace(config.mpc, q_terminal=0.5 * config.mpc.q_terminal)
    combined = replace(
        config.mpc,
        horizon=30,
        r_delta=2.0 * config.mpc.r_delta,
        q_terminal=0.5 * config.mpc.q_terminal,
    )
    return {
        "cold_n20": Variant(config),
        "cold_n30": Variant(replace(config, mpc=replace(config.mpc, horizon=30))),
        "smooth_slew": Variant(replace(config, mpc=smooth)),
        "soft_terminal": Variant(replace(config, mpc=soft)),
        "n30_smooth_soft": Variant(replace(config, mpc=combined)),
        "prefilled_history": Variant(config, True),
    }


def transient_metrics(log):
    position = np.linalg.norm(log.position_error, axis=1)
    position_peak = int(np.argmax(position))
    yaw_negative_peak = int(np.argmin(log.yaw_error))
    settled = np.abs(log.yaw_error) <= 0.02
    settled &= position <= 0.02
    settling_time = -1.0
    for index in range(len(settled)):
        if np.all(settled[index:]):
            settling_time = float(log.time[index])
            break
    changes = np.diff(np.vstack((log.initial_body_command, log.sent_body)), axis=0)
    return {
        "position_initial_m": float(position[0]),
        "position_peak_m": float(position[position_peak]),
        "position_peak_time_s": float(log.time[position_peak]),
        "position_peak_increase_percent": float(100.0 * (position[position_peak] - position[0]) / position[0]),
        "yaw_initial_rad": float(log.yaw_error[0]),
        "yaw_negative_peak_rad": float(log.yaw_error[yaw_negative_peak]),
        "yaw_negative_peak_time_s": float(log.time[yaw_negative_peak]),
        "joint_settling_time_s": settling_time,
        "command_total_variation": float(np.sum(np.abs(changes))),
        "total_ms_mean": float(1000.0 * np.mean(log.timings["total_s"])),
        "total_ms_max": float(1000.0 * np.max(log.timings["total_s"])),
    }


def _write_summary(path, rows):
    with (path / "transient_summary.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    lines = [
        "# Startup transient ablation", "",
        "| Variant | Position peak (m) | Peak increase | Yaw negative peak (rad) | Settling (s) | Total mean (ms) |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in rows:
        lines.append(
            f"| {row['variant']} | {row['position_peak_m']:.4f} | "
            f"{row['position_peak_increase_percent']:.1f}% | {row['yaw_negative_peak_rad']:.4f} | "
            f"{row['joint_settling_time_s']:.2f} | {row['total_ms_mean']:.2f} |"
        )
    (path / "transient_summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_ablation(config_path, output_dir=None, duration=8.0):
    config = SimulationConfig.from_yaml(Path(config_path))
    output = (Path(output_dir) if output_dir else Path(__file__).resolve().parent / "results" /
              f"transient_ablation_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    output.mkdir(parents=True, exist_ok=False)
    leader = CircleLeader(config.leader.circle_radius, config.leader.linear_speed, "fixed")
    rows, logs = [], {}
    for name, variant in build_variants(config).items():
        initial_command = None
        if variant.prefill_history:
            initial_command = (
                leader.follower_body_velocity(config.model.delay)
                + config.model.tau * leader.follower_body_velocity_derivative(config.model.delay)
            )
        scenario = Scenario(name, leader, duration,
                            TRANSIENT_INITIAL_STATE.copy(), initial_command)
        log = run_case("body_ltv_mpc", scenario, variant.config)
        logs[name] = log
        write_case_results(output / name, log, compute_metrics(log, min(duration, 2.0)))
        rows.append({"variant": name, **transient_metrics(log)})
    _write_summary(output, rows)

    figure, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    for name, log in logs.items():
        axes[0].plot(log.time, np.linalg.norm(log.position_error, axis=1), label=name)
        axes[1].plot(log.time, log.yaw_error, label=name)
    axes[0].set_ylabel("Position error (m)")
    axes[1].set_ylabel("Yaw error (rad)"); axes[1].set_xlabel("Time (s)")
    axes[0].legend(ncol=2); axes[1].legend(ncol=2)
    figure.tight_layout(); figure.savefig(output / "transient_overlay.png", dpi=160); plt.close(figure)
    return output


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--duration", type=float, default=8.0)
    args = parser.parse_args()
    print(run_ablation(args.config, args.output_dir, args.duration))


if __name__ == "__main__":
    main()
