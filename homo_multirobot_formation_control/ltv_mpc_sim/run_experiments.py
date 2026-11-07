#!/usr/bin/env python3
"""Run the reproducible LTV-MPC numerical experiment suites."""

import argparse
import csv
import hashlib
import platform
import shutil
import subprocess
import sys
from dataclasses import replace
from datetime import datetime
from pathlib import Path

PACKAGE_PARENT = Path(__file__).resolve().parents[1]
if str(PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_PARENT))

import matplotlib
import numpy as np
import osqp
import scipy
import yaml

from ltv_mpc_sim.config import BoundsConfig, ModelConfig, SimulationConfig
from ltv_mpc_sim.delay import DelayedNonlinearPlant
from ltv_mpc_sim.dynamics import discrete_step
from ltv_mpc_sim.reference import CircleLeader
from ltv_mpc_sim.reporting import compute_metrics, write_case_results
from ltv_mpc_sim.simulation import Scenario, run_case


def _write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)


def _git_value(*args):
    try:
        return subprocess.check_output(["git", *args], text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def _open_loop_validation(path, config):
    path.mkdir(parents=True, exist_ok=True)
    commands = {
        "straight": [0.30, 0.00, 0.00], "spin": [0.00, 0.00, 0.50],
        "vx_omega": [0.30, 0.00, 0.50], "vx_vy_omega": [0.30, -0.20, 0.50],
    }
    rows = []
    for name, command in commands.items():
        state = np.array([0.0, 0.0, 0.7, 0.1, -0.05, 0.2])
        next_state = discrete_step(state, np.asarray(command), config.model.dt, config.model.tau)
        rows.append({"case": name, **{f"x{index}": value for index, value in enumerate(next_state)}})
    _write_csv(path / "model_validation.csv", rows)


def _delay_validation(path, config):
    path.mkdir(parents=True, exist_ok=True)
    plant = DelayedNonlinearPlant(config.model, np.zeros(6), np.zeros(3))
    rows = []
    for index in range(10):
        state, segments = plant.step(np.array([0.30, -0.15, 0.40]))
        rows.append({"step": index + 1, "vx": state[3], "vy": state[4], "omega": state[5],
                     "applied_vx": segments[0].command[0]})
    _write_csv(path / "delay_step.csv", rows)


def _closed_case(root, name, controller, leader, duration, config, plant_override=None, horizon=None):
    case_config = config if horizon is None else replace(config, mpc=replace(config.mpc, horizon=horizon))
    scenario = Scenario(name, leader, duration, case_config.simulation.initial_follower_state.copy())
    log = run_case(controller, scenario, case_config, plant_override)
    metrics = compute_metrics(log, min(case_config.simulation.tail_window, duration))
    target = root / name / controller
    write_case_results(target, log, metrics)
    return {"group": root.name, "case": name, "controller": controller, **metrics}


def run_suite(config_path, output_dir=None, suite="main", duration_scale=1.0):
    config_path = Path(config_path)
    config = SimulationConfig.from_yaml(config_path)
    if suite not in {"smoke", "main"} or duration_scale <= 0.0:
        raise ValueError("suite must be smoke/main and duration_scale positive")
    if output_dir is None:
        output_dir = Path(__file__).resolve().parent / "results" / datetime.now().strftime("%Y%m%d_%H%M%S")
    output = Path(output_dir)
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"refusing to overwrite non-empty output directory {output}")
    output.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(config_path, output / "config_used.yaml")
    manifest = {
        "started_at": datetime.now().isoformat(), "seed": config.seed,
        "git_commit": _git_value("rev-parse", "HEAD"),
        "git_dirty": bool(_git_value("status", "--porcelain")),
        "python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
        "osqp": osqp.__version__, "matplotlib": matplotlib.__version__, "suite": suite,
        "config_sha256": hashlib.sha256(config_path.read_bytes()).hexdigest(),
    }
    (output / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
    _open_loop_validation(output / "model_validation", config)
    _delay_validation(output / "delay_validation", config)

    duration = max(2 * config.model.dt, config.simulation.duration * duration_scale)
    fixed = CircleLeader(config.leader.circle_radius, config.leader.linear_speed, "fixed")
    tangent = CircleLeader(config.leader.circle_radius, config.leader.linear_speed, "tangent")
    rows = []
    for group, leader in (("circle_fixed_heading", fixed), ("circle_tangent_heading", tangent)):
        root = output / group; root.mkdir()
        for controller in ("map_baseline", "body_ltv_mpc"):
            rows.append(_closed_case(root, "nominal", controller, leader, duration, config))
    horizon_root = output / "horizon_comparison"; horizon_root.mkdir()
    horizons = (20,) if suite == "smoke" else config.mpc.horizons
    for horizon in horizons:
        for controller in ("map_baseline", "body_ltv_mpc"):
            rows.append(_closed_case(horizon_root, f"N{horizon}", controller, tangent, duration, config, horizon=horizon))
    constraint_root = output / "constraint_validation"; constraint_root.mkdir()
    rows.append(_closed_case(constraint_root, "inactive", "body_ltv_mpc", fixed, duration, config))
    saturated = CircleLeader(config.leader.circle_radius, 0.55, "fixed")
    rows.append(_closed_case(constraint_root, "command_saturation", "body_ltv_mpc",
                             saturated, duration, config))
    rate_bounds = BoundsConfig(config.constraints.command_abs, np.array([0.4, 0.4, 0.6]),
                               config.constraints.actual_velocity_rate)
    rate_config = replace(config, constraints=rate_bounds)
    rows.append(_closed_case(constraint_root, "rate_active", "body_ltv_mpc",
                             fixed, duration, rate_config))
    history_bounds = BoundsConfig(config.constraints.command_abs, config.constraints.command_rate,
                                  np.array([0.05, 0.05, 0.08]))
    history_config = replace(config, constraints=history_bounds)
    history_scenario = Scenario("history_infeasible", fixed, duration,
                                config.simulation.initial_follower_state.copy(),
                                np.array([0.45, -0.45, 0.8]))
    history_log = run_case("body_ltv_mpc", history_scenario, history_config)
    history_metrics = compute_metrics(history_log, min(config.simulation.tail_window, duration))
    write_case_results(constraint_root / "history_infeasible" / "body_ltv_mpc",
                       history_log, history_metrics)
    rows.append({"group": constraint_root.name, "case": "history_infeasible",
                 "controller": "body_ltv_mpc", **history_metrics})
    mismatch_root = output / "parameter_mismatch"; mismatch_root.mkdir()
    mismatch = [("nominal", config.model)]
    if suite == "main":
        mismatch += [
            ("delay_0.30", replace(config.model, delay=0.30)),
            ("delay_0.375", replace(config.model, delay=0.375)),
            ("delay_0.40", replace(config.model, delay=0.40)),
            ("tau_0.34", replace(config.model, tau=np.array([0.34] * 3))),
            ("tau_0.52", replace(config.model, tau=np.array([0.52] * 3))),
            ("tau_asymmetric", replace(config.model, tau=np.array([0.34, 0.52, 0.43]))),
        ]
    for name, plant_model in mismatch:
        rows.append(_closed_case(mismatch_root, name, "body_ltv_mpc", tangent, duration, config, plant_model))
    _write_csv(output / "experiment_summary.csv", rows)
    lines = ["# LTV-MPC experiment summary", "", "| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |",
             "| --- | --- | --- | ---: | ---: | ---: | ---: |"]
    for row in rows:
        lines.append(f"| {row['group']} | {row['case']} | {row['controller']} | {row['full_position_mae_m']:.4f} | {row['full_yaw_rms_rad']:.4f} | {row['solve_ms_mean']:.3f} | {row['fallback_count']} |")
    (output / "experiment_summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return output


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--suite", choices=("smoke", "main"), default="main")
    parser.add_argument("--duration-scale", type=float, default=1.0)
    args = parser.parse_args()
    print(run_suite(args.config, args.output_dir, args.suite, args.duration_scale))


if __name__ == "__main__":
    main()
