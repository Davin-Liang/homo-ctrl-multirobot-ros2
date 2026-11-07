from pathlib import Path

import numpy as np

from ltv_mpc_sim.config import SimulationConfig
from ltv_mpc_sim.reference import CircleLeader
from ltv_mpc_sim.reporting import compute_metrics, write_case_results
from ltv_mpc_sim.simulation import Scenario, run_case


CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "default.yaml"


def test_case_writer_creates_required_csv_and_plots(tmp_path):
    config = SimulationConfig.from_yaml(CONFIG_PATH)
    scenario = Scenario(
        "very_short",
        CircleLeader(0.6, 0.15, "fixed"),
        0.10,
        np.array([-0.2, -0.6, 0.4, 0.0, 0.0, 0.0]),
    )
    log = run_case("body_ltv_mpc", scenario, config)
    metrics = compute_metrics(log, 0.05)

    write_case_results(tmp_path, log, metrics)

    required = {
        "timeseries.csv", "metrics.csv", "solver_statistics.csv",
        "trajectory.png", "position_error.png", "yaw_error.png",
        "velocity_error.png", "body_command_response.png",
        "command_rate.png", "actual_velocity_rate.png", "solver_timing.png",
        "map_acceleration.png",
    }
    assert required <= {path.name for path in tmp_path.iterdir()}
    assert np.isfinite(metrics["full_position_mae_m"])
    assert metrics["sample_count"] == len(log.time)
    for name in ("command_active_count", "command_rate_active_count", "actual_rate_active_count"):
        assert name in metrics
