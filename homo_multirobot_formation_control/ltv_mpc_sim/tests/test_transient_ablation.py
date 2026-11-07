from pathlib import Path

import numpy as np

from ltv_mpc_sim.config import SimulationConfig
from ltv_mpc_sim.run_transient_ablation import build_variants, transient_metrics


CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "default.yaml"


def test_transient_ablation_registers_targeted_variants_without_changing_default():
    config = SimulationConfig.from_yaml(CONFIG_PATH)

    variants = build_variants(config)

    assert set(variants) == {
        "cold_n20", "cold_n30", "smooth_slew", "soft_terminal",
        "n30_smooth_soft", "prefilled_history",
    }
    assert variants["cold_n20"].config.mpc.horizon == 20
    assert variants["cold_n30"].config.mpc.horizon == 30
    assert np.all(variants["smooth_slew"].config.mpc.r_delta > config.mpc.r_delta)
    assert np.all(variants["soft_terminal"].config.mpc.q_terminal < config.mpc.q_terminal)
    assert variants["prefilled_history"].prefill_history
    assert config.mpc.horizon == 20


def test_transient_metrics_detect_peak_and_signed_yaw_undershoot():
    class Log:
        time = np.array([0.0, 0.5, 1.0, 1.5])
        position_error = np.array([[0.6, 0.0], [0.8, 0.0], [0.1, 0.0], [0.0, 0.0]])
        yaw_error = np.array([0.4, 0.1, -0.2, 0.0])
        initial_body_command = np.zeros(3)
        sent_body = np.zeros((3, 3))
        timings = {"total_s": np.array([0.01, 0.02, 0.03])}

    metrics = transient_metrics(Log())

    assert metrics["position_peak_m"] == 0.8
    assert metrics["position_peak_time_s"] == 0.5
    assert metrics["yaw_negative_peak_rad"] == -0.2
    assert metrics["yaw_negative_peak_time_s"] == 1.0
    assert metrics["joint_settling_time_s"] == 1.5
