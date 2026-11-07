from pathlib import Path

from ltv_mpc_sim.run_experiments import run_suite
from ltv_mpc_sim.verify_results import verify_results


CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "default.yaml"


def test_smoke_suite_writes_all_groups_and_manifest(tmp_path):
    output = run_suite(CONFIG_PATH, tmp_path / "run", "smoke", duration_scale=0.01)
    expected = {
        "model_validation", "delay_validation", "circle_fixed_heading",
        "circle_tangent_heading", "horizon_comparison",
        "constraint_validation", "parameter_mismatch",
    }
    assert expected <= {path.name for path in output.iterdir() if path.is_dir()}
    for name in ("manifest.yaml", "config_used.yaml", "experiment_summary.csv", "experiment_summary.md"):
        assert (output / name).is_file()
    assert {"inactive", "command_saturation", "rate_active", "history_infeasible"} <= {
        path.name for path in (output / "constraint_validation").iterdir() if path.is_dir()
    }
    audit = verify_results(output)
    assert audit["cases"] >= 4
    assert audit["timeseries_rows"] > 0
    prediction = (output / "model_validation" / "prediction_errors.csv").read_text()
    assert "ltv" in prediction
    assert "map_linear" in prediction
    assert "position_error_m" in prediction
