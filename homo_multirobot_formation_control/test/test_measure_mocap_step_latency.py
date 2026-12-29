import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "measure_mocap_step_latency.py"
SPEC = importlib.util.spec_from_file_location("mocap_step_latency", SCRIPT)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)

STAGES = [0.0, 0.3, 0.6, 0.3, 0.0]


def _synthetic_run(delay=0.25):
    samples = []
    commands = []
    for stage, value in enumerate(STAGES):
        previous = STAGES[stage - 1] if stage > 0 else 0.0
        edge = stage * 3.0
        commands.append({"trial": 1, "stage": stage, "stage_value": value,
                         "publish_index": 0, "is_edge": True,
                         "elapsed_s": edge, "unix_time": 0.0})
        for index in range(30):
            elapsed = edge + 0.1 * index
            response = previous if elapsed < edge + delay else value
            samples.append({"trial": 1, "stage": stage, "stage_value": value,
                            "elapsed_s": elapsed, "unix_time": 0.0,
                            "vx_map": response, "vy_map": 0.0, "wz": 0.0,
                            "response": response})
    return samples, commands


def test_parse_sequence_accepts_commas_and_spaces():
    assert module.parse_sequence("0, 0.3, 0.6, 0.3, 0") == STAGES
    assert module.parse_sequence("0 0.3 0.6") == [0.0, 0.3, 0.6]


def test_parse_sequence_rejects_negative_and_short_profiles():
    with pytest.raises(ValueError):
        module.parse_sequence("0,-0.3")
    with pytest.raises(ValueError):
        module.parse_sequence("0")


def test_first_crossing_detects_rising_and_falling_thresholds():
    times = np.array([0.0, 0.5, 1.0, 1.5, 2.0])
    rising = np.array([0.0, 0.1, 0.27, 0.3, 0.3])
    assert module.first_crossing(times, rising, 0.0, 2.0, 0.0, 0.3, 0.1) == pytest.approx(0.5)
    assert module.first_crossing(times, rising, 0.0, 2.0, 0.0, 0.3, 0.9) == pytest.approx(1.0)
    falling = np.array([0.3, 0.3, 0.3, 0.1, 0.0])
    assert module.first_crossing(times, falling, 0.0, 2.0, 0.3, 0.0, 0.1) == pytest.approx(1.5)
    assert module.first_crossing(times, falling, 0.0, 2.0, 0.3, 0.0, 0.9) == pytest.approx(2.0)


def test_analyse_transitions_recovers_known_delay():
    samples, commands = _synthetic_run()
    rows = module.analyse_transitions(samples, commands, STAGES)
    assert len(rows) == 4
    for row in rows:
        assert row["status"] == "ok"
        assert 250.0 <= row["onset_latency_ms"] <= 350.0
        assert 250.0 <= row["reach_latency_ms"] <= 350.0
        assert row["measured_baseline"] == pytest.approx(row["from_value"], abs=1e-9)
    assert [row["transition"] for row in rows] == [
        "0.00->0.30", "0.30->0.60", "0.60->0.30", "0.30->0.00"]


def test_summarize_latency_aggregates_trials():
    samples, commands = _synthetic_run()
    rows = module.analyse_transitions(samples, commands, STAGES)
    summary = module.summarize_latency(rows)
    assert len(summary) == 8
    for row in summary:
        assert row["count"] == 1
        assert row["mean_ms"] == pytest.approx(row["p50_ms"])


def test_write_outputs_creates_tables(tmp_path):
    samples, commands = _synthetic_run()
    rows = module.analyse_transitions(samples, commands, STAGES)
    summary = module.summarize_latency(rows)
    module.write_outputs(tmp_path, samples, commands, rows, summary,
                         {"stages": STAGES, "completed": True})
    for name in ("samples.csv", "commands.csv", "latency_trials.csv",
                 "latency_summary.csv"):
        assert (tmp_path / name).is_file()
        assert (tmp_path / name).read_text(encoding="utf-8").splitlines()[0]
    assert json.loads((tmp_path / "metadata.json").read_text())["completed"] is True


def test_source_records_command_edges_with_sensor_data_qos():
    source = SCRIPT.read_text(encoding="utf-8")
    assert "qos_profile_sensor_data" in source
    assert "is_edge" in source
    assert "commands.csv" in source


def test_plots_are_written(tmp_path):
    pytest.importorskip("matplotlib")
    samples, commands = _synthetic_run()
    rows = module.analyse_transitions(samples, commands, STAGES)
    summary = module.summarize_latency(rows)
    module.plot_sequence(tmp_path, samples, commands, STAGES)
    module.plot_step_responses(tmp_path, samples, commands, STAGES, 0.1, 0.9, 2.0)
    module.plot_latency_summary(tmp_path, summary)
    for name in ("sequence.png", "step_latency.png", "latency_summary.png"):
        assert (tmp_path / name).is_file()
        assert (tmp_path / name).stat().st_size > 0
