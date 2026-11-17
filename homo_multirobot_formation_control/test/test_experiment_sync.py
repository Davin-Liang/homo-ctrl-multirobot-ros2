import importlib.util
from pathlib import Path
import sys

import pytest
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "experiment_sync.py"
SPEC = importlib.util.spec_from_file_location("experiment_sync", SCRIPT)
sync = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = sync
SPEC.loader.exec_module(sync)


def test_gate_accepts_matching_start_once_then_stop():
    gate = sync.ExperimentGate(True, "trial_01")
    assert not gate.accept_start("trial_02")
    assert gate.accept_start("trial_01")
    assert not gate.accept_start("trial_01")
    assert gate.running
    assert not gate.accept_stop("trial_02")
    assert gate.accept_stop("trial_01")
    assert not gate.running


def test_manual_gate_starts_running():
    assert sync.ExperimentGate(False, "trial_01").running


def test_abort_round_trip_and_gate_matching():
    payload = sync.format_abort("trial_01", "state\ttimeout")
    assert sync.parse_abort(payload) == ("trial_01", "state timeout")
    gate = sync.ExperimentGate(True, "trial_01")
    assert not gate.accept_abort(sync.format_abort("trial_02", "bad"))
    assert gate.accept_abort(payload)


def test_invalid_abort_payload_is_rejected():
    with pytest.raises(ValueError, match="abort payload"):
        sync.parse_abort("trial_01")


def test_context_round_trip_is_deterministic_and_validated():
    context = {
        "trial_id": "trial_01",
        "target_initial_poses": {
            "leader": {"x": 0.0, "y": 0.0, "yaw": 0.0}
        },
    }
    payload = sync.format_context(context)
    assert payload == sync.format_context(context)
    assert sync.parse_context(payload) == context
    with pytest.raises(ValueError, match="trial_id"):
        sync.parse_context('{"target_initial_poses": {}}')


def test_event_qos_is_reliable_transient_local():
    qos = sync.event_qos()
    assert qos.depth == 1
    assert qos.reliability is ReliabilityPolicy.RELIABLE
    assert qos.durability is DurabilityPolicy.TRANSIENT_LOCAL
