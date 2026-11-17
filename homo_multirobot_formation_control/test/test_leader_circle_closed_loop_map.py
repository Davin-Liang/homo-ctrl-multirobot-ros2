from collections import deque
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest


PACKAGE_DIR = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE_DIR / "scripts"
sys.path.insert(0, str(SCRIPTS))
SCRIPT_PATH = SCRIPTS / "leader_circle_closed_loop_map.py"
SPEC = importlib.util.spec_from_file_location(
    "leader_circle_closed_loop_map", SCRIPT_PATH)
module = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = module
SPEC.loader.exec_module(module)


def test_start_reset_uses_current_pose_and_zero_history():
    node = SimpleNamespace(
        position=np.array([1.0, 2.0]),
        velocity_map=np.zeros(2),
        yaw=0.3,
        p0=np.array([9.0, 9.0]),
        start_time=4.0,
        command_history=deque([np.array([0.4, 0.0])], maxlen=4),
        last_command_map=np.array([0.2, 0.0]),
        last_omega_command=0.4,
        now_seconds=lambda: 10.0,
    )

    module.LeaderCircleClosedLoop.reset_for_experiment_start(node)

    assert node.p0 == pytest.approx([1.0, 2.0])
    assert node.start_time == 10.0
    assert len(node.command_history) == 4
    assert all(np.linalg.norm(item) == 0.0 for item in node.command_history)
    assert node.last_command_map == pytest.approx([0.0, 0.0])
    assert node.last_omega_command == 0.0


def test_mocap_freshness_requires_both_pose_and_twist():
    node = SimpleNamespace(
        state_source="mocap",
        mocap_pose_time=9.95,
        mocap_twist_time=9.96,
        mocap_state_timeout=0.1,
        localization_valid=True,
        position=np.zeros(2),
        velocity_map=np.zeros(2),
        yaw=0.0,
    )
    assert module.LeaderCircleClosedLoop.experiment_state_fresh(node, 10.0)
    node.mocap_twist_time = 9.8
    assert not module.LeaderCircleClosedLoop.experiment_state_fresh(node, 10.0)


def test_source_declares_trigger_gate_and_paused_early_return():
    source = SCRIPT_PATH.read_text(encoding="utf-8")
    assert "self.declare_parameter('wait_for_experiment_start', False)" in source
    assert "self.declare_parameter('trial_id', 'trial_01')" in source
    assert "if not self.experiment_gate.running:" in source
    assert "self.publish_ready_if_fresh(now)" in source
    assert source.index("if not self.experiment_gate.running:") < source.index(
        "self.publish_zero()", source.index("def timer_callback"))


def test_launch_exposes_trigger_arguments_with_manual_default():
    source = (
        PACKAGE_DIR / "launch" / "leader_circle_closed_loop_map.launch.py"
    ).read_text(encoding="utf-8")
    assert "wait_for_experiment_start" in source
    assert "trial_id" in source
    assert "default_value='false'" in source
