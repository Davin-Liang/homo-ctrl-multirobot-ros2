import importlib.util
import math
from pathlib import Path
import sys

import pytest


SCRIPT = (
    Path(__file__).resolve().parents[1]
    / "scripts"
    / "experiment_trial_core.py"
)
SPEC = importlib.util.spec_from_file_location("experiment_trial_core", SCRIPT)
core = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = core
SPEC.loader.exec_module(core)


def state(x, y, now, yaw=0.0, vx=0.0, vy=0.0, omega=0.0):
    return core.PlanarState(x, y, yaw, vx, vy, omega, now)


def ready(now):
    return core.ReadyTimes(now, now, now)


def config(**overrides):
    values = {
        "stable_duration": 0.1,
        "state_timeout": 1.0,
        "positioning_timeout": 1.0,
        "command_handoff_duration": 0.1,
        "ready_timeout": 0.2,
        "duration": 0.2,
        "recording_done_timeout": 0.2,
    }
    values.update(overrides)
    return core.PositioningConfig(**values)


def machine(**overrides):
    return core.TrialCoordinatorCore(
        "trial_01",
        core.PoseTarget(0.0, 0.0, 0.0),
        core.PoseTarget(2.0, 0.0, 0.0),
        config(**overrides),
    )


def test_map_error_rotates_to_body_and_saturates():
    cfg = core.PositioningConfig(max_linear_vel=0.08, max_angular_vel=0.25)
    command = core.compute_pose_command(
        core.PlanarState(0, 0, math.pi / 2, 0, 0, 0, 1.0),
        core.PoseTarget(1, 0, math.pi),
        cfg,
    )
    assert command == pytest.approx((0.0, -0.08, 0.25), abs=1e-9)


def test_minimum_linear_speed_overcomes_static_friction():
    cfg = core.PositioningConfig(
        kp_position=0.8, position_tolerance=0.03, min_linear_vel=0.03)
    command = core.compute_pose_command(
        core.PlanarState(0.0, 0.0, 0.0, 0, 0, 0, 1.0),
        core.PoseTarget(0.035, 0.0, 0.0),
        cfg,
    )
    # 0.8 * 0.035 = 0.028 低于最小速度，抬到 0.03 且方向不变
    assert math.hypot(command[0], command[1]) == pytest.approx(0.03)
    assert command[1] == pytest.approx(0.0)
    assert command[0] > 0.0


def test_minimum_linear_speed_is_skipped_inside_tolerance():
    cfg = core.PositioningConfig(
        kp_position=0.8, position_tolerance=0.03, min_linear_vel=0.03)
    command = core.compute_pose_command(
        core.PlanarState(0.0, 0.0, 0.0, 0, 0, 0, 1.0),
        core.PoseTarget(0.028, 0.0, 0.0),
        cfg,
    )
    assert math.hypot(command[0], command[1]) == pytest.approx(
        0.8 * 0.028)


def test_minimum_angular_speed_overcomes_static_friction():
    cfg = core.PositioningConfig(
        kp_yaw=1.5, yaw_tolerance=0.04, min_angular_vel=0.10)
    outside = core.compute_pose_command(
        core.PlanarState(0.0, 0.0, 0.0, 0, 0, 0, 1.0),
        core.PoseTarget(0.0, 0.0, 0.06),
        cfg,
    )
    assert outside[2] == pytest.approx(0.10)
    inside = core.compute_pose_command(
        core.PlanarState(0.0, 0.0, 0.0, 0, 0, 0, 1.0),
        core.PoseTarget(0.0, 0.0, 0.04),
        cfg,
    )
    assert inside[2] == pytest.approx(1.5 * 0.04)


def test_minimum_speed_must_be_positive():
    with pytest.raises(ValueError, match="min_linear_vel"):
        core.PositioningConfig(min_linear_vel=0.0)
    with pytest.raises(ValueError, match="min_angular_vel"):
        core.PositioningConfig(min_angular_vel=0.0)


def test_command_rate_limit_caps_linear_vector_and_yaw_delta():
    limited = core.limit_command(
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 1.0),
        0.1,
        core.PositioningConfig(
            max_linear_accel=0.2, max_angular_accel=0.5),
    )
    assert limited == pytest.approx((0.02, 0.0, 0.05))


def test_stability_requires_pose_and_twist():
    cfg = core.PositioningConfig()
    target = core.PoseTarget(1.0, 2.0, 0.1)
    assert core.pose_is_stable(
        core.PlanarState(1.01, 1.99, 0.12, 0, 0, 0, 1.0), target, cfg)
    assert not core.pose_is_stable(
        core.PlanarState(1.01, 1.99, 0.12, 0.03, 0, 0, 1.0),
        target,
        cfg,
    )


def test_invalid_configuration_is_rejected():
    with pytest.raises(ValueError, match="max_linear_vel"):
        core.PositioningConfig(max_linear_vel=0.0)


def test_state_machine_positions_sequentially_and_synchronizes_trial():
    trial = machine()

    result = trial.tick(
        0.0, state(1.0, 0.0, 0.0), state(2.0, 0.0, 0.0),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.POSITION_LEADER
    assert result.leader_cmd is not None
    assert result.follower_cmd == (0.0, 0.0, 0.0)

    trial.tick(
        0.05, state(0.0, 0.0, 0.05), state(2.0, 0.0, 0.05),
        core.ReadyTimes(), None)
    result = trial.tick(
        0.16, state(0.0, 0.0, 0.16), state(2.0, 0.0, 0.16),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.POSITION_FOLLOWER
    assert result.leader_cmd == (0.0, 0.0, 0.0)

    trial.tick(
        0.17, state(0.0, 0.0, 0.17), state(2.0, 0.0, 0.17),
        core.ReadyTimes(), None)
    result = trial.tick(
        0.28, state(0.0, 0.0, 0.28), state(2.0, 0.0, 0.28),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.SETTLE

    trial.tick(
        0.29, state(0.0, 0.0, 0.29), state(2.0, 0.0, 0.29),
        core.ReadyTimes(), None)
    result = trial.tick(
        0.40, state(0.0, 0.0, 0.40), state(2.0, 0.0, 0.40),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.WAIT_READY
    assert result.event == "context"
    assert result.context["trial_id"] == "trial_01"
    assert result.context["measured_initial_poses"]["follower"]["x"] == 2.0

    result = trial.tick(
        0.41, state(0.0, 0.0, 0.41), state(2.0, 0.0, 0.41),
        ready(0.41), None)
    assert result.phase is core.Phase.WAIT_READY
    assert result.leader_cmd == (0.0, 0.0, 0.0)

    result = trial.tick(
        0.52, state(0.0, 0.0, 0.52), state(2.0, 0.0, 0.52),
        ready(0.52), None)
    assert result.phase is core.Phase.RUNNING
    assert result.event == "start"
    assert result.leader_cmd is None
    assert result.follower_cmd is None

    result = trial.tick(
        0.73, state(0.0, 0.0, 0.73), state(2.0, 0.0, 0.73),
        ready(0.73), None)
    assert result.phase is core.Phase.WAIT_RECORDING_DONE
    assert result.event == "stop"
    assert result.leader_cmd == (0.0, 0.0, 0.0)

    result = trial.tick(
        0.80, state(0.0, 0.0, 0.80), state(2.0, 0.0, 0.80),
        ready(0.80), "trial_02")
    assert result.phase is core.Phase.WAIT_RECORDING_DONE

    result = trial.tick(
        0.81, state(0.0, 0.0, 0.81), state(2.0, 0.0, 0.81),
        ready(0.81), "trial_01")
    assert result.phase is core.Phase.FINISHED


def test_minimum_separation_aborts_before_motion():
    trial = machine(minimum_separation=0.4)
    result = trial.tick(
        0.0, state(0.0, 0.0, 0.0), state(0.2, 0.0, 0.0),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.ABORT
    assert result.event == "abort"
    assert "minimum separation" in result.reason
    assert result.leader_cmd == (0.0, 0.0, 0.0)
    assert result.follower_cmd == (0.0, 0.0, 0.0)


def test_stale_state_aborts_after_state_was_available():
    trial = machine(state_timeout=0.1)
    trial.tick(
        0.0, state(1.0, 0.0, 0.0), state(2.0, 0.0, 0.0),
        core.ReadyTimes(), None)
    result = trial.tick(
        0.2, state(1.0, 0.0, 0.0), state(2.0, 0.0, 0.0),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.ABORT
    assert "state timeout" in result.reason


def test_positioning_timeout_aborts():
    trial = machine(positioning_timeout=0.2)
    trial.tick(
        0.0, state(1.0, 0.0, 0.0), state(2.0, 0.0, 0.0),
        core.ReadyTimes(), None)
    result = trial.tick(
        0.21, state(1.0, 0.0, 0.21), state(2.0, 0.0, 0.21),
        core.ReadyTimes(), None)
    assert result.phase is core.Phase.ABORT
    assert "positioning timeout" in result.reason


def test_recording_done_timeout_aborts():
    trial = machine(
        stable_duration=0.01,
        command_handoff_duration=0.01,
        duration=0.01,
        recording_done_timeout=0.1,
    )
    for now in (0.0, 0.02, 0.04, 0.06, 0.07, 0.09, 0.11, 0.13, 0.15):
        trial.tick(
            now, state(0.0, 0.0, now), state(2.0, 0.0, now),
            ready(now), None)
    result = trial.tick(
        0.26, state(0.0, 0.0, 0.26), state(2.0, 0.0, 0.26),
        ready(0.26), None)
    assert result.phase is core.Phase.ABORT
    assert "recording done timeout" in result.reason
