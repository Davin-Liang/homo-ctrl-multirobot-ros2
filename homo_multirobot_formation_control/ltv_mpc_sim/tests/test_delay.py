import numpy as np
import pytest
from numpy.testing import assert_allclose

from ltv_mpc_sim.config import ModelConfig
from ltv_mpc_sim.delay import DelayLine, DelayedNonlinearPlant


def model_config(delay=0.35):
    return ModelConfig(
        dt=0.05,
        delay=delay,
        tau=np.array([0.43, 0.43, 0.43]),
        quadrature_order=5,
    )


def test_seven_step_command_first_changes_x_k_plus_8():
    plant = DelayedNonlinearPlant(model_config(), np.zeros(6), np.zeros(3))
    command = np.array([0.4, 0.0, 0.0])
    states = [plant.state.copy()]
    applied = []

    for _ in range(8):
        state, segments = plant.step(command)
        states.append(state)
        applied.append(segments)

    for index in range(7):
        assert_allclose(states[index + 1], 0.0)
    assert states[8][3] > 0.0
    assert_allclose(applied[6][0].command, 0.0)
    assert_allclose(applied[7][0].command, command)


def test_fractional_delay_splits_one_sample_at_exact_switch_time():
    line = DelayLine(0.05, 0.375, np.zeros(3))

    for _ in range(8):
        segments = line.interval_segments(np.ones(3))

    assert [segment.duration for segment in segments] == pytest.approx([0.025, 0.025])
    assert_allclose(segments[0].command, np.zeros(3))
    assert_allclose(segments[1].command, np.ones(3))


def test_zero_delay_applies_new_command_in_current_interval():
    line = DelayLine(0.05, 0.0, np.zeros(3))
    command = np.array([0.2, -0.1, 0.3])

    segments = line.interval_segments(command)

    assert len(segments) == 1
    assert segments[0].duration == pytest.approx(0.05)
    assert_allclose(segments[0].command, command)
    assert line.snapshot().shape == (0, 3)


def test_snapshot_is_oldest_to_newest_and_is_a_copy():
    line = DelayLine(0.05, 0.10, np.zeros(3))
    first = np.array([1.0, 2.0, 3.0])
    second = np.array([4.0, 5.0, 6.0])
    line.interval_segments(first)
    line.interval_segments(second)

    snapshot = line.snapshot()

    assert_allclose(snapshot, [first, second])
    snapshot[:] = 0.0
    assert_allclose(line.snapshot(), [first, second])
