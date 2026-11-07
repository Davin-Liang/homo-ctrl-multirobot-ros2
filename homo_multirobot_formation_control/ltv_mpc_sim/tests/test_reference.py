import numpy as np
import pytest
from numpy.testing import assert_allclose

from ltv_mpc_sim.config import BoundsConfig, ModelConfig
from ltv_mpc_sim.reference import (
    CircleLeader,
    build_reference_horizon,
    select_fixed_offset,
)
from ltv_mpc_sim.transforms import wrap_to_pi


def model_config():
    return ModelConfig(0.05, 0.35, np.array([0.43] * 3), 5)


def bounds_config():
    return BoundsConfig(
        np.array([0.45, 0.45, 0.8]),
        np.array([2.0, 2.0, 2.0]),
        np.array([0.6, 0.6, 1.0]),
    )


def test_circle_leader_has_requested_radius_and_speed():
    sample = CircleLeader(0.6, 0.25, "fixed").sample(1.7)

    assert np.linalg.norm(sample.state[:2]) == pytest.approx(0.6)
    assert np.linalg.norm(sample.map_velocity) == pytest.approx(0.25)
    assert sample.state[2] == pytest.approx(0.0)


def test_tangent_heading_matches_velocity_direction():
    sample = CircleLeader(0.6, 0.25, "tangent").sample(2.3)

    velocity_heading = np.arctan2(sample.map_velocity[1], sample.map_velocity[0])
    assert wrap_to_pi(sample.state[2] - velocity_heading) == pytest.approx(0.0)
    assert_allclose(sample.state[3:5], [0.25, 0.0], atol=1e-14)


def test_formation_offset_is_selected_once_from_initial_positions():
    selection = select_fixed_offset(np.zeros(2), np.array([-0.8, 0.1]), 4, 1.0)

    assert selection.index == 2
    assert_allclose(selection.offset, [-1.0, 0.0])


def test_feedforward_compensates_delay_and_first_order_response():
    leader = CircleLeader(0.6, 0.25, "fixed")
    model = model_config()

    reference = build_reference_horizon(
        leader, np.array([-1.0, 0.0]), 0.0, 20, model, bounds_config(), np.zeros(3)
    )

    desired_time = model.delay
    expected = (
        leader.follower_body_velocity(desired_time)
        + model.tau * leader.follower_body_velocity_derivative(desired_time)
    )
    assert reference.states.shape == (21, 6)
    assert reference.body_commands.shape == (20, 3)
    assert_allclose(reference.body_commands[0], expected)


def test_reference_reports_infeasible_feedforward_without_clipping_it():
    reference = build_reference_horizon(
        CircleLeader(0.6, 0.8, "fixed"),
        np.array([-1.0, 0.0]),
        0.0,
        20,
        model_config(),
        bounds_config(),
        np.zeros(3),
    )

    assert not np.all(reference.feasible)
    assert np.max(np.abs(reference.body_commands[:, :2])) > 0.45
