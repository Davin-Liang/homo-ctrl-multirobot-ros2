import numpy as np
import pytest
from numpy.testing import assert_allclose
from scipy.integrate import solve_ivp

from ltv_mpc_sim.dynamics import continuous_rhs, discrete_step


def solve_ivp_reference(state, command, dt, tau):
    solution = solve_ivp(
        lambda _, value: continuous_rhs(value, command, tau),
        (0.0, dt),
        state,
        method="DOP853",
        rtol=1e-12,
        atol=1e-14,
    )
    assert solution.success
    return solution.y[:, -1]


def test_nonzero_heading_rotates_body_x_velocity_into_map_y():
    state = np.array([0.0, 0.0, np.pi / 2.0, 0.4, 0.0, 0.0])

    derivative = continuous_rhs(state, np.array([0.4, 0.0, 0.0]), np.ones(3))

    assert derivative[0] == pytest.approx(0.0, abs=1e-14)
    assert derivative[1] == pytest.approx(0.4)


def test_discrete_velocity_and_heading_match_analytic_first_order_solution():
    state = np.array([0.0, 0.0, 0.2, 0.3, -0.1, 0.4])
    command = np.array([-0.2, 0.2, -0.1])
    dt = 0.05
    tau = np.array([0.43, 0.43, 0.43])

    result = discrete_step(state, command, dt, tau)

    decay = np.exp(-dt / tau)
    assert_allclose(result[3:], command + decay * (state[3:] - command), atol=1e-14)
    expected_theta = (
        state[2]
        + command[2] * dt
        + tau[2] * (state[5] - command[2]) * (1.0 - decay[2])
    )
    assert result[2] == pytest.approx(expected_theta)


@pytest.mark.parametrize(
    "state,command",
    [
        (np.array([0.2, -0.3, 0.0, 0.35, 0.0, 0.0]), np.array([0.1, 0.0, 0.0])),
        (np.array([0.2, -0.3, 1.1, 0.0, 0.0, 0.7]), np.array([0.0, 0.0, -0.4])),
        (np.array([0.2, -0.3, 1.1, 0.35, 0.0, 0.7]), np.array([-0.1, 0.0, -0.4])),
        (np.array([0.2, -0.3, 1.1, 0.35, -0.22, 0.7]), np.array([-0.1, 0.25, -0.4])),
    ],
)
def test_discrete_position_matches_high_accuracy_solve_ivp(state, command):
    tau = np.array([0.43, 0.51, 0.37])

    actual = discrete_step(state, command, 0.05, tau, quadrature_order=5)
    expected = solve_ivp_reference(state, command, 0.05, tau)

    assert_allclose(actual, expected, rtol=0.0, atol=2e-11)


def test_discrete_step_keeps_continuous_unwrapped_heading():
    state = np.array([0.0, 0.0, np.pi - 0.01, 0.0, 0.0, 1.0])

    result = discrete_step(state, np.array([0.0, 0.0, 1.0]), 0.05, np.ones(3))

    assert result[2] > np.pi
