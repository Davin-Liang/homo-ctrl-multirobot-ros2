import numpy as np
from numpy.testing import assert_allclose

from ltv_mpc_sim.config import ModelConfig
from ltv_mpc_sim.dynamics import continuous_rhs, discrete_step
from ltv_mpc_sim.linearization import continuous_jacobians, discrete_jacobians
from ltv_mpc_sim.transforms import rotation


def central_jacobian(function, value, step=1e-6):
    value = np.asarray(value, dtype=float)
    base = np.asarray(function(value))
    result = np.empty((base.size, value.size))
    for column in range(value.size):
        positive, negative = value.copy(), value.copy()
        positive[column] += step
        negative[column] -= step
        result[:, column] = (function(positive) - function(negative)) / (2.0 * step)
    return result


def test_continuous_analytic_jacobians_match_central_difference():
    state = np.array([0.2, -0.3, 1.1, 0.35, -0.22, 0.7])
    command = np.array([-0.1, 0.25, -0.4])
    tau = np.array([0.43, 0.51, 0.37])

    state_jacobian, input_jacobian = continuous_jacobians(state, command, tau)

    assert_allclose(
        state_jacobian,
        central_jacobian(lambda value: continuous_rhs(value, command, tau), state),
        atol=2e-9,
    )
    assert_allclose(
        input_jacobian,
        central_jacobian(lambda value: continuous_rhs(state, value, tau), command),
        atol=2e-9,
    )
    generator = np.array([[0.0, -1.0], [1.0, 0.0]])
    assert_allclose(state_jacobian[:2, 2], rotation(state[2]) @ generator @ state[3:5])


def test_complex_step_discrete_jacobians_match_central_difference():
    model = ModelConfig(
        dt=0.05,
        delay=0.35,
        tau=np.array([0.43, 0.51, 0.37]),
        quadrature_order=5,
    )
    state = np.array([0.2, -0.3, 1.1, 0.35, -0.22, 0.7])
    command = np.array([-0.1, 0.25, -0.4])

    state_jacobian, input_jacobian = discrete_jacobians(state, command, model)

    assert_allclose(
        state_jacobian,
        central_jacobian(
            lambda value: discrete_step(
                value, command, model.dt, model.tau, model.quadrature_order
            ),
            state,
        ),
        atol=2e-9,
    )
    assert_allclose(
        input_jacobian,
        central_jacobian(
            lambda value: discrete_step(
                state, value, model.dt, model.tau, model.quadrature_order
            ),
            command,
        ),
        atol=2e-9,
    )
