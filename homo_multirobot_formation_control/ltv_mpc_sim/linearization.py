"""Continuous analytic and discrete complex-step Jacobians."""

import numpy as np

from .dynamics import discrete_step
from .transforms import rotation


def continuous_jacobians(state, command, tau):
    """Return df/dx and df/du for the continuous nonlinear model."""
    state = np.asarray(state, dtype=float)
    command = np.asarray(command, dtype=float)
    tau = np.asarray(tau, dtype=float)
    if state.shape != (6,) or command.shape != (3,) or tau.shape != (3,):
        raise ValueError("state, command, and tau must have shapes (6,), (3,), and (3,)")
    if np.any(tau <= 0.0):
        raise ValueError("time constants must be positive")

    state_jacobian = np.zeros((6, 6))
    input_jacobian = np.zeros((6, 3))
    generator = np.array([[0.0, -1.0], [1.0, 0.0]])
    state_jacobian[:2, 2] = rotation(state[2]) @ generator @ state[3:5]
    state_jacobian[:2, 3:5] = rotation(state[2])
    state_jacobian[2, 5] = 1.0
    state_jacobian[3:, 3:] = -np.diag(1.0 / tau)
    input_jacobian[3:, :] = np.diag(1.0 / tau)
    return state_jacobian, input_jacobian


def discrete_jacobians(state, command, model):
    """Return Jacobians of the sampled transition using complex-step derivatives."""
    state = np.asarray(state, dtype=float)
    command = np.asarray(command, dtype=float)
    if state.shape != (6,) or command.shape != (3,):
        raise ValueError("state and command must have shapes (6,) and (3,)")

    complex_step = 1e-20
    state_jacobian = np.empty((6, 6))
    input_jacobian = np.empty((6, 3))
    for column in range(6):
        perturbed = state.astype(complex)
        perturbed[column] += 1j * complex_step
        state_jacobian[:, column] = np.imag(
            discrete_step(
                perturbed,
                command,
                model.dt,
                model.tau,
                model.quadrature_order,
            )
        ) / complex_step
    for column in range(3):
        perturbed = command.astype(complex)
        perturbed[column] += 1j * complex_step
        input_jacobian[:, column] = np.imag(
            discrete_step(
                state,
                perturbed,
                model.dt,
                model.tau,
                model.quadrature_order,
            )
        ) / complex_step
    return state_jacobian, input_jacobian
