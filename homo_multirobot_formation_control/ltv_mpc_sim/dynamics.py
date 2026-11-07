"""Nonlinear body-frame kinematics and sampled transition."""

import numpy as np

from .transforms import body_to_map


def _state_input_tau(state, command, tau):
    state = np.asarray(state)
    command = np.asarray(command)
    tau = np.asarray(tau)
    if state.shape != (6,) or command.shape != (3,) or tau.shape != (3,):
        raise ValueError("state, command, and tau must have shapes (6,), (3,), and (3,)")
    if np.any(np.real(tau) <= 0.0):
        raise ValueError("time constants must be positive")
    return state, command, tau


def continuous_rhs(state, command, tau):
    """Evaluate the nonlinear continuous model for one delayed body command."""
    state, command, tau = _state_input_tau(state, command, tau)
    derivative = np.empty(6, dtype=np.result_type(state, command, tau))
    derivative[:2] = body_to_map(state[2], state[3:5])
    derivative[2] = state[5]
    derivative[3:] = (command - state[3:]) / tau
    return derivative


def discrete_step(state, command, dt, tau, quadrature_order=5):
    """Advance one ZOH interval with analytic actuator/yaw and pose quadrature."""
    state, command, tau = _state_input_tau(state, command, tau)
    if dt <= 0.0 or quadrature_order < 2:
        raise ValueError("dt must be positive and quadrature_order at least two")

    nodes, weights = np.polynomial.legendre.leggauss(quadrature_order)
    samples = 0.5 * dt * (nodes + 1.0)
    dtype = np.result_type(state, command, tau)
    position_integral = np.zeros(2, dtype=dtype)
    for sample, weight in zip(samples, weights):
        decay = np.exp(-sample / tau)
        velocity = command + decay * (state[3:] - command)
        heading = (
            state[2]
            + command[2] * sample
            + tau[2] * (state[5] - command[2]) * (1.0 - decay[2])
        )
        position_integral += weight * body_to_map(heading, velocity[:2])

    final_decay = np.exp(-dt / tau)
    result = np.empty(6, dtype=dtype)
    result[:2] = state[:2] + 0.5 * dt * position_integral
    result[2] = (
        state[2]
        + command[2] * dt
        + tau[2] * (state[5] - command[2]) * (1.0 - final_decay[2])
    )
    result[3:] = command + final_decay * (state[3:] - command)
    return result
