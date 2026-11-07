"""Delay augmentation and condensed linear time-varying prediction."""

import numpy as np


def augment_delay_model(state_matrix, input_matrix, delay_steps):
    """Augment a six-state transition with oldest-to-newest input history."""
    state_matrix = np.asarray(state_matrix, dtype=float)
    input_matrix = np.asarray(input_matrix, dtype=float)
    if state_matrix.shape != (6, 6) or input_matrix.shape != (6, 3):
        raise ValueError("state_matrix and input_matrix must have shapes (6,6) and (6,3)")
    if delay_steps < 0:
        raise ValueError("delay_steps must be non-negative")

    size = 6 + 3 * delay_steps
    augmented_state = np.zeros((size, size))
    augmented_input = np.zeros((size, 3))
    augmented_state[:6, :6] = state_matrix
    if delay_steps == 0:
        augmented_input[:6] = input_matrix
        return augmented_state, augmented_input

    augmented_state[:6, 6:9] = input_matrix
    for index in range(delay_steps - 1):
        augmented_state[
            6 + 3 * index:9 + 3 * index,
            9 + 3 * index:12 + 3 * index,
        ] = np.eye(3)
    augmented_input[-3:, :] = np.eye(3)
    return augmented_state, augmented_input


def condense_ltv(a_sequence, b_sequence, state_rows=6):
    """Return Phi/Gamma for states x[1] through x[N] of an LTV recursion."""
    if not a_sequence or len(a_sequence) != len(b_sequence):
        raise ValueError("A and B sequences must have the same positive length")
    first_a = np.asarray(a_sequence[0], dtype=float)
    first_b = np.asarray(b_sequence[0], dtype=float)
    state_size = first_a.shape[0]
    input_size = first_b.shape[1]
    if first_a.shape != (state_size, state_size) or first_b.shape[0] != state_size:
        raise ValueError("incompatible first A/B matrices")
    if state_rows <= 0 or state_rows > state_size:
        raise ValueError("state_rows must select a positive prefix of the state")

    horizon = len(a_sequence)
    phi = np.zeros((state_rows * horizon, state_size))
    gamma = np.zeros((state_rows * horizon, input_size * horizon))
    transition = np.eye(state_size)
    effects: list[np.ndarray] = []
    for step, (state_matrix, input_matrix) in enumerate(zip(a_sequence, b_sequence)):
        state_matrix = np.asarray(state_matrix, dtype=float)
        input_matrix = np.asarray(input_matrix, dtype=float)
        if state_matrix.shape != (state_size, state_size):
            raise ValueError("all A matrices must share a square shape")
        if input_matrix.shape != (state_size, input_size):
            raise ValueError("all B matrices must share a compatible shape")

        transition = state_matrix @ transition
        effects = [state_matrix @ effect for effect in effects] + [input_matrix]
        row = slice(state_rows * step, state_rows * (step + 1))
        phi[row] = transition[:state_rows]
        for control, effect in enumerate(effects):
            column = slice(input_size * control, input_size * (control + 1))
            gamma[row, column] = effect[:state_rows]
    return phi, gamma
