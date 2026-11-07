import numpy as np
from numpy.testing import assert_allclose

from ltv_mpc_sim.prediction import augment_delay_model, condense_ltv


def stepwise_prediction(a_sequence, b_sequence, initial_state, controls, state_rows):
    state = initial_state.copy()
    predicted = []
    for index, (state_matrix, input_matrix) in enumerate(zip(a_sequence, b_sequence)):
        command = controls[3 * index:3 * (index + 1)]
        state = state_matrix @ state + input_matrix @ command
        predicted.append(state[:state_rows].copy())
    return np.asarray(predicted)


def test_augmented_seven_step_model_has_expected_dimensions_and_shift():
    state_matrix = np.eye(6)
    input_matrix = np.arange(18, dtype=float).reshape(6, 3)

    augmented_state, augmented_input = augment_delay_model(state_matrix, input_matrix, 7)

    assert augmented_state.shape == (27, 27)
    assert augmented_input.shape == (27, 3)
    state = np.r_[np.zeros(6), np.arange(21, dtype=float)]
    command = np.array([30.0, 31.0, 32.0])
    next_state = augmented_state @ state + augmented_input @ command
    assert_allclose(next_state[:6], input_matrix @ state[6:9])
    assert_allclose(next_state[6:-3], state[9:])
    assert_allclose(next_state[-3:], command)


def test_zero_delay_augmented_model_applies_current_command_directly():
    state_matrix = 2.0 * np.eye(6)
    input_matrix = np.ones((6, 3))

    augmented_state, augmented_input = augment_delay_model(state_matrix, input_matrix, 0)

    assert_allclose(augmented_state, state_matrix)
    assert_allclose(augmented_input, input_matrix)


def test_condensed_prediction_matches_stepwise_ltv_recursion():
    rng = np.random.default_rng(7)
    a_sequence = [np.eye(9) + 0.01 * rng.normal(size=(9, 9)) for _ in range(4)]
    b_sequence = [0.02 * rng.normal(size=(9, 3)) for _ in range(4)]
    initial_state = rng.normal(size=9)
    controls = rng.normal(size=12)

    phi, gamma = condense_ltv(a_sequence, b_sequence, state_rows=6)
    expected = stepwise_prediction(a_sequence, b_sequence, initial_state, controls, 6)

    assert_allclose(phi @ initial_state + gamma @ controls, expected.reshape(-1), atol=1e-12)


def test_last_seven_commands_do_not_affect_twenty_step_physical_prediction():
    state_matrix = np.eye(6)
    input_matrix = np.ones((6, 3))
    augmented_state, augmented_input = augment_delay_model(state_matrix, input_matrix, 7)

    _, gamma = condense_ltv(
        [augmented_state] * 20,
        [augmented_input] * 20,
        state_rows=6,
    )

    assert np.linalg.norm(gamma[:, :39]) > 0.0
    assert_allclose(gamma[:, 39:], 0.0)
