from dataclasses import replace
from pathlib import Path

import numpy as np
from numpy.testing import assert_allclose

from ltv_mpc_sim.config import BoundsConfig, SimulationConfig
from ltv_mpc_sim.controllers import BodyLtvMpc, MapLinearMpc
from ltv_mpc_sim.dynamics import discrete_step
from ltv_mpc_sim.reference import ReferenceHorizon
from ltv_mpc_sim.transforms import map_to_body


CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "default.yaml"


def config_with_bounds(actual_rate=None):
    config = SimulationConfig.from_yaml(CONFIG_PATH)
    if actual_rate is None:
        return config
    bounds = BoundsConfig(
        config.constraints.command_abs,
        config.constraints.command_rate,
        np.asarray(actual_rate),
    )
    return replace(config, constraints=bounds)


def zero_reference(horizon=20):
    return ReferenceHorizon(
        states=np.zeros((horizon + 1, 6)),
        body_commands=np.zeros((horizon, 3)),
        feasible=np.ones((horizon, 3), dtype=bool),
    )


def test_ltv_nominal_rollout_starts_from_measured_augmented_state():
    config = config_with_bounds()
    controller = BodyLtvMpc(config)
    state = np.array([0.2, -0.1, 0.4, 0.1, -0.05, 0.2])
    history = np.tile([0.03, -0.02, 0.01], (7, 1))

    nominal = controller.build_nominal(state, history, zero_reference())

    assert_allclose(nominal.states[0], state)
    assert_allclose(nominal.histories[0], history)
    assert_allclose(
        nominal.states[1],
        discrete_step(state, history[0], config.model.dt, config.model.tau),
    )


def test_ltv_zero_equilibrium_returns_zero_without_fallback():
    controller = BodyLtvMpc(config_with_bounds())

    result = controller.solve(np.zeros(6), np.zeros((7, 3)), zero_reference(), np.zeros(3))

    assert result.acceptable
    assert not result.fallback
    assert_allclose(result.body_command, 0.0, atol=2e-6)


def test_map_baseline_outputs_body_command_using_current_heading():
    controller = MapLinearMpc(config_with_bounds())
    state = np.array([0.0, 0.0, np.pi / 2.0, 0.0, 0.0, 0.0])
    reference = zero_reference()
    reference.states[:, 0] = np.linspace(0.0, 0.5, 21)

    result = controller.solve(
        state,
        np.zeros((7, 3)),
        np.full(7, state[2]),
        reference,
        np.zeros(3),
    )

    assert result.acceptable
    assert_allclose(result.body_command[:2], map_to_body(state[2], result.native_command[:2]), atol=2e-6)


def test_both_controllers_obey_identical_body_command_bounds():
    config = config_with_bounds()
    reference = zero_reference()
    reference.states[:, :2] = 10.0
    state = np.zeros(6)
    for controller in (BodyLtvMpc(config), MapLinearMpc(config)):
        if isinstance(controller, MapLinearMpc):
            result = controller.solve(state, np.zeros((7, 3)), np.zeros(7), reference, np.zeros(3))
        else:
            result = controller.solve(state, np.zeros((7, 3)), reference, np.zeros(3))
        assert result.acceptable
        assert np.all(np.abs(result.body_command) <= config.constraints.command_abs + 2e-5)


def test_infeasible_history_repeats_previous_command_and_reports_reason():
    controller = BodyLtvMpc(config_with_bounds([0.01, 0.01, 0.01]))
    previous = np.array([0.1, -0.1, 0.2])
    history = np.tile([0.45, -0.45, 0.8], (7, 1))

    result = controller.solve(np.zeros(6), history, zero_reference(), previous)

    assert result.fallback
    assert result.diagnostics["history_unavoidable_violation"]
    assert_allclose(result.body_command, previous)
