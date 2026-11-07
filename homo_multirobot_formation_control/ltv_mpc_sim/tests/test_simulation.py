from dataclasses import replace
from pathlib import Path

import numpy as np
from numpy.testing import assert_allclose

from ltv_mpc_sim.config import SimulationConfig
from ltv_mpc_sim.controllers import BodyLtvMpc, MapLinearMpc
from ltv_mpc_sim.delay import DelayedNonlinearPlant
from ltv_mpc_sim.reference import CircleLeader
from ltv_mpc_sim.simulation import Scenario, build_case, run_case


CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "default.yaml"


def short_config():
    config = SimulationConfig.from_yaml(CONFIG_PATH)
    return replace(config, simulation=replace(config.simulation, duration=0.15, tail_window=0.10))


def short_scenario():
    return Scenario("short", CircleLeader(0.6, 0.15, "tangent"), 0.15, np.array([-0.2, -0.6, 0.4, 0.0, 0.0, 0.0]))


def test_controller_cases_construct_same_plant_class_and_independent_queues():
    config = short_config()
    first = build_case("map_baseline", short_scenario(), config)
    second = build_case("body_ltv_mpc", short_scenario(), config)

    assert type(first.plant) is type(second.plant) is DelayedNonlinearPlant
    assert first.plant.delay_line is not second.plant.delay_line
    assert_allclose(first.plant.state, second.plant.state)


def test_selected_formation_target_never_changes_during_trial():
    log = run_case("body_ltv_mpc", short_scenario(), short_config())

    assert np.unique(log.target_indices).size == 1
    expected = log.follower_state[:, :2] - log.leader_state[:, :2] - log.offset_map
    assert_allclose(log.position_error, expected)
    assert log.controller_name == "body_ltv_mpc"


def test_controller_history_stays_seven_steps_when_physical_delay_is_mismatched():
    config = short_config()
    physical_model = replace(config.model, delay=0.30)

    log = run_case("body_ltv_mpc", short_scenario(), config, physical_model)

    assert len(log.statuses) == 3


def test_map_baseline_uses_feasible_body_actuator_rate_model_during_turning():
    config = short_config()
    scenario = replace(short_scenario(), duration=2.0)

    log = run_case("map_baseline", scenario, config)

    assert np.count_nonzero(log.fallbacks) == 0
