import pytest
import numpy as np

from ltv_mpc_sim.config import SimulationConfig
from ltv_mpc_sim.reference import CircleLeader


def test_default_config_uses_seven_delay_steps(default_config_path):
    config = SimulationConfig.from_yaml(default_config_path)

    assert config.model.dt == pytest.approx(0.05)
    assert config.model.delay == pytest.approx(0.35)
    assert config.model.delay_steps == 7
    assert config.mpc.horizon == 20


def test_nominal_delay_must_be_an_integer_number_of_samples(default_config_path):
    config = SimulationConfig.from_yaml(default_config_path)

    with pytest.raises(ValueError, match="integer sample count"):
        type(config.model)(
            dt=config.model.dt,
            delay=0.375,
            tau=config.model.tau,
            quadrature_order=config.model.quadrature_order,
        ).delay_steps


def test_all_config_arrays_have_required_shapes(default_config_path):
    config = SimulationConfig.from_yaml(default_config_path)

    assert config.model.tau.shape == (3,)
    assert config.mpc.q.shape == (6,)
    assert config.mpc.q_terminal.shape == (6,)
    assert config.mpc.r.shape == (3,)
    assert config.mpc.r_delta.shape == (3,)
    assert config.constraints.command_abs.shape == (3,)
    assert config.constraints.command_rate.shape == (3,)
    assert config.constraints.actual_velocity_rate.shape == (3,)


def test_default_core_scenario_starts_ten_meters_apart_and_runs_sixty_seconds(
    default_config_path,
):
    config = SimulationConfig.from_yaml(default_config_path)
    leader = CircleLeader(
        config.leader.circle_radius, config.leader.linear_speed, "fixed"
    ).sample(0.0)

    separation = np.linalg.norm(
        config.simulation.initial_follower_state[:2] - leader.state[:2]
    )

    assert separation == pytest.approx(10.0)
    assert config.simulation.duration == pytest.approx(60.0)
    assert config.formation.radius == pytest.approx(1.0)
