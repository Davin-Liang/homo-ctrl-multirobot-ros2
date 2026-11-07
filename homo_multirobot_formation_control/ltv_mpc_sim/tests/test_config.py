import pytest
import numpy as np

from ltv_mpc_sim.config import SimulationConfig
from ltv_mpc_sim.reference import CircleLeader


def test_default_config_keeps_measured_seven_step_delay(default_config_path):
    config = SimulationConfig.from_yaml(default_config_path)

    assert config.model.dt == pytest.approx(0.05)
    assert config.model.delay == pytest.approx(0.35)
    assert config.model.delay_steps == 7
    assert config.mpc.horizon == 20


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


def test_default_core_scenario_matches_artstein_fixed_yaw_conditions(
    default_config_path,
):
    config = SimulationConfig.from_yaml(default_config_path)
    leader = CircleLeader(
        config.leader.circle_radius, config.leader.linear_speed, "fixed"
    ).sample(0.0)

    separation = np.linalg.norm(
        config.simulation.initial_follower_state[:2] - leader.state[:2]
    )

    assert leader.state[:2] == pytest.approx([2.0, 0.0])
    assert config.simulation.initial_follower_state == pytest.approx(
        [3.8, -0.5, -0.5, 0.0, 0.0, 0.0]
    )
    assert separation == pytest.approx(np.hypot(1.8, -0.5))
    assert config.simulation.duration == pytest.approx(60.0)
    assert config.formation.radius == pytest.approx(1.0)
    assert config.formation.fixed_offset == pytest.approx([-1.0, 0.0])
    assert config.leader.linear_speed == pytest.approx(0.45)
    assert config.constraints.command_abs == pytest.approx([1.0, 1.0, 0.8])
    assert not config.constraints.enforce_command_rate
    assert not config.constraints.enforce_actual_velocity_rate
