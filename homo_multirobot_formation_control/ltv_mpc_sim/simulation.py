"""Fair closed-loop simulation on one nonlinear delayed plant model."""

from dataclasses import dataclass

import numpy as np

from .controllers import BodyLtvMpc, MapLinearMpc
from .delay import DelayedNonlinearPlant
from .reference import FormationSelection, build_reference_horizon, select_fixed_offset
from .transforms import body_to_map, wrap_to_pi


@dataclass(frozen=True)
class Scenario:
    name: str
    leader: object
    duration: float
    initial_follower_state: np.ndarray
    initial_command: np.ndarray | None = None


@dataclass
class SimulationCase:
    controller_name: str
    controller: object
    plant: DelayedNonlinearPlant
    scenario: Scenario
    controller_history: np.ndarray
    publication_yaws: np.ndarray


@dataclass
class SimulationLog:
    scenario: str
    controller_name: str
    time: np.ndarray
    leader_state: np.ndarray
    leader_map_velocity: np.ndarray
    follower_state: np.ndarray
    follower_map_velocity: np.ndarray
    position_error: np.ndarray
    yaw_error: np.ndarray
    offset_map: np.ndarray
    target_indices: np.ndarray
    initial_body_command: np.ndarray
    sent_body: np.ndarray
    applied_body: np.ndarray
    statuses: list[str]
    fallbacks: np.ndarray
    timings: dict[str, np.ndarray]
    iterations: np.ndarray
    command_abs: np.ndarray
    command_rate: np.ndarray
    actual_velocity_rate_limit: np.ndarray
    dt: float


def build_case(controller_name, scenario, config, plant_override=None):
    model = plant_override or config.model
    initial_command = (np.zeros(3) if scenario.initial_command is None
                       else np.asarray(scenario.initial_command, dtype=float))
    plant = DelayedNonlinearPlant(model, scenario.initial_follower_state, initial_command)
    if controller_name == "body_ltv_mpc":
        controller = BodyLtvMpc(config)
    elif controller_name == "map_baseline":
        controller = MapLinearMpc(config)
    else:
        raise ValueError(f"unknown controller {controller_name}")
    yaws = np.full(config.model.delay_steps, scenario.initial_follower_state[2])
    history = np.tile(initial_command, (config.model.delay_steps, 1))
    return SimulationCase(controller_name, controller, plant, scenario, history, yaws)


def run_case(controller_name, scenario, config, plant_override=None):
    case = build_case(controller_name, scenario, config, plant_override)
    steps = int(round(scenario.duration / config.model.dt))
    leader_initial = scenario.leader.sample(0.0)
    selection = (
        FormationSelection(-1, config.formation.fixed_offset.copy())
        if config.formation.fixed_offset is not None
        else select_fixed_offset(
            leader_initial.state[:2], scenario.initial_follower_state[:2],
            config.formation.point_count, config.formation.radius,
        )
    )
    previous = (np.zeros(3) if scenario.initial_command is None
                else np.asarray(scenario.initial_command, dtype=float).copy())
    initial_body_command = previous.copy()
    times = [0.0]
    leader_states = [leader_initial.state]
    leader_velocities = [leader_initial.map_velocity]
    follower_states = [case.plant.state.copy()]
    follower_velocities = [body_to_map(case.plant.state[2], case.plant.state[3:5])]
    position_errors = [case.plant.state[:2] - leader_initial.state[:2] - selection.offset]
    yaw_errors = [wrap_to_pi(case.plant.state[2] - leader_initial.state[2])]
    sent, applied, statuses, fallbacks, iterations = [], [], [], [], []
    timing_keys = ("nominal_linearization_s", "qp_build_s", "osqp_update_s", "solve_s", "total_s")
    timings = {key: [] for key in timing_keys}

    for step in range(steps):
        time = step * config.model.dt
        reference = build_reference_horizon(
            scenario.leader, selection.offset, time, config.mpc.horizon,
            config.model, config.constraints, previous,
        )
        history = case.controller_history.copy()
        publication_heading = case.plant.state[2]
        if controller_name == "map_baseline":
            result = case.controller.solve(
                case.plant.state, history, case.publication_yaws, reference, previous
            )
        else:
            result = case.controller.solve(case.plant.state, history, reference, previous)
        next_state, segments = case.plant.step(result.body_command)
        if len(case.controller_history):
            case.controller_history = np.vstack((case.controller_history[1:], result.body_command))
        if len(case.publication_yaws):
            case.publication_yaws = np.r_[case.publication_yaws[1:], publication_heading]
        weighted = sum(segment.duration * segment.command for segment in segments) / config.model.dt
        previous = result.body_command.copy()
        next_time = (step + 1) * config.model.dt
        leader_sample = scenario.leader.sample(next_time)
        times.append(next_time)
        leader_states.append(leader_sample.state)
        leader_velocities.append(leader_sample.map_velocity)
        follower_states.append(next_state)
        follower_velocities.append(body_to_map(next_state[2], next_state[3:5]))
        position_errors.append(next_state[:2] - leader_sample.state[:2] - selection.offset)
        yaw_errors.append(wrap_to_pi(next_state[2] - leader_sample.state[2]))
        sent.append(result.body_command)
        applied.append(weighted)
        statuses.append(result.status)
        fallbacks.append(result.fallback)
        iterations.append(result.diagnostics["iterations"])
        for key in timing_keys:
            timings[key].append(result.timings[key])

    return SimulationLog(
        scenario.name, controller_name, np.asarray(times), np.asarray(leader_states),
        np.asarray(leader_velocities), np.asarray(follower_states),
        np.asarray(follower_velocities), np.asarray(position_errors), np.asarray(yaw_errors),
        selection.offset, np.full(steps + 1, selection.index), initial_body_command,
        np.asarray(sent),
        np.asarray(applied), statuses, np.asarray(fallbacks, dtype=bool),
        {key: np.asarray(value) for key, value in timings.items()}, np.asarray(iterations),
        config.constraints.command_abs, config.constraints.command_rate,
        config.constraints.actual_velocity_rate, config.model.dt,
    )
