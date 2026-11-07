"""Body-frame LTV-MPC and decoupled map-frame linear baseline."""

from dataclasses import dataclass
from time import perf_counter

import numpy as np

from .dynamics import discrete_step
from .linearization import discrete_jacobians
from .prediction import augment_delay_model, condense_ltv
from .qp import OsqpWorkspace, TrackingProblem, TrackingQpBuilder, first_difference
from .transforms import align_angle, body_to_map, map_to_body, rotation


@dataclass(frozen=True)
class NominalTrajectory:
    states: np.ndarray
    histories: np.ndarray
    commands: np.ndarray


@dataclass(frozen=True)
class ControlResult:
    body_command: np.ndarray
    native_command: np.ndarray
    status: str
    acceptable: bool
    fallback: bool
    predicted_states: np.ndarray
    timings: dict[str, float]
    diagnostics: dict[str, object]


def _velocity_selector(horizon):
    selector = np.zeros((3 * horizon, 6 * horizon))
    for index in range(horizon):
        selector[3 * index:3 * (index + 1), 6 * index + 3:6 * (index + 1)] = np.eye(3)
    return selector


def _rate_affine(prediction, nominal_future, current_velocity, dt, transform=None):
    horizon = nominal_future.shape[0]
    selector = _velocity_selector(horizon)
    velocity_map = selector @ prediction
    nominal = nominal_future.reshape(-1)
    if transform is not None:
        velocity_map = transform @ velocity_map
        nominal = transform @ nominal
    difference = first_difference(horizon)
    previous = np.zeros(3 * horizon)
    previous[:3] = current_velocity
    return difference @ velocity_map / dt, (difference @ nominal - previous) / dt


def _history_violation(matrix, offset, limit):
    fixed = np.linalg.norm(matrix, axis=1) < 1e-12
    excess = np.abs(offset) - np.tile(limit, offset.size // 3)
    return bool(np.any(fixed & (excess > 1e-9)))


class BodyLtvMpc:
    def __init__(self, config, horizon=None) -> None:
        self.config = config
        self.horizon = int(horizon or config.mpc.horizon)
        self.builder = TrackingQpBuilder()
        self.workspace = OsqpWorkspace(config.mpc.osqp)
        self.previous_sequence = None
        self.last_delta = np.zeros(3 * self.horizon)

    def reset(self, previous_body=None):
        self.previous_sequence = None
        self.last_delta = np.zeros(3 * self.horizon)

    def build_nominal(self, state, body_history, reference):
        state = np.asarray(state, dtype=float)
        history = np.asarray(body_history, dtype=float).reshape(-1, 3)
        if history.shape[0] != self.config.model.delay_steps:
            raise ValueError("body history length must equal nominal delay steps")
        if self.previous_sequence is None:
            commands = reference.body_commands[: self.horizon].copy()
        else:
            commands = np.vstack((self.previous_sequence[1:], reference.body_commands[self.horizon - 1]))
        states = np.empty((self.horizon + 1, 6))
        histories = np.empty((self.horizon + 1, history.shape[0], 3))
        states[0], histories[0] = state, history
        for index in range(self.horizon):
            applied = histories[index, 0] if history.shape[0] else commands[index]
            states[index + 1] = discrete_step(
                states[index], applied, self.config.model.dt, self.config.model.tau,
                self.config.model.quadrature_order,
            )
            if history.shape[0]:
                histories[index + 1] = np.vstack((histories[index, 1:], commands[index]))
        return NominalTrajectory(states, histories, commands)

    def solve(self, state, body_history, reference, previous_body):
        total_started = perf_counter()
        nominal_started = perf_counter()
        nominal = self.build_nominal(state, body_history, reference)
        a_sequence, b_sequence = [], []
        for index in range(self.horizon):
            applied = nominal.histories[index, 0]
            ad, bd = discrete_jacobians(nominal.states[index], applied, self.config.model)
            az, bz = augment_delay_model(ad, bd, self.config.model.delay_steps)
            a_sequence.append(az)
            b_sequence.append(bz)
        _, prediction = condense_ltv(a_sequence, b_sequence, state_rows=6)
        nominal_seconds = perf_counter() - nominal_started

        reference_states = reference.states[1:self.horizon + 1].copy()
        for index in range(self.horizon):
            reference_states[index, 2] = align_angle(reference_states[index, 2], nominal.states[index + 1, 2])
        rate_matrix, rate_offset = _rate_affine(
            prediction, nominal.states[1:, 3:], nominal.states[0, 3:], self.config.model.dt
        )
        history_bad = (
            _history_violation(
                rate_matrix, rate_offset, self.config.constraints.actual_velocity_rate
            )
            if self.config.constraints.enforce_actual_velocity_rate
            else False
        )
        problem = TrackingProblem(
            prediction,
            nominal.states[1:],
            reference_states,
            nominal.commands,
            np.eye(3 * self.horizon),
            reference.body_commands[:self.horizon],
            np.asarray(previous_body),
            rate_matrix,
            rate_offset,
            self.config.model.dt,
            self.config.mpc.q,
            self.config.mpc.q_terminal,
            self.config.mpc.r,
            self.config.mpc.r_delta,
            self.config.constraints,
        )
        qp = self.builder.build(problem)
        solution = self.workspace.solve(qp, self.last_delta)
        if solution.acceptable:
            delta = solution.x.reshape(self.horizon, 3)
            sequence = nominal.commands + delta
            self.previous_sequence = sequence.copy()
            self.last_delta = solution.x.copy()
            command = sequence[0].copy()
            predicted = nominal.states[1:] + (prediction @ solution.x).reshape(self.horizon, 6)
            fallback = False
        else:
            command = np.asarray(previous_body, dtype=float).copy()
            predicted = np.full((self.horizon, 6), np.nan)
            fallback = True
        timings = {
            "nominal_linearization_s": nominal_seconds,
            "qp_build_s": qp.build_seconds,
            "osqp_update_s": solution.update_seconds,
            "solve_s": solution.solve_seconds,
            "total_s": perf_counter() - total_started,
        }
        diagnostics = {
            "history_unavoidable_violation": history_bad,
            "iterations": solution.iterations,
            "max_primal_violation": solution.max_primal_violation,
        }
        return ControlResult(command, command.copy(), solution.status, solution.acceptable,
                             fallback, predicted, timings, diagnostics)


def _map_zoh(model):
    decay = np.exp(-model.dt / model.tau)
    integral = model.tau * (1.0 - decay)
    ad = np.block([[np.eye(3), np.diag(integral)],
                   [np.zeros((3, 3)), np.diag(decay)]])
    bd = np.vstack((np.diag(model.dt - integral), np.diag(1.0 - decay)))
    return ad, bd


def _map_state(body_state):
    state = np.asarray(body_state, dtype=float)
    return np.r_[state[:3], body_to_map(state[2], state[3:5]), state[5]]


def _map_reference(reference):
    result = reference.states.copy()
    for row in result:
        row[3:5] = body_to_map(row[2], row[3:5])
    return result


def _block_body_transform(headings):
    size = 3 * len(headings)
    transform = np.zeros((size, size))
    for index, heading in enumerate(headings):
        block = np.eye(3)
        block[:2, :2] = rotation(heading).T
        transform[3 * index:3 * (index + 1), 3 * index:3 * (index + 1)] = block
    return transform


def _body_actuator_rate_affine(current_velocity, body_history, command_transform,
                               nominal_native, model, horizon):
    """Exact delayed first-order body-velocity constraint model for the baseline."""
    delay_steps = len(body_history)
    size = 3 + 3 * delay_steps
    decay = np.diag(np.exp(-model.dt / model.tau))
    gain = np.eye(3) - decay
    state_matrix = np.zeros((size, size))
    body_input = np.zeros((size, 3))
    state_matrix[:3, :3] = decay
    if delay_steps:
        state_matrix[:3, 3:6] = gain
        for index in range(delay_steps - 1):
            state_matrix[3 + 3 * index:6 + 3 * index,
                         6 + 3 * index:9 + 3 * index] = np.eye(3)
        body_input[-3:] = np.eye(3)
    else:
        body_input[:3] = gain
    augmented = np.r_[current_velocity, np.asarray(body_history).reshape(-1)]
    nominal_future = []
    input_sequence = []
    nominal_flat = nominal_native.reshape(-1)
    for index in range(horizon):
        block = command_transform[3 * index:3 * (index + 1),
                                  3 * index:3 * (index + 1)]
        native = nominal_flat[3 * index:3 * (index + 1)]
        augmented = state_matrix @ augmented + body_input @ (block @ native)
        nominal_future.append(augmented[:3].copy())
        input_sequence.append(body_input @ block)
    _, prediction = condense_ltv([state_matrix] * horizon, input_sequence, state_rows=3)
    difference = first_difference(horizon)
    previous = np.zeros(3 * horizon)
    previous[:3] = current_velocity
    offset = (difference @ np.asarray(nominal_future).reshape(-1) - previous) / model.dt
    return difference @ prediction / model.dt, offset


class MapLinearMpc:
    def __init__(self, config, horizon=None) -> None:
        self.config = config
        self.horizon = int(horizon or config.mpc.horizon)
        self.builder = TrackingQpBuilder()
        self.workspace = OsqpWorkspace(config.mpc.osqp)
        self.previous_sequence = None
        self.last_delta = np.zeros(3 * self.horizon)

    def reset(self, previous_body=None):
        self.previous_sequence = None
        self.last_delta = np.zeros(3 * self.horizon)

    def solve(self, state, body_history, publication_yaws, reference, previous_body):
        total_started = perf_counter()
        state = np.asarray(state, dtype=float)
        map_state = _map_state(state)
        history_body = np.asarray(body_history, dtype=float).reshape(-1, 3)
        yaws = np.asarray(publication_yaws, dtype=float)
        history_map = history_body.copy()
        for index in range(len(history_map)):
            history_map[index, :2] = body_to_map(yaws[index], history_body[index, :2])
        reference_map = _map_reference(reference)
        reference_native = np.empty((self.horizon, 3))
        for index in range(self.horizon):
            reference_native[index, :2] = body_to_map(
                reference.states[index, 2], reference.body_commands[index, :2]
            )
            reference_native[index, 2] = reference.body_commands[index, 2]
        if self.previous_sequence is None:
            commands = reference_native.copy()
        else:
            commands = np.vstack((self.previous_sequence[1:], reference_native[-1]))

        ad, bd = _map_zoh(self.config.model)
        az, bz = augment_delay_model(ad, bd, self.config.model.delay_steps)
        _, prediction = condense_ltv([az] * self.horizon, [bz] * self.horizon, 6)
        nominal_states = np.empty((self.horizon + 1, 6))
        nominal_histories = np.empty((self.horizon + 1, len(history_map), 3))
        nominal_states[0], nominal_histories[0] = map_state, history_map
        for index in range(self.horizon):
            applied = nominal_histories[index, 0]
            nominal_states[index + 1] = ad @ nominal_states[index] + bd @ applied
            nominal_histories[index + 1] = np.vstack((nominal_histories[index, 1:], commands[index]))

        publish_headings = nominal_states[:-1, 2]
        command_transform = _block_body_transform(publish_headings)
        rate_matrix, rate_offset = _body_actuator_rate_affine(
            state[3:], history_body, command_transform, commands,
            self.config.model, self.horizon,
        )
        history_bad = (
            _history_violation(
                rate_matrix, rate_offset, self.config.constraints.actual_velocity_rate
            )
            if self.config.constraints.enforce_actual_velocity_rate
            else False
        )
        problem = TrackingProblem(
            prediction,
            nominal_states[1:],
            reference_map[1:self.horizon + 1],
            commands,
            command_transform,
            reference.body_commands[:self.horizon],
            np.asarray(previous_body),
            rate_matrix,
            rate_offset,
            self.config.model.dt,
            self.config.mpc.q,
            self.config.mpc.q_terminal,
            self.config.mpc.r,
            self.config.mpc.r_delta,
            self.config.constraints,
        )
        qp = self.builder.build(problem)
        solution = self.workspace.solve(qp, self.last_delta)
        if solution.acceptable:
            native_sequence = commands + solution.x.reshape(self.horizon, 3)
            self.previous_sequence = native_sequence.copy()
            self.last_delta = solution.x.copy()
            native = native_sequence[0].copy()
            body = command_transform[:3, :3] @ native
            predicted = nominal_states[1:] + (prediction @ solution.x).reshape(self.horizon, 6)
            fallback = False
        else:
            body = np.asarray(previous_body, dtype=float).copy()
            native = np.r_[body_to_map(state[2], body[:2]), body[2]]
            predicted = np.full((self.horizon, 6), np.nan)
            fallback = True
        timings = {
            "nominal_linearization_s": 0.0,
            "qp_build_s": qp.build_seconds,
            "osqp_update_s": solution.update_seconds,
            "solve_s": solution.solve_seconds,
            "total_s": perf_counter() - total_started,
        }
        diagnostics = {
            "history_unavoidable_violation": history_bad,
            "baseline_velocity_rate_approximation": False,
            "iterations": solution.iterations,
            "max_primal_violation": solution.max_primal_violation,
        }
        return ControlResult(body, native, solution.status, solution.acceptable,
                             fallback, predicted, timings, diagnostics)
