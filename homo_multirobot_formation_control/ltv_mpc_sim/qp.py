"""Condensed tracking QP construction and direct OSQP workspace."""

from dataclasses import dataclass
from time import perf_counter

import numpy as np
import osqp
from scipy import sparse


def first_difference(horizon: int, channels: int = 3) -> np.ndarray:
    if horizon <= 0 or channels <= 0:
        raise ValueError("horizon and channels must be positive")
    matrix = np.zeros((horizon * channels, horizon * channels))
    for index in range(horizon):
        row = slice(index * channels, (index + 1) * channels)
        matrix[row, row] = np.eye(channels)
        if index:
            previous = slice((index - 1) * channels, index * channels)
            matrix[row, previous] = -np.eye(channels)
    return matrix


@dataclass
class TrackingProblem:
    state_prediction: np.ndarray
    nominal_states: np.ndarray
    reference_states: np.ndarray
    nominal_native: np.ndarray
    native_to_body: np.ndarray
    reference_body: np.ndarray
    previous_body: np.ndarray
    velocity_rate_matrix: np.ndarray
    velocity_rate_offset: np.ndarray
    dt: float
    q: np.ndarray
    q_terminal: np.ndarray
    r: np.ndarray
    r_delta: np.ndarray
    bounds: object


@dataclass(frozen=True)
class QpData:
    p: np.ndarray
    q: np.ndarray
    a: np.ndarray
    l: np.ndarray
    u: np.ndarray
    slices: dict[str, slice]
    build_seconds: float


@dataclass(frozen=True)
class QpSolution:
    x: np.ndarray
    status: str
    acceptable: bool
    iterations: int
    objective: float
    primal_residual: float
    dual_residual: float
    update_seconds: float
    solve_seconds: float
    max_primal_violation: float


class TrackingQpBuilder:
    """Build an absolute-constraint QP in native-command deviation variables."""

    def build(self, problem: TrackingProblem) -> QpData:
        started = perf_counter()
        horizon = problem.nominal_native.shape[0]
        variables = 3 * horizon
        if problem.nominal_native.shape != (horizon, 3):
            raise ValueError("nominal_native must have shape (N,3)")
        if problem.state_prediction.shape != (6 * horizon, variables):
            raise ValueError("state_prediction must have shape (6N,3N)")

        qbar = np.diag(np.tile(problem.q, horizon))
        qbar[-6:, -6:] = np.diag(problem.q_terminal)
        rbar = np.diag(np.tile(problem.r, horizon))
        rdbar = np.diag(np.tile(problem.r_delta, horizon))
        transform = np.asarray(problem.native_to_body, dtype=float)
        difference = first_difference(horizon)
        nominal_native = problem.nominal_native.reshape(-1)
        nominal_body = transform @ nominal_native
        previous_vector = np.zeros(variables)
        previous_vector[:3] = problem.previous_body

        state_error = problem.nominal_states.reshape(-1) - problem.reference_states.reshape(-1)
        input_error = nominal_body - problem.reference_body.reshape(-1)
        slew_offset = difference @ nominal_body - previous_vector
        state_map = problem.state_prediction
        slew_map = difference @ transform
        hessian = 2.0 * (
            state_map.T @ qbar @ state_map
            + transform.T @ rbar @ transform
            + slew_map.T @ rdbar @ slew_map
        )
        linear = 2.0 * (
            state_map.T @ qbar @ state_error
            + transform.T @ rbar @ input_error
            + slew_map.T @ rdbar @ slew_offset
        )
        hessian = 0.5 * (hessian + hessian.T)

        command_limit = np.tile(problem.bounds.command_abs, horizon)
        delta_limit = np.tile(problem.bounds.command_rate * problem.dt, horizon)
        if not problem.bounds.enforce_command_rate:
            delta_limit[:] = np.inf
        velocity_limit = np.tile(problem.bounds.actual_velocity_rate, horizon)
        if not problem.bounds.enforce_actual_velocity_rate:
            velocity_limit[:] = np.inf
        matrices = [transform, slew_map, problem.velocity_rate_matrix]
        lowers = [
            -command_limit - nominal_body,
            -delta_limit - slew_offset,
            -velocity_limit - problem.velocity_rate_offset,
        ]
        uppers = [
            command_limit - nominal_body,
            delta_limit - slew_offset,
            velocity_limit - problem.velocity_rate_offset,
        ]
        constraint = np.vstack(matrices)
        lower, upper = np.concatenate(lowers), np.concatenate(uppers)
        slices = {
            "command": slice(0, variables),
            "command_slew": slice(variables, 2 * variables),
            "actual_velocity_rate": slice(2 * variables, 3 * variables),
        }
        return QpData(
            hessian,
            linear,
            constraint,
            lower,
            upper,
            slices,
            perf_counter() - started,
        )


def _upper_values(matrix: np.ndarray) -> np.ndarray:
    return np.concatenate([matrix[: column + 1, column] for column in range(matrix.shape[1])])


def _upper_pattern(matrix: np.ndarray) -> sparse.csc_matrix:
    size = matrix.shape[0]
    indices = np.concatenate([np.arange(column + 1) for column in range(size)])
    indptr = np.cumsum(np.r_[0, np.arange(1, size + 1)])
    return sparse.csc_matrix((_upper_values(matrix), indices, indptr), shape=matrix.shape)


def _full_pattern(matrix: np.ndarray) -> sparse.csc_matrix:
    rows, columns = matrix.shape
    indices = np.tile(np.arange(rows), columns)
    indptr = np.arange(columns + 1) * rows
    return sparse.csc_matrix((matrix.reshape(-1, order="F"), indices, indptr), shape=matrix.shape)


class OsqpWorkspace:
    """Reuse one OSQP workspace while updating a fixed full sparsity pattern."""

    def __init__(self, config) -> None:
        self.config = config
        self.solver = None
        self.shape = None

    def solve(self, qp: QpData, warm_start=None) -> QpSolution:
        update_started = perf_counter()
        shape = (qp.p.shape, qp.a.shape)
        if self.solver is None or self.shape != shape:
            self.solver = osqp.OSQP()
            self.solver.setup(
                P=_upper_pattern(qp.p),
                q=qp.q,
                A=_full_pattern(qp.a),
                l=qp.l,
                u=qp.u,
                eps_abs=self.config.eps_abs,
                eps_rel=self.config.eps_rel,
                max_iter=self.config.max_iter,
                polishing=self.config.polish,
                warm_starting=True,
                verbose=False,
            )
            self.shape = shape
        else:
            self.solver.update(
                Px=_upper_values(qp.p),
                Ax=qp.a.reshape(-1, order="F"),
                q=qp.q,
                l=qp.l,
                u=qp.u,
            )
        if warm_start is not None:
            self.solver.warm_start(x=np.asarray(warm_start, dtype=float))
        update_seconds = perf_counter() - update_started

        solve_started = perf_counter()
        result = self.solver.solve(raise_error=False)
        solve_seconds = perf_counter() - solve_started
        status = str(result.info.status).lower()
        if result.x is None:
            solution = np.zeros(qp.p.shape[0])
        else:
            solution = np.asarray(result.x, dtype=float)
        values = qp.a @ solution
        violation = float(
            max(
                0.0,
                np.max(qp.l - values, initial=0.0),
                np.max(values - qp.u, initial=0.0),
            )
        )
        acceptable = (
            status in {"solved", "solved inaccurate"}
            and np.all(np.isfinite(solution))
            and violation <= 10.0 * self.config.eps_abs
        )
        return QpSolution(
            solution,
            status,
            acceptable,
            int(result.info.iter),
            float(result.info.obj_val),
            float(result.info.prim_res),
            float(result.info.dual_res),
            update_seconds,
            solve_seconds,
            violation,
        )
