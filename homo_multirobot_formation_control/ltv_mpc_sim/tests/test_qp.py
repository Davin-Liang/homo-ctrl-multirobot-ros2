import numpy as np
from numpy.testing import assert_allclose

from ltv_mpc_sim.config import BoundsConfig, OsqpConfig
from ltv_mpc_sim.qp import (
    OsqpWorkspace,
    TrackingProblem,
    TrackingQpBuilder,
    first_difference,
)


def make_problem(horizon=4, nominal=None, previous=None):
    variables = 3 * horizon
    nominal = np.zeros((horizon, 3)) if nominal is None else np.asarray(nominal)
    previous = np.zeros(3) if previous is None else np.asarray(previous)
    prediction = np.zeros((6 * horizon, variables))
    prediction[:variables, :] = np.eye(variables)
    velocity_matrix = np.zeros((variables, variables))
    return TrackingProblem(
        state_prediction=prediction,
        nominal_states=np.zeros((horizon, 6)),
        reference_states=np.zeros((horizon, 6)),
        nominal_native=nominal,
        native_to_body=np.eye(variables),
        reference_body=np.zeros((horizon, 3)),
        previous_body=previous,
        velocity_rate_matrix=velocity_matrix,
        velocity_rate_offset=np.zeros(variables),
        dt=0.05,
        q=np.ones(6),
        q_terminal=2.0 * np.ones(6),
        r=np.array([0.2, 0.2, 0.1]),
        r_delta=np.array([1.0, 1.0, 0.5]),
        bounds=BoundsConfig(
            np.array([0.45, 0.45, 0.8]),
            np.array([2.0, 2.0, 2.0]),
            np.array([0.6, 0.6, 1.0]),
        ),
    )


def test_first_difference_uses_identity_then_successive_differences():
    matrix = first_difference(3)
    values = np.arange(9, dtype=float)
    assert_allclose(matrix @ values, np.r_[values[:3], values[3:6] - values[:3], values[6:9] - values[3:6]])


def test_tracking_hessian_is_symmetric_positive_definite():
    qp = TrackingQpBuilder().build(make_problem())

    assert_allclose(qp.p, qp.p.T, atol=1e-12)
    assert np.linalg.eigvalsh(qp.p).min() > 0.0


def test_first_slew_constraint_uses_previous_published_body_command():
    previous = np.array([0.05, -0.05, 0.08])
    qp = TrackingQpBuilder().build(make_problem(previous=previous))
    row = qp.slices["command_slew"]

    values = qp.a @ np.zeros(12)

    assert_allclose(qp.l[row][:3], previous - np.array([0.1, 0.1, 0.1]))
    assert_allclose(qp.u[row][:3], previous + np.array([0.1, 0.1, 0.1]))
    assert np.all(values[row] >= qp.l[row] - 1e-12)
    assert np.all(values[row] <= qp.u[row] + 1e-12)


def test_osqp_solution_obeys_command_and_rate_bounds():
    problem = make_problem()
    problem.reference_states[:, :3] = 5.0
    qp = TrackingQpBuilder().build(problem)
    workspace = OsqpWorkspace(OsqpConfig(1e-6, 1e-6, 4000, True))

    solution = workspace.solve(qp, np.zeros(12))

    assert solution.acceptable
    assert solution.max_primal_violation <= 1e-5
    body_commands = problem.nominal_native.reshape(-1) + solution.x
    assert np.all(np.abs(body_commands.reshape(-1, 3)) <= problem.bounds.command_abs + 1e-5)
    changes = first_difference(4) @ body_commands
    assert np.all(np.abs(changes.reshape(-1, 3)) <= 0.05 * problem.bounds.command_rate + 1e-5)
