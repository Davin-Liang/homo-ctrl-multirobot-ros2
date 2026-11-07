"""Analytic Leader trajectories, fixed formation targets, and feedforward."""

from dataclasses import dataclass

import numpy as np

from .transforms import map_to_body


@dataclass(frozen=True)
class LeaderSample:
    state: np.ndarray
    map_velocity: np.ndarray
    map_acceleration: np.ndarray


@dataclass(frozen=True)
class FormationSelection:
    index: int
    offset: np.ndarray


@dataclass(frozen=True)
class ReferenceHorizon:
    states: np.ndarray
    body_commands: np.ndarray
    feasible: np.ndarray


class CircleLeader:
    """Analytic circular Leader with fixed or tangent continuous heading."""

    def __init__(self, radius: float, speed: float, heading_mode: str) -> None:
        if radius <= 0.0 or speed <= 0.0:
            raise ValueError("circle radius and speed must be positive")
        if heading_mode not in {"fixed", "tangent"}:
            raise ValueError("heading_mode must be fixed or tangent")
        self.radius = float(radius)
        self.speed = float(speed)
        self.heading_mode = heading_mode
        self.angular_rate = self.speed / self.radius

    def sample(self, time: float) -> LeaderSample:
        phase = self.angular_rate * time
        radial = np.array([np.cos(phase), np.sin(phase)])
        position = self.radius * radial
        map_velocity = self.speed * np.array([-np.sin(phase), np.cos(phase)])
        map_acceleration = -(self.speed**2 / self.radius) * radial
        if self.heading_mode == "fixed":
            heading, omega = 0.0, 0.0
        else:
            heading, omega = phase + np.pi / 2.0, self.angular_rate
        body_velocity = map_to_body(heading, map_velocity)
        state = np.r_[position, heading, body_velocity, omega]
        return LeaderSample(state, map_velocity, map_acceleration)

    def follower_body_velocity(self, time: float) -> np.ndarray:
        return self.sample(time).state[3:].copy()

    def follower_body_velocity_derivative(self, time: float) -> np.ndarray:
        sample = self.sample(time)
        body_velocity = sample.state[3:5]
        generator = np.array([[0.0, -1.0], [1.0, 0.0]])
        body_acceleration = (
            map_to_body(sample.state[2], sample.map_acceleration)
            - sample.state[5] * generator @ body_velocity
        )
        return np.r_[body_acceleration, 0.0]


def select_fixed_offset(leader_position, follower_position, point_count, radius):
    """Select one nearest map-frame polygon point for an entire trial."""
    leader = np.asarray(leader_position, dtype=float)
    follower = np.asarray(follower_position, dtype=float)
    if leader.shape != (2,) or follower.shape != (2,):
        raise ValueError("leader and follower positions must have shape (2,)")
    if point_count <= 0 or radius <= 0.0:
        raise ValueError("point_count and radius must be positive")
    angles = 2.0 * np.pi * np.arange(point_count) / point_count
    offsets = radius * np.column_stack((np.cos(angles), np.sin(angles)))
    offsets[np.abs(offsets) < 1e-15] = 0.0
    errors = np.linalg.norm(follower - leader - offsets, axis=1)
    index = int(np.argmin(errors))
    return FormationSelection(index, offsets[index].copy())


def build_reference_horizon(
    leader,
    offset,
    start_time,
    horizon,
    model,
    bounds,
    previous_body_command,
):
    """Return exact state reference and delay/first-order feedforward sequence."""
    offset = np.asarray(offset, dtype=float)
    previous = np.asarray(previous_body_command, dtype=float)
    if offset.shape != (2,) or previous.shape != (3,) or horizon <= 0:
        raise ValueError("invalid offset, previous command, or horizon")

    states = np.empty((horizon + 1, 6))
    for index in range(horizon + 1):
        sample = leader.sample(start_time + index * model.dt)
        states[index] = sample.state
        states[index, :2] += offset

    commands = np.empty((horizon, 3))
    for index in range(horizon):
        desired_time = start_time + index * model.dt + model.delay
        commands[index] = (
            leader.follower_body_velocity(desired_time)
            + model.tau * leader.follower_body_velocity_derivative(desired_time)
        )

    amplitude_ok = np.abs(commands) <= bounds.command_abs + 1e-12
    changes = np.vstack((commands[0] - previous, np.diff(commands, axis=0))) / model.dt
    slew_ok = (
        np.abs(changes) <= bounds.command_rate + 1e-12
        if bounds.enforce_command_rate
        else np.ones_like(commands, dtype=bool)
    )
    return ReferenceHorizon(states, commands, amplitude_ok & slew_ok)
