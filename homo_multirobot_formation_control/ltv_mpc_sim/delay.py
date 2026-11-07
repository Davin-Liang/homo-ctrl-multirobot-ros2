"""Physical command delay lines and the independent nonlinear plant."""

from collections import deque
from dataclasses import dataclass

import numpy as np

from .dynamics import discrete_step


def _command(value) -> np.ndarray:
    array = np.asarray(value, dtype=float)
    if array.shape != (3,) or not np.all(np.isfinite(array)):
        raise ValueError("command must contain three finite values")
    return array.copy()


@dataclass(frozen=True)
class AppliedSegment:
    duration: float
    command: np.ndarray


class DelayLine:
    """Piecewise-constant delay line with exact fractional-sample switching."""

    def __init__(self, dt: float, delay: float, initial_command) -> None:
        if dt <= 0.0 or delay < 0.0:
            raise ValueError("dt must be positive and delay non-negative")
        self.dt = float(dt)
        ratio = delay / dt
        self.full_steps = int(np.floor(ratio + 1e-12))
        self.remainder = float(delay - self.full_steps * dt)
        if np.isclose(self.remainder, 0.0, atol=1e-12, rtol=0.0):
            self.remainder = 0.0
        if self.remainder < 0.0 or self.remainder >= self.dt:
            raise ValueError("invalid fractional delay decomposition")
        length = self.full_steps + (1 if self.remainder > 0.0 else 0)
        initial = _command(initial_command)
        self.history: deque[np.ndarray] = deque(initial.copy() for _ in range(length))

    def snapshot(self) -> np.ndarray:
        """Return an oldest-to-newest copy of queued physical body commands."""
        if not self.history:
            return np.empty((0, 3))
        return np.vstack(self.history).copy()

    def interval_segments(self, new_command) -> tuple[AppliedSegment, ...]:
        """Advance the line and return commands applied within the next sample."""
        command = _command(new_command)
        if not self.history:
            return (AppliedSegment(self.dt, command),)

        oldest = self.history[0].copy()
        if self.remainder == 0.0:
            segments = (AppliedSegment(self.dt, oldest),)
        else:
            after_switch = self.history[1].copy() if len(self.history) > 1 else command.copy()
            segments = (
                AppliedSegment(self.remainder, oldest),
                AppliedSegment(self.dt - self.remainder, after_switch),
            )
        self.history.popleft()
        self.history.append(command)
        return segments


class DelayedNonlinearPlant:
    """Nonlinear body-frame plant with a physical command delay line."""

    def __init__(self, model, initial_state, initial_command) -> None:
        state = np.asarray(initial_state, dtype=float)
        if state.shape != (6,) or not np.all(np.isfinite(state)):
            raise ValueError("initial_state must contain six finite values")
        self.model = model
        self.state = state.copy()
        self.delay_line = DelayLine(model.dt, model.delay, initial_command)

    def step(self, command) -> tuple[np.ndarray, tuple[AppliedSegment, ...]]:
        """Advance one sample using all delayed-command subintervals."""
        segments = self.delay_line.interval_segments(command)
        for segment in segments:
            self.state = np.asarray(
                discrete_step(
                    self.state,
                    segment.command,
                    segment.duration,
                    self.model.tau,
                    self.model.quadrature_order,
                ),
                dtype=float,
            )
        return self.state.copy(), segments
