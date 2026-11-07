"""Validated configuration for the standalone LTV-MPC experiments."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


def _vector(value, length: int, name: str, *, strictly_positive: bool) -> np.ndarray:
    array = np.asarray(value, dtype=float)
    if array.shape != (length,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain {length} finite values")
    invalid = array <= 0.0 if strictly_positive else array < 0.0
    if np.any(invalid):
        qualifier = "positive" if strictly_positive else "non-negative"
        raise ValueError(f"{name} values must be {qualifier}")
    array.setflags(write=False)
    return array


@dataclass(frozen=True)
class ModelConfig:
    dt: float
    delay: float
    tau: np.ndarray
    quadrature_order: int

    def __post_init__(self) -> None:
        if self.dt <= 0.0 or self.delay < 0.0 or self.quadrature_order < 2:
            raise ValueError("invalid model sampling, delay, or quadrature order")
        object.__setattr__(self, "tau", _vector(self.tau, 3, "tau", strictly_positive=True))

    @property
    def delay_steps(self) -> int:
        steps = self.delay / self.dt
        rounded = int(round(steps))
        if not np.isclose(steps, rounded, atol=1e-12, rtol=0.0):
            raise ValueError("nominal controller delay must be an integer sample count")
        return rounded


@dataclass(frozen=True)
class OsqpConfig:
    eps_abs: float
    eps_rel: float
    max_iter: int
    polish: bool

    def __post_init__(self) -> None:
        if self.eps_abs <= 0.0 or self.eps_rel <= 0.0 or self.max_iter <= 0:
            raise ValueError("invalid OSQP tolerances or iteration limit")


@dataclass(frozen=True)
class MpcConfig:
    horizon: int
    horizons: tuple[int, ...]
    q: np.ndarray
    q_terminal: np.ndarray
    r: np.ndarray
    r_delta: np.ndarray
    osqp: OsqpConfig

    def __post_init__(self) -> None:
        if self.horizon <= 0 or not self.horizons or any(item <= 0 for item in self.horizons):
            raise ValueError("MPC horizons must be positive")
        object.__setattr__(self, "q", _vector(self.q, 6, "q", strictly_positive=False))
        object.__setattr__(
            self, "q_terminal", _vector(self.q_terminal, 6, "q_terminal", strictly_positive=False)
        )
        object.__setattr__(self, "r", _vector(self.r, 3, "r", strictly_positive=True))
        object.__setattr__(
            self, "r_delta", _vector(self.r_delta, 3, "r_delta", strictly_positive=True)
        )


@dataclass(frozen=True)
class BoundsConfig:
    command_abs: np.ndarray
    command_rate: np.ndarray
    actual_velocity_rate: np.ndarray
    enforce_command_rate: bool = True
    enforce_actual_velocity_rate: bool = True

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "command_abs", _vector(self.command_abs, 3, "command_abs", strictly_positive=True)
        )
        object.__setattr__(
            self, "command_rate", _vector(self.command_rate, 3, "command_rate", strictly_positive=True)
        )
        object.__setattr__(
            self,
            "actual_velocity_rate",
            _vector(self.actual_velocity_rate, 3, "actual_velocity_rate", strictly_positive=True),
        )


@dataclass(frozen=True)
class FormationConfig:
    point_count: int
    radius: float
    fixed_offset: np.ndarray | None = None

    def __post_init__(self) -> None:
        if self.point_count <= 0 or self.radius <= 0.0:
            raise ValueError("formation point count and radius must be positive")
        if self.fixed_offset is not None:
            offset = np.asarray(self.fixed_offset, dtype=float)
            if offset.shape != (2,) or not np.all(np.isfinite(offset)):
                raise ValueError("fixed_offset must contain two finite values")
            offset.setflags(write=False)
            object.__setattr__(self, "fixed_offset", offset)


@dataclass(frozen=True)
class LeaderConfig:
    circle_radius: float
    linear_speed: float

    def __post_init__(self) -> None:
        if self.circle_radius <= 0.0 or self.linear_speed <= 0.0:
            raise ValueError("leader radius and speed must be positive")


@dataclass(frozen=True)
class RunConfig:
    duration: float
    tail_window: float
    initial_follower_state: np.ndarray

    def __post_init__(self) -> None:
        if self.duration <= 0.0 or self.tail_window <= 0.0 or self.tail_window > self.duration:
            raise ValueError("invalid simulation duration or tail window")
        state = np.asarray(self.initial_follower_state, dtype=float)
        if state.shape != (6,) or not np.all(np.isfinite(state)):
            raise ValueError("initial_follower_state must contain six finite values")
        state.setflags(write=False)
        object.__setattr__(self, "initial_follower_state", state)


@dataclass(frozen=True)
class OutputConfig:
    root: str
    language: str

    def __post_init__(self) -> None:
        if not self.root or self.language not in {"en", "zh"}:
            raise ValueError("invalid output root or language")


@dataclass(frozen=True)
class SimulationConfig:
    seed: int
    model: ModelConfig
    mpc: MpcConfig
    constraints: BoundsConfig
    formation: FormationConfig
    leader: LeaderConfig
    simulation: RunConfig
    output: OutputConfig

    @classmethod
    def from_yaml(cls, path: Path) -> "SimulationConfig":
        try:
            document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ValueError(f"cannot load simulation config {path}: {error}") from error
        if not isinstance(document, dict):
            raise ValueError("simulation config must be a mapping")

        model_data = document["model"]
        model = ModelConfig(
            dt=float(model_data["dt"]),
            delay=float(model_data["delay"]),
            tau=np.asarray(model_data["tau"], dtype=float),
            quadrature_order=int(model_data["quadrature_order"]),
        )
        mpc_data = document["mpc"]
        osqp_data = mpc_data["osqp"]
        mpc = MpcConfig(
            horizon=int(mpc_data["horizon"]),
            horizons=tuple(int(item) for item in mpc_data["horizons"]),
            q=np.asarray(mpc_data["q"], dtype=float),
            q_terminal=np.asarray(mpc_data["q_terminal"], dtype=float),
            r=np.asarray(mpc_data["r"], dtype=float),
            r_delta=np.asarray(mpc_data["r_delta"], dtype=float),
            osqp=OsqpConfig(
                eps_abs=float(osqp_data["eps_abs"]),
                eps_rel=float(osqp_data["eps_rel"]),
                max_iter=int(osqp_data["max_iter"]),
                polish=bool(osqp_data["polish"]),
            ),
        )
        if any(horizon <= model.delay_steps for horizon in mpc.horizons):
            raise ValueError("every MPC horizon must exceed the nominal delay steps")

        bounds_data = document["constraints"]
        formation_data = document["formation"]
        leader_data = document["leader"]
        run_data = document["simulation"]
        output_data = document["output"]
        return cls(
            seed=int(document["seed"]),
            model=model,
            mpc=mpc,
            constraints=BoundsConfig(
                command_abs=np.asarray(bounds_data["command_abs"], dtype=float),
                command_rate=np.asarray(bounds_data["command_rate"], dtype=float),
                actual_velocity_rate=np.asarray(
                    bounds_data["actual_velocity_rate"], dtype=float
                ),
                enforce_command_rate=bool(bounds_data.get("enforce_command_rate", True)),
                enforce_actual_velocity_rate=bool(
                    bounds_data.get("enforce_actual_velocity_rate", True)
                ),
            ),
            formation=FormationConfig(
                point_count=int(formation_data["point_count"]),
                radius=float(formation_data["radius"]),
                fixed_offset=(
                    np.asarray(formation_data["fixed_offset"], dtype=float)
                    if "fixed_offset" in formation_data
                    else None
                ),
            ),
            leader=LeaderConfig(
                circle_radius=float(leader_data["circle_radius"]),
                linear_speed=float(leader_data["linear_speed"]),
            ),
            simulation=RunConfig(
                duration=float(run_data["duration"]),
                tail_window=float(run_data["tail_window"]),
                initial_follower_state=np.asarray(
                    run_data["initial_follower_state"], dtype=float
                ),
            ),
            output=OutputConfig(
                root=str(output_data["root"]), language=str(output_data["language"])
            ),
        )
