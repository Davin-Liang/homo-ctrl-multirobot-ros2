#!/usr/bin/env python3
"""Pure positioning and state-machine logic for synchronized real trials."""

from dataclasses import dataclass
from enum import Enum, auto
import math


Command = tuple[float, float, float]
ZERO_COMMAND: Command = (0.0, 0.0, 0.0)


class Phase(Enum):
    WAIT_STATE = auto()
    POSITION_LEADER = auto()
    POSITION_FOLLOWER = auto()
    SETTLE = auto()
    WAIT_READY = auto()
    RUNNING = auto()
    WAIT_RECORDING_DONE = auto()
    FINISHED = auto()
    ABORT = auto()


@dataclass(frozen=True)
class PlanarState:
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    omega: float
    received_sec: float


@dataclass(frozen=True)
class PoseTarget:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class PositioningConfig:
    kp_position: float = 0.8
    kp_yaw: float = 1.5
    max_linear_vel: float = 0.08
    max_angular_vel: float = 0.25
    max_linear_accel: float = 0.12
    max_angular_accel: float = 0.5
    # 克服地面静摩擦的最小速度：误差仍超出容差时，命令不低于该值，
    # 否则近目标处 P 项太小会导致底盘“不动”，最终归位超时。
    min_linear_vel: float = 0.03
    min_angular_vel: float = 0.10
    position_tolerance: float = 0.03
    yaw_tolerance: float = 0.05
    speed_tolerance: float = 0.02
    yaw_rate_tolerance: float = 0.05
    stable_duration: float = 1.0
    state_timeout: float = 0.15
    positioning_timeout: float = 60.0
    minimum_separation: float = 0.40
    command_handoff_duration: float = 0.10
    ready_timeout: float = 1.0
    duration: float = 30.0
    recording_done_timeout: float = 30.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class ReadyTimes:
    leader_sec: float | None = None
    follower_sec: float | None = None
    recorder_sec: float | None = None


@dataclass(frozen=True)
class TickResult:
    phase: Phase
    leader_cmd: Command | None
    follower_cmd: Command | None
    event: str | None = None
    reason: str = ""
    context: dict | None = None


def wrap_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def compute_pose_command(
    state: PlanarState,
    target: PoseTarget,
    config: PositioningConfig,
) -> Command:
    error_x = target.x - state.x
    error_y = target.y - state.y
    distance = math.hypot(error_x, error_y)
    desired_x = config.kp_position * error_x
    desired_y = config.kp_position * error_y
    magnitude = math.hypot(desired_x, desired_y)
    if (
        distance > config.position_tolerance
        and 0.0 < magnitude < config.min_linear_vel
    ):
        # 仍在容差外但速度过低：抬到最小速度，避免静摩擦导致原地不动。
        scale = config.min_linear_vel / magnitude
        desired_x *= scale
        desired_y *= scale
        magnitude = config.min_linear_vel
    if magnitude > config.max_linear_vel:
        scale = config.max_linear_vel / magnitude
        desired_x *= scale
        desired_y *= scale

    cosine = math.cos(state.yaw)
    sine = math.sin(state.yaw)
    body_x = cosine * desired_x + sine * desired_y
    body_y = -sine * desired_x + cosine * desired_y
    yaw_error = wrap_angle(target.yaw - state.yaw)
    yaw_command = config.kp_yaw * yaw_error
    if (
        abs(yaw_error) > config.yaw_tolerance
        and abs(yaw_command) < config.min_angular_vel
    ):
        yaw_command = math.copysign(config.min_angular_vel, yaw_error)
    yaw_command = max(
        -config.max_angular_vel,
        min(config.max_angular_vel, yaw_command),
    )
    return body_x, body_y, yaw_command


def limit_command(
    previous: Command,
    desired: Command,
    dt: float,
    config: PositioningConfig,
) -> Command:
    if dt <= 0.0:
        return previous
    delta_x = desired[0] - previous[0]
    delta_y = desired[1] - previous[1]
    delta_norm = math.hypot(delta_x, delta_y)
    linear_limit = config.max_linear_accel * dt
    if delta_norm > linear_limit:
        scale = linear_limit / delta_norm
        delta_x *= scale
        delta_y *= scale
    angular_delta = desired[2] - previous[2]
    angular_limit = config.max_angular_accel * dt
    angular_delta = max(-angular_limit, min(angular_limit, angular_delta))
    return (
        previous[0] + delta_x,
        previous[1] + delta_y,
        previous[2] + angular_delta,
    )


def pose_is_stable(
    state: PlanarState,
    target: PoseTarget,
    config: PositioningConfig,
) -> bool:
    return (
        math.hypot(target.x - state.x, target.y - state.y)
        <= config.position_tolerance
        and abs(wrap_angle(target.yaw - state.yaw)) <= config.yaw_tolerance
        and math.hypot(state.vx, state.vy) <= config.speed_tolerance
        and abs(state.omega) <= config.yaw_rate_tolerance
    )


class TrialCoordinatorCore:
    def __init__(
        self,
        trial_id: str,
        leader_target: PoseTarget,
        follower_target: PoseTarget,
        config: PositioningConfig,
        enable_leader_trajectory: bool = True,
        enable_follower_control: bool = True,
        enable_recording: bool = True,
    ):
        if not trial_id:
            raise ValueError("trial_id must not be empty")
        for target_name, target in (
            ("leader_target", leader_target),
            ("follower_target", follower_target),
        ):
            if not all(math.isfinite(value) for value in vars(target).values()):
                raise ValueError(f"{target_name} must be finite")
        self.trial_id = trial_id
        self.leader_target = leader_target
        self.follower_target = follower_target
        self.config = config
        self.enable_leader_trajectory = enable_leader_trajectory
        self.enable_follower_control = enable_follower_control
        self.enable_recording = enable_recording
        self.phase = Phase.WAIT_STATE
        self.phase_started_sec: float | None = None
        self.stable_since_sec: float | None = None
        self.handoff_started_sec: float | None = None
        self.run_started_sec: float | None = None
        self.done_wait_started_sec: float | None = None
        self.positioning_started_sec: float | None = None
        self.last_tick_sec: float | None = None
        self.last_leader_command = ZERO_COMMAND
        self.last_follower_command = ZERO_COMMAND
        self.state_was_available = False
        self.abort_emitted = False

    def _transition(self, phase: Phase, now_sec: float):
        self.phase = phase
        self.phase_started_sec = now_sec
        self.stable_since_sec = None

    def _fresh(self, state: PlanarState, now_sec: float) -> bool:
        return 0.0 <= now_sec - state.received_sec <= self.config.state_timeout

    def _abort(self, reason: str) -> TickResult:
        self.phase = Phase.ABORT
        event = None if self.abort_emitted else "abort"
        self.abort_emitted = True
        return TickResult(
            self.phase, ZERO_COMMAND, ZERO_COMMAND, event=event, reason=reason)

    def _stable_for(self, stable: bool, now_sec: float) -> bool:
        if not stable:
            self.stable_since_sec = None
            return False
        if self.stable_since_sec is None:
            self.stable_since_sec = now_sec
            return False
        return now_sec - self.stable_since_sec >= self.config.stable_duration

    @staticmethod
    def _pose_mapping(state_or_target) -> dict[str, float]:
        return {
            "x": float(state_or_target.x),
            "y": float(state_or_target.y),
            "yaw": float(state_or_target.yaw),
        }

    def _context(
        self, now_sec: float, leader: PlanarState, follower: PlanarState
    ) -> dict:
        return {
            "trial_id": self.trial_id,
            "target_initial_poses": {
                "leader": self._pose_mapping(self.leader_target),
                "follower": self._pose_mapping(self.follower_target),
            },
            "measured_initial_poses": {
                "leader": self._pose_mapping(leader),
                "follower": self._pose_mapping(follower),
            },
            "initial_pose_errors": {
                "leader": {
                    "position_m": math.hypot(
                        self.leader_target.x - leader.x,
                        self.leader_target.y - leader.y,
                    ),
                    "yaw_rad": abs(wrap_angle(self.leader_target.yaw - leader.yaw)),
                },
                "follower": {
                    "position_m": math.hypot(
                        self.follower_target.x - follower.x,
                        self.follower_target.y - follower.y,
                    ),
                    "yaw_rad": abs(
                        wrap_angle(self.follower_target.yaw - follower.yaw)
                    ),
                },
            },
            "positioning_duration_s": (
                now_sec - self.positioning_started_sec
                if self.positioning_started_sec is not None
                else 0.0
            ),
            "stable_duration_s": self.config.stable_duration,
            "enabled_components": {
                "leader_trajectory": self.enable_leader_trajectory,
                "follower_control": self.enable_follower_control,
                "recording": self.enable_recording,
            },
        }

    def _required_ready_values(self, ready_times: ReadyTimes):
        values = []
        if self.enable_leader_trajectory:
            values.append(ready_times.leader_sec)
        if self.enable_follower_control:
            values.append(ready_times.follower_sec)
        if self.enable_recording:
            values.append(ready_times.recorder_sec)
        return values

    def _ready_is_fresh(self, ready_times: ReadyTimes, now_sec: float) -> bool:
        values = self._required_ready_values(ready_times)
        return all(
            value is not None and 0.0 <= now_sec - value <= self.config.ready_timeout
            for value in values
        )

    def _ready_expired(self, ready_times: ReadyTimes, now_sec: float) -> bool:
        values = self._required_ready_values(ready_times)
        return any(
            value is not None and now_sec - value > self.config.ready_timeout
            for value in values
        )

    def _limited_command(
        self,
        previous: Command,
        desired: Command,
        now_sec: float,
    ) -> Command:
        dt = (
            1.0 / 20.0
            if self.last_tick_sec is None
            else max(0.0, now_sec - self.last_tick_sec)
        )
        return limit_command(previous, desired, dt, self.config)

    def tick(
        self,
        now_sec: float,
        leader: PlanarState | None,
        follower: PlanarState | None,
        ready_times: ReadyTimes,
        recording_done_trial: str | None,
    ) -> TickResult:
        if self.phase is Phase.FINISHED:
            return TickResult(self.phase, None, None)
        if self.phase is Phase.ABORT:
            return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)

        if leader is None or follower is None:
            if self.state_was_available:
                return self._abort("state unavailable")
            return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)

        if not self._fresh(leader, now_sec) or not self._fresh(follower, now_sec):
            if self.state_was_available:
                return self._abort("state timeout")
            return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)
        self.state_was_available = True

        if math.hypot(leader.x - follower.x, leader.y - follower.y) < (
            self.config.minimum_separation
        ):
            return self._abort("minimum separation violated")

        if self.phase is Phase.WAIT_STATE:
            self.positioning_started_sec = now_sec
            self._transition(Phase.POSITION_LEADER, now_sec)

        if self.phase in (Phase.POSITION_LEADER, Phase.POSITION_FOLLOWER):
            if now_sec - self.phase_started_sec > self.config.positioning_timeout:
                return self._abort("positioning timeout")

        if self.phase is Phase.POSITION_LEADER:
            if self._stable_for(
                pose_is_stable(leader, self.leader_target, self.config), now_sec
            ):
                self.last_leader_command = ZERO_COMMAND
                self._transition(Phase.POSITION_FOLLOWER, now_sec)
                return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)
            self.last_leader_command = self._limited_command(
                self.last_leader_command,
                compute_pose_command(leader, self.leader_target, self.config),
                now_sec,
            )
            self.last_tick_sec = now_sec
            return TickResult(
                self.phase, self.last_leader_command, ZERO_COMMAND)

        if self.phase is Phase.POSITION_FOLLOWER:
            if self._stable_for(
                pose_is_stable(follower, self.follower_target, self.config), now_sec
            ):
                self.last_follower_command = ZERO_COMMAND
                self._transition(Phase.SETTLE, now_sec)
                return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)
            self.last_follower_command = self._limited_command(
                self.last_follower_command,
                compute_pose_command(follower, self.follower_target, self.config),
                now_sec,
            )
            self.last_tick_sec = now_sec
            return TickResult(
                self.phase, ZERO_COMMAND, self.last_follower_command)

        if self.phase is Phase.SETTLE:
            both_stable = pose_is_stable(
                leader, self.leader_target, self.config
            ) and pose_is_stable(follower, self.follower_target, self.config)
            if self._stable_for(both_stable, now_sec):
                self._transition(Phase.WAIT_READY, now_sec)
                return TickResult(
                    self.phase,
                    ZERO_COMMAND,
                    ZERO_COMMAND,
                    event="context",
                    context=self._context(now_sec, leader, follower),
                )
            return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)

        if self.phase is Phase.WAIT_READY:
            if not self._required_ready_values(ready_times):
                self._transition(Phase.FINISHED, now_sec)
                return TickResult(
                    self.phase, ZERO_COMMAND, ZERO_COMMAND, event="stop")
            if self._ready_expired(ready_times, now_sec):
                return self._abort("ready heartbeat timeout")
            if not self._ready_is_fresh(ready_times, now_sec):
                self.handoff_started_sec = None
                return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)
            if self.handoff_started_sec is None:
                self.handoff_started_sec = now_sec
                return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)
            if now_sec - self.handoff_started_sec < (
                self.config.command_handoff_duration
            ):
                return TickResult(self.phase, None, None)
            self._transition(Phase.RUNNING, now_sec)
            self.run_started_sec = now_sec
            return TickResult(self.phase, None, None, event="start")

        if self.phase is Phase.RUNNING:
            if now_sec - self.run_started_sec >= self.config.duration:
                if self.enable_recording:
                    self._transition(Phase.WAIT_RECORDING_DONE, now_sec)
                    self.done_wait_started_sec = now_sec
                else:
                    self._transition(Phase.FINISHED, now_sec)
                return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND,
                                  event="stop")
            return TickResult(self.phase, None, None)

        if self.phase is Phase.WAIT_RECORDING_DONE:
            if recording_done_trial == self.trial_id:
                self._transition(Phase.FINISHED, now_sec)
                return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)
            if now_sec - self.done_wait_started_sec > (
                self.config.recording_done_timeout
            ):
                return self._abort("recording done timeout")
            return TickResult(self.phase, ZERO_COMMAND, ZERO_COMMAND)

        raise RuntimeError(f"unhandled phase: {self.phase}")
