"""Shared experiment event protocol for Python ROS nodes."""

import json

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def event_qos() -> QoSProfile:
    # VOLATILE：避免上一次实验残留/重启的节点收到陈旧的 START/STOP/ABORT。
    # 自动实验由 READY 握手保证所有节点在 START 之前已就绪。
    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def format_abort(trial_id: str, reason: str) -> str:
    return f"{trial_id}\t{reason.replace(chr(9), ' ')}"


def parse_abort(payload: str) -> tuple[str, str]:
    trial_id, separator, reason = payload.partition("\t")
    if not separator or not trial_id or not reason:
        raise ValueError("abort payload must be '<trial_id>\\t<reason>'")
    return trial_id, reason


def format_context(context: dict) -> str:
    if not isinstance(context, dict) or not context.get("trial_id"):
        raise ValueError("context must contain a non-empty trial_id")
    return json.dumps(context, ensure_ascii=False, sort_keys=True,
                      separators=(",", ":"))


def parse_context(payload: str) -> dict:
    try:
        context = json.loads(payload)
    except (TypeError, json.JSONDecodeError) as exc:
        raise ValueError("context must be valid JSON") from exc
    if not isinstance(context, dict) or not context.get("trial_id"):
        raise ValueError("context must contain a non-empty trial_id")
    return context


class ExperimentGate:
    def __init__(self, wait_for_start: bool, trial_id: str):
        if not trial_id:
            raise ValueError("trial_id must not be empty")
        self.wait_for_start = wait_for_start
        self.trial_id = trial_id
        self.running = not wait_for_start
        self._start_consumed = not wait_for_start
        self._stop_consumed = False
        self._abort_consumed = False

    def accept_start(self, trial_id: str) -> bool:
        if (trial_id != self.trial_id or self._start_consumed
                or not self.wait_for_start):
            return False
        self._start_consumed = True
        self.running = True
        return True

    def accept_stop(self, trial_id: str) -> bool:
        if trial_id != self.trial_id or self._stop_consumed:
            return False
        self._stop_consumed = True
        self.running = False
        return True

    def accept_abort(self, payload: str) -> bool:
        try:
            trial_id, _ = parse_abort(payload)
        except ValueError:
            return False
        if trial_id != self.trial_id or self._abort_consumed:
            return False
        self._abort_consumed = True
        self.running = False
        return True
