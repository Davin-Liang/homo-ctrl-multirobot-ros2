import importlib.util
import math
from pathlib import Path
import sys

import pytest
from geometry_msgs.msg import PoseStamped, TwistStamped
import yaml


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
SCRIPT = SCRIPTS / "experiment_trial_coordinator.py"
SPEC = importlib.util.spec_from_file_location("experiment_trial_coordinator", SCRIPT)
module = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = module
SPEC.loader.exec_module(module)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def target(x=0.0):
    return module.PoseTarget(x, 0.0, 0.0)


def test_targets_must_be_explicitly_configured():
    with pytest.raises(ValueError, match="targets_configured"):
        module.validate_trial_configuration(
            False, "trial_01", target(), target(2.0), module.PositioningConfig())


def test_trial_id_and_finite_targets_are_validated():
    with pytest.raises(ValueError, match="trial_id"):
        module.validate_trial_configuration(
            True, "", target(), target(2.0), module.PositioningConfig())
    with pytest.raises(ValueError, match="finite"):
        module.validate_trial_configuration(
            True, "trial_01", target(math.nan), target(2.0),
            module.PositioningConfig())


def test_pose_and_twist_form_map_planar_state():
    pose = PoseStamped()
    pose.pose.position.x = 1.25
    pose.pose.position.y = -0.5
    pose.pose.orientation.z = math.sqrt(0.5)
    pose.pose.orientation.w = math.sqrt(0.5)
    twist = TwistStamped()
    twist.twist.linear.x = 0.2
    twist.twist.linear.y = -0.1
    twist.twist.angular.z = 0.3

    result = module.planar_state_from_messages(pose, twist, 4.0)

    assert result.x == 1.25
    assert result.y == -0.5
    assert result.yaw == pytest.approx(math.pi / 2)
    assert result.vx == 0.2
    assert result.vy == -0.1
    assert result.omega == 0.3
    assert result.received_sec == 4.0


def test_none_command_does_not_publish_but_zero_command_does():
    publisher = FakePublisher()
    module.publish_command(None, publisher)
    assert publisher.messages == []
    module.publish_command((0.0, 0.0, 0.0), publisher)
    assert len(publisher.messages) == 1
    assert publisher.messages[0].linear.x == 0.0
    assert publisher.messages[0].angular.z == 0.0


def test_publish_repeated_stop_sends_both_robots_each_cycle():
    leader = FakePublisher()
    follower = FakePublisher()
    module.publish_repeated_stop(leader, follower, count=3)
    assert len(leader.messages) == 3
    assert len(follower.messages) == 3


def test_default_real_trial_config_is_locked_and_complete():
    path = Path(__file__).resolve().parents[1] / "config" / (
        "formation_real_auto_trial.yaml")
    parameters = yaml.safe_load(path.read_text(encoding="utf-8"))[
        "experiment_trial_coordinator"]["ros__parameters"]
    assert parameters["targets_configured"] is False
    assert parameters["trial_id"] == "trial_01"
    for prefix in ("leader", "follower"):
        for axis in ("x", "y", "yaw"):
            assert f"{prefix}_start_{axis}" in parameters
    assert set(vars(module.PositioningConfig())) <= set(parameters)


def test_default_real_trial_config_has_motor_delay_keys():
    path = Path(__file__).resolve().parents[1] / "config" / (
        "formation_real_auto_trial.yaml")
    parameters = yaml.safe_load(path.read_text(encoding="utf-8"))[
        "experiment_trial_coordinator"]["ros__parameters"]
    for key in ("use_motor_delay", "motor_tau", "transport_delay",
                "delay_max_accel", "delay_max_angular_accel"):
        assert key in parameters


def _make_odometry():
    from nav_msgs.msg import Odometry
    message = Odometry()
    message.pose.pose.position.x = 1.5
    message.pose.pose.position.y = -0.25
    message.pose.pose.orientation.z = math.sin(0.15)
    message.pose.pose.orientation.w = math.cos(0.15)
    message.twist.twist.linear.x = 0.2
    message.twist.twist.linear.y = -0.1
    message.twist.twist.angular.z = 0.3
    return message


class _IdentityTfBuffer:
    def lookup_transform(self, *args, **kwargs):
        return type("Transform", (), {
            "transform": type("T", (), {
                "translation": type("V", (), {"x": 0.0, "y": 0.0})(),
                "rotation": type("Q", (), {
                    "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0})(),
            })(),
        })()


class _MissingTfBuffer:
    def lookup_transform(self, *args, **kwargs):
        raise module.tf2_ros.TransformException("missing")


def _coordinator_stub(state_source, tf_buffer=None):
    from types import SimpleNamespace
    logger = SimpleNamespace(warn=lambda *args, **kwargs: None)
    return SimpleNamespace(
        state_source=state_source,
        tf_buffer=tf_buffer,
        get_logger=lambda: logger,
    )


def test_odom_to_pose_twist_sim_odom_uses_pose_directly():
    node = _coordinator_stub("sim_odom")
    pose, twist = module.ExperimentTrialCoordinator._odom_to_pose_twist(
        node, "/robot2", _make_odometry())
    assert pose.pose.position.x == pytest.approx(1.5)
    assert pose.pose.position.y == pytest.approx(-0.25)
    assert twist.twist.linear.x == pytest.approx(0.2)
    assert twist.twist.angular.z == pytest.approx(0.3)


def test_odom_to_pose_twist_ekf_tf_composes_identity_tf():
    node = _coordinator_stub("ekf_tf", _IdentityTfBuffer())
    pose, _ = module.ExperimentTrialCoordinator._odom_to_pose_twist(
        node, "/robot2", _make_odometry())
    assert pose.pose.position.x == pytest.approx(1.5)
    assert pose.pose.position.y == pytest.approx(-0.25)


def test_odom_to_pose_twist_ekf_tf_returns_none_when_tf_missing():
    node = _coordinator_stub("ekf_tf", _MissingTfBuffer())
    assert module.ExperimentTrialCoordinator._odom_to_pose_twist(
        node, "/robot2", _make_odometry()) is None


def test_odom_to_pose_twist_ekf_tf_uses_message_frame_id():
    seen = {}

    class _RecordingTfBuffer:
        def lookup_transform(self, target, source, *args):
            seen["source"] = source
            return _IdentityTfBuffer().lookup_transform()

    node = _coordinator_stub("ekf_tf", _RecordingTfBuffer())
    message = _make_odometry()
    message.header.frame_id = "robot2_map"
    module.ExperimentTrialCoordinator._odom_to_pose_twist(
        node, "/robot2", message)
    assert seen["source"] == "robot2_map"


def test_odom_to_pose_twist_ekf_tf_map_frame_skips_tf():
    class _FailTfBuffer:
        def lookup_transform(self, *args, **kwargs):
            raise AssertionError("TF lookup should be skipped for map frame")

    node = _coordinator_stub("ekf_tf", _FailTfBuffer())
    message = _make_odometry()
    message.header.frame_id = "map"
    pose, _ = module.ExperimentTrialCoordinator._odom_to_pose_twist(
        node, "/robot2", message)
    assert pose.pose.position.x == pytest.approx(1.5)
    assert pose.pose.position.y == pytest.approx(-0.25)
