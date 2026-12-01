import csv
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


PACKAGE_DIR = Path(__file__).resolve().parents[1]
SCRIPT_PATH = PACKAGE_DIR / "scripts" / "record_trajectory.py"
sys.path.insert(0, str(SCRIPT_PATH.parent))
SPEC = importlib.util.spec_from_file_location("record_trajectory", SCRIPT_PATH)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


def test_default_yaml_has_all_recorder_parameters():
    defaults = module.load_recorder_parameters(
        PACKAGE_DIR / "config" / "record_trajectory.yaml")

    assert defaults["leader_ns"] == "/robot1"
    assert isinstance(defaults["duration"], (int, float))
    assert defaults["trial_id"] == "trial_01"
    assert set(defaults) == set(module.RECORDER_PARAMETER_DEFAULTS)


def test_triggered_recording_requires_context_and_matching_start(monkeypatch):
    monkeypatch.setattr(module.time, "time", lambda: 123.0)
    cleared = []
    recorder = SimpleNamespace(
        experiment_gate=module.ExperimentGate(True, "trial_01"),
        experiment_context=None,
        recording_active=False,
        done=False,
        t0=None,
        duration=30.0,
        _clear_samples=lambda: cleared.append(True),
        get_logger=lambda: FakeLogger(),
    )
    wrong = String(data="trial_02")
    right = String(data="trial_01")

    module.TrajectoryRecorder.handle_start(recorder, wrong)
    module.TrajectoryRecorder.handle_start(recorder, right)
    assert not recorder.recording_active

    recorder.experiment_context = {"trial_id": "trial_01"}
    module.TrajectoryRecorder.handle_start(recorder, right)
    assert recorder.recording_active
    assert recorder.t0 == 123.0
    assert cleared == [True]


def test_triggered_stop_saves_once_and_publishes_done(monkeypatch):
    monkeypatch.setattr(module.time, "time", lambda: 200.0)
    saved = []
    published = []
    recorder = SimpleNamespace(
        experiment_gate=module.ExperimentGate(True, "trial_01"),
        recording_active=True,
        done=False,
        experiment_status="running",
        _save_and_plot=lambda: saved.append(True),
        done_publisher=SimpleNamespace(
            publish=lambda message: published.append(message.data)),
    )
    recorder.experiment_gate.accept_start("trial_01")
    message = String(data="trial_01")

    module.TrajectoryRecorder.handle_stop(recorder, message)
    module.TrajectoryRecorder.handle_stop(recorder, message)

    assert saved == [True]
    assert published == ["trial_01"]
    assert recorder.experiment_status == "completed"
    assert recorder.done


def test_experiment_directory_does_not_add_trial_id(tmp_path):
    recorder = SimpleNamespace(
        out_dir=str(tmp_path), mode="real", tag="controller",
        trial_id="trial_03")

    path = module.TrajectoryRecorder._build_experiment_dir(recorder)

    assert "trial_03" not in Path(path).name


def test_matching_context_is_required_for_triggered_ready():
    recorder = SimpleNamespace(
        triggered_recording=True,
        trial_id="trial_01",
        experiment_context=None,
        state_source="mocap",
        leader_mocap_pose=PoseStamped(),
        leader_mocap_twist=TwistStamped(),
        follower_mocap_pose=PoseStamped(),
        follower_mocap_twist=TwistStamped(),
        leader_state_update=10.0,
        follower_state_update=10.0,
        experiment_state_timeout=0.2,
        output_writable=True,
    )
    assert not module.TrajectoryRecorder.experiment_ready(recorder, 10.1)
    recorder.experiment_context = {"trial_id": "trial_01"}
    assert module.TrajectoryRecorder.experiment_ready(recorder, 10.1)


def test_recorder_defaults_do_not_include_redundant_metadata_parameters():
    defaults = module.load_recorder_parameters(
        PACKAGE_DIR / "config" / "record_trajectory.yaml")

    assert "platform" not in defaults
    assert "experiment_id" not in defaults
    assert "platform" not in module.RECORDER_PARAMETER_DEFAULTS
    assert "experiment_id" not in module.RECORDER_PARAMETER_DEFAULTS


def test_recorder_readme_does_not_document_removed_metadata_parameters():
    readme = (PACKAGE_DIR / "README.md").read_text(encoding="utf-8")

    assert "-p experiment_id:=" not in readme
    assert "-p platform:=" not in readme
    assert "| `experiment_id`" not in readme
    assert "| `platform`" not in readme


def test_explicit_overrides_win_over_yaml_defaults():
    values = module.merge_parameter_overrides(
        {"duration": 30.0, "mode": "sim"}, {"duration": 60.0})

    assert values == {"duration": 60.0, "mode": "sim"}


def test_auto_tag_omits_omega_when_controller_does_not_publish_it():
    recorder = SimpleNamespace(
        ctrl_params={"mass": 2.0, "radius": 1.0, "control_rate": 10.0},
        delay_params={},
    )
    recorder._v = module.TrajectoryRecorder._v

    assert module.TrajectoryRecorder._build_auto_tag(recorder) == "m2_r1_f10"


@pytest.mark.parametrize(("parameter_value", "expected"), [
    (SimpleNamespace(type=1, bool_value=True), True),
    (SimpleNamespace(type=2, integer_value=20), 20),
    (SimpleNamespace(type=3, double_value=0.43), 0.43),
    (SimpleNamespace(type=4, string_value="mocap"), "mocap"),
    (SimpleNamespace(type=6, bool_array_value=[True, False]), [True, False]),
    (SimpleNamespace(type=7, integer_array_value=[1, 4]), [1, 4]),
    (SimpleNamespace(type=8, double_array_value=[0.1, 0.2]), [0.1, 0.2]),
    (SimpleNamespace(type=9, string_array_value=["a", "b"]), ["a", "b"]),
])
def test_parameter_value_to_python(parameter_value, expected):
    assert module.parameter_value_to_python(parameter_value) == expected


def test_parameter_value_to_python_ignores_not_set_value():
    assert module.parameter_value_to_python(SimpleNamespace(type=0)) is None


def test_controller_parameter_mapping_keeps_all_set_values():
    values = [
        SimpleNamespace(type=1, bool_value=True),
        SimpleNamespace(type=3, double_value=0.43),
        SimpleNamespace(type=4, string_value="ekf_tf"),
        SimpleNamespace(type=0),
    ]

    assert module.controller_parameter_mapping(
        ["use_hpc", "tau", "state_source", "unset"], values) == {
            "state_source": "ekf_tf",
            "tau": 0.43,
            "use_hpc": True,
        }


def test_controller_parameter_mapping_handles_empty_parameter_list():
    assert module.controller_parameter_mapping([], []) == {}


def test_query_controller_params_enumerates_all_parameter_names(monkeypatch):
    list_client = object()
    get_client = object()
    recorder = SimpleNamespace(
        ctrl_node_name="formation_control_node_4d_artstein",
        follower_ns="/robot2",
        create_client=lambda service_type, name: (
            list_client if name.endswith("/list_parameters") else get_client),
        get_logger=lambda: FakeLogger(),
    )
    monkeypatch.setattr(module, "wait_for_controller_service", lambda *args: True)
    monkeypatch.setattr(
        module, "wait_for_controller_parameter_names",
        lambda *args: ["state_source", "tau", "use_hpc"])
    monkeypatch.setattr(
        module, "wait_for_controller_parameters",
        lambda *args: SimpleNamespace(values=[
            SimpleNamespace(type=4, string_value="ekf_tf"),
            SimpleNamespace(type=3, double_value=0.43),
            SimpleNamespace(type=1, bool_value=True),
        ]))

    assert module.TrajectoryRecorder._query_controller_params(recorder) == {
        "state_source": "ekf_tf",
        "tau": 0.43,
        "use_hpc": True,
    }


def test_invalid_yaml_structure_raises_value_error(tmp_path):
    path = tmp_path / "invalid.yaml"
    path.write_text("ros__parameters: {}\n", encoding="utf-8")

    with pytest.raises(ValueError, match=r"/\*\*/ros__parameters"):
        module.load_recorder_parameters(path)


def test_legacy_yaml_without_state_source_gets_ekf_tf_default(tmp_path):
    parameters = dict(module.RECORDER_PARAMETER_DEFAULTS)
    parameters.pop("state_source")
    path = tmp_path / "legacy.yaml"
    path.write_text(
        yaml.safe_dump({"/**": {"ros__parameters": parameters}}),
        encoding="utf-8")

    assert module.load_recorder_parameters(path)["state_source"] == "ekf_tf"


def test_validate_state_source_rejects_unknown_value():
    with pytest.raises(ValueError, match="state_source"):
        module.validate_state_source("wheel_odom")


def test_mocap_sample_uses_map_pose_and_linear_twist_directly():
    pose = PoseStamped()
    pose.pose.position.x = 1.25
    pose.pose.position.y = -0.75
    twist = TwistStamped()
    twist.twist.linear.x = 0.4
    twist.twist.linear.y = -0.2
    twist.twist.angular.z = 0.3

    assert module.mocap_sample(pose, twist) == (1.25, -0.75, 0.0, 0.4, -0.2, 0.3)


def test_yaw_and_map_velocity_helpers_preserve_planar_state():
    pose = PoseStamped()
    pose.pose.orientation.z = math.sqrt(0.5)
    pose.pose.orientation.w = math.sqrt(0.5)

    assert module.yaw_from_quaternion(pose.pose.orientation) == pytest.approx(math.pi / 2)
    assert module.body_velocity_to_map(1.0, 0.0, math.pi / 2) == pytest.approx((0.0, 1.0))


def test_map_yaw_includes_map_to_odom_rotation():
    assert module.map_yaw_from_odom(math.pi / 4, math.pi / 2) == pytest.approx(3 * math.pi / 4)


def test_save_csv_writes_map_velocity_and_attitude_columns(tmp_path):
    recorder = SimpleNamespace(
        t1_t=[0.0], t1_x=[1.0], t1_y=[2.0], t1_vx=[0.3], t1_vy=[0.4],
        t1_yaw=[0.1], t1_omega=[0.2],
        t2_t=[0.0], t2_x=[3.0], t2_y=[4.0], t2_vx=[0.5], t2_vy=[0.6],
        t2_yaw=[0.7], t2_omega=[0.8],
        get_logger=lambda: FakeLogger(),
    )

    module.TrajectoryRecorder._save_csv(recorder, tmp_path)

    rows = list(csv.reader((tmp_path / 'raw.csv').open(encoding='utf-8')))
    assert rows[0] == [
        'time_s', 'leader_x_m', 'leader_y_m',
        'leader_vx_map_ms', 'leader_vy_map_ms', 'leader_v_ms',
        'leader_yaw_rad', 'leader_omega_rads',
        'follower_x_m', 'follower_y_m',
        'follower_vx_map_ms', 'follower_vy_map_ms', 'follower_v_ms',
        'follower_yaw_rad', 'follower_omega_rads', 'distance_m',
    ]
    assert rows[1][6:8] == ['0.1000', '0.2000']
    assert rows[1][13:15] == ['0.7000', '0.8000']


def test_save_csv_keeps_header_when_only_follower_has_diagnostic_sample(tmp_path):
    recorder = SimpleNamespace(
        t1_t=[], t1_x=[], t1_y=[], t1_vx=[], t1_vy=[],
        t1_yaw=[], t1_omega=[],
        t2_t=[0.0], t2_x=[3.0], t2_y=[4.0], t2_vx=[0.5], t2_vy=[0.6],
        t2_yaw=[0.7], t2_omega=[0.8],
        get_logger=lambda: FakeLogger(),
    )

    module.TrajectoryRecorder._save_csv(recorder, tmp_path)

    rows = list(csv.reader((tmp_path / 'raw.csv').open(encoding='utf-8')))
    assert len(rows) == 1


def test_unwrap_yaw_series_removes_pi_boundary_jump():
    values = module.unwrap_yaw_series([math.radians(179), math.radians(-179)])

    assert values == pytest.approx([math.radians(179), math.radians(181)])


def test_metadata_lists_individual_plot_files(tmp_path):
    recorder = SimpleNamespace(
        trial_id='trial_01', mode='sim', controller='',
        ctrl_node_name='formation_control_node', duration=30.0,
        leader_ns='/robot1', follower_ns='/robot2', state_source='ekf_tf',
        odom_topic='odom', ideal_radius=1.0, ctrl_params={}, delay_params={},
    )
    recorder._yaml_scalar = module.TrajectoryRecorder._yaml_scalar
    recorder._write_yaml_mapping = module.TrajectoryRecorder._write_yaml_mapping.__get__(recorder)
    recorder.get_logger = lambda: FakeLogger()

    module.TrajectoryRecorder._save_metadata(recorder, tmp_path)

    metadata = yaml.safe_load((tmp_path / 'metadata.yaml').read_text(encoding='utf-8'))
    assert metadata['files']['plots'] == [
        'trajectory.png', 'distance.png', 'map_velocity.png', 'speed.png',
        'x.png', 'y.png', 'yaw.png',
    ]
    assert 'check_plot' not in metadata['files']


def test_mocap_recording_topics_include_pose_and_twist():
    assert module.recording_topics("/robot1", "/robot2", "mocap") == {
        "leader_topic": "/robot1/mocap/pose",
        "follower_topic": "/robot2/mocap/pose",
        "leader_twist_topic": "/robot1/mocap/twist",
        "follower_twist_topic": "/robot2/mocap/twist",
    }


def test_mocap_subscriptions_use_sensor_data_qos():
    subscriptions = []
    recorder = SimpleNamespace(
        leader_ns="/robot1",
        follower_ns="/robot2",
        cb_leader_mocap_pose=object(),
        cb_leader_mocap_twist=object(),
        cb_follower_mocap_pose=object(),
        cb_follower_mocap_twist=object(),
    )
    recorder.create_subscription = lambda *args: subscriptions.append(args) or object()

    module.TrajectoryRecorder._create_mocap_subscriptions(recorder)

    assert [subscription[1] for subscription in subscriptions] == [
        "/robot1/mocap/pose", "/robot1/mocap/twist",
        "/robot2/mocap/pose", "/robot2/mocap/twist",
    ]
    assert all(subscription[3] is qos_profile_sensor_data for subscription in subscriptions)


def test_mocap_callbacks_wait_for_both_robots_before_recording():
    recorded = []
    recorder = SimpleNamespace(
        leader_mocap_pose=None,
        leader_mocap_twist=None,
        follower_mocap_pose=None,
        follower_mocap_twist=None,
        t1_x=[], t1_y=[], t1_t=[], t1_vx=[], t1_vy=[], t1_v=[], t1_yaw=[], t1_omega=[],
        t2_x=[], t2_y=[], t2_t=[], t2_vx=[], t2_vy=[], t2_v=[], t2_yaw=[], t2_omega=[],
    )
    recorder._mocap_ready = lambda: module.TrajectoryRecorder._mocap_ready(recorder)
    recorder._record_mocap = lambda *args: recorded.append(args)
    pose = PoseStamped()
    twist = TwistStamped()

    module.TrajectoryRecorder.cb_leader_mocap_pose(recorder, pose)
    module.TrajectoryRecorder.cb_leader_mocap_twist(recorder, twist)
    module.TrajectoryRecorder.cb_follower_mocap_pose(recorder, pose)
    module.TrajectoryRecorder.cb_follower_mocap_twist(recorder, twist)
    assert recorded == []

    module.TrajectoryRecorder.cb_leader_mocap_pose(recorder, pose)
    assert len(recorded) == 1


def test_mocap_velocity_label_uses_map_frame():
    assert module.velocity_frame_label("mocap") == "Map-frame"


class FakeClient:
    def __init__(self, results):
        self.results = iter(results)
        self.timeouts = []

    def wait_for_service(self, timeout_sec):
        self.timeouts.append(timeout_sec)
        return next(self.results)


class FakeLogger:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(message)


def test_wait_for_controller_service_retries_until_ready(monkeypatch):
    monkeypatch.setattr(module.rclpy, "ok", lambda: True)
    client = FakeClient([False, False, True])
    logger = FakeLogger()

    assert module.wait_for_controller_service(
        client, "/robot2/controller/get_parameters", logger)
    assert client.timeouts == [1.0, 1.0, 1.0]
    assert len(logger.messages) == 2


def test_wait_for_controller_service_stops_when_ros_shuts_down(monkeypatch):
    states = iter([True, False])
    monkeypatch.setattr(module.rclpy, "ok", lambda: next(states))
    client = FakeClient([False])

    assert not module.wait_for_controller_service(
        client, "/robot2/controller/get_parameters", FakeLogger())
    assert client.timeouts == [1.0]


def test_cleanup_node_handles_interrupted_construction(monkeypatch):
    calls = []
    monkeypatch.setattr(module.rclpy, "ok", lambda: True)
    monkeypatch.setattr(module.rclpy, "shutdown", lambda: calls.append("shutdown"))

    module.cleanup_node(None)

    assert calls == ["shutdown"]


class FakeFuture:
    def __init__(self, done, result, error=None):
        self._done = done
        self._result = result
        self._error = error
        self.cancel_calls = 0

    def done(self):
        return self._done

    def result(self):
        if self._error is not None:
            raise self._error
        return self._result

    def cancel(self):
        self.cancel_calls += 1


class FakeParameterClient:
    def __init__(self, futures):
        self.futures = iter(futures)
        self.request_names = []

    def call_async(self, request):
        self.request_names.append(request.names)
        future = next(self.futures)
        if isinstance(future, Exception):
            raise future
        return future

    def wait_for_service(self, timeout_sec):
        return True


def test_wait_for_controller_parameters_retries_after_timeout(monkeypatch):
    monkeypatch.setattr(module.rclpy, "ok", lambda: True)
    monkeypatch.setattr(module.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    timed_out = FakeFuture(False, None)
    client = FakeParameterClient([timed_out, FakeFuture(True, "response")])
    logger = FakeLogger()

    assert module.wait_for_controller_parameters(
        object(), client, "/robot2/controller/get_parameters", logger,
        ["tau", "use_hpc"]) == "response"
    assert client.request_names == [["tau", "use_hpc"], ["tau", "use_hpc"]]
    assert timed_out.cancel_calls == 1
    assert len(logger.messages) == 1


def test_wait_for_controller_parameters_stops_when_ros_shuts_down(monkeypatch):
    states = iter([True, False])
    monkeypatch.setattr(module.rclpy, "ok", lambda: next(states))
    monkeypatch.setattr(module.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    client = FakeParameterClient([FakeFuture(False, None)])

    assert module.wait_for_controller_parameters(
        object(), client, "/robot2/controller/get_parameters", FakeLogger(),
        ["tau"]) is None
    assert len(client.request_names) == 1


def test_wait_for_controller_parameters_retries_after_request_error(monkeypatch):
    monkeypatch.setattr(module.rclpy, "ok", lambda: True)
    monkeypatch.setattr(module.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    client = FakeParameterClient([
        RuntimeError("service vanished"), FakeFuture(True, "response")])

    assert module.wait_for_controller_parameters(
        object(), client, "/robot2/controller/get_parameters", FakeLogger(),
        ["tau"]) == "response"
    assert len(client.request_names) == 2


def test_sim_odom_state_source_is_supported():
    assert "sim_odom" in module.VALID_STATE_SOURCES
    assert module.validate_state_source("sim_odom") == "sim_odom"
    assert module.recording_topics(
        "/robot1", "/robot2", "sim_odom", "odom") == {
            "leader_topic": "/robot1/odom",
            "follower_topic": "/robot2/odom",
        }


def test_default_yaml_loads_with_odom_topic_default():
    defaults = module.load_recorder_parameters(
        PACKAGE_DIR / "config" / "record_trajectory.yaml")
    assert defaults["odom_topic"] == "odom"
