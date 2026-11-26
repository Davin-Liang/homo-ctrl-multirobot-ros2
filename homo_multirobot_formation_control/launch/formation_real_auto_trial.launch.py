"""One-command real trial with prepositioning and synchronized recording."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PACKAGE = "homo_multirobot_formation_control"
SHARE = get_package_share_directory(PACKAGE)


def _load_experiment(path):
    if not os.path.isabs(path) or not os.path.isfile(path):
        raise RuntimeError("experiment_config must be an existing absolute path")
    with open(path, encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    try:
        parameters = document["experiment_trial_coordinator"]["ros__parameters"]
    except (KeyError, TypeError) as exc:
        raise RuntimeError(
            "experiment_config must contain "
            "experiment_trial_coordinator.ros__parameters") from exc
    if not isinstance(parameters, dict) or "duration" not in parameters:
        raise RuntimeError("experiment_config must define duration")
    if parameters.get("targets_configured") is not True:
        raise RuntimeError(
            "experiment_config is locked: set targets_configured to true")
    return parameters


def _resolve_switch(context, name, experiment):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value == "auto":
        configured = experiment.get(name, False)
        if not isinstance(configured, bool):
            raise RuntimeError(f"{name} in experiment_config must be true or false")
        return configured
    if value in ("true", "false"):
        return value == "true"
    raise RuntimeError(f"{name} must be auto, true, or false")


def _resolve_option(context, name, experiment, fallback):
    value = LaunchConfiguration(name).perform(context).strip()
    if value == "auto":
        return str(experiment.get(name, fallback))
    return value


def _setup(context):
    experiment_config = LaunchConfiguration("experiment_config").perform(context)
    recorder_config = LaunchConfiguration("recorder_config").perform(context)
    experiment = _load_experiment(experiment_config)
    controller_config = _resolve_option(
        context, "controller_config", experiment, "")
    if not controller_config:
        controller_config = "formation_single_follower_6d_map_hpc_artstein.yaml"
    if not os.path.isabs(controller_config):
        controller_config = os.path.join(
            SHARE, "config", controller_config)
    enable_leader = _resolve_switch(
        context, "enable_leader_trajectory", experiment)
    enable_follower = _resolve_switch(
        context, "enable_follower_control", experiment)
    enable_recording = _resolve_switch(
        context, "enable_recording", experiment)
    if enable_follower and not os.path.isfile(controller_config):
        raise RuntimeError(f"controller_config does not exist: {controller_config}")
    if enable_recording and not os.path.isfile(recorder_config):
        raise RuntimeError(f"recorder_config does not exist: {recorder_config}")

    duration = float(experiment["duration"])
    trial_id = _resolve_option(context, "trial_id", experiment, "trial_01")
    leader_ns = LaunchConfiguration("leader_namespace")
    follower_ns = LaunchConfiguration("follower_namespace")
    state_source = _resolve_option(
        context, "state_source", experiment, "mocap")
    odom_topic = _resolve_option(context, "odom_topic", experiment, "odom")
    if state_source not in ("mocap", "ekf_tf", "sim_odom"):
        raise RuntimeError(
            "state_source must be mocap, ekf_tf, or sim_odom")
    use_sim_time = _resolve_switch(context, "use_sim_time", experiment)
    record_mode = _resolve_option(context, "record_mode", experiment, "auto")
    if record_mode == "auto":
        record_mode = "sim" if use_sim_time else "real"
    if record_mode not in ("sim", "real"):
        raise RuntimeError("record_mode must be auto, sim, or real")
    follower_executable = _resolve_option(
        context, "follower_executable", experiment,
        "formation_control_node_6d_map_hpc_artstein")
    use_motor_delay = bool(experiment.get("use_motor_delay", False))
    motor_tau = float(experiment.get("motor_tau", 0.43))
    transport_delay = float(experiment.get("transport_delay", 0.35))
    delay_max_accel = float(experiment.get("delay_max_accel", 0.6))
    delay_max_angular_accel = float(
        experiment.get("delay_max_angular_accel", 1.0))

    coordinator = Node(
        package=PACKAGE,
        executable="experiment_trial_coordinator.py",
        name="experiment_trial_coordinator",
        output="screen",
        parameters=[experiment_config, {
            "use_sim_time": use_sim_time,
            "trial_id": trial_id,
            "leader_ns": leader_ns,
            "follower_ns": follower_ns,
            "state_source": state_source,
            "odom_topic": odom_topic,
            "enable_leader_trajectory": enable_leader,
            "enable_follower_control": enable_follower,
            "enable_recording": enable_recording,
        }],
    )
    leader = Node(
        package=PACKAGE,
        executable="leader_circle_closed_loop_map.py",
        name="leader_circle_closed_loop_map",
        namespace=leader_ns,
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "state_source": state_source,
            "mocap_state_timeout": LaunchConfiguration("mocap_state_timeout"),
            "sim_odom_topic": odom_topic,
            "radius": LaunchConfiguration("leader_radius"),
            "speed": LaunchConfiguration("leader_speed"),
            "heading": LaunchConfiguration("leader_heading"),
            "direction": LaunchConfiguration("leader_direction"),
            "start_side": LaunchConfiguration("leader_start_side"),
            "wait_for_experiment_start": True,
            "trial_id": trial_id,
        }],
    )
    follower = Node(
        package=PACKAGE,
        executable=follower_executable,
        name=follower_executable,
        namespace=follower_ns,
        output="screen",
        remappings=[("cmd_vel", "cmd_vel_raw")] if use_motor_delay else [],
        parameters=[controller_config, {
            "use_sim_time": use_sim_time,
            "state_source": state_source,
            "mocap_state_timeout": LaunchConfiguration("mocap_state_timeout"),
            "odom_topic": odom_topic,
            "leader_ns": leader_ns,
            "follower_ns": follower_ns,
            "wait_for_experiment_start": True,
            "trial_id": trial_id,
        }],
    )
    recorder = Node(
        package=PACKAGE,
        executable="record_trajectory.py",
        name="trajectory_recorder",
        output="screen",
        parameters=[recorder_config, {
            "use_sim_time": use_sim_time,
            "mode": record_mode,
            "state_source": state_source,
            "odom_topic": odom_topic,
            "leader_ns": leader_ns,
            "follower_ns": follower_ns,
            "controller_node_name": (
                follower_executable if enable_follower else ""),
            "triggered_recording": True,
            "trial_id": trial_id,
            "duration": duration,
        }],
    )

    delay = Node(
        package=PACKAGE,
        executable="sim_motor_delay.py",
        name="sim_motor_delay",
        namespace=follower_ns,
        output="screen",
        parameters=[{
            "input_topic": "cmd_vel_raw",
            "output_topic": "cmd_vel",
            "motor_tau": motor_tau,
            "transport_delay": transport_delay,
            "max_accel": delay_max_accel,
            "max_angular_accel": delay_max_angular_accel,
            "rate": 100.0,
            # 归位阶段不发布，收到 /experiment/start 后才接管 cmd_vel。
            "start_topic": "/experiment/start",
        }],
    )

    enabled_nodes = [(coordinator, "coordinator")]
    if enable_leader:
        enabled_nodes.append((leader, "leader"))
    if enable_follower:
        enabled_nodes.append((follower, "follower"))
    if enable_follower and use_motor_delay:
        enabled_nodes.append((delay, "motor_delay"))
    if enable_recording:
        enabled_nodes.append((recorder, "recorder"))

    shutdown_handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(
                reason=f"automatic trial process exited: {label}"))],
        ))
        for node, label in enabled_nodes
    ]
    return [*[node for node, _ in enabled_nodes], *shutdown_handlers]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "experiment_config",
            default_value=os.path.join(
                SHARE, "config", "formation_real_auto_trial.yaml"),
            description=(
                "Path to configured real-trial YAML; defaults to the "
                "repository config")),
        DeclareLaunchArgument(
            "trial_id", default_value="auto",
            description="auto uses experiment YAML; else explicit trial id"),
        DeclareLaunchArgument("leader_namespace", default_value="/robot1"),
        DeclareLaunchArgument("follower_namespace", default_value="/robot2"),
        DeclareLaunchArgument(
            "state_source", default_value="auto",
            description="auto uses experiment YAML; else mocap / ekf_tf / sim_odom"),
        DeclareLaunchArgument(
            "odom_topic", default_value="auto",
            description="auto uses experiment YAML; else odom topic (relative <ns>)"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="auto",
            description="auto uses experiment YAML; else true (sim) / false (real)"),
        DeclareLaunchArgument(
            "record_mode", default_value="auto",
            description="auto follows use_sim_time; else sim or real"),
        DeclareLaunchArgument(
            "follower_executable", default_value="auto",
            description="auto uses experiment YAML; else controller executable"),
        DeclareLaunchArgument(
            "enable_leader_trajectory", default_value="auto",
            description="auto uses experiment YAML; otherwise true or false"),
        DeclareLaunchArgument(
            "enable_follower_control", default_value="auto",
            description="auto uses experiment YAML; otherwise true or false"),
        DeclareLaunchArgument(
            "enable_recording", default_value="auto",
            description="auto uses experiment YAML; otherwise true or false"),
        DeclareLaunchArgument(
            "controller_config", default_value="auto",
            description="auto uses experiment YAML; else controller YAML path"),
        DeclareLaunchArgument(
            "recorder_config",
            default_value=os.path.join(SHARE, "config", "record_trajectory.yaml")),
        DeclareLaunchArgument("leader_radius", default_value="0.6"),
        DeclareLaunchArgument("leader_speed", default_value="0.25"),
        DeclareLaunchArgument(
            "mocap_state_timeout", default_value="0.15",
            description=(
                "Leader/Follower mocap pose/twist timeout before zeroing "
                "cmd_vel (s)")),
        DeclareLaunchArgument("leader_heading", default_value="0.0"),
        DeclareLaunchArgument("leader_direction", default_value="ccw"),
        DeclareLaunchArgument("leader_start_side", default_value="top"),
        OpaqueFunction(function=_setup),
    ])
