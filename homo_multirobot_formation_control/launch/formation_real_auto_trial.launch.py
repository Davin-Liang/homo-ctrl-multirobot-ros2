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


def _setup(context):
    experiment_config = LaunchConfiguration("experiment_config").perform(context)
    controller_config = LaunchConfiguration("controller_config").perform(context)
    recorder_config = LaunchConfiguration("recorder_config").perform(context)
    for name, path in (
        ("controller_config", controller_config),
        ("recorder_config", recorder_config),
    ):
        if not os.path.isfile(path):
            raise RuntimeError(f"{name} does not exist: {path}")

    experiment = _load_experiment(experiment_config)
    duration = float(experiment["duration"])
    trial_id = LaunchConfiguration("trial_id")
    leader_ns = LaunchConfiguration("leader_namespace")
    follower_ns = LaunchConfiguration("follower_namespace")

    coordinator = Node(
        package=PACKAGE,
        executable="experiment_trial_coordinator.py",
        name="experiment_trial_coordinator",
        output="screen",
        parameters=[experiment_config, {
            "use_sim_time": False,
            "trial_id": trial_id,
            "leader_ns": leader_ns,
            "follower_ns": follower_ns,
        }],
    )
    leader = Node(
        package=PACKAGE,
        executable="leader_circle_closed_loop_map.py",
        name="leader_circle_closed_loop_map",
        namespace=leader_ns,
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "state_source": "mocap",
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
        executable="formation_control_node_6d_map_hpc_artstein",
        name="formation_control_node_6d_map_hpc_artstein",
        namespace=follower_ns,
        output="screen",
        parameters=[controller_config, {
            "use_sim_time": False,
            "state_source": "mocap",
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
            "use_sim_time": False,
            "mode": "real",
            "state_source": "mocap",
            "leader_ns": leader_ns,
            "follower_ns": follower_ns,
            "controller_node_name": "formation_control_node_6d_map_hpc_artstein",
            "triggered_recording": True,
            "trial_id": trial_id,
            "duration": duration,
        }],
    )

    shutdown_handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(
                reason=f"automatic trial process exited: {label}"))],
        ))
        for node, label in (
            (coordinator, "coordinator"),
            (leader, "leader"),
            (follower, "follower"),
            (recorder, "recorder"),
        )
    ]
    return [coordinator, leader, follower, recorder, *shutdown_handlers]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "experiment_config",
            description="Absolute path to configured real-trial YAML"),
        DeclareLaunchArgument("trial_id", default_value="trial_01"),
        DeclareLaunchArgument("leader_namespace", default_value="/robot1"),
        DeclareLaunchArgument("follower_namespace", default_value="/robot2"),
        DeclareLaunchArgument(
            "controller_config",
            default_value=os.path.join(
                SHARE, "config",
                "formation_single_follower_6d_map_hpc_artstein.yaml")),
        DeclareLaunchArgument(
            "recorder_config",
            default_value=os.path.join(SHARE, "config", "record_trajectory.yaml")),
        DeclareLaunchArgument("leader_radius", default_value="2.0"),
        DeclareLaunchArgument("leader_speed", default_value="0.2"),
        DeclareLaunchArgument("leader_heading", default_value="0.0"),
        DeclareLaunchArgument("leader_direction", default_value="ccw"),
        DeclareLaunchArgument("leader_start_side", default_value="top"),
        OpaqueFunction(function=_setup),
    ])
