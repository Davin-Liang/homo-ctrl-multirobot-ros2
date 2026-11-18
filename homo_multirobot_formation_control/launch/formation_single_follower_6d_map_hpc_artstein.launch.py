"""
6D Map HPC Artstein Disc 编队控制。

方向 A 架构：
  map-frame 平移 4D Artstein + yaw 2D Artstein
  -> 预测后的 6D Disc 状态
  -> leader-frame 6D Disc HPC 核心
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument as _DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

config_file = os.path.join(
    get_package_share_directory("homo_multirobot_formation_control"),
    "config", "formation_single_follower_6d_map_hpc_artstein.yaml")
with open(config_file, encoding="utf-8") as stream:
    defaults = yaml.safe_load(stream)["/**"]["ros__parameters"]


def _launch_default(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


def DeclareLaunchArgument(name, default_value, description=None):
    return _DeclareLaunchArgument(
        name, default_value=_launch_default(defaults[name]), description=description)


def generate_launch_description():
    leader_ns = LaunchConfiguration("leader_ns")
    follower_ns = LaunchConfiguration("follower_ns")
    use_sim_time = LaunchConfiguration("use_sim_time")
    state_source = LaunchConfiguration("state_source")
    mocap_state_timeout = LaunchConfiguration("mocap_state_timeout")
    wait_for_experiment_start = LaunchConfiguration("wait_for_experiment_start")
    trial_id = LaunchConfiguration("trial_id")
    experiment_start_topic = LaunchConfiguration("experiment_start_topic")
    experiment_stop_topic = LaunchConfiguration("experiment_stop_topic")
    experiment_abort_topic = LaunchConfiguration("experiment_abort_topic")
    experiment_ready_topic = LaunchConfiguration("experiment_ready_topic")
    ready_rate = LaunchConfiguration("ready_rate")

    m_p = LaunchConfiguration("m_p")
    radius = LaunchConfiguration("radius")
    tol = LaunchConfiguration("tol")
    mass = LaunchConfiguration("mass")
    I = LaunchConfiguration("I")
    use_hpc = LaunchConfiguration("use_hpc")
    control_rate = LaunchConfiguration("control_rate")
    hpc_c_min = LaunchConfiguration("hpc_c_min")
    use_hpc_nu_override = LaunchConfiguration("use_hpc_nu_override")
    hpc_nu_override = LaunchConfiguration("hpc_nu_override")
    initial_min_lambda = LaunchConfiguration("initial_min_lambda")
    switch_min_lambda = LaunchConfiguration("switch_min_lambda")

    tau = LaunchConfiguration("tau")
    tau_yaw = LaunchConfiguration("tau_yaw")
    Td = LaunchConfiguration("Td")
    enable_artstein_compensation = LaunchConfiguration("enable_artstein_compensation")
    forward_prediction_horizon = LaunchConfiguration("forward_prediction_horizon")
    enable_forward_prediction = LaunchConfiguration("enable_forward_prediction")
    enable_leader_prediction = LaunchConfiguration("enable_leader_prediction")

    wheel_radius = LaunchConfiguration("wheel_radius")
    base_radius = LaunchConfiguration("base_radius")
    wheel_max_omega = LaunchConfiguration("wheel_max_omega")
    max_linear_accel = LaunchConfiguration("max_linear_accel")
    max_angular_accel = LaunchConfiguration("max_angular_accel")
    max_linear_vel = LaunchConfiguration("max_linear_vel")
    max_angular_vel = LaunchConfiguration("max_angular_vel")
    min_cmd_vel = LaunchConfiguration("min_cmd_vel")
    enable_leader_cmd_feedforward = LaunchConfiguration("enable_leader_cmd_feedforward")
    leader_cmd_timeout = LaunchConfiguration("leader_cmd_timeout")
    leader_cmd_delta_lpf_tau = LaunchConfiguration("leader_cmd_delta_lpf_tau")

    use_motor_delay = LaunchConfiguration("use_motor_delay")
    motor_tau = LaunchConfiguration("motor_tau")
    transport_delay = LaunchConfiguration("transport_delay")
    delay_max_accel = LaunchConfiguration("delay_max_accel")

    cmd_topic = PythonExpression([
        "'cmd_vel_raw' if '", use_motor_delay, "' == 'true' else 'cmd_vel'"
    ])

    controller = Node(
        package="homo_multirobot_formation_control",
        executable="formation_control_node_6d_map_hpc_artstein",
        name="formation_control_node_6d_map_hpc_artstein",
        namespace=PythonExpression(["'", follower_ns, "'"]),
        output="screen",
        remappings=[("cmd_vel", cmd_topic)],
        parameters=[
            config_file,
            {
                "leader_ns": leader_ns,
                "follower_ns": follower_ns,
                "use_sim_time": use_sim_time,
                "state_source": state_source,
                "mocap_state_timeout": mocap_state_timeout,
                "wait_for_experiment_start": wait_for_experiment_start,
                "trial_id": trial_id,
                "experiment_start_topic": experiment_start_topic,
                "experiment_stop_topic": experiment_stop_topic,
                "experiment_abort_topic": experiment_abort_topic,
                "experiment_ready_topic": experiment_ready_topic,
                "ready_rate": ready_rate,
                "m_p": m_p,
                "radius": radius,
                "tol": tol,
                "mass": mass,
                "I": I,
                "use_hpc": use_hpc,
                "control_rate": control_rate,
                "hpc_c_min": hpc_c_min,
                "use_hpc_nu_override": use_hpc_nu_override,
                "hpc_nu_override": hpc_nu_override,
                "initial_min_lambda": initial_min_lambda,
                "switch_min_lambda": switch_min_lambda,
                "tau": tau,
                "tau_yaw": tau_yaw,
                "Td": Td,
                "enable_artstein_compensation": enable_artstein_compensation,
                "forward_prediction_horizon": forward_prediction_horizon,
                "enable_forward_prediction": enable_forward_prediction,
                "enable_leader_prediction": enable_leader_prediction,
                "wheel_radius": wheel_radius,
                "base_radius": base_radius,
                "wheel_max_omega": wheel_max_omega,
                "max_linear_accel": max_linear_accel,
                "max_angular_accel": max_angular_accel,
                "max_linear_vel": max_linear_vel,
                "max_angular_vel": max_angular_vel,
                "min_cmd_vel": min_cmd_vel,
                "enable_leader_cmd_feedforward": enable_leader_cmd_feedforward,
                "leader_cmd_timeout": leader_cmd_timeout,
                "leader_cmd_delta_lpf_tau": leader_cmd_delta_lpf_tau,
            },
        ],
    )

    delay_node = Node(
        package="homo_multirobot_formation_control",
        executable="sim_motor_delay.py",
        name="sim_motor_delay",
        namespace=PythonExpression(["'", follower_ns, "'"]),
        condition=IfCondition(use_motor_delay),
        output="screen",
        parameters=[
            {
                "input_topic": "cmd_vel_raw",
                "output_topic": "cmd_vel",
                "motor_tau": motor_tau,
                "transport_delay": transport_delay,
                "max_accel": delay_max_accel,
                "rate": 100.0,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("leader_ns", default_value="/robot1"),
            DeclareLaunchArgument("follower_ns", default_value="/robot2"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("state_source", default_value="ekf_tf"),
            DeclareLaunchArgument("mocap_state_timeout", default_value="0.10"),
            DeclareLaunchArgument("wait_for_experiment_start", default_value="false"),
            DeclareLaunchArgument("trial_id", default_value="trial_01"),
            DeclareLaunchArgument("experiment_start_topic", default_value="/experiment/start"),
            DeclareLaunchArgument("experiment_stop_topic", default_value="/experiment/stop"),
            DeclareLaunchArgument("experiment_abort_topic", default_value="/experiment/abort"),
            DeclareLaunchArgument("experiment_ready_topic", default_value="/experiment/follower_ready"),
            DeclareLaunchArgument("ready_rate", default_value="2.0"),
            DeclareLaunchArgument("m_p", default_value="4"),
            DeclareLaunchArgument("radius", default_value="2.0"),
            DeclareLaunchArgument("tol", default_value="0.1"),
            DeclareLaunchArgument("mass", default_value="2.0"),
            DeclareLaunchArgument("I", default_value="1.0"),
            DeclareLaunchArgument("use_hpc", default_value="true"),
            DeclareLaunchArgument("control_rate", default_value="20.0"),
            DeclareLaunchArgument("hpc_c_min", default_value="0.5"),
            DeclareLaunchArgument("use_hpc_nu_override", default_value="false"),
            DeclareLaunchArgument("hpc_nu_override", default_value="-0.30"),
            DeclareLaunchArgument("initial_min_lambda", default_value="1.0"),
            DeclareLaunchArgument("switch_min_lambda", default_value="4.0"),
            DeclareLaunchArgument("tau", default_value="0.43"),
            DeclareLaunchArgument("tau_yaw", default_value="0.43"),
            DeclareLaunchArgument("Td", default_value="0.22"),
            DeclareLaunchArgument("enable_artstein_compensation", default_value="true"),
            DeclareLaunchArgument("forward_prediction_horizon", default_value="0.0"),
            DeclareLaunchArgument("enable_forward_prediction", default_value="true"),
            DeclareLaunchArgument("enable_leader_prediction", default_value="true"),
            DeclareLaunchArgument("wheel_radius", default_value="0.03"),
            DeclareLaunchArgument("base_radius", default_value="0.11"),
            DeclareLaunchArgument("wheel_max_omega", default_value="20.0"),
            DeclareLaunchArgument("max_linear_accel", default_value="2.0"),
            DeclareLaunchArgument("max_angular_accel", default_value="4.0"),
            DeclareLaunchArgument("max_linear_vel", default_value="1.0"),
            DeclareLaunchArgument("max_angular_vel", default_value="0.5"),
            DeclareLaunchArgument("min_cmd_vel", default_value="0.0"),
            DeclareLaunchArgument("enable_leader_cmd_feedforward", default_value="false"),
            DeclareLaunchArgument("leader_cmd_timeout", default_value="0.15"),
            DeclareLaunchArgument("leader_cmd_delta_lpf_tau", default_value="0.10"),
            DeclareLaunchArgument("use_motor_delay", default_value="false"),
            DeclareLaunchArgument("motor_tau", default_value="0.43"),
            DeclareLaunchArgument("transport_delay", default_value="0.22"),
            DeclareLaunchArgument("delay_max_accel", default_value="2.0"),
            controller,
            delay_node,
        ]
    )
