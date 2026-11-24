"""body 系航向耦合 LTV-MPC 编队控制。

对应 ltv_mpc_sim 的 BodyLtvMpc：从实测 Leader 外推参考域，body 系 6D 状态 +
7 步输入时延增广 + 复步离散 Jacobian + 凝聚 QP（OSQP），输出 body 系 cmd_vel。
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

config_file = os.path.join(
    get_package_share_directory("homo_multirobot_formation_control"),
    "config", "formation_single_follower_6d_ltv_mpc.yaml")
with open(config_file, encoding="utf-8") as stream:
    defaults = yaml.safe_load(stream)["/**"]["ros__parameters"]


def value(item):
    return str(item).lower() if isinstance(item, bool) else str(item)


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name, default_value=value(default))
                 for name, default in defaults.items()]
    cfg = {name: LaunchConfiguration(name) for name in defaults}
    topic = PythonExpression([
        "'cmd_vel_raw' if '", cfg["use_motor_delay"], "' == 'true' else 'cmd_vel'"
    ])
    controller = Node(
        package="homo_multirobot_formation_control",
        executable="formation_control_node_6d_ltv_mpc",
        name="formation_control_node_6d_ltv_mpc",
        namespace=PythonExpression(["'", cfg["follower_ns"], "'"]),
        output="screen",
        remappings=[("cmd_vel", topic)],
        parameters=[config_file, cfg],
    )
    delay = Node(
        package="homo_multirobot_formation_control",
        executable="sim_motor_delay.py",
        name="sim_motor_delay",
        namespace=PythonExpression(["'", cfg["follower_ns"], "'"]),
        condition=IfCondition(cfg["use_motor_delay"]),
        output="screen",
        parameters=[{
            "input_topic": "cmd_vel_raw",
            "output_topic": "cmd_vel",
            "motor_tau": cfg["motor_tau"],
            "transport_delay": cfg["transport_delay"],
            "max_accel": cfg["delay_max_accel"],
            "max_angular_accel": cfg["delay_max_angular_accel"],
            "rate": 100.0,
        }],
    )
    return LaunchDescription(arguments + [controller, delay])
