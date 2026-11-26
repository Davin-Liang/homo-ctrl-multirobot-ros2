"""统一闭环圆轨迹 launch：支持 ekf_tf / mocap / sim_odom 三种状态源。

默认值从 homo_multirobot_formation_control/config/leader_circle_closed_loop.launch.yaml
读取；实际节点为 leader_circle_closed_loop_map.py（内含三种状态源实现）。
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument as _DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


config_file = os.path.join(
    get_package_share_directory("homo_multirobot_formation_control"),
    "config", "leader_circle_closed_loop.launch.yaml")
with open(config_file, encoding="utf-8") as stream:
    defaults = yaml.safe_load(stream)["launch_defaults"]


def _launch_default(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


def DeclareLaunchArgument(name, default_value=None, description=None):
    return _DeclareLaunchArgument(
        name, default_value=_launch_default(defaults[name]), description=description)


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name) for name in defaults]
    params = {
        name: LaunchConfiguration(name)
        for name in defaults
        if name != 'namespace'
    }
    node = Node(
        package="homo_multirobot_formation_control",
        executable="leader_circle_closed_loop_map.py",
        name="leader_circle_closed_loop_map",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[params],
    )
    return LaunchDescription(arguments + [node])
