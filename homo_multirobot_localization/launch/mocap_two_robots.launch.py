from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _vrpn_topic(rigid_name, suffix):
    return PythonExpression(["'/vrpn/' + '", rigid_name, "' + '/", suffix, "'"])


def generate_launch_description():
    server = LaunchConfiguration("server")
    port = LaunchConfiguration("port")
    robot1_rigid_name = LaunchConfiguration("robot1_rigid_name")
    robot2_rigid_name = LaunchConfiguration("robot2_rigid_name")
    timeout = LaunchConfiguration("state_timeout")
    pose_yaw_rate = LaunchConfiguration("pose_yaw_rate")
    yaw_rate_filter_tau = LaunchConfiguration("yaw_rate_filter_tau")
    share = FindPackageShare("homo_multirobot_localization")
    rviz_config = PathJoinSubstitution([share, "rviz", "mocap_two_robots.rviz"])

    bridge = Node(
        package="vrpn_listener", executable="vrpn_listener", name="vrpn_listener", output="screen",
        parameters=[{"server": server, "port": port, "frame_id": "map"}],
    )
    robot1 = Node(
        package="homo_multirobot_localization", executable="mocap_state_adapter",
        namespace="robot1", name="mocap_state_adapter", output="screen",
        parameters=[PathJoinSubstitution([share, "config", "mocap_robot1.yaml"]), {
            "input_pose_topic": _vrpn_topic(robot1_rigid_name, "pose"),
            "input_twist_topic": _vrpn_topic(robot1_rigid_name, "twist"),
            "state_timeout": timeout,
            "pose_yaw_rate": pose_yaw_rate,
            "yaw_rate_filter_tau": yaw_rate_filter_tau,
        }],
    )
    robot2 = Node(
        package="homo_multirobot_localization", executable="mocap_state_adapter",
        namespace="robot2", name="mocap_state_adapter", output="screen",
        parameters=[PathJoinSubstitution([share, "config", "mocap_robot2.yaml"]), {
            "input_pose_topic": _vrpn_topic(robot2_rigid_name, "pose"),
            "input_twist_topic": _vrpn_topic(robot2_rigid_name, "twist"),
            "state_timeout": timeout,
            "pose_yaw_rate": pose_yaw_rate,
            "yaw_rate_filter_tau": yaw_rate_filter_tau,
        }],
    )
    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2", output="screen",
        arguments=["-d", rviz_config],
    )
    return LaunchDescription([
        DeclareLaunchArgument("server", description="VRPN server IP or hostname"),
        DeclareLaunchArgument("port", default_value="3883"),
        DeclareLaunchArgument("robot1_rigid_name", default_value="robot1"),
        DeclareLaunchArgument("robot2_rigid_name", default_value="robot2"),
        DeclareLaunchArgument("state_timeout", default_value="0.10"),
        DeclareLaunchArgument(
            "pose_yaw_rate", default_value="true",
            description="Use pose differentiation for mocap angular.z "
                        "(VRPN velocity quaternion is often invalid)"),
        DeclareLaunchArgument(
            "yaw_rate_filter_tau", default_value="0.05",
            description="Low-pass time constant for the differentiated yaw rate (s)"),
        bridge, robot1, robot2, rviz,
    ])
