import unittest
import re
from pathlib import Path

import yaml


REPO_DIR = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_DIR / "homo_multirobot_formation_control" / "config"

LAUNCH_CONFIGS = {
    "sim_rf2o_ekf_two_robots.launch.yaml": {
        "launch": REPO_DIR / "homo_multirobot_localization" / "launch"
        / "sim_rf2o_ekf_two_robots.launch.py",
        "keys": {
            "use_sim_time", "world_name", "gui", "server", "verbose",
            "software_rendering", "use_rviz", "publish_world_tf",
            "robot1_namespace", "robot2_namespace", "robot1_prefix",
            "robot2_prefix", "x1", "y1", "robot1_z", "yaw1", "x2",
            "y2", "robot2_z", "yaw2", "planar_publish_odom", "planar_publish_odom_tf",
            "rf2o_publish_tf",
        },
        "pose_args": ("x1", "y1", "yaw1", "x2", "y2", "yaw2"),
    },
    "slam_toolbox_loc_two_robots.launch.yaml": {
        "launch": REPO_DIR / "homo_multirobot_nav" / "launch"
        / "slam_toolbox_loc_two_robots.launch.py",
        "keys": {
            "use_sim_time", "map_name", "use_rviz", "initialpose_to",
            "global_frame_id", "scan_topic", "robot1_namespace",
            "robot2_namespace", "robot1_prefix", "robot2_prefix",
            "x1", "y1", "yaw1", "x2", "y2", "yaw2",
        },
        "pose_args": ("x1", "y1", "yaw1", "x2", "y2", "yaw2"),
    },
    "sim_two_robots.launch.yaml": {
        "launch": REPO_DIR / "homo_multirobot_gazebo" / "launch"
        / "sim_two_robots.launch.py",
        "keys": {
            "use_sim_time", "use_ros2_control", "planar_publish_odom",
            "planar_publish_odom_tf", "world_name", "gui", "server",
            "verbose", "software_rendering", "robot1_name", "robot2_name",
            "robot1_namespace", "robot2_namespace", "robot1_prefix",
            "robot2_prefix", "robot1_x", "robot1_y", "robot1_z", "robot1_yaw",
            "robot2_x", "robot2_y", "robot2_z", "robot2_yaw",
            "publish_world_tf", "use_rviz",
        },
        "pose_args": (
            "robot1_x", "robot1_y", "robot1_yaw",
            "robot2_x", "robot2_y", "robot2_yaw",
        ),
    },
}


class TestTwoRobotLaunchConfigDefaults(unittest.TestCase):
    def test_velocity_diagnostics_tool_is_not_installed_or_documented(self):
        tool_name = "record_velocity_diagnostics.py"
        self.assertFalse((REPO_DIR / "homo_multirobot_formation_control" / "scripts" / tool_name).exists())
        self.assertNotIn(
            tool_name,
            (REPO_DIR / "homo_multirobot_formation_control" / "CMakeLists.txt").read_text(encoding="utf-8"),
        )
        self.assertNotIn(
            tool_name,
            (REPO_DIR / "homo_multirobot_formation_control" / "README.md").read_text(encoding="utf-8"),
        )

    def test_config_keys_and_launch_yaml_loading(self):
        for config_name, expected in LAUNCH_CONFIGS.items():
            with self.subTest(config=config_name):
                config_path = CONFIG_DIR / config_name
                self.assertTrue(config_path.is_file())
                defaults = yaml.safe_load(config_path.read_text(encoding="utf-8"))["launch_defaults"]
                self.assertEqual(set(defaults), expected["keys"])

                source = expected["launch"].read_text(encoding="utf-8")
                self.assertIn('get_package_share_directory("homo_multirobot_formation_control")', source)
                self.assertIn(config_name, source)
                self.assertIn("yaml.safe_load", source)
                self.assertIn("_launch_default(defaults[name])", source)
                for pose_arg in expected["pose_args"]:
                    self.assertIn(f'LaunchConfiguration("{pose_arg}")', source)
                    self.assertRegex(
                        source, rf'DeclareLaunchArgument\(\s*"{pose_arg}"'
                    )


if __name__ == "__main__":
    unittest.main()
