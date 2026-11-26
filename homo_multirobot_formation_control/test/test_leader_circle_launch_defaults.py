import unittest
from pathlib import Path

import yaml


PACKAGE_DIR = Path(__file__).resolve().parents[1]
CONFIG_NAME = "leader_circle_closed_loop.launch.yaml"
CONFIG_PATH = PACKAGE_DIR / "config" / CONFIG_NAME
LAUNCH_PATH = PACKAGE_DIR / "launch" / "leader_circle_closed_loop.launch.py"
SCRIPT_PATH = PACKAGE_DIR / "scripts" / "leader_circle_closed_loop_map.py"

EXPECTED_KEYS = {
    "namespace", "use_sim_time", "state_source", "odom_topic", "sim_odom_topic",
    "radius", "speed", "heading", "heading_mode", "direction", "start_side",
    "rate", "map_frame", "mocap_pose_topic", "mocap_twist_topic",
    "mocap_state_timeout", "Td", "tau_v", "kp", "kv", "k_yaw",
    "max_linear_vel", "max_linear_accel", "max_angular_vel", "max_angular_accel",
    "wait_for_experiment_start", "trial_id", "experiment_start_topic",
    "experiment_stop_topic", "experiment_abort_topic", "experiment_ready_topic",
    "ready_rate",
}


class TestLeaderCircleLaunchDefaults(unittest.TestCase):
    def test_yaml_keys(self):
        defaults = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))["launch_defaults"]
        self.assertEqual(set(defaults), EXPECTED_KEYS)

    def test_launch_reads_yaml_and_reuses_map_script(self):
        source = LAUNCH_PATH.read_text(encoding="utf-8")
        self.assertIn(
            'get_package_share_directory("homo_multirobot_formation_control")', source)
        self.assertIn(CONFIG_NAME, source)
        self.assertIn("yaml.safe_load", source)
        self.assertIn("_launch_default(defaults[name])", source)
        self.assertIn("leader_circle_closed_loop_map.py", source)

    def test_script_supports_three_state_sources_and_heading_mode(self):
        source = SCRIPT_PATH.read_text(encoding="utf-8")
        self.assertIn("'sim_odom'", source)
        self.assertIn("def sim_odom_callback", source)
        self.assertIn("'heading_mode'", source)
        self.assertIn("def reference_heading", source)


if __name__ == "__main__":
    unittest.main()
