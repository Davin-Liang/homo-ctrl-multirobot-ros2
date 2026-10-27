import unittest
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "src" / "formation_control_node_6d_delay_mpc.cpp"
CONFIG = Path(__file__).resolve().parents[1] / "config" / "formation_single_follower_6d_delay_mpc.yaml"


class TestDelayMpcInterface(unittest.TestCase):
    def test_node_keeps_dual_state_sources_without_artstein(self):
        text = SOURCE.read_text(encoding="utf-8")
        self.assertIn('declare_parameter("state_source", "ekf_tf")', text)
        self.assertIn('"/odometry/filtered"', text)
        self.assertIn('"/mocap/pose"', text)
        self.assertIn("DelayAwareMpc6D", text)
        self.assertIn("KinematicConstraint", text)
        self.assertNotIn("ArtsteinPredictorNd", text)
        self.assertIn("leader_odom_stamp_", text)
        self.assertIn("follower_odom_stamp_", text)

    def test_yaml_exposes_mpc_weights_and_constraints(self):
        text = CONFIG.read_text(encoding="utf-8")
        for name in ("q_pos", "q_yaw", "q_vel", "q_omega", "r_linear", "r_omega",
                     "slew_linear", "slew_omega", "osqp_eps_abs", "osqp_max_iter"):
            self.assertIn(f"{name}:", text)


if __name__ == "__main__":
    unittest.main()
