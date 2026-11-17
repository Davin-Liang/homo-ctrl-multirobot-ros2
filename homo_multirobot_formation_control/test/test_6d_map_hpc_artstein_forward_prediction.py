import unittest
from pathlib import Path


PACKAGE_DIR = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE_DIR / "src" / "formation_control_node_6d_map_hpc_artstein.cpp"
HEADER = (
    PACKAGE_DIR
    / "include"
    / "homo_multirobot_formation_control"
    / "formation_control_node_6d_map_hpc_artstein.hpp"
)


class Test6DMapHpcArtsteinForwardPrediction(unittest.TestCase):
    def test_custom_horizon_is_applied_to_both_follower_channels(self):
        source = SOURCE.read_text(encoding="utf-8")
        header = HEADER.read_text(encoding="utf-8")

        self.assertIn(
            'declare_parameter("forward_prediction_horizon", 0.0)', source
        )
        self.assertIn("std::max(tau_v_, tau_w_)", source)
        self.assertEqual(
            source.count(
                "enable_forward_prediction_, forward_prediction_horizon_"
            ),
            2,
        )
        self.assertIn("double forward_prediction_horizon_", header)

    def test_experiment_gate_resets_all_delayed_control_state(self):
        source = SOURCE.read_text(encoding="utf-8")
        header = HEADER.read_text(encoding="utf-8")

        self.assertIn(
            'declare_parameter("wait_for_experiment_start", false)', source)
        self.assertIn('declare_parameter("trial_id", "trial_01")', source)
        self.assertIn("void reset_for_experiment_start", header)
        self.assertIn("follower_vcmd_map_hist_.clear()", source)
        self.assertIn("follower_wcmd_hist_.clear()", source)
        self.assertIn("leader_cmd_feedforward_->reset()", source)
        self.assertIn("if (!experiment_gate_.running())", source)
        self.assertIn("follower_ready_pub_->publish", source)


if __name__ == "__main__":
    unittest.main()
