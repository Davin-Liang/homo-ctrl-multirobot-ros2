import importlib.util
from pathlib import Path
import unittest


SCRIPT = Path(__file__).parents[1] / "scripts" / "analyze_chapter_full_metrics.py"
SPEC = importlib.util.spec_from_file_location("chapter_full_metrics", SCRIPT)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


class ChapterFullMetricsTest(unittest.TestCase):
    def test_metrics_use_nearest_candidate_wrapped_yaw_and_map_velocity(self):
        rows = [
            {"time_s": 0.0, "leader_x_m": 0.0, "leader_y_m": 0.0,
             "follower_x_m": 1.1, "follower_y_m": 0.0,
             "leader_vx_map_ms": 1.0, "leader_vy_map_ms": 0.0,
             "follower_vx_map_ms": 0.8, "follower_vy_map_ms": 0.0,
             "leader_yaw_rad": 3.13, "follower_yaw_rad": -3.13},
            {"time_s": 1.0, "leader_x_m": 0.0, "leader_y_m": 0.0,
             "follower_x_m": 0.0, "follower_y_m": -0.8,
             "leader_vx_map_ms": 0.0, "leader_vy_map_ms": 1.0,
             "follower_vx_map_ms": 0.0, "follower_vy_map_ms": 0.7,
             "leader_yaw_rad": 0.0, "follower_yaw_rad": 0.2},
        ]

        metrics = module.analyze_rows(rows)

        self.assertAlmostEqual(metrics["full_distance_mae_m"], 0.15)
        self.assertAlmostEqual(metrics["full_yaw_rms_rad"],
                               ((0.023185307179586445 ** 2 + 0.2 ** 2) / 2) ** 0.5)
        self.assertAlmostEqual(metrics["full_velocity_mae_mps"], 0.25)

    def test_declared_chapter_groups_have_exactly_three_trials(self):
        self.assertEqual(len(module.CHAPTER_GROUPS["experiment_1_homogeneity"]), 10)
        for experiment_groups in module.CHAPTER_GROUPS.values():
            for group in experiment_groups:
                self.assertEqual(len(group["trials"]), 3)


if __name__ == "__main__":
    unittest.main()
