from __future__ import annotations

import unittest

from scripts.probe_xppython_spawn_reproducibility import (
    compare_replicas,
    median_summary,
    spawn_overrides,
)


class SpawnReproducibilityProbeTests(unittest.TestCase):
    def test_spawn_overrides_keep_probe_running_and_accept_lock(self) -> None:
        self.assertEqual(
            spawn_overrides(15.0),
            {"pause_after_spawn": False, "post_spawn_velocity_lock_s": 15.0},
        )
        self.assertEqual(spawn_overrides(-2.0)["post_spawn_velocity_lock_s"], 0.0)
        self.assertEqual(spawn_overrides(None), {"pause_after_spawn": False})

    def test_spawn_overrides_accept_coherent_lock_trim(self) -> None:
        self.assertEqual(
            spawn_overrides(15.0, 0.0, -4.0),
            {
                "pause_after_spawn": False,
                "post_spawn_velocity_lock_s": 15.0,
                "post_spawn_velocity_lock_pitch_deg": 0.0,
                "post_spawn_velocity_lock_vertical_speed_mps": -4.0,
            },
        )

    def test_median_summary_uses_only_requested_tail(self) -> None:
        records = [
            {"distance_to_threshold_m": 100.0, "lateral_deviation_m": 1.0, "ias_kt": 150.0, "vertical_speed_mps": -2.0, "pitch_deg": 5.0, "roll_deg": 0.0, "heading_deg": 75.0, "p_deg_s": 0.0, "q_deg_s": -0.1, "r_deg_s": 0.1, "yoke_pitch_ratio": 0.0, "elevator_trim_ratio": 0.0},
            {"distance_to_threshold_m": 90.0, "lateral_deviation_m": 3.0, "ias_kt": 151.0, "vertical_speed_mps": -3.0, "pitch_deg": 6.0, "roll_deg": 1.0, "heading_deg": 76.0, "p_deg_s": 0.1, "q_deg_s": 0.0, "r_deg_s": 0.2, "yoke_pitch_ratio": 0.1, "elevator_trim_ratio": 0.1},
            {"distance_to_threshold_m": 80.0, "lateral_deviation_m": 5.0, "ias_kt": 152.0, "vertical_speed_mps": -4.0, "pitch_deg": 7.0, "roll_deg": 2.0, "heading_deg": 77.0, "p_deg_s": 0.2, "q_deg_s": 0.1, "r_deg_s": 0.3, "yoke_pitch_ratio": 0.2, "elevator_trim_ratio": 0.2},
        ]

        summary = median_summary(records, 2)

        self.assertEqual(summary["tail_samples"], 2)
        self.assertEqual(summary["distance_to_threshold_m"], 85.0)
        self.assertEqual(summary["lateral_deviation_m"], 4.0)
        self.assertAlmostEqual(summary["p_deg_s"], 0.15)

    def test_compare_replicas_reports_field_spans(self) -> None:
        replicas = [
            {"ok": True, "summary": {"distance_to_threshold_m": 100.0, "lateral_deviation_m": 2.0, "ias_kt": 150.0, "vertical_speed_mps": -3.0, "pitch_deg": 6.0, "roll_deg": 1.0, "heading_deg": 75.0, "yoke_pitch_ratio": 0.0, "elevator_trim_ratio": 0.0}},
            {"ok": True, "summary": {"distance_to_threshold_m": 104.0, "lateral_deviation_m": -1.0, "ias_kt": 151.0, "vertical_speed_mps": -2.0, "pitch_deg": 5.0, "roll_deg": 2.0, "heading_deg": 76.0, "yoke_pitch_ratio": 0.1, "elevator_trim_ratio": 0.2}},
        ]

        result = compare_replicas(replicas)

        self.assertTrue(result["all_captured"])
        self.assertEqual(result["spans"]["distance_to_threshold_m"], 4.0)
        self.assertEqual(result["spans"]["lateral_deviation_m"], 3.0)


if __name__ == "__main__":
    unittest.main()
