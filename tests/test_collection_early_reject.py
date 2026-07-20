import unittest

from scripts.collect_xppython_scenarios import _early_reject_reason


class EarlyRejectDistanceGateTests(unittest.TestCase):
    def _reason(self, *, distance_m: float, max_distance_m: float) -> str | None:
        return _early_reject_reason(
            elapsed_after_spawn_s=90.0,
            distance_m=distance_m,
            radio_altitude_m=400.0,
            ground_speed_mps=70.0,
            wow=0,
            hdef_dots=0.0,
            gerr_m=200.0,
            lateral_deviation_m=0.0,
            initial_lateral_deviation_m=0.0,
            ias_mps=70.0,
            vertical_speed_mps=-3.0,
            early_reject_after_s=60.0,
            early_reject_min_distance_m=3000.0,
            early_reject_max_distance_m=max_distance_m,
            early_reject_max_abs_hdef=0.0,
            early_reject_max_abs_gerr_m=140.0,
            early_reject_min_ias_mps=0.0,
            early_reject_max_ias_mps=0.0,
            early_reject_max_abs_vs_mps=0.0,
            early_reject_large_lateral_min_start_m=0.0,
            early_reject_large_lateral_min_progress_ratio=0.0,
        )

    def test_defers_geometric_reject_before_final_capture_region(self) -> None:
        self.assertIsNone(self._reason(distance_m=18_000.0, max_distance_m=12_000.0))

    def test_rejects_geometric_error_inside_final_capture_region(self) -> None:
        self.assertEqual(
            self._reason(distance_m=11_000.0, max_distance_m=12_000.0),
            "early_reject:gerr_abs_ge_140_m",
        )

    def test_zero_max_distance_preserves_existing_behavior(self) -> None:
        self.assertEqual(
            self._reason(distance_m=18_000.0, max_distance_m=0.0),
            "early_reject:gerr_abs_ge_140_m",
        )


if __name__ == "__main__":
    unittest.main()
