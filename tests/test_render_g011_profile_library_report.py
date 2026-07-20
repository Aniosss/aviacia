from __future__ import annotations

import unittest

from scripts.render_g011_profile_library_report import render


class RenderG011ProfileLibraryReportTests(unittest.TestCase):
    def test_engine_mild_and_severe_rows_use_their_own_routes(self) -> None:
        library = {
            "profiles": [
                {"profile_id": "baseline_frozen_identity", "fault_group": "nominal", "config": "baseline.json", "status": "frozen"},
                {"profile_id": "stabilizer_bias_all_bounded_k_04", "fault_group": "stabilizer_bias", "config": "stab.json", "status": "frozen"},
                {"profile_id": "engine_mild_profile", "fault_group": "engine_asymmetry", "config": "mild.json", "status": "mild_status"},
                {"profile_id": "engine_severe_profile", "fault_group": "engine_asymmetry", "config": "severe.json", "status": "severe_status"},
            ]
        }
        routing = {
            "routes": [
                {"id": "nominal_baseline", "controller_config": "baseline.json"},
                {"id": "stabilizer_all_k04", "controller_config": "stab.json"},
                {
                    "id": "engine_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation",
                    "controller_config": "mild.json",
                },
                {"id": "engine_severe_k04_smooth_guard_v1", "controller_config": "severe.json"},
            ]
        }

        rendered = render(library, routing)

        self.assertIn("Mild loss, left or right engine | `mild.json` | mild_status", rendered)
        self.assertIn("Severe loss, left or right engine | `severe.json` | severe_status", rendered)
        self.assertNotIn("No route; fail closed", rendered)
        self.assertIn("Legacy Profile-Provenance Evidence", rendered)
        self.assertIn("not five-group acceptance evidence", rendered)
        self.assertIn("Coverage suite: `30`", rendered)
        self.assertIn("nose_gear: jam/limitation during rollout", rendered)
        self.assertIn("reverse: thrust/reverse degradation during rollout", rendered)


if __name__ == "__main__":
    unittest.main()
