from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config/pid_profiles/development_engine_mild_near_gs_integral_live_screen_v1.json"


class DevelopmentEngineMildNearGsIntegralLiveScreenTests(unittest.TestCase):
    def test_is_development_only_and_the_integral_is_bounded(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertEqual(contract["dataset_role"], "development_only")
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["reference_agreement_required"])

        profile = payload["profiles"][0]
        overrides = profile["overrides"]
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json",
        )
        self.assertEqual(overrides["glideslope_vs_error_gain_near_mps_per_dot"], 1.7)
        self.assertTrue(overrides["approach_vs_integral_enabled"])
        self.assertEqual(overrides["approach_vs_integral_start_distance_m"], 3000.0)
        self.assertEqual(overrides["approach_vs_integral_stop_distance_m"], 100.0)
        self.assertEqual(overrides["approach_vs_integral_limit_m"], 10.0)
        self.assertEqual(overrides["approach_vs_integral_max_abs_pitch_deg"], 0.12)
        self.assertEqual(overrides["approach_vs_integral_deadband_mps"], 0.1)


if __name__ == "__main__":
    unittest.main()
