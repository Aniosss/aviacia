from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config/pid_profiles/development_engine_mild_final_axis_latch_window_live_screen_v1.json"


class DevelopmentEngineMildFinalAxisLatchWindowLiveScreenTests(unittest.TestCase):
    def test_changes_only_the_lateral_latch_hysteresis(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertEqual(contract["dataset_role"], "development_only")
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertEqual(contract["allowed_change_family"], "final_axis_centerline_latch_window_only")
        self.assertTrue(contract["reference_agreement_required"])

        profile = payload["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json",
        )
        self.assertEqual(
            profile["overrides"],
            {
                "final_axis_convergence_latch_capture_lateral_m": 3.0,
                "final_axis_convergence_latch_release_lateral_m": 4.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
