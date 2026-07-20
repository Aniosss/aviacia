from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config/pid_profiles/development_engine_mild_final_vs_tracking_live_screen_v1.json"


class DevelopmentEngineMildFinalVsTrackingLiveScreenTests(unittest.TestCase):
    def test_changes_only_measured_final_authority_and_vs_tracking(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertEqual(contract["dataset_role"], "development_only")
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["reference_agreement_required"])

        profile = payload["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertEqual(
            profile["overrides"],
            {
                "glideslope_vs_error_gain_near_mps_per_dot": 1.7,
                "glideslope_vs_gain": 1.08,
            },
        )


if __name__ == "__main__":
    unittest.main()
