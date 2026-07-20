from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config/pid_profiles/development_engine_mild_ils_geometry_reference_live_screen_v1.json"


class DevelopmentEngineMildIlsGeometryReferenceLiveScreenTests(unittest.TestCase):
    def test_is_reference_only_and_non_promotable(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertEqual(contract["dataset_role"], "development_only")
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertEqual(contract["allowed_change_family"], "geometric_reference_only")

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
                "geometric_profile_glideslope_deg": 3.109,
                "geometric_profile_altitude_bias_m": -3.728,
            },
        )


if __name__ == "__main__":
    unittest.main()
