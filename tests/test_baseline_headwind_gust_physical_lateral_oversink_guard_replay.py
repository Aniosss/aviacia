from __future__ import annotations

import json
from pathlib import Path
import unittest


class PhysicalLateralOversinkGuardManifestTests(unittest.TestCase):
    def test_profile_is_diagnostic_and_only_enables_existing_intercept_arrest_shield(self) -> None:
        manifest_path = Path(
            "config/pid_profiles/tz_five_group_pilot40_v1/"
            "baseline_headwind_gust_physical_lateral_oversink_guard_replay_v1.json"
        )
        payload = json.loads(manifest_path.read_text(encoding="utf-8"))

        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])

        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        candidate = profiles["physical_lateral_gate_100m_intercept_oversink_guard"]
        self.assertEqual(candidate["overrides"]["intercept_lateral_arm_m"], 100.0)
        self.assertTrue(candidate["overrides"]["intercept_geometric_oversink_guard_enabled"])
        self.assertEqual(candidate["overrides"]["intercept_geometric_oversink_guard_max_descent_mps"], 4.9)
        self.assertEqual(candidate["overrides"]["intercept_geometric_oversink_guard_max_pitch_deg"], 1.5)


if __name__ == "__main__":
    unittest.main()
