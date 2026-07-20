from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_mild_crosswind_terminal_ils_screen_v24.json"


class EngineMildCrosswindTerminalIlsV24Tests(unittest.TestCase):
    def test_candidate_changes_only_the_bounded_terminal_reference(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["pid_gain_change_allowed"])

        candidate = {profile["name"]: profile for profile in payload["profiles"]}["engine_mild_crosswind_v24_terminal_ils011"]
        self.assertEqual(
            candidate["overrides"],
            {
                "geometric_profile_ils_final_blend": 0.11,
                "geometric_profile_ils_final_blend_start_distance_m": 900.0,
                "geometric_profile_ils_final_blend_full_distance_m": 250.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
