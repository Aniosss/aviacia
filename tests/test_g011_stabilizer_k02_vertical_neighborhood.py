from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_k02_vertical_neighborhood_v1" / "manifest.json"
VERTICAL_KEYS = {
    "glideslope_error_gain",
    "geometric_profile_gain",
    "vertical_speed_tracking_gain",
}


class G011StabilizerK02VerticalNeighborhoodTests(unittest.TestCase):
    def test_screen_is_local_diagnostic_and_only_changes_vertical_k(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]
        center = manifest["candidates"][0]["gain_vector"]

        self.assertEqual(manifest["search_kind"], "local_bounded_neighborhood")
        self.assertEqual(manifest["base_profile"], "frozen_center")
        self.assertEqual(set(manifest["tunable_keys"]), VERTICAL_KEYS)
        self.assertEqual(contract["tunable_pid_parameter_count"], 3)
        self.assertTrue(contract["diagnostic_only"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(all(profile["diagnostic_only"] for profile in manifest["profiles"]))
        for candidate in manifest["candidates"][1:]:
            for key, value in candidate["gain_vector"].items():
                if key not in VERTICAL_KEYS:
                    self.assertEqual(value, center[key])


if __name__ == "__main__":
    unittest.main()
