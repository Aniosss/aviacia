from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "g215_stabilizer_high_path_recovery_source_replay_v1.json"
)


class G215StabilizerHighPathRecoverySourceReplayTests(unittest.TestCase):
    def test_replay_is_offline_only_and_changes_only_director_enablement(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        self.assertTrue(payload["selection_contract"]["offline_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        self.assertEqual(profiles["recorded_g214_configuration"]["overrides"], {})
        self.assertEqual(
            profiles["recovery_disabled_only_in_approach"]["overrides"],
            {"intercept_capture_high_path_recovery_apply_in_approach": False},
        )
        self.assertEqual(
            profiles["recovery_director_disabled"]["overrides"],
            {"intercept_capture_high_path_recovery_enabled": False},
        )
        self.assertEqual(profiles["recorded_g213_configuration"]["overrides"], {})
        self.assertEqual(
            profiles["g213_recovery_disabled_only_in_approach"]["overrides"],
            {"intercept_capture_high_path_recovery_apply_in_approach": False},
        )
        self.assertEqual(
            profiles["g213_recovery_director_disabled"]["overrides"],
            {"intercept_capture_high_path_recovery_enabled": False},
        )
        for profile in profiles.values():
            self.assertNotIn("pid", profile["overrides"])
            self.assertNotIn("geometric_profile_altitude_bias_m", profile["overrides"])
            self.assertNotIn("geometric_profile_ils_blend", profile["overrides"])


if __name__ == "__main__":
    unittest.main()
