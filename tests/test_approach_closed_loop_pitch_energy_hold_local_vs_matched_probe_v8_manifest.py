from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "approach_closed_loop_pitch_energy_hold_local_vs_matched_probe_v8.json"


class LocalVsMatchedV8ManifestTests(unittest.TestCase):
    def test_v8_changes_only_the_diagnostic_prehold(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        profiles = payload["profiles"]

        self.assertEqual(payload["supersedes"], "approach_closed_loop_pitch_energy_hold_local_vs_matched_probe_v7.json")
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["pid_gain_change_allowed"])
        self.assertEqual(len(profiles), 3)
        self.assertEqual(
            [profile["name"].rsplit("matched_", 1)[-1] for profile in profiles],
            ["negative_v8", "positive_v8", "zero_v8"],
        )
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertTrue(all("g152_approach_local_vs_matched_v6_full_live" in profile["base_config"] for profile in profiles))
        self.assertTrue(all(profile["overrides"] == {"system_id_pitch_pulse_hold_pre_s": 1.0} for profile in profiles))


if __name__ == "__main__":
    unittest.main()
