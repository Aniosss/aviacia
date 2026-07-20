from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "approach_closed_loop_pitch_energy_hold_local_vs_matched_probe_v6.json"


class LocalVsMatchedV6ManifestTests(unittest.TestCase):
    def test_v6_changes_only_the_prearm_stability_maximum(self) -> None:
        payload = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        profiles = payload["profiles"]

        self.assertEqual(payload["supersedes"], "approach_closed_loop_pitch_energy_hold_local_vs_matched_probe_v5.json")
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertEqual(len(profiles), 3)
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertTrue(all(profile["overrides"] == {"system_id_pitch_pulse_stability_max_distance_m": 8800.0} for profile in profiles))
        self.assertTrue(all("matched_" in profile["base_config"] for profile in profiles))


if __name__ == "__main__":
    unittest.main()
