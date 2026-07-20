from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PATH = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "level_intercept_direct_yoke_probe_v1.json"


class LevelInterceptDirectYokeProbeManifestTests(unittest.TestCase):
    def test_is_a_matched_diagnostic_only_level_intercept_pair(self) -> None:
        payload = json.loads(PATH.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertTrue(contract["requires_inner_loop_stationarity_review"])

        negative, positive = payload["profiles"]
        left = negative["overrides"]
        right = positive["overrides"]
        self.assertEqual(left["intercept_follow_geometric_glideslope"], False)
        self.assertEqual(left["intercept_max_distance_m"], 0.0)
        self.assertTrue(left["system_id_pitch_pulse_allow_intercept_attitude_hold"])
        self.assertFalse(left["system_id_pitch_pulse_allow_approach"])
        self.assertTrue(left["system_id_direct_yoke_pulse_enabled"])
        self.assertTrue(left["plugin.manual_test_direct_yoke_enabled"])
        self.assertEqual(left["system_id_direct_yoke_pulse_amplitude_ratio"], -0.02)
        self.assertEqual(right["system_id_direct_yoke_pulse_amplitude_ratio"], 0.02)
        self.assertLessEqual(left["system_id_direct_yoke_pulse_max_abs_ratio"], 0.05)
        ignored = {"system_id_direct_yoke_pulse_amplitude_ratio"}
        self.assertEqual(
            {key: value for key, value in left.items() if key not in ignored},
            {key: value for key, value in right.items() if key not in ignored},
        )


if __name__ == "__main__":
    unittest.main()
