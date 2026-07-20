from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PATH = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "level_intercept_direct_yoke_probe_v2.json"


class LevelInterceptDirectYokeProbeV2ManifestTests(unittest.TestCase):
    def test_has_matched_negative_zero_positive_diagnostic_arms(self) -> None:
        payload = json.loads(PATH.read_text(encoding="utf-8"))
        self.assertTrue(payload["selection_contract"]["requires_matched_negative_zero_positive_traces"])
        negative, control, positive = payload["profiles"]
        left = negative["overrides"]
        middle = control["overrides"]
        right = positive["overrides"]
        self.assertEqual(left["system_id_direct_yoke_pulse_amplitude_ratio"], -0.04)
        self.assertEqual(middle["system_id_direct_yoke_pulse_amplitude_ratio"], 0.0)
        self.assertEqual(right["system_id_direct_yoke_pulse_amplitude_ratio"], 0.04)
        self.assertEqual(left["system_id_pitch_pulse_duration_s"], 1.5)
        self.assertLessEqual(left["system_id_direct_yoke_pulse_max_abs_ratio"], 0.05)
        self.assertTrue(middle["system_id_direct_yoke_zero_control_enabled"])
        self.assertNotIn("system_id_direct_yoke_zero_control_enabled", left)
        self.assertNotIn("system_id_direct_yoke_zero_control_enabled", right)
        ignored = {
            "system_id_direct_yoke_pulse_amplitude_ratio",
            "system_id_direct_yoke_zero_control_enabled",
        }
        self.assertEqual(
            {key: value for key, value in left.items() if key not in ignored},
            {key: value for key, value in middle.items() if key not in ignored},
        )
        self.assertEqual(
            {key: value for key, value in left.items() if key not in ignored},
            {key: value for key, value in right.items() if key not in ignored},
        )


if __name__ == "__main__":
    unittest.main()
