from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "stabilizer_tch_vertical095_accel_damping_replay_v1.json"


class StabilizerTchVertical095AccelDampingReplayTests(unittest.TestCase):
    def test_screen_varies_only_bounded_vertical_acceleration_damping(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in payload["profiles"]}
        control = profiles["stabilizer_tch_vertical095_control"]

        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])
        self.assertEqual(payload["selection_contract"]["tunable_pid_parameter_count"], 1)

        for name, gain in (
            ("stabilizer_tch_vertical095_accel_damping_010", 0.1),
            ("stabilizer_tch_vertical095_accel_damping_020", 0.2),
        ):
            candidate = profiles[name]
            changed = {
                key: value
                for key, value in candidate["overrides"].items()
                if control["overrides"].get(key) != value
            }
            self.assertEqual(
                changed,
                {
                    "vertical_accel_damping_gain_deg_per_mps2": gain,
                    "vertical_accel_damping_filter_tau_s": 0.25,
                    "vertical_accel_damping_max_abs_deg": 0.5,
                },
            )


if __name__ == "__main__":
    unittest.main()
