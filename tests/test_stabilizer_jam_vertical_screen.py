from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCREEN = ROOT / "config/pid_profiles/g011_stabilizer_jam_vertical_screen_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class StabilizerJamVerticalScreenTests(unittest.TestCase):
    def test_screen_is_diagnostic_and_has_a_narrow_override_surface(self) -> None:
        payload = json.loads(SCREEN.read_text(encoding="utf-8"))
        profiles = payload["profiles"]

        self.assertEqual(payload["base_profile"], "frozen_identity_compare")
        self.assertEqual(
            [profile["name"] for profile in profiles],
            [
                "frozen_identity_compare",
                "stabilizer_jam_vs_soft_090",
                "stabilizer_jam_vs_soft_090_damped",
            ],
        )
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertTrue(all(profile["base_config"] == FROZEN for profile in profiles))

        allowed = {
            "geometric_profile_ils_blend",
            "glideslope_vs_gain",
            "pitch_attitude_damping_gain",
            "pitch_rate_damping_gain",
            "vertical_accel_damping_gain_deg_per_mps2",
            "vertical_accel_damping_filter_tau_s",
            "vertical_accel_damping_max_abs_deg",
        }
        for profile in profiles:
            self.assertTrue(set(profile["overrides"]) <= allowed)

        self.assertEqual(profiles[1]["overrides"], {"glideslope_vs_gain": 0.9})
        self.assertLessEqual(profiles[2]["overrides"]["vertical_accel_damping_max_abs_deg"], 0.5)


if __name__ == "__main__":
    unittest.main()
