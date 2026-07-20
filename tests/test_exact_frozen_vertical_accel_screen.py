from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FROZEN = ROOT / "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json"
MANIFEST = (
    ROOT
    / "config/pid_profiles/tz_five_group_pilot40_v1/"
    "baseline_vertical_accel_damping_exact_frozen_screen_v1.json"
)


class ExactFrozenVerticalAccelScreenTests(unittest.TestCase):
    def test_candidate_has_exact_parent_and_only_bounded_accel_damping(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]

        self.assertEqual(
            profile["base_config"],
            "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json",
        )
        self.assertEqual(
            hashlib.sha256(FROZEN.read_bytes()).hexdigest(),
            "ca38d20b4ba90c5cd88410da66efa762e14a8304c748bafecb527e6e606d0f6d",
        )
        self.assertEqual(
            profile["overrides"],
            {
                "vertical_accel_damping_gain_deg_per_mps2": 0.2,
                "vertical_accel_damping_filter_tau_s": 0.25,
                "vertical_accel_damping_max_abs_deg": 0.5,
            },
        )
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
