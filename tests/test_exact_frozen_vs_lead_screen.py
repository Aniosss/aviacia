from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FROZEN = ROOT / "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json"
MANIFEST = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/baseline_vs_lead_exact_frozen_screen_v1.json"


class ExactFrozenVsLeadScreenTests(unittest.TestCase):
    def test_candidate_has_exact_parent_and_only_one_sided_vs_lead_settings(self) -> None:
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
                "approach_vs_lead_enabled": True,
                "approach_vs_lead_time_s": 0.25,
                "approach_vs_lead_max_correction_mps": 0.35,
            },
        )
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
