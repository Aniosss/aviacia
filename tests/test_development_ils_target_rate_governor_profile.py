from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config" / "pid_profiles" / "development_ils_target_rate_governor_replay_v1.json"


class DevelopmentIlsTargetRateGovernorProfileTests(unittest.TestCase):
    def test_is_offline_only_and_changes_only_the_existing_governor(self) -> None:
        payload = json.loads(PROFILE.read_text(encoding="utf-8"))

        contract = payload["selection_contract"]
        self.assertEqual(contract["dataset_role"], "development_only")
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["pilot40_outcome_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["live_screen_allowed"])

        control, candidate = payload["profiles"]
        self.assertEqual(control["overrides"], {})
        self.assertEqual(
            candidate["overrides"],
            {
                "approach_target_vs_governor_enabled": True,
                "approach_target_vs_rate_limit_mps2": 0.35,
            },
        )
        self.assertEqual(candidate["base_config"], control["base_config"])


if __name__ == "__main__":
    unittest.main()
