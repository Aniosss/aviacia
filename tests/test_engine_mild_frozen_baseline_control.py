from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/engine_mild_frozen_baseline_control_v1.json"
BASELINE = "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json"


class EngineMildFrozenBaselineControlTests(unittest.TestCase):
    def test_is_a_fixed_diagnostic_control_arm(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))

        self.assertEqual(payload["base_profile"], "frozen_baseline_engine_fault_control")
        self.assertEqual(payload["baseline_config"], BASELINE)
        self.assertEqual(len(payload["profiles"]), 1)

        profile = payload["profiles"][0]
        self.assertEqual(profile["config"], BASELINE)
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertFalse(profile["training_label_allowed"])
        self.assertFalse(profile["routing_promotion_allowed"])

        contract = payload["selection_contract"]
        self.assertTrue(contract["require_strict_tz"])
        self.assertTrue(contract["require_three_replicas"])
        self.assertTrue(contract["require_reference_agreement"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["routing_promotion_allowed"])
        self.assertFalse(contract["per_scenario_tuning_allowed"])


if __name__ == "__main__":
    unittest.main()
