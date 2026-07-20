from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PLAN = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "direct_yoke_observer_seed_heldout_validation_v1.json"
SCENARIO = ROOT / "config" / "scenario_sets" / "diagnostics" / "g011_level_inner_pitch_nominal_v3.json"


class DirectYokeObserverSeedHeldoutValidationTests(unittest.TestCase):
    def test_validation_is_new_seed_and_remains_diagnostic_only(self) -> None:
        plan = json.loads(PLAN.read_text(encoding="utf-8"))
        scenario = json.loads(SCENARIO.read_text(encoding="utf-8"))
        self.assertTrue(plan["selection_contract"]["diagnostic_only"])
        self.assertFalse(plan["selection_contract"]["training_label_allowed"])
        self.assertFalse(plan["selection_contract"]["pid_gain_change_allowed"])
        self.assertTrue(plan["selection_contract"]["requires_fresh_negative_zero_positive_traces"])
        self.assertTrue(plan["execution"]["xplane_reboot_forbidden"])
        self.assertEqual(["negative", "zero", "positive"], [item["arm"] for item in plan["runs"]])
        self.assertEqual(2026071919, scenario[0]["random_seed"])
        self.assertEqual("inner_pitch_observer_seed_heldout_validation", scenario[0]["dataset_role"])


if __name__ == "__main__":
    unittest.main()
