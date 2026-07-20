from __future__ import annotations

import unittest

from scripts.make_fault_counterfactual import make_fault_off_counterfactual


class FaultCounterfactualTests(unittest.TestCase):
    def test_removes_only_fault_injection_and_marks_diagnostic(self) -> None:
        source = {
            "name": "tz_five_group_v1_train_0016",
            "random_seed": 2026071217,
            "weather": {"wind_speed_kt": 8.6},
            "fault_category": "gear",
            "dataset_role": "optimization_label",
            "faults": {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"},
        }

        actual = make_fault_off_counterfactual(source)

        self.assertEqual(actual["weather"], source["weather"])
        self.assertEqual(actual["random_seed"], source["random_seed"])
        self.assertEqual(actual["faults"], {"enabled": [], "events": []})
        self.assertEqual(actual["fault_category"], "nominal_counterfactual")
        self.assertEqual(actual["dataset_role"], "diagnostic_only")
        self.assertEqual(actual["counterfactual_of"]["faults"], source["faults"])
        self.assertEqual(source["faults"]["enabled"], ["gear_misconfig"])


if __name__ == "__main__":
    unittest.main()
