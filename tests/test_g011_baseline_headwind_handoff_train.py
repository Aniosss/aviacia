from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SUITE = ROOT / "config" / "scenario_sets" / "g011_baseline_headwind_handoff_train_v1" / "suite.json"
PROFILES = ROOT / "config" / "pid_profiles" / "g011_baseline_headwind_handoff_reference_train_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class G011BaselineHeadwindHandoffTrainTests(unittest.TestCase):
    def test_train_case_is_nominal_and_separate_from_coverage_seed(self) -> None:
        scenario = json.loads(SUITE.read_text(encoding="utf-8"))[0]

        self.assertEqual(scenario["dataset_split"], "train")
        self.assertEqual(scenario["dataset_role"], "bounded_handoff_repair_screen")
        self.assertEqual(scenario["supervision_role"], "diagnostic_only")
        self.assertEqual(scenario["faults"]["enabled"], [])
        self.assertEqual(scenario["fault_category"], "nominal")
        self.assertNotEqual(scenario["random_seed"], 2026071501)
        self.assertEqual(scenario["weather"]["wind_dir_deg"], 75.079)
        self.assertEqual(scenario["weather"]["wind_speed_kt"], 10.0)
        self.assertEqual(scenario["weather"]["gust_kt"], 2.0)

    def test_candidate_is_bounded_to_reference_and_handoff(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertTrue(payload["selection_contract"]["training_only"])
        self.assertTrue(payload["selection_contract"]["pid_label_forbidden"])
        self.assertTrue(payload["selection_contract"]["requires_independent_coverage_validation"])

        control, candidate = payload["profiles"]
        self.assertEqual(control["base_config"], FROZEN)
        self.assertEqual(control["overrides"], {})
        self.assertEqual(candidate["base_config"], FROZEN)
        self.assertEqual(
            candidate["overrides"],
            {
                "geometric_profile_ils_blend": 0.35,
                "intercept_approach_vertical_blend_distance_m": 3000.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
