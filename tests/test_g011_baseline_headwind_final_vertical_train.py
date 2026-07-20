from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCENARIO = ROOT / "config" / "scenario_sets" / "g011_baseline_headwind_handoff_train_v1" / "suite.json"
PROFILES = ROOT / "config" / "pid_profiles" / "g011_baseline_headwind_final_vertical_train_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class G011BaselineHeadwindFinalVerticalTrainTests(unittest.TestCase):
    def test_candidate_remains_train_only_and_label_forbidden(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]

        self.assertTrue(contract["diagnostic_only"])
        self.assertTrue(contract["training_only"])
        self.assertFalse(contract["coverage_only"])
        self.assertTrue(contract["pid_label_forbidden"])
        self.assertTrue(contract["requires_independent_coverage_validation"])
        self.assertTrue(contract["requires_three_replicas_before_promotion"])

    def test_candidate_changes_only_the_pre_ranked_vertical_law_fields(self) -> None:
        scenario = json.loads(SCENARIO.read_text(encoding="utf-8"))[0]
        candidate = json.loads(PROFILES.read_text(encoding="utf-8"))["profiles"][0]

        self.assertEqual(scenario["dataset_split"], "train")
        self.assertEqual(scenario["supervision_role"], "diagnostic_only")
        self.assertEqual(candidate["base_config"], FROZEN)
        self.assertEqual(
            candidate["overrides"],
            {
                "geometric_profile_ils_blend": 0.35,
                "intercept_approach_vertical_blend_distance_m": 3000.0,
                "glideslope_vs_gain": 0.9,
                "pitch_rate_damping_gain": 0.32,
            },
        )


if __name__ == "__main__":
    unittest.main()
