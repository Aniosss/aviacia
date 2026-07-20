from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / "config" / "pid_profiles" / "g011_baseline_headwind_final_bias_train_v1.json"
FROZEN = "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class G011BaselineHeadwindFinalBiasTrainTests(unittest.TestCase):
    def test_candidate_is_train_only_and_label_forbidden(self) -> None:
        payload = json.loads(PROFILES.read_text(encoding="utf-8"))
        contract = payload["selection_contract"]

        self.assertTrue(contract["diagnostic_only"])
        self.assertTrue(contract["training_only"])
        self.assertFalse(contract["coverage_only"])
        self.assertTrue(contract["pid_label_forbidden"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertTrue(contract["requires_three_replicas_before_promotion"])

    def test_candidate_is_the_single_offline_leader(self) -> None:
        candidate = json.loads(PROFILES.read_text(encoding="utf-8"))["profiles"][0]
        self.assertEqual(candidate["base_config"], FROZEN)
        self.assertEqual(
            candidate["overrides"],
            {
                "geometric_profile_ils_blend": 0.35,
                "intercept_approach_vertical_blend_distance_m": 3000.0,
                "approach_pitch_base_deg": -0.95,
                "glideslope_vs_gain": 0.75,
                "pitch_rate_damping_gain": 0.4,
            },
        )


if __name__ == "__main__":
    unittest.main()
