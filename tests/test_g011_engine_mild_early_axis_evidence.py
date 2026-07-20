from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONTRACT = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_asymmetry_mild_early_axis_evidence.json"


class G011EngineMildEarlyAxisEvidenceTests(unittest.TestCase):
    def test_candidate_is_fixed_and_rejected_when_independent_coverage_fails(self) -> None:
        payload = json.loads(CONTRACT.read_text(encoding="utf-8"))
        selection = payload["selection_contract"]
        self.assertTrue(selection["require_strict_tz"])
        self.assertTrue(selection["requires_strict_tz"])
        self.assertTrue(selection["requires_reference_agreement"])
        self.assertTrue(selection["requires_three_replicas_per_seed"])
        self.assertTrue(selection["requires_two_independent_seeds"])
        self.assertTrue(selection["per_scenario_pid_forbidden"])

        candidate = payload["candidate"]
        config = ROOT / candidate["config"]
        self.assertEqual(candidate["config_sha256"], hashlib.sha256(config.read_bytes()).hexdigest())
        self.assertEqual(candidate["fixed_overrides"], {
            "final_axis_convergence_distance_m": 10500.0,
            "final_axis_convergence_max_lateral_m": 260.0,
            "final_axis_convergence_heading_error_deg": 6.0,
            "final_axis_convergence_blend_weight": 0.7,
        })
        self.assertEqual(
            candidate["source_profiles"],
            {
                "tz_three_group_pilot40_v3_engine_calibrated_train_0018": "engine_mild_left_axis_10500_wide_gate_blend70",
                "tz_three_group_pilot40_v3_engine_calibrated_train_0022": "engine_asymmetry_mild_early_axis_v1",
            },
        )
        self.assertEqual(len(payload["source_evidence"]), 2)
        self.assertTrue(all(item["accepted_replicas"] == 3 for item in payload["source_evidence"]))
        self.assertEqual(selection["library_route_status"], "coverage_rejected")
        coverage = payload["coverage_validation"]
        self.assertEqual(coverage["status"], "rejected")
        self.assertEqual(coverage["random_seed"], 2026071332)
        self.assertEqual(coverage["accepted_replicas"], 0)
        self.assertEqual(coverage["rejection_reason"], "controller_abort:unstable_lateral_deviation")
        self.assertGreater(coverage["representative_abort_distance_to_threshold_m"], 2500.0)


if __name__ == "__main__":
    unittest.main()
