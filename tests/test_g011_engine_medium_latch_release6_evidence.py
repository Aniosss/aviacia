from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector


ROOT = Path(__file__).resolve().parents[1]
CONTRACT = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_asymmetry_medium_k01_latch_release6_evidence.json"


class G011EngineMediumLatchReleaseEvidenceTests(unittest.TestCase):
    def test_evidence_freezes_one_shared_medium_engine_controller_across_two_seeds(self) -> None:
        payload = json.loads(CONTRACT.read_text(encoding="utf-8"))
        selection = payload["selection_contract"]
        self.assertTrue(selection["require_strict_tz"])
        self.assertTrue(selection["requires_reference_agreement"])
        self.assertTrue(selection["requires_three_replicas_per_seed"])
        self.assertTrue(selection["requires_two_independent_seeds"])
        self.assertTrue(selection["per_scenario_pid_forbidden"])
        self.assertEqual("frozen_pending_second_label_with_same_config", selection["library_route_status"])

        candidate = payload["candidate"]
        config = ROOT / candidate["config"]
        self.assertEqual(candidate["config_sha256"], hashlib.sha256(config.read_bytes()).hexdigest())
        self.assertEqual(
            candidate["fixed_overrides"],
            {
                "final_axis_convergence_latch_capture_lateral_m": 3.0,
                "final_axis_convergence_latch_release_lateral_m": 6.0,
            },
        )
        AdaptiveGainVector.from_mapping(candidate["gain_vector"])

        evidence = payload["source_evidence"]
        self.assertEqual({item["random_seed"] for item in evidence}, {2026071322, 2026071324})
        self.assertTrue(all(item["accepted_replicas"] == 3 for item in evidence))
        self.assertTrue(all(item["reference_agreement_failures"] == 0 for item in evidence))


if __name__ == "__main__":
    unittest.main()
