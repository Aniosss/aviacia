from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector


ROOT = Path(__file__).resolve().parents[1]
CONTRACT = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "engine_asymmetry_severe_k04_smooth_guard_promotion.json"


class G011EngineSevereProfilePromotionTests(unittest.TestCase):
    def test_contract_requires_two_strict_seed_batches_and_immutable_config(self) -> None:
        payload = json.loads(CONTRACT.read_text(encoding="utf-8"))
        selection = payload["selection_contract"]
        self.assertTrue(selection["require_strict_tz"])
        self.assertTrue(selection["requires_reference_agreement"])
        self.assertTrue(selection["requires_three_replicas_per_seed"])
        self.assertTrue(selection["requires_two_independent_seeds"])
        self.assertTrue(selection["per_scenario_pid_forbidden"])

        candidate = payload["candidate"]
        config = ROOT / candidate["config"]
        self.assertTrue(config.is_file())
        self.assertEqual(candidate["config_sha256"], hashlib.sha256(config.read_bytes()).hexdigest())
        AdaptiveGainVector.from_mapping(candidate["gain_vector"])
        self.assertEqual(payload["candidates"], [{
            "candidate_id": candidate["candidate_id"],
            "gain_vector": candidate["gain_vector"],
            "config_sha256": candidate["config_sha256"],
            "requires_reference_agreement": True,
            "live_switching_allowed": False,
        }])

        evidence = payload["source_evidence"]
        self.assertEqual(len(evidence), 2)
        self.assertEqual({item["random_seed"] for item in evidence}, {2026071325, 2026071326})
        self.assertTrue(all(item["accepted_replicas"] == 3 for item in evidence))
        self.assertTrue(all(item["reference_agreement_failures"] == 0 for item in evidence))


if __name__ == "__main__":
    unittest.main()
