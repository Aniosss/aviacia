from __future__ import annotations

import json
import unittest
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_adaptive_headwind_k_search_v1" / "manifest.json"


class G011StabilizerAdaptiveHeadwindKSearchTests(unittest.TestCase):
    def test_search_is_deterministic_diagnostic_only_and_cannot_promote(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]

        self.assertEqual(manifest["random_seed"], 2026071521)
        self.assertEqual(manifest["target_vector"], [spec.key for spec in ADAPTIVE_GAIN_SPECS])
        self.assertEqual(manifest["base_profile"], "frozen_identity")
        self.assertTrue(contract["requires_strict_tz"])
        self.assertTrue(contract["requires_reference_agreement"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertTrue(contract["diagnostic_only"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["live_switching_allowed"])
        self.assertEqual(contract["shared_fault_group"], "stabilizer_bias")
        self.assertEqual(contract["tunable_pid_parameter_count"], 9)
        self.assertEqual(contract["screening_replicas"], 1)
        self.assertEqual(len(manifest["profiles"]), 5)
        self.assertTrue(all(profile["diagnostic_only"] for profile in manifest["profiles"]))


if __name__ == "__main__":
    unittest.main()
