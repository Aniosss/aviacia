from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path

from scripts.tz_acceptance_suite import FROZEN_BASELINE_CONFIG, FROZEN_BASELINE_CONFIG_SHA256


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "nominal_frozen_baseline_manifest.json"


class NominalFrozenBaselineManifestTests(unittest.TestCase):
    def test_uses_exact_strict_baseline_without_pid_label_authority(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]
        self.assertEqual(payload["base_profile"], "frozen_baseline")
        self.assertEqual(profile["name"], "frozen_baseline")
        self.assertEqual(ROOT / profile["config"], FROZEN_BASELINE_CONFIG)
        self.assertEqual(hashlib.sha256(FROZEN_BASELINE_CONFIG.read_bytes()).hexdigest(), FROZEN_BASELINE_CONFIG_SHA256)
        self.assertTrue(profile["diagnostic_only"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertFalse(payload["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
