from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "canonical_headwind_proven_revalidation_v1.json"
CANONICAL = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "frozen_baseline_steady_headwind_120.json"
HISTORICAL = (
    ROOT
    / "runs"
    / "g011_paired_steady_headwind_ils_near_correction_120_strict1x_20260717"
    / "profile_configs"
    / "calibrated_headwind_ils_near_correction_120.json"
)


class CanonicalHeadwindProvenRevalidationTests(unittest.TestCase):
    def test_manifest_reuses_the_historically_proven_byte_identical_configuration(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = payload["profiles"][0]

        self.assertEqual(profile["config"], "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json")
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(profile["requires_reference_agreement"])
        self.assertFalse(payload["selection_contract"]["training_label_allowed"])
        self.assertEqual(
            hashlib.sha256(CANONICAL.read_bytes()).hexdigest(),
            "9b7e7b379d5eafb1d58c4462bd0b2e9293bce3012e327422956e192cb921995f",
        )
        self.assertTrue(HISTORICAL.is_file())
        self.assertEqual(CANONICAL.read_bytes(), HISTORICAL.read_bytes())


if __name__ == "__main__":
    unittest.main()
