from __future__ import annotations

import unittest

from scripts.build_g011_coverage_profile_manifest import build_manifest


class BuildG011CoverageProfileManifestTests(unittest.TestCase):
    def test_profiles_are_static_and_diagnostic_only(self) -> None:
        manifest = build_manifest({"profiles": [
            {"profile_id": "baseline", "fault_group": "nominal", "config": "config/baseline.json", "status": "frozen"},
            {"profile_id": "stab", "fault_group": "stabilizer_bias", "config": "config/k04.json", "status": "frozen_pending_coverage_validation"},
            {"profile_id": "gear", "fault_group": "gear_misconfig", "config": "config/none.json", "status": "shield"},
        ]})

        self.assertEqual([item["name"] for item in manifest["profiles"]], ["baseline", "stab"])
        self.assertTrue(all(item["diagnostic_only"] for item in manifest["profiles"]))
        self.assertTrue(all(item["requires_reference_agreement"] for item in manifest["profiles"]))


if __name__ == "__main__":
    unittest.main()
