from __future__ import annotations

import unittest

from scripts.tz_acceptance_suite import (
    FROZEN_BASELINE_CONFIG_RELATIVE,
    FROZEN_BASELINE_CONFIG_SHA256,
    REQUIRED_CASES,
    build_manifest,
    build_suite,
    validate_manifest,
    validate_suite,
)


class TzAcceptanceSuiteTests(unittest.TestCase):
    def test_fixed_suite_has_every_required_case_and_fault_contract(self) -> None:
        suite = build_suite()
        result = validate_suite(suite)

        self.assertTrue(result["ok"])
        self.assertEqual(set(result["present_cases"]), REQUIRED_CASES)
        self.assertEqual(result["scenario_count"], len(REQUIRED_CASES))

    def test_missing_required_case_fails_closed(self) -> None:
        suite = [item for item in build_suite() if item["tz_case"] != "gear"]
        result = validate_suite(suite)

        self.assertFalse(result["ok"])
        self.assertIn("missing_cases:gear", result["errors"])

    def test_manifest_is_pinned_to_the_frozen_strict_baseline(self) -> None:
        suite = build_suite()
        manifest = build_manifest(suite)

        self.assertEqual(manifest["controller_config"], FROZEN_BASELINE_CONFIG_RELATIVE)
        self.assertEqual(manifest["controller_config_sha256"], FROZEN_BASELINE_CONFIG_SHA256)
        self.assertTrue(validate_manifest(manifest, suite)["ok"])

    def test_manifest_rejects_an_experimental_controller_profile(self) -> None:
        suite = build_suite()
        manifest = build_manifest(suite)
        manifest["controller_config"] = "config/pid_profiles/pid_v2_accepted.json"

        result = validate_manifest(manifest, suite)

        self.assertFalse(result["ok"])
        self.assertIn("manifest_controller_config_mismatch", result["errors"])


if __name__ == "__main__":
    unittest.main()
