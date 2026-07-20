from __future__ import annotations

import unittest

from scripts.build_g011_profile_library import DEFAULT_PROMOTIONS, build_library, load_promotions


def label(name: str, fault: str, severity: str, candidate: str, seed: int, source_hash: str) -> dict:
    return {
        "scenario_name": name,
        "fault_groups": [fault],
        "best_candidate_id": candidate,
        "controller_config": "runs/ephemeral.json",
        "source_config_sha256": source_hash,
        "random_seed": seed,
        "conditions": {"fault_severity_level": severity},
        "acceptance": {
            "strict_tz_accepted": True,
            "quality": {"strict_tz_accepted": True, "replica_summary": {"accepted": 3, "completed": 3}},
        },
        "metrics": {
            "objective": {
                "total_loss": 10.0 + seed,
                "threshold": {
                    "lateral_deviation_m": 1.0 * seed,
                    "glideslope_dots": -0.1 * seed,
                    "heading_error_deg": 0.2 * seed,
                    "vertical_speed_mps": -1.5,
                },
            }
        },
    }


class BuildG011ProfileLibraryTests(unittest.TestCase):
    def test_checked_in_promotions_are_immutable_and_hash_matched(self) -> None:
        promotions = load_promotions(DEFAULT_PROMOTIONS)

        self.assertIn("50dfeea9af0b976d390ef529ca9974a271b1d51356ed66e3ece60175833b169c", promotions)
        self.assertIn("89d8fee5f8e080215b77113d1e150583a119f6594221d3eeac27dd12f3ff5944", promotions)
        self.assertEqual(
            promotions["268c39e1e71784a0dcd9ba6ee0d9b5065946b9aa118cc97f38bb84fbf1d342ce"]["runtime_contract_config"],
            "config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_04.json",
        )

    def test_collapses_shared_candidate_across_bands_and_keeps_unproven_backlog(self) -> None:
        promotion = {"stable": {"config": "config/pid_profiles/stabilizer_k04.json", "config_sha256": "stable"}}
        library = build_library(
            [
                label("stabilizer_low_a", "stabilizer_bias", "low", "k04", 1, "stable"),
                label("stabilizer_low_b", "stabilizer_bias", "low", "k04", 2, "stable"),
                label("stabilizer_high", "stabilizer_bias", "high", "k04", 3, "stable"),
                label("engine_medium", "engine_asymmetry", "medium", "k02", 4, "unpromoted"),
            ],
            baseline_config=__file__,
            promotions=promotion,
        )

        promoted = {row["profile_id"] for row in library["profiles"]}
        self.assertIn("stabilizer_bias_all_k04", promoted)
        self.assertNotIn("engine_asymmetry_severe_k02", promoted)
        self.assertIn(
            {"fault_group": "engine_asymmetry", "severity_band": "severe", "reason": "insufficient_independent_labels", "source_config_sha256": "unpromoted", "independent_seed_count": 1, "required_seed_count": 2},
            library["coverage_backlog"],
        )
        self.assertEqual(library["shield_policies"][0]["action"], "fail_closed_abort_before_touchdown")
        profile = next(row for row in library["profiles"] if row["profile_id"] == "stabilizer_bias_all_k04")
        self.assertEqual(profile["evidence"]["accepted_metric_summary"]["label_count"], 3)
        self.assertEqual(profile["evidence"]["accepted_metric_summary"]["threshold_xte_m"]["worst"], 3.0)

    def test_medium_evidence_does_not_hide_a_separately_validated_high_profile(self) -> None:
        promotions = {
            "k01": {"config": "config/pid_profiles/engine_k01.json", "config_sha256": "k01"},
            "k04": {"config": "config/pid_profiles/engine_k04.json", "config_sha256": "k04"},
        }
        library = build_library(
            [
                label("engine_low_a", "engine_asymmetry", "low", "k01", 1, "k01"),
                label("engine_low_b", "engine_asymmetry", "low", "k01", 2, "k01"),
                label("engine_medium", "engine_asymmetry", "medium", "k01", 3, "k01"),
                label("engine_high_a", "engine_asymmetry", "high", "k04", 4, "k04"),
                label("engine_high_b", "engine_asymmetry", "high", "k04", 5, "k04"),
            ],
            baseline_config=__file__,
            promotions=promotions,
        )

        profiles = {row["profile_id"]: row for row in library["profiles"]}
        self.assertIn("engine_asymmetry_mild_k01", profiles)
        self.assertIn("engine_asymmetry_severe_k04", profiles)
        self.assertNotIn("engine_asymmetry_all_k01", profiles)

    def test_keeps_one_mild_and_one_severe_profile_when_no_shared_profile_is_proven(self) -> None:
        promotions = {
            "mild": {"config": "config/pid_profiles/engine_mild.json", "config_sha256": "mild"},
            "severe": {"config": "config/pid_profiles/engine_severe.json", "config_sha256": "severe"},
        }
        library = build_library(
            [
                label("mild_a", "engine_asymmetry", "low", "k01", 1, "mild"),
                label("mild_b", "engine_asymmetry", "low", "k01", 2, "mild"),
                label("severe_a", "engine_asymmetry", "high", "k04", 3, "severe"),
                label("severe_b", "engine_asymmetry", "high", "k04", 4, "severe"),
            ],
            baseline_config=__file__,
            promotions=promotions,
        )

        profiles = {row["profile_id"]: row for row in library["profiles"]}
        self.assertIn("engine_asymmetry_mild_k01", profiles)
        self.assertIn("engine_asymmetry_severe_k04", profiles)
        self.assertEqual(profiles["engine_asymmetry_mild_k01"]["config"], promotions["mild"]["config"])
        self.assertEqual(profiles["engine_asymmetry_severe_k04"]["config"], promotions["severe"]["config"])
        self.assertFalse([item for item in library["coverage_backlog"] if item["fault_group"] == "engine_asymmetry"])


if __name__ == "__main__":
    unittest.main()
