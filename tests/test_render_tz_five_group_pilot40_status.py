from __future__ import annotations

import unittest

from scripts.render_tz_five_group_pilot40_status import build_status, render_markdown


class RenderTzFiveGroupPilot40StatusTests(unittest.TestCase):
    def test_renders_zero_progress_without_mixing_legacy_data(self) -> None:
        manifest = {
            "name": "pilot40",
            "target_measured_outcomes": 40,
            "scope": {"fault_groups": ["gear", "stabilizer", "engine", "nose_gear", "reverse"]},
            "splits": {"train": {"count": 27}, "validation": {"count": 6}, "test": {"count": 7}},
            "weather_envelope": {"steady_wind_kt": [0, 15], "crosswind_kt_max": 12, "gust_kt_max": 5, "tailwind": "excluded"},
            "profile_contract": {"engine": "bounded engine", "stabilizer": "bounded stabilizer", "gear": "shield", "nose_gear": "rollout", "reverse": "rollout", "nominal": "baseline"},
        }
        catalog = [{"name": "nominal", "fault_groups": [], "weather_mode": "calm"}, {"name": "engine", "fault_groups": ["engine"], "weather_mode": "headwind"}]

        status = build_status(manifest, catalog, [])
        rendered = render_markdown(status)

        self.assertEqual(status["measured_outcome_count"], 0)
        self.assertEqual(status["remaining_outcomes"], 40)
        self.assertEqual(status["catalog_by_fault_group"]["engine"], 1)
        self.assertIn("Measured outcomes: `0/40`", rendered)
        self.assertIn("Legacy 120-row and G011 artifacts are not counted", rendered)

    def test_rejects_outcome_from_a_different_catalog(self) -> None:
        manifest = {"scope": {"fault_groups": ["gear", "stabilizer", "engine", "nose_gear", "reverse"]}}
        with self.assertRaisesRegex(ValueError, "outside pilot catalog"):
            build_status(manifest, [{"name": "inside", "fault_groups": []}], [{"scenario_name": "outside"}])

    def test_rejects_outcome_outside_the_five_group_scope(self) -> None:
        manifest = {"scope": {"fault_groups": ["gear", "stabilizer", "engine", "nose_gear", "reverse"]}}
        with self.assertRaisesRegex(ValueError, "outside five-group fault scope"):
            build_status(
                manifest,
                [{"name": "inside", "fault_groups": []}],
                [{"scenario_name": "inside", "fault_groups": ["ils"]}],
            )

    def test_normalizes_runtime_fault_tokens_to_pilot_groups(self) -> None:
        manifest = {
            "target_measured_outcomes": 40,
            "scope": {"fault_groups": ["gear", "stabilizer", "engine", "nose_gear", "reverse"]},
        }
        status = build_status(
            manifest,
            [{"name": "gear", "fault_groups": ["gear"]}],
            [{"scenario_name": "gear", "fault_groups": ["gear_misconfig"]}],
        )

        self.assertEqual(1, status["outcomes_by_fault_group"]["gear"])


if __name__ == "__main__":
    unittest.main()
