from __future__ import annotations

import unittest

from scripts.render_tz_five_group_status import build_status, render_markdown


class RenderTzFiveGroupStatusTests(unittest.TestCase):
    def test_keeps_legacy_evidence_out_of_five_group_denominator(self) -> None:
        manifest = {"name": "five", "scope": {"fault_groups": ["gear", "stabilizer", "engine", "nose_gear", "reverse"], "ils_role": "guidance_only"}}
        catalog = [
            {"name": "nominal", "fault_groups": []},
            {"name": "engine", "fault_groups": ["engine"]},
            {"name": "reverse", "fault_groups": ["reverse"]},
        ]
        labels = [{"scenario_name": "nominal", "fault_groups": []}]
        legacy = {"measured_outcome_count": 36, "measured_pid_label_count": 18, "measured_labels_by_fault_group": {"engine": 9}}
        profiles = {"profiles": [{"name": "baseline", "config": "baseline.json", "library_status": "frozen"}]}

        status = build_status(manifest, catalog, labels, legacy, profiles)
        rendered = render_markdown(status)

        self.assertEqual(status["five_group_measured_labels"]["count"], 1)
        self.assertEqual(status["catalog"]["by_fault_group"]["engine"], 1)
        self.assertEqual(status["catalog"]["by_fault_group"]["reverse"], 1)
        self.assertEqual(status["catalog"]["nominal_rows"], 1)
        self.assertEqual(status["catalog"]["compound_rows"], 0)
        self.assertEqual(status["five_group_measured_labels"]["by_fault_group"]["engine"], 0)
        self.assertTrue(status["legacy_g011_evidence"]["not_counted_toward_tz_five_group_v1"])
        self.assertIn("not counted toward the immutable five-group catalog", rendered)

    def test_rejects_a_non_five_group_manifest(self) -> None:
        with self.assertRaisesRegex(ValueError, "five-group manifest"):
            build_status({"scope": {"fault_groups": ["gear"]}}, [], [], {}, {"profiles": []})


if __name__ == "__main__":
    unittest.main()
