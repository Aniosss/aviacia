from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.flight_envelope import violations as flight_envelope_violations
from scripts.generate_tz_five_group_pilot40 import FAULT_GROUPS, SPLIT_COUNTS, generate


class GenerateTzFiveGroupPilot40Tests(unittest.TestCase):
    def test_generates_the_constrained_five_group_40_flight_protocol(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            manifest = generate(root, 2026071601)
            rows = json.loads((root / "all.json").read_text(encoding="utf-8"))
            provenance = json.loads((root / "provenance.json").read_text(encoding="utf-8"))

        self.assertEqual(manifest["target_measured_outcomes"], 40)
        self.assertEqual(manifest["scope"]["fault_groups"], list(FAULT_GROUPS))
        self.assertEqual(manifest["splits"], {
            name: {"file": f"{name}.json", "count": count} for name, count in SPLIT_COUNTS.items()
        })
        self.assertEqual(len(rows), 40)
        self.assertEqual(len(provenance), 40)
        self.assertEqual({row["dataset_split"] for row in rows}, set(SPLIT_COUNTS))
        self.assertTrue(all(not flight_envelope_violations(row) for row in rows))
        self.assertTrue(all(row["weather"]["wind_speed_kt"] <= 15.0 for row in rows))
        self.assertTrue(all(row["weather"]["gust_kt"] <= 5.0 for row in rows))
        self.assertTrue(all(row["weather_mode"] in {"calm", "headwind", "headwind_gust", "crosswind_left", "crosswind_right"} for row in rows))
        self.assertTrue(all(row["weather"]["wind_dir_deg"] != 255.079 for row in rows))
        self.assertEqual(
            {group for row in rows for group in row["fault_groups"]},
            set(FAULT_GROUPS),
        )
        self.assertTrue(all(row["dataset_role"] == "frozen_test" for row in rows if row["dataset_split"] == "test"))
        self.assertTrue(all(row["gear_down"] is False for row in rows if row["fault_category"] == "gear"))
        self.assertEqual(manifest["profile_contract"]["unique_pid_profile_count"], 4)
        self.assertEqual(
            {(row["fault_category"], row["profile_severity_band"]) for row in rows},
            {
                ("nominal", "baseline"),
                ("engine", "mild"),
                ("engine", "severe"),
                ("stabilizer", "all"),
                ("gear", "shield"),
                ("nose_gear", "rollout_safety"),
                ("reverse", "rollout_safety"),
            },
        )

    def test_is_deterministic_except_for_generation_timestamp(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            first = root / "first"
            second = root / "second"
            generate(first, 2026071601)
            generate(second, 2026071601)
            self.assertEqual((first / "all.json").read_bytes(), (second / "all.json").read_bytes())
            self.assertEqual((first / "provenance.json").read_bytes(), (second / "provenance.json").read_bytes())


if __name__ == "__main__":
    unittest.main()
