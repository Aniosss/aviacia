from __future__ import annotations

import unittest
from pathlib import Path

from scripts.preflight_tz_five_group_pilot40 import (
    DEFAULT_ROUTING,
    DEFAULT_SCENARIO_ROOT,
    ROOT,
    build_preflight,
)
from scripts.manage_tz_baseline_runtime import RUNTIME_PROFILE


class Pilot40ReadOnlyPreflightTests(unittest.TestCase):
    def test_reports_pending_profiles_without_side_effects(self) -> None:
        calls: list[Path] = []

        def fake_runtime_checker(controller: Path, *_: object) -> dict[str, object]:
            calls.append(controller)
            return {"ok": True, "controller_config": str(controller)}

        report = build_preflight(
            DEFAULT_SCENARIO_ROOT,
            DEFAULT_ROUTING,
            RUNTIME_PROFILE,
            ROOT,
            runtime_checker=fake_runtime_checker,
        )

        self.assertEqual(report["side_effects"], "none")
        self.assertFalse(report["ok"])
        self.assertIn("engine_or_stabilizer_profile_not_live_admitted", report["reasons"])
        self.assertNotIn("vertical_adaptation_not_approved_for_engine_stabilizer_pid_screen", report["reasons"])
        self.assertTrue(report["vertical_adaptation_gate"]["ready"])
        self.assertIn("Run staged screens", report["next_action"])
        self.assertEqual(report["routing"]["unique_pid_profile_count"], 4)
        self.assertEqual(len(calls), 4)
        self.assertEqual(report["unique_runtime_controller_count"], 4)


if __name__ == "__main__":
    unittest.main()
