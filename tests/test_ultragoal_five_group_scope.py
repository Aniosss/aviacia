from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
EXPECTED_GROUPS = ["gear", "stabilizer", "engine", "nose_gear", "reverse"]


class UltragoalFiveGroupScopeTests(unittest.TestCase):
    def test_active_goal_declares_the_five_group_contract(self) -> None:
        goals = json.loads((ROOT / ".omx" / "ultragoal" / "goals.json").read_text(encoding="utf-8"))

        self.assertEqual(EXPECTED_GROUPS, goals["activeScopeCorrection"]["faultGroups"])
        self.assertEqual(["gear"], goals["activeScopeCorrection"]["shieldOnlyGroups"])
        self.assertEqual(
            ["nose_gear", "reverse"],
            goals["activeScopeCorrection"]["rolloutSafetyOnlyGroups"],
        )
        self.assertIn("five TZ groups", goals["codexObjective"])
        self.assertIn("rollout-safety-only", goals["codexObjective"])

    def test_brief_preserves_ils_and_pid_boundary(self) -> None:
        brief = (ROOT / ".omx" / "ultragoal" / "brief.md").read_text(encoding="utf-8")

        self.assertIn("five fault groups", brief)
        self.assertIn("nose-gear steering limitation", brief)
        self.assertIn("never emit direct pitch", brief)
        self.assertIn("ILS/LOC/GS failure or invalidity is excluded", brief)


if __name__ == "__main__":
    unittest.main()
