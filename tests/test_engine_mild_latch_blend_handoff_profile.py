from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1"


class EngineMildLatchBlendHandoffProfileTests(unittest.TestCase):
    def test_handoff_screen_adds_only_the_short_vertical_transition(self) -> None:
        prior = json.loads(
            (BASE / "engine_mild_near_gain_016_latch_blend_070_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]
        candidate = json.loads(
            (BASE / "engine_mild_latch_blend_070_handoff_1500m_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )["profiles"][0]

        self.assertTrue(candidate["diagnostic_only"])
        self.assertTrue(candidate["requires_reference_agreement"])
        self.assertEqual(
            candidate["overrides"],
            {
                **prior["overrides"],
                "intercept_approach_vertical_blend_distance_m": 1500.0,
            },
        )


if __name__ == "__main__":
    unittest.main()
