from __future__ import annotations

import unittest
from pathlib import Path

from scripts.review_normal_approach_vertical_stability import review_normal_approach_vertical_stability


def trace(*, unstable: bool = False) -> list[dict]:
    commands = [-0.8, -0.7, -0.6, -0.5] if not unstable else [-2.0, 2.0, -2.0, 2.0, -2.0]
    return [
        {
            "sim_time_s": index * 45.0,
            "phase": "APPROACH",
            "state": {"pitch_deg": command * 0.5},
            "guidance": {"pitch_raw_cmd_deg": command},
        }
        for index, command in enumerate(commands)
    ]


class NormalApproachVerticalStabilityTests(unittest.TestCase):
    def test_three_smooth_replicas_clear_only_the_hunting_gate(self) -> None:
        report = review_normal_approach_vertical_stability(
            [(Path("a.jsonl"), trace()), (Path("b.jsonl"), trace()), (Path("c.jsonl"), trace())]
        )
        self.assertTrue(report["vertical_oscillation_resolved"])

    def test_large_reversals_fail_closed(self) -> None:
        report = review_normal_approach_vertical_stability(
            [(Path("a.jsonl"), trace()), (Path("b.jsonl"), trace()), (Path("c.jsonl"), trace(unstable=True))]
        )
        self.assertFalse(report["vertical_oscillation_resolved"])
        self.assertIn("replica_vertical_stability_failed", report["rejection_reasons"])

    def test_monotonic_flare_sized_transition_is_not_hunting(self) -> None:
        wide_but_monotonic = [
            {
                "sim_time_s": index * 45.0,
                "phase": "APPROACH",
                "state": {"pitch_deg": command * 0.5},
                "guidance": {"pitch_raw_cmd_deg": command},
            }
            for index, command in enumerate([0.4, -0.6, -1.8, -3.0])
        ]
        report = review_normal_approach_vertical_stability(
            [(Path("a.jsonl"), wide_but_monotonic)] * 3
        )
        self.assertTrue(report["vertical_oscillation_resolved"])

    def test_transport_telemetry_cannot_be_treated_as_controller_ticks(self) -> None:
        telemetry_like_trace = [
            {
                "sim_time_s": index * 45.0,
                "phase": "APPROACH",
                "state": {"pitch_deg": -0.5},
            }
            for index in range(4)
        ]
        report = review_normal_approach_vertical_stability(
            [(Path("a.jsonl"), telemetry_like_trace)] * 3
        )
        self.assertFalse(report["vertical_oscillation_resolved"])
        self.assertIn("not_controller_tick_trace", report["replicas"][0]["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
