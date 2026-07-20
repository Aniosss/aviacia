from __future__ import annotations

import unittest

from scripts.analyze_vertical_oscillation import analyze_snapshots


class VerticalOscillationAnalysisTests(unittest.TestCase):
    def test_scopes_the_summary_to_the_triggering_window(self) -> None:
        snapshots = [
            {"elapsed_after_spawn_s": 5.0, "phase": "STARTUP_STABILIZE", "pitch_deg": 4.0},
            {"elapsed_after_spawn_s": 50.0, "phase": "INTERCEPT", "pitch_deg": -1.0, "pitch_cmd_deg": -2.0, "vertical_speed_mps": -5.0},
            {"elapsed_after_spawn_s": 55.0, "phase": "INTERCEPT", "pitch_deg": 1.5, "pitch_cmd_deg": 2.0, "vertical_speed_mps": -3.0},
            {"elapsed_after_spawn_s": 60.0, "phase": "APPROACH", "pitch_deg": -0.5, "pitch_cmd_deg": -1.0, "vertical_speed_mps": -4.0},
        ]

        report = analyze_snapshots(
            snapshots,
            {"from_elapsed_after_spawn_s": 50.0, "to_elapsed_after_spawn_s": 60.0},
        )

        self.assertTrue(report["ok"])
        self.assertEqual(report["sample_count"], 3)
        self.assertEqual(report["phase_counts"], {"APPROACH": 1, "INTERCEPT": 2})
        self.assertEqual(report["phase_at_trigger"], "APPROACH")
        self.assertEqual(report["attitude"]["pitch_deg"]["peak_to_peak"], 2.5)

    def test_missing_snapshots_is_explicit(self) -> None:
        self.assertEqual(analyze_snapshots([]), {"ok": False, "reason": "controller_snapshots_missing"})


if __name__ == "__main__":
    unittest.main()
