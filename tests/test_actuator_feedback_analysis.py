from __future__ import annotations

import unittest

from scripts.analyze_xppython_actuator_feedback import summarize


class ActuatorFeedbackAnalysisTests(unittest.TestCase):
    def test_confirms_active_consistent_pitch_feedback(self) -> None:
        records = [
            {
                "actuator_feedback": {
                    "yoke_pitch_ratio": 0.18,
                    "cockpit_yoke_pitch_ratio": 0.18,
                    "elevator_trim_ratio": 0.01,
                    "override_joystick": True,
                    "override_joystick_pitch": True,
                },
                "command": {"pitch_cmd_deg": 2.0},
                "state": {"pitch_deg": 1.0},
            },
            {
                "actuator_feedback": {
                    "yoke_pitch_ratio": -0.20,
                    "cockpit_yoke_pitch_ratio": -0.20,
                    "elevator_trim_ratio": -0.01,
                    "override_joystick": True,
                    "override_joystick_pitch": True,
                },
                "command": {"pitch_cmd_deg": 0.0},
                "state": {"pitch_deg": 1.0},
            },
        ]

        report = summarize(records)

        self.assertEqual(report["verdict"], "confirmed")
        self.assertEqual(report["reasons"], [])
        self.assertEqual(report["pitch_direction_agreement"]["ratio"], 1.0)
        self.assertEqual(report["by_phase"]["UNKNOWN"]["record_count"], 2)

    def test_rejects_missing_feedback(self) -> None:
        report = summarize([{"command": {"pitch_cmd_deg": 1.0}, "state": {"pitch_deg": 0.0}}])

        self.assertEqual(report["verdict"], "inconclusive")
        self.assertIn("missing_yoke_feedback", report["reasons"])

    def test_uses_active_yoke_limit_for_saturation_warning(self) -> None:
        records = [
            {
                "phase": "STARTUP_STABILIZE",
                "actuator_feedback": {
                    "yoke_pitch_ratio": -0.45,
                    "cockpit_yoke_pitch_ratio": -0.45,
                    "override_joystick": True,
                    "override_joystick_pitch": True,
                },
            },
            {
                "phase": "STARTUP_STABILIZE",
                "actuator_feedback": {
                    "yoke_pitch_ratio": -0.40,
                    "cockpit_yoke_pitch_ratio": -0.40,
                    "override_joystick": True,
                    "override_joystick_pitch": True,
                },
            },
        ]

        report = summarize(records, max_yoke_pitch_ratio=0.45)

        self.assertEqual(report["yoke_pitch_ratio"]["configured_limit_abs"], 0.45)
        self.assertEqual(report["by_phase"]["STARTUP_STABILIZE"]["yoke_saturation_coverage"], 0.5)
        self.assertIn("startup_stabilize_yoke_saturation", report["warnings"])


if __name__ == "__main__":
    unittest.main()
