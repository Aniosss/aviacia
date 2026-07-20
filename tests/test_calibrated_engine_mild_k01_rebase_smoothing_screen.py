from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "calibrated_engine_mild_k01_rebase_smoothing_screen_v1.json"
)
SOURCE = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "calibrated_engine_mild_k01_rebase_v1"
    / "configs"
    / "frozen_center.json"
)


class CalibratedEngineMildK01RebaseSmoothingScreenTests(unittest.TestCase):
    def test_screen_keeps_rebased_k01_and_changes_only_bounded_damping(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        source = json.loads(SOURCE.read_text(encoding="utf-8"))
        profiles = {profile["name"]: profile for profile in manifest["profiles"]}

        self.assertEqual(manifest["source_k01_config"], str(SOURCE.relative_to(ROOT)).replace("\\", "/"))
        self.assertEqual(
            profiles["engine_mild_k01_rebased_control"]["config"],
            str(SOURCE.relative_to(ROOT)).replace("\\", "/"),
        )
        self.assertEqual(profiles["engine_mild_k01_rebased_control"]["overrides"], {})

        overrides = profiles["engine_mild_k01_rebased_vertical_damped"]["overrides"]
        self.assertEqual(
            set(overrides),
            {
                "pitch_rate_damping_gain",
                "vertical_accel_damping_gain_deg_per_mps2",
                "vertical_accel_damping_filter_tau_s",
                "vertical_accel_damping_max_abs_deg",
                "max_pitch_command_rate_deg_s",
            },
        )
        self.assertEqual(source["threshold_crossing_height_m"], 16.75)
        self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
        self.assertTrue(manifest["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])


if __name__ == "__main__":
    unittest.main()
