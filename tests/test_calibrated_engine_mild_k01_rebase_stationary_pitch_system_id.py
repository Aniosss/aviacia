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
    / "calibrated_engine_mild_k01_rebase_stationary_pitch_system_id_v1.json"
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


class CalibratedEngineMildK01RebaseStationaryPitchSystemIdTests(unittest.TestCase):
    def test_manifest_changes_only_the_bounded_diagnostic_pulse(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profile = manifest["profiles"][0]
        overrides = profile["overrides"]

        self.assertEqual(
            manifest["source_k01_config"],
            str(SOURCE.relative_to(ROOT)).replace("\\", "/"),
        )
        self.assertEqual(
            profile["base_config"],
            str(SOURCE.relative_to(ROOT)).replace("\\", "/"),
        )
        self.assertTrue(profile["diagnostic_only"])
        self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
        self.assertTrue(manifest["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
        self.assertFalse(manifest["selection_contract"]["library_promotion_allowed"])
        self.assertFalse(manifest["selection_contract"]["pid_gain_change_allowed"])
        self.assertTrue(all(name.startswith("system_id_pitch_pulse_") for name in overrides))
        self.assertEqual(overrides["system_id_pitch_pulse_amplitude_deg"], -0.3)
        self.assertEqual(overrides["system_id_pitch_pulse_min_distance_m"], 7000.0)
        self.assertEqual(overrides["system_id_pitch_pulse_max_distance_m"], 9000.0)
        self.assertTrue(overrides["system_id_pitch_pulse_require_quasi_stationary"])
        self.assertTrue(overrides["system_id_pitch_pulse_hold_base_demand_enabled"])


if __name__ == "__main__":
    unittest.main()
