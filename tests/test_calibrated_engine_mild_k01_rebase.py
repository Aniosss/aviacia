from __future__ import annotations

import json
import unittest
from pathlib import Path

from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS


ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json"
LEGACY_ENGINE = ROOT / "config/pid_profiles/g011_library_v1/engine_asymmetry_mild_k01.json"
REBASED = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/calibrated_engine_mild_k01_rebase_v1/configs/frozen_center.json"
SCREEN = ROOT / "config/pid_profiles/tz_five_group_pilot40_v1/calibrated_engine_mild_k01_rebase_screen_v1.json"


def _load(path: Path) -> dict[str, object]:
    return json.loads(path.read_text(encoding="utf-8"))


class CalibratedEngineMildK01RebaseTests(unittest.TestCase):
    def test_rebase_preserves_calibrated_reference_and_copies_only_k01_vector(self) -> None:
        baseline = _load(BASELINE)
        legacy = _load(LEGACY_ENGINE)
        rebased = _load(REBASED)

        self.assertEqual(rebased["threshold_crossing_height_m"], 16.75)
        self.assertEqual(rebased["geometric_profile_ils_blend"], baseline["geometric_profile_ils_blend"])
        self.assertEqual(rebased["geometric_profile_ils_final_blend"], baseline["geometric_profile_ils_final_blend"])

        expected_vector = legacy["adaptive_gain_candidate"]["multipliers"]
        self.assertEqual(rebased["adaptive_gain_candidate"]["multipliers"], expected_vector)

        allowed_paths = {spec.controller_field for spec in ADAPTIVE_GAIN_SPECS}
        self.assertEqual(len(expected_vector), len(allowed_paths))

    def test_screen_compares_only_shared_control_and_rebased_engine_profile(self) -> None:
        screen = _load(SCREEN)
        profiles = screen["profiles"]
        self.assertEqual(
            [profile["name"] for profile in profiles],
            ["calibrated_baseline_engine_fault_control", "calibrated_engine_mild_k01_rebased"],
        )
        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        contract = screen["selection_contract"]
        self.assertTrue(contract["require_strict_tz"])
        self.assertTrue(contract["reference_agreement_required"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])
        self.assertFalse(contract["per_scenario_tuning_allowed"])


if __name__ == "__main__":
    unittest.main()
