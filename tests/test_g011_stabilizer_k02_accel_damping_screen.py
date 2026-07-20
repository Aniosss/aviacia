from __future__ import annotations

import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_stabilizer_k02_accel_damping_screen_v1.json"
K02_CONFIG = ROOT / "config" / "pid_profiles" / "g011_stabilizer_k02_vertical_neighborhood_v1" / "configs" / "frozen_center.json"


class G011StabilizerK02AccelDampingScreenTests(unittest.TestCase):
    def test_screen_preserves_k02_and_bounds_only_acceleration_damping(self) -> None:
        manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
        k02 = json.loads(K02_CONFIG.read_text(encoding="utf-8"))
        contract = manifest["selection_contract"]

        self.assertEqual(manifest["base_profile"], "k02_unchanged_control")
        self.assertEqual(manifest["fixed_adaptive_gain_vector"], k02["adaptive_gain_candidate"]["multipliers"])
        self.assertEqual(contract["tunable_pid_parameter_count"], 0)
        self.assertTrue(contract["diagnostic_only"])
        self.assertTrue(contract["per_scenario_pid_forbidden"])
        self.assertFalse(contract["training_label_allowed"])
        self.assertFalse(contract["library_promotion_allowed"])

        profiles = {profile["name"]: profile for profile in manifest["profiles"]}
        self.assertEqual(
            profiles["k02_unchanged_control"]["config"],
            "config/pid_profiles/g011_stabilizer_k02_vertical_neighborhood_v1/configs/frozen_center.json",
        )
        self.assertEqual(profiles["k02_unchanged_control"]["overrides"], {})
        for name, gain in (("k02_accel_damping_020", 0.2), ("k02_accel_damping_030", 0.3)):
            overrides = profiles[name]["overrides"]
            self.assertEqual(set(overrides), {
                "vertical_accel_damping_gain_deg_per_mps2",
                "vertical_accel_damping_filter_tau_s",
                "vertical_accel_damping_max_abs_deg",
            })
            self.assertEqual(overrides["vertical_accel_damping_gain_deg_per_mps2"], gain)
            self.assertEqual(overrides["vertical_accel_damping_filter_tau_s"], 0.25)
            self.assertEqual(overrides["vertical_accel_damping_max_abs_deg"], 0.5)


if __name__ == "__main__":
    unittest.main()
