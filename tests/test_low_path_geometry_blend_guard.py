from __future__ import annotations

import unittest
import json
from pathlib import Path

from xp_pid_bridge.glideslope_controller import TwoPidApproachController, load_config


FROZEN_CONFIG = Path(__file__).resolve().parents[1] / "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json"


class LowPathGeometryBlendGuardTests(unittest.TestCase):
    def test_disabled_guard_preserves_configured_blend(self) -> None:
        controller = TwoPidApproachController(load_config(FROZEN_CONFIG))

        blend, active, progress = controller._effective_geometric_profile_ils_blend(True, 100.0)

        self.assertEqual(blend, 1.0)
        self.assertFalse(active)
        self.assertEqual(progress, 0.0)

    def test_guard_smoothly_reduces_ils_weight_only_when_below_path(self) -> None:
        config = load_config(FROZEN_CONFIG)
        config.low_path_geometry_blend_guard_enabled = True
        config.low_path_geometry_blend_guard_start_error_m = 10.0
        config.low_path_geometry_blend_guard_full_error_m = 30.0
        config.low_path_geometry_blend_guard_min_ils_blend = 0.08
        controller = TwoPidApproachController(config)

        before = controller._effective_geometric_profile_ils_blend(True, 10.0)
        middle = controller._effective_geometric_profile_ils_blend(True, 20.0)
        full = controller._effective_geometric_profile_ils_blend(True, 30.0)

        self.assertEqual(before, (1.0, False, 0.0))
        self.assertAlmostEqual(middle[0], 0.54)
        self.assertTrue(middle[1])
        self.assertAlmostEqual(middle[2], 0.5)
        self.assertAlmostEqual(full[0], 0.08)
        self.assertTrue(full[1])
        self.assertAlmostEqual(full[2], 1.0)

    def test_final_ils_schedule_is_opt_in_and_smooth(self) -> None:
        config = load_config(FROZEN_CONFIG)
        config.geometric_profile_ils_blend = 0.08
        config.geometric_profile_ils_final_blend = 0.20
        config.geometric_profile_ils_final_blend_start_distance_m = 1200.0
        config.geometric_profile_ils_final_blend_full_distance_m = 250.0
        controller = TwoPidApproachController(config)

        before = controller._scheduled_geometric_profile_ils_blend(1200.0)
        middle = controller._scheduled_geometric_profile_ils_blend(725.0)
        full = controller._scheduled_geometric_profile_ils_blend(250.0)
        effective = controller._effective_geometric_profile_ils_blend(True, -8.0, 250.0)

        self.assertEqual(before, (0.08, False, 0.0))
        self.assertAlmostEqual(middle[0], 0.14)
        self.assertTrue(middle[1])
        self.assertAlmostEqual(middle[2], 0.5)
        self.assertEqual(full, (0.20, True, 1.0))
        self.assertEqual(effective, (0.20, False, 0.0))

    def test_high_path_guard_reduces_ils_weight_only_for_shallow_ils_request(self) -> None:
        config = load_config(FROZEN_CONFIG)
        config.high_path_geometry_blend_guard_enabled = True
        config.high_path_geometry_blend_guard_start_error_m = 10.0
        config.high_path_geometry_blend_guard_full_error_m = 20.0
        config.high_path_geometry_blend_guard_min_ils_blend = 0.2
        controller = TwoPidApproachController(config)

        reduced = controller._effective_high_path_geometry_ils_blend(
            1.0, True, -20.0, -3.5, -4.5
        )
        preserved = controller._effective_high_path_geometry_ils_blend(
            1.0, True, -20.0, -5.5, -4.5
        )

        self.assertAlmostEqual(reduced[0], 0.2)
        self.assertEqual(reduced[1:], (True, 1.0))
        self.assertEqual(preserved, (1.0, False, 0.0))

    def test_diagnostic_profile_changes_only_reference_arbitration(self) -> None:
        root = Path(__file__).resolve().parents[1]
        payload = json.loads(
            (root / "config/pid_profiles/g011_low_path_geometry_fusion_probe_v1.json").read_text(
                encoding="utf-8"
            )
        )
        profiles = payload["profiles"]

        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(profiles[0]["overrides"], {})
        self.assertEqual(profiles[1]["name"], "frozen_identity_compare")
        self.assertEqual(profiles[1]["overrides"], {"geometric_profile_ils_blend": 1.0})
        self.assertEqual(
            profiles[2]["overrides"],
            {
                "low_path_geometry_blend_guard_enabled": True,
                "low_path_geometry_blend_guard_start_error_m": 10.0,
                "low_path_geometry_blend_guard_full_error_m": 30.0,
                "low_path_geometry_blend_guard_min_ils_blend": 0.08,
            },
        )

    def test_low_path_scenario_is_no_fault_and_diagnostic_only(self) -> None:
        root = Path(__file__).resolve().parents[1]
        scenario = json.loads(
            (root / "config/scenario_sets/diagnostics/g011_low_path_reference_arbitration_v1.json").read_text(
                encoding="utf-8"
            )
        )[0]

        self.assertTrue(scenario["diagnostic_only"])
        self.assertEqual(scenario["faults"]["enabled"], [])
        self.assertLess(scenario["altitude_error_m"], -30.0)
        self.assertEqual(scenario["dataset_role"], "reference_arbitration_diagnostic")
