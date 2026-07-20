from __future__ import annotations

import unittest

from scripts.analyze_above_profile_energy_coupling import analyze_energy_coupling, replay_energy_guard_release_cap


def _record(
    time_s: float,
    *,
    distance_m: float,
    guard_active: bool,
    reason: str,
    throttle: float,
) -> dict:
    return {
        "sim_time_s": time_s,
        "phase": "APPROACH",
        "state": {
            "distance_to_threshold_m": distance_m,
            "vertical_speed_mps": -4.0,
            "indicated_airspeed_mps": 70.0,
            "glideslope_deviation_dots": 0.1,
        },
        "guidance": {
            "geometric_altitude_error_m": -8.0,
            "glideslope_target_vs_mps": -4.0,
            "above_profile_energy_guard_active": guard_active,
            "above_profile_energy_guard_reason": reason,
        },
        "command": {"throttle_left_norm": throttle},
    }


class AboveProfileEnergyCouplingTests(unittest.TestCase):
    def test_reports_guard_release_and_near_term_throttle_rise(self) -> None:
        report = analyze_energy_coupling(
            [
                _record(0.0, distance_m=2200.0, guard_active=True, reason="instant", throttle=0.10),
                _record(1.0, distance_m=2100.0, guard_active=False, reason="ils_conflict", throttle=0.31),
                _record(2.0, distance_m=2000.0, guard_active=False, reason="off", throttle=0.34),
                _record(3.0, distance_m=1900.0, guard_active=True, reason="instant", throttle=0.10),
            ],
            min_distance_m=1800.0,
            max_distance_m=2300.0,
            release_horizon_s=1.5,
        )

        self.assertTrue(report["ok"])
        self.assertEqual(2, report["guard"]["active_toggle_count"])
        self.assertEqual(1, len(report["guard"]["release_events"]))
        self.assertAlmostEqual(0.24, report["guard"]["release_events"][0]["following_throttle_rise_norm"])
        self.assertTrue(report["diagnosis"]["guard_throttle_coupling_observed"])

    def test_excludes_records_outside_requested_distance_band(self) -> None:
        report = analyze_energy_coupling(
            [_record(0.0, distance_m=4000.0, guard_active=True, reason="instant", throttle=0.10)],
            max_distance_m=3000.0,
        )

        self.assertFalse(report["ok"])
        self.assertEqual("no_intercept_or_approach_records_in_distance_band", report["reason"])

    def test_release_cap_uses_recorded_control_dt_and_bypasses_low_ias(self) -> None:
        samples = [
            {
                "time_s": 0.0,
                "phase": "APPROACH",
                "throttle_left_norm": 0.10,
                "energy_guard_active": True,
                "energy_guard_throttle_cap": 0.10,
                "energy_guard_reason": "instant",
                "low_ias_guard_active": False,
                "control_dt_s": 0.005,
            },
            {
                "time_s": 1.0,
                "phase": "APPROACH",
                "throttle_left_norm": 0.30,
                "energy_guard_active": False,
                "energy_guard_throttle_cap": None,
                "energy_guard_reason": "off",
                "low_ias_guard_active": False,
                "control_dt_s": 0.005,
            },
            {
                "time_s": 2.0,
                "phase": "APPROACH",
                "throttle_left_norm": 0.40,
                "energy_guard_active": False,
                "energy_guard_throttle_cap": None,
                "energy_guard_reason": "off",
                "low_ias_guard_active": True,
                "control_dt_s": 0.005,
            },
        ]

        report = replay_energy_guard_release_cap(samples, release_rate_norm_s=0.20)

        self.assertTrue(report["ok"])
        self.assertEqual(1, report["release_limited_tick_count"])
        self.assertEqual(1, report["safety_bypass_tick_count"])
        self.assertAlmostEqual(0.199, report["max_throttle_reduction_norm"])


if __name__ == "__main__":
    unittest.main()
