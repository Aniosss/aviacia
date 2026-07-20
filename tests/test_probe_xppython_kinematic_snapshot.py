from __future__ import annotations

import unittest

from scripts.probe_xppython_kinematic_snapshot import compare_snapshots


def snapshot(**overrides: float) -> dict[str, object]:
    values: dict[str, object] = {
        "schema_version": 1,
        "kind": "xppython_kinematic_pre_pulse_snapshot",
        "latitude_deg": 55.9,
        "longitude_deg": 37.3,
        "elevation_m": 1200.0,
        "heading_deg": 75.0,
        "pitch_deg": 3.0,
        "roll_deg": 0.0,
        "indicated_airspeed_kt": 155.0,
        "true_airspeed_mps": 80.0,
        "local_vx_mps": 77.0,
        "local_vy_mps": -3.0,
        "local_vz_mps": -20.0,
        "roll_rate_deg_s": 0.0,
        "pitch_rate_deg_s": 0.0,
        "yaw_rate_deg_s": 0.0,
        "throttle_ratio": 0.22,
        "flaps_ratio": 0.75,
        "speedbrake_ratio": -0.5,
        "elevator_trim": 0.0,
    }
    values.update(overrides)
    return values


class KinematicSnapshotProbeTests(unittest.TestCase):
    def test_accepts_a_small_replay_difference(self) -> None:
        report = compare_snapshots(snapshot(), snapshot(heading_deg=75.3, elevation_m=1201.2))

        self.assertTrue(report["within_tolerance"])
        self.assertAlmostEqual(report["errors"]["heading_deg"], 0.3)

    def test_rejects_a_large_vertical_velocity_difference(self) -> None:
        report = compare_snapshots(snapshot(), snapshot(local_vy_mps=-0.5))

        self.assertFalse(report["within_tolerance"])
        self.assertTrue(any(item.startswith("local_vy_mps") for item in report["violations"]))

    def test_wraps_heading_delta(self) -> None:
        report = compare_snapshots(snapshot(heading_deg=359.8), snapshot(heading_deg=0.1))

        self.assertTrue(report["within_tolerance"])
        self.assertAlmostEqual(report["errors"]["heading_deg"], 0.3)


if __name__ == "__main__":
    unittest.main()
