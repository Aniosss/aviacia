from __future__ import annotations

import unittest

from scripts.analyze_system_id_energy_hold_delivery import analyze_energy_hold_delivery


def _record(stage: str, *, delivered: float = 1.0, throttle: float = 0.25) -> dict[str, object]:
    return {
        "guidance": {
            "system_id_pitch_pulse_experiment_stage": stage,
            "system_id_energy_hold_window_active": 1.0,
            "system_id_energy_hold_requested": 1.0,
            "system_id_energy_hold_delivered": delivered,
            "system_id_energy_hold_target_throttle_norm": 0.25,
        },
        "command": {"throttle_left_norm": throttle, "throttle_right_norm": throttle},
    }


class SystemIdEnergyHoldDeliveryTests(unittest.TestCase):
    def test_accepts_explicit_hold_on_every_measurement_stage(self) -> None:
        report = analyze_energy_hold_delivery([_record("prehold"), _record("pulse"), _record("posthold")])

        self.assertTrue(report["full_window_energy_hold_delivered"])
        self.assertEqual(report["rejection_reasons"], [])

    def test_rejects_one_undelivered_tick(self) -> None:
        report = analyze_energy_hold_delivery(
            [_record("prehold"), _record("pulse", delivered=0.0), _record("posthold")]
        )

        self.assertFalse(report["full_window_energy_hold_delivered"])
        self.assertIn("energy_hold_not_delivered_for_full_window", report["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
