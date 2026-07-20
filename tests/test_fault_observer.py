from __future__ import annotations

import unittest

from xp_pid_bridge.fault_observer import ClassicalFaultObserver, ClassicalObserverConfig, ObserverSample


def sample(time_s: float, **overrides: float) -> ObserverSample:
    values = {
        "sim_time_s": time_s,
        "crosswind_mps": 2.0,
        "indicated_geometric_error_m": 0.0,
        "reference_geometric_error_m": 0.0,
        "roll_deg": 0.0,
        "vertical_speed_mps": -3.0,
        "roll_command_deg": 0.0,
        "pitch_command_deg": 0.0,
        "common_thrust_command_norm": 0.5,
        "left_engine_response_norm": 0.5,
        "right_engine_response_norm": 0.5,
    }
    values.update(overrides)
    return ObserverSample(**values)


class ClassicalFaultObserverTests(unittest.TestCase):
    def test_observer_estimates_bias_engine_asymmetry_and_control_effectiveness_without_fault_labels(self) -> None:
        observer = ClassicalFaultObserver(ClassicalObserverConfig(smoothing_alpha=1.0, min_samples_for_fdi=3))
        observer.update(sample(0.0, indicated_geometric_error_m=15.0, roll_command_deg=4.0))
        observer.update(
            sample(
                0.2,
                indicated_geometric_error_m=15.0,
                roll_command_deg=4.0,
                roll_deg=0.05,
                left_engine_response_norm=0.2,
                right_engine_response_norm=0.5,
            )
        )
        estimate = observer.update(
            sample(
                0.4,
                indicated_geometric_error_m=15.0,
                roll_command_deg=4.0,
                roll_deg=0.10,
                left_engine_response_norm=0.2,
                right_engine_response_norm=0.5,
            )
        )
        self.assertEqual(estimate.sensor_geometric_bias_m, 15.0)
        self.assertLess(estimate.roll_effectiveness or 1.0, 0.55)
        self.assertLess(estimate.engine_left_effectiveness or 1.0, 0.55)
        self.assertGreater(estimate.engine_right_effectiveness or 0.0, 0.95)
        self.assertIn("sensor_geometric_bias_suspected", estimate.fdi_flags)
        self.assertIn("roll_effectiveness_low", estimate.fdi_flags)
        self.assertIn("engine_asymmetry_suspected", estimate.fdi_flags)
        payload = estimate.as_dict()
        self.assertFalse(payload["uses_true_fault_labels"])
        self.assertFalse(payload["live_control_consumes_estimate"])

    def test_response_delay_and_crosswind_are_detected_from_measurements(self) -> None:
        observer = ClassicalFaultObserver(
            ClassicalObserverConfig(smoothing_alpha=1.0, min_samples_for_fdi=3, delay_threshold_s=0.3)
        )
        observer.update(sample(0.0, crosswind_mps=12.0, roll_command_deg=4.0))
        observer.update(sample(0.2, crosswind_mps=12.0, roll_command_deg=4.0, roll_deg=0.0))
        estimate = observer.update(sample(0.5, crosswind_mps=12.0, roll_command_deg=0.0, roll_deg=1.0))
        self.assertAlmostEqual(estimate.response_delay_s or 0.0, 0.5)
        self.assertIn("response_delay_high", estimate.fdi_flags)
        self.assertIn("crosswind_high", estimate.fdi_flags)

    def test_neural_residual_comparison_is_offline_only(self) -> None:
        observer = ClassicalFaultObserver(ClassicalObserverConfig(smoothing_alpha=1.0, min_samples_for_fdi=1))
        estimate = observer.update(sample(0.0, crosswind_mps=4.0))
        comparison = observer.compare_with_neural_residual(
            estimate,
            {"crosswind_mps": 5.0, "sensor_geometric_bias_m": 1.5},
        )
        self.assertEqual(comparison["comparison_kind"], "offline_classical_vs_neural_residual")
        self.assertFalse(comparison["live_control_consumes_comparison"])
        self.assertFalse(comparison["uses_true_fault_labels"])
        self.assertAlmostEqual(comparison["estimate_delta"]["crosswind_mps"] or 0.0, 1.0)


if __name__ == "__main__":
    unittest.main()
