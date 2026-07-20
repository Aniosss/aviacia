from __future__ import annotations

import math
import unittest

from xp_pid_bridge.pid import PID, PidConfig


def make_config(**overrides: object) -> PidConfig:
    values: dict[str, object] = {
        "kp": 0.0,
        "ki": 0.0,
        "kd": 0.0,
        "output_min": -100.0,
        "output_max": 100.0,
        "integrator_min": -100.0,
        "integrator_max": 100.0,
        "derivative_tau_s": 0.15,
        "error_sign": 1.0,
    }
    values.update(overrides)
    return PidConfig(**values)  # type: ignore[arg-type]


class PIDTests(unittest.TestCase):
    def test_legacy_update_signature_and_default_integrator_are_preserved(self) -> None:
        pid = PID(make_config(kp=2.0, ki=3.0))

        output = pid.update(4.0, 0.5)

        self.assertAlmostEqual(pid.integral, 2.0)
        self.assertAlmostEqual(output, 14.0)

    def test_derivative_filter_uses_exact_exponential_discretization(self) -> None:
        pid = PID(make_config(kd=1.0, derivative_tau_s=2.0))
        pid.update(0.0, 1.0)

        output = pid.update(3.0, 1.0)

        expected = 3.0 * (1.0 - math.exp(-0.5))
        self.assertAlmostEqual(pid.derivative, expected, places=12)
        self.assertAlmostEqual(output, expected, places=12)

    def test_zero_derivative_time_constant_disables_filtering(self) -> None:
        pid = PID(make_config(kd=1.0, derivative_tau_s=0.0))
        pid.update(1.0, 0.5)

        self.assertAlmostEqual(pid.update(3.0, 0.5), 4.0)

    def test_derivative_on_measurement_avoids_setpoint_kick(self) -> None:
        pid = PID(
            make_config(
                kd=1.0,
                derivative_tau_s=0.0,
                derivative_on_measurement=True,
            )
        )
        pid.update(0.0, 1.0, measurement=5.0)

        setpoint_step_output = pid.update(10.0, 1.0, measurement=5.0)
        measurement_step_output = pid.update(9.0, 1.0, measurement=6.0)

        self.assertAlmostEqual(setpoint_step_output, 0.0)
        self.assertAlmostEqual(measurement_step_output, -1.0)

    def test_derivative_on_measurement_requires_measurement_without_mutating_state(self) -> None:
        pid = PID(make_config(kd=1.0, derivative_on_measurement=True))

        with self.assertRaisesRegex(ValueError, "measurement"):
            pid.update(1.0, 0.1)

        self.assertIsNone(pid.prev_error)
        self.assertEqual(pid.derivative, 0.0)
        self.assertEqual(pid.integral, 0.0)

    def test_leaky_integrator_uses_exact_constant_error_solution(self) -> None:
        pid = PID(make_config(ki=1.0, integrator_leak_tau_s=4.0))

        pid.update(2.0, 1.5)

        expected = 2.0 * 4.0 * (1.0 - math.exp(-1.5 / 4.0))
        self.assertAlmostEqual(pid.integral, expected, places=12)

    def test_leaky_integrator_decays_exponentially_at_zero_error(self) -> None:
        pid = PID(make_config(ki=1.0, integrator_leak_tau_s=3.0))
        pid.reset(integral=6.0)

        pid.update(0.0, 1.25)

        self.assertAlmostEqual(pid.integral, 6.0 * math.exp(-1.25 / 3.0), places=12)

    def test_conditional_anti_windup_blocks_windup_but_permits_unwind(self) -> None:
        pid = PID(
            make_config(
                ki=1.0,
                output_min=-1.0,
                output_max=1.0,
                integrator_min=-10.0,
                integrator_max=10.0,
            )
        )
        pid.reset(integral=2.0)

        self.assertAlmostEqual(pid.update(1.0, 0.5), 1.0)
        self.assertAlmostEqual(pid.integral, 2.0)

        self.assertAlmostEqual(pid.update(-1.0, 0.5), 1.0)
        self.assertAlmostEqual(pid.integral, 1.5)

    def test_external_tracking_back_calculation_is_exact(self) -> None:
        pid = PID(make_config(ki=2.0, tracking_tau_s=2.0))
        pid.reset(integral=1.0)
        self.assertAlmostEqual(pid.update(0.0, 0.1), 2.0)

        pid.track(applied_output=0.0, dt_s=2.0)

        self.assertAlmostEqual(pid.integral, math.exp(-1.0), places=12)

    def test_tracking_accepts_explicit_command_reference_and_clamps_integral(self) -> None:
        pid = PID(
            make_config(
                ki=1.0,
                integrator_min=-0.5,
                integrator_max=0.5,
                tracking_tau_s=0.1,
            )
        )

        pid.track(applied_output=-10.0, dt_s=1.0, commanded_output=10.0)

        self.assertEqual(pid.integral, -0.5)

    def test_tracking_without_prior_update_requires_explicit_reference(self) -> None:
        pid = PID(make_config(ki=1.0, tracking_tau_s=1.0))

        with self.assertRaisesRegex(RuntimeError, "commanded_output"):
            pid.track(applied_output=0.0, dt_s=0.1)

    def test_tracking_is_disabled_by_default(self) -> None:
        pid = PID(make_config(ki=1.0))
        pid.reset(integral=2.0)
        pid.update(0.0, 0.1)

        pid.track(applied_output=0.0, dt_s=1.0)

        self.assertEqual(pid.integral, 2.0)

    def test_invalid_config_is_rejected(self) -> None:
        invalid_overrides = (
            {"kp": math.nan},
            {"output_min": 2.0, "output_max": 1.0},
            {"integrator_min": 2.0, "integrator_max": 1.0},
            {"derivative_tau_s": -0.1},
            {"integrator_leak_tau_s": 0.0},
            {"tracking_tau_s": math.inf},
            {"derivative_on_measurement": 1},
        )

        for overrides in invalid_overrides:
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                make_config(**overrides)

    def test_non_finite_update_input_is_rejected_without_state_corruption(self) -> None:
        pid = PID(make_config(kp=1.0, ki=1.0, kd=1.0))
        pid.update(1.0, 0.1)
        snapshot = (pid.integral, pid.prev_error, pid.derivative, pid.last_output)

        for error, dt_s in ((math.nan, 0.1), (1.0, math.inf)):
            with self.subTest(error=error, dt_s=dt_s), self.assertRaises(ValueError):
                pid.update(error, dt_s)
            self.assertEqual(
                (pid.integral, pid.prev_error, pid.derivative, pid.last_output),
                snapshot,
            )

    def test_reset_clears_all_dynamic_state_and_validates_integral(self) -> None:
        pid = PID(make_config(kp=1.0, ki=1.0, kd=1.0))
        pid.update(1.0, 0.1)

        pid.reset(integral=-3.0)

        self.assertEqual(pid.integral, -3.0)
        self.assertIsNone(pid.prev_error)
        self.assertEqual(pid.derivative, 0.0)
        self.assertIsNone(pid.last_output)
        with self.assertRaises(ValueError):
            pid.reset(integral=math.nan)


if __name__ == "__main__":
    unittest.main()
