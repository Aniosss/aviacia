from __future__ import annotations

import math
from dataclasses import dataclass


def _finite_float(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def _clamp(value: float, lower: float, upper: float) -> float:
    return min(upper, max(lower, value))


def _exact_filter_alpha(dt_s: float, tau_s: float) -> float:
    if tau_s == 0.0:
        return 1.0
    return -math.expm1(-dt_s / tau_s)


@dataclass(slots=True)
class PidConfig:
    kp: float
    ki: float
    kd: float
    output_min: float
    output_max: float
    integrator_min: float
    integrator_max: float
    derivative_tau_s: float = 0.15
    error_sign: float = 1.0
    derivative_on_measurement: bool = False
    integrator_leak_tau_s: float | None = None
    tracking_tau_s: float | None = None

    def __post_init__(self) -> None:
        numeric_fields = (
            "kp",
            "ki",
            "kd",
            "output_min",
            "output_max",
            "integrator_min",
            "integrator_max",
            "derivative_tau_s",
            "error_sign",
        )
        for name in numeric_fields:
            setattr(self, name, _finite_float(getattr(self, name), name))

        if self.output_min > self.output_max:
            raise ValueError("output_min must be less than or equal to output_max")
        if self.integrator_min > self.integrator_max:
            raise ValueError("integrator_min must be less than or equal to integrator_max")
        if self.derivative_tau_s < 0.0:
            raise ValueError("derivative_tau_s must be greater than or equal to zero")
        if not isinstance(self.derivative_on_measurement, bool):
            raise ValueError("derivative_on_measurement must be a bool")

        for name in ("integrator_leak_tau_s", "tracking_tau_s"):
            value = getattr(self, name)
            if value is None:
                continue
            validated = _finite_float(value, name)
            if validated <= 0.0:
                raise ValueError(f"{name} must be greater than zero when enabled")
            setattr(self, name, validated)


class PID:
    """PID controller with optional leaky integration and tracking anti-windup.

    ``update(error, dt)`` retains the legacy error-derivative behaviour.  When
    ``derivative_on_measurement`` is enabled, callers must additionally pass the
    plant measurement as ``measurement=...`` so setpoint steps do not create a
    derivative kick.
    """

    _MIN_DT_S = 1e-3

    def __init__(self, config: PidConfig) -> None:
        self.config = config
        self.integral = 0.0
        self.prev_error: float | None = None
        self.derivative = 0.0
        self.last_unconstrained_output: float | None = None
        self.last_output: float | None = None
        self._prev_derivative_input: float | None = None

    def reset(self, *, integral: float = 0.0) -> None:
        """Reset dynamic state, optionally seeding a finite integral value."""

        validated_integral = _finite_float(integral, "integral")
        if not self.config.integrator_min <= validated_integral <= self.config.integrator_max:
            raise ValueError("integral must be within the configured integrator limits")

        self.integral = validated_integral
        self.prev_error = None
        self.derivative = 0.0
        self.last_unconstrained_output = None
        self.last_output = None
        self._prev_derivative_input = None

    def update(
        self,
        measurement_error: float,
        dt_s: float,
        *,
        measurement: float | None = None,
    ) -> float:
        error_input = _finite_float(measurement_error, "measurement_error")
        dt = self._validated_dt(dt_s)
        if measurement is not None:
            measurement = _finite_float(measurement, "measurement")
        if self.config.derivative_on_measurement and measurement is None:
            raise ValueError("measurement is required when derivative_on_measurement is enabled")

        error = self.config.error_sign * error_input
        if self.config.derivative_on_measurement:
            assert measurement is not None
            derivative_input = -self.config.error_sign * measurement
        else:
            derivative_input = error

        if self._prev_derivative_input is None:
            raw_derivative = 0.0
        else:
            raw_derivative = (derivative_input - self._prev_derivative_input) / dt

        derivative_alpha = _exact_filter_alpha(dt, self.config.derivative_tau_s)
        next_derivative = self.derivative + derivative_alpha * (raw_derivative - self.derivative)

        leaked_integral, candidate_integral = self._integral_candidates(error, dt)
        candidate_unconstrained = (
            self.config.kp * error
            + self.config.ki * candidate_integral
            + self.config.kd * next_derivative
        )
        output = _clamp(candidate_unconstrained, self.config.output_min, self.config.output_max)

        integral_output_delta = self.config.ki * (candidate_integral - self.integral)
        may_integrate = (
            self.config.output_min <= candidate_unconstrained <= self.config.output_max
            or (candidate_unconstrained > self.config.output_max and integral_output_delta < 0.0)
            or (candidate_unconstrained < self.config.output_min and integral_output_delta > 0.0)
        )

        self.integral = candidate_integral if may_integrate else leaked_integral
        self.prev_error = error
        self.derivative = next_derivative
        self.last_unconstrained_output = candidate_unconstrained
        self.last_output = output
        self._prev_derivative_input = derivative_input
        return output

    def track(
        self,
        applied_output: float,
        dt_s: float,
        *,
        commanded_output: float | None = None,
    ) -> None:
        """Back-calculate integral state from a downstream-applied command.

        Tracking is disabled unless ``tracking_tau_s`` is configured.  With no
        explicit ``commanded_output``, the most recent output returned by
        :meth:`update` is used.  Callers adding feed-forward or actuator mixing
        should pass both values in the PID output's coordinate system.
        """

        applied = _finite_float(applied_output, "applied_output")
        dt = self._validated_dt(dt_s)
        if commanded_output is not None:
            commanded_output = _finite_float(commanded_output, "commanded_output")

        tracking_tau = self.config.tracking_tau_s
        if tracking_tau is None or self.config.ki == 0.0:
            return

        reference = self.last_output if commanded_output is None else commanded_output
        if reference is None:
            raise RuntimeError("commanded_output is required before the first PID update")

        alpha = _exact_filter_alpha(dt, tracking_tau)
        correction = (applied - reference) * alpha / self.config.ki
        self.integral = _clamp(
            self.integral + correction,
            self.config.integrator_min,
            self.config.integrator_max,
        )

    def _integral_candidates(self, error: float, dt_s: float) -> tuple[float, float]:
        leak_tau = self.config.integrator_leak_tau_s
        if leak_tau is None:
            leaked_integral = self.integral
            integrated_error = error * dt_s
        else:
            decay = math.exp(-dt_s / leak_tau)
            leaked_integral = self.integral * decay
            integrated_error = error * leak_tau * (1.0 - decay)

        leaked_integral = _clamp(
            leaked_integral,
            self.config.integrator_min,
            self.config.integrator_max,
        )
        candidate_integral = _clamp(
            leaked_integral + integrated_error,
            self.config.integrator_min,
            self.config.integrator_max,
        )
        return leaked_integral, candidate_integral

    @classmethod
    def _validated_dt(cls, dt_s: float) -> float:
        dt = _finite_float(dt_s, "dt_s")
        if dt <= 0.0:
            return cls._MIN_DT_S
        return dt
