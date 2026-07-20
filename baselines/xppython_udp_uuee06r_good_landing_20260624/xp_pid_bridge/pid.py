from __future__ import annotations

from dataclasses import dataclass

from .packets import clamp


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


class PID:
    def __init__(self, config: PidConfig) -> None:
        self.config = config
        self.integral = 0.0
        self.prev_error: float | None = None
        self.derivative = 0.0

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = None
        self.derivative = 0.0

    def update(self, measurement_error: float, dt_s: float) -> float:
        if dt_s <= 0.0:
            dt_s = 1e-3

        error = self.config.error_sign * measurement_error
        candidate_integral = clamp(
            self.integral + error * dt_s,
            self.config.integrator_min,
            self.config.integrator_max,
        )

        if self.prev_error is None:
            raw_derivative = 0.0
        else:
            raw_derivative = (error - self.prev_error) / dt_s

        beta = dt_s / (self.config.derivative_tau_s + dt_s)
        self.derivative = (1.0 - beta) * self.derivative + beta * raw_derivative

        unconstrained = (
            self.config.kp * error
            + self.config.ki * candidate_integral
            + self.config.kd * self.derivative
        )
        output = clamp(unconstrained, self.config.output_min, self.config.output_max)

        if output == unconstrained:
            self.integral = candidate_integral
        self.prev_error = error
        return output

