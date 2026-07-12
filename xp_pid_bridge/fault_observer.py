"""Causal classical observer/FDI baseline for adaptive-PID experiments.

The observer consumes only measurements, classical commands and a geometric
reference residual.  It deliberately has no ``FaultProfile`` input: scenario
truth belongs to offline evaluation, never to the live scheduler/actor.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any, Mapping


def _clamp(value: float, lower: float, upper: float) -> float:
    return min(upper, max(lower, value))


def _finite(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


@dataclass(frozen=True, slots=True)
class ObserverSample:
    sim_time_s: float
    crosswind_mps: float
    indicated_geometric_error_m: float
    reference_geometric_error_m: float
    roll_deg: float
    vertical_speed_mps: float
    roll_command_deg: float
    pitch_command_deg: float
    common_thrust_command_norm: float
    left_engine_response_norm: float
    right_engine_response_norm: float


@dataclass(frozen=True, slots=True)
class ClassicalObserverConfig:
    smoothing_alpha: float = 0.25
    command_excitation_deg: float = 2.0
    roll_response_per_command_deg_s: float = 0.45
    pitch_response_per_command_mps2: float = 0.35
    response_rate_threshold: float = 0.25
    sensor_bias_threshold_m: float = 8.0
    low_effectiveness_threshold: float = 0.55
    engine_asymmetry_threshold: float = 0.20
    delay_threshold_s: float = 0.35
    crosswind_alert_mps: float = 10.0
    min_samples_for_fdi: int = 3

    def __post_init__(self) -> None:
        _finite(self.smoothing_alpha, "smoothing_alpha")
        if not 0.0 < self.smoothing_alpha <= 1.0:
            raise ValueError("smoothing_alpha must be within (0, 1]")
        for name in self.__dataclass_fields__:
            if name == "smoothing_alpha":
                continue
            _finite(getattr(self, name), name)


@dataclass(frozen=True, slots=True)
class ClassicalObserverEstimate:
    sample_count: int
    crosswind_mps: float
    sensor_geometric_bias_m: float
    response_delay_s: float | None
    roll_effectiveness: float | None
    pitch_effectiveness: float | None
    engine_left_effectiveness: float | None
    engine_right_effectiveness: float | None
    confidence: float
    fdi_flags: tuple[str, ...]

    def as_dict(self) -> dict[str, Any]:
        result = asdict(self)
        result["observer_kind"] = "classical_causal_fdi_v1"
        result["live_control_consumes_estimate"] = False
        result["uses_true_fault_labels"] = False
        return result


class ClassicalFaultObserver:
    """Exponentially-smoothed residual observer with transparent FDI gates."""

    def __init__(self, config: ClassicalObserverConfig | None = None) -> None:
        self.config = config or ClassicalObserverConfig()
        self._sample_count = 0
        self._last_sample: ObserverSample | None = None
        self._crosswind_mps: float | None = None
        self._sensor_bias_m: float | None = None
        self._roll_effectiveness: float | None = None
        self._pitch_effectiveness: float | None = None
        self._engine_left_effectiveness: float | None = None
        self._engine_right_effectiveness: float | None = None
        self._response_delay_s: float | None = None
        self._pending_roll_command_time_s: float | None = None

    def reset(self) -> None:
        self.__init__(self.config)

    def update(self, sample: ObserverSample) -> ClassicalObserverEstimate:
        self._validate_sample(sample)
        previous = self._last_sample
        alpha = self.config.smoothing_alpha
        self._sample_count += 1
        self._crosswind_mps = self._ewma(self._crosswind_mps, sample.crosswind_mps, alpha)
        bias = sample.indicated_geometric_error_m - sample.reference_geometric_error_m
        self._sensor_bias_m = self._ewma(self._sensor_bias_m, bias, alpha)

        if sample.common_thrust_command_norm >= 0.10:
            left = _clamp(sample.left_engine_response_norm / sample.common_thrust_command_norm, 0.0, 1.0)
            right = _clamp(sample.right_engine_response_norm / sample.common_thrust_command_norm, 0.0, 1.0)
            self._engine_left_effectiveness = self._ewma(self._engine_left_effectiveness, left, alpha)
            self._engine_right_effectiveness = self._ewma(self._engine_right_effectiveness, right, alpha)

        if previous is not None:
            dt_s = sample.sim_time_s - previous.sim_time_s
            if 1e-3 <= dt_s <= 2.0:
                roll_rate = (sample.roll_deg - previous.roll_deg) / dt_s
                vertical_accel = (sample.vertical_speed_mps - previous.vertical_speed_mps) / dt_s
                if abs(previous.roll_command_deg) >= self.config.command_excitation_deg:
                    expected = abs(previous.roll_command_deg) * self.config.roll_response_per_command_deg_s
                    observed = abs(roll_rate)
                    self._roll_effectiveness = self._ewma(
                        self._roll_effectiveness,
                        _clamp(observed / max(expected, 1e-6), 0.0, 1.0),
                        alpha,
                    )
                    if self._pending_roll_command_time_s is None:
                        self._pending_roll_command_time_s = previous.sim_time_s
                if abs(previous.pitch_command_deg) >= self.config.command_excitation_deg:
                    expected = abs(previous.pitch_command_deg) * self.config.pitch_response_per_command_mps2
                    self._pitch_effectiveness = self._ewma(
                        self._pitch_effectiveness,
                        _clamp(abs(vertical_accel) / max(expected, 1e-6), 0.0, 1.0),
                        alpha,
                    )
                if (
                    self._pending_roll_command_time_s is not None
                    and abs(roll_rate) >= self.config.response_rate_threshold
                ):
                    observed_delay = max(0.0, sample.sim_time_s - self._pending_roll_command_time_s)
                    self._response_delay_s = self._ewma(self._response_delay_s, observed_delay, alpha)
                    self._pending_roll_command_time_s = None

        self._last_sample = sample
        return self.estimate()

    def estimate(self) -> ClassicalObserverEstimate:
        flags: list[str] = []
        ready = self._sample_count >= self.config.min_samples_for_fdi
        if ready and self._sensor_bias_m is not None and abs(self._sensor_bias_m) >= self.config.sensor_bias_threshold_m:
            flags.append("sensor_geometric_bias_suspected")
        if ready and self._roll_effectiveness is not None and self._roll_effectiveness < self.config.low_effectiveness_threshold:
            flags.append("roll_effectiveness_low")
        if ready and self._pitch_effectiveness is not None and self._pitch_effectiveness < self.config.low_effectiveness_threshold:
            flags.append("pitch_effectiveness_low")
        if (
            ready
            and self._engine_left_effectiveness is not None
            and self._engine_right_effectiveness is not None
            and abs(self._engine_left_effectiveness - self._engine_right_effectiveness)
            >= self.config.engine_asymmetry_threshold
        ):
            flags.append("engine_asymmetry_suspected")
        if ready and self._response_delay_s is not None and self._response_delay_s >= self.config.delay_threshold_s:
            flags.append("response_delay_high")
        if ready and self._crosswind_mps is not None and abs(self._crosswind_mps) >= self.config.crosswind_alert_mps:
            flags.append("crosswind_high")

        observed_groups = sum(
            value is not None
            for value in (
                self._crosswind_mps,
                self._sensor_bias_m,
                self._roll_effectiveness,
                self._pitch_effectiveness,
                self._engine_left_effectiveness,
                self._engine_right_effectiveness,
            )
        )
        confidence = min(1.0, self._sample_count / max(self.config.min_samples_for_fdi, 1))
        confidence *= observed_groups / 6.0
        return ClassicalObserverEstimate(
            sample_count=self._sample_count,
            crosswind_mps=self._crosswind_mps if self._crosswind_mps is not None else math.nan,
            sensor_geometric_bias_m=self._sensor_bias_m if self._sensor_bias_m is not None else math.nan,
            response_delay_s=self._response_delay_s,
            roll_effectiveness=self._roll_effectiveness,
            pitch_effectiveness=self._pitch_effectiveness,
            engine_left_effectiveness=self._engine_left_effectiveness,
            engine_right_effectiveness=self._engine_right_effectiveness,
            confidence=confidence,
            fdi_flags=tuple(flags),
        )

    @staticmethod
    def compare_with_neural_residual(
        classical: ClassicalObserverEstimate,
        neural_hidden_state: Mapping[str, Any],
    ) -> dict[str, Any]:
        """Compare offline estimates; neither side gains live control authority."""

        pairs = {
            "crosswind_mps": classical.crosswind_mps,
            "sensor_geometric_bias_m": classical.sensor_geometric_bias_m,
            "roll_effectiveness": classical.roll_effectiveness,
            "pitch_effectiveness": classical.pitch_effectiveness,
            "engine_left_effectiveness": classical.engine_left_effectiveness,
            "engine_right_effectiveness": classical.engine_right_effectiveness,
        }
        deltas: dict[str, float | None] = {}
        for key, value in pairs.items():
            candidate = neural_hidden_state.get(key)
            if value is None or not isinstance(candidate, (int, float)) or not math.isfinite(candidate):
                deltas[key] = None
            else:
                deltas[key] = float(candidate) - value
        return {
            "comparison_kind": "offline_classical_vs_neural_residual",
            "classical_confidence": classical.confidence,
            "classical_fdi_flags": list(classical.fdi_flags),
            "estimate_delta": deltas,
            "live_control_consumes_comparison": False,
            "uses_true_fault_labels": False,
        }

    @staticmethod
    def _ewma(previous: float | None, current: float, alpha: float) -> float:
        return current if previous is None else previous + alpha * (current - previous)

    @staticmethod
    def _validate_sample(sample: ObserverSample) -> None:
        for name in sample.__dataclass_fields__:
            _finite(getattr(sample, name), name)
