from __future__ import annotations

"""Replay the APPROACH pitch command surface from recorded controller ticks.

This holds the measured trajectory fixed. It is a rejection/ranking aid for a
small vertical-law change, never a flight-dynamics simulation or live approval.
"""

import argparse
import json
import math
import re
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]


def _number(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


_RAW_GUIDANCE_FIELDS = {
    "gsvt": "glideslope_target_vs_mps",
    "gsvils": "glideslope_ils_target_vs_mps",
    "gsvgeo": "glideslope_geometric_target_vs_mps",
    "praw": "pitch_raw_cmd_deg",
    "hppa": "intercept_high_path_recovery_pitch_assist_deg",
}


def _guidance_with_raw_fallback(record: dict[str, Any]) -> dict[str, Any]:
    """Fill current collector omissions from the lossless raw controller line."""
    nested = record.get("guidance")
    guidance = dict(nested) if isinstance(nested, dict) else dict(record)
    raw = record.get("raw")
    if not isinstance(raw, str):
        return guidance
    raw_pairs = dict(re.findall(r"(?<!\S)([^=\s]+)=([^\s]+)", raw))
    for raw_key, guidance_key in _RAW_GUIDANCE_FIELDS.items():
        if _number(guidance.get(guidance_key)) is not None:
            continue
        try:
            value = float(raw_pairs[raw_key])
        except (KeyError, TypeError, ValueError):
            value = None
        if value is not None and not math.isfinite(value):
            value = None
        if value is not None:
            guidance[guidance_key] = value
    return guidance


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * _clamp(fraction, 0.0, 1.0))]


def _sign_reversals(values: list[float], deadband: float = 0.25) -> int:
    previous = 0
    reversals = 0
    for value in values:
        sign = 1 if value > deadband else -1 if value < -deadband else 0
        if sign and previous and sign != previous:
            reversals += 1
        if sign:
            previous = sign
    return reversals


def _term_summary(values: list[float]) -> dict[str, float | None]:
    """Summarize one additive pitch-law term without implying causality."""
    return {
        "min_deg": min(values) if values else None,
        "max_deg": max(values) if values else None,
        "peak_to_peak_deg": max(values) - min(values) if values else None,
        "abs_p95_deg": _percentile([abs(value) for value in values], 0.95),
    }


def _effective_vs_gain(
    config: dict[str, Any],
    vertical_speed_mps: float,
    geometric_altitude_error_m: float | None,
    target_vs_mps: float | None = None,
) -> float:
    nominal_gain = float(config.get("glideslope_vs_gain", 0.75))
    below_path_gate_m = float(
        config.get("glideslope_vs_gain_high_rate_disable_below_profile_error_m", math.inf)
    )
    above_path_gate_m = float(
        config.get("glideslope_vs_gain_high_rate_disable_above_profile_error_m", -math.inf)
    )
    if (
        geometric_altitude_error_m is not None
        and (
            (
                math.isfinite(below_path_gate_m)
                and geometric_altitude_error_m >= below_path_gate_m
            )
            or (
                math.isfinite(above_path_gate_m)
                and geometric_altitude_error_m <= above_path_gate_m
            )
        )
    ):
        high_rate_gain = nominal_gain
    else:
        start_mps = float(config.get("glideslope_vs_gain_high_rate_start_mps", math.inf))
        full_mps = float(config.get("glideslope_vs_gain_high_rate_full_mps", math.inf))
        if (
            not math.isfinite(vertical_speed_mps)
            or not math.isfinite(start_mps)
            or not math.isfinite(full_mps)
            or start_mps < 0.0
            or full_mps <= start_mps
            or abs(vertical_speed_mps) <= start_mps
        ):
            high_rate_gain = nominal_gain
        else:
            progress = _clamp((abs(vertical_speed_mps) - start_mps) / (full_mps - start_mps), 0.0, 1.0)
            smooth_progress = progress * progress * (3.0 - 2.0 * progress)
            min_scale = _clamp(float(config.get("glideslope_vs_gain_high_rate_min_scale", 1.0)), 0.0, 1.0)
            high_rate_gain = nominal_gain * (1.0 - smooth_progress * (1.0 - min_scale))

    error_start_mps = float(config.get("glideslope_vs_gain_error_start_mps", math.inf))
    error_full_mps = float(config.get("glideslope_vs_gain_error_full_mps", math.inf))
    if (
        target_vs_mps is None
        or not math.isfinite(target_vs_mps)
        or not math.isfinite(vertical_speed_mps)
        or not math.isfinite(error_start_mps)
        or not math.isfinite(error_full_mps)
        or error_start_mps < 0.0
        or error_full_mps <= error_start_mps
    ):
        return high_rate_gain
    error_mps = abs(target_vs_mps - vertical_speed_mps)
    if error_mps <= error_start_mps:
        return high_rate_gain
    progress = _clamp((error_mps - error_start_mps) / (error_full_mps - error_start_mps), 0.0, 1.0)
    smooth_progress = progress * progress * (3.0 - 2.0 * progress)
    min_scale = _clamp(float(config.get("glideslope_vs_gain_error_min_scale", 1.0)), 0.0, 1.0)
    return high_rate_gain * (1.0 - smooth_progress * (1.0 - min_scale))


def _scheduled_ils_blend(config: dict[str, Any], distance_to_threshold_m: float | None) -> float:
    """Mirror the controller's optional C1 final ILS-weight schedule."""
    base_blend = _clamp(float(config.get("geometric_profile_ils_blend", 1.0)), 0.0, 1.0)
    final_blend = _number(config.get("geometric_profile_ils_final_blend"))
    start_distance_m = _number(config.get("geometric_profile_ils_final_blend_start_distance_m"))
    full_distance_m = _number(config.get("geometric_profile_ils_final_blend_full_distance_m"))
    if (
        final_blend is None
        or distance_to_threshold_m is None
        or start_distance_m is None
        or full_distance_m is None
        or start_distance_m <= full_distance_m
        or full_distance_m < 0.0
        or distance_to_threshold_m >= start_distance_m
    ):
        return base_blend
    if distance_to_threshold_m <= full_distance_m:
        return _clamp(final_blend, 0.0, 1.0)
    progress = _clamp(
        (start_distance_m - distance_to_threshold_m) / (start_distance_m - full_distance_m), 0.0, 1.0
    )
    smooth_progress = progress * progress * (3.0 - 2.0 * progress)
    return base_blend + smooth_progress * (_clamp(final_blend, 0.0, 1.0) - base_blend)


def _effective_ils_blend(
    config: dict[str, Any], geometric_altitude_error_m: float | None, distance_to_threshold_m: float | None
) -> tuple[float, bool]:
    """Mirror the scheduled ILS weight and optional low-path arbitration."""
    configured_blend = _scheduled_ils_blend(config, distance_to_threshold_m)
    if (
        not bool(config.get("low_path_geometry_blend_guard_enabled", False))
        or geometric_altitude_error_m is None
    ):
        return configured_blend, False
    start_error_m = float(config.get("low_path_geometry_blend_guard_start_error_m", math.inf))
    full_error_m = float(config.get("low_path_geometry_blend_guard_full_error_m", math.inf))
    if (
        not math.isfinite(start_error_m)
        or not math.isfinite(full_error_m)
        or geometric_altitude_error_m <= start_error_m
    ):
        return configured_blend, False
    if full_error_m <= start_error_m:
        progress = 1.0
    else:
        progress = _clamp(
            (geometric_altitude_error_m - start_error_m) / (full_error_m - start_error_m), 0.0, 1.0
        )
    smooth_progress = progress * progress * (3.0 - 2.0 * progress)
    minimum_blend = _clamp(float(config.get("low_path_geometry_blend_guard_min_ils_blend", 1.0)), 0.0, 1.0)
    return configured_blend + smooth_progress * (minimum_blend - configured_blend), smooth_progress > 0.0


def _apply_high_path_geometry_guard(
    config: dict[str, Any],
    configured_blend: float,
    geometric_altitude_error_m: float | None,
    ils_target_vs_mps: float | None,
    geometric_target_vs_mps: float | None,
) -> tuple[float, bool]:
    """Mirror live high-path arbitration without weakening final ILS capture."""
    if (
        not bool(config.get("high_path_geometry_blend_guard_enabled", False))
        or geometric_altitude_error_m is None
        or ils_target_vs_mps is None
        or geometric_target_vs_mps is None
        or ils_target_vs_mps <= geometric_target_vs_mps
    ):
        return configured_blend, False
    start_error_m = float(config.get("high_path_geometry_blend_guard_start_error_m", math.inf))
    full_error_m = float(config.get("high_path_geometry_blend_guard_full_error_m", math.inf))
    above_path_error_m = -geometric_altitude_error_m
    if (
        not math.isfinite(start_error_m)
        or not math.isfinite(full_error_m)
        or above_path_error_m <= start_error_m
    ):
        return configured_blend, False
    if full_error_m <= start_error_m:
        progress = 1.0
    else:
        progress = _clamp((above_path_error_m - start_error_m) / (full_error_m - start_error_m), 0.0, 1.0)
    smooth_progress = progress * progress * (3.0 - 2.0 * progress)
    minimum_blend = _clamp(float(config.get("high_path_geometry_blend_guard_min_ils_blend", 1.0)), 0.0, 1.0)
    return configured_blend + smooth_progress * (minimum_blend - configured_blend), smooth_progress > 0.0


def _geometric_target_vs(
    guidance: dict[str, Any], state: dict[str, Any], config: dict[str, Any], geometric_altitude_error_m: float | None
) -> float | None:
    nominal_descent = _number(guidance.get("glideslope_nominal_descent_mps"))
    if nominal_descent is None:
        speed_mps = _number(state.get("ground_speed_mps"))
        if speed_mps is None or speed_mps <= 20.0:
            speed_mps = _number(state.get("indicated_airspeed_mps"))
        if speed_mps is not None:
            nominal_descent = -speed_mps * math.tan(
                math.radians(float(config.get("glideslope_nominal_deg", 3.0)))
            )
    if nominal_descent is not None and geometric_altitude_error_m is not None:
        correction = _clamp(
            float(config.get("geometric_profile_vs_gain", 0.012)) * geometric_altitude_error_m,
            -abs(float(config.get("geometric_profile_vs_correction_limit_mps", 3.0))),
            abs(float(config.get("geometric_profile_vs_correction_limit_mps", 3.0))),
        )
        return nominal_descent + correction
    return _number(guidance.get("glideslope_geometric_target_vs_mps"))


def _ils_target_vs(
    guidance: dict[str, Any],
    state: dict[str, Any],
    errors: dict[str, Any],
    config: dict[str, Any],
    raw_deviation_override_dots: float | None = None,
) -> tuple[float | None, bool]:
    """Recompute the live ILS vertical-speed target when raw deviation is available.

    Old logs contain the already-computed target. That is still a valid fallback,
    but it cannot expose the effect of an ILS-gain-only candidate profile.
    """
    recorded_target = _number(guidance.get("glideslope_ils_target_vs_mps"))
    raw_deviation_dots = raw_deviation_override_dots
    if raw_deviation_dots is None:
        raw_deviation_dots = _number(state.get("glideslope_deviation_dots"))
    if raw_deviation_dots is None:
        raw_deviation_dots = _number(errors.get("glideslope_dots"))
    if raw_deviation_dots is None:
        return recorded_target, False

    nominal_descent = _number(guidance.get("glideslope_nominal_descent_mps"))
    if nominal_descent is None:
        speed_mps = _number(state.get("ground_speed_mps"))
        if speed_mps is None or speed_mps <= 20.0:
            speed_mps = _number(state.get("indicated_airspeed_mps"))
        if speed_mps is not None:
            nominal_descent = -speed_mps * math.tan(
                math.radians(float(config.get("glideslope_nominal_deg", 3.0)))
            )
    if nominal_descent is None:
        return recorded_target, False

    signed_deviation = float(config.get("glideslope_vertical_sign", 1.0)) * raw_deviation_dots
    deadband_dots = max(0.0, float(config.get("glideslope_error_deadband_dots", 0.0)))
    shaped_magnitude = max(0.0, abs(signed_deviation) - deadband_dots)
    shaped_deviation = math.copysign(shaped_magnitude, signed_deviation)
    active_gain = float(config.get("glideslope_vs_error_gain_mps_per_dot", 1.6))
    distance_to_threshold_m = _number(state.get("distance_to_threshold_m"))
    far_distance_m = float(config.get("glideslope_vs_error_gain_far_distance_m", math.inf))
    near_distance_m = float(config.get("glideslope_vs_error_gain_near_distance_m", 0.0))
    near_gain = _number(config.get("glideslope_vs_error_gain_near_mps_per_dot"))
    if (
        near_gain is not None
        and distance_to_threshold_m is not None
        and math.isfinite(far_distance_m)
        and far_distance_m > near_distance_m >= 0.0
        and distance_to_threshold_m < far_distance_m
    ):
        near_blend = _clamp(
            (far_distance_m - distance_to_threshold_m) / (far_distance_m - near_distance_m),
            0.0,
            1.0,
        )
        active_gain += near_blend * (near_gain - active_gain)
    if shaped_deviation < 0.0:
        active_gain *= float(config.get("glideslope_vs_error_negative_gain_scale", 1.0))
    correction_limit_mps = max(
        0.0, float(config.get("glideslope_vs_error_correction_limit_mps", math.inf))
    )
    correction_mps = active_gain * shaped_deviation
    if math.isfinite(correction_limit_mps):
        correction_mps = _clamp(correction_mps, -correction_limit_mps, correction_limit_mps)
    return nominal_descent - correction_mps, True


def _filtered_ils_error(
    raw_error_dots: float | None,
    config: dict[str, Any],
    time_s: float | None,
    previous_error_dots: float | None,
    previous_time_s: float | None,
) -> tuple[float | None, float | None, bool]:
    """Mirror the live causal GS-input filter for fixed-trajectory replay."""
    if raw_error_dots is None:
        return None, None, False
    enabled = bool(config.get("glideslope_error_filter_enabled", False))
    tau_s = float(config.get("glideslope_error_filter_tau_s", 0.0))
    if (
        not enabled
        or not math.isfinite(tau_s)
        or tau_s <= 0.0
        or time_s is None
    ):
        return raw_error_dots, previous_error_dots, False
    if previous_time_s is None or previous_error_dots is None:
        return raw_error_dots, raw_error_dots, True
    dt_s = time_s - previous_time_s
    if not math.isfinite(dt_s) or dt_s <= 1e-3:
        return raw_error_dots, raw_error_dots, True
    alpha = 1.0 - math.exp(-dt_s / tau_s)
    filtered = previous_error_dots + alpha * (raw_error_dots - previous_error_dots)
    return filtered, filtered, True


def _final_above_profile_guard(
    config: dict[str, Any],
    distance_to_threshold_m: float | None,
    geometric_altitude_error_m: float | None,
    target_vs_mps: float,
) -> tuple[float, bool]:
    """Mirror the bounded final high-path descent guard used in APPROACH."""
    if (
        not bool(config.get("geometric_glideslope_enabled", False))
        or distance_to_threshold_m is None
        or geometric_altitude_error_m is None
    ):
        return target_vs_mps, False
    guard_distance_m = float(config.get("final_above_profile_guard_distance_m", 0.0))
    guard_error_m = float(config.get("final_above_profile_guard_error_m", 30.0))
    if (
        not math.isfinite(guard_distance_m)
        or not math.isfinite(guard_error_m)
        or guard_distance_m <= 0.0
        or distance_to_threshold_m > guard_distance_m
        or geometric_altitude_error_m > -guard_error_m
    ):
        return target_vs_mps, False

    guarded_target_vs_mps = float(config.get("final_above_profile_target_vs_mps", -5.0))
    blend_width_m = float(config.get("final_above_profile_guard_blend_width_m", 0.0))
    if math.isfinite(blend_width_m) and blend_width_m > 0.0:
        high_path_excess_m = max(0.0, -geometric_altitude_error_m - guard_error_m)
        blend = _clamp(high_path_excess_m / blend_width_m, 0.0, 1.0)
        guarded_target_vs_mps = target_vs_mps + blend * (guarded_target_vs_mps - target_vs_mps)
    return min(target_vs_mps, guarded_target_vs_mps), True


def _approach_oversink_pitch_floor(
    config: dict[str, Any],
    distance_to_threshold_m: float | None,
    geometric_altitude_error_m: float | None,
    target_vs_mps: float,
    vertical_speed_mps: float,
    q_deg_s: float,
) -> tuple[float, bool]:
    """Mirror the opt-in final guard that arrests only excess sink."""
    if (
        not bool(config.get("approach_geometric_oversink_guard_enabled", False))
        or distance_to_threshold_m is None
        or geometric_altitude_error_m is None
        or distance_to_threshold_m
        > float(config.get("approach_geometric_oversink_guard_distance_m", 0.0))
        or geometric_altitude_error_m
        > -abs(float(config.get("approach_geometric_oversink_guard_high_path_error_m", math.inf)))
    ):
        return 0.0, False
    excess = max(
        0.0,
        target_vs_mps - vertical_speed_mps
        - max(0.0, float(config.get("approach_geometric_oversink_guard_margin_mps", 0.0))),
    )
    if excess <= 0.0:
        return 0.0, False
    floor = _clamp(
        float(config.get("approach_geometric_oversink_guard_gain_deg_per_mps", 0.0)) * excess
        - float(config.get("approach_geometric_oversink_guard_pitch_rate_damping_gain", 0.0))
        * max(0.0, q_deg_s),
        0.0,
        max(0.0, float(config.get("approach_geometric_oversink_guard_max_pitch_deg", 0.0))),
    )
    return floor, True


def _record_time_s(record: dict[str, Any], state: dict[str, Any]) -> float | None:
    return _number(record.get("elapsed_after_spawn_s")) or _number(record.get("sim_time_s")) or _number(
        state.get("sim_time_s")
    )


def _replay_time_s(
    record: dict[str, Any], state: dict[str, Any], config: dict[str, Any]
) -> tuple[float | None, str]:
    """Return recorded time, or an explicitly labelled sequence-time approximation."""
    recorded_time_s = _record_time_s(record, state)
    if recorded_time_s is not None:
        return recorded_time_s, "recorded"
    sequence = _number(record.get("seq"))
    plugin = config.get("plugin")
    plugin_rate_hz = _number(plugin.get("send_rate_hz")) if isinstance(plugin, dict) else None
    rate_hz = _number(config.get("offline_replay_sequence_rate_hz")) or plugin_rate_hz
    if sequence is not None and rate_hz is not None and rate_hz > 0.0:
        return sequence / rate_hz, "sequence_derived"
    return None, "missing"


def _approach_vs_integral_correction(
    config: dict[str, Any],
    distance_to_threshold_m: float | None,
    target_vs_mps: float,
    vertical_speed_mps: float,
    time_s: float | None,
    previous_time_s: float | None,
    accumulated_error_m: float,
) -> tuple[float, float, bool]:
    """Mirror the opt-in bounded VS integral against replayed controller ticks."""
    start_distance_m = float(config.get("approach_vs_integral_start_distance_m", 0.0))
    stop_distance_m = float(config.get("approach_vs_integral_stop_distance_m", 0.0))
    gain_deg_per_m = float(config.get("approach_vs_integral_gain_deg_per_m", 0.0))
    limit_m = abs(float(config.get("approach_vs_integral_limit_m", 0.0)))
    max_abs_pitch_deg = abs(float(config.get("approach_vs_integral_max_abs_pitch_deg", 0.0)))
    if (
        not bool(config.get("approach_vs_integral_enabled", False))
        or distance_to_threshold_m is None
        or not math.isfinite(start_distance_m)
        or not math.isfinite(stop_distance_m)
        or start_distance_m <= stop_distance_m
        or stop_distance_m < 0.0
        or not stop_distance_m <= distance_to_threshold_m <= start_distance_m
        or not math.isfinite(target_vs_mps)
        or not math.isfinite(vertical_speed_mps)
        or time_s is None
        or previous_time_s is None
        or not math.isfinite(gain_deg_per_m)
        or gain_deg_per_m == 0.0
        or not math.isfinite(limit_m)
        or limit_m <= 0.0
        or not math.isfinite(max_abs_pitch_deg)
        or max_abs_pitch_deg <= 0.0
    ):
        return 0.0, 0.0, False
    dt_s = time_s - previous_time_s
    if not math.isfinite(dt_s) or dt_s <= 1e-3:
        return 0.0, accumulated_error_m, False
    tracking_error_mps = target_vs_mps - vertical_speed_mps
    if abs(tracking_error_mps) <= max(0.0, float(config.get("approach_vs_integral_deadband_mps", 0.0))):
        tracking_error_mps = 0.0
    accumulated_error_m = _clamp(
        accumulated_error_m + tracking_error_mps * dt_s,
        -limit_m,
        limit_m,
    )
    correction_deg = _clamp(
        gain_deg_per_m * accumulated_error_m,
        -max_abs_pitch_deg,
        max_abs_pitch_deg,
    )
    return correction_deg, accumulated_error_m, True


def _vertical_accel_damping(
    config: dict[str, Any],
    vertical_speed_mps: float | None,
    time_s: float | None,
    previous_vertical_speed_mps: float | None,
    previous_time_s: float | None,
    previous_filtered_accel_mps2: float | None,
) -> tuple[float, float | None]:
    """Mirror the bounded live VS-acceleration term from recorded state."""
    filtered = None
    if (
        vertical_speed_mps is not None
        and time_s is not None
        and previous_vertical_speed_mps is not None
        and previous_time_s is not None
    ):
        dt_s = time_s - previous_time_s
        if math.isfinite(dt_s) and dt_s > 1e-3:
            raw = _clamp((vertical_speed_mps - previous_vertical_speed_mps) / dt_s, -20.0, 20.0)
            tau_s = max(0.0, float(config.get("vertical_accel_damping_filter_tau_s", 0.15)))
            alpha = 1.0 if tau_s <= 0.0 else _clamp(dt_s / (tau_s + dt_s), 0.0, 1.0)
            filtered = raw if previous_filtered_accel_mps2 is None else (
                previous_filtered_accel_mps2 + alpha * (raw - previous_filtered_accel_mps2)
            )
    gain = float(config.get("vertical_accel_damping_gain_deg_per_mps2", 0.0))
    if filtered is None or not math.isfinite(gain) or gain == 0.0:
        return 0.0, filtered
    damping = -gain * filtered
    limit = max(0.0, float(config.get("vertical_accel_damping_max_abs_deg", math.inf)))
    return (_clamp(damping, -limit, limit) if math.isfinite(limit) else damping), filtered


def _approach_vs_feedback_measurement(
    config: dict[str, Any],
    predicted_vs_mps: float,
    target_vs_mps: float,
    dt_s: float | None,
    previous_filtered_vs_mps: float | None,
) -> tuple[float, float | None, bool, bool, float]:
    """Replay the live opt-in VS-feedback conditioning layer.

    The return is ``(feedback_vs, next_filter_state, active, oversink_bypass,
    raw_weight)``. ``raw_weight`` is zero for a fully filtered measurement and
    one for a full oversink bypass.
    A fixed-trajectory replay cannot validate closed-loop flight dynamics; this
    exists only to reject a noisier command surface before a live screen.
    """
    requested = (
        bool(config.get("approach_vs_feedback_filter_enabled", False))
        and math.isfinite(float(config.get("approach_vs_feedback_filter_tau_s", 0.0)))
        and float(config.get("approach_vs_feedback_filter_tau_s", 0.0)) > 0.0
    )
    if not requested:
        return predicted_vs_mps, None, False, False, 1.0
    tau_s = float(config["approach_vs_feedback_filter_tau_s"])
    if previous_filtered_vs_mps is None or not math.isfinite(previous_filtered_vs_mps):
        filtered_vs_mps = predicted_vs_mps
    elif dt_s is None or not math.isfinite(dt_s) or dt_s <= 1e-3:
        # Seed history as soon as the first finite approach row appears, but
        # never invent elapsed time when a legacy snapshot has no timestamp.
        filtered_vs_mps = previous_filtered_vs_mps
    else:
        alpha = _clamp(dt_s / (tau_s + dt_s), 0.0, 1.0)
        filtered_vs_mps = previous_filtered_vs_mps + alpha * (predicted_vs_mps - previous_filtered_vs_mps)
    margin_mps = max(0.0, float(config.get("approach_vs_feedback_filter_oversink_margin_mps", 0.0)))
    oversink_excess_mps = max(0.0, target_vs_mps - predicted_vs_mps - margin_mps)
    blend_width_mps = max(
        0.0,
        float(config.get("approach_vs_feedback_filter_oversink_blend_width_mps", 0.0)),
    )
    if blend_width_mps <= 0.0:
        raw_weight = 1.0 if oversink_excess_mps > 0.0 else 0.0
    else:
        raw_weight = _clamp(oversink_excess_mps / blend_width_mps, 0.0, 1.0)
    oversink_bypass = raw_weight > 0.0
    return (
        filtered_vs_mps + raw_weight * (predicted_vs_mps - filtered_vs_mps),
        filtered_vs_mps,
        True,
        oversink_bypass,
        raw_weight,
    )


def replay_approach_command_surface(records: list[dict[str, Any]], config: dict[str, Any]) -> dict[str, Any]:
    """Recompute the bounded APPROACH vertical law against observed states."""
    commands: list[float] = []
    effective_gains: list[float] = []
    errors: list[float] = []
    source_commands: list[float] = []
    target_speeds: list[float] = []
    effective_ils_blends: list[float] = []
    accel_damping: list[float] = []
    approach_vs_integral: list[float] = []
    ils_target_recomputed_ticks = 0
    approach_vs_integral_ticks = 0
    replay_time_sources = {"recorded": 0, "sequence_derived": 0, "missing": 0}
    pitch_terms: dict[str, list[float]] = {
        "base": [],
        "vs_feedback": [],
        "approach_vs_lead": [],
        "attitude_damping": [],
        "pitch_rate_damping": [],
        "vertical_accel_damping": [],
        "approach_vs_integral": [],
        "high_path_recovery": [],
    }
    low_path_guard_ticks = 0
    high_path_guard_ticks = 0
    final_above_profile_guard_ticks = 0
    oversink_guard_ticks = 0
    target_vs_governor_limited_ticks = 0
    ils_error_filter_active_ticks = 0
    raw_ils_errors: list[float] = []
    filtered_ils_errors: list[float] = []
    feedback_filter_active_ticks = 0
    feedback_filter_oversink_bypass_ticks = 0
    feedback_filter_delta_mps: list[float] = []
    feedback_filter_raw_weights: list[float] = []
    slew_limited_ticks = 0
    used = 0
    previous_vertical_speed_mps: float | None = None
    previous_time_s: float | None = None
    previous_filtered_accel_mps2: float | None = None
    previous_command_deg: float | None = None
    previous_command_time_s: float | None = None
    previous_approach_vs_mps: float | None = None
    previous_approach_time_s: float | None = None
    previous_feedback_filtered_vs_mps: float | None = None
    previous_governed_target_vs_mps: float | None = None
    previous_governed_target_time_s: float | None = None
    previous_approach_integral_time_s: float | None = None
    previous_filtered_ils_error_dots: float | None = None
    previous_filtered_ils_error_time_s: float | None = None
    approach_vs_integral_error_m = 0.0
    for record in records:
        # A controller-tick JSONL record nests state/guidance while the
        # collector's short controller snapshot keeps the same fields flat.
        # Support both so a rejected live run is still inspectable offline.
        state = record.get("state") if isinstance(record.get("state"), dict) else record
        guidance = _guidance_with_raw_fallback(record)
        errors_record = record.get("errors") if isinstance(record.get("errors"), dict) else {}
        vertical_speed = _number(state.get("vertical_speed_mps"))
        time_s, time_source = _replay_time_s(record, state, config)
        replay_time_sources[time_source] += 1
        damping_deg, filtered_accel = _vertical_accel_damping(
            config,
            vertical_speed,
            time_s,
            previous_vertical_speed_mps,
            previous_time_s,
            previous_filtered_accel_mps2,
        )
        if vertical_speed is not None:
            previous_vertical_speed_mps = vertical_speed
        if time_s is not None:
            previous_time_s = time_s
        previous_filtered_accel_mps2 = filtered_accel
        if record.get("phase") != "APPROACH":
            previous_approach_vs_mps = None
            previous_approach_time_s = None
            previous_feedback_filtered_vs_mps = None
            previous_governed_target_vs_mps = None
            previous_governed_target_time_s = None
            previous_approach_integral_time_s = None
            previous_filtered_ils_error_dots = None
            previous_filtered_ils_error_time_s = None
            approach_vs_integral_error_m = 0.0
            continue
        recorded_target_vs = _number(guidance.get("glideslope_target_vs_mps"))
        raw_ils_error_dots = _number(state.get("glideslope_deviation_dots"))
        if raw_ils_error_dots is None:
            raw_ils_error_dots = _number(errors_record.get("glideslope_dots"))
        filtered_ils_error_dots, next_filtered_ils_error_dots, ils_error_filter_active = (
            _filtered_ils_error(
                raw_ils_error_dots,
                config,
                time_s,
                previous_filtered_ils_error_dots,
                previous_filtered_ils_error_time_s,
            )
        )
        if raw_ils_error_dots is not None:
            raw_ils_errors.append(raw_ils_error_dots)
        if filtered_ils_error_dots is not None:
            filtered_ils_errors.append(filtered_ils_error_dots)
        if ils_error_filter_active:
            ils_error_filter_active_ticks += 1
        if next_filtered_ils_error_dots is not None:
            previous_filtered_ils_error_dots = next_filtered_ils_error_dots
            previous_filtered_ils_error_time_s = time_s
        ils_target_vs, ils_target_recomputed = _ils_target_vs(
            guidance,
            state,
            errors_record,
            config,
            filtered_ils_error_dots,
        )
        pitch_deg = _number(state.get("pitch_deg"))
        q_deg_s = _number(state.get("q_deg_s"))
        geometric_altitude_error_m = _number(guidance.get("geometric_altitude_error_m"))
        if geometric_altitude_error_m is None:
            geometric_altitude_error_m = _number(guidance.get("geometric_error_m"))
        if geometric_altitude_error_m is None:
            geometric_altitude_error_m = _number(errors_record.get("geometric_error_m"))
        distance_to_threshold_m = _number(state.get("distance_to_threshold_m"))
        if None in {recorded_target_vs, vertical_speed, pitch_deg, q_deg_s}:
            continue
        if ils_target_recomputed:
            ils_target_recomputed_ticks += 1
        geometric_target_vs = _geometric_target_vs(guidance, state, config, geometric_altitude_error_m)
        effective_ils_blend, guard_active = _effective_ils_blend(
            config, geometric_altitude_error_m, distance_to_threshold_m
        )
        effective_ils_blend, high_path_guard_active = _apply_high_path_geometry_guard(
            config,
            effective_ils_blend,
            geometric_altitude_error_m,
            ils_target_vs,
            geometric_target_vs,
        )
        if ils_target_vs is not None and geometric_target_vs is not None:
            target_vs = effective_ils_blend * ils_target_vs + (1.0 - effective_ils_blend) * geometric_target_vs
        else:
            target_vs = recorded_target_vs
        if guard_active:
            low_path_guard_ticks += 1
        if high_path_guard_active:
            high_path_guard_ticks += 1
        target_vs, final_above_guard_active = _final_above_profile_guard(
            config,
            distance_to_threshold_m,
            geometric_altitude_error_m,
            target_vs,
        )
        if final_above_guard_active:
            final_above_profile_guard_ticks += 1
        if bool(config.get("approach_target_vs_governor_enabled", False)):
            max_rate_mps2 = float(config.get("approach_target_vs_rate_limit_mps2", math.inf))
            if (
                previous_governed_target_vs_mps is not None
                and previous_governed_target_time_s is not None
                and time_s is not None
                and math.isfinite(max_rate_mps2)
                and max_rate_mps2 > 0.0
            ):
                dt_s = time_s - previous_governed_target_time_s
                if math.isfinite(dt_s) and dt_s > 1e-3:
                    max_delta_mps = max_rate_mps2 * dt_s
                    governed_target_vs = _clamp(
                        target_vs,
                        previous_governed_target_vs_mps - max_delta_mps,
                        previous_governed_target_vs_mps + max_delta_mps,
                    )
                    if not math.isclose(governed_target_vs, target_vs, abs_tol=1e-9):
                        target_vs_governor_limited_ticks += 1
                    target_vs = governed_target_vs
            previous_governed_target_vs_mps = target_vs
            previous_governed_target_time_s = time_s
        else:
            previous_governed_target_vs_mps = None
            previous_governed_target_time_s = None
        effective_gain = _effective_vs_gain(
            config, vertical_speed, geometric_altitude_error_m, target_vs
        )
        approach_vs_lead_correction_mps = 0.0
        if (
            bool(config.get("approach_vs_lead_enabled", False))
            and previous_approach_vs_mps is not None
            and previous_approach_time_s is not None
            and time_s is not None
        ):
            dt_s = time_s - previous_approach_time_s
            if math.isfinite(dt_s) and dt_s > 1e-3:
                vertical_accel_mps2 = _clamp(
                    (vertical_speed - previous_approach_vs_mps) / dt_s,
                    -10.0,
                    10.0,
                )
                approach_vs_lead_correction_mps = _clamp(
                    max(0.0, -vertical_accel_mps2)
                    * max(0.0, float(config.get("approach_vs_lead_time_s", 0.0))),
                    0.0,
                    max(0.0, float(config.get("approach_vs_lead_max_correction_mps", 0.0))),
                )
        feedback_dt_s = (
            time_s - previous_approach_time_s
            if time_s is not None and previous_approach_time_s is not None
            else None
        )
        previous_approach_vs_mps = vertical_speed
        previous_approach_time_s = time_s
        predicted_vs = vertical_speed - approach_vs_lead_correction_mps
        (
            feedback_vs,
            previous_feedback_filtered_vs_mps,
            feedback_filter_active,
            feedback_filter_oversink_bypass,
            feedback_filter_raw_weight,
        ) = _approach_vs_feedback_measurement(
            config,
            predicted_vs,
            target_vs,
            feedback_dt_s,
            previous_feedback_filtered_vs_mps,
        )
        if feedback_filter_active:
            feedback_filter_active_ticks += 1
            feedback_filter_delta_mps.append(feedback_vs - predicted_vs)
            feedback_filter_raw_weights.append(feedback_filter_raw_weight)
        if feedback_filter_oversink_bypass:
            feedback_filter_oversink_bypass_ticks += 1
        vs_error = target_vs - feedback_vs
        (
            approach_vs_integral_correction_deg,
            approach_vs_integral_error_m,
            approach_vs_integral_active,
        ) = _approach_vs_integral_correction(
            config,
            distance_to_threshold_m,
            target_vs,
            vertical_speed,
            time_s,
            previous_approach_integral_time_s,
            approach_vs_integral_error_m,
        )
        previous_approach_integral_time_s = time_s
        if approach_vs_integral_active:
            approach_vs_integral_ticks += 1
        base_term = float(config.get("approach_pitch_base_deg", 0.0))
        vs_feedback_term = effective_gain * vs_error
        approach_vs_lead_term = effective_gain * approach_vs_lead_correction_mps
        attitude_damping_term = -float(config.get("pitch_attitude_damping_gain", 0.0)) * pitch_deg
        pitch_rate_damping_term = -float(config.get("pitch_rate_damping_gain", 0.0)) * q_deg_s
        high_path_assist = _number(guidance.get("intercept_high_path_recovery_pitch_assist_deg"))
        high_path_recovery_term = high_path_assist if high_path_assist is not None else 0.0
        command = (
            base_term
            + vs_feedback_term
            + attitude_damping_term
            + pitch_rate_damping_term
            + damping_deg
            + high_path_recovery_term
            + approach_vs_integral_correction_deg
        )
        oversink_floor, oversink_guard_active = _approach_oversink_pitch_floor(
            config,
            distance_to_threshold_m,
            geometric_altitude_error_m,
            target_vs,
            vertical_speed,
            q_deg_s,
        )
        if oversink_guard_active:
            oversink_guard_ticks += 1
            command = max(command, oversink_floor)
        raw_command = _clamp(
            command,
            -abs(float(config.get("max_pitch_command_deg", math.inf))),
            abs(float(config.get("max_pitch_command_deg", math.inf))),
        )
        command = raw_command
        max_rate_deg_s = float(config.get("max_pitch_command_rate_deg_s", math.inf))
        # The live controller leaves startup/intercept on the frozen global
        # rate and may use a tighter comfort rate only on final approach.
        if str(record.get("phase", "")).upper() == "APPROACH":
            approach_rate_deg_s = float(config.get("approach_max_pitch_command_rate_deg_s", math.inf))
            if math.isfinite(approach_rate_deg_s) and approach_rate_deg_s >= 0.0:
                max_rate_deg_s = min(max_rate_deg_s, approach_rate_deg_s)
        if (
            previous_command_deg is not None
            and previous_command_time_s is not None
            and time_s is not None
            and math.isfinite(max_rate_deg_s)
            and max_rate_deg_s >= 0.0
        ):
            dt_s = time_s - previous_command_time_s
            if math.isfinite(dt_s) and dt_s > 1e-3:
                limit = max_rate_deg_s * dt_s
                command = _clamp(raw_command, previous_command_deg - limit, previous_command_deg + limit)
                if not math.isclose(command, raw_command, abs_tol=1e-9):
                    slew_limited_ticks += 1
        previous_command_deg = command
        if time_s is not None:
            previous_command_time_s = time_s
        commands.append(command)
        effective_gains.append(effective_gain)
        errors.append(vs_error)
        target_speeds.append(target_vs)
        effective_ils_blends.append(effective_ils_blend)
        accel_damping.append(damping_deg)
        approach_vs_integral.append(approach_vs_integral_correction_deg)
        pitch_terms["base"].append(base_term)
        pitch_terms["vs_feedback"].append(vs_feedback_term)
        pitch_terms["approach_vs_lead"].append(approach_vs_lead_term)
        pitch_terms["attitude_damping"].append(attitude_damping_term)
        pitch_terms["pitch_rate_damping"].append(pitch_rate_damping_term)
        pitch_terms["vertical_accel_damping"].append(damping_deg)
        pitch_terms["approach_vs_integral"].append(approach_vs_integral_correction_deg)
        pitch_terms["high_path_recovery"].append(high_path_recovery_term)
        command_record = record.get("command") if isinstance(record.get("command"), dict) else {}
        source = _number(guidance.get("pitch_raw_cmd_deg"))
        if source is None:
            source = _number(record.get("pitch_cmd_deg"))
        if source is None:
            source = _number(command_record.get("pitch_cmd_deg"))
        if source is None:
            source = _number(command_record.get("elevator_cmd_g"))
        if source is not None:
            source_commands.append(source)
        used += 1

    steps = [later - earlier for earlier, later in zip(commands, commands[1:])]
    return {
        "sample_count": used,
        "command_min_deg": min(commands) if commands else None,
        "command_max_deg": max(commands) if commands else None,
        "command_peak_to_peak_deg": max(commands) - min(commands) if commands else None,
        "command_abs_p95_deg": _percentile([abs(value) for value in commands], 0.95),
        "command_step_abs_p95_deg": _percentile([abs(value) for value in steps], 0.95),
        "command_sign_reversals": _sign_reversals(commands),
        "command_slew_limited_ticks": slew_limited_ticks,
        "effective_vs_gain_min": min(effective_gains) if effective_gains else None,
        "effective_vs_gain_max": max(effective_gains) if effective_gains else None,
        "vs_error_abs_p95_mps": _percentile([abs(value) for value in errors], 0.95),
        "target_vs_min_mps": min(target_speeds) if target_speeds else None,
        "target_vs_max_mps": max(target_speeds) if target_speeds else None,
        "effective_ils_blend_min": min(effective_ils_blends) if effective_ils_blends else None,
        "effective_ils_blend_max": max(effective_ils_blends) if effective_ils_blends else None,
        "ils_target_recomputed_ticks": ils_target_recomputed_ticks,
        "low_path_geometry_guard_ticks": low_path_guard_ticks,
        "high_path_geometry_guard_ticks": high_path_guard_ticks,
        "final_above_profile_guard_ticks": final_above_profile_guard_ticks,
        "approach_geometric_oversink_guard_ticks": oversink_guard_ticks,
        "target_vs_governor_limited_ticks": target_vs_governor_limited_ticks,
        "glideslope_error_filter_active_ticks": ils_error_filter_active_ticks,
        "glideslope_raw_error_peak_to_peak_dots": (
            max(raw_ils_errors) - min(raw_ils_errors) if raw_ils_errors else None
        ),
        "glideslope_filtered_error_peak_to_peak_dots": (
            max(filtered_ils_errors) - min(filtered_ils_errors) if filtered_ils_errors else None
        ),
        "approach_vs_feedback_filter_active_ticks": feedback_filter_active_ticks,
        "approach_vs_feedback_filter_oversink_bypass_ticks": feedback_filter_oversink_bypass_ticks,
        "approach_vs_feedback_filter_oversink_raw_weight_p95": _percentile(
            feedback_filter_raw_weights, 0.95
        ),
        "approach_vs_feedback_filter_oversink_raw_weight_max": (
            max(feedback_filter_raw_weights) if feedback_filter_raw_weights else None
        ),
        "approach_vs_feedback_filter_delta_abs_p95_mps": _percentile(
            [abs(value) for value in feedback_filter_delta_mps], 0.95
        ),
        "approach_vs_integral_active_ticks": approach_vs_integral_ticks,
        "approach_vs_integral_min_deg": min(approach_vs_integral) if approach_vs_integral else None,
        "approach_vs_integral_max_deg": max(approach_vs_integral) if approach_vs_integral else None,
        "replay_time_sources": replay_time_sources,
        "vertical_accel_damping_min_deg": min(accel_damping) if accel_damping else None,
        "vertical_accel_damping_max_deg": max(accel_damping) if accel_damping else None,
        "vertical_accel_damping_abs_p95_deg": _percentile([abs(value) for value in accel_damping], 0.95),
        "pitch_terms": {name: _term_summary(values) for name, values in pitch_terms.items()},
        "recorded_raw_command_peak_to_peak_deg": (
            max(source_commands) - min(source_commands) if source_commands else None
        ),
        "interpretation": "Counterfactual command surface on the observed trajectory only; no live acceptance inference.",
    }


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    text = path.read_text(encoding="utf-8", errors="replace")
    if text.lstrip().startswith("["):
        value = json.loads(text)
        if not isinstance(value, list) or not all(isinstance(row, dict) for row in value):
            raise ValueError(f"expected an array of records in {path}")
        return value
    rows: list[dict[str, Any]] = []
    for line in text.splitlines():
        if line.strip():
            value = json.loads(line)
            if isinstance(value, dict):
                rows.append(value)
    return rows


def _load_profiles(path: Path) -> dict[str, dict[str, Any]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict) or not isinstance(payload.get("profiles"), list):
        return {path.stem: payload}
    result: dict[str, dict[str, Any]] = {}
    for profile in payload["profiles"]:
        if not isinstance(profile, dict) or not isinstance(profile.get("name"), str):
            raise ValueError(f"invalid profile entry in {path}")
        source_config = profile.get("base_config") or profile.get("config")
        if not isinstance(source_config, str) or not source_config:
            raise ValueError(f"profile {profile['name']} needs base_config or config")
        base = ROOT / source_config
        config = json.loads(base.read_text(encoding="utf-8"))
        overrides = profile.get("overrides", {})
        if not isinstance(overrides, dict):
            raise ValueError(f"profile {profile['name']} overrides must be an object")
        config.update(overrides)
        result[profile["name"]] = config
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Offline APPROACH command-surface replay; never a live acceptance test.")
    parser.add_argument("--telemetry", required=True)
    parser.add_argument("--profiles", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    telemetry_path = (ROOT / args.telemetry).resolve()
    profiles_path = (ROOT / args.profiles).resolve()
    out_path = (ROOT / args.out).resolve()
    report = {
        "schema_version": 1,
        "kind": "offline_approach_vertical_command_surface_replay",
        "telemetry": str(telemetry_path),
        "profiles": str(profiles_path),
        "live_approval": False,
        "limitations": [
            "The recorded aircraft trajectory is held fixed.",
            "This ranks or rejects command surfaces only; X-Plane replicas remain required for acceptance.",
        ],
        "results": {
            name: replay_approach_command_surface(_read_jsonl(telemetry_path), config)
            for name, config in _load_profiles(profiles_path).items()
        },
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
