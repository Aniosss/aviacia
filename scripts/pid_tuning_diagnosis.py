from __future__ import annotations

import math
from typing import Any

from scripts.check_xppython_collection import (
    THRESHOLD_GLIDESLOPE_MAX_DOTS,
    THRESHOLD_GLIDESLOPE_SATURATION_DOTS,
    THRESHOLD_HEADING_ERROR_MAX_DEG,
    THRESHOLD_LATERAL_DEVIATION_MAX_M,
    THRESHOLD_LOCALIZER_MAX_DOTS,
)


def _number(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _mapping(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}


def diagnose_pid_tuning(
    quality: dict[str, Any] | None,
    score: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Classify whether a PID candidate looks weak, aggressive, or energy-limited.

    This is intentionally rule-based and explainable: the labels are not used to
    fly the aircraft, but to make Step 3 dataset rows and rejected candidates
    easier to audit before training a neural PID tuner.
    """
    quality = _mapping(quality)
    score = _mapping(score)
    flags = set(quality.get("flags") or [])
    warnings = set(quality.get("warnings") or [])
    violations = set(quality.get("threshold_violations") or [])
    threshold = _mapping(quality.get("threshold"))
    early = _mapping(quality.get("early_segment"))
    final = _mapping(quality.get("final_segment"))
    pre_threshold = _mapping(quality.get("pre_threshold"))
    lateral_guidance = _mapping(quality.get("lateral_guidance_arbitration"))

    threshold_loc = _number(threshold.get("localizer_dots"))
    threshold_gs = _number(threshold.get("glideslope_dots"))
    threshold_lateral = _number(threshold.get("lateral_deviation_m"))
    threshold_gerr = _number(threshold.get("real_geometric_error_m"))
    threshold_ra = _number(threshold.get("radio_altitude_m"))
    threshold_vs = _number(threshold.get("vertical_speed_mps"))
    threshold_heading = _number(threshold.get("heading_error_deg"))
    early_drop = _number(early.get("vertical_drop_mps"))
    early_max_abs_vs = _number(early.get("max_abs_vertical_speed_mps"))
    early_min_ias = _number(early.get("min_ias_kt"))
    final_max_abs_vs = _number(final.get("max_abs_vertical_speed_mps"))
    final_min_ias = _number(final.get("min_ias_kt"))
    max_roll_cmd = _number(pre_threshold.get("max_abs_roll_cmd_deg"))
    max_pitch_cmd = _number(pre_threshold.get("max_abs_pitch_cmd_deg"))
    pitch_saturation_ratio = _number(score.get("pitch_cmd_saturation_ratio"))
    pitch_rate_proxy_p95 = _number(score.get("pitch_cmd_rate_proxy_p95"))
    above_profile_climb_ratio = _number(score.get("above_profile_climb_ratio"))
    idle_drag_climb_count = _number(score.get("idle_drag_above_profile_climb_count"))
    source_switch_count = _number(lateral_guidance.get("source_switch_count"))
    final_axis_source_count = _number(lateral_guidance.get("final_axis_source_count"))
    drift_source_count = _number(lateral_guidance.get("drift_compensation_source_count"))
    final_axis_source_ratio = _number(lateral_guidance.get("final_axis_source_ratio"))
    drift_source_ratio = _number(lateral_guidance.get("drift_compensation_source_ratio"))
    guidance_max_lateral = _number(lateral_guidance.get("max_abs_lateral_deviation_m"))
    axis_drift_switch_conflict = lateral_guidance.get("axis_drift_switch_conflict") is True

    tags: list[str] = []
    evidence: dict[str, Any] = {}

    lateral_bad = (
        "threshold_localizer_out_of_window" in violations
        or "threshold_lateral_deviation_out_of_window" in violations
        or "threshold_heading_out_of_window" in violations
        or (threshold_loc is not None and abs(threshold_loc) > THRESHOLD_LOCALIZER_MAX_DOTS)
        or (threshold_lateral is not None and abs(threshold_lateral) > THRESHOLD_LATERAL_DEVIATION_MAX_M)
        or (threshold_heading is not None and abs(threshold_heading) > THRESHOLD_HEADING_ERROR_MAX_DEG)
    )
    if lateral_bad:
        evidence["threshold_localizer_dots"] = threshold_loc
        evidence["threshold_lateral_deviation_m"] = threshold_lateral
        evidence["threshold_heading_error_deg"] = threshold_heading
        guidance_conflict = (
            axis_drift_switch_conflict
            or (
                source_switch_count is not None
                and source_switch_count >= 4.0
                and final_axis_source_count is not None
                and final_axis_source_count > 0.0
                and drift_source_count is not None
                and drift_source_count > 0.0
            )
            or (
                final_axis_source_ratio is not None
                and final_axis_source_ratio >= 0.10
                and drift_source_ratio is not None
                and drift_source_ratio >= 0.10
                and guidance_max_lateral is not None
                and guidance_max_lateral > THRESHOLD_LATERAL_DEVIATION_MAX_M
            )
        )
        if guidance_conflict:
            tags.append("lateral_guidance_arbitration_conflict")
            evidence["lateral_guidance_source_counts"] = lateral_guidance.get("source_counts")
            evidence["lateral_guidance_source_switch_count"] = source_switch_count
            evidence["lateral_guidance_final_axis_source_ratio"] = final_axis_source_ratio
            evidence["lateral_guidance_drift_compensation_source_ratio"] = drift_source_ratio
            evidence["lateral_guidance_max_abs_lateral_deviation_m"] = guidance_max_lateral
        if "roll_command_saturated" in flags or (max_roll_cmd is not None and max_roll_cmd > 12.5):
            tags.append("lateral_over_tuned_or_saturated")
        elif not guidance_conflict:
            tags.append("lateral_under_tuned_or_late_capture")

    if threshold_gs is not None:
        evidence["threshold_glideslope_dots"] = threshold_gs
        if abs(threshold_gs) >= THRESHOLD_GLIDESLOPE_SATURATION_DOTS:
            tags.append("threshold_glideslope_saturated")
        elif abs(threshold_gs) > THRESHOLD_GLIDESLOPE_MAX_DOTS:
            tags.append("threshold_glideslope_out_of_window")

    if threshold_gerr is not None:
        evidence["threshold_real_geometric_error_m"] = threshold_gerr
        if threshold_gerr > 12.0:
            tags.append("vertical_under_tuned_low_path")
        elif threshold_gerr < -35.0:
            tags.append("vertical_under_tuned_high_path")
        elif threshold_gerr < -18.0:
            tags.append("vertical_high_profile_caveat")

    if threshold_ra is not None:
        evidence["threshold_radio_altitude_m"] = threshold_ra
        if threshold_ra > 42.0:
            tags.append("threshold_crossing_too_high")
        elif threshold_ra < 12.0:
            tags.append("threshold_crossing_too_low")

    vertical_spike = (
        "vertical_speed_spike" in flags
        or (final_max_abs_vs is not None and final_max_abs_vs > 12.0)
        or (threshold_vs is not None and threshold_vs < -7.0)
    )
    if vertical_spike:
        evidence["threshold_vertical_speed_mps"] = threshold_vs
        evidence["final_max_abs_vertical_speed_mps"] = final_max_abs_vs
        if "pitch_command_saturated" in flags or (max_pitch_cmd is not None and max_pitch_cmd > 11.5):
            tags.append("vertical_over_tuned_pitch_saturation")
        else:
            tags.append("vertical_over_tuned_or_underdamped")

    if (
        "early_vertical_drop" in warnings
        or "early_vertical_speed_spike" in warnings
        or (early_drop is not None and early_drop > 14.0)
        or (early_max_abs_vs is not None and early_max_abs_vs > 14.0)
    ):
        tags.append("early_vertical_transient")
        evidence["early_vertical_drop_mps"] = early_drop
        evidence["early_max_abs_vertical_speed_mps"] = early_max_abs_vs

    if (
        "overspeed_risk" in flags
        or "low_speed_risk" in flags
        or "early_low_speed_risk" in warnings
        or (early_min_ias is not None and early_min_ias < 120.0)
        or (final_min_ias is not None and final_min_ias < 120.0)
    ):
        tags.append("speed_energy_mismatch")
        evidence["early_min_ias_kt"] = early_min_ias
        evidence["final_min_ias_kt"] = final_min_ias

    if (
        (pitch_saturation_ratio is not None and pitch_saturation_ratio >= 0.08)
        or (pitch_rate_proxy_p95 is not None and pitch_rate_proxy_p95 >= 0.45)
    ):
        tags.append("pitch_loop_aggressive")
        evidence["pitch_cmd_saturation_ratio"] = pitch_saturation_ratio
        evidence["pitch_cmd_rate_proxy_p95"] = pitch_rate_proxy_p95

    if (
        (above_profile_climb_ratio is not None and above_profile_climb_ratio >= 0.08)
        or (idle_drag_climb_count is not None and idle_drag_climb_count > 0)
    ):
        tags.append("vertical_energy_lag")
        evidence["above_profile_climb_ratio"] = above_profile_climb_ratio
        evidence["idle_drag_above_profile_climb_count"] = idle_drag_climb_count

    if not tags and quality.get("accepted") is True:
        tags.append("stable_candidate")
    elif not tags:
        tags.append("unclassified")

    hard_tags = {
        "lateral_guidance_arbitration_conflict",
        "lateral_over_tuned_or_saturated",
        "vertical_over_tuned_pitch_saturation",
        "vertical_over_tuned_or_underdamped",
        "threshold_crossing_too_high",
        "threshold_crossing_too_low",
        "threshold_glideslope_saturated",
        "vertical_under_tuned_low_path",
        "vertical_under_tuned_high_path",
    }
    severity = "hard_fail" if flags or any(tag in hard_tags for tag in tags) else "warning" if warnings else "ok"
    if tags == ["stable_candidate"]:
        severity = "ok"

    primary = next((tag for tag in tags if tag != "stable_candidate"), tags[0])
    return {
        "schema_version": 1,
        "primary": primary,
        "severity": severity,
        "tags": tags,
        "evidence": evidence,
        "flags": sorted(flags),
        "warnings": sorted(warnings),
    }
