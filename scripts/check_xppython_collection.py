from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.export_xppython_collection import (
    _closest_to_threshold,
    _first_wow_after_threshold,
    _load_geometric_bias_m,
    parse_controller_stdout,
    trim_leading_stale_records,
)
from scripts.post_spawn_admission import admitted_post_spawn_state as _admitted_post_spawn_state


THRESHOLD_DISTANCE_MAX_M = 80.0
THRESHOLD_RADIO_ALTITUDE_MIN_M = 12.0
THRESHOLD_RADIO_ALTITUDE_MAX_M = 42.0
THRESHOLD_SPEED_MIN_KT = 120.0
THRESHOLD_SPEED_MAX_KT = 175.0
THRESHOLD_LOCALIZER_MAX_DOTS = 0.5
THRESHOLD_GLIDESLOPE_MAX_DOTS = 0.5
THRESHOLD_GLIDESLOPE_SATURATION_DOTS = 2.45
THRESHOLD_LATERAL_DEVIATION_MAX_M = 10.0
THRESHOLD_REAL_GEOMETRIC_ERROR_MIN_M = -35.0
THRESHOLD_REAL_GEOMETRIC_ERROR_MAX_M = 12.0
THRESHOLD_HEADING_ERROR_MAX_DEG = 3.0
THRESHOLD_UPWARD_VERTICAL_SPEED_WARNING_MPS = 1.0
THRESHOLD_HIGH_ABOVE_PROFILE_WARNING_M = -18.0
PRE_THRESHOLD_WOW_TOLERANCE_M = 150.0
FINAL_SEGMENT_DISTANCE_M = 6500.0
EARLY_SEGMENT_MAX_DISTANCE_M = 24000.0
EARLY_VERTICAL_SPEED_WARNING_MPS = 14.0
EARLY_VERTICAL_DROP_WARNING_MPS = 14.0
NM_TO_M = 1852.0
POST_SPAWN_WINDOW_RECORDS = 30
POST_SPAWN_DISTANCE_WARNING_M = 2500.0
POST_SPAWN_DISTANCE_FLAG_M = 5000.0
POST_SPAWN_IAS_WARNING_KT = 35.0
POST_SPAWN_IAS_FLAG_KT = 65.0
POST_SPAWN_LOW_IAS_WARNING_KT = 110.0
POST_SPAWN_LOW_IAS_FLAG_KT = 85.0
POST_SPAWN_ABS_VS_WARNING_MPS = 8.0
POST_SPAWN_ABS_VS_FLAG_MPS = 12.0
POST_SPAWN_ABS_PITCH_FLAG_DEG = 15.0
POST_SPAWN_ABS_ROLL_FLAG_DEG = 20.0
POST_SPAWN_MIN_STABLE_IAS_KT = 110.0


@dataclass(frozen=True)
class TzAcceptanceConfig:
    """Strict, independently reported acceptance limits from TZ section 5.1.

    The project telemetry reports ILS glideslope deviation in dots, while the
    TZ limits are angular.  ``glideslope_dot_angle_deg`` makes that conversion
    convention explicit instead of treating dots and degrees as interchangeable.
    """

    radio_altitude_target_m: float = 30.0
    radio_altitude_tolerance_m: float = 2.0
    lateral_at_30m_max_m: float = 5.0
    touchdown_after_threshold_max_m: float = 900.0
    glideslope_dot_angle_deg: float = 0.35
    nominal_glideslope_max_deg: float = 0.5
    gear_glideslope_max_deg: float = 0.7
    stabilizer_glideslope_max_deg: float = 1.0
    engine_asymmetry_glideslope_max_dots: float = 0.5
    nominal_heading_max_deg: float = 0.7
    engine_asymmetry_heading_max_deg: float = 5.0

    def __post_init__(self) -> None:
        for name, value in asdict(self).items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and greater than zero")


DEFAULT_TZ_ACCEPTANCE_CONFIG = TzAcceptanceConfig()
GEAR_FAULTS = frozenset({"gear_misconfig"})
STABILIZER_FAULTS = frozenset({"stabilizer_bias", "stabilizer_jam"})
ENGINE_ASYMMETRY_FAULTS = frozenset(
    {"engine_asymmetry", "engine_fail_left", "engine_fail_right"}
)


def _finite_number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    converted = float(value)
    return converted if math.isfinite(converted) else None


def _closest_airborne_to_radio_altitude(
    records: list[dict[str, Any]], target_m: float
) -> dict[str, Any] | None:
    candidates: list[tuple[float, dict[str, Any]]] = []
    for record in records:
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        if state.get("weight_on_wheels"):
            continue
        radio_altitude_m = _finite_number(state.get("radio_altitude_m"))
        if radio_altitude_m is not None:
            candidates.append((abs(radio_altitude_m - target_m), record))
    return None if not candidates else min(candidates, key=lambda item: item[0])[1]


def _signed_distance_to_threshold_m(
    state: dict[str, Any], scenario: dict[str, Any]
) -> float | None:
    """Return positive metres before threshold and negative metres after it."""

    approach = scenario.get("approach") if isinstance(scenario.get("approach"), dict) else {}
    latitude_deg = _finite_number(state.get("lat_deg"))
    longitude_deg = _finite_number(state.get("lon_deg"))
    threshold_lat_deg = _finite_number(approach.get("threshold_lat_deg"))
    threshold_lon_deg = _finite_number(approach.get("threshold_lon_deg"))
    runway_heading_deg = _finite_number(approach.get("runway_heading_deg"))
    if None in {
        latitude_deg,
        longitude_deg,
        threshold_lat_deg,
        threshold_lon_deg,
        runway_heading_deg,
    }:
        return None

    latitude_scale_m = 111_132.0
    longitude_scale_m = 111_320.0 * math.cos(math.radians(threshold_lat_deg))
    east_m = (longitude_deg - threshold_lon_deg) * longitude_scale_m
    north_m = (latitude_deg - threshold_lat_deg) * latitude_scale_m
    heading_rad = math.radians(runway_heading_deg)
    along_from_threshold_m = east_m * math.sin(heading_rad) + north_m * math.cos(heading_rad)
    return -along_from_threshold_m


def _closest_airborne_prethreshold(
    records: list[dict[str, Any]], scenario: dict[str, Any]
) -> dict[str, Any] | None:
    """Return the nearest airborne sample before the geo-referenced threshold.

    The runtime distance field is intentionally clamped to zero after crossing
    the threshold. Selecting its numeric minimum can therefore choose a later
    rollout/flare packet instead of the actual threshold crossing sample.
    """

    candidates: list[tuple[float, dict[str, Any]]] = []
    for record in records:
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        if state.get("weight_on_wheels"):
            continue
        signed_distance_m = _signed_distance_to_threshold_m(state, scenario)
        if signed_distance_m is not None and signed_distance_m >= 0.0:
            candidates.append((signed_distance_m, record))
    if candidates:
        return min(candidates, key=lambda item: item[0])[1]
    return _closest_to_threshold(records)


def _first_touchdown(
    records: list[dict[str, Any]], scenario: dict[str, Any]
) -> tuple[dict[str, Any], float | None] | None:
    for record in records:
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        if state.get("weight_on_wheels"):
            return record, _signed_distance_to_threshold_m(state, scenario)
    return None


def _evaluate_tz_acceptance(
    records: list[dict[str, Any]],
    scenario: dict[str, Any],
    *,
    config: TzAcceptanceConfig = DEFAULT_TZ_ACCEPTANCE_CONFIG,
) -> dict[str, Any]:
    """Evaluate strict TZ gates without changing the legacy quality verdict."""

    faults_enabled = _faults_enabled(scenario)
    nominal = not faults_enabled
    gear_fault = bool(faults_enabled & GEAR_FAULTS)
    stabilizer_fault = bool(faults_enabled & STABILIZER_FAULTS)
    engine_asymmetry_fault = bool(faults_enabled & ENGINE_ASYMMETRY_FAULTS)

    if stabilizer_fault:
        glideslope_criterion = "stabilizer"
        glideslope_limit_deg: float | None = config.stabilizer_glideslope_max_deg
    elif gear_fault:
        glideslope_criterion = "gear"
        glideslope_limit_deg = config.gear_glideslope_max_deg
    elif engine_asymmetry_fault:
        glideslope_criterion = "engine_asymmetry"
        glideslope_limit_deg = (
            config.engine_asymmetry_glideslope_max_dots
            * config.glideslope_dot_angle_deg
        )
    elif nominal:
        glideslope_criterion = "nominal"
        glideslope_limit_deg = config.nominal_glideslope_max_deg
    else:
        glideslope_criterion = "not_applicable"
        glideslope_limit_deg = None

    if engine_asymmetry_fault:
        heading_criterion = "engine_asymmetry"
        heading_limit_deg: float | None = config.engine_asymmetry_heading_max_deg
    elif nominal:
        heading_criterion = "nominal"
        heading_limit_deg = config.nominal_heading_max_deg
    else:
        heading_criterion = "not_applicable"
        heading_limit_deg = None

    violations: list[str] = []
    evidence_missing: list[str] = []
    sample = _closest_airborne_to_radio_altitude(records, config.radio_altitude_target_m)
    sample_state = (
        sample.get("state")
        if sample is not None and isinstance(sample.get("state"), dict)
        else {}
    )
    sample_errors = (
        sample.get("errors")
        if sample is not None and isinstance(sample.get("errors"), dict)
        else {}
    )
    sample_guidance = (
        sample.get("guidance")
        if sample is not None and isinstance(sample.get("guidance"), dict)
        else {}
    )
    sample_ra_m = _finite_number(sample_state.get("radio_altitude_m"))
    sample_ra_error_m = (
        None
        if sample_ra_m is None
        else abs(sample_ra_m - config.radio_altitude_target_m)
    )
    if sample is None:
        evidence_missing.append("radio_altitude_30m_sample_missing")
    elif (
        sample_ra_error_m is None
        or sample_ra_error_m > config.radio_altitude_tolerance_m
    ):
        evidence_missing.append("radio_altitude_30m_sample_outside_tolerance")

    lateral_m = _finite_number(sample_state.get("lateral_deviation_m"))
    if lateral_m is None:
        evidence_missing.append("lateral_at_30m_missing")
        lateral_passed: bool | None = None
    else:
        lateral_passed = abs(lateral_m) <= config.lateral_at_30m_max_m
        if not lateral_passed:
            violations.append("tz_lateral_at_30m_out_of_limit")

    glideslope_dots = _finite_number(sample_errors.get("glideslope_dots"))
    glideslope_deg = (
        None
        if glideslope_dots is None
        else abs(glideslope_dots) * config.glideslope_dot_angle_deg
    )
    if glideslope_limit_deg is None:
        glideslope_passed = None
    elif glideslope_deg is None:
        evidence_missing.append("glideslope_at_30m_missing")
        glideslope_passed = None
    else:
        glideslope_passed = glideslope_deg <= glideslope_limit_deg
        if not glideslope_passed:
            violations.append("tz_glideslope_at_30m_out_of_limit")

    heading_error_raw_deg = _finite_number(sample_errors.get("heading_deg"))
    # A stable crosswind approach needs a non-zero aircraft heading to retain
    # the runway ground track.  When the controller logged its wind-triangle
    # crab reference, evaluate the residual from that reference; retain the
    # runway-relative value as evidence for audit and replay.
    heading_crab_correction_deg = _finite_number(
        sample_guidance.get("drift_compensation_crosswind_correction_deg")
    )
    if heading_error_raw_deg is not None and heading_crab_correction_deg is not None:
        heading_error_deg = (
            heading_error_raw_deg - heading_crab_correction_deg + 180.0
        ) % 360.0 - 180.0
        heading_evaluation_basis = "crab_relative"
    else:
        heading_error_deg = heading_error_raw_deg
        heading_evaluation_basis = "runway_relative"
    if heading_limit_deg is None:
        heading_passed = None
    elif heading_error_deg is None:
        evidence_missing.append("heading_at_30m_missing")
        heading_passed = None
    else:
        heading_passed = abs(heading_error_deg) <= heading_limit_deg
        if not heading_passed:
            violations.append("tz_heading_at_30m_out_of_limit")

    touchdown_data = _first_touchdown(records, scenario)
    touchdown = None if touchdown_data is None else touchdown_data[0]
    touchdown_signed_distance_m = None if touchdown_data is None else touchdown_data[1]
    touchdown_distance_raw_m = (
        None
        if touchdown is None
        else _finite_number(touchdown.get("state", {}).get("distance_to_threshold_m"))
    )
    approach = scenario.get("approach") if isinstance(scenario.get("approach"), dict) else {}
    has_georeferenced_threshold = all(
        _finite_number(approach.get(key)) is not None
        for key in ("threshold_lat_deg", "threshold_lon_deg", "runway_heading_deg")
    )
    if touchdown_signed_distance_m is None:
        # Older synthetic reports did not carry a geo-referenced touchdown
        # position. Keep their bounded raw-distance contract intact, but never
        # use it to waive required coordinates for a real runway scenario.
        if not has_georeferenced_threshold and touchdown_distance_raw_m is not None:
            touchdown_distance_m = touchdown_distance_raw_m
            touchdown_passed = touchdown_distance_m <= config.touchdown_after_threshold_max_m
            if not touchdown_passed:
                violations.append("tz_touchdown_distance_out_of_limit")
        else:
            evidence_missing.append("touchdown_after_threshold_missing")
            touchdown_passed = None
            touchdown_distance_m = None
    elif touchdown_signed_distance_m > 0.0:
        touchdown_distance_m = 0.0
        touchdown_passed = False
        violations.append("tz_touchdown_before_threshold")
    else:
        touchdown_distance_m = abs(touchdown_signed_distance_m)
        touchdown_passed = touchdown_distance_m <= config.touchdown_after_threshold_max_m
        if not touchdown_passed:
            violations.append("tz_touchdown_distance_out_of_limit")

    return {
        "accepted": not violations and not evidence_missing,
        "strict": True,
        "faults_enabled": sorted(faults_enabled),
        "requirements": {
            **asdict(config),
            "glideslope_conversion_convention": (
                f"absolute glideslope degrees = absolute dots * "
                f"{config.glideslope_dot_angle_deg:g} deg/dot"
            ),
        },
        "evaluation_sample": None
        if sample is None
        else {
            "record_seq": sample.get("seq"),
            "phase": sample.get("phase"),
            "radio_altitude_m": sample_ra_m,
            "radio_altitude_error_m": sample_ra_error_m,
            "within_tolerance": (
                sample_ra_error_m is not None
                and sample_ra_error_m <= config.radio_altitude_tolerance_m
            ),
            "distance_to_threshold_m": _finite_number(
                sample_state.get("distance_to_threshold_m")
            ),
        },
        "metrics": {
            "lateral_at_30m": {
                "value_m": lateral_m,
                "absolute_value_m": None if lateral_m is None else abs(lateral_m),
                "limit_m": config.lateral_at_30m_max_m,
                "passed": lateral_passed,
            },
            "glideslope_at_30m": {
                "applicable": glideslope_limit_deg is not None,
                "criterion": glideslope_criterion,
                "value_dots": glideslope_dots,
                "dot_angle_deg": config.glideslope_dot_angle_deg,
                "value_deg": glideslope_deg,
                "limit_deg": glideslope_limit_deg,
                "passed": glideslope_passed,
            },
            "heading_at_30m": {
                "applicable": heading_limit_deg is not None,
                "criterion": heading_criterion,
                "value_deg": heading_error_deg,
                "absolute_value_deg": (
                    None if heading_error_deg is None else abs(heading_error_deg)
                ),
                "raw_runway_relative_value_deg": heading_error_raw_deg,
                "crab_correction_deg": heading_crab_correction_deg,
                "evaluation_basis": heading_evaluation_basis,
                "limit_deg": heading_limit_deg,
                "passed": heading_passed,
            },
            "touchdown_after_threshold": {
                "raw_distance_to_threshold_m": touchdown_distance_raw_m,
                "signed_distance_to_threshold_m": touchdown_signed_distance_m,
                "distance_after_threshold_m": touchdown_distance_m,
                "limit_m": config.touchdown_after_threshold_max_m,
                "passed": touchdown_passed,
            },
        },
        "violations": violations,
        "evidence_missing": evidence_missing,
    }


def _values(records: list[dict[str, Any]], path: tuple[str, ...]) -> list[float]:
    values: list[float] = []
    for record in records:
        value: Any = record
        for key in path:
            value = value.get(key) if isinstance(value, dict) else None
        if isinstance(value, (int, float)):
            values.append(float(value))
    return values


def _max_abs(records: list[dict[str, Any]], path: tuple[str, ...]) -> float | None:
    values = _values(records, path)
    if not values:
        return None
    return max(abs(value) for value in values)


def _min_value(records: list[dict[str, Any]], path: tuple[str, ...]) -> float | None:
    values = _values(records, path)
    if not values:
        return None
    return min(values)


def _max_value(records: list[dict[str, Any]], path: tuple[str, ...]) -> float | None:
    values = _values(records, path)
    if not values:
        return None
    return max(values)


def _as_kt(mps: float | None) -> float | None:
    return None if mps is None else mps * 1.94384


def _number_or(value: Any, fallback: float) -> float:
    return fallback if value is None else float(value)


STARTUP_TRANSIENT_PHASES = frozenset({"STARTUP_INHIBIT", "STARTUP_STABILIZE"})


def flight_quality_records(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Exclude collector-owned teleport settling from approach PID quality metrics."""
    return [record for record in records if str(record.get("phase", "")) not in STARTUP_TRANSIENT_PHASES]


def _scenario_expected_distance_m(scenario: dict[str, Any]) -> float | None:
    value = scenario.get("spawn_distance_nm")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value) * NM_TO_M
    return None


def _scenario_expected_ias_kt(scenario: dict[str, Any]) -> float | None:
    value = scenario.get("initial_speed_kt")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return None


def _post_spawn_state(records: list[dict[str, Any]], scenario: dict[str, Any]) -> dict[str, Any] | None:
    if not records:
        return None

    first_index = 0
    selection_reason = "fallback_first_packet"
    for index, candidate in enumerate(records):
        state = candidate.get("state") if isinstance(candidate.get("state"), dict) else {}
        candidate_ias_kt = _as_kt(state.get("ias_mps"))
        if (
            candidate.get("phase") != "STARTUP_STABILIZE"
            and not state.get("weight_on_wheels")
            and candidate_ias_kt is not None
            and candidate_ias_kt >= POST_SPAWN_MIN_STABLE_IAS_KT
        ):
            first_index = index
            selection_reason = "first_stable_airborne_packet"
            break

    first = records[first_index]
    state = first.get("state", {})
    errors = first.get("errors", {})
    window = records[first_index : first_index + POST_SPAWN_WINDOW_RECORDS]
    expected_distance_m = _scenario_expected_distance_m(scenario)
    expected_ias_kt = _scenario_expected_ias_kt(scenario)
    distance_m = state.get("distance_to_threshold_m")
    ias_kt = _as_kt(state.get("ias_mps"))
    ground_speed_kt = _as_kt(state.get("ground_speed_mps"))
    distance_error_m = (
        None
        if expected_distance_m is None or not isinstance(distance_m, (int, float))
        else float(distance_m) - expected_distance_m
    )
    ias_error_kt = (
        None
        if expected_ias_kt is None or ias_kt is None
        else ias_kt - expected_ias_kt
    )
    return {
        "record_seq": first.get("seq"),
        "phase": first.get("phase"),
        "selection_reason": selection_reason,
        "transient_records_skipped": first_index,
        "distance_to_threshold_m": distance_m,
        "expected_distance_to_threshold_m": expected_distance_m,
        "distance_error_m": distance_error_m,
        "distance_error_abs_m": None if distance_error_m is None else abs(distance_error_m),
        "radio_altitude_m": state.get("radio_altitude_m"),
        "baro_altitude_m": state.get("baro_altitude_m"),
        "ias_kt": ias_kt,
        "expected_ias_kt": expected_ias_kt,
        "ias_error_kt": ias_error_kt,
        "ias_error_abs_kt": None if ias_error_kt is None else abs(ias_error_kt),
        "ground_speed_kt": ground_speed_kt,
        "vertical_speed_mps": state.get("vertical_speed_mps"),
        "pitch_deg": state.get("pitch_deg"),
        "roll_deg": state.get("roll_deg"),
        "heading_deg": state.get("heading_deg"),
        "weight_on_wheels": state.get("weight_on_wheels"),
        "geometric_error_m": errors.get("geometric_error_m"),
        "real_geometric_error_m": errors.get("real_geometric_error_m"),
        "heading_error_deg": errors.get("heading_deg"),
        "window_records": len(window),
        "window_max_abs_vertical_speed_mps": _max_abs(window, ("state", "vertical_speed_mps")),
        "window_min_ias_kt": _as_kt(_min_value(window, ("state", "ias_mps"))),
        "window_max_abs_roll_deg": _max_abs(window, ("state", "roll_deg")),
    }


def _post_spawn_abs_vertical_speed_for_quality(post_spawn: dict[str, Any]) -> tuple[float | None, str]:
    """Choose the vertical-speed evidence that was valid at PID handoff."""
    selected_vs_mps = post_spawn.get("vertical_speed_mps")
    if post_spawn.get("collector_admission"):
        tail_max_abs_vs_mps = post_spawn.get("window_max_abs_vertical_speed_mps")
        if isinstance(tail_max_abs_vs_mps, (int, float)):
            return abs(float(tail_max_abs_vs_mps)), "collector_admission_tail"
    if isinstance(selected_vs_mps, (int, float)):
        return abs(float(selected_vs_mps)), "selected_packet"
    return None, "missing"


def _first_wow_before_threshold(
    records: list[dict[str, Any]], threshold_index: int
) -> dict[str, Any] | None:
    if threshold_index < 0:
        return None
    for record in records[:threshold_index]:
        if not record["state"].get("weight_on_wheels"):
            continue
        distance_m = _number_or(record["state"].get("distance_to_threshold_m"), 0.0)
        if distance_m > PRE_THRESHOLD_WOW_TOLERANCE_M:
            return record
    return None


def _faults_enabled(scenario: dict[str, Any]) -> set[str]:
    faults = scenario.get("faults") if isinstance(scenario.get("faults"), dict) else {}
    enabled = faults.get("enabled") if isinstance(faults, dict) else None
    if not isinstance(enabled, list):
        profile = scenario.get("fault_profile") if isinstance(scenario.get("fault_profile"), dict) else {}
        enabled = profile.get("enabled") if isinstance(profile, dict) else []
    if not isinstance(enabled, list):
        enabled = []
    return {str(item) for item in enabled if item is not None}


def _guidance_active(record: dict[str, Any], key: str) -> bool:
    guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
    return bool(guidance.get(key))


def _guidance_source(record: dict[str, Any]) -> str | None:
    guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
    source = guidance.get("lateral_guidance_source")
    return str(source) if source is not None else None


def _ratio(count: int, total: int) -> float:
    return 0.0 if total <= 0 else count / total


def _lateral_guidance_arbitration(records: list[dict[str, Any]]) -> dict[str, Any]:
    sources = [_guidance_source(record) for record in records]
    visible_sources = [source for source in sources if source]
    source_counts = {source: visible_sources.count(source) for source in sorted(set(visible_sources))}
    source_switch_count = 0
    previous_source: str | None = None
    for source in visible_sources:
        if previous_source is not None and source != previous_source:
            source_switch_count += 1
        previous_source = source

    total = len(records)
    final_axis_source_count = sum(
        1 for source in visible_sources if source in {"final_axis_convergence", "final_axis_hold"}
    )
    drift_source_count = source_counts.get("drift_compensation", 0)
    final_axis_convergence_count = sum(
        1 for record in records if _guidance_active(record, "final_axis_convergence_active")
    )
    final_axis_hold_count = sum(1 for record in records if _guidance_active(record, "final_axis_hold_active"))
    final_axis_hold_cross_track_count = sum(
        1 for record in records if _guidance_active(record, "final_axis_hold_cross_track_convergence_active")
    )
    final_axis_hold_parallel_crab_count = sum(
        1 for record in records if _guidance_active(record, "final_axis_hold_parallel_crab_active")
    )
    final_course_hold_count = sum(1 for record in records if _guidance_active(record, "final_course_hold_active"))
    closure_boost_count = sum(
        1 for record in records if _guidance_active(record, "final_axis_convergence_closure_boost_applied")
    )
    max_abs_lateral_m = _max_abs(records, ("state", "lateral_deviation_m"))
    axis_drift_switch_conflict = (
        total > 0
        and final_axis_source_count > 0
        and drift_source_count > 0
        and (source_switch_count >= 4 or _ratio(final_axis_source_count + drift_source_count, total) >= 0.35)
    )
    return {
        "records": total,
        "source_counts": source_counts,
        "source_switch_count": source_switch_count,
        "source_switch_ratio": _ratio(source_switch_count, max(len(visible_sources) - 1, 0)),
        "final_axis_source_count": final_axis_source_count,
        "final_axis_source_ratio": _ratio(final_axis_source_count, total),
        "drift_compensation_source_count": drift_source_count,
        "drift_compensation_source_ratio": _ratio(drift_source_count, total),
        "final_axis_convergence_active_count": final_axis_convergence_count,
        "final_axis_convergence_active_ratio": _ratio(final_axis_convergence_count, total),
        "final_axis_hold_active_count": final_axis_hold_count,
        "final_axis_hold_active_ratio": _ratio(final_axis_hold_count, total),
        "final_axis_hold_cross_track_count": final_axis_hold_cross_track_count,
        "final_axis_hold_parallel_crab_count": final_axis_hold_parallel_crab_count,
        "final_course_hold_active_count": final_course_hold_count,
        "final_course_hold_active_ratio": _ratio(final_course_hold_count, total),
        "closure_boost_count": closure_boost_count,
        "max_abs_lateral_deviation_m": max_abs_lateral_m,
        "axis_drift_switch_conflict": axis_drift_switch_conflict,
    }


def check_scenario(
    scenario_dir: Path,
    geometric_bias_m: float,
    *,
    tz_config: TzAcceptanceConfig = DEFAULT_TZ_ACCEPTANCE_CONFIG,
) -> dict[str, Any]:
    stdout_path = scenario_dir / "controller_stdout.txt"
    scenario_path = scenario_dir / "scenario.json"
    scenario: dict[str, Any] = {}
    if scenario_path.exists():
        scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    episode_state_path = scenario_dir / "episode_state.json"
    episode_state: dict[str, Any] = {}
    if episode_state_path.exists():
        loaded_episode_state = json.loads(episode_state_path.read_text(encoding="utf-8"))
        if isinstance(loaded_episode_state, dict):
            episode_state = loaded_episode_state
    episode_result = (
        episode_state.get("result")
        if isinstance(episode_state.get("result"), dict)
        else {}
    )
    touchdown_bounce_detected = bool(episode_result.get("touchdown_bounce_detected", False))
    raw_records = parse_controller_stdout(stdout_path, geometric_bias_m) if stdout_path.exists() else []
    records = trim_leading_stale_records(raw_records)
    post_spawn = _admitted_post_spawn_state(scenario_dir, scenario) or _post_spawn_state(records, scenario)
    threshold = _closest_airborne_prethreshold(records, scenario)
    threshold_index = records.index(threshold) if threshold in records else -1
    pre_threshold = records[: threshold_index + 1] if threshold_index >= 0 else records
    final_segment = [
        record
        for record in pre_threshold
        if _number_or(record["state"].get("distance_to_threshold_m"), 999999.0) <= FINAL_SEGMENT_DISTANCE_M
    ]
    early_segment = [
        record
        for record in pre_threshold
        if FINAL_SEGMENT_DISTANCE_M
        < _number_or(record["state"].get("distance_to_threshold_m"), 999999.0)
        <= EARLY_SEGMENT_MAX_DISTANCE_M
    ]
    speed_quality_records = flight_quality_records(pre_threshold)
    # A failed collection may not reach the cascade. Keep its telemetry
    # diagnosable instead of producing an empty speed-quality segment.
    if not speed_quality_records:
        speed_quality_records = pre_threshold
    speed_final_segment = [
        record
        for record in speed_quality_records
        if _number_or(record["state"].get("distance_to_threshold_m"), 999999.0) <= FINAL_SEGMENT_DISTANCE_M
    ]
    speed_early_segment = [
        record
        for record in speed_quality_records
        if FINAL_SEGMENT_DISTANCE_M
        < _number_or(record["state"].get("distance_to_threshold_m"), 999999.0)
        <= EARLY_SEGMENT_MAX_DISTANCE_M
    ]
    startup_transient_segment = [
        record for record in pre_threshold if str(record.get("phase", "")) in STARTUP_TRANSIENT_PHASES
    ]
    touchdown = _first_wow_after_threshold(records)
    pre_threshold_touchdown = _first_wow_before_threshold(records, threshold_index)
    tz_acceptance = _evaluate_tz_acceptance(records, scenario, config=tz_config)

    max_roll_deg = _max_abs(pre_threshold, ("state", "roll_deg"))
    max_roll_cmd_deg = _max_abs(pre_threshold, ("command", "roll_cmd_deg"))
    max_pitch_cmd_deg = _max_abs(pre_threshold, ("command", "pitch_cmd_deg"))
    max_abs_vs_mps = _max_abs(pre_threshold, ("state", "vertical_speed_mps"))
    min_vs_mps = _min_value(pre_threshold, ("state", "vertical_speed_mps"))
    final_max_abs_vs_mps = _max_abs(final_segment, ("state", "vertical_speed_mps"))
    final_min_vs_mps = _min_value(final_segment, ("state", "vertical_speed_mps"))
    early_max_abs_vs_mps = _max_abs(early_segment, ("state", "vertical_speed_mps"))
    early_min_vs_mps = _min_value(early_segment, ("state", "vertical_speed_mps"))
    early_max_vs_mps = _max_value(early_segment, ("state", "vertical_speed_mps"))
    early_vertical_drop_mps = None if early_min_vs_mps is None else max(-early_min_vs_mps, 0.0)
    early_vertical_drop_excess_mps = (
        None if early_vertical_drop_mps is None else max(early_vertical_drop_mps - EARLY_VERTICAL_DROP_WARNING_MPS, 0.0)
    )
    max_ias_kt = _as_kt(_max_value(speed_quality_records, ("state", "ias_mps")))
    min_ias_kt = _as_kt(_min_value(speed_quality_records, ("state", "ias_mps")))
    final_max_ias_kt = _as_kt(_max_value(speed_final_segment, ("state", "ias_mps")))
    final_min_ias_kt = _as_kt(_min_value(speed_final_segment, ("state", "ias_mps")))
    early_max_ias_kt = _as_kt(_max_value(speed_early_segment, ("state", "ias_mps")))
    early_min_ias_kt = _as_kt(_min_value(speed_early_segment, ("state", "ias_mps")))
    max_localizer_dots = _max_abs(pre_threshold, ("errors", "localizer_dots"))
    max_real_gerr_m = _max_abs(pre_threshold, ("errors", "real_geometric_error_m"))
    low_ias_guard_count = sum(
        1 for record in speed_quality_records if record["guidance"].get("low_ias_guard_active")
    )
    final_low_ias_guard_count = sum(
        1 for record in speed_final_segment if record["guidance"].get("low_ias_guard_active")
    )
    final_guard_count = sum(1 for record in pre_threshold if record["guidance"].get("final_guard_active"))
    lateral_guidance_arbitration = _lateral_guidance_arbitration(final_segment)

    threshold_state: dict[str, Any] | None = None
    threshold_ok = False
    threshold_violations: list[str] = []
    loc_invalid_expected = "loc_invalid" in _faults_enabled(scenario)
    if threshold is not None:
        threshold_errors = threshold["errors"]
        threshold_speed_kt = _as_kt(threshold["state"].get("ias_mps"))
        threshold_state = {
            "distance_to_threshold_m": threshold["state"].get("distance_to_threshold_m"),
            "radio_altitude_m": threshold["state"].get("radio_altitude_m"),
            "ias_kt": threshold_speed_kt,
            "vertical_speed_mps": threshold["state"].get("vertical_speed_mps"),
            "localizer_dots": threshold_errors.get("localizer_dots"),
            "glideslope_dots": threshold_errors.get("glideslope_dots"),
            "lateral_deviation_m": threshold["state"].get("lateral_deviation_m"),
            "real_geometric_error_m": threshold_errors.get("real_geometric_error_m"),
            "heading_error_deg": threshold_errors.get("heading_deg"),
        }
        if abs(_number_or(threshold_state["distance_to_threshold_m"], 9999.0)) > THRESHOLD_DISTANCE_MAX_M:
            threshold_violations.append("threshold_distance_out_of_window")
        if not (
            THRESHOLD_RADIO_ALTITUDE_MIN_M
            <= _number_or(threshold_state["radio_altitude_m"], -9999.0)
            <= THRESHOLD_RADIO_ALTITUDE_MAX_M
        ):
            threshold_violations.append("threshold_radio_altitude_out_of_window")
        if not THRESHOLD_SPEED_MIN_KT <= _number_or(threshold_speed_kt, -9999.0) <= THRESHOLD_SPEED_MAX_KT:
            threshold_violations.append("threshold_speed_out_of_window")
        threshold_localizer_dots = threshold_state["localizer_dots"]
        threshold_glideslope_dots = threshold_state["glideslope_dots"]
        threshold_lateral_deviation_m = threshold_state["lateral_deviation_m"]
        if abs(_number_or(threshold_lateral_deviation_m, 9999.0)) > THRESHOLD_LATERAL_DEVIATION_MAX_M:
            threshold_violations.append("threshold_lateral_deviation_out_of_window")
        if not loc_invalid_expected and abs(_number_or(threshold_localizer_dots, 9999.0)) > THRESHOLD_LOCALIZER_MAX_DOTS:
            threshold_violations.append("threshold_localizer_out_of_window")
        if abs(_number_or(threshold_glideslope_dots, 9999.0)) >= THRESHOLD_GLIDESLOPE_SATURATION_DOTS:
            threshold_violations.append("threshold_glideslope_saturated")
        elif abs(_number_or(threshold_glideslope_dots, 9999.0)) > THRESHOLD_GLIDESLOPE_MAX_DOTS:
            threshold_violations.append("threshold_glideslope_out_of_window")
        if not (
            THRESHOLD_REAL_GEOMETRIC_ERROR_MIN_M
            <= _number_or(threshold_state["real_geometric_error_m"], 9999.0)
            <= THRESHOLD_REAL_GEOMETRIC_ERROR_MAX_M
        ):
            threshold_violations.append("threshold_real_geometric_error_out_of_window")
        if abs(_number_or(threshold_state["heading_error_deg"], 9999.0)) > THRESHOLD_HEADING_ERROR_MAX_DEG:
            threshold_violations.append("threshold_heading_out_of_window")
        threshold_ok = not threshold_violations

    flags: list[str] = []
    warnings: list[str] = []
    if len(records) < 120:
        flags.append("too_few_records")
    if post_spawn is None:
        flags.append("post_spawn_missing")
    else:
        post_spawn_distance_error_abs_m = post_spawn.get("distance_error_abs_m")
        post_spawn_ias_error_abs_kt = post_spawn.get("ias_error_abs_kt")
        post_spawn_ias_kt = post_spawn.get("ias_kt")
        post_spawn_min_ias_kt = post_spawn.get("window_min_ias_kt")
        post_spawn_abs_vs_mps, _post_spawn_vs_source = _post_spawn_abs_vertical_speed_for_quality(
            post_spawn
        )
        post_spawn_pitch_deg = post_spawn.get("pitch_deg")
        post_spawn_roll_deg = post_spawn.get("roll_deg")
        if post_spawn.get("weight_on_wheels") or post_spawn.get("phase") == "ROLLOUT":
            flags.append("post_spawn_not_airborne")
        if (
            isinstance(post_spawn_distance_error_abs_m, (int, float))
            and post_spawn_distance_error_abs_m > POST_SPAWN_DISTANCE_FLAG_M
        ):
            flags.append("post_spawn_distance_mismatch")
        elif (
            isinstance(post_spawn_distance_error_abs_m, (int, float))
            and post_spawn_distance_error_abs_m > POST_SPAWN_DISTANCE_WARNING_M
        ):
            warnings.append("post_spawn_distance_offset")
        if (
            isinstance(post_spawn_ias_error_abs_kt, (int, float))
            and post_spawn_ias_error_abs_kt > POST_SPAWN_IAS_FLAG_KT
        ) or (
            isinstance(post_spawn_min_ias_kt, (int, float))
            and post_spawn_min_ias_kt < POST_SPAWN_LOW_IAS_FLAG_KT
        ):
            flags.append("post_spawn_ias_mismatch")
        elif (
            isinstance(post_spawn_ias_error_abs_kt, (int, float))
            and post_spawn_ias_error_abs_kt > POST_SPAWN_IAS_WARNING_KT
        ) or (
            isinstance(post_spawn_min_ias_kt, (int, float))
            and post_spawn_min_ias_kt < POST_SPAWN_LOW_IAS_WARNING_KT
        ):
            warnings.append("post_spawn_energy_offset")
        if (
            isinstance(post_spawn_abs_vs_mps, (int, float))
            and post_spawn_abs_vs_mps > POST_SPAWN_ABS_VS_FLAG_MPS
        ):
            flags.append("post_spawn_vertical_speed_mismatch")
        elif (
            isinstance(post_spawn_abs_vs_mps, (int, float))
            and post_spawn_abs_vs_mps > POST_SPAWN_ABS_VS_WARNING_MPS
        ):
            warnings.append("post_spawn_vertical_speed_offset")
        if (
            isinstance(post_spawn_pitch_deg, (int, float))
            and abs(post_spawn_pitch_deg) > POST_SPAWN_ABS_PITCH_FLAG_DEG
        ) or (
            isinstance(post_spawn_roll_deg, (int, float))
            and abs(post_spawn_roll_deg) > POST_SPAWN_ABS_ROLL_FLAG_DEG
        ):
            flags.append("post_spawn_attitude_mismatch")
    if not threshold_ok:
        flags.append("threshold_not_in_acceptance_window")
        flags.extend(threshold_violations)
    if threshold_state is not None:
        threshold_vs_mps = threshold_state.get("vertical_speed_mps")
        threshold_real_gerr_m = threshold_state.get("real_geometric_error_m")
        if (
            isinstance(threshold_vs_mps, (int, float))
            and threshold_vs_mps > THRESHOLD_UPWARD_VERTICAL_SPEED_WARNING_MPS
        ):
            warnings.append("threshold_upward_vertical_speed")
        if (
            isinstance(threshold_real_gerr_m, (int, float))
            and threshold_real_gerr_m < THRESHOLD_HIGH_ABOVE_PROFILE_WARNING_M
        ):
            warnings.append("threshold_high_above_profile")
    if max_roll_deg is not None and max_roll_deg > 16.0:
        flags.append("roll_too_high")
    if max_roll_cmd_deg is not None and max_roll_cmd_deg > 12.5:
        flags.append("roll_command_saturated")
    if max_pitch_cmd_deg is not None and max_pitch_cmd_deg > 11.5:
        flags.append("pitch_command_saturated")
    if final_max_abs_vs_mps is not None and final_max_abs_vs_mps > 12.0:
        flags.append("vertical_speed_spike")
    elif early_max_abs_vs_mps is not None and early_max_abs_vs_mps > EARLY_VERTICAL_SPEED_WARNING_MPS:
        warnings.append("early_vertical_speed_spike")
    if early_vertical_drop_mps is not None and early_vertical_drop_mps > EARLY_VERTICAL_DROP_WARNING_MPS:
        warnings.append("early_vertical_drop")
    if max_ias_kt is not None and max_ias_kt > 190.0:
        flags.append("overspeed_risk")
    if final_min_ias_kt is not None and (final_min_ias_kt < 95.0 or final_low_ias_guard_count > 5):
        flags.append("low_speed_risk")
    elif min_ias_kt is not None and (min_ias_kt < 95.0 or low_ias_guard_count > 5):
        warnings.append("early_low_speed_risk")
    if pre_threshold_touchdown is not None:
        flags.append("pre_threshold_weight_on_wheels")
    if touchdown_bounce_detected:
        flags.append("touchdown_bounce")

    return {
        "name": scenario.get("name", scenario_dir.name),
        "accepted": not flags,
        "flags": flags,
        "warnings": warnings,
        "records": len(records),
        "raw_records": len(raw_records),
        "trimmed_leading_records": len(raw_records) - len(records),
        "post_spawn": post_spawn,
        "threshold": threshold_state,
        "threshold_violations": threshold_violations,
        "tz_acceptance": tz_acceptance,
        "touchdown_bounce_detected": touchdown_bounce_detected,
        "touchdown_bounce_snapshot": episode_result.get("touchdown_bounce_snapshot"),
        "first_wow_after_threshold": None
        if touchdown is None
        else {
            "distance_to_threshold_m": touchdown["state"].get("distance_to_threshold_m"),
            "ias_kt": _as_kt(touchdown["state"].get("ias_mps")),
            "vertical_speed_mps": touchdown["state"].get("vertical_speed_mps"),
        },
        "first_wow_before_threshold": None
        if pre_threshold_touchdown is None
        else {
            "distance_to_threshold_m": pre_threshold_touchdown["state"].get("distance_to_threshold_m"),
            "ias_kt": _as_kt(pre_threshold_touchdown["state"].get("ias_mps")),
            "vertical_speed_mps": pre_threshold_touchdown["state"].get("vertical_speed_mps"),
            "phase": pre_threshold_touchdown.get("phase"),
        },
        "pre_threshold": {
            "max_abs_roll_deg": max_roll_deg,
            "max_abs_roll_cmd_deg": max_roll_cmd_deg,
            "max_abs_pitch_cmd_deg": max_pitch_cmd_deg,
            "max_abs_vertical_speed_mps": max_abs_vs_mps,
            "min_vertical_speed_mps": min_vs_mps,
            "min_ias_kt": min_ias_kt,
            "max_ias_kt": max_ias_kt,
            "max_abs_localizer_dots": max_localizer_dots,
            "max_abs_real_geometric_error_m": max_real_gerr_m,
            "low_ias_guard_count": low_ias_guard_count,
            "final_guard_count": final_guard_count,
        },
        "final_segment": {
            "distance_gate_m": FINAL_SEGMENT_DISTANCE_M,
            "records": len(final_segment),
            "max_abs_vertical_speed_mps": final_max_abs_vs_mps,
            "min_vertical_speed_mps": final_min_vs_mps,
            "min_ias_kt": final_min_ias_kt,
            "max_ias_kt": final_max_ias_kt,
            "low_ias_guard_count": final_low_ias_guard_count,
        },
        "lateral_guidance_arbitration": lateral_guidance_arbitration,
        "early_segment": {
            "distance_min_m": FINAL_SEGMENT_DISTANCE_M,
            "distance_max_m": EARLY_SEGMENT_MAX_DISTANCE_M,
            "records": len(early_segment),
            "max_abs_vertical_speed_mps": early_max_abs_vs_mps,
            "min_vertical_speed_mps": early_min_vs_mps,
            "max_vertical_speed_mps": early_max_vs_mps,
            "vertical_drop_mps": early_vertical_drop_mps,
            "vertical_drop_excess_mps": early_vertical_drop_excess_mps,
            "vertical_drop_warning_threshold_mps": EARLY_VERTICAL_DROP_WARNING_MPS,
            "vertical_drop_warning": (
                early_vertical_drop_mps is not None
                and early_vertical_drop_mps > EARLY_VERTICAL_DROP_WARNING_MPS
            ),
            "min_ias_kt": early_min_ias_kt,
            "max_ias_kt": early_max_ias_kt,
            "vertical_speed_warning_threshold_mps": EARLY_VERTICAL_SPEED_WARNING_MPS,
            "vertical_speed_warning": (
                early_max_abs_vs_mps is not None
                and early_max_abs_vs_mps > EARLY_VERTICAL_SPEED_WARNING_MPS
            ),
        },
        "startup_transient_segment": {
            "records": len(startup_transient_segment),
            "min_ias_kt": _as_kt(_min_value(startup_transient_segment, ("state", "ias_mps"))),
        },
    }


def _scenario_artifact_dir(scenario_dir: Path) -> Path:
    """Resolve the actual collection leaf when a sweep adds one wrapper level.

    ``collect_xppython_scenarios`` writes artifacts directly below a numbered
    scenario directory. Candidate sweeps keep that directory as a replica
    wrapper and can give the collector leaf a different numeric name. Quality
    gates must inspect the unique leaf, otherwise a failed run can be mistaken
    for an empty collection. Multiple leaves stay unresolved so a caller cannot
    accidentally judge one replica as the whole scenario.
    """
    if (scenario_dir / "controller_stdout.txt").is_file():
        return scenario_dir

    nested = scenario_dir / scenario_dir.name
    if (nested / "controller_stdout.txt").is_file():
        return nested

    leaves = sorted(path.parent for path in scenario_dir.rglob("controller_stdout.txt"))
    if len(leaves) == 1:
        return leaves[0]

    return scenario_dir


def _scenario_dirs(collection_dir: Path) -> list[Path]:
    return [
        _scenario_artifact_dir(item)
        for item in sorted(
            item
            for item in collection_dir.iterdir()
            if item.is_dir() and len(item.name) > 5 and item.name[:4].isdigit() and item.name[4] == "_"
        )
    ]


def _scenario_controller_config(scenario_dir: Path, fallback: Path | None) -> Path | None:
    """Use the actual routed runtime profile when computing geometric metrics."""
    for name in ("controller_runtime_config.json", "controller_routed_profile.json"):
        candidate = scenario_dir / name
        if candidate.is_file():
            return candidate
    return fallback


def check_collection(
    collection_dir: Path,
    controller_config: Path | None,
    *,
    tz_config: TzAcceptanceConfig = DEFAULT_TZ_ACCEPTANCE_CONFIG,
) -> list[dict[str, Any]]:
    reports = []
    for scenario_dir in _scenario_dirs(collection_dir):
        effective_controller_config = _scenario_controller_config(scenario_dir, controller_config)
        report = check_scenario(
            scenario_dir,
            _load_geometric_bias_m(effective_controller_config),
            tz_config=tz_config,
        )
        selection_path = scenario_dir / "controller_profile_selection.json"
        if selection_path.is_file():
            report["controller_profile_selection"] = json.loads(selection_path.read_text(encoding="utf-8"))
        reports.append(report)
    (collection_dir / "quality_report.json").write_text(
        json.dumps(reports, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return reports


def main() -> None:
    parser = argparse.ArgumentParser(description="Check XPPython collection quality before using it as training data.")
    parser.add_argument("collection_dir")
    parser.add_argument(
        "--controller-config",
        default=str(ROOT / "config" / "ismpu_bridge_06r_smooth_glideslope_config.json"),
    )
    parser.add_argument("--fail-on-bad", action="store_true")
    parser.add_argument(
        "--tz-ra-tolerance-m",
        type=float,
        default=DEFAULT_TZ_ACCEPTANCE_CONFIG.radio_altitude_tolerance_m,
        help="Maximum distance from the 30 m radio-altitude evaluation point.",
    )
    parser.add_argument(
        "--tz-glideslope-dot-angle-deg",
        type=float,
        default=DEFAULT_TZ_ACCEPTANCE_CONFIG.glideslope_dot_angle_deg,
        help="Declared angular conversion convention for one glideslope dot.",
    )
    parser.add_argument(
        "--fail-on-tz",
        action="store_true",
        help="Exit non-zero when the separate strict TZ acceptance block fails.",
    )
    args = parser.parse_args()
    tz_config = TzAcceptanceConfig(
        radio_altitude_tolerance_m=args.tz_ra_tolerance_m,
        glideslope_dot_angle_deg=args.tz_glideslope_dot_angle_deg,
    )
    reports = check_collection(
        Path(args.collection_dir),
        Path(args.controller_config) if args.controller_config else None,
        tz_config=tz_config,
    )
    print(json.dumps(reports, ensure_ascii=False, indent=2))
    if args.fail_on_bad and any(not report["accepted"] for report in reports):
        raise SystemExit(1)
    if args.fail_on_tz and any(not report["tz_acceptance"]["accepted"] for report in reports):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
