from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


FINAL_DISTANCE_M = 6500.0
THRESHOLD_WINDOW_M = 100.0
REFERENCE_RADIO_ALTITUDE_M = 30.0
REFERENCE_RADIO_ALTITUDE_TOLERANCE_M = 2.0
ILS_APPROACH_CHECK_RADIO_ALTITUDE_M = 100.0
ILS_APPROACH_CHECK_RADIO_ALTITUDE_TOLERANCE_M = 5.0
RAW_ILS_SATURATION_DOTS = 2.45
ILS_GSID_DOT_ANGLE_DEG = 0.35
DEFAULT_RAW_ILS_APPROACH_MAX_ABS_DOTS = 0.5
# ILS angular deviation is not a meaningful correlation signal in the
# terminal/flare segment.  Keep touchdown assessment separate and derive
# agreement from the stabilized approach region.  The independent ILS check
# at RA ~= 100 m and the physical 30 m threshold gate remain unchanged.
REFERENCE_CORRELATION_MIN_DISTANCE_M = 1000.0


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if isinstance(payload, dict):
            records.append(payload)
    return records


def _runtime_nav_evidence(path: Path | None) -> dict[str, Any]:
    """Summarize the bridge's sparse, read-only NAV status samples.

    This evidence refines the human diagnosis only.  It never relaxes a
    reference-agreement gate: a stable receiver can still disagree with the
    simplified geometric comparator.
    """
    if path is None or not path.exists():
        return {"available": False, "stable_valid_ils": False}
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {"available": False, "stable_valid_ils": False}
    if not isinstance(payload, list):
        return {"available": False, "stable_valid_ils": False}

    replies = [item.get("reply") for item in payload if isinstance(item, dict) and isinstance(item.get("reply"), dict)]
    if not replies:
        return {"available": True, "sample_count": len(payload), "stable_valid_ils": False}

    # X-Plane can legitimately invalidate the ILS receiver at/after touchdown.
    # Use the same airborne-final boundary as the correlation signal so a
    # terminal rollout sample cannot rewrite the approach receiver diagnosis.
    approach_replies: list[dict[str, Any]] = []
    excluded_terminal_replies = 0
    for reply in replies:
        position = reply.get("position") if isinstance(reply.get("position"), dict) else {}
        distance_m = _finite(position.get("distance_to_threshold_m"))
        if distance_m is not None and distance_m < REFERENCE_CORRELATION_MIN_DISTANCE_M:
            excluded_terminal_replies += 1
            continue
        approach_replies.append(reply)

    if not approach_replies:
        return {
            "available": True,
            "path": str(path),
            "sample_count": len(payload),
            "reply_count": len(replies),
            "approach_reply_count": 0,
            "excluded_terminal_reply_count": excluded_terminal_replies,
            "stable_valid_ils": False,
        }

    sources: set[str] = set()
    frequencies: set[int] = set()
    slopes: list[float] = []
    flags_clear = True
    source_consistent = True
    for reply in approach_replies:
        glideslope = reply.get("glideslope") if isinstance(reply.get("glideslope"), dict) else {}
        nav1 = reply.get("nav1") if isinstance(reply.get("nav1"), dict) else {}
        source = glideslope.get("selected_source")
        if not isinstance(source, str) or not source:
            source_consistent = False
        else:
            sources.add(source)
        frequency = _finite(nav1.get("frequency_hz_10khz"))
        if frequency is None:
            source_consistent = False
        else:
            frequencies.add(round(frequency))
        for flag_name in ("hsi_flag", "nav1_flag"):
            flag = _finite(glideslope.get(flag_name))
            if flag is None or abs(flag) > 1e-6:
                flags_clear = False
        slope = _finite(glideslope.get("slope_deg"))
        if slope is not None:
            slopes.append(slope)

    selected_hsi = sources == {"hsi_vdef_dots"}
    stable_valid_ils = (
        len(approach_replies) >= 5
        and source_consistent
        and selected_hsi
        and flags_clear
        and len(frequencies) == 1
    )
    return {
        "available": True,
        "path": str(path),
        "sample_count": len(payload),
        "reply_count": len(replies),
        "approach_reply_count": len(approach_replies),
        "excluded_terminal_reply_count": excluded_terminal_replies,
        "selected_sources": sorted(sources),
        "frequency_hz_10khz_values": sorted(frequencies),
        "hsi_nav_flags_clear": flags_clear,
        "glideslope_slope_deg_values": sorted({round(slope, 4) for slope in slopes}),
        "glideslope_slope_deg_mean": _mean(slopes),
        "glideslope_slope_deg_span": max(slopes) - min(slopes) if slopes else None,
        "stable_valid_ils": stable_valid_ils,
    }


def _finite(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    numeric = float(value)
    return numeric if math.isfinite(numeric) else None


def _nested(record: dict[str, Any], *keys: str) -> Any:
    value: Any = record
    for key in keys:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    return value


def _first_number(record: dict[str, Any], paths: list[tuple[str, ...]]) -> float | None:
    for path in paths:
        value = _finite(_nested(record, *path))
        if value is not None:
            return value
    return None


def _geometric_error_m(record: dict[str, Any]) -> float | None:
    """Read the controller geometric residual across supported telemetry schemas."""
    return _first_number(
        record,
        [
            ("errors", "geometric_error_m"),
            ("reference", "vertical_error_m"),
            ("guidance", "geometric_altitude_error_m"),
            ("pid", "diagnostics", "geometric_error_m"),
        ],
    )


def _real_geometric_error_m(record: dict[str, Any]) -> float | None:
    """Remove an explicit profile bias when current controller guidance logs it."""
    explicit = _first_number(
        record,
        [
            ("errors", "real_geometric_error_m"),
            ("guidance", "real_geometric_error_m"),
            ("pid", "diagnostics", "real_geometric_error_m"),
        ],
    )
    if explicit is not None:
        return explicit
    geometric = _geometric_error_m(record)
    bias = _first_number(record, [("guidance", "geometric_profile_bias_m")])
    return geometric - bias if geometric is not None and bias is not None else geometric


def _mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _median(values: list[float]) -> float | None:
    return statistics.median(values) if values else None


def _rms(values: list[float]) -> float | None:
    return math.sqrt(statistics.fmean([value * value for value in values])) if values else None


def _max_abs(values: list[float]) -> float | None:
    return max((abs(value) for value in values), default=None)


def _corr(xs: list[float], ys: list[float]) -> float | None:
    if len(xs) < 3 or len(xs) != len(ys):
        return None
    x_mean = statistics.fmean(xs)
    y_mean = statistics.fmean(ys)
    x_var = sum((value - x_mean) ** 2 for value in xs)
    y_var = sum((value - y_mean) ** 2 for value in ys)
    if x_var <= 1e-12 or y_var <= 1e-12:
        return None
    cov = sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys))
    return cov / math.sqrt(x_var * y_var)


def _geometric_error_to_glideslope_dots(error_m: float, distance_m: float) -> float | None:
    """Express a vertical geometric residual as a signed ILS-scale angle.

    A constant altitude residual has a larger angular displacement near the
    threshold. Correlating raw ILS dots directly with meters therefore creates
    a distance-induced false disagreement. The controller convention is
    positive geometric error below path, while the returned value preserves
    that convention for later sign normalization.
    """
    if distance_m <= 0.0:
        return None
    return math.degrees(math.atan2(error_m, distance_m)) / ILS_GSID_DOT_ANGLE_DEG


def _same_sign_ratio(xs: list[float], ys: list[float], *, deadband_x: float, deadband_y: float) -> float | None:
    compared = 0
    matched = 0
    for x_value, y_value in zip(xs, ys):
        if abs(x_value) <= deadband_x or abs(y_value) <= deadband_y:
            continue
        compared += 1
        if (x_value > 0.0) == (y_value > 0.0):
            matched += 1
    if compared == 0:
        return None
    return matched / compared


def _is_airborne(record: dict[str, Any]) -> bool:
    """Return whether telemetry explicitly says the aircraft is airborne."""
    weight_on_wheels = _nested(record, "state", "weight_on_wheels")
    if isinstance(weight_on_wheels, bool):
        return not weight_on_wheels
    numeric_wow = _finite(weight_on_wheels)
    return numeric_wow is not None and numeric_wow < 0.5


def _closest_airborne_reference_altitude_record(
    records: list[dict[str, Any]],
    reference_radio_altitude_m: float,
    tolerance_m: float,
) -> dict[str, Any] | None:
    """Return the valid airborne sample nearest one declared radio-altitude gate."""
    best_record: dict[str, Any] | None = None
    best_altitude_error = math.inf
    for record in records:
        distance_m = _first_number(record, [("state", "distance_to_threshold_m")])
        radio_altitude_m = _first_number(record, [("state", "radio_altitude_m")])
        raw_ils = _first_number(
            record,
            [
                ("errors", "glideslope_dots"),
                ("state", "glideslope_deviation_dots"),
                ("pid", "diagnostics", "glideslope_error"),
            ],
        )
        if (
            distance_m is None
            or not _is_airborne(record)
            or raw_ils is None
            or radio_altitude_m is None
            or distance_m <= 0.0
        ):
            continue
        altitude_error_m = abs(radio_altitude_m - reference_radio_altitude_m)
        if altitude_error_m <= tolerance_m and altitude_error_m < best_altitude_error:
            best_altitude_error = altitude_error_m
            best_record = record
    return best_record


def _record_summary(
    record: dict[str, Any] | None,
    *,
    measurement_source: str,
    reference_radio_altitude_m: float,
    radio_altitude_tolerance_m: float,
) -> dict[str, Any]:
    summary = {
        "measurement_source": measurement_source if record is not None else None,
        "reference_radio_altitude_m": reference_radio_altitude_m,
        "radio_altitude_tolerance_m": radio_altitude_tolerance_m,
        "distance_to_threshold_m": _first_number(record or {}, [("state", "distance_to_threshold_m")]),
        "raw_ils_glideslope_dots": _first_number(
            record or {},
            [("errors", "glideslope_dots"), ("state", "glideslope_deviation_dots"), ("pid", "diagnostics", "glideslope_error")],
        ),
        "geometric_error_m": _geometric_error_m(record or {}),
        "real_geometric_error_m": _real_geometric_error_m(record or {}),
        "radio_altitude_m": _first_number(record or {}, [("state", "radio_altitude_m")]),
        "baro_altitude_m": _first_number(record or {}, [("state", "baro_altitude_m")]),
        "lateral_deviation_m": _first_number(record or {}, [("state", "lateral_deviation_m")]),
        "heading_error_deg": _first_number(record or {}, [("errors", "heading_deg"), ("state", "heading_error_deg")]),
        "vertical_speed_mps": _first_number(record or {}, [("state", "vertical_speed_mps")]),
    }
    if summary["real_geometric_error_m"] is None:
        summary["real_geometric_error_m"] = summary["geometric_error_m"]
    if summary["baro_altitude_m"] is not None and summary["radio_altitude_m"] is not None:
        summary["estimated_surface_elevation_m"] = summary["baro_altitude_m"] - summary["radio_altitude_m"]
    else:
        summary["estimated_surface_elevation_m"] = None
    return summary


def _raw_ils_saturation(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Locate the upstream onset of a saturated airborne ILS indication.

    This is diagnostic evidence only. It deliberately does not change the
    threshold gate or resolve a disagreement between ILS and geometry.
    """
    saturated: list[dict[str, Any]] = []
    for record in records:
        distance_m = _first_number(record, [("state", "distance_to_threshold_m")])
        raw_ils = _first_number(
            record,
            [
                ("errors", "glideslope_dots"),
                ("state", "glideslope_deviation_dots"),
                ("pid", "diagnostics", "glideslope_error"),
            ],
        )
        if (
            distance_m is None
            or raw_ils is None
            or not _is_airborne(record)
            or not 0.0 < distance_m <= FINAL_DISTANCE_M
            or abs(raw_ils) < RAW_ILS_SATURATION_DOTS
        ):
            continue
        saturated.append(record)

    if not saturated:
        return {
            "threshold_dots": RAW_ILS_SATURATION_DOTS,
            "saturated": False,
            "onset_distance_to_threshold_m": None,
        }

    onset = max(
        saturated,
        key=lambda record: _first_number(record, [("state", "distance_to_threshold_m")]) or -math.inf,
    )
    return {
        "threshold_dots": RAW_ILS_SATURATION_DOTS,
        "saturated": True,
        "onset_distance_to_threshold_m": _first_number(onset, [("state", "distance_to_threshold_m")]),
        "raw_ils_glideslope_dots": _first_number(
            onset,
            [
                ("errors", "glideslope_dots"),
                ("state", "glideslope_deviation_dots"),
                ("pid", "diagnostics", "glideslope_error"),
            ],
        ),
        "real_geometric_error_m": _real_geometric_error_m(onset),
        "radio_altitude_m": _first_number(onset, [("state", "radio_altitude_m")]),
    }


def _series(records: list[dict[str, Any]]) -> dict[str, list[float]]:
    raw_gs: list[float] = []
    geometric_error: list[float] = []
    real_geometric_error: list[float] = []
    distances: list[float] = []
    lateral: list[float] = []
    heading: list[float] = []
    vertical_speed: list[float] = []
    for record in records:
        distance_m = _first_number(record, [("state", "distance_to_threshold_m")])
        if distance_m is None:
            continue
        raw_gs_value = _first_number(
            record,
            [
                ("errors", "glideslope_dots"),
                ("state", "glideslope_deviation_dots"),
                ("pid", "diagnostics", "glideslope_error"),
            ],
        )
        geometric_value = _geometric_error_m(record)
        real_geometric_value = _real_geometric_error_m(record)
        distances.append(distance_m)
        if raw_gs_value is not None:
            raw_gs.append(raw_gs_value)
        if geometric_value is not None:
            geometric_error.append(geometric_value)
        if real_geometric_value is not None:
            real_geometric_error.append(real_geometric_value)
        lateral_value = _first_number(record, [("state", "lateral_deviation_m")])
        heading_value = _first_number(record, [("errors", "heading_deg"), ("state", "heading_error_deg")])
        vs_value = _first_number(record, [("state", "vertical_speed_mps")])
        if lateral_value is not None:
            lateral.append(lateral_value)
        if heading_value is not None:
            heading.append(heading_value)
        if vs_value is not None:
            vertical_speed.append(vs_value)
    return {
        "distance_to_threshold_m": distances,
        "raw_ils_glideslope_dots": raw_gs,
        "geometric_error_m": geometric_error,
        "real_geometric_error_m": real_geometric_error,
        "lateral_deviation_m": lateral,
        "heading_error_deg": heading,
        "vertical_speed_mps": vertical_speed,
    }


def _paired_final(records: list[dict[str, Any]]) -> tuple[list[float], list[float], list[float], list[float]]:
    raw: list[float] = []
    geometric: list[float] = []
    real: list[float] = []
    distances: list[float] = []
    for record in records:
        distance_m = _first_number(record, [("state", "distance_to_threshold_m")])
        weight_on_wheels = _first_number(record, [("state", "weight_on_wheels")])
        if (
            distance_m is None
            or not (REFERENCE_CORRELATION_MIN_DISTANCE_M <= distance_m <= FINAL_DISTANCE_M)
            or weight_on_wheels is not None and weight_on_wheels >= 0.5
        ):
            continue
        raw_value = _first_number(
            record,
            [
                ("errors", "glideslope_dots"),
                ("state", "glideslope_deviation_dots"),
                ("pid", "diagnostics", "glideslope_error"),
            ],
        )
        geometric_value = _geometric_error_m(record)
        real_value = _real_geometric_error_m(record)
        if raw_value is None or geometric_value is None or real_value is None:
            continue
        raw.append(raw_value)
        geometric.append(geometric_value)
        real.append(real_value)
        distances.append(distance_m)
    return raw, geometric, real, distances


def _glideslope_vertical_sign(records: list[dict[str, Any]]) -> tuple[float | None, str]:
    """Return one stable controller sign from exported guidance, if logged."""
    signs: list[float] = []
    for record in records:
        sign = _first_number(record, [("guidance", "glideslope_vertical_sign")])
        if sign is None or abs(sign) < 0.5:
            continue
        signs.append(1.0 if sign > 0.0 else -1.0)
    if not signs:
        return None, "not_logged"
    positive = sum(sign > 0.0 for sign in signs)
    negative = len(signs) - positive
    if positive and negative:
        return None, "inconsistent"
    return signs[0], "telemetry"


def load_reference_policy(path: Path | None) -> dict[str, Any]:
    """Load an explicit RA100 ILS sampling policy, or the legacy default."""
    policy: dict[str, Any] = {
        "policy_id": "legacy_ra100_raw_ils_v1",
        "schema_version": 1,
        "raw_ils_approach_max_abs_dots": DEFAULT_RAW_ILS_APPROACH_MAX_ABS_DOTS,
    }
    if path is None:
        return policy
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"reference policy must be a JSON object: {path}")
    policy.update(payload)
    policy_id = policy.get("policy_id")
    if not isinstance(policy_id, str) or not policy_id.strip():
        raise ValueError("reference policy requires a non-empty policy_id")
    limit = _finite(policy.get("raw_ils_approach_max_abs_dots"))
    if limit is None or not 0.1 <= limit <= RAW_ILS_SATURATION_DOTS:
        raise ValueError("raw_ils_approach_max_abs_dots must be finite and within [0.1, 2.45]")
    policy["raw_ils_approach_max_abs_dots"] = limit
    policy["path"] = str(path)
    return policy


def analyze_reference_agreement(
    telemetry_jsonl: Path,
    nav_runtime_status_json: Path | None = None,
    reference_policy: dict[str, Any] | None = None,
) -> dict[str, Any]:
    policy = dict(reference_policy or load_reference_policy(None))
    approach_limit = _finite(policy.get("raw_ils_approach_max_abs_dots"))
    if approach_limit is None:
        raise ValueError("reference policy is missing raw_ils_approach_max_abs_dots")
    records = _read_jsonl(telemetry_jsonl)
    final_records = [
        record
        for record in records
        if (distance_m := _first_number(record, [("state", "distance_to_threshold_m")])) is not None
        and distance_m <= FINAL_DISTANCE_M
    ]
    threshold_record = _closest_airborne_reference_altitude_record(
        records,
        REFERENCE_RADIO_ALTITUDE_M,
        REFERENCE_RADIO_ALTITUDE_TOLERANCE_M,
    )
    ils_approach_record = _closest_airborne_reference_altitude_record(
        records,
        ILS_APPROACH_CHECK_RADIO_ALTITUDE_M,
        ILS_APPROACH_CHECK_RADIO_ALTITUDE_TOLERANCE_M,
    )
    raw_ils_saturation = _raw_ils_saturation(records)
    raw_final, geometric_final, real_final, final_distances = _paired_final(records)
    offsets = [geometric - real for geometric, real in zip(geometric_final, real_final)]
    offset_median = _median(offsets) or 0.0
    residuals = [abs(offset - offset_median) for offset in offsets]
    raw_real_corr = _corr(raw_final, real_final)
    raw_real_inverse_corr = _corr(raw_final, [-value for value in real_final])
    raw_geometric_corr = _corr(raw_final, geometric_final)
    angular_pairs = [
        (raw, geometric, real, dots)
        for raw, geometric, real, distance_m in zip(raw_final, geometric_final, real_final, final_distances)
        if (dots := _geometric_error_to_glideslope_dots(real, distance_m)) is not None
    ]
    raw_angular = [raw for raw, _geometric, _real, _dots in angular_pairs]
    real_angular = [dots for _raw, _geometric, _real, dots in angular_pairs]
    raw_real_angular_corr = _corr(raw_angular, real_angular)
    raw_real_angular_inverse_corr = _corr(raw_angular, [-value for value in real_angular])
    sign_same = _same_sign_ratio(raw_final, real_final, deadband_x=0.05, deadband_y=3.0)
    sign_inverse = _same_sign_ratio(raw_final, [-value for value in real_final], deadband_x=0.05, deadband_y=3.0)
    vertical_sign, vertical_sign_source = _glideslope_vertical_sign(final_records)
    normalized_raw_real_corr = (
        _corr([-vertical_sign * value for value in raw_final], real_final)
        if vertical_sign is not None
        else None
    )
    normalized_raw_real_angular_corr = (
        _corr([-vertical_sign * value for value in raw_angular], real_angular)
        if vertical_sign is not None
        else None
    )
    threshold = _record_summary(
        threshold_record,
        measurement_source="closest_airborne_at_threshold_radio_altitude",
        reference_radio_altitude_m=REFERENCE_RADIO_ALTITUDE_M,
        radio_altitude_tolerance_m=REFERENCE_RADIO_ALTITUDE_TOLERANCE_M,
    )
    ils_approach = _record_summary(
        ils_approach_record,
        measurement_source="closest_airborne_at_approach_radio_altitude",
        reference_radio_altitude_m=ILS_APPROACH_CHECK_RADIO_ALTITUDE_M,
        radio_altitude_tolerance_m=ILS_APPROACH_CHECK_RADIO_ALTITUDE_TOLERANCE_M,
    )

    final_stats = _series(final_records)
    large_offset = abs(offset_median) > 8.0
    stable_offset = (_max_abs(residuals) or 0.0) <= 10.0
    enough_correlation = len(raw_angular) >= 10 and (
        raw_real_angular_corr is not None or raw_real_angular_inverse_corr is not None
    )
    best_corr = max(
        [abs(value) for value in [raw_real_angular_corr, raw_real_angular_inverse_corr] if value is not None],
        default=None,
    )
    legacy_best_corr = max(
        [abs(value) for value in [raw_real_corr, raw_real_inverse_corr] if value is not None],
        default=None,
    )
    raw_threshold_ok = threshold["raw_ils_glideslope_dots"] is not None and abs(threshold["raw_ils_glideslope_dots"]) <= 0.5
    raw_approach_legacy_ok = (
        ils_approach["raw_ils_glideslope_dots"] is not None
        and abs(ils_approach["raw_ils_glideslope_dots"]) <= DEFAULT_RAW_ILS_APPROACH_MAX_ABS_DOTS
    )
    raw_approach_ok = (
        ils_approach["raw_ils_glideslope_dots"] is not None
        and abs(ils_approach["raw_ils_glideslope_dots"]) <= approach_limit
    )
    real_threshold_ok = threshold["real_geometric_error_m"] is not None and abs(threshold["real_geometric_error_m"]) <= 12.0
    endpoint_reference_ok = (
        raw_approach_ok
        and real_threshold_ok
        and not large_offset
        and stable_offset
    )
    control_polarity_ok = (
        True
        if normalized_raw_real_angular_corr is None
        else normalized_raw_real_angular_corr >= 0.35
    )
    runtime_nav = _runtime_nav_evidence(nav_runtime_status_json)
    if large_offset and stable_offset:
        diagnosis = "profile_bias_or_reference_offset"
        action = "Separate biased threshold-geometry tuning from cockpit-ILS/no-bias labels; do not train this as a clean instrument-reference label."
    elif enough_correlation and (best_corr or 0.0) < 0.35:
        if endpoint_reference_ok:
            diagnosis = "reference_agreement_ok"
            action = "Independent ILS-at-100-m and geometry-at-30-m gates passed; retain the low residual angular correlation as a diagnostic rather than rejecting this stabilized approach."
        elif runtime_nav.get("stable_valid_ils") is True:
            diagnosis = "stable_ils_geometry_reference_disagreement"
            action = "The live ILS receiver stayed valid and stable; audit the near-threshold ILS-versus-geometric comparator before retuning PID."
        else:
            diagnosis = "ils_dataref_mapping_or_reference_mismatch"
            action = "Inspect raw ILS DataRefs, NAV frequency/course, runway selection, and sign convention before retuning PID."
    elif enough_correlation and not control_polarity_ok:
        diagnosis = "ils_dataref_mapping_or_reference_mismatch"
        action = "Raw ILS dots oppose the configured vertical-control law; inspect DataRef polarity and controller configuration before retuning PID."
    elif raw_approach_ok and not real_threshold_ok:
        diagnosis = "cockpit_ils_ok_but_geometric_profile_miss"
        action = "Treat this as geometry/reference disagreement; verify runway threshold/elevation/glideslope geometry."
    elif real_threshold_ok and not raw_approach_ok:
        diagnosis = "geometric_profile_ok_but_approach_ils_off"
        action = "Inspect the pre-flare ILS DataRef path or tune the approach controller before accepting the label."
    elif raw_approach_ok and real_threshold_ok and stable_offset:
        diagnosis = "reference_agreement_ok"
        action = "This run can be judged mainly as PID/trajectory quality rather than reference mismatch."
    else:
        diagnosis = "tracking_or_energy_quality_issue"
        action = "Reference mismatch is not the dominant signature; inspect LOC/GS tracking, speed, VS, and saturation."

    return {
        "schema_version": 7,
        "created_at": datetime.now().isoformat(),
        "telemetry_jsonl": str(telemetry_jsonl),
        "sample_count": len(records),
        "final_sample_count": len(final_records),
        "paired_final_sample_count": len(raw_final),
        "threshold_window_m": THRESHOLD_WINDOW_M,
        "reference_radio_altitude_m": REFERENCE_RADIO_ALTITUDE_M,
        "reference_radio_altitude_tolerance_m": REFERENCE_RADIO_ALTITUDE_TOLERANCE_M,
        "final_distance_m": FINAL_DISTANCE_M,
        "reference_correlation_min_distance_m": REFERENCE_CORRELATION_MIN_DISTANCE_M,
        "reference_policy": policy,
        "threshold": threshold,
        "ils_approach_check": ils_approach,
        "raw_ils_saturation": raw_ils_saturation,
        "final_stats": {
            "raw_ils_glideslope_dots": {
                "mean": _mean(final_stats["raw_ils_glideslope_dots"]),
                "rms": _rms(final_stats["raw_ils_glideslope_dots"]),
                "max_abs": _max_abs(final_stats["raw_ils_glideslope_dots"]),
            },
            "geometric_error_m": {
                "mean": _mean(final_stats["geometric_error_m"]),
                "rms": _rms(final_stats["geometric_error_m"]),
                "max_abs": _max_abs(final_stats["geometric_error_m"]),
            },
            "real_geometric_error_m": {
                "mean": _mean(final_stats["real_geometric_error_m"]),
                "rms": _rms(final_stats["real_geometric_error_m"]),
                "max_abs": _max_abs(final_stats["real_geometric_error_m"]),
            },
            "lateral_deviation_m": {
                "mean": _mean(final_stats["lateral_deviation_m"]),
                "rms": _rms(final_stats["lateral_deviation_m"]),
                "max_abs": _max_abs(final_stats["lateral_deviation_m"]),
            },
            "heading_error_deg": {
                "mean": _mean(final_stats["heading_error_deg"]),
                "rms": _rms(final_stats["heading_error_deg"]),
                "max_abs": _max_abs(final_stats["heading_error_deg"]),
            },
            "vertical_speed_mps": {
                "mean": _mean(final_stats["vertical_speed_mps"]),
                "rms": _rms(final_stats["vertical_speed_mps"]),
                "max_abs": _max_abs(final_stats["vertical_speed_mps"]),
            },
        },
        "agreement": {
            "geometric_minus_real_offset_median_m": offset_median,
            "geometric_minus_real_offset_mean_m": _mean(offsets),
            "geometric_minus_real_residual_mean_abs_m": _mean(residuals),
            "geometric_minus_real_residual_max_abs_m": _max_abs(residuals),
            "raw_ils_vs_real_corr": raw_real_corr,
            "raw_ils_vs_inverse_real_corr": raw_real_inverse_corr,
            "raw_ils_vs_geometric_corr": raw_geometric_corr,
            "raw_ils_vs_real_angular_dots_corr": raw_real_angular_corr,
            "raw_ils_vs_inverse_real_angular_dots_corr": raw_real_angular_inverse_corr,
            "raw_ils_real_same_sign_ratio": sign_same,
            "raw_ils_inverse_real_same_sign_ratio": sign_inverse,
            "glideslope_vertical_sign": vertical_sign,
            "glideslope_vertical_sign_source": vertical_sign_source,
            "normalized_raw_ils_vs_real_corr": normalized_raw_real_corr,
            "normalized_raw_ils_vs_real_angular_dots_corr": normalized_raw_real_angular_corr,
            "final_distance_min_m": min(final_distances, default=None),
            "final_distance_max_m": max(final_distances, default=None),
        },
        "runtime_nav": runtime_nav,
        "gates": {
            "raw_ils_threshold_abs_le_0_5dot": raw_threshold_ok,
            # Keep the legacy diagnostic field stable. Admission uses the
            # explicitly persisted policy-limit field below.
            "raw_ils_approach_abs_le_0_5dot": raw_approach_legacy_ok,
            "raw_ils_approach_abs_le_policy_limit": raw_approach_ok,
            "real_gerr_threshold_abs_le_12m": real_threshold_ok,
            "independent_ils_geometry_endpoint_gates_ok": endpoint_reference_ok,
            "geometric_real_offset_abs_le_8m": not large_offset,
            "geometric_real_residual_max_abs_le_10m": stable_offset,
            # Compatibility-only diagnostic for older reports. Selection uses
            # the angular-dot gate below; this linear-meter correlation is
            # retained so downstream readers do not silently lose a field.
            "raw_real_correlation_abs_ge_0_35_or_insufficient": (
                legacy_best_corr is None or legacy_best_corr >= 0.35
            ),
            "raw_real_angular_correlation_abs_ge_0_35_or_insufficient": (best_corr is None) or best_corr >= 0.35,
            "raw_ils_control_polarity_agrees_or_insufficient": control_polarity_ok,
        },
        "diagnosis": diagnosis,
        "recommended_action": action,
        "notes": [
            "raw_ils_glideslope_dots is the cockpit/NAV glideslope indication when available.",
            "The physical threshold gate is measured at 30 m radio altitude. The ILS acceptance gate is separately measured at 100 +/- 5 m radio altitude, before the terminal/flare region.",
            "Raw ILS at the 30 m threshold gate is retained as a diagnostic only; it does not replace the pre-flare ILS gate.",
            "raw_ils_saturation records only the furthest upstream airborne final sample at or beyond 2.45 dot; it is evidence for diagnosis, not a gate override.",
            "estimated_surface_elevation_m is baro altitude minus radio altitude at that same airborne packet; it is diagnostic X-Plane geometry evidence, not an acceptance override.",
            "geometric_error_m is the controller/reference error; real_geometric_error_m removes deliberate profile bias when logged.",
            "A large stable geometric-minus-real offset usually means deliberate profile bias, not random sensor noise.",
            "The control-normalized raw ILS error is -glideslope_vertical_sign * raw_ils_glideslope_dots. Correlation gates compare it with real geometric error converted from meters and distance to signed ILS-scale angular dots; the legacy meter correlation remains diagnostic only.",
            "Low control-normalized angular correlation normally points to runway/NAV/DataRef/sign mismatch before PID tuning. When the independent RA-100 ILS and RA-30 geometric gates both pass with no profile bias, it remains a diagnostic instead of rejecting the stabilized approach.",
        ],
    }


def render_markdown(report: dict[str, Any]) -> str:
    threshold = report.get("threshold", {})
    ils_approach = report.get("ils_approach_check", {})
    saturation = report.get("raw_ils_saturation", {})
    agreement = report.get("agreement", {})
    gates = report.get("gates", {})
    lines = [
        "# Reference Agreement Report",
        "",
        f"- Telemetry: `{report.get('telemetry_jsonl')}`",
        f"- Samples: `{report.get('sample_count')}` total, `{report.get('final_sample_count')}` final, `{report.get('paired_final_sample_count')}` paired",
        f"- Diagnosis: `{report.get('diagnosis')}`",
        f"- Recommended action: {report.get('recommended_action')}",
        "",
        "## Threshold",
        "",
        f"- Measurement: `{threshold.get('measurement_source')}` at RA `{_fmt(threshold.get('reference_radio_altitude_m'))}` +/- `{_fmt(threshold.get('radio_altitude_tolerance_m'))}` m",
        f"- Distance: `{_fmt(threshold.get('distance_to_threshold_m'))}` m",
        f"- Raw ILS GS: `{_fmt(threshold.get('raw_ils_glideslope_dots'))}` dot",
        f"- Controller geometric error: `{_fmt(threshold.get('geometric_error_m'))}` m",
        f"- Real geometric error: `{_fmt(threshold.get('real_geometric_error_m'))}` m",
        f"- Radio altitude: `{_fmt(threshold.get('radio_altitude_m'))}` m",
        f"- Estimated X-Plane surface elevation: `{_fmt(threshold.get('estimated_surface_elevation_m'))}` m MSL",
        f"- Lateral / heading / VS: `{_fmt(threshold.get('lateral_deviation_m'))}` m / `{_fmt(threshold.get('heading_error_deg'))}` deg / `{_fmt(threshold.get('vertical_speed_mps'))}` m/s",
        "",
        "## ILS Approach Check",
        "",
        f"- Measurement: `{ils_approach.get('measurement_source')}` at RA `{_fmt(ils_approach.get('reference_radio_altitude_m'))}` +/- `{_fmt(ils_approach.get('radio_altitude_tolerance_m'))}` m",
        f"- Distance / raw ILS GS: `{_fmt(ils_approach.get('distance_to_threshold_m'))}` m / `{_fmt(ils_approach.get('raw_ils_glideslope_dots'))}` dot",
        f"- Real geometric error / VS: `{_fmt(ils_approach.get('real_geometric_error_m'))}` m / `{_fmt(ils_approach.get('vertical_speed_mps'))}` m/s",
        "",
        "## ILS Saturation",
        "",
        f"- Saturated: `{saturation.get('saturated')}` at `|raw ILS| >= {_fmt(saturation.get('threshold_dots'))}` dot",
        f"- Upstream onset: `{_fmt(saturation.get('onset_distance_to_threshold_m'))}` m; raw ILS / real geometric error / RA: `{_fmt(saturation.get('raw_ils_glideslope_dots'))}` dot / `{_fmt(saturation.get('real_geometric_error_m'))}` m / `{_fmt(saturation.get('radio_altitude_m'))}` m",
        "",
        "## Agreement",
        "",
        f"- Geometric-minus-real median offset: `{_fmt(agreement.get('geometric_minus_real_offset_median_m'))}` m",
        f"- Geometric-minus-real residual mean/max: `{_fmt(agreement.get('geometric_minus_real_residual_mean_abs_m'))}` / `{_fmt(agreement.get('geometric_minus_real_residual_max_abs_m'))}` m",
        f"- Raw ILS vs real linear-meter correlation (diagnostic only): `{_fmt(agreement.get('raw_ils_vs_real_corr'))}`",
        f"- Raw ILS vs inverse-real linear-meter correlation (diagnostic only): `{_fmt(agreement.get('raw_ils_vs_inverse_real_corr'))}`",
        f"- Raw ILS vs real angular-dot correlation: `{_fmt(agreement.get('raw_ils_vs_real_angular_dots_corr'))}`",
        f"- Raw ILS vs inverse-real angular-dot correlation: `{_fmt(agreement.get('raw_ils_vs_inverse_real_angular_dots_corr'))}`",
        f"- Controller GS sign/source: `{_fmt(agreement.get('glideslope_vertical_sign'))}` / `{agreement.get('glideslope_vertical_sign_source')}`",
        f"- Control-normalized raw ILS vs real angular-dot correlation: `{_fmt(agreement.get('normalized_raw_ils_vs_real_angular_dots_corr'))}`",
        f"- Raw ILS/real same-sign ratio: `{_fmt(agreement.get('raw_ils_real_same_sign_ratio'))}`",
        "",
        "## Gates",
        "",
    ]
    runtime_nav = report.get("runtime_nav", {})
    if isinstance(runtime_nav, dict) and runtime_nav.get("available"):
        lines.extend(
            [
                f"- Runtime NAV samples: `{runtime_nav.get('sample_count')}`; stable valid ILS: `{runtime_nav.get('stable_valid_ils')}`",
                f"- Runtime NAV source / frequency: `{runtime_nav.get('selected_sources')}` / `{runtime_nav.get('frequency_hz_10khz_values')}`",
                f"- Runtime ILS slope mean/span: `{_fmt(runtime_nav.get('glideslope_slope_deg_mean'))}` / `{_fmt(runtime_nav.get('glideslope_slope_deg_span'))}` deg",
            ]
        )
    for name, passed in gates.items():
        lines.append(f"- `{name}`: `{'PASS' if passed else 'FAIL'}`")
    lines.append("")
    return "\n".join(lines)


def _fmt(value: Any, digits: int = 3) -> str:
    numeric = _finite(value)
    if numeric is None:
        return "nan"
    return f"{numeric:.{digits}f}"


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze agreement between cockpit ILS GS, controller reference, and real geometric glideslope.")
    parser.add_argument("telemetry_jsonl", help="Path to telemetry.jsonl.")
    parser.add_argument("--nav-runtime-status", default="", help="Optional nav_runtime_status_samples.json from the same episode.")
    parser.add_argument("--out-json", default="", help="Optional output JSON path.")
    parser.add_argument("--out-md", default="", help="Optional output Markdown path.")
    args = parser.parse_args()

    telemetry_path = Path(args.telemetry_jsonl)
    nav_runtime_path = Path(args.nav_runtime_status) if args.nav_runtime_status else None
    report = analyze_reference_agreement(telemetry_path, nav_runtime_path)
    if args.out_json:
        out_json = Path(args.out_json)
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if args.out_md:
        out_md = Path(args.out_md)
        out_md.parent.mkdir(parents=True, exist_ok=True)
        out_md.write_text(render_markdown(report), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
