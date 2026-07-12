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


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if isinstance(payload, dict):
            records.append(payload)
    return records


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


def _closest_threshold_record(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    best_record: dict[str, Any] | None = None
    best_distance = math.inf
    for record in records:
        distance_m = _first_number(record, [("state", "distance_to_threshold_m")])
        if distance_m is None:
            continue
        abs_distance = abs(distance_m)
        if abs_distance < best_distance:
            best_distance = abs_distance
            best_record = record
    return best_record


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
        geometric_value = _first_number(
            record,
            [
                ("errors", "geometric_error_m"),
                ("reference", "vertical_error_m"),
                ("pid", "diagnostics", "geometric_error_m"),
            ],
        )
        real_geometric_value = _first_number(
            record,
            [
                ("errors", "real_geometric_error_m"),
                ("pid", "diagnostics", "real_geometric_error_m"),
            ],
        )
        if real_geometric_value is None:
            real_geometric_value = geometric_value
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
        if distance_m is None or distance_m > FINAL_DISTANCE_M:
            continue
        raw_value = _first_number(
            record,
            [
                ("errors", "glideslope_dots"),
                ("state", "glideslope_deviation_dots"),
                ("pid", "diagnostics", "glideslope_error"),
            ],
        )
        geometric_value = _first_number(
            record,
            [
                ("errors", "geometric_error_m"),
                ("reference", "vertical_error_m"),
                ("pid", "diagnostics", "geometric_error_m"),
            ],
        )
        real_value = _first_number(record, [("errors", "real_geometric_error_m"), ("pid", "diagnostics", "real_geometric_error_m")])
        if real_value is None:
            real_value = geometric_value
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


def analyze_reference_agreement(telemetry_jsonl: Path) -> dict[str, Any]:
    records = _read_jsonl(telemetry_jsonl)
    final_records = [
        record
        for record in records
        if (distance_m := _first_number(record, [("state", "distance_to_threshold_m")])) is not None
        and distance_m <= FINAL_DISTANCE_M
    ]
    threshold_record = _closest_threshold_record(records)
    raw_final, geometric_final, real_final, final_distances = _paired_final(records)
    offsets = [geometric - real for geometric, real in zip(geometric_final, real_final)]
    offset_median = _median(offsets) or 0.0
    residuals = [abs(offset - offset_median) for offset in offsets]
    raw_real_corr = _corr(raw_final, real_final)
    raw_real_inverse_corr = _corr(raw_final, [-value for value in real_final])
    raw_geometric_corr = _corr(raw_final, geometric_final)
    sign_same = _same_sign_ratio(raw_final, real_final, deadband_x=0.05, deadband_y=3.0)
    sign_inverse = _same_sign_ratio(raw_final, [-value for value in real_final], deadband_x=0.05, deadband_y=3.0)
    vertical_sign, vertical_sign_source = _glideslope_vertical_sign(final_records)
    normalized_raw_real_corr = (
        _corr([-vertical_sign * value for value in raw_final], real_final)
        if vertical_sign is not None
        else None
    )
    threshold = {
        "distance_to_threshold_m": _first_number(threshold_record or {}, [("state", "distance_to_threshold_m")]),
        "raw_ils_glideslope_dots": _first_number(
            threshold_record or {},
            [("errors", "glideslope_dots"), ("state", "glideslope_deviation_dots"), ("pid", "diagnostics", "glideslope_error")],
        ),
        "geometric_error_m": _first_number(
            threshold_record or {},
            [("errors", "geometric_error_m"), ("reference", "vertical_error_m"), ("pid", "diagnostics", "geometric_error_m")],
        ),
        "real_geometric_error_m": _first_number(
            threshold_record or {},
            [("errors", "real_geometric_error_m"), ("pid", "diagnostics", "real_geometric_error_m")],
        ),
        "radio_altitude_m": _first_number(threshold_record or {}, [("state", "radio_altitude_m")]),
        "lateral_deviation_m": _first_number(threshold_record or {}, [("state", "lateral_deviation_m")]),
        "heading_error_deg": _first_number(threshold_record or {}, [("errors", "heading_deg"), ("state", "heading_error_deg")]),
        "vertical_speed_mps": _first_number(threshold_record or {}, [("state", "vertical_speed_mps")]),
    }
    if threshold["real_geometric_error_m"] is None:
        threshold["real_geometric_error_m"] = threshold["geometric_error_m"]

    final_stats = _series(final_records)
    large_offset = abs(offset_median) > 8.0
    stable_offset = (_max_abs(residuals) or 0.0) <= 10.0
    enough_correlation = len(raw_final) >= 10 and (
        raw_real_corr is not None or raw_real_inverse_corr is not None
    )
    best_corr = max(
        [abs(value) for value in [raw_real_corr, raw_real_inverse_corr] if value is not None],
        default=None,
    )
    raw_threshold_ok = threshold["raw_ils_glideslope_dots"] is not None and abs(threshold["raw_ils_glideslope_dots"]) <= 0.5
    real_threshold_ok = threshold["real_geometric_error_m"] is not None and abs(threshold["real_geometric_error_m"]) <= 12.0
    control_polarity_ok = (
        True
        if normalized_raw_real_corr is None
        else normalized_raw_real_corr >= 0.35
    )
    if large_offset and stable_offset:
        diagnosis = "profile_bias_or_reference_offset"
        action = "Separate biased threshold-geometry tuning from cockpit-ILS/no-bias labels; do not train this as a clean instrument-reference label."
    elif enough_correlation and (best_corr or 0.0) < 0.35:
        diagnosis = "ils_dataref_mapping_or_reference_mismatch"
        action = "Inspect raw ILS DataRefs, NAV frequency/course, runway selection, and sign convention before retuning PID."
    elif enough_correlation and not control_polarity_ok:
        diagnosis = "ils_dataref_mapping_or_reference_mismatch"
        action = "Raw ILS dots oppose the configured vertical-control law; inspect DataRef polarity and controller configuration before retuning PID."
    elif raw_threshold_ok and not real_threshold_ok:
        diagnosis = "cockpit_ils_ok_but_geometric_profile_miss"
        action = "Treat this as geometry/reference disagreement; verify runway threshold/elevation/glideslope geometry."
    elif real_threshold_ok and not raw_threshold_ok:
        diagnosis = "geometric_profile_ok_but_cockpit_ils_off"
        action = "Track no-bias ILS reference or fix ILS sign/source before accepting the label."
    elif raw_threshold_ok and real_threshold_ok and stable_offset:
        diagnosis = "reference_agreement_ok"
        action = "This run can be judged mainly as PID/trajectory quality rather than reference mismatch."
    else:
        diagnosis = "tracking_or_energy_quality_issue"
        action = "Reference mismatch is not the dominant signature; inspect LOC/GS tracking, speed, VS, and saturation."

    return {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "telemetry_jsonl": str(telemetry_jsonl),
        "sample_count": len(records),
        "final_sample_count": len(final_records),
        "paired_final_sample_count": len(raw_final),
        "threshold_window_m": THRESHOLD_WINDOW_M,
        "final_distance_m": FINAL_DISTANCE_M,
        "threshold": threshold,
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
            "raw_ils_real_same_sign_ratio": sign_same,
            "raw_ils_inverse_real_same_sign_ratio": sign_inverse,
            "glideslope_vertical_sign": vertical_sign,
            "glideslope_vertical_sign_source": vertical_sign_source,
            "normalized_raw_ils_vs_real_corr": normalized_raw_real_corr,
            "final_distance_min_m": min(final_distances, default=None),
            "final_distance_max_m": max(final_distances, default=None),
        },
        "gates": {
            "raw_ils_threshold_abs_le_0_5dot": raw_threshold_ok,
            "real_gerr_threshold_abs_le_12m": real_threshold_ok,
            "geometric_real_offset_abs_le_8m": not large_offset,
            "geometric_real_residual_max_abs_le_10m": stable_offset,
            "raw_real_correlation_abs_ge_0_35_or_insufficient": (best_corr is None) or best_corr >= 0.35,
            "raw_ils_control_polarity_agrees_or_insufficient": control_polarity_ok,
        },
        "diagnosis": diagnosis,
        "recommended_action": action,
        "notes": [
            "raw_ils_glideslope_dots is the cockpit/NAV glideslope indication when available.",
            "geometric_error_m is the controller/reference error; real_geometric_error_m removes deliberate profile bias when logged.",
            "A large stable geometric-minus-real offset usually means deliberate profile bias, not random sensor noise.",
            "The control-normalized raw ILS error is -glideslope_vertical_sign * raw_ils_glideslope_dots; it should correlate positively with geometric error when both references are aligned.",
            "Low control-normalized correlation points to runway/NAV/DataRef/sign mismatch before PID tuning.",
        ],
    }


def render_markdown(report: dict[str, Any]) -> str:
    threshold = report.get("threshold", {})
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
        f"- Distance: `{_fmt(threshold.get('distance_to_threshold_m'))}` m",
        f"- Raw ILS GS: `{_fmt(threshold.get('raw_ils_glideslope_dots'))}` dot",
        f"- Controller geometric error: `{_fmt(threshold.get('geometric_error_m'))}` m",
        f"- Real geometric error: `{_fmt(threshold.get('real_geometric_error_m'))}` m",
        f"- Radio altitude: `{_fmt(threshold.get('radio_altitude_m'))}` m",
        f"- Lateral / heading / VS: `{_fmt(threshold.get('lateral_deviation_m'))}` m / `{_fmt(threshold.get('heading_error_deg'))}` deg / `{_fmt(threshold.get('vertical_speed_mps'))}` m/s",
        "",
        "## Agreement",
        "",
        f"- Geometric-minus-real median offset: `{_fmt(agreement.get('geometric_minus_real_offset_median_m'))}` m",
        f"- Geometric-minus-real residual mean/max: `{_fmt(agreement.get('geometric_minus_real_residual_mean_abs_m'))}` / `{_fmt(agreement.get('geometric_minus_real_residual_max_abs_m'))}` m",
        f"- Raw ILS vs real correlation: `{_fmt(agreement.get('raw_ils_vs_real_corr'))}`",
        f"- Raw ILS vs inverse-real correlation: `{_fmt(agreement.get('raw_ils_vs_inverse_real_corr'))}`",
        f"- Controller GS sign/source: `{_fmt(agreement.get('glideslope_vertical_sign'))}` / `{agreement.get('glideslope_vertical_sign_source')}`",
        f"- Control-normalized raw ILS vs real correlation: `{_fmt(agreement.get('normalized_raw_ils_vs_real_corr'))}`",
        f"- Raw ILS/real same-sign ratio: `{_fmt(agreement.get('raw_ils_real_same_sign_ratio'))}`",
        "",
        "## Gates",
        "",
    ]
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
    parser.add_argument("--out-json", default="", help="Optional output JSON path.")
    parser.add_argument("--out-md", default="", help="Optional output Markdown path.")
    args = parser.parse_args()

    telemetry_path = Path(args.telemetry_jsonl)
    report = analyze_reference_agreement(telemetry_path)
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
