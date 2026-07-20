"""Estimate a geometric glidepath frame from ILS-centred controller ticks.

This utility is deliberately reference-only: it proposes no PID change and
does not turn the source run into a training label.  It makes an ILS-vs-geometry
offset explicit before a closed-loop vertical system-identification experiment.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]


def _as_float(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _config_value(config: dict[str, Any], name: str, default: float) -> float:
    value = _as_float(config.get(name))
    return default if value is None else value


def _read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"expected a JSON object in {path}")
    return payload


def _fit_line(samples: list[tuple[float, float]]) -> tuple[float, float, float]:
    """Return altitude = intercept + slope * distance and the RMS residual."""
    if len(samples) < 2:
        raise ValueError("at least two samples are required")
    mean_x = sum(item[0] for item in samples) / len(samples)
    mean_y = sum(item[1] for item in samples) / len(samples)
    denominator = sum((item[0] - mean_x) ** 2 for item in samples)
    if denominator <= 1e-9:
        raise ValueError("distance samples are not sufficiently distinct")
    slope = sum((item[0] - mean_x) * (item[1] - mean_y) for item in samples) / denominator
    intercept = mean_y - slope * mean_x
    rms = math.sqrt(
        sum((altitude - (intercept + slope * distance)) ** 2 for distance, altitude in samples)
        / len(samples)
    )
    return slope, intercept, rms


def calibrate(
    ticks_path: Path,
    controller_config: Path,
    *,
    min_distance_m: float = 6500.0,
    max_distance_m: float = 9500.0,
    max_abs_ils_dots: float = 0.10,
    min_samples: int = 100,
) -> dict[str, Any]:
    """Fit the ILS-centred barometric path and return reference-only overrides."""
    config = _read_json(controller_config)
    samples: list[tuple[float, float]] = []
    raw_records = 0
    for line in ticks_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        raw_records += 1
        try:
            tick = json.loads(line)
        except json.JSONDecodeError:
            continue
        if not isinstance(tick, dict) or tick.get("phase") != "APPROACH":
            continue
        state = tick.get("state")
        if not isinstance(state, dict):
            continue
        distance = _as_float(state.get("distance_to_threshold_m"))
        altitude = _as_float(state.get("baro_altitude_m"))
        ils_dots = _as_float(state.get("glideslope_deviation_dots"))
        if (
            distance is None
            or altitude is None
            or ils_dots is None
            or distance < min_distance_m
            or distance > max_distance_m
            or abs(ils_dots) > max_abs_ils_dots
        ):
            continue
        samples.append((distance, altitude))

    if len(samples) < min_samples:
        raise ValueError(
            f"only {len(samples)} ILS-centred samples; need at least {min_samples}"
        )

    slope, threshold_intercept_m, rms_m = _fit_line(samples)
    inferred_angle_deg = math.degrees(math.atan(slope))
    baseline_angle_deg = _config_value(config, "glideslope_nominal_deg", 3.0)
    baseline_intercept_m = (
        _config_value(config, "runway_elevation_m", 0.0)
        + _config_value(config, "threshold_crossing_height_m", 0.0)
        + _config_value(config, "geometric_profile_altitude_bias_m", 0.0)
    )
    altitude_bias_delta_m = threshold_intercept_m - baseline_intercept_m
    return {
        "schema_version": 1,
        "kind": "ils_geometry_reference_calibration",
        "source_contract": "ILS-centred controller ticks; reference-only, no PID label",
        "source": {
            "controller_ticks": str(ticks_path.resolve()),
            "controller_config": str(controller_config.resolve()),
            "raw_record_count": raw_records,
        },
        "selection": {
            "phase": "APPROACH",
            "min_distance_m": min_distance_m,
            "max_distance_m": max_distance_m,
            "max_abs_ils_dots": max_abs_ils_dots,
            "sample_count": len(samples),
            "observed_distance_min_m": min(item[0] for item in samples),
            "observed_distance_max_m": max(item[0] for item in samples),
        },
        "fit": {
            "barometric_slope_m_per_m": slope,
            "ils_inferred_glideslope_deg": inferred_angle_deg,
            "threshold_intercept_m": threshold_intercept_m,
            "rms_residual_m": rms_m,
        },
        "baseline_reference": {
            "glideslope_nominal_deg": baseline_angle_deg,
            "threshold_intercept_m": baseline_intercept_m,
        },
        "reference_only_overrides": {
            "geometric_profile_glideslope_deg": round(inferred_angle_deg, 3),
            "geometric_profile_altitude_bias_m": round(
                _config_value(config, "geometric_profile_altitude_bias_m", 0.0)
                + altitude_bias_delta_m,
                3,
            ),
        },
        "deltas": {
            "glideslope_angle_deg": inferred_angle_deg - baseline_angle_deg,
            "threshold_intercept_m": altitude_bias_delta_m,
        },
        "pid_change_authorized": False,
        "training_label_authorized": False,
        "notes": (
            "Apply a proposed override only in a separately declared diagnostic profile, "
            "then remeasure ILS/geometry agreement. This report never promotes a PID "
            "configuration or a dataset label."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller-ticks", type=Path, required=True)
    parser.add_argument("--controller-config", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-distance-m", type=float, default=6500.0)
    parser.add_argument("--max-distance-m", type=float, default=9500.0)
    parser.add_argument("--max-abs-ils-dots", type=float, default=0.10)
    parser.add_argument("--min-samples", type=int, default=100)
    args = parser.parse_args()
    report = calibrate(
        args.controller_ticks,
        args.controller_config,
        min_distance_m=args.min_distance_m,
        max_distance_m=args.max_distance_m,
        max_abs_ils_dots=args.max_abs_ils_dots,
        min_samples=args.min_samples,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
