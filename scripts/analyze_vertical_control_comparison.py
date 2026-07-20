"""Compare two recorded APPROACH vertical-control traces by distance band.

The report is diagnostic evidence only.  Both traces are closed-loop flights,
so the comparison cannot authorize a PID gain update or emit a PID-K label.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


METRICS: dict[str, tuple[str, str, float]] = {
    "pitch_deg": ("state", "pitch_deg", 1.0),
    "pitch_command_deg": ("guidance", "pitch_raw_cmd_deg", 1.0),
    "vertical_speed_mps": ("state", "vertical_speed_mps", 1.0),
    "glideslope_dots": ("state", "glideslope_deviation_dots", 1.0),
    "geometric_error_m": ("guidance", "geometric_altitude_error_m", 1.0),
    "target_vs_mps": ("guidance", "glideslope_target_vs_mps", 1.0),
    "effective_vs_gain": ("guidance", "glideslope_vs_gain_effective", 1.0),
    "ias_kt": ("state", "indicated_airspeed_mps", 1.9438444924406),
}


def _finite(value: object) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def load_records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _metric_values(records: list[dict[str, Any]], metric: tuple[str, str, float]) -> list[float]:
    section, key, scale = metric
    values: list[float] = []
    for record in records:
        payload = record.get(section)
        value = _finite(payload.get(key) if isinstance(payload, dict) else None)
        if value is not None:
            values.append(value * scale)
    return values


def _summarize(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"sample_count": 0, "mean": None, "min": None, "max": None, "peak_to_peak": None}
    return {
        "sample_count": len(values),
        "mean": statistics.fmean(values),
        "min": min(values),
        "max": max(values),
        "peak_to_peak": max(values) - min(values),
    }


def _approach_band(records: list[dict[str, Any]], near_m: float, far_m: float) -> list[dict[str, Any]]:
    selected: list[dict[str, Any]] = []
    for record in records:
        if record.get("phase") != "APPROACH":
            continue
        state = record.get("state")
        distance_m = _finite(state.get("distance_to_threshold_m") if isinstance(state, dict) else None)
        if distance_m is not None and near_m <= distance_m < far_m:
            selected.append(record)
    return selected


def compare_records(
    baseline_records: list[dict[str, Any]],
    comparison_records: list[dict[str, Any]],
    *,
    band_width_m: float = 1000.0,
    near_distance_m: float = 6000.0,
    far_distance_m: float = 10000.0,
) -> dict[str, Any]:
    if band_width_m <= 0.0 or near_distance_m < 0.0 or far_distance_m <= near_distance_m:
        raise ValueError("invalid distance-band limits")
    bands: list[dict[str, Any]] = []
    band_near = near_distance_m
    while band_near < far_distance_m:
        band_far = min(far_distance_m, band_near + band_width_m)
        baseline_band = _approach_band(baseline_records, band_near, band_far)
        comparison_band = _approach_band(comparison_records, band_near, band_far)
        metrics: dict[str, Any] = {}
        for name, metric in METRICS.items():
            baseline = _summarize(_metric_values(baseline_band, metric))
            comparison = _summarize(_metric_values(comparison_band, metric))
            baseline_mean = baseline["mean"]
            comparison_mean = comparison["mean"]
            baseline_span = baseline["peak_to_peak"]
            comparison_span = comparison["peak_to_peak"]
            metrics[name] = {
                "baseline": baseline,
                "comparison": comparison,
                "mean_delta_comparison_minus_baseline": (
                    comparison_mean - baseline_mean if isinstance(baseline_mean, float) and isinstance(comparison_mean, float) else None
                ),
                "span_delta_comparison_minus_baseline": (
                    comparison_span - baseline_span if isinstance(baseline_span, float) and isinstance(comparison_span, float) else None
                ),
            }
        bands.append({"near_distance_m": band_near, "far_distance_m": band_far, "metrics": metrics})
        band_near = band_far

    return {
        "schema_version": 1,
        "kind": "closed_loop_vertical_control_trace_comparison",
        "distance_bands_m": bands,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": "A trace-to-trace comparison describes observed closed-loop behavior only. It can select the next diagnostic mechanism, never authorize a PID update, profile promotion, or dataset label.",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline_ticks", type=Path)
    parser.add_argument("comparison_ticks", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--band-width-m", type=float, default=1000.0)
    parser.add_argument("--near-distance-m", type=float, default=6000.0)
    parser.add_argument("--far-distance-m", type=float, default=10000.0)
    args = parser.parse_args()
    report = compare_records(
        load_records(args.baseline_ticks),
        load_records(args.comparison_ticks),
        band_width_m=args.band_width_m,
        near_distance_m=args.near_distance_m,
        far_distance_m=args.far_distance_m,
    )
    report["baseline_ticks"] = str(args.baseline_ticks)
    report["comparison_ticks"] = str(args.comparison_ticks)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "band_count": len(report["distance_bands_m"])}))


if __name__ == "__main__":
    main()
