"""Measure lateral demand-to-response timing from a recorded controller trace."""

from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


def _finite(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def _correlation(left: list[float], right: list[float]) -> float | None:
    if len(left) < 8 or len(left) != len(right):
        return None
    left_mean = statistics.fmean(left)
    right_mean = statistics.fmean(right)
    numerator = sum((a - left_mean) * (b - right_mean) for a, b in zip(left, right))
    left_energy = sum((a - left_mean) ** 2 for a in left)
    right_energy = sum((b - right_mean) ** 2 for b in right)
    if left_energy <= 1e-12 or right_energy <= 1e-12:
        return None
    return numerator / math.sqrt(left_energy * right_energy)


def _median_step_s(samples: list[dict[str, float]]) -> float | None:
    steps = [
        current["time_s"] - previous["time_s"]
        for previous, current in zip(samples, samples[1:])
        if current["time_s"] > previous["time_s"]
    ]
    return statistics.median(steps) if steps else None


def _lag_scan(
    demand: list[float],
    response: list[float],
    step_s: float,
    max_lag_s: float,
) -> dict[str, float | None]:
    best_lag_samples = 0
    best_correlation: float | None = None
    max_lag_samples = max(0, int(max_lag_s / step_s))
    for lag_samples in range(max_lag_samples + 1):
        correlation = _correlation(
            demand[: len(demand) - lag_samples] if lag_samples else demand,
            response[lag_samples:] if lag_samples else response,
        )
        if correlation is not None and (
            best_correlation is None or abs(correlation) > abs(best_correlation)
        ):
            best_lag_samples = lag_samples
            best_correlation = correlation
    return {
        "lag_s": best_lag_samples * step_s if best_correlation is not None else None,
        "correlation": best_correlation,
    }


def analyze_trace(
    path: Path,
    *,
    min_distance_m: float = 7000.0,
    max_distance_m: float = 16000.0,
    max_lag_s: float = 20.0,
) -> dict[str, Any]:
    samples: list[dict[str, float]] = []
    final_axis_samples = 0
    competing_source_samples = 0
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            state = row.get("state", {})
            guidance = row.get("guidance", {})
            time_s = _finite(row.get("sim_time_s"))
            distance_m = _finite(state.get("distance_to_threshold_m"))
            demand_deg = _finite(guidance.get("lateral_target_heading_error_deg"))
            roll_deg = _finite(state.get("roll_deg"))
            lateral_m = _finite(state.get("lateral_deviation_m"))
            if (
                time_s is None
                or distance_m is None
                or demand_deg is None
                or roll_deg is None
                or lateral_m is None
                or not min_distance_m <= distance_m <= max_distance_m
            ):
                continue
            samples.append(
                {
                    "time_s": time_s,
                    "distance_m": distance_m,
                    "demand_deg": demand_deg,
                    "roll_deg": roll_deg,
                    "lateral_m": lateral_m,
                }
            )
            final_axis = _finite(guidance.get("final_axis_convergence_active"))
            localizer_angle = _finite(guidance.get("localizer_intercept_angle_deg"))
            axis_angle = _finite(guidance.get("final_axis_convergence_intercept_angle_deg"))
            if final_axis and final_axis > 0.5:
                final_axis_samples += 1
                if (
                    localizer_angle is not None
                    and axis_angle is not None
                    and localizer_angle * axis_angle < 0.0
                ):
                    competing_source_samples += 1

    step_s = _median_step_s(samples)
    if step_s is None or len(samples) < 12:
        return {
            "schema_version": 1,
            "trace": str(path),
            "sample_count": len(samples),
            "diagnosis": "insufficient_lateral_trace",
        }

    demand = [sample["demand_deg"] for sample in samples]
    roll = [sample["roll_deg"] for sample in samples]
    closure_rate: list[float] = []
    closure_demand: list[float] = []
    for previous, current in zip(samples, samples[1:]):
        dt_s = current["time_s"] - previous["time_s"]
        if dt_s <= 1e-4:
            continue
        closure_rate.append((abs(previous["lateral_m"]) - abs(current["lateral_m"])) / dt_s)
        closure_demand.append(previous["demand_deg"])

    roll_delay = _lag_scan(demand, roll, step_s, max_lag_s)
    closure_delay = _lag_scan(closure_demand, closure_rate, step_s, max_lag_s)
    competing_ratio = competing_source_samples / final_axis_samples if final_axis_samples else 0.0
    correlation = roll_delay["correlation"]
    if correlation is None or abs(correlation) < 0.25:
        diagnosis = "weak_demand_to_roll_observability"
    elif roll_delay["lag_s"] is not None and roll_delay["lag_s"] > 6.0:
        diagnosis = "material_lateral_roll_delay"
    elif competing_ratio >= 0.25:
        diagnosis = "final_axis_localizer_direction_conflict"
    else:
        diagnosis = "no_material_lateral_delay_or_source_conflict"

    return {
        "schema_version": 1,
        "trace": str(path),
        "sample_count": len(samples),
        "distance_window_m": {"min": min_distance_m, "max": max_distance_m},
        "median_step_s": step_s,
        "roll_response": roll_delay,
        "xte_closure_response": closure_delay,
        "final_axis_samples": final_axis_samples,
        "final_axis_localizer_opposite_direction_samples": competing_source_samples,
        "final_axis_localizer_opposite_direction_ratio": competing_ratio,
        "diagnosis": diagnosis,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Measure lateral response delay from controller_ticks.jsonl.")
    parser.add_argument("trace")
    parser.add_argument("--min-distance-m", type=float, default=7000.0)
    parser.add_argument("--max-distance-m", type=float, default=16000.0)
    parser.add_argument("--max-lag-s", type=float, default=20.0)
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    result = analyze_trace(
        Path(args.trace),
        min_distance_m=args.min_distance_m,
        max_distance_m=args.max_distance_m,
        max_lag_s=args.max_lag_s,
    )
    out_path = Path(args.out) if args.out else Path(args.trace).with_name("lateral_response_delay.json")
    out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
