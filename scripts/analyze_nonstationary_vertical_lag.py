"""Estimate descriptive target-VS to measured-VS lag from controller ticks.

The result is read-only observer evidence.  It cannot tune PID gains or alter
the live controller because the trace remains a closed-loop approach.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


def _number(value: object) -> float | None:
    return (
        float(value)
        if isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
        else None
    )


def _records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def filter_records(
    records: list[dict[str, Any]],
    *,
    phases: set[str] | None = None,
    min_distance_m: float | None = None,
    max_distance_m: float | None = None,
) -> list[dict[str, Any]]:
    """Select one declared flight segment before computing a descriptive lag.

    A full closed-loop episode mixes intercept, final tracking, and flare.  A
    segment filter keeps the observer report tied to the part of the approach
    being diagnosed without changing the observer's non-causal status.
    """
    normalized_phases = {phase.upper() for phase in phases} if phases else None
    selected: list[dict[str, Any]] = []
    for record in records:
        phase = record.get("phase")
        if normalized_phases is not None:
            if not isinstance(phase, str) or phase.upper() not in normalized_phases:
                continue
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        distance_m = _number(state.get("distance_to_threshold_m"))
        if min_distance_m is not None and (distance_m is None or distance_m < min_distance_m):
            continue
        if max_distance_m is not None and (distance_m is None or distance_m > max_distance_m):
            continue
        selected.append(record)
    return selected


def _vertical_samples(records: list[dict[str, Any]]) -> list[tuple[float, float, float]]:
    samples: list[tuple[float, float, float]] = []
    for record in records:
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
        time_s = _number(record.get("sim_time_s"))
        actual = _number(state.get("vertical_speed_mps"))
        target = _number(guidance.get("glideslope_target_vs_mps"))
        if time_s is not None and actual is not None and target is not None:
            samples.append((time_s, target, actual))
    return samples


def _sample_interval(samples: list[tuple[float, float, float]]) -> float | None:
    deltas = [b[0] - a[0] for a, b in zip(samples, samples[1:]) if b[0] > a[0]]
    if not deltas:
        return None
    dt = statistics.median(deltas)
    return dt if math.isfinite(dt) and dt > 0.0 else None


def analyze_records(records: list[dict[str, Any]], *, max_lag_s: float = 3.0) -> dict[str, Any]:
    samples = _vertical_samples(records)
    if len(samples) < 20:
        return {"available": False, "reason": "insufficient_target_vs_samples", "sample_count": len(samples), "pid_retune_allowed": False}
    dt = _sample_interval(samples)
    if dt is None:
        return {"available": False, "reason": "invalid_sample_interval", "sample_count": len(samples), "pid_retune_allowed": False}
    max_steps = max(0, int(max_lag_s / dt))
    candidates: list[dict[str, float]] = []
    for steps in range(max_steps + 1):
        errors = [abs(samples[index][2] - samples[index - steps][1]) for index in range(steps, len(samples))]
        if len(errors) >= 20:
            candidates.append({"lag_s": steps * dt, "mae_mps": statistics.fmean(errors), "sample_count": len(errors)})
    if not candidates:
        return {"available": False, "reason": "insufficient_lag_candidates", "sample_count": len(samples), "pid_retune_allowed": False}
    best = min(candidates, key=lambda item: item["mae_mps"])
    best_at_search_boundary = bool(candidates) and best["lag_s"] >= candidates[-1]["lag_s"] - (dt / 2.0)
    lag_estimate_status = "censored_at_search_limit" if best_at_search_boundary else "descriptive_in_window_match"
    return {
        "available": True,
        "kind": "nonstationary_vertical_lag_observer_diagnostic",
        "sample_count": len(samples),
        "median_dt_s": dt,
        "best_target_to_actual_lag_s": best["lag_s"],
        "best_mae_mps": best["mae_mps"],
        "best_at_search_boundary": best_at_search_boundary,
        "lag_estimate_status": lag_estimate_status,
        "lag_candidates": candidates,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": "Closed-loop nonstationary diagnostic only; it is an observer feature, not a plant model or PID label. A search-boundary optimum is censored evidence, not an identified delay.",
    }


def analyze_detrended_local_residual_lag(
    records: list[dict[str, Any]], *, max_lag_s: float = 3.0, detrend_window_s: float = 2.0, min_target_residual_std_mps: float = 0.03
) -> dict[str, Any]:
    """Compare causal local residuals, rejecting traces without excitation.

    Removing a local moving mean prevents the ordinary descent trend from being
    reported as a plant delay.  This is still observer evidence only: closed-
    loop target and response remain coupled.
    """
    samples = _vertical_samples(records)
    if len(samples) < 30:
        return {"available": False, "reason": "insufficient_target_vs_samples", "sample_count": len(samples), "pid_retune_allowed": False}
    dt = _sample_interval(samples)
    if dt is None:
        return {"available": False, "reason": "invalid_sample_interval", "sample_count": len(samples), "pid_retune_allowed": False}
    detrend_steps = max(2, int(detrend_window_s / dt))
    if len(samples) < detrend_steps + 20:
        return {"available": False, "reason": "insufficient_detrend_window_samples", "sample_count": len(samples), "pid_retune_allowed": False}
    residuals: list[tuple[float, float, float]] = []
    for index in range(detrend_steps, len(samples)):
        target_mean = statistics.fmean(item[1] for item in samples[index - detrend_steps : index])
        actual_mean = statistics.fmean(item[2] for item in samples[index - detrend_steps : index])
        residuals.append((samples[index][0], samples[index][1] - target_mean, samples[index][2] - actual_mean))
    target_std = statistics.pstdev(item[1] for item in residuals)
    actual_std = statistics.pstdev(item[2] for item in residuals)
    if target_std < min_target_residual_std_mps:
        return {
            "available": False,
            "reason": "insufficient_target_excitation_after_detrending",
            "sample_count": len(samples),
            "residual_sample_count": len(residuals),
            "target_residual_std_mps": target_std,
            "actual_residual_std_mps": actual_std,
            "minimum_target_residual_std_mps": min_target_residual_std_mps,
            "pid_retune_allowed": False,
        }
    max_steps = max(0, int(max_lag_s / dt))
    candidates: list[dict[str, float]] = []
    for steps in range(max_steps + 1):
        errors = [abs(residuals[index][2] - residuals[index - steps][1]) for index in range(steps, len(residuals))]
        if len(errors) >= 20:
            candidates.append({"lag_s": steps * dt, "mae_mps": statistics.fmean(errors), "sample_count": len(errors)})
    if not candidates:
        return {"available": False, "reason": "insufficient_lag_candidates", "sample_count": len(samples), "pid_retune_allowed": False}
    best = min(candidates, key=lambda item: item["mae_mps"])
    best_at_search_boundary = best["lag_s"] >= candidates[-1]["lag_s"] - (dt / 2.0)
    return {
        "available": True,
        "kind": "detrended_local_vertical_residual_lag_observer_diagnostic",
        "sample_count": len(samples),
        "residual_sample_count": len(residuals),
        "median_dt_s": dt,
        "detrend_window_s": detrend_steps * dt,
        "target_residual_std_mps": target_std,
        "actual_residual_std_mps": actual_std,
        "minimum_target_residual_std_mps": min_target_residual_std_mps,
        "best_target_to_actual_lag_s": best["lag_s"],
        "best_mae_mps": best["mae_mps"],
        "best_at_search_boundary": best_at_search_boundary,
        "lag_estimate_status": "censored_at_search_limit" if best_at_search_boundary else "descriptive_local_residual_match",
        "lag_candidates": candidates,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": "Detrended local residual observer only; excitation and lag are descriptive under a closed-loop controller, never a PID label or plant-model proof.",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--max-lag-s", type=float, default=3.0)
    parser.add_argument(
        "--phase",
        action="append",
        help="Restrict analysis to a flight phase; repeat for more than one phase.",
    )
    parser.add_argument("--min-distance-m", type=float)
    parser.add_argument("--max-distance-m", type=float)
    args = parser.parse_args()
    phases = {str(phase).upper() for phase in (args.phase or [])}
    records = filter_records(
        _records(args.ticks),
        phases=phases or None,
        min_distance_m=args.min_distance_m,
        max_distance_m=args.max_distance_m,
    )
    report = analyze_records(records, max_lag_s=max(0.0, args.max_lag_s))
    report["detrended_local_residual"] = analyze_detrended_local_residual_lag(records, max_lag_s=max(0.0, args.max_lag_s))
    report["selection"] = {
        "phases": sorted(phases) or None,
        "min_distance_m": args.min_distance_m,
        "max_distance_m": args.max_distance_m,
        "record_count": len(records),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "available": report["available"]}))


if __name__ == "__main__":
    main()
