"""Offline-only reduced-order review for stationary pitch-pulse traces.

Fits a discrete first-order model of pitch rate from held pre/pulse/post
windows and evaluates it leave-one-replica-out.  This is evidence for a later
engineering review only: it cannot produce a causal conclusion, K label, PID
change, or live command.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

try:
    from scripts.analyze_stationary_system_id import analyze_records, load_records
except ModuleNotFoundError:  # Direct `python scripts/...` execution on Windows.
    from analyze_stationary_system_id import analyze_records, load_records


STAGES = {"prehold", "pulse", "posthold"}


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _input_kind(records: list[dict[str, Any]]) -> str | None:
    """Return one declared input unit for a trace, rejecting mixed evidence."""
    kinds = {
        "sidestick_ratio"
        if bool((record.get("guidance") or {}).get("system_id_direct_yoke_pulse_window_requested"))
        else "pitch_command_deg"
        for record in records
        if (record.get("guidance") or {}).get("system_id_pitch_pulse_experiment_stage") in STAGES
    }
    return next(iter(kinds)) if len(kinds) == 1 else None


def _window(records: list[dict[str, Any]], input_kind: str) -> list[tuple[float, float, float]]:
    rows: list[tuple[float, float, float]] = []
    for record in records:
        guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        if guidance.get("system_id_pitch_pulse_experiment_stage") not in STAGES:
            continue
        time_s = _finite(record.get("sim_time_s"))
        q_deg_s = _finite(state.get("q_deg_s"))
        delta = _finite(
            guidance.get("system_id_direct_yoke_pulse_delta_ratio")
            if input_kind == "sidestick_ratio"
            else guidance.get("system_id_pitch_pulse_delta_deg")
        )
        if None not in (time_s, q_deg_s, delta):
            rows.append((time_s, q_deg_s, delta))
    return rows


def _solve_3x3(matrix: list[list[float]], vector: list[float]) -> tuple[list[float], float] | None:
    augmented = [row[:] + [value] for row, value in zip(matrix, vector)]
    pivots: list[float] = []
    for column in range(3):
        pivot_row = max(range(column, 3), key=lambda index: abs(augmented[index][column]))
        pivot = augmented[pivot_row][column]
        if abs(pivot) < 1e-12:
            return None
        augmented[column], augmented[pivot_row] = augmented[pivot_row], augmented[column]
        pivots.append(abs(pivot))
        divisor = augmented[column][column]
        for index in range(column + 1, 3):
            scale = augmented[index][column] / divisor
            for offset in range(column, 4):
                augmented[index][offset] -= scale * augmented[column][offset]
    result = [0.0, 0.0, 0.0]
    for index in range(2, -1, -1):
        result[index] = (
            augmented[index][3] - sum(augmented[index][column] * result[column] for column in range(index + 1, 3))
        ) / augmented[index][index]
    return result, max(pivots) / min(pivots)


def _fit_first_order(traces: list[list[tuple[float, float, float]]], input_kind: str) -> dict[str, Any] | None:
    samples: list[tuple[float, float, float]] = []
    for trace in traces:
        samples.extend(trace)
    rows: list[tuple[list[float], float]] = []
    for trace in traces:
        for (time_s, q_deg_s, input_delta), (next_time_s, next_q_deg_s, _) in zip(trace, trace[1:]):
            if not math.isfinite(next_time_s - time_s) or next_time_s <= time_s:
                continue
            rows.append(([1.0, q_deg_s, input_delta], next_q_deg_s))
    if len(rows) < 6:
        return None
    matrix = [[0.0] * 3 for _ in range(3)]
    vector = [0.0] * 3
    for features, target in rows:
        for left in range(3):
            vector[left] += features[left] * target
            for right in range(3):
                matrix[left][right] += features[left] * features[right]
    solved = _solve_3x3(matrix, vector)
    if solved is None:
        return None
    coefficients, pivot_ratio = solved
    residuals = [target - sum(value * coefficient for value, coefficient in zip(features, coefficients)) for features, target in rows]
    result = {
        "sample_count": len(rows),
        "intercept_deg_s": coefficients[0],
        "q_state_coefficient": coefficients[1],
        "input_coefficient": coefficients[2],
        "input_unit": input_kind,
        "normal_equation_pivot_ratio": pivot_ratio,
        "fit_rmse_deg_s": math.sqrt(sum(value * value for value in residuals) / len(residuals)),
        "input_levels": sorted({round(delta, 9) for _, _, delta in samples}),
    }
    if input_kind == "sidestick_ratio":
        result["pulse_delta_coefficient_deg_s_per_sidestick_ratio"] = coefficients[2]
        result["input_levels_sidestick_ratio"] = result["input_levels"]
    else:
        result["pulse_delta_coefficient_deg_s_per_deg"] = coefficients[2]
        result["input_levels_deg"] = result["input_levels"]
    return result


def _predict_error(model: dict[str, Any], trace: list[tuple[float, float, float]]) -> dict[str, float] | None:
    pairs = [
        ((q_deg_s, delta_deg), next_q_deg_s)
        for (_, q_deg_s, delta_deg), (next_time_s, next_q_deg_s, _) in zip(trace, trace[1:])
        if next_time_s > 0.0
    ]
    if not pairs:
        return None
    predictions = [
        float(model["intercept_deg_s"])
        + float(model["q_state_coefficient"]) * q_deg_s
        + float(model["input_coefficient"]) * delta_deg
        for (q_deg_s, delta_deg), _ in pairs
    ]
    targets = [target for _, target in pairs]
    squared_error = sum((prediction - target) ** 2 for prediction, target in zip(predictions, targets))
    mean_target = sum(targets) / len(targets)
    total_variance = sum((target - mean_target) ** 2 for target in targets)
    return {
        "sample_count": len(targets),
        "rmse_deg_s": math.sqrt(squared_error / len(targets)),
        "r2": 1.0 - squared_error / total_variance if total_variance > 1e-12 else math.nan,
    }


def review_traces(traces: list[tuple[Path, list[dict[str, Any]]]], *, min_replicas: int = 3) -> dict[str, Any]:
    required = max(int(min_replicas), 1)
    reasons: list[str] = []
    prepared: list[dict[str, Any]] = []
    for path, records in traces:
        analysis = analyze_records(records)
        input_kind = _input_kind(records)
        window = _window(records, input_kind) if input_kind is not None else []
        trace_reasons = list(analysis["rejection_reasons"])
        if input_kind is None:
            trace_reasons.append("missing_or_mixed_input_unit")
        if len(window) < 6:
            trace_reasons.append("insufficient_finite_window_samples")
        if trace_reasons:
            reasons.append(f"trace_rejected:{path.name}")
        prepared.append(
            {
                "path": str(path),
                "analysis": analysis,
                "input_kind": input_kind,
                "window": window,
                "rejection_reasons": trace_reasons,
            }
        )
    paths = [str(path.resolve()) for path, _ in traces]
    if len(traces) < required:
        reasons.append("insufficient_replicas")
    if len(set(paths)) != len(paths):
        reasons.append("trace_path_not_unique")
    eligible = [entry for entry in prepared if not entry["rejection_reasons"]]
    input_kinds = {entry["input_kind"] for entry in eligible}
    if len(input_kinds) > 1:
        reasons.append("mixed_input_units")
    input_kind = next(iter(input_kinds)) if len(input_kinds) == 1 else None
    model: dict[str, Any] | None = None
    holdouts: list[dict[str, Any]] = []
    if len(eligible) >= required and not reasons and input_kind is not None:
        for index, entry in enumerate(eligible):
            fitted = _fit_first_order([other["window"] for other in eligible if other is not entry], input_kind)
            if fitted is None:
                reasons.append("model_fit_singular_or_insufficient")
                break
            prediction = _predict_error(fitted, entry["window"])
            if prediction is None:
                reasons.append("holdout_prediction_missing")
                break
            holdouts.append({"holdout_path": entry["path"], "model": fitted, "holdout": prediction})
        model = _fit_first_order([entry["window"] for entry in eligible], input_kind)
        if model is None:
            reasons.append("aggregate_model_fit_singular_or_insufficient")

    numerical_checks = bool(model) and float(model["normal_equation_pivot_ratio"]) <= 1_000_000.0
    holdout_checks = bool(holdouts) and all(math.isfinite(float(item["holdout"]["rmse_deg_s"])) for item in holdouts)
    review_passed = not reasons and numerical_checks and holdout_checks
    if model and not numerical_checks:
        reasons.append("normal_equation_ill_conditioned")
    if holdouts and not holdout_checks:
        reasons.append("holdout_residual_nonfinite")
    return {
        "schema_version": 1,
        "kind": "offline_stationary_reduced_order_first_order_pitch_rate_review",
        "model_kind": (
            "q_next = intercept + a*q + b*sidestick_delta_ratio"
            if input_kind == "sidestick_ratio"
            else "q_next = intercept + a*q + b*pitch_command_delta_deg"
        ),
        "input_unit": input_kind,
        "replicas_required": required,
        "replicas_provided": len(traces),
        "traces": [
            {
                "path": entry["path"],
                "input_unit": entry["input_kind"],
                "window_sample_count": len(entry["window"]),
                "eligible": not entry["rejection_reasons"],
                "rejection_reasons": entry["rejection_reasons"],
            }
            for entry in prepared
        ],
        "aggregate_model": model,
        "leave_one_replica_out": holdouts,
        "offline_model_fit_review_passed": review_passed,
        "rejection_reasons": reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "analysis_limit": (
            "This first-order fit is an offline residual and identifiability review only. It cannot "
            "authorize a causal conclusion, PID/K change, label, baseline update, or live switch."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-replicas", type=int, default=3)
    args = parser.parse_args()
    result = review_traces([(path, load_records(path)) for path in args.ticks], min_replicas=args.min_replicas)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
