from __future__ import annotations

"""Cross-validate an APPROACH vertical-state observer from saved controller ticks.

The observer is deliberately an offline diagnostic.  It estimates whether a
small discrete model can forecast the next vertical-speed sample from measured
vertical state.  It does *not* emit a controller profile or authorize a PID
change: closed-loop, sign-asymmetric flight dynamics require a separate review
and live safety screen.
"""

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


FEATURE_SETS = {
    "pitch_state_only": (
        "bias",
        "vertical_speed_mps",
        "pitch_deg",
    ),
    "pitch_state": (
        "bias",
        "vertical_speed_mps",
        "pitch_deg",
        "target_vs_mps",
    ),
    "pitch_rate_augmented": (
        "bias",
        "vertical_speed_mps",
        "q_deg_s",
        "pitch_deg",
        "target_vs_mps",
    ),
}


def _number(value: Any) -> float | None:
    if isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        value = json.loads(line)
        if isinstance(value, dict):
            rows.append(value)
    return rows


def _target_vs(record: dict[str, Any]) -> float | None:
    guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
    for key in (
        "glideslope_target_vs_mps",
        "glideslope_ils_target_vs_mps",
        "glideslope_geometric_target_vs_mps",
    ):
        value = _number(guidance.get(key))
        if value is not None:
            return value
    return None


def load_approach_rows(path: Path) -> list[dict[str, float]]:
    """Load contiguous APPROACH rows that expose all observer measurements."""
    rows: list[dict[str, float]] = []
    for sample_index, record in enumerate(_read_jsonl(path)):
        if record.get("phase") != "APPROACH":
            continue
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        values = {
            "vertical_speed_mps": _number(state.get("vertical_speed_mps")),
            "q_deg_s": _number(state.get("q_deg_s")),
            "pitch_deg": _number(state.get("pitch_deg")),
            "target_vs_mps": _target_vs(record),
        }
        if any(value is None for value in values.values()):
            continue
        row = {"sample_index": float(sample_index), **{key: float(value) for key, value in values.items()}}
        sim_time_s = _number(record.get("sim_time_s"))
        if sim_time_s is None:
            sim_time_s = _number(state.get("sim_time_s"))
        if sim_time_s is not None:
            row["sim_time_s"] = sim_time_s
        rows.append(row)
    return rows


def _solve_ridge(
    features: list[list[float]], targets: list[float], ridge: float, feature_names: tuple[str, ...]
) -> list[float] | None:
    width = len(feature_names)
    if len(features) < width + 2:
        return None
    normal = [[0.0] * width for _ in range(width)]
    rhs = [0.0] * width
    for row, target in zip(features, targets):
        for left in range(width):
            rhs[left] += row[left] * target
            for right in range(width):
                normal[left][right] += row[left] * row[right]
    for index in range(width):
        normal[index][index] += max(0.0, ridge)
    for pivot in range(width):
        best = max(range(pivot, width), key=lambda row: abs(normal[row][pivot]))
        if abs(normal[best][pivot]) < 1e-9:
            return None
        normal[pivot], normal[best] = normal[best], normal[pivot]
        rhs[pivot], rhs[best] = rhs[best], rhs[pivot]
        scale = normal[pivot][pivot]
        normal[pivot] = [value / scale for value in normal[pivot]]
        rhs[pivot] /= scale
        for row in range(width):
            if row == pivot:
                continue
            factor = normal[row][pivot]
            normal[row] = [value - factor * source for value, source in zip(normal[row], normal[pivot])]
            rhs[row] -= factor * rhs[pivot]
    return rhs


def _transitions(
    rows: list[dict[str, float]],
    *,
    feature_names: tuple[str, ...],
    horizon_s: float,
    fallback_sample_hz: float,
) -> tuple[list[list[float]], list[float], list[float]]:
    """Create forward transitions at a physical horizon, not merely one tick."""
    features: list[list[float]] = []
    targets: list[float] = []
    elapsed: list[float] = []
    minimum_horizon_s = max(0.0, horizon_s)
    for start_index, current in enumerate(rows[:-1]):
        start_time_s = current.get("sim_time_s")
        following = None
        following_elapsed_s = None
        for candidate in rows[start_index + 1 :]:
            if start_time_s is not None and candidate.get("sim_time_s") is not None:
                candidate_elapsed_s = candidate["sim_time_s"] - start_time_s
            else:
                candidate_elapsed_s = (candidate["sample_index"] - current["sample_index"]) / fallback_sample_hz
            if candidate_elapsed_s + 1e-9 >= minimum_horizon_s:
                following = candidate
                following_elapsed_s = candidate_elapsed_s
                break
        if following is None or following_elapsed_s is None:
            continue
        features.append([1.0] + [current[name] for name in feature_names[1:]])
        targets.append(following["vertical_speed_mps"])
        elapsed.append(following_elapsed_s)
    return features, targets, elapsed


def _metrics(
    coefficients: list[float] | None, features: list[list[float]], targets: list[float], elapsed: list[float]
) -> dict[str, Any]:
    horizon_summary = {
        "median": statistics.median(elapsed) if elapsed else None,
        "min": min(elapsed) if elapsed else None,
        "max": max(elapsed) if elapsed else None,
    }
    if coefficients is None:
        return {
            "transition_count": len(targets),
            "forecast_horizon_s": horizon_summary,
            "identifiable": False,
            "reason": "insufficient_or_singular",
        }
    predictions = [sum(weight * value for weight, value in zip(coefficients, row)) for row in features]
    mean_target = statistics.fmean(targets) if targets else 0.0
    residual_sum = sum((target - predicted) ** 2 for target, predicted in zip(targets, predictions))
    total_sum = sum((target - mean_target) ** 2 for target in targets)
    return {
        "transition_count": len(targets),
        "forecast_horizon_s": horizon_summary,
        "identifiable": True,
        "rmse_mps": math.sqrt(residual_sum / len(targets)) if targets else None,
        "r2": None if total_sum <= 1e-12 else 1.0 - residual_sum / total_sum,
        "mean_prediction_error_mps": statistics.fmean(predicted - target for target, predicted in zip(targets, predictions)) if targets else None,
    }


def _analyze_feature_set(
    traces: list[dict[str, Any]],
    *,
    feature_names: tuple[str, ...],
    ridge: float,
    horizon_s: float,
    fallback_sample_hz: float,
) -> dict[str, Any]:
    per_trace = []
    for trace in traces:
        features, targets, elapsed = _transitions(
            trace["rows"],
            feature_names=feature_names,
            horizon_s=horizon_s,
            fallback_sample_hz=fallback_sample_hz,
        )
        coefficients = _solve_ridge(features, targets, ridge, feature_names)
        report = _metrics(coefficients, features, targets, elapsed)
        report.update({
            "telemetry": trace["telemetry"],
            "approach_rows": len(trace["rows"]),
            "in_sample_coefficients": dict(zip(feature_names, coefficients)) if coefficients else None,
        })
        per_trace.append(report)

    leave_one_out = []
    for held_out_index, held_out in enumerate(traces):
        training_features: list[list[float]] = []
        training_targets: list[float] = []
        for index, trace in enumerate(traces):
            if index == held_out_index:
                continue
            features, targets, _ = _transitions(
                trace["rows"],
                feature_names=feature_names,
                horizon_s=horizon_s,
                fallback_sample_hz=fallback_sample_hz,
            )
            training_features.extend(features)
            training_targets.extend(targets)
        held_out_features, held_out_targets, held_out_elapsed = _transitions(
            held_out["rows"],
            feature_names=feature_names,
            horizon_s=horizon_s,
            fallback_sample_hz=fallback_sample_hz,
        )
        coefficients = _solve_ridge(training_features, training_targets, ridge, feature_names)
        report = _metrics(coefficients, held_out_features, held_out_targets, held_out_elapsed)
        report.update({
            "held_out_telemetry": held_out["telemetry"],
            "training_transition_count": len(training_targets),
            "coefficients": dict(zip(feature_names, coefficients)) if coefficients else None,
        })
        leave_one_out.append(report)

    valid_loo = [entry for entry in leave_one_out if entry.get("identifiable")]
    coefficient_signs = {}
    for name in feature_names[1:]:
        values = [entry["coefficients"][name] for entry in valid_loo if entry.get("coefficients")]
        coefficient_signs[name] = {
            "values": values,
            "sign_stable": bool(values) and (all(value >= 0.0 for value in values) or all(value <= 0.0 for value in values)),
        }
    return {
        "feature_names": list(feature_names),
        "traces": per_trace,
        "leave_one_out": leave_one_out,
        "summary": {
            "trace_count": len(traces),
            "identifiable_leave_one_out_count": len(valid_loo),
            "leave_one_out_rmse_mps_median": statistics.median(
                [entry["rmse_mps"] for entry in valid_loo if entry.get("rmse_mps") is not None]
            ) if valid_loo else None,
            "leave_one_out_r2_median": statistics.median(
                [entry["r2"] for entry in valid_loo if entry.get("r2") is not None]
            ) if valid_loo else None,
        },
        "leave_one_out_coefficient_signs": coefficient_signs,
    }
def analyze_paths(
    paths: list[Path], *, ridge: float = 0.01, horizon_s: float = 0.5, fallback_sample_hz: float = 20.0
) -> dict[str, Any]:
    """Fit pooled models and score each held-out trace without approving use."""
    traces = [{"telemetry": str(path), "rows": load_approach_rows(path)} for path in paths]
    models = {
        name: _analyze_feature_set(
            traces,
            feature_names=feature_names,
            ridge=ridge,
            horizon_s=horizon_s,
            fallback_sample_hz=fallback_sample_hz,
        )
        for name, feature_names in FEATURE_SETS.items()
    }
    legacy = models["pitch_rate_augmented"]
    return {
        "schema_version": 1,
        "kind": "offline_approach_vs_observer_cross_validation",
        "purpose": "observer_design_evidence_only_not_a_controller_config",
        "feature_names": list(FEATURE_SETS["pitch_rate_augmented"]),
        "ridge": ridge,
        "requested_forecast_horizon_s": horizon_s,
        "fallback_sample_hz": fallback_sample_hz,
        "traces": legacy["traces"],
        "leave_one_out": legacy["leave_one_out"],
        "summary": legacy["summary"],
        "candidate_models": models,
        "authorizations": {
            "observer_design_ready": False,
            "causal_observer_enabled": False,
            "pid_retune_allowed": False,
            "training_label_allowed": False,
        },
        "limitations": [
            "This is a fixed-trajectory forecast and not a closed-loop flight-dynamics simulation.",
            "The model intentionally contains no symmetric-control assumption or PID multiplier.",
            "A separate sign-conditioned and held-out review is required before any live observer experiment.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--ridge", type=float, default=0.01)
    parser.add_argument("--horizon-s", type=float, default=0.5)
    parser.add_argument("--fallback-sample-hz", type=float, default=20.0)
    args = parser.parse_args()
    report = analyze_paths(
        args.telemetry,
        ridge=args.ridge,
        horizon_s=args.horizon_s,
        fallback_sample_hz=args.fallback_sample_hz,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
