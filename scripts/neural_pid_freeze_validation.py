from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PREDICTIONS = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_predictions.jsonl"
DEFAULT_EVALUATION = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_metrics.json"
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "freeze_validation.json"
DEFAULT_OUT_MD = DEFAULT_OUT_JSON.with_suffix(".md")


def _read_json(path: Path, default: Any = None) -> Any:
    if not path.exists():
        return default
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            payload = json.loads(line)
            if isinstance(payload, dict):
                rows.append(payload)
    return rows


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _number(value: Any, default: float | None = None) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return default


def _is_unseen_row(row: dict[str, Any]) -> bool:
    scenario = str(row.get("scenario_name") or "").lower()
    validation = str(row.get("validation_category") or "").lower()
    layer = str(row.get("dataset_layer") or "").lower()
    return (
        "holdout" in scenario
        or "unseen" in scenario
        or "holdout" in validation
        or "unseen" in validation
        or "holdout" in layer
        or "unseen" in layer
    )


def _target_scales(evaluation: dict[str, Any], rows: list[dict[str, Any]]) -> dict[str, float]:
    per_target = (
        (((evaluation.get("all") or {}).get("model") or {}).get("per_target"))
        if isinstance(evaluation, dict)
        else None
    )
    scales: dict[str, float] = {}
    if isinstance(per_target, dict):
        for key, payload in per_target.items():
            if isinstance(payload, dict):
                scale = _number(payload.get("target_std"))
                if scale is not None and scale > 1e-9:
                    scales[str(key)] = scale

    if scales:
        return scales

    target_keys = sorted(
        {
            str(key)
            for row in rows
            for key in (row.get("target") if isinstance(row.get("target"), dict) else {}).keys()
        }
    )
    for key in target_keys:
        values = [
            _number((row.get("target") or {}).get(key), 0.0) or 0.0
            for row in rows
            if isinstance(row.get("target"), dict)
        ]
        if len(values) < 2:
            scales[key] = 1.0
            continue
        mean = sum(values) / len(values)
        variance = sum((value - mean) ** 2 for value in values) / len(values)
        scales[key] = max(math.sqrt(variance), 1.0)
    return scales


def _row_errors(row: dict[str, Any], scales: dict[str, float]) -> tuple[dict[str, float], dict[str, float], dict[str, float]]:
    model_error = row.get("absolute_error") if isinstance(row.get("absolute_error"), dict) else {}
    lookup_error = (
        row.get("absolute_error_fault_category_lookup")
        if isinstance(row.get("absolute_error_fault_category_lookup"), dict)
        else {}
    )
    target = row.get("target") if isinstance(row.get("target"), dict) else {}
    keys = sorted(set(scales) | set(model_error) | set(lookup_error) | set(target))

    model: dict[str, float] = {}
    lookup: dict[str, float] = {}
    zero: dict[str, float] = {}
    for key in keys:
        scale = max(float(scales.get(key, 1.0)), 1e-9)
        model[key] = abs(_number(model_error.get(key), 0.0) or 0.0) / scale
        lookup[key] = abs(_number(lookup_error.get(key), 0.0) or 0.0) / scale
        zero[key] = abs(_number(target.get(key), 0.0) or 0.0) / scale
    return model, lookup, zero


def _metrics(rows: list[dict[str, Any]], scales: dict[str, float], error_kind: str) -> dict[str, Any]:
    weighted_abs_sum = 0.0
    weighted_sq_sum = 0.0
    weight_sum = 0.0
    per_target_abs: dict[str, float] = Counter()
    per_target_weights: dict[str, float] = Counter()

    for row in rows:
        weight = _number(row.get("quality_weight"), 1.0) or 1.0
        model, lookup, zero = _row_errors(row, scales)
        errors = {"model": model, "lookup": lookup, "zero": zero}[error_kind]
        if not errors:
            continue
        row_abs = sum(errors.values()) / len(errors)
        row_sq = sum(value * value for value in errors.values()) / len(errors)
        weighted_abs_sum += row_abs * weight
        weighted_sq_sum += row_sq * weight
        weight_sum += weight
        for key, value in errors.items():
            per_target_abs[key] += value * weight
            per_target_weights[key] += weight

    weighted_mae = None if weight_sum <= 1e-12 else weighted_abs_sum / weight_sum
    weighted_rmse = None if weight_sum <= 1e-12 else math.sqrt(weighted_sq_sum / weight_sum)
    return {
        "weighted_normalized_mae": weighted_mae,
        "weighted_normalized_rmse": weighted_rmse,
        "per_target_weighted_normalized_mae": {
            key: per_target_abs[key] / per_target_weights[key]
            for key in sorted(per_target_abs)
            if per_target_weights[key] > 1e-12
        },
    }


def _improvement(model_value: Any, baseline_value: Any) -> float | None:
    model = _number(model_value)
    baseline = _number(baseline_value)
    if model is None or baseline is None or baseline <= 1e-12:
        return None
    return (baseline - model) / baseline


def _check(name: str, passed: bool, observed: Any, required: Any, severity: str = "blocker") -> dict[str, Any]:
    return {
        "name": name,
        "passed": bool(passed),
        "severity": severity,
        "observed": observed,
        "required": required,
    }


def build_freeze_validation(
    predictions_path: Path = DEFAULT_PREDICTIONS,
    evaluation_path: Path = DEFAULT_EVALUATION,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
    min_unseen_rows: int = 20,
    min_unseen_fault_categories: int = 5,
    min_improvement_vs_zero: float = 0.0,
    min_improvement_vs_lookup: float = 0.0,
    max_nearest_train_profile_match_rate: float = 0.25,
) -> dict[str, Any]:
    predictions = _read_jsonl(predictions_path)
    evaluation = _read_json(evaluation_path, {})
    unseen_rows = [row for row in predictions if _is_unseen_row(row)]
    scales = _target_scales(evaluation, predictions)

    model_metrics = _metrics(unseen_rows, scales, "model")
    lookup_metrics = _metrics(unseen_rows, scales, "lookup")
    zero_metrics = _metrics(unseen_rows, scales, "zero")
    fault_counts = Counter(str(row.get("fault_category") or "none") for row in unseen_rows)
    nearest_matches = [
        row
        for row in unseen_rows
        if str(row.get("nearest_train_profile") or "") == str(row.get("actual_best_profile") or "")
    ]
    nearest_match_rate = None if not unseen_rows else len(nearest_matches) / len(unseen_rows)
    zero_improvement_mae = _improvement(
        model_metrics.get("weighted_normalized_mae"),
        zero_metrics.get("weighted_normalized_mae"),
    )
    zero_improvement_rmse = _improvement(
        model_metrics.get("weighted_normalized_rmse"),
        zero_metrics.get("weighted_normalized_rmse"),
    )
    lookup_improvement_mae = _improvement(
        model_metrics.get("weighted_normalized_mae"),
        lookup_metrics.get("weighted_normalized_mae"),
    )
    lookup_improvement_rmse = _improvement(
        model_metrics.get("weighted_normalized_rmse"),
        lookup_metrics.get("weighted_normalized_rmse"),
    )
    lookup_train_categories = (
        ((evaluation.get("fault_category_lookup_baseline") or {}).get("categories") or {})
        if isinstance(evaluation, dict)
        else {}
    )
    lookup_fallback_categories = [
        category for category in sorted(fault_counts) if category not in lookup_train_categories
    ]

    checks = [
        _check("unseen_row_count", len(unseen_rows) >= min_unseen_rows, len(unseen_rows), f">= {min_unseen_rows}"),
        _check(
            "unseen_fault_category_coverage",
            len(fault_counts) >= min_unseen_fault_categories,
            dict(sorted(fault_counts.items())),
            f">= {min_unseen_fault_categories} categories",
        ),
        _check(
            "unseen_model_beats_zero_mae",
            zero_improvement_mae is not None and zero_improvement_mae > min_improvement_vs_zero,
            zero_improvement_mae,
            f"> {min_improvement_vs_zero}",
        ),
        _check(
            "unseen_model_beats_zero_rmse",
            zero_improvement_rmse is not None and zero_improvement_rmse > min_improvement_vs_zero,
            zero_improvement_rmse,
            f"> {min_improvement_vs_zero}",
        ),
        _check(
            "unseen_model_beats_lookup_mae",
            lookup_improvement_mae is not None and lookup_improvement_mae > min_improvement_vs_lookup,
            lookup_improvement_mae,
            f"> {min_improvement_vs_lookup}",
        ),
        _check(
            "unseen_model_beats_lookup_rmse",
            lookup_improvement_rmse is not None and lookup_improvement_rmse > min_improvement_vs_lookup,
            lookup_improvement_rmse,
            f"> {min_improvement_vs_lookup}",
        ),
        _check(
            "unseen_not_profile_lookup",
            nearest_match_rate is not None and nearest_match_rate <= max_nearest_train_profile_match_rate,
            nearest_match_rate,
            f"<= {max_nearest_train_profile_match_rate}",
            severity="warning",
        ),
    ]
    blockers = [check for check in checks if not check["passed"] and check["severity"] == "blocker"]
    warnings = [check for check in checks if not check["passed"] and check["severity"] != "blocker"]
    freeze_allowed = not blockers
    report = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "predictions": _relative(predictions_path),
        "evaluation": _relative(evaluation_path),
        "freeze_allowed": freeze_allowed,
        "adaptation_not_lookup_evidence": freeze_allowed
        and (lookup_improvement_mae is not None and lookup_improvement_mae > min_improvement_vs_lookup)
        and (lookup_improvement_rmse is not None and lookup_improvement_rmse > min_improvement_vs_lookup),
        "thresholds": {
            "min_unseen_rows": min_unseen_rows,
            "min_unseen_fault_categories": min_unseen_fault_categories,
            "min_improvement_vs_zero": min_improvement_vs_zero,
            "min_improvement_vs_lookup": min_improvement_vs_lookup,
            "max_nearest_train_profile_match_rate": max_nearest_train_profile_match_rate,
        },
        "observed": {
            "prediction_rows": len(predictions),
            "unseen_rows": len(unseen_rows),
            "unseen_fault_categories": dict(sorted(fault_counts.items())),
            "lookup_fallback_categories": lookup_fallback_categories,
            "nearest_train_profile_match_count": len(nearest_matches),
            "nearest_train_profile_match_rate": nearest_match_rate,
            "model": model_metrics,
            "zero_correction_baseline": zero_metrics,
            "fault_category_lookup_baseline": lookup_metrics,
            "improvements": {
                "normalized_mae_vs_zero": zero_improvement_mae,
                "normalized_rmse_vs_zero": zero_improvement_rmse,
                "normalized_mae_vs_lookup": lookup_improvement_mae,
                "normalized_rmse_vs_lookup": lookup_improvement_rmse,
            },
        },
        "checks": checks,
        "blockers": blockers,
        "warnings": warnings,
        "next_actions": _next_actions(blockers),
        "notes": [
            "This report is an offline freeze gate for the supervised PIDNN/PPO roadmap.",
            "Freeze is allowed only when unseen/holdout rows prove the model beats both zero correction and fault-category lookup.",
            "The live controller remains classical PID; this report does not enable direct neural control.",
        ],
    }
    _write_json(out_json, report)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(render_markdown(report), encoding="utf-8")
    return report


def _next_actions(blockers: list[dict[str, Any]]) -> list[str]:
    names = {str(blocker.get("name")) for blocker in blockers}
    actions: list[str] = []
    if "unseen_row_count" in names or "unseen_fault_category_coverage" in names:
        actions.append("Collect more accepted holdout/unseen scenario-labels before freezing neural weights.")
    if any(name.startswith("unseen_model_beats_") for name in names):
        actions.append("Do not freeze; improve labels/model or keep neural PID in shadow mode until unseen beats zero and lookup.")
    if not actions:
        actions.append("Prepare a frozen-model manifest, then run live A/B with shielded PID multipliers only.")
    return actions


def _fmt(value: Any, digits: int = 3) -> str:
    number = _number(value)
    if number is None:
        return "n/a"
    return f"{number:.{digits}f}"


def render_markdown(report: dict[str, Any]) -> str:
    observed = report["observed"]
    improvements = observed["improvements"]
    lines = [
        "# Neural-PID Freeze Validation",
        "",
        f"Created: {report['created_at']}",
        "",
        f"- Freeze allowed: `{report['freeze_allowed']}`",
        f"- Adaptation-not-lookup evidence: `{report['adaptation_not_lookup_evidence']}`",
        f"- Unseen rows: `{observed['unseen_rows']}`",
        f"- Unseen fault categories: `{observed['unseen_fault_categories']}`",
        f"- Nearest-train profile match rate: `{_fmt(observed['nearest_train_profile_match_rate'])}`",
        "",
        "## Improvements",
        "",
        f"- MAE vs zero: `{_fmt(improvements['normalized_mae_vs_zero'])}`",
        f"- RMSE vs zero: `{_fmt(improvements['normalized_rmse_vs_zero'])}`",
        f"- MAE vs lookup: `{_fmt(improvements['normalized_mae_vs_lookup'])}`",
        f"- RMSE vs lookup: `{_fmt(improvements['normalized_rmse_vs_lookup'])}`",
        "",
        "## Checks",
        "",
        "| Check | Pass | Observed | Required |",
        "| --- | ---: | --- | --- |",
    ]
    for check in report["checks"]:
        lines.append(
            f"| `{check['name']}` | `{check['passed']}` | `{check['observed']}` | `{check['required']}` |"
        )
    lines.extend(["", "## Next Actions", ""])
    for action in report["next_actions"]:
        lines.append(f"- {action}")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate whether Neural-PID weights can be frozen on unseen/holdout rows.")
    parser.add_argument("--predictions", default=str(DEFAULT_PREDICTIONS))
    parser.add_argument("--evaluation", default=str(DEFAULT_EVALUATION))
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    parser.add_argument("--min-unseen-rows", type=int, default=20)
    parser.add_argument("--min-unseen-fault-categories", type=int, default=5)
    parser.add_argument("--min-improvement-vs-zero", type=float, default=0.0)
    parser.add_argument("--min-improvement-vs-lookup", type=float, default=0.0)
    parser.add_argument("--max-nearest-train-profile-match-rate", type=float, default=0.25)
    args = parser.parse_args()
    report = build_freeze_validation(
        predictions_path=Path(args.predictions),
        evaluation_path=Path(args.evaluation),
        out_json=Path(args.out_json),
        out_md=Path(args.out_md),
        min_unseen_rows=args.min_unseen_rows,
        min_unseen_fault_categories=args.min_unseen_fault_categories,
        min_improvement_vs_zero=args.min_improvement_vs_zero,
        min_improvement_vs_lookup=args.min_improvement_vs_lookup,
        max_nearest_train_profile_match_rate=args.max_nearest_train_profile_match_rate,
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["freeze_allowed"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
