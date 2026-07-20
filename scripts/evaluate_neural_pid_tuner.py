from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.train_neural_pid_tuner import (  # noqa: E402
    DEFAULT_DATASET,
    DEFAULT_OUT_DIR,
    _read_jsonl,
    _relative,
    _row_id,
    _write_json,
    _write_jsonl,
    evaluate_arrays,
    predict_matrix,
    row_to_features,
    row_to_target,
    row_weight,
)


DEFAULT_MODEL = DEFAULT_OUT_DIR / "model.json"


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _fmt(value: Any, digits: int = 3) -> str:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return f"{float(value):.{digits}f}"
    return "n/a"


def _improvement(model_value: float, baseline_value: float) -> float | None:
    if not math.isfinite(model_value) or not math.isfinite(baseline_value) or baseline_value <= 1e-12:
        return None
    return (baseline_value - model_value) / baseline_value


def _top_targets(metrics: dict[str, Any], limit: int = 8) -> list[tuple[str, dict[str, Any]]]:
    per_target = metrics.get("per_target") if isinstance(metrics.get("per_target"), dict) else {}
    items = [
        (name, payload)
        for name, payload in per_target.items()
        if isinstance(payload, dict)
    ]
    return sorted(items, key=lambda item: float(item[1].get("weighted_mae", 0.0)), reverse=True)[:limit]


def _nearest_profile_predictions(
    y_train: np.ndarray,
    train_profiles: list[str],
    y_pred: np.ndarray,
) -> list[str]:
    predictions: list[str] = []
    for pred in y_pred:
        distances = np.mean((y_train - pred) ** 2, axis=1)
        predictions.append(train_profiles[int(np.argmin(distances))])
    return predictions


def _fault_category(row: dict[str, Any]) -> str:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    return str(conditions.get("fault_category") or "none")


def _weighted_mean(values: np.ndarray, weights: np.ndarray) -> np.ndarray:
    if values.size == 0:
        return np.zeros((0,), dtype=float)
    weight_sum = float(weights.sum())
    if weight_sum <= 1e-12:
        return np.mean(values, axis=0)
    return np.average(values, axis=0, weights=weights)


def _fault_category_lookup_predictions(
    rows: list[dict[str, Any]],
    y: np.ndarray,
    weights: np.ndarray,
    is_train: np.ndarray,
) -> tuple[np.ndarray, dict[str, Any]]:
    train_y = y[is_train]
    train_weights = weights[is_train]
    global_mean = _weighted_mean(train_y, train_weights) if len(train_y) else np.zeros(y.shape[1], dtype=float)

    category_means: dict[str, np.ndarray] = {}
    category_counts: Counter[str] = Counter()
    for category in sorted({_fault_category(row) for row in rows}):
        mask = np.asarray([train and _fault_category(row) == category for row, train in zip(rows, is_train)], dtype=bool)
        if not bool(mask.any()):
            continue
        category_means[category] = _weighted_mean(y[mask], weights[mask])
        category_counts[category] = int(mask.sum())

    predictions = np.zeros_like(y)
    fallback_count = 0
    for index, row in enumerate(rows):
        category = _fault_category(row)
        vector = category_means.get(category)
        if vector is None:
            fallback_count += 1
            vector = global_mean
        predictions[index] = vector

    metadata = {
        "strategy": "train_split_weighted_mean_by_fault_category",
        "fallback": "train_split_global_weighted_mean",
        "fallback_count": fallback_count,
        "categories": {name: {"train_row_count": count} for name, count in sorted(category_counts.items())},
    }
    return predictions, metadata


def evaluate_model(
    model_path: Path = DEFAULT_MODEL,
    dataset_path: Path | None = None,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    model_payload = _read_json(model_path)
    dataset = Path(dataset_path) if dataset_path is not None else ROOT / model_payload["dataset"]
    out = Path(out_dir) if out_dir is not None else model_path.parent
    rows = _read_jsonl(dataset)

    schema = model_payload["feature_schema"]
    target_keys = list(model_payload["target_keys"])
    target_field = str(model_payload.get("target_field") or "best_pid_corrections_from_v2_baseline")
    split = model_payload.get("split") if isinstance(model_payload.get("split"), dict) else {}
    test_ids = set(split.get("test") or [])

    x = np.asarray([row_to_features(row, schema) for row in rows], dtype=float)
    y = np.asarray([row_to_target(row, target_keys, target_field) for row in rows], dtype=float)
    weights = np.asarray([row_weight(row) for row in rows], dtype=float)
    predictions = predict_matrix(x, model_payload["ridge"])
    zero = np.zeros_like(y)
    is_test = np.asarray([_row_id(row) in test_ids for row in rows], dtype=bool)
    is_train = ~is_test
    lookup_predictions, lookup_metadata = _fault_category_lookup_predictions(rows, y, weights, is_train)

    train_profiles = [
        str((row.get("target") if isinstance(row.get("target"), dict) else {}).get("best_profile") or "")
        for row, train in zip(rows, is_train)
        if train
    ]
    actual_profiles = [
        str((row.get("target") if isinstance(row.get("target"), dict) else {}).get("best_profile") or "")
        for row in rows
    ]
    nearest_profiles = _nearest_profile_predictions(y[is_train], train_profiles, predictions)

    def metrics_for(mask: np.ndarray) -> dict[str, Any]:
        model_metrics = evaluate_arrays(y[mask], predictions[mask], weights[mask], target_keys)
        zero_metrics = evaluate_arrays(y[mask], zero[mask], weights[mask], target_keys)
        lookup_metrics = evaluate_arrays(y[mask], lookup_predictions[mask], weights[mask], target_keys)
        model_nmae = float(model_metrics["weighted_normalized_mae"])
        zero_nmae = float(zero_metrics["weighted_normalized_mae"])
        lookup_nmae = float(lookup_metrics["weighted_normalized_mae"])
        model_rmse = float(model_metrics["weighted_normalized_rmse"])
        zero_rmse = float(zero_metrics["weighted_normalized_rmse"])
        lookup_rmse = float(lookup_metrics["weighted_normalized_rmse"])
        return {
            "row_count": int(mask.sum()),
            "quality_weight_sum": float(weights[mask].sum()),
            "model": model_metrics,
            "zero_correction_baseline": zero_metrics,
            "fault_category_lookup_baseline": lookup_metrics,
            "normalized_mae_improvement_vs_zero": _improvement(model_nmae, zero_nmae),
            "normalized_rmse_improvement_vs_zero": _improvement(model_rmse, zero_rmse),
            "normalized_mae_improvement_vs_fault_category_lookup": _improvement(model_nmae, lookup_nmae),
            "normalized_rmse_improvement_vs_fault_category_lookup": _improvement(model_rmse, lookup_rmse),
            "nearest_train_profile_match_rate": float(
                np.mean([a == p for a, p, keep in zip(actual_profiles, nearest_profiles, mask) if keep])
            ),
        }

    evaluation = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "model": _relative(model_path),
        "dataset": _relative(dataset),
        "row_count": len(rows),
        "feature_count": len(schema["feature_names"]),
        "target_count": len(target_keys),
        "split_counts": {"train": int(is_train.sum()), "test": int(is_test.sum())},
        "fault_categories": dict(Counter((row.get("conditions") or {}).get("fault_category") or "none" for row in rows)),
        "fault_category_lookup_baseline": lookup_metadata,
        "train": metrics_for(is_train),
        "test": metrics_for(is_test),
        "all": metrics_for(np.ones(len(rows), dtype=bool)),
    }

    prediction_rows: list[dict[str, Any]] = []
    for index, row in enumerate(rows):
        prediction_rows.append(
            {
                "row_id": _row_id(row),
                "split": "test" if is_test[index] else "train",
                "scenario_name": (row.get("conditions") or {}).get("scenario_name"),
                "fault_category": (row.get("conditions") or {}).get("fault_category"),
                "quality_weight": row_weight(row),
                "actual_best_profile": actual_profiles[index],
                "nearest_train_profile": nearest_profiles[index],
                "target": {key: float(y[index, key_index]) for key_index, key in enumerate(target_keys)},
                "prediction": {key: float(predictions[index, key_index]) for key_index, key in enumerate(target_keys)},
                "fault_category_lookup_prediction": {
                    key: float(lookup_predictions[index, key_index]) for key_index, key in enumerate(target_keys)
                },
                "absolute_error": {
                    key: float(abs(predictions[index, key_index] - y[index, key_index]))
                    for key_index, key in enumerate(target_keys)
                },
                "absolute_error_fault_category_lookup": {
                    key: float(abs(lookup_predictions[index, key_index] - y[index, key_index]))
                    for key_index, key in enumerate(target_keys)
                },
            }
        )

    out.mkdir(parents=True, exist_ok=True)
    _write_json(out / "evaluation_metrics.json", evaluation)
    _write_jsonl(out / "evaluation_predictions.jsonl", prediction_rows)
    report = render_report(evaluation, model_payload)
    (out / "quality_report.md").write_text(report, encoding="utf-8")
    return evaluation


def render_report(evaluation: dict[str, Any], model_payload: dict[str, Any]) -> str:
    test = evaluation["test"]
    train = evaluation["train"]
    all_metrics = evaluation["all"]
    test_model = test["model"]
    test_zero = test["zero_correction_baseline"]
    test_lookup = test["fault_category_lookup_baseline"]
    mae_improvement = test.get("normalized_mae_improvement_vs_zero")
    rmse_improvement = test.get("normalized_rmse_improvement_vs_zero")
    lookup_mae_improvement = test.get("normalized_mae_improvement_vs_fault_category_lookup")
    lookup_rmse_improvement = test.get("normalized_rmse_improvement_vs_fault_category_lookup")
    mae_improvement_pct = "n/a" if mae_improvement is None else f"{mae_improvement * 100.0:.1f}%"
    rmse_improvement_pct = "n/a" if rmse_improvement is None else f"{rmse_improvement * 100.0:.1f}%"
    lookup_mae_improvement_pct = "n/a" if lookup_mae_improvement is None else f"{lookup_mae_improvement * 100.0:.1f}%"
    lookup_rmse_improvement_pct = "n/a" if lookup_rmse_improvement is None else f"{lookup_rmse_improvement * 100.0:.1f}%"

    lines = [
        "# Neural-PID Tuner Quality Report",
        "",
        f"Created: {evaluation['created_at']}",
        "",
        "## Scope",
        "",
        "This is the first offline shadow tuner for the A330/X-Plane PID work. It predicts bounded PID correction vectors from scenario conditions and fault parameters. It does not directly command the aircraft.",
        "",
        "## Data",
        "",
        f"- Dataset: `{evaluation['dataset']}`",
        f"- Model: `{evaluation['model']}`",
        f"- Rows: {evaluation['row_count']} ({evaluation['split_counts']['train']} train / {evaluation['split_counts']['test']} test)",
        f"- Features: {evaluation['feature_count']}",
        f"- Target correction keys: {evaluation['target_count']}",
        f"- Algorithm: `{model_payload.get('algorithm')}`",
        f"- Target field: `target.{model_payload.get('target_field')}`",
        "",
        "Fault categories:",
    ]
    for name, count in sorted(evaluation["fault_categories"].items()):
        lines.append(f"- `{name}`: {count}")

    lines.extend(
        [
            "",
            "## Held-Out Quality",
            "",
            "| Metric | Model | Zero-correction | Fault-category lookup | Delta vs zero | Delta vs lookup |",
            "| --- | ---: | ---: | ---: | ---: | ---: |",
            f"| Weighted normalized MAE | {_fmt(test_model['weighted_normalized_mae'])} | {_fmt(test_zero['weighted_normalized_mae'])} | {_fmt(test_lookup['weighted_normalized_mae'])} | {mae_improvement_pct} | {lookup_mae_improvement_pct} |",
            f"| Weighted normalized RMSE | {_fmt(test_model['weighted_normalized_rmse'])} | {_fmt(test_zero['weighted_normalized_rmse'])} | {_fmt(test_lookup['weighted_normalized_rmse'])} | {rmse_improvement_pct} | {lookup_rmse_improvement_pct} |",
            f"| Weighted raw MAE | {_fmt(test_model['weighted_mae'])} | {_fmt(test_zero['weighted_mae'])} | {_fmt(test_lookup['weighted_mae'])} |  |  |",
            f"| Weighted raw RMSE | {_fmt(test_model['weighted_rmse'])} | {_fmt(test_zero['weighted_rmse'])} | {_fmt(test_lookup['weighted_rmse'])} |  |  |",
            f"| Nearest train profile match | {_fmt(test['nearest_train_profile_match_rate'])} | n/a | n/a |  |  |",
            "",
            "Train sanity check:",
            "",
            f"- Train weighted normalized MAE: {_fmt(train['model']['weighted_normalized_mae'])}",
            f"- All-row weighted normalized MAE: {_fmt(all_metrics['model']['weighted_normalized_mae'])}",
            f"- Fault-category lookup fallback count: {evaluation['fault_category_lookup_baseline']['fallback_count']}",
            "",
            "Largest held-out target errors:",
            "",
        ]
    )

    for name, payload in _top_targets(test_model, limit=10):
        lines.append(
            f"- `{name}`: weighted MAE {_fmt(payload.get('weighted_mae'))}, target std {_fmt(payload.get('target_std'))}"
        )

    lines.extend(
        [
            "",
            "## Readout",
            "",
        ]
    )
    if mae_improvement is not None and rmse_improvement is not None and mae_improvement > 0.05 and rmse_improvement > 0.0:
        lines.append("The model beats the zero-correction baseline on the held-out split, so dataset v0 contains learnable signal for PID correction selection.")
    elif (
        mae_improvement is not None
        and rmse_improvement is not None
        and mae_improvement < 0.0
        and rmse_improvement > 0.0
    ):
        lines.append("The held-out result is mixed: the model reduces large-error RMSE but loses on average MAE. Dataset v0 has some signal, but the tuner is not ready for live adaptive use.")
    elif mae_improvement is not None and mae_improvement >= -0.05:
        lines.append("The model is roughly tied with the zero-correction baseline on the held-out split. Treat this as shadow-mode infrastructure, not a useful adaptive controller yet.")
    else:
        lines.append("The model is worse than the zero-correction baseline on the held-out split. This means dataset v0 is too small or too biased for live use.")

    if lookup_mae_improvement is not None and lookup_rmse_improvement is not None:
        if lookup_mae_improvement > 0.0 and lookup_rmse_improvement > 0.0:
            lines.append("It also beats the simple fault-category lookup baseline, so it is learning more than a per-fault average correction.")
        else:
            lines.append("It does not yet clearly beat the simple fault-category lookup baseline, so this remains a shadow-mode learner rather than a live tuner.")

    lines.extend(
        [
            "",
            "Caveats:",
            "",
            "- Dataset v0 is small and many rows have `quality_weight=0.5`, so the report is a direction check, not certification.",
            "- The split intentionally keeps holdout/unseen rows in test where possible; numbers can move a lot when new live labels are added.",
            "- The next safe step is shadow-mode evaluation on new flights: log predicted corrections, keep the classical PID active, and compare predicted profile against the sweep-selected label.",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate the offline neural-PID tuner and write a Markdown report.")
    parser.add_argument("--model", default=str(DEFAULT_MODEL))
    parser.add_argument("--dataset", default=None)
    parser.add_argument("--out-dir", default=None)
    args = parser.parse_args()

    evaluation = evaluate_model(
        model_path=Path(args.model),
        dataset_path=Path(args.dataset) if args.dataset else None,
        out_dir=Path(args.out_dir) if args.out_dir else None,
    )
    print(json.dumps(evaluation, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
