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
    _as_float,
    _hash_unit,
    _is_number,
    _read_jsonl,
    _relative,
    _write_json,
    _write_jsonl,
    evaluate_arrays,
    fit_weighted_ridge,
    predict_matrix,
)


DEFAULT_DATASET = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "observer_targets.jsonl"
DEFAULT_OUT_DIR = ROOT / "models" / "neural_pid_observer_v1"


def _fmt(value: Any, digits: int = 4) -> str:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return f"{float(value):.{digits}f}"
    return "n/a"


def _row_id(row: dict[str, Any], index: int | None = None) -> str:
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    fallback = "" if index is None else f"observer_row_{index:05d}"
    return str(row.get("row_id") or scenario.get("scenario_name") or fallback)


def _scenario_name(row: dict[str, Any]) -> str | None:
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    value = scenario.get("scenario_name")
    return str(value) if value is not None else None


def _fault_category(row: dict[str, Any]) -> str:
    scenario = row.get("scenario") if isinstance(row.get("scenario"), dict) else {}
    return str(scenario.get("fault_category") or "none")


def _is_holdout_row(row: dict[str, Any]) -> bool:
    haystack = " ".join(
        [
            _row_id(row),
            str(_scenario_name(row) or ""),
            _fault_category(row),
            str((row.get("source") if isinstance(row.get("source"), dict) else {}).get("sweep_dir") or ""),
        ]
    ).lower()
    return "holdout" in haystack or "unseen" in haystack


def make_observer_split(rows: list[dict[str, Any]], holdout_fraction: float = 0.2) -> dict[str, list[str]]:
    holdout_ids = [_row_id(row, index) for index, row in enumerate(rows) if _is_holdout_row(row)]
    min_test = max(2, round(len(rows) * holdout_fraction))
    if len(holdout_ids) < min_test:
        existing = set(holdout_ids)
        candidates = [
            (_hash_unit("observer_split", _row_id(row, index)), _row_id(row, index))
            for index, row in enumerate(rows)
            if _row_id(row, index) not in existing
        ]
        holdout_ids.extend(row_id for _score, row_id in sorted(candidates, reverse=True)[: min_test - len(holdout_ids)])
    test_ids = set(holdout_ids)
    return {
        "train": [_row_id(row, index) for index, row in enumerate(rows) if _row_id(row, index) not in test_ids],
        "test": [row_id for row_id in holdout_ids if row_id],
    }


def build_feature_schema(rows: list[dict[str, Any]]) -> dict[str, Any]:
    names: set[str] = set()
    for row in rows:
        features = row.get("observer_input_features") if isinstance(row.get("observer_input_features"), dict) else {}
        names.update(str(key) for key, value in features.items() if _is_number(value))
    return {
        "numeric_features": sorted(names),
        "feature_names": sorted(names),
        "source": "observer_input_features",
        "categorical_features": {},
    }


def row_to_features(row: dict[str, Any], schema: dict[str, Any]) -> list[float]:
    features = row.get("observer_input_features") if isinstance(row.get("observer_input_features"), dict) else {}
    return [_as_float(features.get(name), 0.0) for name in schema["numeric_features"]]


def target_keys(rows: list[dict[str, Any]], min_coverage_fraction: float = 1.0) -> list[str]:
    coverage: Counter[str] = Counter()
    for row in rows:
        targets = row.get("hidden_state_targets") if isinstance(row.get("hidden_state_targets"), dict) else {}
        for key, value in targets.items():
            if _is_number(value):
                coverage[str(key)] += 1
    min_count = max(1, math.ceil(len(rows) * min_coverage_fraction))
    return sorted(key for key, count in coverage.items() if count >= min_count)


def row_to_target(row: dict[str, Any], keys: list[str]) -> list[float]:
    targets = row.get("hidden_state_targets") if isinstance(row.get("hidden_state_targets"), dict) else {}
    return [_as_float(targets.get(key), 0.0) for key in keys]


def physics_residual_target_keys(rows: list[dict[str, Any]], min_coverage_fraction: float = 1.0) -> list[str]:
    coverage: Counter[str] = Counter()
    for row in rows:
        targets = row.get("physics_residual_targets") if isinstance(row.get("physics_residual_targets"), dict) else {}
        for key, value in targets.items():
            if _is_number(value):
                coverage[str(key)] += 1
    min_count = max(1, math.ceil(len(rows) * min_coverage_fraction))
    return sorted(key for key, count in coverage.items() if count >= min_count)


def row_to_physics_residual_target(row: dict[str, Any], keys: list[str]) -> list[float]:
    targets = row.get("physics_residual_targets") if isinstance(row.get("physics_residual_targets"), dict) else {}
    return [_as_float(targets.get(key), 0.0) for key in keys]


def predict_observer_matrix(x: np.ndarray, model_payload: dict[str, Any]) -> np.ndarray:
    return predict_matrix(x, model_payload["ridge"])


def predict_observer_hidden_state(model_payload: dict[str, Any], row_or_features: dict[str, Any]) -> dict[str, float]:
    if "observer_input_features" in row_or_features:
        row = row_or_features
    else:
        row = {"observer_input_features": row_or_features}
    x = np.asarray([row_to_features(row, model_payload["feature_schema"])], dtype=float)
    y = predict_observer_matrix(x, model_payload)[0]
    return {key: float(value) for key, value in zip(model_payload["target_keys"], y)}


def predict_observer_physics_residuals(model_payload: dict[str, Any], row_or_features: dict[str, Any]) -> dict[str, float]:
    residual_keys = model_payload.get("physics_residual_target_keys") or []
    residual_ridge = model_payload.get("physics_residual_ridge")
    if not residual_keys or residual_ridge is None:
        return {}
    if "observer_input_features" in row_or_features:
        row = row_or_features
    else:
        row = {"observer_input_features": row_or_features}
    x = np.asarray([row_to_features(row, model_payload["feature_schema"])], dtype=float)
    y = predict_matrix(x, residual_ridge)[0]
    return {key: float(value) for key, value in zip(residual_keys, y)}


def _constant_targets(y: np.ndarray, keys: list[str]) -> list[str]:
    if y.size == 0:
        return []
    return [key for index, key in enumerate(keys) if float(np.std(y[:, index])) < 1e-9]


def _physics_target_coverage(rows: list[dict[str, Any]]) -> dict[str, int]:
    coverage: Counter[str] = Counter()
    for row in rows:
        targets = row.get("physics_residual_targets") if isinstance(row.get("physics_residual_targets"), dict) else {}
        for key, value in targets.items():
            if _is_number(value):
                coverage[str(key)] += 1
    return dict(sorted(coverage.items()))


def train_observer_model(
    dataset_path: Path = DEFAULT_DATASET,
    out_dir: Path = DEFAULT_OUT_DIR,
    alpha: float = 100.0,
    min_target_coverage_fraction: float = 1.0,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    if len(rows) < 4:
        raise ValueError(f"Need at least 4 observer target rows, found {len(rows)}")

    schema = build_feature_schema(rows)
    if not schema["numeric_features"]:
        raise ValueError("No numeric observer input features found")
    keys = target_keys(rows, min_coverage_fraction=min_target_coverage_fraction)
    if not keys:
        raise ValueError("No observer hidden-state targets passed coverage threshold")

    split = make_observer_split(rows)
    split_by_id = {row_id: "test" for row_id in split["test"]}
    split_by_id.update({row_id: "train" for row_id in split["train"]})

    x = np.asarray([row_to_features(row, schema) for row in rows], dtype=float)
    y = np.asarray([row_to_target(row, keys) for row in rows], dtype=float)
    weights = np.ones(len(rows), dtype=float)
    row_ids = [_row_id(row, index) for index, row in enumerate(rows)]
    is_train = np.asarray([split_by_id.get(row_id) == "train" for row_id in row_ids], dtype=bool)
    is_test = ~is_train
    if int(is_train.sum()) < 2 or int(is_test.sum()) < 1:
        raise ValueError(f"Bad observer split: train={int(is_train.sum())}, test={int(is_test.sum())}")

    ridge = fit_weighted_ridge(x[is_train], y[is_train], weights[is_train], alpha)
    predictions = predict_observer_matrix(x, {"ridge": ridge})
    zero = np.zeros_like(y)
    mean_prediction = np.repeat(y[is_train].mean(axis=0, keepdims=True), len(rows), axis=0)
    constant = _constant_targets(y, keys)
    residual_keys = physics_residual_target_keys(rows, min_coverage_fraction=min_target_coverage_fraction)
    residual_y = (
        np.asarray([row_to_physics_residual_target(row, residual_keys) for row in rows], dtype=float)
        if residual_keys
        else np.zeros((len(rows), 0), dtype=float)
    )
    residual_ridge = (
        fit_weighted_ridge(x[is_train], residual_y[is_train], weights[is_train], alpha) if residual_keys else None
    )
    residual_predictions = (
        predict_matrix(x, residual_ridge) if residual_ridge is not None else np.zeros_like(residual_y)
    )
    residual_zero = np.zeros_like(residual_y)
    residual_mean_prediction = (
        np.repeat(residual_y[is_train].mean(axis=0, keepdims=True), len(rows), axis=0)
        if residual_keys
        else np.zeros_like(residual_y)
    )

    model_payload = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "algorithm": "supervised_observer_ridge_pd_pinn_scaffold",
        "dataset": _relative(dataset_path),
        "feature_schema": schema,
        "target_keys": keys,
        "physics_residual_target_keys": residual_keys,
        "split": split,
        "ridge": ridge,
        "physics_residual_ridge": residual_ridge,
        "observer_output_kind": "hidden_state_estimates",
        "live_control_consumes_observer": False,
        "ppo_training_allowed": False,
        "direct_neural_control_allowed": False,
        "pd_pinn_status": {
            "trained_pinn": False,
            "uses_physics_residual_auxiliary_loss": bool(residual_keys),
            "auxiliary_residual_model": "weighted_ridge_residual_head" if residual_keys else None,
            "physics_residual_targets_available": _physics_target_coverage(rows),
            "physics_residual_target_count": len(residual_keys),
        },
        "notes": [
            "Offline supervised observer baseline: predicts hidden-state estimates from telemetry-derived observer features.",
            "A separate auxiliary residual head predicts physics residual targets for L_phys diagnostics.",
            "This is a PD-PINN/PINN scaffold, not a trained physics-informed neural differential model yet.",
            "Live control remains classical PID and does not consume observer predictions.",
        ],
    }

    def metrics_for(mask: np.ndarray) -> dict[str, Any]:
        model_metrics = evaluate_arrays(y[mask], predictions[mask], weights[mask], keys)
        zero_metrics = evaluate_arrays(y[mask], zero[mask], weights[mask], keys)
        mean_metrics = evaluate_arrays(y[mask], mean_prediction[mask], weights[mask], keys)
        return {
            "row_count": int(mask.sum()),
            "model": model_metrics,
            "zero_baseline": zero_metrics,
            "train_mean_baseline": mean_metrics,
        }

    def residual_metrics_for(mask: np.ndarray) -> dict[str, Any]:
        if not residual_keys:
            return {"row_count": int(mask.sum()), "enabled": False, "model": None}
        model_metrics = evaluate_arrays(
            residual_y[mask],
            residual_predictions[mask],
            weights[mask],
            residual_keys,
        )
        zero_metrics = evaluate_arrays(residual_y[mask], residual_zero[mask], weights[mask], residual_keys)
        mean_metrics = evaluate_arrays(
            residual_y[mask],
            residual_mean_prediction[mask],
            weights[mask],
            residual_keys,
        )
        return {
            "row_count": int(mask.sum()),
            "enabled": True,
            "model": model_metrics,
            "zero_baseline": zero_metrics,
            "train_mean_baseline": mean_metrics,
        }

    metrics = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "model": _relative(out_dir / "model.json"),
        "algorithm": model_payload["algorithm"],
        "row_count": len(rows),
        "feature_count": len(schema["feature_names"]),
        "target_count": len(keys),
        "split_counts": {"train": int(is_train.sum()), "test": int(is_test.sum())},
        "fault_categories": dict(Counter(_fault_category(row) for row in rows)),
        "constant_targets": constant,
        "excluded_missing_targets": sorted(
            {
                key
                for row in rows
                for key, value in (
                    (row.get("hidden_state_targets") if isinstance(row.get("hidden_state_targets"), dict) else {}).items()
                )
                if not _is_number(value)
            }
        ),
        "training_contract": {
            "observer_output_kind": "hidden_state_estimates",
            "live_control_consumes_observer": False,
            "ppo_training_allowed": False,
            "direct_neural_control_allowed": False,
        },
        "pd_pinn_status": model_payload["pd_pinn_status"],
        "physics_residual_auxiliary": {
            "enabled": bool(residual_keys),
            "target_count": len(residual_keys),
            "target_keys": residual_keys,
            "train": residual_metrics_for(is_train),
            "test": residual_metrics_for(is_test),
            "all": residual_metrics_for(np.ones(len(rows), dtype=bool)),
        },
        "train": metrics_for(is_train),
        "test": metrics_for(is_test),
        "all": metrics_for(np.ones(len(rows), dtype=bool)),
    }

    prediction_rows: list[dict[str, Any]] = []
    for index, row in enumerate(rows):
        prediction_rows.append(
            {
                "row_id": row_ids[index],
                "split": "train" if is_train[index] else "test",
                "scenario_name": _scenario_name(row),
                "fault_category": _fault_category(row),
                "target": {key: float(y[index, key_index]) for key_index, key in enumerate(keys)},
                "prediction": {key: float(predictions[index, key_index]) for key_index, key in enumerate(keys)},
                "absolute_error": {
                    key: float(abs(predictions[index, key_index] - y[index, key_index]))
                    for key_index, key in enumerate(keys)
                },
                "physics_residual_target": {
                    key: float(residual_y[index, key_index]) for key_index, key in enumerate(residual_keys)
                },
                "physics_residual_prediction": {
                    key: float(residual_predictions[index, key_index]) for key_index, key in enumerate(residual_keys)
                },
                "physics_residual_absolute_error": {
                    key: float(abs(residual_predictions[index, key_index] - residual_y[index, key_index]))
                    for key_index, key in enumerate(residual_keys)
                },
                "training_contract": {
                    "live_control_consumes_observer": False,
                    "ppo_training_allowed": False,
                    "direct_neural_control_allowed": False,
                },
            }
        )

    out_dir.mkdir(parents=True, exist_ok=True)
    _write_json(out_dir / "model.json", model_payload)
    _write_json(out_dir / "metrics.json", metrics)
    _write_json(out_dir / "evaluation_metrics.json", metrics)
    _write_jsonl(out_dir / "predictions.jsonl", prediction_rows)
    _write_jsonl(out_dir / "evaluation_predictions.jsonl", prediction_rows)
    (out_dir / "quality_report.md").write_text(render_report(metrics), encoding="utf-8")
    return metrics


def render_report(metrics: dict[str, Any]) -> str:
    test = metrics["test"]
    contract = metrics["training_contract"]
    residual = metrics.get("physics_residual_auxiliary") or {}
    residual_test = residual.get("test") if isinstance(residual.get("test"), dict) else {}
    residual_model = residual_test.get("model") if isinstance(residual_test.get("model"), dict) else {}
    lines = [
        "# Neural-PID Observer Report",
        "",
        f"Created: {metrics['created_at']}",
        "",
        f"- Algorithm: `{metrics['algorithm']}`",
        f"- Dataset rows: `{metrics['row_count']}`",
        f"- Feature count: `{metrics['feature_count']}`",
        f"- Target count: `{metrics['target_count']}`",
        f"- Test rows: `{test['row_count']}`",
        f"- Test weighted normalized MAE: `{_fmt(test['model']['weighted_normalized_mae'])}`",
        f"- Physics residual auxiliary enabled: `{bool(residual.get('enabled'))}`",
        f"- Physics residual target count: `{residual.get('target_count', 0)}`",
        f"- Physics residual test weighted normalized MAE: `{_fmt(residual_model.get('weighted_normalized_mae'))}`",
        f"- Live control consumes observer: `{contract['live_control_consumes_observer']}`",
        f"- PPO training allowed: `{contract['ppo_training_allowed']}`",
        f"- Direct neural control allowed: `{contract['direct_neural_control_allowed']}`",
        "",
        "## Target Notes",
        "",
        f"- Constant targets: `{len(metrics['constant_targets'])}`",
        f"- Physics residual targets available: `{metrics['pd_pinn_status']['physics_residual_targets_available']}`",
        "",
        "## Safety",
        "",
        "- This artifact is offline/shadow-only.",
        "- It predicts hidden-state estimates for future actor features.",
        "- The residual head is diagnostic training evidence for future L_phys, not a live-control path.",
        "- It is not a trained PINN yet and is not consumed by the live controller.",
        "",
    ]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Train offline Neural-PID observer baseline on hidden-state target rows.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--alpha", type=float, default=100.0)
    parser.add_argument("--min-target-coverage-fraction", type=float, default=1.0)
    args = parser.parse_args()
    metrics = train_observer_model(
        dataset_path=Path(args.dataset),
        out_dir=Path(args.out_dir),
        alpha=args.alpha,
        min_target_coverage_fraction=args.min_target_coverage_fraction,
    )
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
