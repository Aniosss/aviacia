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

from scripts.evaluate_neural_pid_tuner import _fault_category_lookup_predictions  # noqa: E402
from scripts.train_neural_pid_tuner import (  # noqa: E402
    DEFAULT_DATASET,
    DEFAULT_TARGET_FIELD,
    DEFAULT_TARGET_KEYS_CONFIG,
    _read_jsonl,
    _relative,
    _row_id,
    _write_json,
    _write_jsonl,
    build_feature_schema,
    build_feature_ood_reference,
    evaluate_arrays,
    evaluate_feature_ood,
    fit_weighted_ridge,
    load_target_keys_config,
    make_split,
    predict_matrix,
    row_to_features,
    row_to_target,
    row_weight,
    target_keys,
)


DEFAULT_ACTOR_HEADS = ROOT / "config" / "neural_pid_actor_heads_v1.json"
DEFAULT_OUT_DIR = ROOT / "models" / "neural_pid_tuner_v1_multihead"
FORBIDDEN_DIRECT_OUTPUTS = {
    "pitch_cmd_deg",
    "roll_cmd_deg",
    "throttle_norm",
    "speedbrake_norm",
    "brake_norm",
    "rudder_cmd_deg",
    "elevator_cmd_deg",
    "aileron_cmd_deg",
}


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _fmt(value: Any, digits: int = 4) -> str:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return f"{float(value):.{digits}f}"
    return "n/a"


def _improvement(model_value: float, baseline_value: float) -> float | None:
    if not math.isfinite(model_value) or not math.isfinite(baseline_value) or baseline_value <= 1e-12:
        return None
    return float((baseline_value - model_value) / baseline_value)


def load_head_contract(heads_path: Path, keys: list[str]) -> list[dict[str, Any]]:
    payload = _read_json(heads_path)
    if payload.get("actor_output_kind") != "pid_correction_deltas":
        raise ValueError("multi-head actor must output pid_correction_deltas")
    if bool(payload.get("may_output_direct_controls")):
        raise ValueError("multi-head actor may not output direct aircraft controls")

    raw_heads = payload.get("heads")
    if not isinstance(raw_heads, list) or not raw_heads:
        raise ValueError(f"actor head config has no heads: {heads_path}")

    heads: list[dict[str, Any]] = []
    assigned: list[str] = []
    forbidden = set(payload.get("forbidden_outputs") or []) | FORBIDDEN_DIRECT_OUTPUTS
    for raw_head in raw_heads:
        if not isinstance(raw_head, dict):
            raise ValueError("actor head entries must be objects")
        name = str(raw_head.get("name") or "")
        head_keys = [str(key) for key in raw_head.get("keys", [])]
        if not name or not head_keys:
            raise ValueError("actor head entries need name and non-empty keys")
        heads.append({"name": name, "role": raw_head.get("role"), "keys": head_keys})
        assigned.extend(head_keys)

    counts = Counter(assigned)
    target_set = set(keys)
    assigned_set = set(assigned)
    missing = sorted(target_set - assigned_set)
    extra = sorted(assigned_set - target_set)
    duplicate = sorted(key for key, count in counts.items() if count > 1)
    forbidden_present = sorted(assigned_set & forbidden)
    if missing or extra or duplicate or forbidden_present:
        raise ValueError(
            "actor head target partition is invalid: "
            f"missing={missing}, extra={extra}, duplicate={duplicate}, forbidden={forbidden_present}"
        )
    return heads


def predict_multihead_matrix(x: np.ndarray, model_payload: dict[str, Any]) -> np.ndarray:
    keys = list(model_payload["target_keys"])
    key_to_index = {key: index for index, key in enumerate(keys)}
    predictions = np.zeros((x.shape[0], len(keys)), dtype=float)
    for head in model_payload["heads"]:
        head_keys = list(head["keys"])
        head_prediction = predict_matrix(x, head["ridge"])
        for head_index, key in enumerate(head_keys):
            predictions[:, key_to_index[key]] = head_prediction[:, head_index]
    return predictions


def predict_multihead_corrections(model_payload: dict[str, Any], row: dict[str, Any]) -> dict[str, float]:
    x = np.asarray([row_to_features(row, model_payload["feature_schema"])], dtype=float)
    y = predict_multihead_matrix(x, model_payload)[0]
    return {key: float(value) for key, value in zip(model_payload["target_keys"], y)}


def _nearest_profile_predictions(y_train: np.ndarray, train_profiles: list[str], y_pred: np.ndarray) -> list[str]:
    predictions: list[str] = []
    for pred in y_pred:
        distances = np.mean((y_train - pred) ** 2, axis=1)
        predictions.append(train_profiles[int(np.argmin(distances))])
    return predictions


def _head_metrics(
    *,
    y_true: np.ndarray,
    y_pred: np.ndarray,
    lookup_pred: np.ndarray,
    weights: np.ndarray,
    keys: list[str],
    heads: list[dict[str, Any]],
) -> dict[str, Any]:
    key_to_index = {key: index for index, key in enumerate(keys)}
    result: dict[str, Any] = {}
    for head in heads:
        head_keys = list(head["keys"])
        indices = [key_to_index[key] for key in head_keys]
        model_metrics = evaluate_arrays(y_true[:, indices], y_pred[:, indices], weights, head_keys)
        lookup_metrics = evaluate_arrays(y_true[:, indices], lookup_pred[:, indices], weights, head_keys)
        model_nmae = float(model_metrics["weighted_normalized_mae"])
        lookup_nmae = float(lookup_metrics["weighted_normalized_mae"])
        result[str(head["name"])] = {
            "target_count": len(head_keys),
            "keys": head_keys,
            "model": model_metrics,
            "fault_category_lookup_baseline": lookup_metrics,
            "normalized_mae_improvement_vs_fault_category_lookup": _improvement(model_nmae, lookup_nmae),
        }
    return result


def train_multihead_model(
    dataset_path: Path = DEFAULT_DATASET,
    out_dir: Path = DEFAULT_OUT_DIR,
    alpha: float = 100.0,
    target_field: str = DEFAULT_TARGET_FIELD,
    target_keys_path: Path | None = DEFAULT_TARGET_KEYS_CONFIG,
    actor_heads_path: Path = DEFAULT_ACTOR_HEADS,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    if len(rows) < 4:
        raise ValueError(f"Need at least 4 dataset rows, found {len(rows)}")

    schema = build_feature_schema(rows)
    requested_keys = load_target_keys_config(target_keys_path)
    keys = target_keys(rows, target_field, requested_keys)
    if not keys:
        raise ValueError(f"No numeric targets found under target.{target_field}")
    heads = load_head_contract(actor_heads_path, keys)

    split = make_split(rows)
    split_by_id = {row_id: "test" for row_id in split["test"]}
    split_by_id.update({row_id: "train" for row_id in split["train"]})

    x = np.asarray([row_to_features(row, schema) for row in rows], dtype=float)
    y = np.asarray([row_to_target(row, keys, target_field) for row in rows], dtype=float)
    weights = np.asarray([row_weight(row) for row in rows], dtype=float)
    is_train = np.asarray([split_by_id.get(_row_id(row)) == "train" for row in rows], dtype=bool)
    is_test = ~is_train
    if int(is_train.sum()) < 2 or int(is_test.sum()) < 1:
        raise ValueError(f"Bad split: train={int(is_train.sum())}, test={int(is_test.sum())}")

    key_to_index = {key: index for index, key in enumerate(keys)}
    trained_heads: list[dict[str, Any]] = []
    predictions = np.zeros_like(y)
    for head in heads:
        head_keys = list(head["keys"])
        indices = [key_to_index[key] for key in head_keys]
        ridge = fit_weighted_ridge(x[is_train], y[is_train][:, indices], weights[is_train], alpha)
        head_prediction = predict_matrix(x, ridge)
        for head_index, key in enumerate(head_keys):
            predictions[:, key_to_index[key]] = head_prediction[:, head_index]
        trained_heads.append(
            {
                "name": head["name"],
                "role": head.get("role"),
                "keys": head_keys,
                "ridge": ridge,
            }
        )

    zero = np.zeros_like(y)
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
    feature_ood = build_feature_ood_reference(x[is_train], schema["feature_names"])

    model_payload = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "algorithm": "weighted_multihead_ridge_numpy",
        "dataset": _relative(dataset_path),
        "target_field": target_field,
        "target_keys_config": None if target_keys_path is None else _relative(target_keys_path),
        "actor_heads_config": _relative(actor_heads_path),
        "actor_output_kind": "pid_correction_deltas",
        "may_output_direct_controls": False,
        "feature_schema": schema,
        "target_keys": keys,
        "split": split,
        "heads": trained_heads,
        "feature_ood": feature_ood,
        "notes": [
            "Offline multi-head supervised PIDNN prototype: each actor head is trained on its own PID correction target group.",
            "This artifact is advisory-only and must pass shield/shadow/live-A-B readiness before use.",
            "The live controller remains classical PID; this model never outputs direct aircraft commands.",
        ],
    }

    def metrics_for(mask: np.ndarray) -> dict[str, Any]:
        model_metrics = evaluate_arrays(y[mask], predictions[mask], weights[mask], keys)
        zero_metrics = evaluate_arrays(y[mask], zero[mask], weights[mask], keys)
        lookup_metrics = evaluate_arrays(y[mask], lookup_predictions[mask], weights[mask], keys)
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
            "heads": _head_metrics(
                y_true=y[mask],
                y_pred=predictions[mask],
                lookup_pred=lookup_predictions[mask],
                weights=weights[mask],
                keys=keys,
                heads=heads,
            ),
        }

    metrics = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "model": _relative(out_dir / "model.json"),
        "algorithm": "weighted_multihead_ridge_numpy",
        "actor_heads_config": _relative(actor_heads_path),
        "row_count": len(rows),
        "feature_count": len(schema["feature_names"]),
        "target_count": len(keys),
        "head_count": len(heads),
        "feature_ood": {
            key: value
            for key, value in feature_ood.items()
            if key not in {"x_mean", "x_scale"}
        },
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
                "split": "train" if is_train[index] else "test",
                "scenario_name": (row.get("conditions") or {}).get("scenario_name"),
                "fault_category": (row.get("conditions") or {}).get("fault_category"),
                "quality_weight": row_weight(row),
                "actual_best_profile": actual_profiles[index],
                "nearest_train_profile": nearest_profiles[index],
                "target": {key: float(y[index, key_index]) for key_index, key in enumerate(keys)},
                "prediction": {key: float(predictions[index, key_index]) for key_index, key in enumerate(keys)},
                "fault_category_lookup_prediction": {
                    key: float(lookup_predictions[index, key_index]) for key_index, key in enumerate(keys)
                },
                "absolute_error": {
                    key: float(abs(predictions[index, key_index] - y[index, key_index]))
                    for key_index, key in enumerate(keys)
                },
                "head_predictions": {
                    str(head["name"]): {
                        key: float(predictions[index, key_to_index[key]]) for key in head["keys"]
                    }
                    for head in heads
                },
                "feature_ood": evaluate_feature_ood(model_payload, row),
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
    lines = [
        "# Neural-PID Multi-Head Tuner Report",
        "",
        f"Created: {metrics['created_at']}",
        "",
        f"- Algorithm: `{metrics['algorithm']}`",
        f"- Dataset rows: `{metrics['row_count']}`",
        f"- Target count: `{metrics['target_count']}`",
        f"- Head count: `{metrics['head_count']}`",
        f"- Test rows: `{test['row_count']}`",
        f"- Test weighted normalized MAE: `{_fmt(test['model']['weighted_normalized_mae'])}`",
        f"- Test improvement vs zero MAE: `{_fmt(test.get('normalized_mae_improvement_vs_zero'))}`",
        f"- Test improvement vs lookup MAE: `{_fmt(test.get('normalized_mae_improvement_vs_fault_category_lookup'))}`",
        "",
        "## Test Heads",
        "",
        "| Head | Targets | Weighted normalized MAE | Improvement vs lookup |",
        "| --- | ---: | ---: | ---: |",
    ]
    for name, payload in test.get("heads", {}).items():
        lines.append(
            f"| `{name}` | {payload['target_count']} | "
            f"{_fmt(payload['model']['weighted_normalized_mae'])} | "
            f"{_fmt(payload.get('normalized_mae_improvement_vs_fault_category_lookup'))} |"
        )
    lines.extend(
        [
            "",
            "## Safety",
            "",
            "- This model is offline/shadow-only.",
            "- It predicts PID correction deltas, not direct aircraft controls.",
            "- Live use still requires shield, shadow, live A/B, and readiness gates.",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Train offline multi-head Neural-PID tuner on Step 3 PID labels.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--alpha", type=float, default=100.0)
    parser.add_argument("--target-field", default=DEFAULT_TARGET_FIELD)
    parser.add_argument("--target-keys", default=str(DEFAULT_TARGET_KEYS_CONFIG))
    parser.add_argument("--actor-heads", default=str(DEFAULT_ACTOR_HEADS))
    args = parser.parse_args()

    metrics = train_multihead_model(
        dataset_path=Path(args.dataset),
        out_dir=Path(args.out_dir),
        alpha=args.alpha,
        target_field=args.target_field,
        target_keys_path=Path(args.target_keys) if args.target_keys else None,
        actor_heads_path=Path(args.actor_heads),
    )
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
