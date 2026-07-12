from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_OUT_DIR = ROOT / "models" / "neural_pid_tuner_v0"
DEFAULT_TARGET_FIELD = "best_pid_corrections_from_v2_baseline"
DEFAULT_TARGET_KEYS_CONFIG = ROOT / "config" / "neural_pid_target_v1.json"


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _as_float(value: Any, default: float = 0.0) -> float:
    return float(value) if _is_number(value) else default


def _hash_unit(*parts: str) -> float:
    digest = hashlib.sha256("::".join(parts).encode("utf-8")).hexdigest()
    return int(digest[:12], 16) / float(0xFFFFFFFFFFFF)


def _flatten_numeric(prefix: str, payload: Any, out: dict[str, float]) -> None:
    if isinstance(payload, dict):
        for key in sorted(payload):
            _flatten_numeric(f"{prefix}.{key}" if prefix else str(key), payload[key], out)
    elif isinstance(payload, bool):
        out[prefix] = 1.0 if payload else 0.0
    elif _is_number(payload):
        out[prefix] = float(payload)


def _row_id(row: dict[str, Any]) -> str:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    return str(row.get("label_id") or conditions.get("scenario_name") or "")


def scenario_to_dataset_row(scenario: dict[str, Any]) -> dict[str, Any]:
    """Normalize a raw scenario-set item into the training row shape used for features."""
    conditions = scenario.get("conditions") if isinstance(scenario.get("conditions"), dict) else scenario
    faults = conditions.get("faults") if isinstance(conditions.get("faults"), dict) else {}
    faults_enabled = faults.get("enabled")
    if not isinstance(faults_enabled, list):
        faults_enabled = conditions.get("faults_enabled") or []
    fault_category = conditions.get("fault_category")
    if not fault_category:
        fault_category = "none" if not faults_enabled else "+".join(str(item) for item in faults_enabled)
    return {
        "schema_version": 1,
        "label_id": str(conditions.get("name") or conditions.get("scenario_name") or scenario.get("label_id") or ""),
        "conditions": {
            "scenario_name": conditions.get("scenario_name") or conditions.get("name"),
            "validation_category": conditions.get("validation_category"),
            "random_seed": conditions.get("random_seed"),
            "spawn_distance_nm": conditions.get("spawn_distance_nm"),
            "lateral_offset_nm": conditions.get("lateral_offset_nm"),
            "intercept_angle_deg": conditions.get("intercept_angle_deg"),
            "spawn_altitude_bias_m": conditions.get("spawn_altitude_bias_m"),
            "initial_speed_kt": conditions.get("initial_speed_kt"),
            "weather": conditions.get("weather", {}),
            "faults_enabled": list(faults_enabled),
            "fault_category": fault_category,
            "faults": faults,
        },
    }


def _is_holdout_row(row: dict[str, Any]) -> bool:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    source = row.get("source") if isinstance(row.get("source"), dict) else {}
    haystack = " ".join(
        [
            str(row.get("label_id") or ""),
            str(conditions.get("scenario_name") or ""),
            str(conditions.get("validation_category") or ""),
            str(source.get("sweep_dir") or ""),
        ]
    ).lower()
    return "holdout" in haystack or "unseen" in haystack


def make_split(rows: list[dict[str, Any]], holdout_fraction: float = 0.2) -> dict[str, list[str]]:
    holdout_ids = [_row_id(row) for row in rows if _is_holdout_row(row)]
    if len(holdout_ids) < max(2, round(len(rows) * holdout_fraction)):
        needed = max(2, round(len(rows) * holdout_fraction)) - len(holdout_ids)
        candidates = [
            (_hash_unit("split", _row_id(row)), _row_id(row))
            for row in rows
            if _row_id(row) not in set(holdout_ids)
        ]
        holdout_ids.extend(row_id for _score, row_id in sorted(candidates, reverse=True)[:needed])

    test_ids = set(holdout_ids)
    train_ids = [_row_id(row) for row in rows if _row_id(row) not in test_ids]
    return {"train": train_ids, "test": [row_id for row_id in holdout_ids if row_id]}


def _conditions_payload(row: dict[str, Any]) -> dict[str, Any]:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    faults = conditions.get("faults") if isinstance(conditions.get("faults"), dict) else {}
    weather = conditions.get("weather") if isinstance(conditions.get("weather"), dict) else {}
    observer = row.get("observer") if isinstance(row.get("observer"), dict) else {}
    neural_observer = observer.get("neural_pid_observer") if isinstance(observer.get("neural_pid_observer"), dict) else {}

    numeric: dict[str, float] = {}
    for key in [
        "spawn_distance_nm",
        "lateral_offset_nm",
        "intercept_angle_deg",
        "spawn_altitude_bias_m",
        "initial_speed_kt",
    ]:
        if key in conditions:
            numeric[f"conditions.{key}"] = _as_float(conditions.get(key))

    wind_dir = conditions.get("weather", {}).get("wind_dir_deg") if isinstance(conditions.get("weather"), dict) else None
    if _is_number(wind_dir):
        radians = math.radians(float(wind_dir))
        numeric["weather.wind_dir_sin"] = math.sin(radians)
        numeric["weather.wind_dir_cos"] = math.cos(radians)
    _flatten_numeric("weather", {k: v for k, v in weather.items() if k != "wind_dir_deg"}, numeric)
    _flatten_numeric("faults", {k: v for k, v in faults.items() if k != "enabled"}, numeric)
    if neural_observer.get("available") is True:
        _flatten_numeric(
            "observer.hidden_state",
            neural_observer.get("hidden_state_estimates", {}),
            numeric,
        )
        _flatten_numeric(
            "observer.physics_residuals",
            neural_observer.get("physics_residuals", {}),
            numeric,
        )
        _flatten_numeric(
            "observer.quality_flags",
            neural_observer.get("quality_flags", {}),
            numeric,
        )

    categorical: dict[str, str] = {
        "fault_category": str(conditions.get("fault_category") or "none"),
    }
    if neural_observer.get("observer_kind"):
        categorical["observer_kind"] = str(neural_observer.get("observer_kind"))
    for fault in conditions.get("faults_enabled") or []:
        categorical[f"fault_enabled.{fault}"] = "yes"

    return {"numeric": numeric, "categorical": categorical}


def build_feature_schema(rows: list[dict[str, Any]]) -> dict[str, Any]:
    numeric_names: set[str] = set()
    categorical_values: dict[str, set[str]] = {}
    for row in rows:
        payload = _conditions_payload(row)
        numeric_names.update(payload["numeric"].keys())
        for name, value in payload["categorical"].items():
            categorical_values.setdefault(name, set()).add(value)

    categorical_features = {
        name: sorted(values)
        for name, values in sorted(categorical_values.items())
    }
    feature_names = sorted(numeric_names)
    for name, values in categorical_features.items():
        feature_names.extend(f"{name}={value}" for value in values)

    return {
        "numeric_features": sorted(numeric_names),
        "categorical_features": categorical_features,
        "feature_names": feature_names,
    }


def row_to_features(row: dict[str, Any], schema: dict[str, Any]) -> list[float]:
    payload = _conditions_payload(row)
    values: list[float] = []
    numeric = payload["numeric"]
    for name in schema["numeric_features"]:
        values.append(float(numeric.get(name, 0.0)))
    categorical = payload["categorical"]
    for name, choices in schema["categorical_features"].items():
        row_value = categorical.get(name)
        for choice in choices:
            values.append(1.0 if row_value == choice else 0.0)
    return values


def load_target_keys_config(path: Path | None) -> list[str] | None:
    if path is None:
        return None
    payload = _read_json(path)
    keys = payload.get("target_keys") if isinstance(payload, dict) else payload
    if not isinstance(keys, list):
        raise ValueError(f"target keys config must be a list or contain target_keys list: {path}")
    result = [str(key) for key in keys]
    if not result:
        raise ValueError(f"target keys config is empty: {path}")
    return result


def target_keys(
    rows: list[dict[str, Any]],
    target_field: str,
    requested_keys: list[str] | None = None,
) -> list[str]:
    keys: set[str] = set()
    for row in rows:
        target = row.get("target") if isinstance(row.get("target"), dict) else {}
        corrections = target.get(target_field)
        if not isinstance(corrections, dict):
            corrections = target.get("best_pid_corrections")
        if isinstance(corrections, dict):
            keys.update(key for key, value in corrections.items() if _is_number(value))
    if requested_keys is None:
        return sorted(keys)
    missing = [key for key in requested_keys if key not in keys]
    if missing:
        raise ValueError(f"Requested target keys are not present in dataset: {missing}")
    return list(requested_keys)


def row_to_target(row: dict[str, Any], keys: list[str], target_field: str) -> list[float]:
    target = row.get("target") if isinstance(row.get("target"), dict) else {}
    corrections = target.get(target_field)
    if not isinstance(corrections, dict):
        corrections = target.get("best_pid_corrections") if isinstance(target.get("best_pid_corrections"), dict) else {}
    return [_as_float(corrections.get(key)) for key in keys]


def row_weight(row: dict[str, Any]) -> float:
    quality = row.get("quality") if isinstance(row.get("quality"), dict) else {}
    features = quality.get("features") if isinstance(quality.get("features"), dict) else {}
    value = quality.get("quality_weight", features.get("quality_weight", 1.0))
    return max(0.0, _as_float(value, 1.0))


def _safe_scale(array: np.ndarray) -> np.ndarray:
    scale = array.std(axis=0)
    scale[~np.isfinite(scale)] = 1.0
    scale[scale < 1e-9] = 1.0
    return scale


def fit_weighted_ridge(
    x_train: np.ndarray,
    y_train: np.ndarray,
    weights: np.ndarray,
    alpha: float,
) -> dict[str, Any]:
    x_mean = x_train.mean(axis=0)
    x_scale = _safe_scale(x_train)
    y_mean = y_train.mean(axis=0)
    y_scale = _safe_scale(y_train)
    xz = (x_train - x_mean) / x_scale
    yz = (y_train - y_mean) / y_scale
    sqrt_w = np.sqrt(np.maximum(weights, 0.0))[:, None]
    xw = xz * sqrt_w
    yw = yz * sqrt_w
    reg = np.eye(xw.shape[1]) * float(alpha)
    coef = np.linalg.pinv(xw.T @ xw + reg) @ xw.T @ yw
    return {
        "alpha": float(alpha),
        "x_mean": x_mean.tolist(),
        "x_scale": x_scale.tolist(),
        "y_mean": y_mean.tolist(),
        "y_scale": y_scale.tolist(),
        "coef": coef.tolist(),
    }


def predict_matrix(x: np.ndarray, model: dict[str, Any]) -> np.ndarray:
    x_mean = np.asarray(model["x_mean"], dtype=float)
    x_scale = np.asarray(model["x_scale"], dtype=float)
    y_mean = np.asarray(model["y_mean"], dtype=float)
    y_scale = np.asarray(model["y_scale"], dtype=float)
    coef = np.asarray(model["coef"], dtype=float)
    return ((x - x_mean) / x_scale) @ coef * y_scale + y_mean


def predict_corrections(model_payload: dict[str, Any], scenario_or_row: dict[str, Any]) -> dict[str, float]:
    row = scenario_or_row if "conditions" in scenario_or_row and "target" in scenario_or_row else scenario_to_dataset_row(scenario_or_row)
    x = np.asarray([row_to_features(row, model_payload["feature_schema"])], dtype=float)
    y = predict_matrix(x, model_payload["ridge"])[0]
    return {key: float(value) for key, value in zip(model_payload["target_keys"], y)}


def _feature_ood_scores(x: np.ndarray, x_mean: np.ndarray, x_scale: np.ndarray) -> np.ndarray:
    if x.shape[1] == 0:
        return np.zeros((x.shape[0],), dtype=float)
    z = (x - x_mean) / x_scale
    return np.sqrt(np.mean(z * z, axis=1))


def build_feature_ood_reference(
    x_train: np.ndarray,
    feature_names: list[str] | None = None,
    excluded_prefixes: tuple[str, ...] = ("observer.", "observer_kind="),
) -> dict[str, Any]:
    names = feature_names or [f"feature_{index}" for index in range(x_train.shape[1])]
    feature_indices = [
        index
        for index, name in enumerate(names)
        if not any(str(name).startswith(prefix) for prefix in excluded_prefixes)
    ]
    if not feature_indices:
        feature_indices = list(range(x_train.shape[1]))
    x_ref = x_train[:, feature_indices]
    x_mean = x_ref.mean(axis=0)
    x_scale = _safe_scale(x_ref)
    scores = _feature_ood_scores(x_ref, x_mean, x_scale)
    percentile_95 = float(np.percentile(scores, 95))
    train_max = float(np.max(scores)) if scores.size else 0.0
    return {
        "enabled": True,
        "score_kind": "feature_zscore_l2_rms",
        "feature_count": int(x_ref.shape[1]),
        "feature_indices": feature_indices,
        "feature_names": [names[index] for index in feature_indices],
        "excluded_prefixes": list(excluded_prefixes),
        "x_mean": x_mean.tolist(),
        "x_scale": x_scale.tolist(),
        "train_score_mean": float(np.mean(scores)) if scores.size else 0.0,
        "train_score_p95": percentile_95,
        "train_score_max": train_max,
        "max_normalized_l2": max(2.5, train_max * 1.25, percentile_95 * 1.5),
        "fallback_to_baseline_on_ood": True,
    }


def evaluate_feature_ood(
    model_payload: dict[str, Any],
    scenario_or_row: dict[str, Any],
    *,
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    reference = model_payload.get("feature_ood") if isinstance(model_payload.get("feature_ood"), dict) else {}
    cfg = config if isinstance(config, dict) else {}
    enabled = bool(cfg.get("enabled", reference.get("enabled", False)))
    if not enabled or not reference:
        return {
            "enabled": False,
            "score_kind": None,
            "score": None,
            "max_normalized_l2": None,
            "ood_blocked": False,
            "fallback_to_baseline_required": False,
        }

    row = scenario_or_row if "conditions" in scenario_or_row else scenario_to_dataset_row(scenario_or_row)
    x = np.asarray([row_to_features(row, model_payload["feature_schema"])], dtype=float)
    feature_indices = reference.get("feature_indices")
    if isinstance(feature_indices, list) and feature_indices:
        x = x[:, [int(index) for index in feature_indices]]
    x_mean = np.asarray(reference["x_mean"], dtype=float)
    x_scale = np.asarray(reference["x_scale"], dtype=float)
    score = float(_feature_ood_scores(x, x_mean, x_scale)[0])
    threshold = _as_float(cfg.get("max_normalized_l2"), _as_float(reference.get("max_normalized_l2"), 2.5))
    blocked = bool(score > threshold)
    fallback_on_ood = bool(cfg.get("fallback_to_baseline_on_ood", reference.get("fallback_to_baseline_on_ood", True)))
    return {
        "enabled": True,
        "score_kind": str(reference.get("score_kind") or "feature_zscore_l2_rms"),
        "score": score,
        "max_normalized_l2": threshold,
        "ood_blocked": blocked,
        "fallback_to_baseline_required": blocked and fallback_on_ood,
        "fallback_to_baseline_on_ood": fallback_on_ood,
        "reference": {
            "train_score_mean": reference.get("train_score_mean"),
            "train_score_p95": reference.get("train_score_p95"),
            "train_score_max": reference.get("train_score_max"),
            "feature_count": reference.get("feature_count"),
            "excluded_prefixes": reference.get("excluded_prefixes"),
        },
    }


def _weighted_mean(values: np.ndarray, weights: np.ndarray) -> float:
    if values.size == 0:
        return float("nan")
    total_weight = float(weights.sum())
    if total_weight <= 0.0:
        return float(np.mean(values))
    return float(np.sum(values * weights) / total_weight)


def regression_metrics(y_true: np.ndarray, y_pred: np.ndarray, weights: np.ndarray) -> dict[str, Any]:
    err = y_pred - y_true
    abs_err = np.abs(err)
    sq_err = err * err
    target_scale = _safe_scale(y_true)
    normalized_abs = abs_err / target_scale
    normalized_sq = sq_err / (target_scale * target_scale)
    expanded_weights = np.repeat(weights[:, None], y_true.shape[1], axis=1)
    per_target: dict[str, dict[str, float]] = {}
    return {
        "weighted_mae": _weighted_mean(abs_err.ravel(), expanded_weights.ravel()),
        "weighted_rmse": math.sqrt(_weighted_mean(sq_err.ravel(), expanded_weights.ravel())),
        "weighted_normalized_mae": _weighted_mean(normalized_abs.ravel(), expanded_weights.ravel()),
        "weighted_normalized_rmse": math.sqrt(_weighted_mean(normalized_sq.ravel(), expanded_weights.ravel())),
        "unweighted_mae": float(np.mean(abs_err)),
        "unweighted_rmse": float(math.sqrt(np.mean(sq_err))),
        "per_target": per_target,
    }


def evaluate_arrays(
    y_true: np.ndarray,
    y_pred: np.ndarray,
    weights: np.ndarray,
    keys: list[str],
) -> dict[str, Any]:
    metrics = regression_metrics(y_true, y_pred, weights)
    err = np.abs(y_pred - y_true)
    for index, key in enumerate(keys):
        metrics["per_target"][key] = {
            "weighted_mae": _weighted_mean(err[:, index], weights),
            "unweighted_mae": float(np.mean(err[:, index])),
            "target_std": float(_safe_scale(y_true[:, [index]])[0]),
        }
    return metrics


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


def train_model(
    dataset_path: Path = DEFAULT_DATASET,
    out_dir: Path = DEFAULT_OUT_DIR,
    alpha: float = 100.0,
    target_field: str = DEFAULT_TARGET_FIELD,
    target_keys_path: Path | None = None,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    if len(rows) < 4:
        raise ValueError(f"Need at least 4 dataset rows, found {len(rows)}")

    schema = build_feature_schema(rows)
    requested_keys = load_target_keys_config(target_keys_path)
    keys = target_keys(rows, target_field, requested_keys)
    if not keys:
        raise ValueError(f"No numeric targets found under target.{target_field}")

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

    model = fit_weighted_ridge(x[is_train], y[is_train], weights[is_train], alpha)
    feature_ood = build_feature_ood_reference(x[is_train], schema["feature_names"])
    model_payload = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "algorithm": "weighted_multioutput_ridge_numpy",
        "dataset": _relative(dataset_path),
        "target_field": target_field,
        "target_keys_config": None if target_keys_path is None else _relative(target_keys_path),
        "feature_schema": schema,
        "target_keys": keys,
        "split": split,
        "ridge": model,
        "feature_ood": feature_ood,
        "notes": [
            "Offline shadow tuner only: predictions are PID correction suggestions, not live aircraft commands.",
            "Targets are sparse deltas against frozen v2 PID baseline; missing target keys are treated as zero correction.",
            "Rows with quality_weight=0.5 are kept but down-weighted during fitting.",
        ],
    }

    predictions = predict_matrix(x, model)
    zero = np.zeros_like(y)
    train_profiles = [
        str((row.get("target") if isinstance(row.get("target"), dict) else {}).get("best_profile") or "")
        for row, train in zip(rows, is_train)
        if train
    ]
    nearest_profiles = _nearest_profile_predictions(y[is_train], train_profiles, predictions)
    actual_profiles = [
        str((row.get("target") if isinstance(row.get("target"), dict) else {}).get("best_profile") or "")
        for row in rows
    ]

    def metrics_for(mask: np.ndarray) -> dict[str, Any]:
        return {
            "model": evaluate_arrays(y[mask], predictions[mask], weights[mask], keys),
            "zero_correction_baseline": evaluate_arrays(y[mask], zero[mask], weights[mask], keys),
            "nearest_train_profile_match_rate": float(
                np.mean([a == p for a, p, keep in zip(actual_profiles, nearest_profiles, mask) if keep])
            ),
            "row_count": int(mask.sum()),
            "quality_weight_sum": float(weights[mask].sum()),
        }

    metrics = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "model": _relative(out_dir / "model.json"),
        "row_count": len(rows),
        "feature_count": len(schema["feature_names"]),
        "target_count": len(keys),
        "split_counts": {"train": int(is_train.sum()), "test": int(is_test.sum())},
        "fault_categories": dict(Counter((row.get("conditions") or {}).get("fault_category") or "none" for row in rows)),
        "feature_ood": {
            key: value
            for key, value in feature_ood.items()
            if key not in {"x_mean", "x_scale"}
        },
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
                "absolute_error": {
                    key: float(abs(predictions[index, key_index] - y[index, key_index]))
                    for key_index, key in enumerate(keys)
                },
                "feature_ood": evaluate_feature_ood(model_payload, row),
            }
        )

    out_dir.mkdir(parents=True, exist_ok=True)
    _write_json(out_dir / "model.json", model_payload)
    _write_json(out_dir / "metrics.json", metrics)
    _write_jsonl(out_dir / "predictions.jsonl", prediction_rows)
    return metrics


def main() -> None:
    parser = argparse.ArgumentParser(description="Train the first offline neural-PID tuner on Step 3 PID labels.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument(
        "--alpha",
        type=float,
        default=100.0,
        help="Ridge regularization. The v0 dataset is small, so the default intentionally shrinks hard.",
    )
    parser.add_argument("--target-field", default=DEFAULT_TARGET_FIELD)
    parser.add_argument(
        "--target-keys",
        default=None,
        help="Optional JSON file/list restricting model outputs to a core PID correction target set.",
    )
    args = parser.parse_args()

    metrics = train_model(
        dataset_path=Path(args.dataset),
        out_dir=Path(args.out_dir),
        alpha=args.alpha,
        target_field=args.target_field,
        target_keys_path=Path(args.target_keys) if args.target_keys else None,
    )
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
