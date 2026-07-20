from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_HEADS = ROOT / "config" / "neural_pid_actor_heads_v1.json"
DEFAULT_TARGET_KEYS = ROOT / "config" / "neural_pid_target_v1.json"
DEFAULT_MODEL_EVALUATION = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_metrics.json"
DEFAULT_PREDICTIONS = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_predictions.jsonl"
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "actor_head_readiness.json"
DEFAULT_OUT_MD = DEFAULT_OUT_JSON.with_suffix(".md")

DEFAULT_FORBIDDEN_OUTPUTS = {
    "pitch_cmd_deg",
    "roll_cmd_deg",
    "throttle_norm",
    "speedbrake_norm",
    "brake_norm",
    "rudder_cmd_deg",
    "elevator_cmd_deg",
    "aileron_cmd_deg",
}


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


def _relative(path: Path | None) -> str | None:
    if path is None:
        return None
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _target_keys(payload: Any) -> list[str]:
    keys = payload.get("target_keys") if isinstance(payload, dict) else payload
    if not isinstance(keys, list) or not all(isinstance(key, str) for key in keys):
        raise ValueError("target keys config must be a list or contain a target_keys list")
    return list(keys)


def _weighted_mean(values: list[float], weights: list[float]) -> float | None:
    if not values:
        return None
    total_weight = sum(weights)
    if total_weight <= 0.0:
        return None
    return float(sum(value * weight for value, weight in zip(values, weights)) / total_weight)


def _split_rows(rows: list[dict[str, Any]], split: str) -> list[dict[str, Any]]:
    if split == "all":
        return rows
    return [row for row in rows if row.get("split") == split]


def _head_prediction_metrics(
    *,
    rows: list[dict[str, Any]],
    heads: list[dict[str, Any]],
) -> tuple[bool, dict[str, Any]]:
    if not rows:
        return False, {}

    metrics: dict[str, Any] = {}
    for split in ["train", "test", "all"]:
        split_rows = _split_rows(rows, split)
        split_metrics: dict[str, Any] = {"row_count": len(split_rows), "heads": {}}
        for head in heads:
            head_name = str(head.get("name"))
            keys = [key for key in head.get("keys", []) if isinstance(key, str)]
            errors: list[float] = []
            lookup_errors: list[float] = []
            weights: list[float] = []
            lookup_weights: list[float] = []

            for row in split_rows:
                weight = float(row.get("quality_weight") or 1.0)
                actual = row.get("target") if isinstance(row.get("target"), dict) else {}
                prediction = row.get("prediction") if isinstance(row.get("prediction"), dict) else {}
                lookup_prediction = (
                    row.get("fault_category_lookup_prediction")
                    if isinstance(row.get("fault_category_lookup_prediction"), dict)
                    else {}
                )
                absolute_error = (
                    row.get("absolute_error") if isinstance(row.get("absolute_error"), dict) else {}
                )
                lookup_absolute_error = (
                    row.get("absolute_error_fault_category_lookup")
                    if isinstance(row.get("absolute_error_fault_category_lookup"), dict)
                    else {}
                )

                for key in keys:
                    if key in absolute_error:
                        error = float(absolute_error[key])
                    elif key in actual and key in prediction:
                        error = abs(float(prediction[key]) - float(actual[key]))
                    else:
                        continue
                    errors.append(error)
                    weights.append(weight)

                    if key in lookup_absolute_error:
                        lookup_error = float(lookup_absolute_error[key])
                    elif key in actual and key in lookup_prediction:
                        lookup_error = abs(float(lookup_prediction[key]) - float(actual[key]))
                    else:
                        continue
                    lookup_errors.append(lookup_error)
                    lookup_weights.append(weight)

            weighted_mae = _weighted_mean(errors, weights)
            lookup_weighted_mae = _weighted_mean(lookup_errors, lookup_weights)
            improvement = None
            if weighted_mae is not None and lookup_weighted_mae is not None and lookup_weighted_mae > 0:
                improvement = float(1.0 - weighted_mae / lookup_weighted_mae)

            split_metrics["heads"][head_name] = {
                "target_count": len(keys),
                "error_count": len(errors),
                "weighted_mae": weighted_mae,
                "unweighted_mae": None if not errors else float(sum(errors) / len(errors)),
                "lookup_weighted_mae": lookup_weighted_mae,
                "mae_improvement_vs_lookup": improvement,
            }
        metrics[split] = split_metrics
    return True, metrics


def build_actor_head_readiness(
    *,
    heads_path: Path = DEFAULT_HEADS,
    target_keys_path: Path = DEFAULT_TARGET_KEYS,
    model_evaluation_path: Path = DEFAULT_MODEL_EVALUATION,
    predictions_path: Path = DEFAULT_PREDICTIONS,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
) -> dict[str, Any]:
    heads_config = _read_json(heads_path, {})
    target_keys = _target_keys(_read_json(target_keys_path, {}))
    model_evaluation = _read_json(model_evaluation_path, {})
    prediction_rows = _read_jsonl(predictions_path)

    heads = heads_config.get("heads") if isinstance(heads_config.get("heads"), list) else []
    assigned_keys = [
        key
        for head in heads
        if isinstance(head, dict)
        for key in head.get("keys", [])
        if isinstance(key, str)
    ]
    key_counts = Counter(assigned_keys)
    target_set = set(target_keys)
    assigned_set = set(assigned_keys)
    forbidden = set(heads_config.get("forbidden_outputs") or []) | DEFAULT_FORBIDDEN_OUTPUTS

    missing_keys = sorted(target_set - assigned_set)
    extra_keys = sorted(assigned_set - target_set)
    duplicate_keys = sorted(key for key, count in key_counts.items() if count > 1)
    forbidden_present = sorted(assigned_set & forbidden)
    may_output_direct_controls = bool(heads_config.get("may_output_direct_controls"))
    output_kind = heads_config.get("actor_output_kind")
    partition_ok = not (missing_keys or extra_keys or duplicate_keys)
    output_contract_ok = output_kind == "pid_correction_deltas" and not may_output_direct_controls and not forbidden_present
    contract_ready = partition_ok and output_contract_ok

    head_metrics_available, head_metrics = _head_prediction_metrics(rows=prediction_rows, heads=heads)
    model_test_rows = int(((model_evaluation.get("test") or {}).get("row_count")) or 0)
    contract_blockers = []
    if missing_keys:
        contract_blockers.append("missing_target_keys")
    if extra_keys:
        contract_blockers.append("extra_head_keys")
    if duplicate_keys:
        contract_blockers.append("duplicate_head_keys")
    if output_kind != "pid_correction_deltas":
        contract_blockers.append("actor_output_kind")
    if may_output_direct_controls:
        contract_blockers.append("may_output_direct_controls")
    if forbidden_present:
        contract_blockers.append("forbidden_outputs_present")
    readiness_blockers = list(contract_blockers)
    if model_test_rows < 20:
        readiness_blockers.append("model_test_rows_nontrivial")

    payload = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "heads_config": _relative(heads_path),
        "target_keys_config": _relative(target_keys_path),
        "model_evaluation": _relative(model_evaluation_path),
        "predictions": _relative(predictions_path),
        "contract_ready": contract_ready,
        "ready_for_supervised_pidnn_actor": contract_ready and model_test_rows >= 20,
        "head_metrics_available": head_metrics_available,
        "checks": {
            "partition_ok": partition_ok,
            "output_contract_ok": output_contract_ok,
            "no_missing_target_keys": not missing_keys,
            "no_extra_head_keys": not extra_keys,
            "no_duplicate_head_keys": not duplicate_keys,
            "no_forbidden_outputs": not forbidden_present,
            "model_test_rows_nontrivial": model_test_rows >= 20,
        },
        "contract_blockers": contract_blockers,
        "blockers": readiness_blockers,
        "observed": {
            "target_count": len(target_keys),
            "head_count": len(heads),
            "assigned_key_count": len(assigned_keys),
            "prediction_rows": len(prediction_rows),
            "model_test_rows": model_test_rows,
        },
        "head_partition": [
            {
                "name": head.get("name"),
                "role": head.get("role"),
                "target_count": len(head.get("keys", [])),
                "keys": head.get("keys", []),
            }
            for head in heads
            if isinstance(head, dict)
        ],
        "validation": {
            "missing_keys": missing_keys,
            "extra_keys": extra_keys,
            "duplicate_keys": duplicate_keys,
            "forbidden_outputs_present": forbidden_present,
        },
        "head_metrics": head_metrics,
        "notes": [
            "This is an actor-head contract/readiness report, not PPO training.",
            "The heads partition the advisory PID correction targets into vertical, lateral, and energy/drag groups.",
            "ready_for_supervised_pidnn_actor additionally expects at least 20 held-out test rows; the head contract can be valid before the dataset gate is complete.",
        ],
    }
    _write_json(out_json, payload)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(render_markdown(payload), encoding="utf-8")
    return payload


def _fmt(value: Any) -> str:
    if value is None:
        return "-"
    if isinstance(value, float):
        if not math.isfinite(value):
            return "-"
        return f"{value:.4f}"
    return str(value)


def render_markdown(payload: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID Actor Head Readiness",
        "",
        f"Created: {payload['created_at']}",
        "",
        f"- Contract ready: `{payload['contract_ready']}`",
        f"- Ready for supervised PIDNN actor: `{payload['ready_for_supervised_pidnn_actor']}`",
        f"- Head metrics available: `{payload['head_metrics_available']}`",
        f"- Targets: `{payload['observed']['target_count']}`",
        f"- Heads: `{payload['observed']['head_count']}`",
        f"- Prediction rows: `{payload['observed']['prediction_rows']}`",
        f"- Model test rows: `{payload['observed']['model_test_rows']}`",
        "",
        "## Blockers",
        "",
    ]
    if payload["blockers"]:
        lines.extend(f"- `{item}`" for item in payload["blockers"])
    else:
        lines.append("- None")

    lines.extend(["", "## Contract Blockers", ""])
    if payload["contract_blockers"]:
        lines.extend(f"- `{item}`" for item in payload["contract_blockers"])
    else:
        lines.append("- None")

    lines.extend(["", "## Heads", "", "| Head | Targets | Role |", "| --- | ---: | --- |"])
    for head in payload["head_partition"]:
        lines.append(f"| `{head['name']}` | {head['target_count']} | {head.get('role') or '-'} |")

    if payload["head_metrics_available"]:
        lines.extend(["", "## Test Head Metrics", "", "| Head | Weighted MAE | Lookup weighted MAE | Improvement vs lookup |", "| --- | ---: | ---: | ---: |"])
        test_heads = ((payload.get("head_metrics") or {}).get("test") or {}).get("heads") or {}
        for name, metrics in test_heads.items():
            lines.append(
                f"| `{name}` | {_fmt(metrics.get('weighted_mae'))} | "
                f"{_fmt(metrics.get('lookup_weighted_mae'))} | {_fmt(metrics.get('mae_improvement_vs_lookup'))} |"
            )

    lines.extend(["", "## Notes", ""])
    lines.extend(f"- {note}" for note in payload["notes"])
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate Neural-PID multi-head actor contract and report head metrics.")
    parser.add_argument("--heads", default=str(DEFAULT_HEADS))
    parser.add_argument("--target-keys", default=str(DEFAULT_TARGET_KEYS))
    parser.add_argument("--model-evaluation", default=str(DEFAULT_MODEL_EVALUATION))
    parser.add_argument("--predictions", default=str(DEFAULT_PREDICTIONS))
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    args = parser.parse_args()

    payload = build_actor_head_readiness(
        heads_path=Path(args.heads),
        target_keys_path=Path(args.target_keys),
        model_evaluation_path=Path(args.model_evaluation),
        predictions_path=Path(args.predictions),
        out_json=Path(args.out_json),
        out_md=Path(args.out_md),
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
