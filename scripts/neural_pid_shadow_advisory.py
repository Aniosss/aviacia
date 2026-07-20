from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.train_neural_pid_tuner import (  # noqa: E402
    DEFAULT_OUT_DIR,
    _relative,
    _write_json,
    _write_jsonl,
    evaluate_feature_ood,
    predict_corrections,
    scenario_to_dataset_row,
)
from scripts.train_neural_pid_multihead_tuner import predict_multihead_corrections  # noqa: E402
from scripts.neural_pid_shield import (  # noqa: E402
    DEFAULT_SHIELD_CONFIG,
    evaluate_runtime_safety,
    load_shield_config,
    shield_pid_corrections,
)


DEFAULT_MODEL = DEFAULT_OUT_DIR / "model.json"
DEFAULT_OUT_DIR = ROOT / "runs" / "shadow_advisory"


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _load_scenarios(path: Path) -> list[dict[str, Any]]:
    payload = _read_json(path)
    if isinstance(payload, list):
        return [item for item in payload if isinstance(item, dict)]
    if isinstance(payload, dict):
        if isinstance(payload.get("scenarios"), list):
            return [item for item in payload["scenarios"] if isinstance(item, dict)]
        return [payload]
    raise ValueError(f"Unsupported scenario JSON shape: {path}")


def _scenario_name(row: dict[str, Any]) -> str:
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    return str(conditions.get("scenario_name") or row.get("label_id") or "")


def predict_model_corrections(model: dict[str, Any], row: dict[str, Any]) -> dict[str, float]:
    algorithm = str(model.get("algorithm") or "")
    if algorithm == "weighted_multihead_ridge_numpy" or isinstance(model.get("heads"), list):
        return predict_multihead_corrections(model, row)
    return predict_corrections(model, row)


def build_advisory(
    model_path: Path,
    scenario_path: Path,
    out_dir: Path,
    run_id: str | None = None,
    shield_config_path: Path | None = DEFAULT_SHIELD_CONFIG,
) -> dict[str, Any]:
    model = _read_json(model_path)
    shield_config = load_shield_config(shield_config_path) if shield_config_path is not None else None
    feature_ood_config = (
        shield_config.get("feature_ood")
        if isinstance(shield_config, dict) and isinstance(shield_config.get("feature_ood"), dict)
        else None
    )
    scenarios = _load_scenarios(scenario_path)
    if not scenarios:
        raise ValueError(f"No scenarios found in {scenario_path}")

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_name = run_id or f"{timestamp}_{scenario_path.stem}"
    run_dir = out_dir / run_name
    records: list[dict[str, Any]] = []
    for index, scenario in enumerate(scenarios):
        row = scenario_to_dataset_row(scenario)
        prediction = predict_model_corrections(model, row)
        shield = shield_pid_corrections(prediction, config=shield_config) if shield_config is not None else None
        runtime_safety = evaluate_runtime_safety(
            scenario.get("runtime_safety") if isinstance(scenario.get("runtime_safety"), dict) else None,
            config=shield_config,
        ) if shield_config is not None else None
        feature_ood = evaluate_feature_ood(model, row, config=feature_ood_config)
        correction_fallback = False if shield is None else bool(shield["fallback_to_baseline_required"])
        runtime_safety_fallback = False if runtime_safety is None else bool(
            runtime_safety.get("fallback_to_baseline_required")
        )
        feature_ood_fallback = bool(feature_ood.get("fallback_to_baseline_required"))
        conditions = row["conditions"]
        record = {
            "schema_version": 1,
            "created_at": datetime.now().isoformat(),
            "model": _relative(model_path),
            "scenario_source": _relative(scenario_path),
            "scenario_index": index,
            "scenario_name": _scenario_name(row),
            "fault_category": conditions.get("fault_category"),
            "faults_enabled": conditions.get("faults_enabled", []),
            "applied_to_controller": False,
            "advisory_mode": "shadow_only",
            "model_algorithm": model.get("algorithm"),
            "target_field": model.get("target_field"),
            "target_keys": model.get("target_keys", []),
            "predicted_pid_corrections": prediction,
            "shield": shield,
            "runtime_safety": runtime_safety,
            "feature_ood": feature_ood,
            "shielded_pid_corrections": None if shield is None else shield["shielded_pid_corrections"],
            "fallback_to_baseline_required": correction_fallback or runtime_safety_fallback or feature_ood_fallback,
            "fallback_reasons": [
                reason
                for reason, active in [
                    ("correction_shield", correction_fallback),
                    ("runtime_safety", runtime_safety_fallback),
                    ("feature_ood", feature_ood_fallback),
                ]
                if active
            ],
            "conditions": conditions,
            "notes": [
                "Do not apply this to live aircraft control yet.",
                "Log this next to the live run; compare it against the later sweep-selected best profile.",
                "If fallback_to_baseline_required is true, future live integration must ignore the neural correction.",
            ],
        }
        records.append(record)

    shield_activation_count = sum(
        int((record.get("shield") or {}).get("activation_count") or 0)
        for record in records
    )
    shield_fallback_count = sum(1 for record in records if record.get("fallback_to_baseline_required"))
    correction_shield_fallback_count = sum(
        1
        for record in records
        if isinstance(record.get("shield"), dict) and record["shield"].get("fallback_to_baseline_required")
    )
    feature_ood_fallback_count = sum(
        1
        for record in records
        if isinstance(record.get("feature_ood"), dict) and record["feature_ood"].get("fallback_to_baseline_required")
    )
    runtime_safety_fallback_count = sum(
        1
        for record in records
        if isinstance(record.get("runtime_safety"), dict)
        and record["runtime_safety"].get("fallback_to_baseline_required")
    )
    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "run_id": run_name,
        "model": _relative(model_path),
        "scenario_source": _relative(scenario_path),
        "out_dir": _relative(run_dir),
        "scenario_count": len(records),
        "target_count": len(model.get("target_keys", [])),
        "fault_categories": dict(Counter(record["fault_category"] for record in records)),
        "advisory_jsonl": _relative(run_dir / "advisory.jsonl"),
        "applied_to_controller": False,
        "shield_config": None if shield_config_path is None else _relative(Path(shield_config_path)),
        "shield_activation_count": shield_activation_count,
        "shield_fallback_count": correction_shield_fallback_count,
        "feature_ood_fallback_count": feature_ood_fallback_count,
        "runtime_safety_fallback_count": runtime_safety_fallback_count,
        "safety_fallback_count": shield_fallback_count,
        "all_records_passed_shield_without_fallback": correction_shield_fallback_count == 0,
        "all_records_passed_safety_without_fallback": shield_fallback_count == 0,
    }

    _write_jsonl(run_dir / "advisory.jsonl", records)
    _write_json(run_dir / "summary.json", summary)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Write neural-PID shadow advisories for scenario JSON without applying them.")
    parser.add_argument("--model", default=str(DEFAULT_MODEL))
    parser.add_argument("--scenario", required=True, help="Scenario JSON file, list, or object.")
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--run-id", default=None)
    parser.add_argument(
        "--shield-config",
        default=str(DEFAULT_SHIELD_CONFIG),
        help="Shield config JSON. Use an empty string to disable shield logging.",
    )
    args = parser.parse_args()

    summary = build_advisory(
        model_path=Path(args.model),
        scenario_path=Path(args.scenario),
        out_dir=Path(args.out_dir),
        run_id=args.run_id,
        shield_config_path=Path(args.shield_config) if args.shield_config else None,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
