from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONTRACT = ROOT / "config" / "neural_pid_ppo_contract_v1.json"
DEFAULT_STRATEGY_STATUS = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "strategy_status.json"
DEFAULT_READINESS = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_gate.json"
DEFAULT_DATASET_SUMMARY = ROOT / "datasets" / "step3_pid_corrections_v0" / "summary.json"
DEFAULT_MODEL_EVALUATION = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_metrics.json"
DEFAULT_OBSERVER_MODEL = ROOT / "models" / "neural_pid_observer_v1" / "model.json"
DEFAULT_OBSERVER_METRICS = ROOT / "models" / "neural_pid_observer_v1" / "metrics.json"
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "ppo_readiness.json"
DEFAULT_OUT_MD = DEFAULT_OUT_JSON.with_suffix(".md")


def _read_json(path: Path, default: Any = None) -> Any:
    if not path.exists():
        return default
    return json.loads(path.read_text(encoding="utf-8"))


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


def _check_passed(readiness: dict[str, Any], name: str) -> bool:
    for check in readiness.get("checks") or []:
        if isinstance(check, dict) and check.get("name") == name:
            return bool(check.get("passed"))
    return False


def _stage_status(strategy: dict[str, Any], key: str) -> str | None:
    for stage in strategy.get("stages") or []:
        if isinstance(stage, dict) and stage.get("key") == key:
            return str(stage.get("status"))
    return None


def _loss_term_readiness(contract: dict[str, Any]) -> dict[str, Any]:
    terms: dict[str, Any] = {}
    raw_terms = contract.get("loss_terms") if isinstance(contract.get("loss_terms"), dict) else {}
    for name, payload in raw_terms.items():
        if not isinstance(payload, dict):
            continue
        enabled = bool(payload.get("enabled"))
        terms[name] = {
            "enabled_for_offline_diagnostics": enabled and name != "L_ppo",
            "enabled_for_ppo_training": enabled and bool(contract.get("training_enabled")),
            "source": payload.get("source"),
            "objective_components": payload.get("objective_components", []),
            "blocked_reason": payload.get("blocked_reason"),
        }
    return terms


def build_ppo_readiness(
    *,
    contract_path: Path = DEFAULT_CONTRACT,
    strategy_status_path: Path = DEFAULT_STRATEGY_STATUS,
    readiness_path: Path = DEFAULT_READINESS,
    dataset_summary_path: Path = DEFAULT_DATASET_SUMMARY,
    model_evaluation_path: Path = DEFAULT_MODEL_EVALUATION,
    observer_model_path: Path = DEFAULT_OBSERVER_MODEL,
    observer_metrics_path: Path = DEFAULT_OBSERVER_METRICS,
    observer_manifest: Path | None = None,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
) -> dict[str, Any]:
    contract = _read_json(contract_path, {})
    strategy = _read_json(strategy_status_path, {})
    readiness = _read_json(readiness_path, {})
    dataset_summary = _read_json(dataset_summary_path, {})
    model_evaluation = _read_json(model_evaluation_path, {})
    observer_model = _read_json(observer_model_path, {})
    observer_metrics = _read_json(observer_metrics_path, {})

    hard_gates = contract.get("hard_gates") if isinstance(contract.get("hard_gates"), dict) else {}
    min_labels = int(hard_gates.get("min_labels") or 120)
    label_count = int(dataset_summary.get("row_count") or (strategy.get("summary") or {}).get("label_count") or 0)
    objective_metrics = dataset_summary.get("neural_pid_objective_metrics") or {}
    rows_with_objective = int(objective_metrics.get("rows_with_objective") or 0)
    rows_missing_objective = int(objective_metrics.get("rows_missing_objective") or 0)
    model_test_rows = int(((model_evaluation.get("test") or {}).get("row_count")) or 0)
    observer_manifest_exists = observer_manifest is not None and observer_manifest.exists()
    observer_model_ready = (
        observer_model_path.exists()
        and observer_metrics_path.exists()
        and not bool(observer_model.get("live_control_consumes_observer"))
        and not bool(observer_model.get("direct_neural_control_allowed"))
        and int(observer_metrics.get("target_count") or 0) > 0
    )
    pd_pinn_status = observer_model.get("pd_pinn_status") if isinstance(observer_model.get("pd_pinn_status"), dict) else {}
    observer_pinn_ready = (
        observer_model_ready
        and bool(pd_pinn_status.get("trained_pinn"))
        and bool(pd_pinn_status.get("uses_physics_residual_auxiliary_loss"))
    )

    checks = {
        "contract_training_enabled": bool(contract.get("training_enabled")),
        "actor_outputs_pid_corrections_only": not bool((contract.get("actor") or {}).get("may_output_direct_controls")),
        "strategy_allows_ppo": bool(strategy.get("ppo_finetuning_allowed")),
        "dataset_min_labels": label_count >= min_labels,
        "dataset_objective_coverage": rows_with_objective >= label_count and rows_missing_objective == 0 and label_count > 0,
        "supervised_pidnn_complete": _stage_status(strategy, "supervised_pidnn") == "complete",
        "shield_complete": _stage_status(strategy, "shield") == "complete",
        "shadow_mode_complete": _stage_status(strategy, "shadow_mode") == "complete",
        "live_ab_ready": bool((strategy.get("summary") or {}).get("ready_for_live_ab")) and bool(readiness.get("ready_for_live_ab")),
        "observer_model_ready": observer_model_ready,
        "observer_pinn_ready": observer_pinn_ready or observer_manifest_exists,
        "model_test_rows_nontrivial": model_test_rows >= 20,
    }
    blockers = [name for name, passed in checks.items() if not passed]
    training_allowed = not blockers
    direct_neural_control_allowed = False

    payload = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "contract": _relative(contract_path),
        "strategy_status": _relative(strategy_status_path),
        "readiness_gate": _relative(readiness_path),
        "dataset_summary": _relative(dataset_summary_path),
        "model_evaluation": _relative(model_evaluation_path),
        "observer_manifest": _relative(observer_manifest),
        "observer_model": _relative(observer_model_path),
        "observer_metrics": _relative(observer_metrics_path),
        "training_allowed": training_allowed,
        "direct_neural_control_allowed": direct_neural_control_allowed,
        "actor_output_contract": {
            "output_kind": (contract.get("actor") or {}).get("output_kind"),
            "target_keys_config": (contract.get("actor") or {}).get("target_keys_config"),
            "may_output_direct_controls": bool((contract.get("actor") or {}).get("may_output_direct_controls")),
            "forbidden_outputs": (contract.get("actor") or {}).get("forbidden_outputs", []),
        },
        "checks": checks,
        "blockers": blockers,
        "observed": {
            "label_count": label_count,
            "min_labels": min_labels,
            "rows_with_objective": rows_with_objective,
            "rows_missing_objective": rows_missing_objective,
            "model_test_rows": model_test_rows,
            "strategy_active_stage": strategy.get("active_stage"),
            "observer_model_algorithm": observer_metrics.get("algorithm"),
            "observer_model_targets": observer_metrics.get("target_count"),
            "observer_model_test_weighted_normalized_mae": (
                (observer_metrics.get("test") or {}).get("model") or {}
            ).get("weighted_normalized_mae"),
            "observer_trained_pinn": pd_pinn_status.get("trained_pinn"),
            "observer_uses_physics_residual_auxiliary_loss": pd_pinn_status.get(
                "uses_physics_residual_auxiliary_loss"
            ),
        },
        "loss_terms": _loss_term_readiness(contract),
        "notes": [
            "This readiness report does not train PPO and does not create a PPO manifest.",
            "L_smooth, L_phys, and L_shield are already usable as offline diagnostics through neural_pid_objective/observer/shield.",
            "L_ppo remains disabled until the hard gates pass, the observer/PINN gate passes, and training_enabled is explicitly changed in the contract.",
            "The actor is limited to PID correction deltas/multipliers; direct aircraft controls remain forbidden.",
        ],
    }
    _write_json(out_json, payload)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(render_markdown(payload), encoding="utf-8")
    return payload


def render_markdown(payload: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID PPO Readiness",
        "",
        f"Created: {payload['created_at']}",
        "",
        f"- Training allowed: `{payload['training_allowed']}`",
        f"- Direct neural control allowed: `{payload['direct_neural_control_allowed']}`",
        f"- Contract: `{payload['contract']}`",
        f"- Labels: `{payload['observed']['label_count']}` / `{payload['observed']['min_labels']}`",
        f"- Active stage: `{payload['observed']['strategy_active_stage']}`",
        "",
        "## Blockers",
        "",
    ]
    if payload["blockers"]:
        lines.extend(f"- `{item}`" for item in payload["blockers"])
    else:
        lines.append("- None")
    lines.extend(["", "## Loss Terms", "", "| Term | Offline diagnostics | PPO training | Source |", "| --- | --- | --- | --- |"])
    for name, term in payload["loss_terms"].items():
        lines.append(
            f"| `{name}` | `{term['enabled_for_offline_diagnostics']}` | "
            f"`{term['enabled_for_ppo_training']}` | {term.get('source') or '-'} |"
        )
    lines.extend(["", "## Notes", ""])
    lines.extend(f"- {note}" for note in payload["notes"])
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Report safe PPO fine-tuning readiness for Neural-PID.")
    parser.add_argument("--contract", default=str(DEFAULT_CONTRACT))
    parser.add_argument("--strategy-status", default=str(DEFAULT_STRATEGY_STATUS))
    parser.add_argument("--readiness", default=str(DEFAULT_READINESS))
    parser.add_argument("--dataset-summary", default=str(DEFAULT_DATASET_SUMMARY))
    parser.add_argument("--model-evaluation", default=str(DEFAULT_MODEL_EVALUATION))
    parser.add_argument("--observer-model", default=str(DEFAULT_OBSERVER_MODEL))
    parser.add_argument("--observer-metrics", default=str(DEFAULT_OBSERVER_METRICS))
    parser.add_argument("--observer-manifest", default="")
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    args = parser.parse_args()

    payload = build_ppo_readiness(
        contract_path=Path(args.contract),
        strategy_status_path=Path(args.strategy_status),
        readiness_path=Path(args.readiness),
        dataset_summary_path=Path(args.dataset_summary),
        model_evaluation_path=Path(args.model_evaluation),
        observer_model_path=Path(args.observer_model),
        observer_metrics_path=Path(args.observer_metrics),
        observer_manifest=Path(args.observer_manifest) if args.observer_manifest else None,
        out_json=Path(args.out_json),
        out_md=Path(args.out_md),
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
