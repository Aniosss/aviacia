from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_STATUS_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "status.json"
DEFAULT_READINESS_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_gate.json"
DEFAULT_DATASET_SUMMARY_JSON = ROOT / "datasets" / "step3_pid_corrections_v0" / "summary.json"
DEFAULT_MODEL_EVALUATION_JSON = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_metrics.json"
DEFAULT_SHIELD_CONFIG = ROOT / "config" / "neural_pid_shield_v1.json"
DEFAULT_BASELINE_MANIFEST = ROOT / "baselines" / "xppython_udp_uuee06r_pid_v2_accepted_20260701" / "manifest.json"
DEFAULT_BASELINE_PROFILE = ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json"
DEFAULT_SCENARIO_POOL = ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "all.json"
DEFAULT_ARCHITECTURE_DOC = ROOT / "docs" / "neural_pid_rl_pinn_architecture.md"
DEFAULT_OBSERVER_SCAFFOLD = ROOT / "scripts" / "neural_pid_observer.py"
DEFAULT_OBSERVER_MODEL = ROOT / "models" / "neural_pid_observer_v1" / "model.json"
DEFAULT_OBSERVER_METRICS = ROOT / "models" / "neural_pid_observer_v1" / "metrics.json"
DEFAULT_FREEZE_VALIDATION = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "freeze_validation.json"
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "strategy_status.json"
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


def _stage(
    key: str,
    title: str,
    status: str,
    evidence: dict[str, Any],
    blockers: list[str] | None = None,
    next_action: str | None = None,
) -> dict[str, Any]:
    return {
        "key": key,
        "title": title,
        "status": status,
        "evidence": evidence,
        "blockers": blockers or [],
        "next_action": next_action,
    }


def build_strategy_status(
    *,
    status_json: Path = DEFAULT_STATUS_JSON,
    readiness_json: Path = DEFAULT_READINESS_JSON,
    dataset_summary_json: Path = DEFAULT_DATASET_SUMMARY_JSON,
    model_evaluation_json: Path = DEFAULT_MODEL_EVALUATION_JSON,
    shield_config: Path = DEFAULT_SHIELD_CONFIG,
    baseline_manifest: Path = DEFAULT_BASELINE_MANIFEST,
    baseline_profile: Path = DEFAULT_BASELINE_PROFILE,
    scenario_pool: Path = DEFAULT_SCENARIO_POOL,
    architecture_doc: Path = DEFAULT_ARCHITECTURE_DOC,
    observer_scaffold: Path = DEFAULT_OBSERVER_SCAFFOLD,
    observer_model: Path = DEFAULT_OBSERVER_MODEL,
    observer_metrics: Path = DEFAULT_OBSERVER_METRICS,
    freeze_validation: Path = DEFAULT_FREEZE_VALIDATION,
    observer_manifest: Path | None = None,
    ppo_manifest: Path | None = None,
    frozen_model_manifest: Path | None = None,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
) -> dict[str, Any]:
    status_payload = _read_json(status_json, {})
    readiness = _read_json(readiness_json, {})
    dataset_summary = _read_json(dataset_summary_json, {})
    model_evaluation = _read_json(model_evaluation_json, {})
    shield_payload = _read_json(shield_config, {})
    observer_model_payload = _read_json(observer_model, {})
    observer_metrics_payload = _read_json(observer_metrics, {})
    freeze_validation_payload = _read_json(freeze_validation, {})

    label_count = int(status_payload.get("current_label_count") or dataset_summary.get("row_count") or 0)
    min_labels = int((readiness.get("thresholds") or {}).get("min_labels") or 120)
    objective_metrics = dataset_summary.get("neural_pid_objective_metrics") or {}
    rows_with_objective = int(objective_metrics.get("rows_with_objective") or 0)
    rows_missing_objective = int(objective_metrics.get("rows_missing_objective") or 0)
    target_count = int((model_evaluation.get("target_count") or (readiness.get("observed") or {}).get("target_count") or 0))
    test_metrics = model_evaluation.get("test") if isinstance(model_evaluation.get("test"), dict) else {}

    baseline_ready = baseline_manifest.exists() and baseline_profile.exists()
    scenario_pool_ready = scenario_pool.exists()
    dataset_has_objective = label_count > 0 and rows_with_objective >= label_count and rows_missing_objective == 0
    dataset_ready = label_count >= min_labels and dataset_has_objective
    model_ready = (
        _check_passed(readiness, "model_test_rows")
        and _check_passed(readiness, "model_beats_zero_mae")
        and _check_passed(readiness, "model_beats_zero_rmse")
        and _check_passed(readiness, "model_beats_lookup_mae")
        and _check_passed(readiness, "model_beats_lookup_rmse")
    )
    shield_ready = shield_config.exists() and bool((readiness.get("observed") or {}).get("shield_fallback_count", 0) == 0)
    shadow_ready = (
        _check_passed(readiness, "shadow_advisory_safety")
        and _check_passed(readiness, "shadow_shield_safety")
        and _check_passed(readiness, "accepted_shadow_comparisons")
        and _check_passed(readiness, "accepted_shadow_fault_coverage")
    )
    live_ab_ready = bool(readiness.get("ready_for_live_ab"))
    observer_scaffold_ready = observer_scaffold.exists()
    observer_model_ready = (
        observer_model.exists()
        and observer_metrics.exists()
        and not bool(observer_model_payload.get("live_control_consumes_observer"))
        and not bool(observer_model_payload.get("direct_neural_control_allowed"))
        and int(observer_metrics_payload.get("target_count") or 0) > 0
    )
    observer_pd_pinn = observer_model_payload.get("pd_pinn_status") if isinstance(observer_model_payload.get("pd_pinn_status"), dict) else {}
    observer_pinn_ready = (
        observer_model_ready
        and bool(observer_pd_pinn.get("trained_pinn"))
        and bool(observer_pd_pinn.get("uses_physics_residual_auxiliary_loss"))
    )
    legacy_observer_ready = observer_manifest is not None and observer_manifest.exists()
    observer_ready = observer_pinn_ready or legacy_observer_ready
    observer_blocker = "supervised observer exists, but trained PINN/PD-PINN residual gate has not passed"
    if observer_model_ready and bool(observer_pd_pinn.get("uses_physics_residual_auxiliary_loss")):
        observer_blocker = "residual auxiliary observer exists, but neural PINN/PD-PINN training has not passed"
    ppo_ready = ppo_manifest is not None and ppo_manifest.exists()
    freeze_validation_ready = bool(freeze_validation_payload.get("freeze_allowed"))
    frozen_manifest_ready = frozen_model_manifest is not None and frozen_model_manifest.exists()
    frozen_ready = frozen_manifest_ready and freeze_validation_ready

    dataset_blockers: list[str] = []
    if label_count < min_labels:
        dataset_blockers.append(f"need {min_labels - label_count} more labels for minimum {min_labels}")
    if not dataset_has_objective:
        dataset_blockers.append("not every label has neural_pid_objective coverage")

    model_blockers: list[str] = []
    if not dataset_ready:
        model_blockers.append("dataset gate is not complete")
    if not _check_passed(readiness, "model_test_rows"):
        model_blockers.append("model test split is too small for live A/B readiness")
    baseline_checks = (
        "model_beats_zero_mae",
        "model_beats_zero_rmse",
        "model_beats_lookup_mae",
        "model_beats_lookup_rmse",
    )
    if not all(_check_passed(readiness, check) for check in baseline_checks):
        improvements = (readiness.get("observed") or {}).get("model_improvements") or {}
        model_blockers.append(f"supervised PIDNN has not beaten zero/lookup baselines: {improvements}")

    stages = [
        _stage(
            "baseline_pid",
            "Freeze classical baseline PID",
            "complete" if baseline_ready else "blocked",
            {
                "baseline_manifest": _relative(baseline_manifest),
                "baseline_profile": _relative(baseline_profile),
                "baseline_manifest_exists": baseline_manifest.exists(),
                "baseline_profile_exists": baseline_profile.exists(),
            },
            [] if baseline_ready else ["baseline manifest/profile missing"],
            None if baseline_ready else "Restore or freeze the accepted XPPython UDP PID baseline.",
        ),
        _stage(
            "scenario_randomization",
            "Generate randomized clean/fault scenarios",
            "complete" if scenario_pool_ready else "blocked",
            {
                "scenario_pool": _relative(scenario_pool),
                "scenario_pool_exists": scenario_pool.exists(),
                "next_batch_count": status_payload.get("next_batch_count"),
                "next_batch_by_fault_category": status_payload.get("next_batch_by_fault_category"),
            },
            [] if scenario_pool_ready else ["quality scenario pool missing"],
            None if scenario_pool_ready else "Regenerate xppython_06r_quality_v1 scenario pool.",
        ),
        _stage(
            "optimizer_dataset",
            "Sweep scenarios into scenario-labels",
            "complete" if dataset_ready else "in_progress",
            {
                "label_count": label_count,
                "min_labels": min_labels,
                "rows_with_objective": rows_with_objective,
                "rows_missing_objective": rows_missing_objective,
                "dataset_summary": _relative(dataset_summary_json),
            },
            dataset_blockers,
            "Continue guarded XPPython collection and refresh artifacts after each accepted sweep." if dataset_blockers else None,
        ),
        _stage(
            "supervised_pidnn",
            "Train supervised multi-head PIDNN tuner",
            "complete" if model_ready and dataset_ready else "blocked",
            {
                "model_evaluation": _relative(model_evaluation_json),
                "target_count": target_count,
                "test_rows": test_metrics.get("row_count"),
                "model_improvements": (readiness.get("observed") or {}).get("model_improvements"),
            },
            model_blockers,
            "Keep neural-PID in shadow mode; improve label coverage before enlarging the model." if model_blockers else None,
        ),
        _stage(
            "shield",
            "Guard PID corrections with shield",
            "complete" if shield_ready else "blocked",
            {
                "shield_config": _relative(shield_config),
                "shield_config_exists": shield_config.exists(),
                "shield_name": shield_payload.get("name"),
                "shield_fallback_count": (readiness.get("observed") or {}).get("shield_fallback_count"),
                "shield_activation_count": (readiness.get("observed") or {}).get("shield_activation_count"),
            },
            [] if shield_ready else ["shield config missing or fallback records present"],
            None if shield_ready else "Inspect shield activations before any live A/B.",
        ),
        _stage(
            "shadow_mode",
            "Compare neural suggestions against sweep-best labels",
            "complete" if shadow_ready else "in_progress",
            {
                "accepted_shadow_count": (readiness.get("observed") or {}).get("accepted_shadow_count"),
                "accepted_shadow_fault_categories": (readiness.get("observed") or {}).get("accepted_shadow_fault_categories"),
                "applied_to_controller_true_count": status_payload.get("applied_to_controller_true_count"),
            },
            [] if shadow_ready else ["shadow comparison coverage/safety gate is not complete"],
            "Run more accepted sweeps with shadow advisory enabled." if not shadow_ready else None,
        ),
        _stage(
            "live_ab",
            "Run frozen PID vs shielded neural-PID live A/B",
            "ready" if live_ab_ready else "blocked",
            {
                "readiness_gate": _relative(readiness_json),
                "ready_for_live_ab": live_ab_ready,
                "ready_for_neural_control": bool(readiness.get("ready_for_neural_control")),
                "blocker_count": len(readiness.get("blockers") or []),
            },
            [] if live_ab_ready else [str(item.get("name")) for item in readiness.get("blockers") or []],
            "Do not run live A/B until readiness_gate.ready_for_live_ab is true." if not live_ab_ready else "Create a one-scenario A/B runner; neural output must remain shielded PID multipliers only.",
        ),
        _stage(
            "observer_scaffold",
            "Extract deterministic physics-informed observer features",
            "complete" if observer_scaffold_ready else "blocked",
            {
                "observer_scaffold": _relative(observer_scaffold),
                "observer_scaffold_exists": observer_scaffold_ready,
                "observer_kind": "deterministic_pd_pinn_scaffold",
                "feeds_live_controller": False,
            },
            [] if observer_scaffold_ready else ["observer feature extractor is missing"],
            None if observer_scaffold_ready else "Add an offline telemetry-to-hidden-state feature extractor before training a PINN observer.",
        ),
        _stage(
            "observer_model",
            "Train supervised hidden-state observer baseline",
            "complete" if observer_model_ready else "blocked",
            {
                "observer_model": _relative(observer_model),
                "observer_metrics": _relative(observer_metrics),
                "observer_model_exists": observer_model.exists(),
                "observer_metrics_exists": observer_metrics.exists(),
                "algorithm": observer_metrics_payload.get("algorithm"),
                "row_count": observer_metrics_payload.get("row_count"),
                "feature_count": observer_metrics_payload.get("feature_count"),
                "target_count": observer_metrics_payload.get("target_count"),
                "test_weighted_normalized_mae": (
                    (observer_metrics_payload.get("test") or {}).get("model") or {}
                ).get("weighted_normalized_mae"),
                "live_control_consumes_observer": observer_model_payload.get("live_control_consumes_observer"),
                "direct_neural_control_allowed": observer_model_payload.get("direct_neural_control_allowed"),
            },
            [] if observer_model_ready else ["supervised observer model artifact is missing or unsafe"],
            None if observer_model_ready else "Train the offline supervised observer baseline from observer_targets.jsonl.",
        ),
        _stage(
            "observer",
            "Train physics-informed observer / PD-PINN",
            "complete" if observer_ready else "blocked",
            {
                "observer_manifest": _relative(observer_manifest),
                "observer_manifest_exists": legacy_observer_ready,
                "observer_model": _relative(observer_model),
                "observer_model_ready": observer_model_ready,
                "trained_pinn": observer_pd_pinn.get("trained_pinn"),
                "uses_physics_residual_auxiliary_loss": observer_pd_pinn.get("uses_physics_residual_auxiliary_loss"),
                "observer_scaffold": _relative(observer_scaffold),
                "observer_scaffold_exists": observer_scaffold_ready,
            },
            [] if observer_ready else [observer_blocker],
            "Add physics residual auxiliary training before PPO is allowed." if not observer_ready else None,
        ),
        _stage(
            "ppo_finetuning",
            "Fine-tune PID multipliers with PPO",
            "complete" if ppo_ready else "blocked",
            {
                "ppo_manifest": _relative(ppo_manifest),
                "ppo_manifest_exists": ppo_ready,
                "actor_output_contract": "PID correction deltas/multipliers only; never direct yoke/throttle in v1",
            },
            [] if ppo_ready else ["PPO is blocked until supervised PIDNN, shield, shadow, live A/B, and observer gates are satisfied"],
            "Keep using neural_pid_objective as reward shaping; do not enable direct neural aircraft control.",
        ),
        _stage(
            "freeze_validate",
            "Freeze weights and validate on unseen faults",
            "complete" if frozen_ready else "blocked",
            {
                "frozen_model_manifest": _relative(frozen_model_manifest),
                "frozen_model_manifest_exists": frozen_manifest_ready,
                "freeze_validation": _relative(freeze_validation),
                "freeze_validation_exists": freeze_validation.exists(),
                "freeze_allowed": freeze_validation_payload.get("freeze_allowed"),
                "unseen_rows": (freeze_validation_payload.get("observed") or {}).get("unseen_rows"),
                "unseen_fault_categories": (
                    (freeze_validation_payload.get("observed") or {}).get("unseen_fault_categories")
                ),
                "improvements": (freeze_validation_payload.get("observed") or {}).get("improvements"),
            },
            []
            if frozen_ready
            else [
                *(str(item.get("name")) for item in freeze_validation_payload.get("blockers") or []),
                *([] if frozen_manifest_ready else ["frozen model manifest is missing"]),
            ],
            "Only freeze after unseen-fault validation proves adaptation beyond lookup behavior.",
        ),
    ]

    active_stage = next((stage for stage in stages if stage["status"] != "complete"), stages[-1])
    direct_neural_control_allowed = False
    ppo_allowed = bool(live_ab_ready and observer_ready and model_ready and shield_ready and shadow_ready)
    payload = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "architecture_doc": _relative(architecture_doc),
        "active_stage": active_stage["key"],
        "direct_neural_control_allowed": direct_neural_control_allowed,
        "ppo_finetuning_allowed": ppo_allowed,
        "summary": {
            "label_count": label_count,
            "min_labels": min_labels,
            "ready_for_live_ab": live_ab_ready,
            "ready_for_neural_control": False,
            "next_live_command": status_payload.get("next_live_command"),
        },
        "stages": stages,
        "notes": [
            "The live controller remains classical PID. Neural output is limited to shielded PID correction deltas/multipliers.",
            "PPO is a late fine-tuning layer and is not allowed while supervised/shadow/readiness gates are blocked.",
            "A strategy stage marked ready still requires a separate verified experiment artifact before it becomes complete.",
        ],
    }
    _write_json(out_json, payload)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(render_markdown(payload), encoding="utf-8")
    return payload


def render_markdown(payload: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID Strategy Status",
        "",
        f"Created: {payload['created_at']}",
        "",
        f"- Active stage: `{payload['active_stage']}`",
        f"- Direct neural control allowed: `{payload['direct_neural_control_allowed']}`",
        f"- PPO fine-tuning allowed: `{payload['ppo_finetuning_allowed']}`",
        f"- Labels: `{payload['summary']['label_count']}` / `{payload['summary']['min_labels']}`",
        f"- Ready for live A/B: `{payload['summary']['ready_for_live_ab']}`",
        "",
        "## Stages",
        "",
        "| Stage | Status | Blockers | Next action |",
        "| --- | --- | --- | --- |",
    ]
    for stage in payload["stages"]:
        blockers = "; ".join(stage["blockers"]) if stage["blockers"] else "-"
        next_action = stage["next_action"] or "-"
        lines.append(f"| `{stage['key']}` | `{stage['status']}` | {blockers} | {next_action} |")
    lines.extend(["", "## Notes", ""])
    for note in payload["notes"]:
        lines.append(f"- {note}")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Summarize the full Neural-PID/PINN/PPO roadmap gate status.")
    parser.add_argument("--status-json", default=str(DEFAULT_STATUS_JSON))
    parser.add_argument("--readiness-json", default=str(DEFAULT_READINESS_JSON))
    parser.add_argument("--dataset-summary-json", default=str(DEFAULT_DATASET_SUMMARY_JSON))
    parser.add_argument("--model-evaluation-json", default=str(DEFAULT_MODEL_EVALUATION_JSON))
    parser.add_argument("--shield-config", default=str(DEFAULT_SHIELD_CONFIG))
    parser.add_argument("--baseline-manifest", default=str(DEFAULT_BASELINE_MANIFEST))
    parser.add_argument("--baseline-profile", default=str(DEFAULT_BASELINE_PROFILE))
    parser.add_argument("--scenario-pool", default=str(DEFAULT_SCENARIO_POOL))
    parser.add_argument("--architecture-doc", default=str(DEFAULT_ARCHITECTURE_DOC))
    parser.add_argument("--observer-scaffold", default=str(DEFAULT_OBSERVER_SCAFFOLD))
    parser.add_argument("--observer-model", default=str(DEFAULT_OBSERVER_MODEL))
    parser.add_argument("--observer-metrics", default=str(DEFAULT_OBSERVER_METRICS))
    parser.add_argument("--freeze-validation", default=str(DEFAULT_FREEZE_VALIDATION))
    parser.add_argument("--observer-manifest", default="")
    parser.add_argument("--ppo-manifest", default="")
    parser.add_argument("--frozen-model-manifest", default="")
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    args = parser.parse_args()

    observer_manifest = Path(args.observer_manifest) if args.observer_manifest else None
    ppo_manifest = Path(args.ppo_manifest) if args.ppo_manifest else None
    frozen_model_manifest = Path(args.frozen_model_manifest) if args.frozen_model_manifest else None
    payload = build_strategy_status(
        status_json=Path(args.status_json),
        readiness_json=Path(args.readiness_json),
        dataset_summary_json=Path(args.dataset_summary_json),
        model_evaluation_json=Path(args.model_evaluation_json),
        shield_config=Path(args.shield_config),
        baseline_manifest=Path(args.baseline_manifest),
        baseline_profile=Path(args.baseline_profile),
        scenario_pool=Path(args.scenario_pool),
        architecture_doc=Path(args.architecture_doc),
        observer_scaffold=Path(args.observer_scaffold),
        observer_model=Path(args.observer_model),
        observer_metrics=Path(args.observer_metrics),
        freeze_validation=Path(args.freeze_validation),
        observer_manifest=observer_manifest,
        ppo_manifest=ppo_manifest,
        frozen_model_manifest=frozen_model_manifest,
        out_json=Path(args.out_json),
        out_md=Path(args.out_md),
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
