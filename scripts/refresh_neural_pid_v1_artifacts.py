from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.build_step3_pid_corrections_dataset import build_dataset  # noqa: E402
from scripts.build_neural_pid_ppo_episodes import build_ppo_episodes  # noqa: E402
from scripts.build_neural_pid_ppo_rollout_buffer import build_ppo_rollout_buffer  # noqa: E402
from scripts.build_neural_pid_observer_targets import build_observer_targets  # noqa: E402
from scripts.build_vertical_identifiability_status import build_vertical_identifiability_status  # noqa: E402
from scripts.evaluate_neural_pid_tuner import evaluate_model  # noqa: E402
from scripts.neural_pid_actor_heads import build_actor_head_readiness  # noqa: E402
from scripts.neural_pid_freeze_validation import build_freeze_validation  # noqa: E402
from scripts.neural_pid_v1_readiness_gate import build_readiness_gate  # noqa: E402
from scripts.neural_pid_v1_collection_status import build_status, render_markdown  # noqa: E402
from scripts.neural_pid_ppo_readiness import build_ppo_readiness  # noqa: E402
from scripts.neural_pid_strategy_status import build_strategy_status  # noqa: E402
from scripts.plan_neural_pid_dataset_v1_collection import build_plan  # noqa: E402
from scripts.plan_neural_pid_v1_readiness_collection import build_readiness_collection_plan  # noqa: E402
from scripts.summarize_neural_pid_shadow_comparisons import summarize_shadow_comparisons  # noqa: E402
from scripts.train_neural_pid_multihead_tuner import train_multihead_model  # noqa: E402
from scripts.train_neural_pid_observer import train_observer_model  # noqa: E402
from scripts.train_neural_pid_tuner import train_model  # noqa: E402
from scripts.update_readiness_repair_backlog import update_repair_backlog  # noqa: E402


DEFAULT_SWEEPS_DIR = ROOT / "runs" / "sweeps"
DEFAULT_DATASET_DIR = ROOT / "datasets" / "step3_pid_corrections_v0"
DEFAULT_DATASET = DEFAULT_DATASET_DIR / "best_pid_corrections_dataset.jsonl"
DEFAULT_REFERENCE_BASELINE = ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json"
DEFAULT_SCENARIOS = ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "all.json"
DEFAULT_COLLECTION_PLAN_DIR = ROOT / "datasets" / "neural_pid_v1_collection_plan"
DEFAULT_TARGET_KEYS = ROOT / "config" / "neural_pid_target_v1.json"
DEFAULT_MODEL_DIR = ROOT / "models" / "neural_pid_tuner_v1_core"
DEFAULT_MULTIHEAD_MODEL_DIR = ROOT / "models" / "neural_pid_tuner_v1_multihead"
DEFAULT_OBSERVER_MODEL_DIR = ROOT / "models" / "neural_pid_observer_v1"
DEFAULT_STATUS_JSON = DEFAULT_COLLECTION_PLAN_DIR / "status.json"
DEFAULT_STATUS_MD = DEFAULT_COLLECTION_PLAN_DIR / "status.md"
DEFAULT_REFRESH_MANIFEST = DEFAULT_COLLECTION_PLAN_DIR / "last_refresh.json"
DEFAULT_SHADOW_COMPARISON_JSON = DEFAULT_COLLECTION_PLAN_DIR / "shadow_comparison_summary.json"
DEFAULT_SHADOW_COMPARISON_MD = DEFAULT_SHADOW_COMPARISON_JSON.with_suffix(".md")
DEFAULT_READINESS_JSON = DEFAULT_COLLECTION_PLAN_DIR / "readiness_gate.json"
DEFAULT_READINESS_MD = DEFAULT_READINESS_JSON.with_suffix(".md")
DEFAULT_VERTICAL_IDENTIFIABILITY_JSON = DEFAULT_COLLECTION_PLAN_DIR / "vertical_identifiability_status.json"
DEFAULT_VERTICAL_IDENTIFIABILITY_MD = DEFAULT_VERTICAL_IDENTIFIABILITY_JSON.with_suffix(".md")
DEFAULT_STRATEGY_STATUS_JSON = DEFAULT_COLLECTION_PLAN_DIR / "strategy_status.json"
DEFAULT_STRATEGY_STATUS_MD = DEFAULT_STRATEGY_STATUS_JSON.with_suffix(".md")
DEFAULT_PPO_READINESS_JSON = DEFAULT_COLLECTION_PLAN_DIR / "ppo_readiness.json"
DEFAULT_PPO_READINESS_MD = DEFAULT_PPO_READINESS_JSON.with_suffix(".md")
DEFAULT_PPO_EPISODES_JSONL = DEFAULT_COLLECTION_PLAN_DIR / "ppo_episodes.jsonl"
DEFAULT_PPO_EPISODES_SUMMARY_JSON = DEFAULT_COLLECTION_PLAN_DIR / "ppo_episodes_summary.json"
DEFAULT_PPO_EPISODES_SUMMARY_MD = DEFAULT_PPO_EPISODES_SUMMARY_JSON.with_suffix(".md")
DEFAULT_PPO_ROLLOUT_JSONL = DEFAULT_COLLECTION_PLAN_DIR / "ppo_rollout_buffer.jsonl"
DEFAULT_PPO_ROLLOUT_SUMMARY_JSON = DEFAULT_COLLECTION_PLAN_DIR / "ppo_rollout_buffer_summary.json"
DEFAULT_PPO_ROLLOUT_SUMMARY_MD = DEFAULT_PPO_ROLLOUT_SUMMARY_JSON.with_suffix(".md")
DEFAULT_OBSERVER_TARGETS_JSONL = DEFAULT_COLLECTION_PLAN_DIR / "observer_targets.jsonl"
DEFAULT_OBSERVER_TARGETS_SUMMARY_JSON = DEFAULT_COLLECTION_PLAN_DIR / "observer_targets_summary.json"
DEFAULT_OBSERVER_TARGETS_SUMMARY_MD = DEFAULT_OBSERVER_TARGETS_SUMMARY_JSON.with_suffix(".md")
DEFAULT_ACTOR_HEADS = ROOT / "config" / "neural_pid_actor_heads_v1.json"
DEFAULT_ACTOR_HEAD_READINESS_JSON = DEFAULT_COLLECTION_PLAN_DIR / "actor_head_readiness.json"
DEFAULT_ACTOR_HEAD_READINESS_MD = DEFAULT_ACTOR_HEAD_READINESS_JSON.with_suffix(".md")
DEFAULT_REPAIR_BACKLOG_JSON = DEFAULT_COLLECTION_PLAN_DIR / "readiness_repair_backlog.json"
DEFAULT_FREEZE_VALIDATION_JSON = DEFAULT_COLLECTION_PLAN_DIR / "freeze_validation.json"
DEFAULT_FREEZE_VALIDATION_MD = DEFAULT_FREEZE_VALIDATION_JSON.with_suffix(".md")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _dataset_change(old_summary: dict[str, Any], new_summary: dict[str, Any]) -> dict[str, Any]:
    keys = [
        "row_count",
        "deduplicated_usable_label_rows_seen",
        "duplicate_scenario_labels_removed",
        "total_live_profile_result_rows_seen",
        "diagnostic_or_rejected_rows_seen",
    ]
    changed = {
        key: {"before": old_summary.get(key), "after": new_summary.get(key)}
        for key in keys
        if old_summary.get(key) != new_summary.get(key)
    }
    return {
        "changed": bool(changed),
        "fields": changed,
    }


def _current_summary(dataset_dir: Path) -> dict[str, Any]:
    summary_path = dataset_dir / "summary.json"
    if not summary_path.exists():
        return {}
    payload = _read_json(summary_path)
    return payload if isinstance(payload, dict) else {}


def dry_run_summary(args: argparse.Namespace) -> dict[str, Any]:
    current = _current_summary(Path(args.dataset_dir))
    status = build_status(
        dataset_path=Path(args.dataset),
        queue_summary_path=Path(args.collection_plan_dir) / "readiness_collection_plan.json",
        next_batch_path=Path(args.collection_plan_dir) / "readiness_next_batch_scenarios.json",
        shadow_root=ROOT / "runs" / "shadow_advisory",
        sweep_root=Path(args.sweeps_dir),
    )
    return {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "mode": "dry_run",
        "would_rebuild_dataset_from": _relative(Path(args.sweeps_dir)),
        "dataset": _relative(Path(args.dataset)),
        "model_dir": _relative(Path(args.model_dir)),
        "current_dataset_summary": {
            "row_count": current.get("row_count"),
            "total_live_profile_result_rows_seen": current.get("total_live_profile_result_rows_seen"),
            "diagnostic_or_rejected_rows_seen": current.get("diagnostic_or_rejected_rows_seen"),
        },
        "current_status": {
            "current_label_count": status.get("current_label_count"),
            "needed_for_min": status.get("needed_for_min"),
            "needed_for_max": status.get("needed_for_max"),
            "latest_collection_status": (status.get("latest_collection_manifest") or {}).get("status"),
            "latest_telemetry_packets": (status.get("latest_collection_manifest") or {}).get("probe_packet_count"),
        },
        "notes": [
            "Dry-run does not rewrite dataset, queue, model, evaluation, or status artifacts.",
            "Run without --dry-run after live sweep results appear.",
        ],
    }


def refresh(args: argparse.Namespace) -> dict[str, Any]:
    dataset_dir = Path(args.dataset_dir)
    dataset_path = Path(args.dataset)
    model_dir = Path(args.model_dir)
    collection_plan_dir = Path(args.collection_plan_dir)
    old_summary = _current_summary(dataset_dir)

    if args.dry_run:
        manifest = dry_run_summary(args)
        print(json.dumps(manifest, ensure_ascii=False, indent=2))
        return manifest

    dataset_summary = build_dataset(
        sweeps_dir=Path(args.sweeps_dir),
        out_dir=dataset_dir,
        reference_baseline=Path(args.reference_baseline),
    )
    change = _dataset_change(old_summary, dataset_summary)
    should_train = bool(change["changed"]) or args.force_train

    plan_summary = build_plan(
        dataset_path=dataset_path,
        scenarios_path=Path(args.scenarios),
        out_dir=collection_plan_dir,
        target_min_labels=args.target_min_labels,
        target_max_labels=args.target_max_labels,
    )
    train_metrics = None
    evaluation_metrics = None
    multihead_metrics = None
    observer_model_metrics = None
    if should_train:
        train_metrics = train_model(
            dataset_path=dataset_path,
            out_dir=model_dir,
            alpha=args.alpha,
            target_keys_path=Path(args.target_keys),
        )
        evaluation_metrics = evaluate_model(
            model_path=model_dir / "model.json",
            dataset_path=dataset_path,
            out_dir=model_dir,
        )
    multihead_model_dir = Path(getattr(args, "multihead_model_dir", DEFAULT_MULTIHEAD_MODEL_DIR))
    should_train_multihead = should_train or args.force_train or not (multihead_model_dir / "model.json").exists()
    if should_train_multihead:
        multihead_metrics = train_multihead_model(
            dataset_path=dataset_path,
            out_dir=multihead_model_dir,
            alpha=args.alpha,
            target_keys_path=Path(args.target_keys),
            actor_heads_path=Path(getattr(args, "actor_heads", DEFAULT_ACTOR_HEADS)),
        )
    elif (multihead_model_dir / "metrics.json").exists():
        multihead_metrics = _read_json(multihead_model_dir / "metrics.json")

    status = build_status(
        dataset_path=dataset_path,
        queue_summary_path=collection_plan_dir / "readiness_collection_plan.json",
        next_batch_path=collection_plan_dir / "readiness_next_batch_scenarios.json",
        shadow_root=ROOT / "runs" / "shadow_advisory",
        sweep_root=Path(args.sweeps_dir),
    )
    _write_json(Path(args.status_json), status)
    status_md = Path(args.status_md)
    status_md.parent.mkdir(parents=True, exist_ok=True)
    status_md.write_text(render_markdown(status), encoding="utf-8")
    shadow_comparison = summarize_shadow_comparisons(
        runs_root=Path(args.sweeps_dir),
        out_json=Path(getattr(args, "shadow_comparison_json", DEFAULT_SHADOW_COMPARISON_JSON)),
        out_md=Path(getattr(args, "shadow_comparison_md", DEFAULT_SHADOW_COMPARISON_MD)),
    )
    vertical_identifiability = build_vertical_identifiability_status(
        out_json=Path(getattr(args, "vertical_identifiability_json", DEFAULT_VERTICAL_IDENTIFIABILITY_JSON)),
        out_md=Path(getattr(args, "vertical_identifiability_md", DEFAULT_VERTICAL_IDENTIFIABILITY_MD)),
    )
    readiness = build_readiness_gate(
        status_json=Path(args.status_json),
        shadow_comparison_json=Path(getattr(args, "shadow_comparison_json", DEFAULT_SHADOW_COMPARISON_JSON)),
        model_evaluation_json=model_dir / "evaluation_metrics.json",
        target_keys_json=Path(args.target_keys),
        out_json=Path(getattr(args, "readiness_json", DEFAULT_READINESS_JSON)),
        out_md=Path(getattr(args, "readiness_md", DEFAULT_READINESS_MD)),
        vertical_identifiability_json=Path(
            getattr(args, "vertical_identifiability_json", DEFAULT_VERTICAL_IDENTIFIABILITY_JSON)
        ),
        min_labels=args.target_min_labels,
    )
    repair_backlog = update_repair_backlog(
        sweeps_dir=Path(args.sweeps_dir),
        out_path=Path(getattr(args, "repair_backlog_json", DEFAULT_REPAIR_BACKLOG_JSON)),
    )
    readiness_collection_plan = build_readiness_collection_plan(
        dataset_path=dataset_path,
        scenarios_path=Path(args.scenarios),
        readiness_path=Path(getattr(args, "readiness_json", DEFAULT_READINESS_JSON)),
        out_dir=collection_plan_dir,
        repair_backlog_path=Path(getattr(args, "repair_backlog_json", DEFAULT_REPAIR_BACKLOG_JSON)),
    )
    status = build_status(
        dataset_path=dataset_path,
        queue_summary_path=collection_plan_dir / "readiness_collection_plan.json",
        next_batch_path=collection_plan_dir / "readiness_next_batch_scenarios.json",
        shadow_root=ROOT / "runs" / "shadow_advisory",
        sweep_root=Path(args.sweeps_dir),
    )
    _write_json(Path(args.status_json), status)
    status_md.write_text(render_markdown(status), encoding="utf-8")
    observer_targets = build_observer_targets(
        dataset_path=dataset_path,
        out_jsonl=Path(getattr(args, "observer_targets_jsonl", DEFAULT_OBSERVER_TARGETS_JSONL)),
        out_summary_json=Path(getattr(args, "observer_targets_summary_json", DEFAULT_OBSERVER_TARGETS_SUMMARY_JSON)),
        out_summary_md=Path(getattr(args, "observer_targets_summary_md", DEFAULT_OBSERVER_TARGETS_SUMMARY_MD)),
    )
    observer_model_dir = Path(getattr(args, "observer_model_dir", DEFAULT_OBSERVER_MODEL_DIR))
    should_train_observer_model = should_train or args.force_train or not (observer_model_dir / "model.json").exists()
    if should_train_observer_model:
        observer_model_metrics = train_observer_model(
            dataset_path=Path(getattr(args, "observer_targets_jsonl", DEFAULT_OBSERVER_TARGETS_JSONL)),
            out_dir=observer_model_dir,
            alpha=args.alpha,
        )
    elif (observer_model_dir / "metrics.json").exists():
        observer_model_metrics = _read_json(observer_model_dir / "metrics.json")
    freeze_validation = build_freeze_validation(
        predictions_path=model_dir / "evaluation_predictions.jsonl",
        evaluation_path=model_dir / "evaluation_metrics.json",
        out_json=Path(getattr(args, "freeze_validation_json", DEFAULT_FREEZE_VALIDATION_JSON)),
        out_md=Path(getattr(args, "freeze_validation_md", DEFAULT_FREEZE_VALIDATION_MD)),
    )
    strategy_status = build_strategy_status(
        status_json=Path(args.status_json),
        readiness_json=Path(getattr(args, "readiness_json", DEFAULT_READINESS_JSON)),
        dataset_summary_json=dataset_dir / "summary.json",
        model_evaluation_json=model_dir / "evaluation_metrics.json",
        observer_model=observer_model_dir / "model.json",
        observer_metrics=observer_model_dir / "metrics.json",
        freeze_validation=Path(getattr(args, "freeze_validation_json", DEFAULT_FREEZE_VALIDATION_JSON)),
        out_json=Path(getattr(args, "strategy_status_json", DEFAULT_STRATEGY_STATUS_JSON)),
        out_md=Path(getattr(args, "strategy_status_md", DEFAULT_STRATEGY_STATUS_MD)),
    )
    ppo_readiness = build_ppo_readiness(
        strategy_status_path=Path(getattr(args, "strategy_status_json", DEFAULT_STRATEGY_STATUS_JSON)),
        readiness_path=Path(getattr(args, "readiness_json", DEFAULT_READINESS_JSON)),
        dataset_summary_path=dataset_dir / "summary.json",
        model_evaluation_path=model_dir / "evaluation_metrics.json",
        observer_model_path=observer_model_dir / "model.json",
        observer_metrics_path=observer_model_dir / "metrics.json",
        out_json=Path(getattr(args, "ppo_readiness_json", DEFAULT_PPO_READINESS_JSON)),
        out_md=Path(getattr(args, "ppo_readiness_md", DEFAULT_PPO_READINESS_MD)),
    )
    ppo_episodes = build_ppo_episodes(
        dataset_path=dataset_path,
        out_jsonl=Path(getattr(args, "ppo_episodes_jsonl", DEFAULT_PPO_EPISODES_JSONL)),
        out_summary_json=Path(getattr(args, "ppo_episodes_summary_json", DEFAULT_PPO_EPISODES_SUMMARY_JSON)),
        out_summary_md=Path(getattr(args, "ppo_episodes_summary_md", DEFAULT_PPO_EPISODES_SUMMARY_MD)),
        limit=(getattr(args, "ppo_episode_limit", 0) or None),
    )
    ppo_rollout_buffer = build_ppo_rollout_buffer(
        dataset_path=dataset_path,
        out_jsonl=Path(getattr(args, "ppo_rollout_jsonl", DEFAULT_PPO_ROLLOUT_JSONL)),
        out_summary_json=Path(getattr(args, "ppo_rollout_summary_json", DEFAULT_PPO_ROLLOUT_SUMMARY_JSON)),
        out_summary_md=Path(getattr(args, "ppo_rollout_summary_md", DEFAULT_PPO_ROLLOUT_SUMMARY_MD)),
        limit_episodes=(getattr(args, "ppo_rollout_episode_limit", 0) or None),
        max_steps_per_episode=(getattr(args, "ppo_rollout_max_steps_per_episode", 0) or None),
    )
    actor_head_readiness = build_actor_head_readiness(
        heads_path=Path(getattr(args, "actor_heads", DEFAULT_ACTOR_HEADS)),
        target_keys_path=Path(args.target_keys),
        model_evaluation_path=model_dir / "evaluation_metrics.json",
        predictions_path=model_dir / "evaluation_predictions.jsonl",
        out_json=Path(getattr(args, "actor_head_readiness_json", DEFAULT_ACTOR_HEAD_READINESS_JSON)),
        out_md=Path(getattr(args, "actor_head_readiness_md", DEFAULT_ACTOR_HEAD_READINESS_MD)),
    )

    manifest = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "mode": "refresh",
        "dataset_summary": dataset_summary,
        "dataset_change": change,
        "queue_summary": {
            "current_label_count": plan_summary.get("current_label_count"),
            "needed_for_min": plan_summary.get("needed_for_min"),
            "needed_for_max": plan_summary.get("needed_for_max"),
            "recommended_next_batch_size": plan_summary.get("recommended_next_batch_size"),
        },
        "model_refresh": {
            "ran": should_train,
            "reason": "dataset_changed_or_force_train" if should_train else "dataset_unchanged",
            "model_dir": _relative(model_dir),
            "target_keys": _relative(Path(args.target_keys)),
            "train_metrics": None
            if train_metrics is None
            else {
                "row_count": train_metrics.get("row_count"),
                "target_count": train_metrics.get("target_count"),
                "test_weighted_normalized_mae": (
                    train_metrics.get("test", {}).get("model", {}).get("weighted_normalized_mae")
                ),
            },
            "evaluation_metrics": None
            if evaluation_metrics is None
            else {
                "row_count": evaluation_metrics.get("row_count"),
                "target_count": evaluation_metrics.get("target_count"),
                "test_weighted_normalized_mae": (
                    evaluation_metrics.get("test", {}).get("model", {}).get("weighted_normalized_mae")
                ),
                "test_weighted_normalized_rmse": (
                    evaluation_metrics.get("test", {}).get("model", {}).get("weighted_normalized_rmse")
                ),
                "test_mae_improvement_vs_lookup": (
                    evaluation_metrics.get("test", {}).get("normalized_mae_improvement_vs_fault_category_lookup")
                ),
            },
        },
        "multihead_model_refresh": {
            "ran": should_train_multihead,
            "reason": (
                "dataset_changed_or_force_train_or_missing_model"
                if should_train_multihead
                else "dataset_unchanged_and_model_exists"
            ),
            "model_dir": _relative(multihead_model_dir),
            "algorithm": None if multihead_metrics is None else multihead_metrics.get("algorithm"),
            "row_count": None if multihead_metrics is None else multihead_metrics.get("row_count"),
            "target_count": None if multihead_metrics is None else multihead_metrics.get("target_count"),
            "head_count": None if multihead_metrics is None else multihead_metrics.get("head_count"),
            "test_weighted_normalized_mae": None
            if multihead_metrics is None
            else multihead_metrics.get("test", {}).get("model", {}).get("weighted_normalized_mae"),
            "test_mae_improvement_vs_lookup": None
            if multihead_metrics is None
            else multihead_metrics.get("test", {}).get("normalized_mae_improvement_vs_fault_category_lookup"),
        },
        "status": {
            "json": _relative(Path(args.status_json)),
            "markdown": _relative(Path(args.status_md)),
            "current_label_count": status.get("current_label_count"),
            "latest_collection_status": (status.get("latest_collection_manifest") or {}).get("status"),
        },
        "shadow_comparison": {
            "json": _relative(Path(getattr(args, "shadow_comparison_json", DEFAULT_SHADOW_COMPARISON_JSON))),
            "markdown": _relative(Path(getattr(args, "shadow_comparison_md", DEFAULT_SHADOW_COMPARISON_MD))),
            "comparison_run_count": shadow_comparison.get("comparison_run_count"),
            "advisory_records": shadow_comparison.get("advisory_records"),
            "all_advisories_shadow_only": shadow_comparison.get("all_advisories_shadow_only"),
            "prediction_vs_best_rmse_mean": shadow_comparison.get("prediction_vs_best_rmse_mean"),
        },
        "readiness_gate": {
            "json": _relative(Path(getattr(args, "readiness_json", DEFAULT_READINESS_JSON))),
            "markdown": _relative(Path(getattr(args, "readiness_md", DEFAULT_READINESS_MD))),
            "ready_for_live_ab": readiness.get("ready_for_live_ab"),
            "ready_for_neural_control": readiness.get("ready_for_neural_control"),
            "blocker_count": len(readiness.get("blockers", [])),
        },
        "vertical_identifiability": {
            "json": _relative(Path(getattr(args, "vertical_identifiability_json", DEFAULT_VERTICAL_IDENTIFIABILITY_JSON))),
            "markdown": _relative(Path(getattr(args, "vertical_identifiability_md", DEFAULT_VERTICAL_IDENTIFIABILITY_MD))),
            "ready_for_adaptive_vertical_gain": vertical_identifiability.get("ready_for_adaptive_vertical_gain"),
            "approved_for_live_ab": vertical_identifiability.get("approved_for_live_ab"),
            "blocker_count": len(vertical_identifiability.get("blockers", [])),
        },
        "readiness_collection_plan": {
            "json": _relative(collection_plan_dir / "readiness_collection_plan.json"),
            "markdown": _relative(collection_plan_dir / "readiness_collection_plan.md"),
            "recommended_batch_size": readiness_collection_plan.get("recommended_batch_size"),
            "repair_backlog_count": readiness_collection_plan.get("repair_backlog_count"),
            "excluded_for_repair_count": readiness_collection_plan.get("excluded_for_repair_count"),
            "top_scenario": (
                readiness_collection_plan.get("recommended_batch", [{}])[0].get("scenario_name")
                if readiness_collection_plan.get("recommended_batch")
                else None
            ),
        },
        "repair_backlog": {
            "json": _relative(Path(getattr(args, "repair_backlog_json", DEFAULT_REPAIR_BACKLOG_JSON))),
            "scenario_count": repair_backlog.get("scenario_count"),
            "added_or_seen_new": repair_backlog.get("added_or_seen_new"),
            "updated_existing": repair_backlog.get("updated_existing"),
        },
        "strategy_status": {
            "json": _relative(Path(getattr(args, "strategy_status_json", DEFAULT_STRATEGY_STATUS_JSON))),
            "markdown": _relative(Path(getattr(args, "strategy_status_md", DEFAULT_STRATEGY_STATUS_MD))),
            "active_stage": strategy_status.get("active_stage"),
            "ppo_finetuning_allowed": strategy_status.get("ppo_finetuning_allowed"),
            "direct_neural_control_allowed": strategy_status.get("direct_neural_control_allowed"),
        },
        "freeze_validation": {
            "json": _relative(Path(getattr(args, "freeze_validation_json", DEFAULT_FREEZE_VALIDATION_JSON))),
            "markdown": _relative(Path(getattr(args, "freeze_validation_md", DEFAULT_FREEZE_VALIDATION_MD))),
            "freeze_allowed": freeze_validation.get("freeze_allowed"),
            "unseen_rows": (freeze_validation.get("observed") or {}).get("unseen_rows"),
            "blocker_count": len(freeze_validation.get("blockers", [])),
            "adaptation_not_lookup_evidence": freeze_validation.get("adaptation_not_lookup_evidence"),
        },
        "ppo_readiness": {
            "json": _relative(Path(getattr(args, "ppo_readiness_json", DEFAULT_PPO_READINESS_JSON))),
            "markdown": _relative(Path(getattr(args, "ppo_readiness_md", DEFAULT_PPO_READINESS_MD))),
            "training_allowed": ppo_readiness.get("training_allowed"),
            "direct_neural_control_allowed": ppo_readiness.get("direct_neural_control_allowed"),
            "blocker_count": len(ppo_readiness.get("blockers", [])),
        },
        "ppo_episodes": {
            "jsonl": _relative(Path(getattr(args, "ppo_episodes_jsonl", DEFAULT_PPO_EPISODES_JSONL))),
            "summary_json": _relative(Path(getattr(args, "ppo_episodes_summary_json", DEFAULT_PPO_EPISODES_SUMMARY_JSON))),
            "summary_markdown": _relative(Path(getattr(args, "ppo_episodes_summary_md", DEFAULT_PPO_EPISODES_SUMMARY_MD))),
            "episode_count": ppo_episodes.get("episode_count"),
            "ppo_training_allowed": ppo_episodes.get("ppo_training_allowed"),
            "direct_neural_control_allowed": ppo_episodes.get("direct_neural_control_allowed"),
        },
        "ppo_rollout_buffer": {
            "jsonl": _relative(Path(getattr(args, "ppo_rollout_jsonl", DEFAULT_PPO_ROLLOUT_JSONL))),
            "summary_json": _relative(Path(getattr(args, "ppo_rollout_summary_json", DEFAULT_PPO_ROLLOUT_SUMMARY_JSON))),
            "summary_markdown": _relative(Path(getattr(args, "ppo_rollout_summary_md", DEFAULT_PPO_ROLLOUT_SUMMARY_MD))),
            "episode_count": ppo_rollout_buffer.get("episode_count"),
            "step_count": ppo_rollout_buffer.get("step_count"),
            "missing_telemetry_count": ppo_rollout_buffer.get("missing_telemetry_count"),
            "ppo_training_allowed": ppo_rollout_buffer.get("ppo_training_allowed"),
            "direct_neural_control_allowed": ppo_rollout_buffer.get("direct_neural_control_allowed"),
        },
        "observer_targets": {
            "jsonl": _relative(Path(getattr(args, "observer_targets_jsonl", DEFAULT_OBSERVER_TARGETS_JSONL))),
            "summary_json": _relative(Path(getattr(args, "observer_targets_summary_json", DEFAULT_OBSERVER_TARGETS_SUMMARY_JSON))),
            "summary_markdown": _relative(Path(getattr(args, "observer_targets_summary_md", DEFAULT_OBSERVER_TARGETS_SUMMARY_MD))),
            "row_count": observer_targets.get("row_count"),
            "rows_skipped": observer_targets.get("rows_skipped"),
            "live_control_consumes_observer": observer_targets.get("live_control_consumes_observer"),
            "ppo_training_allowed": observer_targets.get("ppo_training_allowed"),
        },
        "observer_model_refresh": {
            "ran": should_train_observer_model,
            "reason": (
                "dataset_changed_or_force_train_or_missing_model"
                if should_train_observer_model
                else "dataset_unchanged_and_model_exists"
            ),
            "model_dir": _relative(observer_model_dir),
            "algorithm": None if observer_model_metrics is None else observer_model_metrics.get("algorithm"),
            "row_count": None if observer_model_metrics is None else observer_model_metrics.get("row_count"),
            "feature_count": None if observer_model_metrics is None else observer_model_metrics.get("feature_count"),
            "target_count": None if observer_model_metrics is None else observer_model_metrics.get("target_count"),
            "test_weighted_normalized_mae": None
            if observer_model_metrics is None
            else observer_model_metrics.get("test", {}).get("model", {}).get("weighted_normalized_mae"),
            "live_control_consumes_observer": None
            if observer_model_metrics is None
            else observer_model_metrics.get("training_contract", {}).get("live_control_consumes_observer"),
            "ppo_training_allowed": None
            if observer_model_metrics is None
            else observer_model_metrics.get("training_contract", {}).get("ppo_training_allowed"),
        },
        "actor_head_readiness": {
            "json": _relative(Path(getattr(args, "actor_head_readiness_json", DEFAULT_ACTOR_HEAD_READINESS_JSON))),
            "markdown": _relative(Path(getattr(args, "actor_head_readiness_md", DEFAULT_ACTOR_HEAD_READINESS_MD))),
            "contract_ready": actor_head_readiness.get("contract_ready"),
            "ready_for_supervised_pidnn_actor": actor_head_readiness.get("ready_for_supervised_pidnn_actor"),
            "head_metrics_available": actor_head_readiness.get("head_metrics_available"),
            "head_count": (actor_head_readiness.get("observed") or {}).get("head_count"),
        },
        "notes": [
            "This script does not run X-Plane. It refreshes artifacts after live sweeps have already produced profile_results.json.",
            "Neural PID remains advisory-only; refreshed models are not automatically applied to the controller.",
        ],
    }
    _write_json(Path(args.manifest), manifest)
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Refresh Neural-PID v1 dataset, queue, model, evaluation, and status artifacts after live sweeps.")
    parser.add_argument("--sweeps-dir", default=str(DEFAULT_SWEEPS_DIR))
    parser.add_argument("--dataset-dir", default=str(DEFAULT_DATASET_DIR))
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--reference-baseline", default=str(DEFAULT_REFERENCE_BASELINE))
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--collection-plan-dir", default=str(DEFAULT_COLLECTION_PLAN_DIR))
    parser.add_argument("--target-keys", default=str(DEFAULT_TARGET_KEYS))
    parser.add_argument("--model-dir", default=str(DEFAULT_MODEL_DIR))
    parser.add_argument("--multihead-model-dir", default=str(DEFAULT_MULTIHEAD_MODEL_DIR))
    parser.add_argument("--observer-model-dir", default=str(DEFAULT_OBSERVER_MODEL_DIR))
    parser.add_argument("--status-json", default=str(DEFAULT_STATUS_JSON))
    parser.add_argument("--status-md", default=str(DEFAULT_STATUS_MD))
    parser.add_argument("--manifest", default=str(DEFAULT_REFRESH_MANIFEST))
    parser.add_argument("--shadow-comparison-json", default=str(DEFAULT_SHADOW_COMPARISON_JSON))
    parser.add_argument("--shadow-comparison-md", default=str(DEFAULT_SHADOW_COMPARISON_MD))
    parser.add_argument("--readiness-json", default=str(DEFAULT_READINESS_JSON))
    parser.add_argument("--readiness-md", default=str(DEFAULT_READINESS_MD))
    parser.add_argument("--vertical-identifiability-json", default=str(DEFAULT_VERTICAL_IDENTIFIABILITY_JSON))
    parser.add_argument("--vertical-identifiability-md", default=str(DEFAULT_VERTICAL_IDENTIFIABILITY_MD))
    parser.add_argument("--strategy-status-json", default=str(DEFAULT_STRATEGY_STATUS_JSON))
    parser.add_argument("--strategy-status-md", default=str(DEFAULT_STRATEGY_STATUS_MD))
    parser.add_argument("--ppo-readiness-json", default=str(DEFAULT_PPO_READINESS_JSON))
    parser.add_argument("--ppo-readiness-md", default=str(DEFAULT_PPO_READINESS_MD))
    parser.add_argument("--ppo-episodes-jsonl", default=str(DEFAULT_PPO_EPISODES_JSONL))
    parser.add_argument("--ppo-episodes-summary-json", default=str(DEFAULT_PPO_EPISODES_SUMMARY_JSON))
    parser.add_argument("--ppo-episodes-summary-md", default=str(DEFAULT_PPO_EPISODES_SUMMARY_MD))
    parser.add_argument("--ppo-episode-limit", type=int, default=0)
    parser.add_argument("--ppo-rollout-jsonl", default=str(DEFAULT_PPO_ROLLOUT_JSONL))
    parser.add_argument("--ppo-rollout-summary-json", default=str(DEFAULT_PPO_ROLLOUT_SUMMARY_JSON))
    parser.add_argument("--ppo-rollout-summary-md", default=str(DEFAULT_PPO_ROLLOUT_SUMMARY_MD))
    parser.add_argument("--ppo-rollout-episode-limit", type=int, default=0)
    parser.add_argument("--ppo-rollout-max-steps-per-episode", type=int, default=0)
    parser.add_argument("--observer-targets-jsonl", default=str(DEFAULT_OBSERVER_TARGETS_JSONL))
    parser.add_argument("--observer-targets-summary-json", default=str(DEFAULT_OBSERVER_TARGETS_SUMMARY_JSON))
    parser.add_argument("--observer-targets-summary-md", default=str(DEFAULT_OBSERVER_TARGETS_SUMMARY_MD))
    parser.add_argument("--actor-heads", default=str(DEFAULT_ACTOR_HEADS))
    parser.add_argument("--actor-head-readiness-json", default=str(DEFAULT_ACTOR_HEAD_READINESS_JSON))
    parser.add_argument("--actor-head-readiness-md", default=str(DEFAULT_ACTOR_HEAD_READINESS_MD))
    parser.add_argument("--repair-backlog-json", default=str(DEFAULT_REPAIR_BACKLOG_JSON))
    parser.add_argument("--freeze-validation-json", default=str(DEFAULT_FREEZE_VALIDATION_JSON))
    parser.add_argument("--freeze-validation-md", default=str(DEFAULT_FREEZE_VALIDATION_MD))
    parser.add_argument("--target-min-labels", type=int, default=120)
    parser.add_argument("--target-max-labels", type=int, default=150)
    parser.add_argument("--alpha", type=float, default=100.0)
    parser.add_argument("--force-train", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    refresh(args)


if __name__ == "__main__":
    main()
