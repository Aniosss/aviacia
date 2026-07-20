from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_OUT_JSONL = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "ppo_episodes.jsonl"
DEFAULT_SUMMARY_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "ppo_episodes_summary.json"
DEFAULT_SUMMARY_MD = DEFAULT_SUMMARY_JSON.with_suffix(".md")


def _relative(path: Path | None) -> str | None:
    if path is None:
        return None
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.exists():
        return rows
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if isinstance(payload, dict):
            rows.append(payload)
    return rows


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")


def _finite(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _component_weighted(components: dict[str, Any], name: str) -> float:
    payload = components.get(name)
    if not isinstance(payload, dict):
        return 0.0
    return _finite(payload.get("weighted")) or 0.0


def _component_payload(components: dict[str, Any], name: str) -> dict[str, float]:
    payload = components.get(name)
    if not isinstance(payload, dict):
        return {"raw": 0.0, "weight": 0.0, "weighted": 0.0}
    return {
        "raw": _finite(payload.get("raw")) or 0.0,
        "weight": _finite(payload.get("weight")) or 0.0,
        "weighted": _finite(payload.get("weighted")) or 0.0,
    }


def _objective(row: dict[str, Any]) -> dict[str, Any]:
    objective = row.get("objective")
    if isinstance(objective, dict):
        nested = objective.get("neural_pid_objective")
        if isinstance(nested, dict):
            return nested
    return objective if isinstance(objective, dict) else {}


def _observer(row: dict[str, Any]) -> dict[str, Any]:
    observer = row.get("observer")
    if isinstance(observer, dict):
        nested = observer.get("neural_pid_observer")
        if isinstance(nested, dict):
            return nested
    return observer if isinstance(observer, dict) else {}


def _critic_components(objective: dict[str, Any]) -> dict[str, Any]:
    components = objective.get("components") if isinstance(objective.get("components"), dict) else {}
    course_instability = (
        _component_weighted(components, "stability")
        + _component_weighted(components, "saturation")
        + _component_weighted(components, "vertical_speed")
        + _component_weighted(components, "threshold_upward_vs")
        + _component_weighted(components, "threshold_glideslope_saturation")
    )
    return {
        "lateral_deviation": _component_payload(components, "path_lateral"),
        "glideslope_error": _component_payload(components, "path_glideslope"),
        "speed_error": _component_payload(components, "speed"),
        "threshold_upward_vs": _component_payload(components, "threshold_upward_vs"),
        "threshold_glideslope_saturation": _component_payload(components, "threshold_glideslope_saturation"),
        "control_smoothness": _component_payload(components, "smooth"),
        "shield_activation": _component_payload(components, "shield"),
        "course_instability": {
            "weighted": course_instability,
            "component_names": [
                "stability",
                "saturation",
                "vertical_speed",
                "threshold_upward_vs",
                "threshold_glideslope_saturation",
            ],
        },
        "original_objective_components": components,
    }


def _loss_terms(objective: dict[str, Any]) -> dict[str, Any]:
    components = objective.get("components") if isinstance(objective.get("components"), dict) else {}
    total_loss = _finite(objective.get("total_loss")) or 0.0
    reward = _finite(objective.get("reward"))
    return {
        "L_ppo": {
            "enabled_for_training": False,
            "surrogate_available": False,
            "critic_reward": reward if reward is not None else -total_loss,
            "policy_loss": None,
            "value_loss": None,
            "entropy_bonus": None,
            "blocked_reason": "PPO fine-tuning is intentionally blocked until supervised PIDNN, shield, shadow, live A/B, and observer gates pass.",
        },
        "L_smooth": {
            "enabled_for_offline_diagnostics": True,
            "component_names": ["smooth", "saturation"],
            "weighted": _component_weighted(components, "smooth") + _component_weighted(components, "saturation"),
        },
        "L_phys": {
            "enabled_for_offline_diagnostics": True,
            "component_names": ["physics_residual"],
            "weighted": _component_weighted(components, "physics_residual"),
        },
        "L_shield": {
            "enabled_for_offline_diagnostics": True,
            "component_names": ["shield"],
            "weighted": _component_weighted(components, "shield"),
        },
        "L_critic_total": {
            "enabled_for_offline_diagnostics": True,
            "weighted": total_loss,
            "reward": reward if reward is not None else -total_loss,
        },
    }


def _build_episode(row: dict[str, Any], index: int) -> dict[str, Any] | None:
    objective = _objective(row)
    observer = _observer(row)
    components = objective.get("components") if isinstance(objective.get("components"), dict) else {}
    if not objective or not components or _finite(objective.get("total_loss")) is None:
        return None

    source = row.get("source") if isinstance(row.get("source"), dict) else {}
    conditions = row.get("conditions") if isinstance(row.get("conditions"), dict) else {}
    quality = row.get("quality") if isinstance(row.get("quality"), dict) else {}
    target = row.get("target") if isinstance(row.get("target"), dict) else {}
    diagnostics = objective.get("diagnostics") if isinstance(objective.get("diagnostics"), dict) else {}

    return {
        "schema_version": 1,
        "episode_id": str(row.get("label_id") or f"episode_{index:05d}"),
        "label_id": row.get("label_id"),
        "created_at": datetime.now().isoformat(),
        "source": {
            "dataset_row_index": index,
            "sweep_dir": source.get("sweep_dir"),
            "profile_results_json": source.get("profile_results_json"),
            "manifest_json": source.get("manifest_json"),
            "telemetry_jsonl": source.get("best_telemetry_jsonl"),
        },
        "phase": row.get("phase", {"scope": "full_approach_to_threshold"}),
        "conditions": conditions,
        "actor_label": {
            "output_kind": "pid_correction_deltas",
            "best_profile": target.get("best_profile"),
            "best_pid_corrections": target.get("best_pid_corrections_from_v2_baseline")
            or target.get("best_pid_corrections")
            or {},
            "may_output_direct_controls": False,
        },
        "observer": {
            "available": bool(observer),
            "observer_kind": observer.get("observer_kind"),
            "hidden_state_estimates": observer.get("hidden_state_estimates", {}),
            "physics_residuals": observer.get("physics_residuals", {}),
            "quality_flags": observer.get("quality_flags", {}),
        },
        "critic_components": _critic_components(objective),
        "loss_terms": _loss_terms(objective),
        "reward": _finite(objective.get("reward")) or -(_finite(objective.get("total_loss")) or 0.0),
        "total_loss": _finite(objective.get("total_loss")) or 0.0,
        "threshold": objective.get("threshold", {}),
        "diagnostics": diagnostics,
        "safety_flags": {
            "pre_threshold_wow_count": int(diagnostics.get("pre_threshold_wow_count") or 0),
            "shield_activation_count": int(diagnostics.get("shield_activation_count") or 0),
            "shield_fallback_to_baseline_required": bool(diagnostics.get("shield_fallback_to_baseline_required")),
            "pitch_saturation_ratio": _finite(diagnostics.get("pitch_saturation_ratio")) or 0.0,
            "roll_saturation_ratio": _finite(diagnostics.get("roll_saturation_ratio")) or 0.0,
            "throttle_saturation_ratio": _finite(diagnostics.get("throttle_saturation_ratio")) or 0.0,
        },
        "quality": {
            "usable_for_supervised_training": quality.get("usable_for_supervised_training"),
            "quality_weight": quality.get("quality_weight"),
            "label_quality": quality.get("label_quality"),
            "warnings": (quality.get("features") or {}).get("warnings", []) if isinstance(quality.get("features"), dict) else [],
        },
        "training_contract": {
            "stage": "offline_ppo_reward_dataset",
            "ppo_training_allowed": False,
            "direct_neural_control_allowed": False,
            "live_controller": "classical_pid_only",
            "notes": [
                "This row is a PPO-ready offline episode/reward record, not a rollout buffer used for training.",
                "PPO actor output is limited to shielded PID correction deltas/multipliers.",
                "Direct aircraft control outputs remain forbidden.",
            ],
        },
    }


def render_markdown(summary: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID PPO Episode Dataset",
        "",
        f"Created: {summary['created_at']}",
        "",
        f"- Dataset: `{summary['dataset']}`",
        f"- Output JSONL: `{summary['out_jsonl']}`",
        f"- Episode count: `{summary['episode_count']}`",
        f"- Rows skipped: `{summary['rows_skipped']}`",
        f"- PPO training allowed: `{summary['ppo_training_allowed']}`",
        f"- Direct neural control allowed: `{summary['direct_neural_control_allowed']}`",
        f"- Mean total loss: `{summary['metrics']['total_loss_mean']}`",
        f"- Mean reward: `{summary['metrics']['reward_mean']}`",
        "",
        "## Fault Categories",
        "",
    ]
    if summary["by_fault_category"]:
        lines.extend(f"- `{name}`: `{count}`" for name, count in summary["by_fault_category"].items())
    else:
        lines.append("- None")
    lines.extend(
        [
            "",
            "## Critic Components",
            "",
        ]
    )
    for name, count in summary["critic_component_coverage"].items():
        lines.append(f"- `{name}`: `{count}` episodes")
    lines.extend(["", "## Notes", ""])
    lines.extend(f"- {note}" for note in summary["notes"])
    lines.append("")
    return "\n".join(lines)


def build_ppo_episodes(
    *,
    dataset_path: Path = DEFAULT_DATASET,
    out_jsonl: Path = DEFAULT_OUT_JSONL,
    out_summary_json: Path = DEFAULT_SUMMARY_JSON,
    out_summary_md: Path = DEFAULT_SUMMARY_MD,
    limit: int | None = None,
) -> dict[str, Any]:
    rows = _read_jsonl(dataset_path)
    episodes: list[dict[str, Any]] = []
    skipped = 0
    for index, row in enumerate(rows):
        if limit is not None and len(episodes) >= limit:
            break
        episode = _build_episode(row, index)
        if episode is None:
            skipped += 1
            continue
        episodes.append(episode)

    _write_jsonl(out_jsonl, episodes)
    losses = [episode["total_loss"] for episode in episodes]
    rewards = [episode["reward"] for episode in episodes]
    by_fault = Counter(str((episode.get("conditions") or {}).get("fault_category") or "none") for episode in episodes)
    component_coverage = Counter()
    for episode in episodes:
        for name, payload in (episode.get("critic_components") or {}).items():
            if name == "original_objective_components":
                continue
            if isinstance(payload, dict):
                component_coverage[name] += 1

    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "dataset": _relative(dataset_path),
        "out_jsonl": _relative(out_jsonl),
        "episode_count": len(episodes),
        "input_row_count": len(rows),
        "rows_skipped": skipped,
        "limit": limit,
        "ppo_training_allowed": False,
        "direct_neural_control_allowed": False,
        "by_fault_category": dict(sorted(by_fault.items())),
        "critic_component_coverage": dict(sorted(component_coverage.items())),
        "metrics": {
            "total_loss_min": min(losses) if losses else None,
            "total_loss_mean": sum(losses) / len(losses) if losses else None,
            "total_loss_max": max(losses) if losses else None,
            "reward_mean": sum(rewards) / len(rewards) if rewards else None,
        },
        "notes": [
            "Episodes are built from accepted optimizer labels; they are suitable for reward/critic diagnostics and supervised-to-PPO handoff planning.",
            "L_ppo remains a disabled placeholder because no PPO rollout buffer or live A/B gate is complete yet.",
            "L_smooth, L_phys, and L_shield are populated from offline objective/observer/shield diagnostics.",
            "Classical PID remains the only live controller path.",
        ],
    }
    _write_json(out_summary_json, summary)
    out_summary_md.parent.mkdir(parents=True, exist_ok=True)
    out_summary_md.write_text(render_markdown(summary), encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Build offline PPO critic/reward episode records from Neural-PID labels.")
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--out-jsonl", default=str(DEFAULT_OUT_JSONL))
    parser.add_argument("--out-summary-json", default=str(DEFAULT_SUMMARY_JSON))
    parser.add_argument("--out-summary-md", default=str(DEFAULT_SUMMARY_MD))
    parser.add_argument("--limit", type=int, default=0, help="Maximum episodes to write; 0 means no limit.")
    args = parser.parse_args()

    summary = build_ppo_episodes(
        dataset_path=Path(args.dataset),
        out_jsonl=Path(args.out_jsonl),
        out_summary_json=Path(args.out_summary_json),
        out_summary_md=Path(args.out_summary_md),
        limit=args.limit or None,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
