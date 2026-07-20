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


DEFAULT_STATUS_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "status.json"
DEFAULT_SHADOW_COMPARISON_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "shadow_comparison_summary.json"
DEFAULT_MODEL_EVALUATION_JSON = ROOT / "models" / "neural_pid_tuner_v1_core" / "evaluation_metrics.json"
DEFAULT_TARGET_KEYS_JSON = ROOT / "config" / "neural_pid_target_v1.json"
DEFAULT_DATASET_SUMMARY_JSON = ROOT / "datasets" / "step3_pid_corrections_v0" / "summary.json"
DEFAULT_VERTICAL_IDENTIFIABILITY_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "vertical_identifiability_status.json"
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_gate.json"
DEFAULT_OUT_MD = DEFAULT_OUT_JSON.with_suffix(".md")
FOCUS_FAULT_TOKENS = (
    "sensor_bias",
    "sensor_noise",
    "stabilizer_bias",
    "engine_asymmetry",
    "wind_gust",
)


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


def _number(value: Any, default: float | None = None) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return default


def _improvement(test_metrics: dict[str, Any], *names: str) -> float | None:
    for name in names:
        value = _number(test_metrics.get(name))
        if value is not None:
            return value
    return None


def _check(name: str, passed: bool, observed: Any, required: Any, severity: str = "blocker") -> dict[str, Any]:
    return {
        "name": name,
        "passed": bool(passed),
        "severity": severity,
        "observed": observed,
        "required": required,
    }


def build_readiness_gate(
    status_json: Path = DEFAULT_STATUS_JSON,
    shadow_comparison_json: Path = DEFAULT_SHADOW_COMPARISON_JSON,
    model_evaluation_json: Path = DEFAULT_MODEL_EVALUATION_JSON,
    target_keys_json: Path = DEFAULT_TARGET_KEYS_JSON,
    dataset_summary_json: Path = DEFAULT_DATASET_SUMMARY_JSON,
    vertical_identifiability_json: Path | None = None,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
    min_labels: int = 120,
    min_focus_labels: int = 8,
    min_accepted_shadow_comparisons: int = 10,
    min_shadow_fault_categories: int = 3,
    min_test_rows: int = 20,
    min_target_count: int = 8,
    max_target_count: int = 12,
    max_threshold_upward_vs_positive_ratio: float = 0.35,
) -> dict[str, Any]:
    status = _read_json(status_json)
    shadow = _read_json(shadow_comparison_json)
    evaluation = _read_json(model_evaluation_json)
    target_keys_payload = _read_json(target_keys_json)
    dataset_summary = _read_json(dataset_summary_json) if dataset_summary_json.exists() else {}
    vertical_identifiability = (
        _read_json(vertical_identifiability_json)
        if vertical_identifiability_json is not None and vertical_identifiability_json.exists()
        else None
    )

    test_metrics = evaluation.get("test") if isinstance(evaluation.get("test"), dict) else {}
    objective_metrics = (
        dataset_summary.get("neural_pid_objective_metrics")
        if isinstance(dataset_summary.get("neural_pid_objective_metrics"), dict)
        else {}
    )
    reference_metrics = (
        dataset_summary.get("reference_agreement_metrics")
        if isinstance(dataset_summary.get("reference_agreement_metrics"), dict)
        else {}
    )
    target_keys = target_keys_payload.get("target_keys") if isinstance(target_keys_payload.get("target_keys"), list) else []
    focus_counts = status.get("focus_fault_counts") if isinstance(status.get("focus_fault_counts"), dict) else {}
    shadow_by_fault = shadow.get("by_fault_category") if isinstance(shadow.get("by_fault_category"), dict) else {}
    accepted_shadow_faults = {
        fault: values
        for fault, values in shadow_by_fault.items()
        if isinstance(values, dict) and int(values.get("accepted_best_count") or 0) > 0
    }

    mae_vs_zero = _improvement(
        test_metrics,
        "normalized_mae_improvement_vs_zero",
        "normalized_mae_improvement_vs_zero_correction",
    )
    rmse_vs_zero = _improvement(
        test_metrics,
        "normalized_rmse_improvement_vs_zero",
        "normalized_rmse_improvement_vs_zero_correction",
    )
    mae_vs_lookup = _improvement(test_metrics, "normalized_mae_improvement_vs_fault_category_lookup")
    rmse_vs_lookup = _improvement(test_metrics, "normalized_rmse_improvement_vs_fault_category_lookup")
    current_labels = int(status.get("current_label_count") or 0)
    dataset_summary_rows = int(dataset_summary.get("row_count") or 0)
    objective_rows = int(objective_metrics.get("rows_with_objective") or 0)
    missing_objective_rows = int(objective_metrics.get("rows_missing_objective") or 0)
    threshold_upward_vs_rows = int(objective_metrics.get("threshold_upward_vs_rows_with_component") or 0)
    threshold_upward_vs_missing_rows = int(
        objective_metrics.get("threshold_upward_vs_rows_missing_component")
        if objective_metrics.get("threshold_upward_vs_rows_missing_component") is not None
        else max(current_labels - threshold_upward_vs_rows, 0)
    )
    threshold_upward_vs_positive_count = int(objective_metrics.get("threshold_upward_vs_positive_count") or 0)
    threshold_upward_vs_positive_ratio = _number(objective_metrics.get("threshold_upward_vs_positive_ratio"))
    threshold_upward_vs_weighted_max = _number(objective_metrics.get("threshold_upward_vs_weighted_max"))
    threshold_gs_saturation_rows = int(
        objective_metrics.get("threshold_glideslope_saturation_rows_with_component") or 0
    )
    threshold_gs_saturation_missing_rows = int(
        objective_metrics.get("threshold_glideslope_saturation_rows_missing_component")
        if objective_metrics.get("threshold_glideslope_saturation_rows_missing_component") is not None
        else max(current_labels - threshold_gs_saturation_rows, 0)
    )
    threshold_gs_saturation_positive_count = int(
        objective_metrics.get("threshold_glideslope_saturation_positive_count") or 0
    )
    threshold_gs_saturation_positive_ratio = _number(
        objective_metrics.get("threshold_glideslope_saturation_positive_ratio")
    )
    threshold_gs_saturation_weighted_max = _number(
        objective_metrics.get("threshold_glideslope_saturation_weighted_max")
    )
    clean_reference_rows = int(reference_metrics.get("clean_reference_rows") or 0)
    clean_reference_ok_rows = int(reference_metrics.get("clean_reference_ok_rows") or 0)
    clean_reference_missing_rows = int(reference_metrics.get("clean_reference_missing_rows") or 0)
    clean_reference_not_ok_rows = int(reference_metrics.get("clean_reference_not_ok_rows") or 0)
    clean_reference_gate_passed = (
        clean_reference_rows == 0
        or (
            clean_reference_ok_rows == clean_reference_rows
            and clean_reference_missing_rows == 0
            and clean_reference_not_ok_rows == 0
        )
    )
    target_count = len([key for key in target_keys if isinstance(key, str)])
    focus_observed = {token: int(focus_counts.get(token) or 0) for token in FOCUS_FAULT_TOKENS}
    low_focus = {token: count for token, count in focus_observed.items() if count < min_focus_labels}
    test_rows = int(test_metrics.get("row_count") or 0)
    accepted_shadow_count = int(shadow.get("accepted_best_count") or 0)
    shield_fallback_count = int(shadow.get("shield_fallback_count") or 0)
    feature_ood_fallback_count = int(shadow.get("feature_ood_fallback_count") or 0)
    safety_fallback_count = int(shadow.get("safety_fallback_count") or shield_fallback_count)
    shield_without_fallback = bool(shadow.get("all_advisories_passed_shield_without_fallback", shield_fallback_count == 0))
    safety_without_fallback = bool(
        shadow.get("all_advisories_passed_safety_without_fallback", safety_fallback_count == 0)
    )
    vertical_adaptive_gain_ready = bool(
        isinstance(vertical_identifiability, dict)
        and vertical_identifiability.get("ready_for_adaptive_vertical_gain") is True
        and vertical_identifiability.get("approved_for_live_ab") is True
    )

    checks = [
        _check("dataset_min_labels", current_labels >= min_labels, current_labels, f">= {min_labels}"),
        _check("dataset_objective_coverage", objective_rows >= current_labels and missing_objective_rows == 0, {
            "dataset_summary_rows": dataset_summary_rows,
            "current_label_count": current_labels,
            "rows_with_objective": objective_rows,
            "rows_missing_objective": missing_objective_rows,
            "dataset_summary_json": _relative(dataset_summary_json),
        }, "rows_with_objective >= current_label_count and rows_missing_objective == 0"),
        _check("threshold_upward_vs_component_coverage", threshold_upward_vs_rows >= current_labels and threshold_upward_vs_missing_rows == 0, {
            "dataset_summary_rows": dataset_summary_rows,
            "current_label_count": current_labels,
            "rows_with_component": threshold_upward_vs_rows,
            "rows_missing_component": threshold_upward_vs_missing_rows,
            "dataset_summary_json": _relative(dataset_summary_json),
        }, "threshold_upward_vs component on every label objective"),
        _check("threshold_glideslope_saturation_component_coverage", threshold_gs_saturation_rows >= current_labels and threshold_gs_saturation_missing_rows == 0, {
            "dataset_summary_rows": dataset_summary_rows,
            "current_label_count": current_labels,
            "rows_with_component": threshold_gs_saturation_rows,
            "rows_missing_component": threshold_gs_saturation_missing_rows,
            "dataset_summary_json": _relative(dataset_summary_json),
        }, "threshold_glideslope_saturation component on every label objective"),
        _check("threshold_glideslope_saturation_positive_ratio", True, {
            "positive_count": threshold_gs_saturation_positive_count,
            "positive_ratio": threshold_gs_saturation_positive_ratio,
            "weighted_max": threshold_gs_saturation_weighted_max,
        }, "observed only; high values are dataset evidence, not a readiness blocker", severity="info"),
        _check("threshold_upward_vs_positive_ratio", (
            threshold_upward_vs_positive_ratio is None
            or threshold_upward_vs_positive_ratio <= max_threshold_upward_vs_positive_ratio
        ), {
            "positive_count": threshold_upward_vs_positive_count,
            "positive_ratio": threshold_upward_vs_positive_ratio,
            "weighted_max": threshold_upward_vs_weighted_max,
        }, f"<= {max_threshold_upward_vs_positive_ratio}", severity="warning"),
        _check("clean_reference_agreement_coverage", clean_reference_gate_passed, {
            "clean_reference_rows": clean_reference_rows,
            "clean_reference_ok_rows": clean_reference_ok_rows,
            "clean_reference_missing_rows": clean_reference_missing_rows,
            "clean_reference_not_ok_rows": clean_reference_not_ok_rows,
            "dataset_summary_json": _relative(dataset_summary_json),
        }, "every clean/no-bias ILS-reference label must have diagnosis == reference_agreement_ok"),
        _check("focus_fault_label_floor", not low_focus, focus_observed, f"each >= {min_focus_labels}"),
        _check("target_count_core_range", min_target_count <= target_count <= max_target_count, target_count, f"{min_target_count}-{max_target_count}"),
        *([
            _check(
                "vertical_identifiability",
                vertical_adaptive_gain_ready,
                {
                    "vertical_identifiability_json": _relative(vertical_identifiability_json),
                    "exists": vertical_identifiability is not None,
                    "ready_for_adaptive_vertical_gain": (
                        vertical_identifiability.get("ready_for_adaptive_vertical_gain")
                        if isinstance(vertical_identifiability, dict)
                        else None
                    ),
                    "approved_for_live_ab": (
                        vertical_identifiability.get("approved_for_live_ab")
                        if isinstance(vertical_identifiability, dict)
                        else None
                    ),
                },
                "approved_for_live_ab and ready_for_adaptive_vertical_gain must both be true",
            )
        ] if vertical_identifiability_json is not None else []),
        _check("shadow_advisory_safety", bool(shadow.get("all_advisories_shadow_only")) and int(shadow.get("applied_to_controller_true_count") or 0) == 0, {
            "all_advisories_shadow_only": shadow.get("all_advisories_shadow_only"),
            "applied_to_controller_true_count": shadow.get("applied_to_controller_true_count"),
        }, "all shadow-only and applied_to_controller_true_count == 0"),
        _check("shadow_shield_safety", shield_without_fallback and shield_fallback_count == 0 and safety_without_fallback and safety_fallback_count == 0, {
            "all_advisories_passed_shield_without_fallback": shield_without_fallback,
            "all_advisories_passed_safety_without_fallback": safety_without_fallback,
            "shield_fallback_count": shield_fallback_count,
            "feature_ood_fallback_count": feature_ood_fallback_count,
            "safety_fallback_count": safety_fallback_count,
            "shield_activation_count": shadow.get("shield_activation_count", 0),
        }, "no correction-shield or feature-OOD fallback records before live A/B"),
        _check("accepted_shadow_comparisons", accepted_shadow_count >= min_accepted_shadow_comparisons, accepted_shadow_count, f">= {min_accepted_shadow_comparisons}"),
        _check("accepted_shadow_fault_coverage", len(accepted_shadow_faults) >= min_shadow_fault_categories, sorted(accepted_shadow_faults), f">= {min_shadow_fault_categories} fault categories with accepted comparisons"),
        _check("model_test_rows", test_rows >= min_test_rows, test_rows, f">= {min_test_rows}"),
        _check("model_beats_zero_mae", mae_vs_zero is not None and mae_vs_zero > 0.0, mae_vs_zero, "> 0"),
        _check("model_beats_zero_rmse", rmse_vs_zero is not None and rmse_vs_zero > 0.0, rmse_vs_zero, "> 0"),
        _check("model_beats_lookup_mae", mae_vs_lookup is not None and mae_vs_lookup > 0.0, mae_vs_lookup, "> 0"),
        _check("model_beats_lookup_rmse", rmse_vs_lookup is not None and rmse_vs_lookup > 0.0, rmse_vs_lookup, "> 0"),
    ]
    blockers = [check for check in checks if not check["passed"] and check["severity"] == "blocker"]
    warnings = [check for check in checks if not check["passed"] and check["severity"] != "blocker"]
    ready_for_live_ab = not blockers
    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "ready_for_live_ab": ready_for_live_ab,
        "ready_for_neural_control": False,
        "status_json": _relative(status_json),
        "shadow_comparison_json": _relative(shadow_comparison_json),
        "model_evaluation_json": _relative(model_evaluation_json),
        "target_keys_json": _relative(target_keys_json),
        "dataset_summary_json": _relative(dataset_summary_json),
        "vertical_identifiability_json": (
            _relative(vertical_identifiability_json) if vertical_identifiability_json is not None else None
        ),
        "thresholds": {
            "min_labels": min_labels,
            "min_focus_labels": min_focus_labels,
            "min_accepted_shadow_comparisons": min_accepted_shadow_comparisons,
            "min_shadow_fault_categories": min_shadow_fault_categories,
            "min_test_rows": min_test_rows,
            "min_target_count": min_target_count,
            "max_target_count": max_target_count,
            "max_threshold_upward_vs_positive_ratio": max_threshold_upward_vs_positive_ratio,
        },
        "observed": {
            "current_label_count": current_labels,
            "dataset_summary_rows": dataset_summary_rows,
            "rows_with_neural_pid_objective": objective_rows,
            "rows_missing_neural_pid_objective": missing_objective_rows,
            "threshold_upward_vs": {
                "rows_with_component": threshold_upward_vs_rows,
                "rows_missing_component": threshold_upward_vs_missing_rows,
                "positive_count": threshold_upward_vs_positive_count,
                "positive_ratio": threshold_upward_vs_positive_ratio,
                "weighted_max": threshold_upward_vs_weighted_max,
            },
            "threshold_glideslope_saturation": {
                "rows_with_component": threshold_gs_saturation_rows,
                "rows_missing_component": threshold_gs_saturation_missing_rows,
                "positive_count": threshold_gs_saturation_positive_count,
                "positive_ratio": threshold_gs_saturation_positive_ratio,
                "weighted_max": threshold_gs_saturation_weighted_max,
            },
            "clean_reference_agreement": {
                "clean_reference_rows": clean_reference_rows,
                "clean_reference_ok_rows": clean_reference_ok_rows,
                "clean_reference_missing_rows": clean_reference_missing_rows,
                "clean_reference_not_ok_rows": clean_reference_not_ok_rows,
            },
            "focus_fault_counts": focus_observed,
            "target_count": target_count,
            "test_rows": test_rows,
            "accepted_shadow_count": accepted_shadow_count,
            "shield_fallback_count": shield_fallback_count,
            "feature_ood_fallback_count": feature_ood_fallback_count,
            "safety_fallback_count": safety_fallback_count,
            "shield_activation_count": int(shadow.get("shield_activation_count") or 0),
            "accepted_shadow_fault_categories": sorted(accepted_shadow_faults),
            "vertical_identifiability": vertical_identifiability,
            "model_improvements": {
                "normalized_mae_vs_zero": mae_vs_zero,
                "normalized_rmse_vs_zero": rmse_vs_zero,
                "normalized_mae_vs_lookup": mae_vs_lookup,
                "normalized_rmse_vs_lookup": rmse_vs_lookup,
            },
        },
        "checks": checks,
        "blockers": blockers,
        "warnings": warnings,
        "next_actions": _next_actions(blockers),
        "notes": [
            "This gate is intentionally conservative. Passing it allows live A/B experiments, not direct neural control.",
            "Neural-PID remains advisory-only until a separate controller-integration gate is defined and verified.",
        ],
    }
    _write_json(out_json, summary)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(render_markdown(summary), encoding="utf-8")
    return summary


def _next_actions(blockers: list[dict[str, Any]]) -> list[str]:
    names = {str(blocker.get("name")) for blocker in blockers}
    actions: list[str] = []
    if "dataset_min_labels" in names or "focus_fault_label_floor" in names:
        actions.append("Continue guarded XPPython live collection until dataset v1 reaches the target label/fault coverage.")
    if "dataset_objective_coverage" in names:
        actions.append("Refresh the Step 3 PID corrections dataset so every label includes neural_pid_objective loss/reward coverage.")
    if "threshold_upward_vs_component_coverage" in names:
        actions.append("Refresh or rebuild the Step 3 dataset so every objective includes threshold_upward_vs near-threshold ballooning coverage.")
    if "clean_reference_agreement_coverage" in names:
        actions.append("Re-run clean/no-bias ILS-reference sweeps and keep only labels where reference_agreement.diagnosis is reference_agreement_ok.")
    if "vertical_identifiability" in names:
        actions.append("Keep vertical PID correction advisory-only; require a reviewed response model, replicated stationary evidence, and resolved vertical oscillation before live A/B.")
    if "accepted_shadow_comparisons" in names or "accepted_shadow_fault_coverage" in names:
        actions.append("Run accepted live sweeps with shadow advisory enabled, then refresh shadow comparison summaries.")
    if "shadow_shield_safety" in names:
        actions.append("Keep neural suggestions in shadow mode and inspect correction-shield or feature-OOD fallback records before any live A/B.")
    if any(name.startswith("model_beats_") for name in names) or "model_test_rows" in names:
        actions.append("Do not train larger models yet; first expand accepted labels, then compare against zero and fault-category lookup again.")
    if not actions:
        actions.append("Proceed to a tightly scoped frozen-PID vs neural-suggested-PID live A/B plan; keep neural control disabled by default.")
    return actions


def render_markdown(summary: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID v1 Readiness Gate",
        "",
        f"Created: {summary['created_at']}",
        "",
        f"- Ready for live A/B: `{summary['ready_for_live_ab']}`",
        f"- Ready for neural control: `{summary['ready_for_neural_control']}`",
        "",
        "## Observed",
        "",
        f"- Labels: `{summary['observed']['current_label_count']}`",
        f"- Dataset summary rows: `{summary['observed']['dataset_summary_rows']}`",
        f"- Rows with neural objective: `{summary['observed']['rows_with_neural_pid_objective']}`",
        f"- Rows missing neural objective: `{summary['observed']['rows_missing_neural_pid_objective']}`",
        f"- Threshold upward-VS coverage: `{summary['observed']['threshold_upward_vs']}`",
        f"- Clean reference agreement: `{summary['observed']['clean_reference_agreement']}`",
        f"- Target count: `{summary['observed']['target_count']}`",
        f"- Model test rows: `{summary['observed']['test_rows']}`",
        f"- Accepted shadow comparisons: `{summary['observed']['accepted_shadow_count']}`",
        f"- Shield fallback count: `{summary['observed']['shield_fallback_count']}`",
        f"- Feature-OOD fallback count: `{summary['observed']['feature_ood_fallback_count']}`",
        f"- Safety fallback count: `{summary['observed']['safety_fallback_count']}`",
        f"- Shield activation count: `{summary['observed']['shield_activation_count']}`",
        f"- Accepted shadow fault categories: `{summary['observed']['accepted_shadow_fault_categories']}`",
        f"- Model improvements: `{summary['observed']['model_improvements']}`",
        f"- Vertical identifiability: `{summary['observed']['vertical_identifiability']}`",
        "",
        "## Checks",
        "",
        "| Check | Pass | Observed | Required |",
        "| --- | ---: | --- | --- |",
    ]
    for check in summary["checks"]:
        lines.append(
            f"| `{check['name']}` | `{check['passed']}` | `{check['observed']}` | `{check['required']}` |"
        )
    lines.extend(["", "## Next Actions", ""])
    for action in summary["next_actions"]:
        lines.append(f"- {action}")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate whether Neural-PID v1 is ready for live A/B experiments.")
    parser.add_argument("--status-json", default=str(DEFAULT_STATUS_JSON))
    parser.add_argument("--shadow-comparison-json", default=str(DEFAULT_SHADOW_COMPARISON_JSON))
    parser.add_argument("--model-evaluation-json", default=str(DEFAULT_MODEL_EVALUATION_JSON))
    parser.add_argument("--target-keys-json", default=str(DEFAULT_TARGET_KEYS_JSON))
    parser.add_argument("--dataset-summary-json", default=str(DEFAULT_DATASET_SUMMARY_JSON))
    parser.add_argument("--vertical-identifiability-json", default=str(DEFAULT_VERTICAL_IDENTIFIABILITY_JSON))
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    parser.add_argument("--min-labels", type=int, default=120)
    parser.add_argument("--min-focus-labels", type=int, default=8)
    parser.add_argument("--min-accepted-shadow-comparisons", type=int, default=10)
    parser.add_argument("--min-shadow-fault-categories", type=int, default=3)
    parser.add_argument("--min-test-rows", type=int, default=20)
    parser.add_argument("--min-target-count", type=int, default=8)
    parser.add_argument("--max-target-count", type=int, default=12)
    parser.add_argument("--max-threshold-upward-vs-positive-ratio", type=float, default=0.35)
    args = parser.parse_args()

    summary = build_readiness_gate(
        status_json=Path(args.status_json),
        shadow_comparison_json=Path(args.shadow_comparison_json),
        model_evaluation_json=Path(args.model_evaluation_json),
        target_keys_json=Path(args.target_keys_json),
        dataset_summary_json=Path(args.dataset_summary_json),
        vertical_identifiability_json=Path(args.vertical_identifiability_json),
        out_json=Path(args.out_json),
        out_md=Path(args.out_md),
        min_labels=args.min_labels,
        min_focus_labels=args.min_focus_labels,
        min_accepted_shadow_comparisons=args.min_accepted_shadow_comparisons,
        min_shadow_fault_categories=args.min_shadow_fault_categories,
        min_test_rows=args.min_test_rows,
        min_target_count=args.min_target_count,
        max_target_count=args.max_target_count,
        max_threshold_upward_vs_positive_ratio=args.max_threshold_upward_vs_positive_ratio,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if not summary["ready_for_live_ab"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
