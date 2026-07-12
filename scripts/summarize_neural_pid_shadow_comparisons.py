from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


DEFAULT_RUNS_ROOT = ROOT / "runs"
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "shadow_comparison_summary.json"
DEFAULT_OUT_MD = DEFAULT_OUT_JSON.with_suffix(".md")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _resolve_repo_path(value: Any, fallback: Path) -> Path:
    if isinstance(value, str) and value:
        path = Path(value)
        if path.is_absolute():
            return path
        return ROOT / path
    return fallback


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _mean(values: list[float]) -> float | None:
    return None if not values else sum(values) / len(values)


def _fallback_record(run: dict[str, Any], advisory: dict[str, Any], advisory_index: int) -> dict[str, Any]:
    shield = advisory.get("shield") if isinstance(advisory.get("shield"), dict) else {}
    feature_ood = advisory.get("feature_ood") if isinstance(advisory.get("feature_ood"), dict) else {}
    events = shield.get("events") if isinstance(shield.get("events"), list) else []
    return {
        "summary_json": _relative(run["summary_path"]),
        "advisory_jsonl": _relative(run["advisory_path"]),
        "advisory_index": advisory_index,
        "scenario_name": advisory.get("scenario_name") or advisory.get("scenario"),
        "fault_category": advisory.get("fault_category") or "unknown",
        "fallback_reasons": advisory.get("fallback_reasons") or [],
        "applied_to_controller": advisory.get("applied_to_controller"),
        "advisory_mode": advisory.get("advisory_mode"),
        "shield_activation_count": int(shield.get("activation_count") or 0),
        "shield_activated_kinds": shield.get("activated_kinds") or [],
        "shield_event_keys": [event.get("key") for event in events if isinstance(event, dict) and event.get("key")],
        "shield_fallback_to_baseline_required": bool(shield.get("fallback_to_baseline_required")),
        "shield_ood_score": shield.get("ood_score"),
        "shield_ood_blocked": bool(shield.get("ood_blocked")),
        "feature_ood_fallback_to_baseline_required": bool(feature_ood.get("fallback_to_baseline_required")),
        "feature_ood_score": feature_ood.get("score"),
        "feature_ood_max_normalized_l2": feature_ood.get("max_normalized_l2"),
        "feature_ood_blocked": bool(feature_ood.get("ood_blocked")),
        "safety_fallback_to_baseline_required": bool(advisory.get("fallback_to_baseline_required")),
    }


def _load_comparison_runs(root: Path) -> list[dict[str, Any]]:
    runs: list[dict[str, Any]] = []
    for summary_path in sorted(root.glob("**/shadow_advisory/**/comparison/summary.json")):
        try:
            summary = _read_json(summary_path)
        except (OSError, json.JSONDecodeError):
            continue
        if not isinstance(summary, dict):
            continue
        comparison_path = _resolve_repo_path(summary.get("comparison_jsonl"), summary_path.parent / "shadow_vs_sweep.jsonl")
        advisory_path = _resolve_repo_path(summary.get("advisory_jsonl"), summary_path.parent.parent / "advisory.jsonl")
        rows = _read_jsonl(comparison_path)
        advisories = _read_jsonl(advisory_path)
        runs.append(
            {
                "summary_path": summary_path,
                "summary": summary,
                "comparison_path": comparison_path,
                "advisory_path": advisory_path,
                "rows": rows,
                "advisories": advisories,
            }
        )
    return runs


def summarize_shadow_comparisons(
    runs_root: Path = DEFAULT_RUNS_ROOT,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
) -> dict[str, Any]:
    comparison_runs = _load_comparison_runs(runs_root)
    by_fault: dict[str, dict[str, Any]] = defaultdict(
        lambda: {
            "row_count": 0,
            "matched_sweep_count": 0,
            "vector_compared_count": 0,
            "accepted_best_count": 0,
            "nearest_candidate_available_count": 0,
            "nearest_candidate_match_count": 0,
            "prediction_vs_best_rmse_values": [],
        }
    )
    target_errors: dict[str, list[float]] = defaultdict(list)
    all_rmse: list[float] = []
    nearest_available = 0
    nearest_matches = 0
    matched_rows = 0
    vector_rows = 0
    accepted_best_rows = 0
    advisory_records = 0
    applied_true = 0
    shadow_only_records = 0
    shield_activation_count = 0
    shield_fallback_count = 0
    feature_ood_fallback_count = 0
    safety_fallback_count = 0
    fallback_records: list[dict[str, Any]] = []
    run_summaries: list[dict[str, Any]] = []

    for run in comparison_runs:
        summary = run["summary"]
        rows = run["rows"]
        advisories = run["advisories"]
        advisory_records += len(advisories)
        run_fallback_records = 0
        for advisory_index, advisory in enumerate(advisories):
            if advisory.get("applied_to_controller") is True:
                applied_true += 1
            if advisory.get("advisory_mode") == "shadow_only" and advisory.get("applied_to_controller") is False:
                shadow_only_records += 1
            shield = advisory.get("shield") if isinstance(advisory.get("shield"), dict) else {}
            feature_ood = advisory.get("feature_ood") if isinstance(advisory.get("feature_ood"), dict) else {}
            shield_activation_count += int(shield.get("activation_count") or 0)
            shield_fallback = bool(shield.get("fallback_to_baseline_required"))
            feature_ood_fallback = bool(feature_ood.get("fallback_to_baseline_required"))
            safety_fallback = bool(advisory.get("fallback_to_baseline_required"))
            shield_fallback_count += 1 if shield_fallback else 0
            feature_ood_fallback_count += 1 if feature_ood_fallback else 0
            safety_fallback_count += 1 if safety_fallback else 0
            if shield_fallback or feature_ood_fallback or safety_fallback:
                fallback_records.append(_fallback_record(run, advisory, advisory_index))
                run_fallback_records += 1

        run_rmse_values: list[float] = []
        for row in rows:
            fault = str(row.get("fault_category") or "unknown")
            fault_bucket = by_fault[fault]
            fault_bucket["row_count"] += 1
            if row.get("matched_sweep"):
                matched_rows += 1
                fault_bucket["matched_sweep_count"] += 1
            if row.get("actual_best_pid_corrections"):
                vector_rows += 1
                fault_bucket["vector_compared_count"] += 1
            if row.get("sweep_best_quality_accepted"):
                accepted_best_rows += 1
                fault_bucket["accepted_best_count"] += 1
            if row.get("nearest_candidate_to_prediction") is not None:
                nearest_available += 1
                fault_bucket["nearest_candidate_available_count"] += 1
                if row.get("nearest_candidate_matches_actual_best"):
                    nearest_matches += 1
                    fault_bucket["nearest_candidate_match_count"] += 1
            rmse = row.get("prediction_vs_best_rmse")
            if _is_number(rmse):
                value = float(rmse)
                all_rmse.append(value)
                run_rmse_values.append(value)
                fault_bucket["prediction_vs_best_rmse_values"].append(value)
            absolute_error = row.get("absolute_error") if isinstance(row.get("absolute_error"), dict) else {}
            for key, error in absolute_error.items():
                if _is_number(error):
                    target_errors[str(key)].append(float(error))

        run_summaries.append(
            {
                "summary_json": _relative(run["summary_path"]),
                "comparison_jsonl": _relative(run["comparison_path"]),
                "advisory_jsonl": _relative(run["advisory_path"]),
                "advisory_count": summary.get("advisory_count", len(advisories)),
                "matched_sweep_count": summary.get("matched_sweep_count"),
                "vector_compared_count": summary.get("vector_compared_count"),
                "prediction_vs_best_rmse_mean": _mean(run_rmse_values)
                if run_rmse_values
                else summary.get("prediction_vs_best_rmse_mean"),
                "shield_activation_count": summary.get("shield_activation_count"),
                "shield_fallback_count": summary.get("shield_fallback_count"),
                "feature_ood_fallback_count": summary.get("feature_ood_fallback_count"),
                "safety_fallback_count": summary.get("safety_fallback_count"),
                "fallback_record_count": run_fallback_records,
                "fault_categories": summary.get("fault_categories", {}),
            }
        )

    by_fault_summary = {}
    for fault, values in sorted(by_fault.items()):
        nearest_count = int(values["nearest_candidate_available_count"])
        by_fault_summary[fault] = {
            "row_count": values["row_count"],
            "matched_sweep_count": values["matched_sweep_count"],
            "vector_compared_count": values["vector_compared_count"],
            "accepted_best_count": values["accepted_best_count"],
            "nearest_candidate_available_count": nearest_count,
            "nearest_profile_match_rate": None
            if nearest_count == 0
            else values["nearest_candidate_match_count"] / nearest_count,
            "prediction_vs_best_rmse_mean": _mean(values["prediction_vs_best_rmse_values"]),
        }

    target_error_summary = {
        key: {"mean_absolute_error": _mean(values), "count": len(values)}
        for key, values in sorted(target_errors.items())
    }
    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "runs_root": _relative(runs_root),
        "comparison_run_count": len(comparison_runs),
        "advisory_records": advisory_records,
        "shadow_only_records": shadow_only_records,
        "applied_to_controller_true_count": applied_true,
        "all_advisories_shadow_only": applied_true == 0 and advisory_records == shadow_only_records,
        "shield_activation_count": shield_activation_count,
        "shield_fallback_count": shield_fallback_count,
        "feature_ood_fallback_count": feature_ood_fallback_count,
        "safety_fallback_count": safety_fallback_count,
        "fallback_record_count": len(fallback_records),
        "fallback_records": fallback_records,
        "all_advisories_passed_shield_without_fallback": shield_fallback_count == 0,
        "all_advisories_passed_feature_ood_without_fallback": feature_ood_fallback_count == 0,
        "all_advisories_passed_safety_without_fallback": safety_fallback_count == 0,
        "matched_sweep_count": matched_rows,
        "vector_compared_count": vector_rows,
        "accepted_best_count": accepted_best_rows,
        "nearest_candidate_available_count": nearest_available,
        "nearest_profile_match_rate": None if nearest_available == 0 else nearest_matches / nearest_available,
        "prediction_vs_best_rmse_mean": _mean(all_rmse),
        "by_fault_category": by_fault_summary,
        "target_absolute_error": target_error_summary,
        "runs": run_summaries,
        "notes": [
            "This aggregates shadow advisory comparisons only. It does not enable neural control.",
            "Shield fallback records must block live A/B because the neural correction was outside the trusted envelope.",
            "Feature-OOD fallback records must also block live A/B because the scenario is outside the model training distribution.",
            "A low error here is evidence for advisory usefulness, not live A/B safety.",
            "Rows whose sweep did not produce accepted quality should be treated as diagnostic, not positive training evidence.",
        ],
    }
    _write_json(out_json, summary)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(render_markdown(summary), encoding="utf-8")
    return summary


def render_markdown(summary: dict[str, Any]) -> str:
    lines = [
        "# Neural-PID Shadow Comparison Summary",
        "",
        f"Created: {summary['created_at']}",
        "",
        "## Totals",
        "",
        f"- Comparison runs: `{summary['comparison_run_count']}`",
        f"- Advisory records: `{summary['advisory_records']}`",
        f"- All advisories shadow-only: `{summary['all_advisories_shadow_only']}`",
        f"- Applied-to-controller true count: `{summary['applied_to_controller_true_count']}`",
        f"- Shield activation count: `{summary['shield_activation_count']}`",
        f"- Shield fallback count: `{summary['shield_fallback_count']}`",
        f"- Feature-OOD fallback count: `{summary['feature_ood_fallback_count']}`",
        f"- Safety fallback count: `{summary['safety_fallback_count']}`",
        f"- Fallback record count: `{summary.get('fallback_record_count', 0)}`",
        f"- All advisories passed shield without fallback: `{summary['all_advisories_passed_shield_without_fallback']}`",
        f"- All advisories passed feature-OOD without fallback: `{summary['all_advisories_passed_feature_ood_without_fallback']}`",
        f"- All advisories passed safety without fallback: `{summary['all_advisories_passed_safety_without_fallback']}`",
        f"- Matched sweep rows: `{summary['matched_sweep_count']}`",
        f"- Vector-compared rows: `{summary['vector_compared_count']}`",
        f"- Accepted best rows: `{summary['accepted_best_count']}`",
        f"- Mean prediction-vs-best RMSE: `{summary['prediction_vs_best_rmse_mean']}`",
        f"- Nearest-profile match rate: `{summary['nearest_profile_match_rate']}`",
        "",
        "## Fault Categories",
        "",
        "| Fault category | Rows | Accepted best | Mean RMSE | Nearest match rate |",
        "| --- | ---: | ---: | ---: | ---: |",
    ]
    for fault, values in summary["by_fault_category"].items():
        lines.append(
            "| `{fault}` | {rows} | {accepted} | {rmse} | {nearest} |".format(
                fault=fault,
                rows=values.get("row_count", 0),
                accepted=values.get("accepted_best_count", 0),
                rmse=values.get("prediction_vs_best_rmse_mean"),
                nearest=values.get("nearest_profile_match_rate"),
            )
        )
    lines.extend(
        [
            "",
            "## Target Errors",
            "",
            "| Target | Mean abs error | Count |",
            "| --- | ---: | ---: |",
        ]
    )
    for key, values in summary["target_absolute_error"].items():
        lines.append(f"| `{key}` | {values.get('mean_absolute_error')} | {values.get('count', 0)} |")
    fallback_records = summary.get("fallback_records") or []
    if fallback_records:
        lines.extend(
            [
                "",
                "## Fallback Records",
                "",
                "| Scenario | Fault | Reasons | Shield events | Feature-OOD score | Source |",
                "| --- | --- | --- | --- | ---: | --- |",
            ]
        )
        for record in fallback_records:
            reasons = ", ".join(str(item) for item in record.get("fallback_reasons") or [])
            event_keys = ", ".join(str(item) for item in record.get("shield_event_keys") or [])
            source = f"{record.get('advisory_jsonl')}#{record.get('advisory_index')}"
            lines.append(
                "| `{scenario}` | `{fault}` | `{reasons}` | `{events}` | {score} | `{source}` |".format(
                    scenario=record.get("scenario_name"),
                    fault=record.get("fault_category"),
                    reasons=reasons,
                    events=event_keys,
                    score=record.get("feature_ood_score"),
                    source=source,
                )
            )
    lines.extend(["", "## Runs", "", "| Summary | Matched | Mean RMSE |", "| --- | ---: | ---: |"])
    for run in summary["runs"]:
        lines.append(
            f"| `{run.get('summary_json')}` | {run.get('matched_sweep_count')} | {run.get('prediction_vs_best_rmse_mean')} |"
        )
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Aggregate Neural-PID shadow advisory vs sweep-best comparison artifacts.")
    parser.add_argument("--runs-root", default=str(DEFAULT_RUNS_ROOT))
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    args = parser.parse_args()

    summary = summarize_shadow_comparisons(
        runs_root=Path(args.runs_root),
        out_json=Path(args.out_json),
        out_md=Path(args.out_md),
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
