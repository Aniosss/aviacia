"""Recompute quality/reference evaluation from immutable live-sweep telemetry.

The original ``profile_results.json`` is treated as an immutable execution
artifact.  This tool only creates a versioned derivative when the evaluator
changes, then rebuilds replica aggregation and row eligibility from the new
reference reports.  It never turns a failed trajectory into a pass: all
existing quality/collection gates remain intact.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.analyze_reference_agreement import analyze_reference_agreement
from scripts.check_xppython_collection import check_scenario
from scripts.export_xppython_collection import _load_geometric_bias_m
from scripts.neural_pid_objective import evaluate_telemetry_file
from scripts.run_pid_candidate_sweep import (
    _aggregate_replica_candidate,
    _best_quality_features,
    _choose_best_candidate,
    _quality_selection_accepted,
    _relative,
    _with_pid_tuning_diagnosis,
)
from scripts.tune_pid_from_dataset import _asdict, score_records


REFERENCE_EVALUATOR_SCHEMA_VERSION = 5


def _read_rows(path: Path) -> list[dict[str, Any]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, list) or not all(isinstance(row, dict) for row in payload):
        raise ValueError(f"profile results must be a JSON list of objects: {path}")
    return payload


def _resolve(path_value: Any, *, input_path: Path) -> Path:
    if not isinstance(path_value, str) or not path_value:
        raise ValueError("replica is missing telemetry_jsonl")
    path = Path(path_value)
    if path.is_absolute():
        return path
    root_path = ROOT / path
    if root_path.exists():
        return root_path
    return input_path.parent / path


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _resolve_controller_config(candidate: dict[str, Any], scenario_dir: Path, input_path: Path) -> Path:
    runtime_config = scenario_dir / "controller_runtime_config.json"
    if runtime_config.is_file():
        return runtime_config
    value = candidate.get("config")
    if not isinstance(value, str) or not value:
        raise ValueError("candidate is missing controller config")
    config = Path(value)
    if config.is_absolute():
        return config
    root_config = ROOT / config
    if root_config.exists():
        return root_config
    return input_path.parent / config


def _resolve_nav_runtime_status(replica: dict[str, Any], *, telemetry: Path, input_path: Path) -> Path | None:
    """Prefer the recorded NAV sample path, then the episode-local sidecar."""

    value = replica.get("nav_runtime_status_samples_path")
    if isinstance(value, str) and value:
        resolved = _resolve(value, input_path=input_path)
        if resolved.is_file():
            return resolved
    sidecar = telemetry.parent / "nav_runtime_status_samples.json"
    return sidecar if sidecar.is_file() else None


def _recompute_replica_execution(
    replica: dict[str, Any],
    candidate: dict[str, Any],
    scenario_name: str,
    *,
    input_path: Path,
) -> dict[str, Any]:
    """Refresh derived evaluation fields without changing live-run artifacts."""

    updated = copy.deepcopy(replica)
    telemetry = _resolve(updated.get("telemetry_jsonl"), input_path=input_path)
    scenario_dir = telemetry.parent
    config = _resolve_controller_config(candidate, scenario_dir, input_path)
    quality = check_scenario(scenario_dir, _load_geometric_bias_m(config))
    generic_accepted = quality.get("accepted") is True
    strict_tz_accepted = bool(
        isinstance(quality.get("tz_acceptance"), dict)
        and quality["tz_acceptance"].get("accepted") is True
    )
    original_quality = updated.get("quality") if isinstance(updated.get("quality"), dict) else {}
    require_strict_tz = original_quality.get("selection_acceptance") == "strict_tz"
    quality["generic_accepted"] = generic_accepted
    quality["strict_tz_accepted"] = strict_tz_accepted
    quality["selection_acceptance"] = "strict_tz" if require_strict_tz else "generic"
    quality["selection_accepted"] = strict_tz_accepted if require_strict_tz else generic_accepted
    score = score_records(
        {
            "scenario": scenario_name,
            "layer": "pid_candidate_sweep",
            "quality_accepted": _quality_selection_accepted(quality),
            "artifacts": {"telemetry_jsonl": _relative(telemetry)},
        },
        ROOT,
    )
    nav = _resolve_nav_runtime_status(updated, telemetry=telemetry, input_path=input_path)
    try:
        objective = evaluate_telemetry_file(telemetry)
        objective_error = None
    except Exception as exc:  # preserve a usable derivative when a legacy objective cannot load
        objective = None
        objective_error = f"{type(exc).__name__}: {exc}"
    try:
        reference = analyze_reference_agreement(telemetry, nav)
        reference_error = None
    except Exception as exc:  # preserve a usable derivative when a legacy reference cannot load
        reference = None
        reference_error = f"{type(exc).__name__}: {exc}"
    updated.update(
        {
            "quality": quality,
            "score": _asdict(score),
            "neural_pid_objective": objective,
            "neural_pid_objective_error": objective_error,
            "reference_agreement": reference,
            "reference_agreement_error": reference_error,
            "telemetry_jsonl": _relative(telemetry),
        }
    )
    return _with_pid_tuning_diagnosis(updated)


def _policy(candidate: dict[str, Any]) -> tuple[int, bool, bool]:
    summary = candidate.get("replica_summary")
    if not isinstance(summary, dict):
        raise ValueError("candidate is missing replica_summary")
    required = max(1, int(summary.get("required_accepted", 1)))
    requires_reference = bool(summary.get("reference_agreement_required", False))
    training_eligible = summary.get("training_eligibility_reason") != "diagnostic_only"
    return required, requires_reference, training_eligible


def _reanalyze_candidate(
    candidate: dict[str, Any],
    *,
    input_path: Path,
    scenario_name: str,
    allow_training_eligibility_promotion: bool,
    refresh_execution_evaluation: bool,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    replicas = candidate.get("replicas")
    if not isinstance(replicas, list) or not replicas:
        raise ValueError("candidate is missing replicas")
    required, requires_reference, source_training_eligible = _policy(candidate)
    # A changed evaluator may repair a gate, but it cannot silently promote a
    # frozen-library validation artifact into the supervised dataset.
    training_eligible = source_training_eligible and allow_training_eligibility_promotion
    updated_replicas: list[dict[str, Any]] = []
    evidence: list[dict[str, Any]] = []
    for replica in replicas:
        if not isinstance(replica, dict):
            raise ValueError("candidate contains a non-object replica")
        updated = copy.deepcopy(replica)
        telemetry = _resolve(updated.get("telemetry_jsonl"), input_path=input_path)
        if refresh_execution_evaluation:
            updated = _recompute_replica_execution(
                updated,
                candidate,
                scenario_name,
                input_path=input_path,
            )
            report = updated.get("reference_agreement")
        else:
            nav = _resolve_nav_runtime_status(updated, telemetry=telemetry, input_path=input_path)
            report = analyze_reference_agreement(telemetry, nav)
            updated["reference_agreement"] = report
        updated_replicas.append(updated)
        evidence.append(
            {
                "replica_index": updated.get("replica_index"),
                "telemetry_jsonl": str(telemetry),
                "telemetry_sha256": _sha256(telemetry),
                "reference_schema_version": report.get("schema_version") if isinstance(report, dict) else None,
                "reference_diagnosis": report.get("diagnosis") if isinstance(report, dict) else None,
                "threshold": report.get("threshold") if isinstance(report, dict) else None,
            }
        )

    rebuilt = _aggregate_replica_candidate(
        updated_replicas,
        min_accepted_replicas=required,
        training_eligible=training_eligible,
        requires_reference_agreement=requires_reference,
    )
    rebuilt["screening_only"] = bool(candidate.get("screening_only", False))
    return rebuilt, evidence


def reanalyze_profile_results(
    input_path: Path,
    *,
    allow_training_eligibility_promotion: bool = False,
    refresh_execution_evaluation: bool = False,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    source_rows = _read_rows(input_path)
    output_rows: list[dict[str, Any]] = []
    summary_rows: list[dict[str, Any]] = []
    for row_index, source_row in enumerate(source_rows):
        row = copy.deepcopy(source_row)
        candidate_results = row.get("candidate_results")
        if not isinstance(candidate_results, list) or not candidate_results:
            raise ValueError(f"row {row_index} is missing candidate_results")

        rebuilt_candidates: list[dict[str, Any]] = []
        evidence: list[dict[str, Any]] = []
        for candidate in candidate_results:
            if not isinstance(candidate, dict):
                raise ValueError(f"row {row_index} contains a non-object candidate")
            rebuilt, candidate_evidence = _reanalyze_candidate(
                candidate,
                input_path=input_path,
                scenario_name=str((row.get("scenario") or {}).get("name") or ""),
                allow_training_eligibility_promotion=allow_training_eligibility_promotion,
                refresh_execution_evaluation=refresh_execution_evaluation,
            )
            rebuilt_candidates.append(rebuilt)
            evidence.extend(candidate_evidence)
        row["candidate_results"] = rebuilt_candidates

        best, selection_policy = _choose_best_candidate(
            rebuilt_candidates,
            str(row.get("selection_policy") or "accepted_then_score"),
        )
        reproducibility = row.get("reproducibility") if isinstance(row.get("reproducibility"), dict) else {}
        replica_policy_satisfied = bool(reproducibility.get("replica_policy_satisfied", True))
        best_quality_accepted = bool(
            best
            and isinstance(best.get("quality"), dict)
            and best["quality"].get("accepted") is True
            and replica_policy_satisfied
        )
        best_training_eligible = bool(
            best_quality_accepted
            and isinstance(best, dict)
            and isinstance(best.get("replica_summary"), dict)
            and best["replica_summary"].get("eligible_for_training") is True
        )
        row["best_profile"] = None if best is None else best.get("profile")
        row["best_score"] = None if best is None else (best.get("score") or {}).get("score")
        row["selection_policy"] = selection_policy
        row["best_quality_accepted"] = best_quality_accepted
        row["usable_for_supervised_training"] = best_training_eligible
        row["label_quality"] = (
            "accepted"
            if best_training_eligible
            else "reference_reanalysis_only"
            if best_quality_accepted and not allow_training_eligibility_promotion
            else selection_policy
        )
        row["best_quality_features"] = _best_quality_features(best, selection_policy)
        row["reference_reanalysis"] = {
            "schema_version": 1,
            "evaluator": "scripts.analyze_reference_agreement",
            "evaluator_schema_version": REFERENCE_EVALUATOR_SCHEMA_VERSION,
            "source_profile_results": str(input_path),
            "source_profile_results_sha256": _sha256(input_path),
            "created_at": datetime.now().isoformat(),
            "training_eligibility_promotion_allowed": allow_training_eligibility_promotion,
            "execution_evaluation_refreshed": refresh_execution_evaluation,
            "replica_evidence": evidence,
        }
        output_rows.append(row)
        summary_rows.append(
            {
                "row_index": row_index,
                "scenario_name": (row.get("scenario") or {}).get("name"),
                "best_profile": row["best_profile"],
                "best_quality_accepted": best_quality_accepted,
                "usable_for_supervised_training": best_training_eligible,
                "selection_policy": selection_policy,
                "reference_diagnoses": [item["reference_diagnosis"] for item in evidence],
            }
        )
    summary = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "source_profile_results": str(input_path),
        "source_profile_results_sha256": _sha256(input_path),
        "evaluator": "scripts.analyze_reference_agreement",
        "evaluator_schema_version": REFERENCE_EVALUATOR_SCHEMA_VERSION,
        "training_eligibility_promotion_allowed": allow_training_eligibility_promotion,
        "execution_evaluation_refreshed": refresh_execution_evaluation,
        "row_count": len(output_rows),
        "rows": summary_rows,
    }
    return output_rows, summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Create a versioned reference-agreement reanalysis of profile sweep results.")
    parser.add_argument("input", help="Immutable source profile_results.json.")
    parser.add_argument("--out", required=True, help="New JSON output path for recomputed profile-result rows.")
    parser.add_argument("--summary", required=True, help="New JSON output path for concise reanalysis provenance.")
    parser.add_argument(
        "--allow-training-eligibility-promotion",
        action="store_true",
        help="Allow a reanalysis to promote an eligible source artifact into a training label. Off by default.",
    )
    parser.add_argument(
        "--refresh-execution-evaluation",
        action="store_true",
        help="Recompute quality and score from the original controller logs before rebuilding the derivative.",
    )
    args = parser.parse_args()

    input_path = Path(args.input).resolve()
    rows, summary = reanalyze_profile_results(
        input_path,
        allow_training_eligibility_promotion=args.allow_training_eligibility_promotion,
        refresh_execution_evaluation=args.refresh_execution_evaluation,
    )
    out_path = Path(args.out)
    summary_path = Path(args.summary)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
