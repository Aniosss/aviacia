"""Build immutable frozen-profile validation/test outcomes without PID-K targets."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.build_g006_measured_labels import (
    _fault_runtime_evidence,
    _path,
    _read_json,
    _relative,
    _scenario_catalog,
)
from scripts.neural_pid_observer import estimate_telemetry_file


def _selected_candidate(result: dict[str, Any]) -> dict[str, Any] | None:
    selected = result.get("best_profile")
    for candidate in result.get("candidate_results", []):
        if isinstance(candidate, dict) and candidate.get("profile") == selected:
            return candidate
    return None


def _coverage_profiles(path: Path) -> dict[str, dict[str, Any]]:
    payload = _read_json(path)
    if not isinstance(payload, dict):
        raise ValueError("coverage profile manifest must be an object")
    if (payload.get("selection_contract") or {}).get("coverage_only") is not True:
        raise ValueError("profile manifest must declare coverage_only")
    profiles: dict[str, dict[str, Any]] = {}
    for profile in payload.get("profiles") or []:
        if not isinstance(profile, dict):
            continue
        name = str(profile.get("name") or "")
        if not name or profile.get("diagnostic_only") is not True:
            continue
        if name in profiles:
            raise ValueError(f"duplicate coverage profile: {name}")
        profiles[name] = profile
    if not profiles:
        raise ValueError("coverage profile manifest has no diagnostic profiles")
    return profiles


def _strict_three_replica(result: dict[str, Any], candidate: dict[str, Any]) -> bool:
    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    summary = candidate.get("replica_summary") if isinstance(candidate.get("replica_summary"), dict) else {}
    replicas = candidate.get("replicas") if isinstance(candidate.get("replicas"), list) else []
    references = [
        replica.get("reference_agreement")
        for replica in replicas
        if isinstance(replica, dict) and isinstance(replica.get("reference_agreement"), dict)
    ]
    return (
        result.get("best_quality_accepted") is True
        and quality.get("strict_tz_accepted") is True
        and quality.get("selection_accepted") is True
        and int(summary.get("completed") or 0) >= 3
        and int(summary.get("accepted") or 0) >= 3
        and int(summary.get("required_accepted") or 0) >= 3
        and len(replicas) >= 3
        and len(references) >= 3
        and all(report.get("diagnosis") == "reference_agreement_ok" for report in references)
    )


def build_coverage_outcomes(
    *,
    sweep_dirs: list[Path],
    scenario_catalog: Path,
    coverage_profiles: Path,
    out_jsonl: Path,
    summary_path: Path,
    outcome_namespace: str = "g011_coverage",
) -> dict[str, Any]:
    """Emit validation/test outcomes while preserving the no-new-K invariant."""

    catalog, catalog_sha256 = _scenario_catalog(scenario_catalog)
    profiles = _coverage_profiles(coverage_profiles)
    rows: list[dict[str, Any]] = []
    rejected: list[dict[str, str]] = []
    seen: set[str] = set()
    for sweep_dir in sweep_dirs:
        payload = _read_json(sweep_dir / "profile_results.json")
        if not isinstance(payload, list):
            raise ValueError(f"profile results must be a list: {sweep_dir}")
        for result in payload:
            if not isinstance(result, dict):
                continue
            scenario = result.get("scenario") if isinstance(result.get("scenario"), dict) else {}
            name = str(scenario.get("name") or "")
            source = catalog.get(name)
            candidate = _selected_candidate(result)
            if not name or source is None:
                rejected.append({"scenario": name or "<missing>", "reason": "scenario_missing_from_catalog"})
                continue
            if name in seen:
                raise ValueError(f"duplicate coverage outcome: {name}")
            if source.get("dataset_split") not in {"validation", "test"}:
                rejected.append({"scenario": name, "reason": "coverage_outcome_requires_validation_or_test_split"})
                continue
            if source.get("supervision_role") != "pid_correction":
                rejected.append({"scenario": name, "reason": "coverage_outcome_requires_pid_correction_source"})
                continue
            if source.get("random_seed") != scenario.get("random_seed"):
                rejected.append({"scenario": name, "reason": "scenario_seed_mismatch"})
                continue
            if candidate is None or str(candidate.get("profile") or "") not in profiles:
                rejected.append({"scenario": name, "reason": "coverage_profile_missing_or_not_frozen"})
                continue
            if result.get("usable_for_supervised_training") is not False:
                rejected.append({"scenario": name, "reason": "coverage_result_must_not_be_training_eligible"})
                continue
            if not _strict_three_replica(result, candidate):
                rejected.append({"scenario": name, "reason": "strict_three_replica_or_reference_gate_failed"})
                continue

            expected_faults = source.get("faults", {}).get("enabled", [])
            replicas = [replica for replica in candidate.get("replicas", []) if isinstance(replica, dict)][:3]
            verified_replicas: list[dict[str, Any]] = []
            telemetry_paths: list[Path] = []
            failure: str | None = None
            for replica in replicas:
                telemetry = _path(str(replica.get("telemetry_jsonl") or ""))
                sample_value = replica.get("fault_runtime_status_samples_path")
                samples = _path(sample_value) if isinstance(sample_value, str) and sample_value else None
                verified, reason, reply = _fault_runtime_evidence(samples, expected_faults, source.get("faults", {}))
                if not verified or not telemetry.exists():
                    failure = str(reason or "missing_measured_artifact")
                    break
                telemetry_paths.append(telemetry)
                verified_replicas.append(
                    {
                        "telemetry_jsonl": _relative(telemetry),
                        "fault_runtime_status_samples": _relative(samples) if samples else None,
                        "runtime": reply.get("runtime") if reply else None,
                    }
                )
            if failure:
                rejected.append({"scenario": name, "reason": failure})
                continue

            try:
                observer = estimate_telemetry_file(telemetry_paths[0])
            except Exception as exc:
                observer = {"available": False, "reason": f"{type(exc).__name__}: {exc}"}
            quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
            rows.append(
                {
                    "schema_version": 1,
                    "outcome_id": f"{outcome_namespace}::{name}",
                    "scenario_name": name,
                    "random_seed": source.get("random_seed"),
                    "dataset_split": source.get("dataset_split"),
                    "supervision_role": "frozen_profile_coverage_only",
                    "fault_groups": expected_faults,
                    "conditions": source,
                    "selected_profile": str(candidate.get("profile")),
                    "profile_status": profiles[str(candidate.get("profile"))].get("library_status"),
                    "observer_estimates": observer,
                    "acceptance": {
                        "strict_tz_accepted": True,
                        "reference_agreement": "all_three_replicas_ok",
                        "replica_policy": "three_replicas",
                    },
                    "metrics": {"quality": quality, "replica_summary": candidate.get("replica_summary")},
                    "provenance": {
                        "sweep_dir": _relative(sweep_dir),
                        "profile_results": _relative(sweep_dir / "profile_results.json"),
                        "coverage_profile_manifest": _relative(coverage_profiles),
                        "scenario_catalog": _relative(scenario_catalog),
                        "scenario_catalog_sha256": catalog_sha256,
                        "replica_evidence": verified_replicas,
                        "measured": True,
                        "excluded_from_pid_k_regression": True,
                        "excluded_from_profile_selection": True,
                        "observer_uses_true_fault_labels": False,
                    },
                }
            )
            seen.add(name)

    out_jsonl.parent.mkdir(parents=True, exist_ok=True)
    out_jsonl.write_text("".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows), encoding="utf-8")
    summary = {
        "schema_version": 1,
        "measured_coverage_outcome_count": len(rows),
        "rejected_count": len(rejected),
        "rejected": rejected,
        "outcomes": _relative(out_jsonl),
        "coverage_profiles": _relative(coverage_profiles),
        "scenario_catalog": _relative(scenario_catalog),
        "sweep_dirs": [_relative(path) for path in sweep_dirs],
        "contract": {
            "strict_three_replicas": True,
            "reference_agreement_required": True,
            "excluded_from_pid_k_regression": True,
            "excluded_from_profile_selection": True,
        },
    }
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sweep-dir", action="append", required=True, type=Path)
    parser.add_argument("--scenario-catalog", required=True, type=Path)
    parser.add_argument("--coverage-profiles", required=True, type=Path)
    parser.add_argument("--out-jsonl", required=True, type=Path)
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--outcome-namespace", default="g011_coverage")
    args = parser.parse_args()
    print(
        json.dumps(
            build_coverage_outcomes(
                sweep_dirs=args.sweep_dir,
                scenario_catalog=args.scenario_catalog,
                coverage_profiles=args.coverage_profiles,
                out_jsonl=args.out_jsonl,
                summary_path=args.summary,
                outcome_namespace=args.outcome_namespace,
            ),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
