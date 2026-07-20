"""Fail-closed admission of one measured five-group Pilot40 outcome."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.build_g006_measured_labels import _path, _read_json, _relative, _scenario_catalog
from scripts.build_g011_safety_outcomes import (
    _fault_enabled_evidence,
    _gear_shield_replicas,
    _rollout_actuator_receipt,
    _rollout_safety_replicas,
)
from scripts.neural_pid_observer import estimate_telemetry_file


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _selected_candidate(result: dict[str, Any]) -> dict[str, Any] | None:
    selected = str(result.get("best_profile") or "")
    for candidate in result.get("candidate_results") or []:
        if isinstance(candidate, dict) and str(candidate.get("profile") or "") == selected:
            return candidate
    return None


def _strict_receipt(candidate: dict[str, Any]) -> tuple[bool, str]:
    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    summary = quality.get("replica_summary") if isinstance(quality.get("replica_summary"), dict) else {}
    replicas = candidate.get("replicas") if isinstance(candidate.get("replicas"), list) else []
    references = [
        replica.get("reference_agreement")
        for replica in replicas
        if isinstance(replica, dict) and isinstance(replica.get("reference_agreement"), dict)
    ]
    if quality.get("strict_tz_accepted") is not True or quality.get("selection_accepted") is not True:
        return False, "strict_selection_not_accepted"
    if int(summary.get("completed") or 0) < 3 or int(summary.get("accepted") or 0) < 3:
        return False, "three_strict_replicas_required"
    if len(references) < 3 or any(report.get("diagnosis") != "reference_agreement_ok" for report in references):
        return False, "reference_agreement_required_for_every_replica"
    return True, "ok"


def _replica_telemetry(replicas: list[dict[str, Any]]) -> list[Path]:
    telemetry_paths = [_path(str(item.get("telemetry_jsonl") or "")) for item in replicas]
    if any(not path.exists() for path in telemetry_paths):
        raise ValueError("a required replica telemetry artifact is missing")
    return telemetry_paths


def _safety_receipt(
    source: dict[str, Any],
    candidate: dict[str, Any],
) -> tuple[list[dict[str, Any]], dict[str, Any], list[dict[str, Any]]]:
    expected_faults = list((source.get("faults") or {}).get("enabled") or [])
    role = str(source.get("supervision_role") or "")
    fault_profile = source.get("faults") if isinstance(source.get("faults"), dict) else {}

    if role == "shield_safety_only" and expected_faults == ["gear_misconfig"]:
        replicas = _gear_shield_replicas(candidate)
        acceptance = {
            "shield_response": "controller_abort:gear_misconfig",
            "touchdown_required": False,
            "touchdown_observed": False,
            "replica_policy": "three_fail_closed_aborts",
        }
    elif role == "rollout_safety_only":
        replicas = _rollout_safety_replicas(candidate, expected_faults, fault_profile)
        acceptance = {
            "shield_response": "three_first_touchdown_actuator_receipts",
            "touchdown_required": True,
            "touchdown_observed": True,
            "replica_policy": "three_rollout_safety_receipts",
            "rollout_scored": False,
        }
    else:
        raise ValueError(f"unsupported safety-only Pilot40 role: {role or '<missing>'}")
    if replicas is None:
        raise ValueError("strict Pilot40 safety receipt rejected")

    runtime_evidence: list[dict[str, Any]] = []
    for replica in replicas:
        sample_value = replica.get("fault_runtime_status_samples_path")
        sample_path = _path(str(sample_value)) if isinstance(sample_value, str) and sample_value else None
        active, reason, flight_reply = _fault_enabled_evidence(sample_path, expected_faults)
        if not active:
            raise ValueError(f"fault runtime evidence rejected: {reason}")
        touchdown_reply = None
        if role == "rollout_safety_only":
            receipt_ok, receipt_reason, touchdown_reply = _rollout_actuator_receipt(
                replica.get("touchdown_rollout_support_status"), expected_faults, fault_profile
            )
            if not receipt_ok:
                raise ValueError(f"touchdown actuator receipt rejected: {receipt_reason}")
        runtime_evidence.append(
            {
                "telemetry_jsonl": _relative(_path(str(replica.get("telemetry_jsonl") or ""))),
                "fault_runtime_status_samples": _relative(sample_path) if sample_path else None,
                "runtime": flight_reply.get("runtime") if flight_reply else None,
                "touchdown_rollout_runtime": touchdown_reply.get("runtime") if touchdown_reply else None,
            }
        )
    return replicas, acceptance, runtime_evidence


def register_outcome(
    *,
    sweep_dir: Path,
    scenario_catalog: Path,
    outcomes_path: Path,
    summary_path: Path,
) -> dict[str, Any]:
    catalog, catalog_sha256 = _scenario_catalog(scenario_catalog)
    payload = _read_json(sweep_dir / "profile_results.json")
    if not isinstance(payload, list) or len(payload) != 1 or not isinstance(payload[0], dict):
        raise ValueError("admission requires exactly one scenario result")
    result = payload[0]
    scenario = result.get("scenario") if isinstance(result.get("scenario"), dict) else {}
    name = str(scenario.get("name") or "")
    source = catalog.get(name)
    if source is None:
        raise ValueError(f"scenario is not in the immutable Pilot40 catalog: {name or '<missing>'}")
    if source.get("random_seed") != scenario.get("random_seed"):
        raise ValueError("scenario random seed does not match the catalog")
    candidate = _selected_candidate(result)
    if candidate is None:
        raise ValueError("selected candidate is missing")

    category = str(source.get("fault_category") or "")
    if category == "nominal":
        if (source.get("faults") or {}).get("enabled"):
            raise ValueError("nominal scenario has an enabled fault")
        if str(candidate.get("profile") or "") != "frozen_baseline":
            raise ValueError("only the immutable frozen_baseline profile may admit a nominal outcome")
        accepted, receipt_reason = _strict_receipt(candidate)
        if not accepted:
            raise ValueError(f"strict Pilot40 receipt rejected: {receipt_reason}")
        replicas = [item for item in candidate.get("replicas") if isinstance(item, dict)][:3]
        acceptance = {
            "strict_tz_accepted": True,
            "reference_agreement": "all_three_replicas_ok",
            "replica_policy": "three_replicas",
        }
        selected_profile = "frozen_baseline"
        runtime_evidence: list[dict[str, Any]] | None = None
        supervision_role = "baseline_pid_control"
        fault_groups: list[str] = []
    elif category in {"gear", "nose_gear", "reverse"}:
        if str(candidate.get("profile") or "") != "baseline_frozen_identity":
            raise ValueError("safety-only Pilot40 outcomes require the immutable baseline_frozen_identity profile")
        replicas, acceptance, runtime_evidence = _safety_receipt(source, candidate)
        receipt_reason = acceptance["replica_policy"]
        selected_profile = "baseline_frozen_identity"
        supervision_role = str(source.get("supervision_role") or "")
        fault_groups = list((source.get("faults") or {}).get("enabled") or [])
    else:
        raise ValueError(
            "engine and stabilizer outcomes require a separately promoted shared PID profile; "
            "this registrar will not admit pending routes"
        )
    telemetry_paths = _replica_telemetry(replicas)
    existing = _read_jsonl(outcomes_path)
    outcome_id = f"tz_five_group_pilot40_v1::{name}"
    if any(str(item.get("outcome_id") or "") == outcome_id for item in existing):
        raise ValueError(f"outcome already registered: {outcome_id}")

    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    try:
        observer = estimate_telemetry_file(telemetry_paths[0])
    except Exception as exc:  # The flight receipt stays authoritative if a derived observer fails.
        observer = {"available": False, "reason": f"{type(exc).__name__}: {exc}"}
    row = {
        "schema_version": 1,
        "outcome_id": outcome_id,
        "scenario_name": name,
        "random_seed": source.get("random_seed"),
        "dataset_split": source.get("dataset_split"),
        "supervision_role": supervision_role,
        "fault_groups": fault_groups,
        "conditions": source,
        "selected_profile": selected_profile,
        "observer_estimates": observer,
        "acceptance": {**acceptance, "generic_quality_diagnostic": quality.get("generic_accepted")},
        "metrics": {"quality": quality, "replica_summary": quality.get("replica_summary")},
        "provenance": {
            "sweep_dir": _relative(sweep_dir),
            "profile_results": _relative(sweep_dir / "profile_results.json"),
            "scenario_catalog": _relative(scenario_catalog),
            "scenario_catalog_sha256": catalog_sha256,
            "replica_telemetry_jsonl": [_relative(path) for path in telemetry_paths],
            "measured": True,
            "excluded_from_pid_k_regression": True,
            "observer_uses_true_fault_labels": False,
        },
    }
    if runtime_evidence is not None:
        row["provenance"]["fault_runtime_verification"] = {
            "verified": True,
            "replicas": runtime_evidence,
        }
    outcomes_path.parent.mkdir(parents=True, exist_ok=True)
    outcomes_path.write_text("".join(json.dumps(item, ensure_ascii=False) + "\n" for item in [*existing, row]), encoding="utf-8")
    summary = {"ok": True, "outcome_id": outcome_id, "outcomes_path": _relative(outcomes_path), "strict_receipt": receipt_reason}
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return summary


def register_nominal_outcome(**kwargs: Any) -> dict[str, Any]:
    """Compatibility wrapper for the original nominal-only CLI contract."""
    return register_outcome(**kwargs)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sweep-dir", required=True, type=Path)
    parser.add_argument("--scenario-catalog", type=Path, default=ROOT / "config" / "scenario_sets" / "tz_five_group_pilot40_v1" / "all.json")
    parser.add_argument("--outcomes", type=Path, default=ROOT / "datasets" / "tz_five_group_pilot40_v1" / "measured_outcomes.jsonl")
    parser.add_argument("--summary", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(register_outcome(sweep_dir=args.sweep_dir, scenario_catalog=args.scenario_catalog, outcomes_path=args.outcomes, summary_path=args.summary), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
