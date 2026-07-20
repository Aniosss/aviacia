"""Assemble leakage-safe PID labels from measured bounded-K sweep artifacts.

Planned scenarios are deliberately not labels.  A row is emitted only if the
selected candidate has strict TZ acceptance, a measured telemetry file, a
complete K vector from the immutable candidate manifest, and a matching
controller-config checksum.  The observer payload is recomputed from
telemetry; it never receives the scenario's fault truth.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.neural_pid_observer import estimate_telemetry_file
from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _path(value: str | Path, *, base: Path = ROOT) -> Path:
    path = Path(value)
    return path if path.is_absolute() else base / path


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path.resolve())


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _candidate_manifest(path: Path) -> dict[str, dict[str, Any]]:
    payload = _read_json(path)
    if not isinstance(payload, dict) or payload.get("selection_contract", {}).get("require_strict_tz") is not True:
        raise ValueError("candidate manifest must require strict TZ selection")
    candidates = payload.get("candidates")
    if not isinstance(candidates, list):
        raise ValueError("candidate manifest has no candidates")
    result: dict[str, dict[str, Any]] = {}
    for item in candidates:
        if not isinstance(item, dict):
            continue
        candidate_id = str(item.get("candidate_id") or "")
        gains = item.get("gain_vector")
        if candidate_id and isinstance(gains, dict):
            AdaptiveGainVector.from_mapping(gains)
            result[candidate_id] = item
    if not result:
        raise ValueError("candidate manifest has no valid complete K vectors")
    return result


def _scenario_catalog(path: Path | None) -> tuple[dict[str, dict[str, Any]], str | None]:
    """Load the immutable scenario source used to restore split/fault metadata.

    Candidate sweeps deserialize scenarios into the controller's compact runtime
    shape, which intentionally drops dataset-only fields such as split and
    category.  Labels therefore recover those fields only from this frozen
    catalog rather than guessing them from the scenario name.
    """

    if path is None:
        return {}, None
    payload = _read_json(path)
    if not isinstance(payload, list):
        raise ValueError(f"scenario catalog must be a JSON list: {path}")
    catalog: dict[str, dict[str, Any]] = {}
    for item in payload:
        if not isinstance(item, dict):
            continue
        name = str(item.get("name") or "")
        if not name:
            raise ValueError("scenario catalog item has no name")
        if name in catalog:
            raise ValueError(f"duplicate scenario catalog name: {name}")
        catalog[name] = item
    return catalog, _sha256(path)


def _best_candidate(row: dict[str, Any]) -> dict[str, Any] | None:
    selected = row.get("best_profile")
    for candidate in row.get("candidate_results", []):
        if isinstance(candidate, dict) and candidate.get("profile") == selected:
            return candidate
    return None


def _is_strict_accepted(row: dict[str, Any], candidate: dict[str, Any]) -> bool:
    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    return (
        row.get("usable_for_supervised_training") is True
        and row.get("best_quality_accepted") is True
        and quality.get("strict_tz_accepted") is True
        and quality.get("selection_accepted") is True
    )


def _reference_agreement_passed(candidate: dict[str, Any]) -> bool:
    """Require reference agreement for every available strict replica.

    A promoted ILS-led profile may only become a positive label when all of
    its strict replicas confirm that cockpit ILS deviation and the geometric
    reference agree.  This prevents a good threshold snapshot from masking a
    stale NAV/DataRef mapping.
    """

    replicas = candidate.get("replicas")
    sources = replicas if isinstance(replicas, list) and replicas else [candidate]
    reports = [
        item.get("reference_agreement")
        for item in sources
        if isinstance(item, dict) and isinstance(item.get("reference_agreement"), dict)
    ]
    return bool(reports) and all(report.get("diagnosis") == "reference_agreement_ok" for report in reports)


def _fault_runtime_evidence(
    sample_path: Path | None,
    expected_faults: list[str],
    fault_profile: dict[str, Any],
) -> tuple[bool, str | None, dict[str, Any] | None]:
    """Validate that a requested non-nominal fault was active at runtime.

    The bridge emits sampled ``fault_status`` replies during an episode.  This
    makes a label fail closed when the fault profile was only configured, or
    when a rollout-specific actuator never actually engaged.  A negative
    reverse ratio is the simulator's deployed-reverser convention.
    """

    if not expected_faults:
        return True, None, None
    if sample_path is None or not sample_path.exists():
        return False, "fault_runtime_evidence_missing", None
    try:
        raw_samples = _read_json(sample_path)
    except (OSError, json.JSONDecodeError):
        return False, "fault_runtime_evidence_unreadable", None
    if not isinstance(raw_samples, list):
        return False, "fault_runtime_evidence_invalid", None

    expected = set(expected_faults)
    active_reply: dict[str, Any] | None = None
    for sample in raw_samples:
        reply = sample.get("reply") if isinstance(sample, dict) else None
        if not isinstance(reply, dict) or reply.get("ok") is not True:
            continue
        enabled = reply.get("enabled")
        if isinstance(enabled, list) and expected.issubset({str(item) for item in enabled}):
            active_reply = reply
            break
    if active_reply is None:
        return False, "fault_not_observed_active", None

    runtime = active_reply.get("runtime") if isinstance(active_reply.get("runtime"), dict) else {}
    ratios = runtime.get("reverse_command_ratio")
    if not isinstance(ratios, list):
        ratios = []

    def reverse_active(index: int) -> bool:
        return index < len(ratios) and isinstance(ratios[index], (int, float)) and float(ratios[index]) < -1e-4

    throttle_pair = runtime.get("throttle_command_norm")
    if not isinstance(throttle_pair, list):
        throttle_pair = []

    def throttle_active(index: int) -> bool:
        return index < len(throttle_pair) and isinstance(throttle_pair[index], (int, float)) and float(throttle_pair[index]) > 1e-3

    if "nose_gear_jam" in expected:
        if runtime.get("nose_gear_override_active") is not True:
            return False, "nose_gear_override_not_active", active_reply
        if not isinstance(runtime.get("nose_gear_command_deg"), (int, float)):
            return False, "nose_gear_command_not_observed", active_reply
    if "reverse_left_fault" in expected and not reverse_active(0):
        return False, "left_reverse_not_deployed", active_reply
    if "reverse_right_fault" in expected and not reverse_active(1):
        return False, "right_reverse_not_deployed", active_reply
    if "reverse_fault" in expected and not (reverse_active(0) and reverse_active(1)):
        return False, "paired_reverse_not_deployed", active_reply
    if "engine_fail_left" in expected and not (
        len(throttle_pair) >= 2
        and isinstance(throttle_pair[0], (int, float))
        and abs(float(throttle_pair[0])) <= 1e-4
        and throttle_active(1)
    ):
        return False, "left_engine_failure_not_observed", active_reply
    if "engine_fail_right" in expected and not (
        len(throttle_pair) >= 2
        and isinstance(throttle_pair[1], (int, float))
        and abs(float(throttle_pair[1])) <= 1e-4
        and throttle_active(0)
    ):
        return False, "right_engine_failure_not_observed", active_reply
    if "gear_misconfig" in expected:
        if runtime.get("gear_down_command_blocked") is not True:
            return False, "gear_down_block_not_observed", active_reply
        if runtime.get("gear_handle_down") is not False:
            return False, "gear_handle_not_retracted", active_reply
        deploy_ratio = runtime.get("gear_deploy_ratio_max")
        if not isinstance(deploy_ratio, (int, float)) or float(deploy_ratio) > 0.1:
            return False, "gear_not_physically_retracted", active_reply
    if "stabilizer_jam" in expected:
        jammed_pitch = runtime.get("faulted_pitch_command_deg")
        expected_pitch = fault_profile.get("stabilizer_jam_position_deg")
        if not isinstance(jammed_pitch, (int, float)) or not isinstance(expected_pitch, (int, float)):
            return False, "stabilizer_jam_command_missing", active_reply
        if abs(float(jammed_pitch) - float(expected_pitch)) > 1e-3:
            return False, "stabilizer_jam_command_mismatch", active_reply
    if "stabilizer_bias" in expected and not isinstance(runtime.get("faulted_pitch_command_deg"), (int, float)):
        return False, "stabilizer_bias_command_missing", active_reply
    return True, None, active_reply


def build_labels(
    *,
    sweep_dirs: list[Path],
    candidate_manifest: Path,
    scenario_catalog: Path | None,
    out_jsonl: Path,
    summary_path: Path,
    label_namespace: str = "g006",
) -> dict[str, Any]:
    """Build positive training labels from one or more completed sweep roots."""

    candidate_by_id = _candidate_manifest(candidate_manifest)
    if not label_namespace or not label_namespace.replace("_", "").isalnum():
        raise ValueError("label_namespace must be a non-empty alphanumeric identifier")
    scenarios_by_name, catalog_sha256 = _scenario_catalog(scenario_catalog)
    rows: list[dict[str, Any]] = []
    rejected: list[dict[str, str]] = []
    seen_names: set[str] = set()
    for sweep_dir in sweep_dirs:
        profiles_path = sweep_dir / "profile_results.json"
        payload = _read_json(profiles_path)
        if not isinstance(payload, list):
            raise ValueError(f"profile results must be a list: {profiles_path}")
        for result in payload:
            if not isinstance(result, dict):
                continue
            scenario = result.get("scenario") if isinstance(result.get("scenario"), dict) else {}
            scenario_name = str(scenario.get("name") or "")
            candidate = _best_candidate(result)
            if not scenario_name or candidate is None:
                rejected.append({"scenario": scenario_name or "<missing>", "reason": "missing_selected_candidate"})
                continue
            if scenario_name in seen_names:
                raise ValueError(f"duplicate measured scenario label: {scenario_name}")
            source_scenario = scenarios_by_name.get(scenario_name, scenario)
            if scenarios_by_name and scenario_name not in scenarios_by_name:
                rejected.append({"scenario": scenario_name, "reason": "scenario_missing_from_catalog"})
                continue
            if source_scenario.get("random_seed") != scenario.get("random_seed"):
                rejected.append({"scenario": scenario_name, "reason": "scenario_seed_mismatch"})
                continue
            if not source_scenario.get("dataset_split"):
                rejected.append({"scenario": scenario_name, "reason": "scenario_split_missing"})
                continue
            if source_scenario.get("supervision_role") == "shield_safety_only":
                rejected.append({"scenario": scenario_name, "reason": "safety_outcome_not_pid_label"})
                continue
            expected_faults = source_scenario.get("faults", {}).get("enabled", [])
            if not isinstance(expected_faults, list) or not all(isinstance(item, str) for item in expected_faults):
                rejected.append({"scenario": scenario_name, "reason": "scenario_fault_contract_invalid"})
                continue
            if not _is_strict_accepted(result, candidate):
                rejected.append({"scenario": scenario_name, "reason": "strict_tz_or_replica_gate_failed"})
                continue
            candidate_id = str(candidate.get("profile") or "")
            definition = candidate_by_id.get(candidate_id)
            if definition is None:
                rejected.append({"scenario": scenario_name, "reason": "candidate_not_in_k_manifest"})
                continue
            if definition.get("requires_reference_agreement") is True and not _reference_agreement_passed(candidate):
                rejected.append({"scenario": scenario_name, "reason": "reference_agreement_gate_failed"})
                continue
            config_path = _path(str(candidate.get("config") or ""))
            telemetry_path = _path(str(candidate.get("telemetry_jsonl") or ""))
            expected_sha = definition.get("config_sha256")
            if not config_path.exists() or not telemetry_path.exists():
                rejected.append({"scenario": scenario_name, "reason": "missing_measured_artifact"})
                continue
            sample_value = candidate.get("fault_runtime_status_samples_path")
            sample_path = _path(sample_value) if isinstance(sample_value, str) and sample_value else None
            fault_verified, fault_reason, fault_status = _fault_runtime_evidence(
                sample_path,
                expected_faults,
                source_scenario.get("faults", {}),
            )
            if not fault_verified:
                rejected.append({"scenario": scenario_name, "reason": str(fault_reason)})
                continue
            actual_sha = _sha256(config_path)
            if expected_sha != actual_sha:
                rejected.append({"scenario": scenario_name, "reason": "controller_config_checksum_mismatch"})
                continue
            observer = estimate_telemetry_file(telemetry_path)
            if observer.get("quality_flags", {}).get("has_enough_samples") is not True:
                rejected.append({"scenario": scenario_name, "reason": "observer_insufficient_telemetry"})
                continue
            quality = candidate["quality"]
            metrics = {
                "selection_score": candidate.get("score", {}).get("score"),
                "objective": candidate.get("neural_pid_objective"),
                "quality": quality,
                "replica_summary": candidate.get("replica_summary"),
            }
            rows.append(
                {
                    "schema_version": 1,
                    "label_id": f"{label_namespace}::{scenario_name}",
                    "scenario_name": scenario_name,
                    "random_seed": source_scenario.get("random_seed"),
                    "dataset_split": source_scenario.get("dataset_split"),
                    "fault_groups": expected_faults,
                    "conditions": source_scenario,
                    "observer_estimates": observer,
                    "best_gain_vector": definition["gain_vector"],
                    "best_candidate_id": candidate_id,
                    "metrics": metrics,
                    "acceptance": {"strict_tz_accepted": True, "quality": quality},
                    "controller_config": _relative(config_path),
                    "controller_config_sha256": actual_sha,
                    # A shared operational envelope may change round-out law
                    # without changing the bounded PID-K vector.  Preserve the
                    # actual config hash above, while grouping the label by its
                    # immutable PID family for compact-library promotion.
                    "source_config_sha256": str(definition.get("source_config_sha256") or actual_sha).lower(),
                    "provenance": {
                        "sweep_dir": _relative(sweep_dir),
                        "profile_results": _relative(profiles_path),
                        "telemetry_jsonl": _relative(telemetry_path),
                        "candidate_manifest": _relative(candidate_manifest),
                        "pid_family_config_sha256": str(definition.get("source_config_sha256") or actual_sha).lower(),
                        "scenario_catalog": _relative(scenario_catalog) if scenario_catalog else None,
                        "scenario_catalog_sha256": catalog_sha256,
                        "fault_runtime_status_samples": _relative(sample_path) if sample_path else None,
                        "fault_runtime_verification": {
                            "expected_faults": expected_faults,
                            "verified": True,
                            "runtime": None if fault_status is None else fault_status.get("runtime"),
                        },
                        "measured": True,
                        "observer_uses_true_fault_labels": False,
                    },
                }
            )
            seen_names.add(scenario_name)

    out_jsonl.parent.mkdir(parents=True, exist_ok=True)
    with out_jsonl.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")
    summary = {
        "schema_version": 1,
        "measured_label_count": len(rows),
        "rejected_count": len(rejected),
        "rejected": rejected,
        "candidate_manifest": _relative(candidate_manifest),
        "scenario_catalog": _relative(scenario_catalog) if scenario_catalog else None,
        "sweep_dirs": [_relative(item) for item in sweep_dirs],
        "labels": _relative(out_jsonl),
        "label_namespace": label_namespace,
        "positive_label_contract": {
            "strict_tz_accepted": True,
            "measured_telemetry_required": True,
            "complete_gain_vector_required": True,
            "config_checksum_required": True,
            "non_nominal_fault_runtime_evidence_required": True,
            "observer_uses_true_fault_labels": False,
        },
    }
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Build positive PID labels from strict-TZ measured candidate sweeps.")
    parser.add_argument("--sweep-dir", action="append", required=True)
    parser.add_argument("--candidate-manifest", required=True)
    parser.add_argument("--scenario-catalog", help="Immutable generated all.json used to restore split and fault metadata.")
    parser.add_argument("--out-jsonl", required=True)
    parser.add_argument("--summary", required=True)
    parser.add_argument("--label-namespace", default="g006")
    args = parser.parse_args()
    print(
        json.dumps(
            build_labels(
                sweep_dirs=[_path(value) for value in args.sweep_dir],
                candidate_manifest=_path(args.candidate_manifest),
                scenario_catalog=_path(args.scenario_catalog) if args.scenario_catalog else None,
                out_jsonl=_path(args.out_jsonl),
                summary_path=_path(args.summary),
                label_namespace=args.label_namespace,
            ),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
