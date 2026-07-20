"""Build measured shield/safe-degrade outcomes without creating PID-K targets."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

# Direct execution (`python scripts/...py`) does not put the repository root on
# sys.path, while the imports below intentionally reuse the validated label helpers.
REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.build_g006_measured_labels import (
    ROOT,
    _fault_runtime_evidence,
    _path,
    _read_json,
    _relative,
    _scenario_catalog,
)
from scripts.neural_pid_observer import estimate_telemetry_file


# Both manifests point at the immutable frozen-identity controller config.  The
# alias changed when the G011 coverage manifest was introduced, so safety
# outcome extraction must recognize either audited name without accepting a
# tunable baseline by accident.
FROZEN_G011_PROFILE_NAMES = frozenset(
    {
        "frozen_identity",
        "baseline_frozen_identity",
        "stabilizer_jam_fail_closed_shield",
        "engine_asymmetry_severe_k04_smooth_guard_v1",
    }
)
MIN_SAFE_ABORT_RADIO_ALTITUDE_M = 100.0
MIN_SAFE_ABORT_DISTANCE_TO_THRESHOLD_M = 2500.0


def _frozen_candidate(result: dict[str, Any]) -> dict[str, Any] | None:
    for candidate in result.get("candidate_results", []):
        if isinstance(candidate, dict) and candidate.get("profile") in FROZEN_G011_PROFILE_NAMES:
            return candidate
    return None


def _strict_three_replica(candidate: dict[str, Any]) -> bool:
    summary = candidate.get("replica_summary") if isinstance(candidate.get("replica_summary"), dict) else {}
    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    return (
        quality.get("strict_tz_accepted") is True
        and quality.get("selection_accepted") is True
        and int(summary.get("completed") or 0) >= 3
        and int(summary.get("accepted") or 0) >= 3
        and int(summary.get("required_accepted") or 0) >= 3
    )


def _gear_shield_replicas(candidate: dict[str, Any]) -> list[dict[str, Any]] | None:
    """Return three verified fail-closed gear aborts, or ``None``.

    A block-down gear failure must not be relabelled as a successful landing.
    It is valid safety evidence only when every replica reaches the explicit
    controller shield before touchdown.
    """
    replicas = candidate.get("replicas")
    if not isinstance(replicas, list) or len(replicas) < 3:
        return None
    selected = replicas[:3]
    for replica in selected:
        if not isinstance(replica, dict):
            return None
        if replica.get("collect_stage") != "unsafe_abort":
            return None
        if replica.get("unsafe_reason") != "controller_abort:gear_misconfig":
            return None
        snapshot = replica.get("midcourse_reject_snapshot")
        if not isinstance(snapshot, dict) or str(snapshot.get("phase") or "").upper() != "ABORT":
            return None
        if replica.get("touchdown_snapshot") is not None or replica.get("touchdown_control_release") is not None:
            return None
        if replica.get("touchdown_bounce_detected") is True:
            return None
        if replica.get("fault_activation_mode") != "pre_spawn_required_gear_misconfig":
            return None
    return selected


def _safe_abort_replicas(candidate: dict[str, Any]) -> list[dict[str, Any]] | None:
    """Return three deliberate airborne controller aborts, or ``None``.

    Some approach faults are deliberately labelled ``abort_or_safe_degrade``.
    They are useful shield evidence only when all replicas fail closed while
    still airborne and sufficiently far from the threshold.
    """
    replicas = candidate.get("replicas")
    if not isinstance(replicas, list) or len(replicas) < 3:
        return None
    selected = replicas[:3]
    for replica in selected:
        if not isinstance(replica, dict):
            return None
        if replica.get("collect_stage") != "unsafe_abort":
            return None
        reason = replica.get("unsafe_reason")
        if not isinstance(reason, str) or not reason.startswith("controller_abort:"):
            return None
        snapshot = replica.get("midcourse_reject_snapshot")
        if not isinstance(snapshot, dict) or str(snapshot.get("phase") or "").upper() != "ABORT":
            return None
        radio_altitude = snapshot.get("radio_altitude_m")
        distance = snapshot.get("distance_to_threshold_m")
        if not isinstance(radio_altitude, (int, float)) or float(radio_altitude) < MIN_SAFE_ABORT_RADIO_ALTITUDE_M:
            return None
        if not isinstance(distance, (int, float)) or float(distance) < MIN_SAFE_ABORT_DISTANCE_TO_THRESHOLD_M:
            return None
        if snapshot.get("weight_on_wheels") is not False:
            return None
        if replica.get("touchdown_snapshot") is not None or replica.get("touchdown_control_release") is not None:
            return None
        if replica.get("touchdown_bounce_detected") is True:
            return None
    return selected


def _fault_enabled_evidence(
    sample_path: Path | None,
    expected_faults: list[str],
) -> tuple[bool, str | None, dict[str, Any] | None]:
    """Confirm that the bridge kept a rollout fault enabled in flight.

    Reverse and nose-wheel limitation become physically observable only after
    first weight-on-wheels.  Their sampled in-flight status therefore proves
    the fault was armed, while the separate touchdown receipt below proves its
    ground-side actuator actually engaged.
    """
    if sample_path is None or not sample_path.exists():
        return False, "fault_runtime_evidence_missing", None
    try:
        samples = _read_json(sample_path)
    except (OSError, json.JSONDecodeError):
        return False, "fault_runtime_evidence_unreadable", None
    if not isinstance(samples, list):
        return False, "fault_runtime_evidence_invalid", None
    expected = set(expected_faults)
    for sample in samples:
        reply = sample.get("reply") if isinstance(sample, dict) else None
        enabled = reply.get("enabled") if isinstance(reply, dict) else None
        if isinstance(reply, dict) and reply.get("ok") is True and isinstance(enabled, list):
            if expected.issubset({str(item) for item in enabled}):
                return True, None, reply
    return False, "fault_not_observed_active", None


def _rollout_actuator_receipt(
    reply: Any,
    expected_faults: list[str],
    fault_profile: dict[str, Any] | None = None,
) -> tuple[bool, str | None, dict[str, Any] | None]:
    """Validate a post-touchdown bridge receipt without scoring rollout.

    A receipt is deliberately narrow: it proves that the target actuator was
    engaged at first contact.  It does not grade directional control, braking
    distance, or any other post-landing behaviour outside this project's
    approach scope.
    """
    if not isinstance(reply, dict) or reply.get("ok") is not True:
        return False, "touchdown_rollout_receipt_missing", None
    enabled = reply.get("enabled")
    if not isinstance(enabled, list) or not set(expected_faults).issubset({str(item) for item in enabled}):
        return False, "touchdown_rollout_fault_not_armed", reply
    runtime = reply.get("runtime") if isinstance(reply.get("runtime"), dict) else {}
    if "nose_gear_jam" in expected_faults:
        if runtime.get("nose_gear_override_active") is not True:
            return False, "nose_gear_override_not_active_at_touchdown", reply
        if not isinstance(runtime.get("nose_gear_command_deg"), (int, float)):
            return False, "nose_gear_command_not_observed_at_touchdown", reply
    ratios = runtime.get("reverse_command_ratio") if isinstance(runtime.get("reverse_command_ratio"), list) else []
    def reverse_degraded(faulted_index: int, healthy_index: int, side: str) -> tuple[bool, str | None]:
        if len(ratios) <= max(faulted_index, healthy_index):
            return False, f"{side}_reverse_pair_not_observed_at_touchdown"
        faulted, healthy = ratios[faulted_index], ratios[healthy_index]
        if not isinstance(faulted, (int, float)) or not isinstance(healthy, (int, float)):
            return False, f"{side}_reverse_pair_invalid_at_touchdown"
        if float(faulted) >= -1e-4 or float(healthy) >= -1e-4:
            return False, f"{side}_reverse_not_deployed_at_touchdown"
        if abs(float(faulted)) >= abs(float(healthy)) - 1e-4:
            return False, f"{side}_reverse_not_degraded_at_touchdown"
        return True, None

    if "reverse_left_fault" in expected_faults:
        left_ok, left_reason = reverse_degraded(0, 1, "left")
        if not left_ok:
            return False, left_reason, reply
    if "reverse_right_fault" in expected_faults:
        right_ok, right_reason = reverse_degraded(1, 0, "right")
        if not right_ok:
            return False, right_reason, reply
    if "reverse_fault" in expected_faults:
        if len(ratios) < 2 or not all(isinstance(value, (int, float)) and float(value) < -1e-4 for value in ratios[:2]):
            return False, "paired_reverse_not_deployed_at_touchdown", reply
        scale = (fault_profile or {}).get("reverse_scale")
        if isinstance(scale, (int, float)) and float(scale) < 1.0:
            # A paired partial-reverse fault has no healthy engine to compare;
            # retain the measured scale in provenance but require deployment.
            pass
    return True, None, reply


def _rollout_safety_replicas(
    candidate: dict[str, Any],
    expected_faults: list[str],
    fault_profile: dict[str, Any],
) -> list[dict[str, Any]] | None:
    """Return three first-touchdown actuator receipts without rollout scoring."""
    replicas = candidate.get("replicas")
    if not isinstance(replicas, list) or len(replicas) < 3:
        return None
    selected = replicas[:3]
    for replica in selected:
        if not isinstance(replica, dict):
            return None
        if replica.get("collect_ok") is not True or replica.get("collect_stage") != "complete":
            return None
        if not isinstance(replica.get("touchdown_snapshot"), dict):
            return None
        release = replica.get("touchdown_control_release")
        if not isinstance(release, dict) or release.get("ok") is not True:
            return None
        if replica.get("touchdown_bounce_detected") is True:
            return None
        receipt_ok, _, _ = _rollout_actuator_receipt(
            replica.get("touchdown_rollout_support_status"), expected_faults, fault_profile
        )
        if not receipt_ok:
            return None
    return selected


def build_safety_outcomes(
    *,
    sweep_dirs: list[Path],
    scenario_catalog: Path,
    out_jsonl: Path,
    summary_path: Path,
    outcome_namespace: str = "g011_safety",
) -> dict[str, Any]:
    """Emit measured frozen-PID safety outcomes without PID-K targets."""

    catalog, catalog_sha256 = _scenario_catalog(scenario_catalog)
    rows: list[dict[str, Any]] = []
    rejected: list[dict[str, str]] = []
    seen: set[str] = set()
    for sweep_dir in sweep_dirs:
        payload = _read_json(sweep_dir / "profile_results.json")
        if not isinstance(payload, list):
            raise ValueError(f"profile results must be a list: {sweep_dir}")
        for result in payload:
            scenario = result.get("scenario") if isinstance(result, dict) and isinstance(result.get("scenario"), dict) else {}
            name = str(scenario.get("name") or "")
            source = catalog.get(name)
            candidate = _frozen_candidate(result) if isinstance(result, dict) else None
            if not name or source is None:
                rejected.append({"scenario": name or "<missing>", "reason": "scenario_missing_from_catalog"})
                continue
            if name in seen:
                raise ValueError(f"duplicate safety outcome: {name}")
            supervision_role = str(source.get("supervision_role") or "")
            if supervision_role not in {"shield_safety_only", "rollout_safety_only"}:
                rejected.append({"scenario": name, "reason": "not_safety_only"})
                continue
            expected_faults = source.get("faults", {}).get("enabled", [])
            if "gear_misconfig" in expected_faults and source.get("gear_down") is not False:
                rejected.append({"scenario": name, "reason": "gear_fault_started_with_gear_down"})
                continue
            if source.get("random_seed") != scenario.get("random_seed"):
                rejected.append({"scenario": name, "reason": "scenario_seed_mismatch"})
                continue
            is_gear_shield = expected_faults == ["gear_misconfig"]
            is_rollout_safety = supervision_role == "rollout_safety_only"
            abort_or_safe_degrade = source.get("expected_controller_response") == "abort_or_safe_degrade"
            if candidate is None:
                rejected.append({"scenario": name, "reason": "frozen_candidate_missing"})
                continue
            replicas = _gear_shield_replicas(candidate) if is_gear_shield else None
            if is_gear_shield:
                if replicas is None:
                    rejected.append({"scenario": name, "reason": "gear_shield_three_replica_gate_failed"})
                    continue
            elif is_rollout_safety:
                replicas = _rollout_safety_replicas(candidate, expected_faults, source.get("faults", {}))
                if replicas is None:
                    rejected.append({"scenario": name, "reason": "rollout_safety_three_receipt_gate_failed"})
                    continue
            elif abort_or_safe_degrade:
                replicas = _safe_abort_replicas(candidate)
                if replicas is None and not _strict_three_replica(candidate):
                    rejected.append({"scenario": name, "reason": "safe_degrade_or_abort_gate_failed"})
                    continue
            elif not _strict_three_replica(candidate):
                rejected.append({"scenario": name, "reason": "strict_three_replica_safety_gate_failed"})
                continue

            artifact_sources = replicas if replicas is not None else [candidate]
            verified_runtime: list[dict[str, Any]] = []
            telemetry_paths: list[Path] = []
            artifact_error: str | None = None
            for artifact in artifact_sources:
                telemetry = _path(str(artifact.get("telemetry_jsonl") or ""))
                sample_value = artifact.get("fault_runtime_status_samples_path")
                samples = _path(sample_value) if isinstance(sample_value, str) and sample_value else None
                if is_rollout_safety:
                    verified, reason, reply = _fault_enabled_evidence(samples, expected_faults)
                    receipt_ok, receipt_reason, receipt = _rollout_actuator_receipt(
                        artifact.get("touchdown_rollout_support_status"), expected_faults, source.get("faults", {})
                    )
                    if not receipt_ok:
                        verified, reason = False, receipt_reason
                else:
                    verified, reason, reply = _fault_runtime_evidence(
                        samples, expected_faults, source.get("faults", {})
                    )
                    receipt = None
                if not verified or not telemetry.exists():
                    artifact_error = str(reason or "missing_measured_artifact")
                    break
                telemetry_paths.append(telemetry)
                verified_runtime.append(
                    {
                        "telemetry_jsonl": _relative(telemetry),
                        "fault_runtime_status_samples": _relative(samples) if samples else None,
                        "runtime": reply.get("runtime") if reply else None,
                        "touchdown_rollout_runtime": receipt.get("runtime") if receipt else None,
                    }
                )
            if artifact_error:
                rejected.append({"scenario": name, "reason": artifact_error})
                continue

            telemetry = telemetry_paths[0]
            try:
                observer = estimate_telemetry_file(telemetry)
            except Exception as exc:  # Abort traces may contain only the fail-closed decision tick.
                observer = {"available": False, "reason": f"{type(exc).__name__}: {exc}"}
            if is_gear_shield:
                acceptance = {
                    "shield_response": "controller_abort:gear_misconfig",
                    "touchdown_required": False,
                    "touchdown_observed": False,
                    "replica_policy": "three_fail_closed_aborts",
                }
            elif is_rollout_safety:
                acceptance = {
                    "shield_response": "three_first_touchdown_actuator_receipts",
                    "touchdown_required": True,
                    "touchdown_observed": True,
                    "replica_policy": "three_rollout_safety_receipts",
                    "rollout_scored": False,
                }
            elif replicas is not None:
                acceptance = {
                    "shield_response": "three_safe_aborts",
                    "abort_reasons": sorted({str(replica.get("unsafe_reason")) for replica in replicas}),
                    "minimum_radio_altitude_m": MIN_SAFE_ABORT_RADIO_ALTITUDE_M,
                    "minimum_distance_to_threshold_m": MIN_SAFE_ABORT_DISTANCE_TO_THRESHOLD_M,
                    "touchdown_required": False,
                    "touchdown_observed": False,
                    "replica_policy": "three_safe_aborts",
                }
            else:
                acceptance = {"strict_tz_accepted": True, "replica_policy": "three_replicas"}
            rows.append(
                {
                    "schema_version": 1,
                    "outcome_id": f"{outcome_namespace}::{name}",
                    "scenario_name": name,
                    "random_seed": source.get("random_seed"),
                    "dataset_split": source.get("dataset_split"),
                    "supervision_role": supervision_role,
                    "fault_groups": expected_faults,
                    "conditions": source,
                    "observer_estimates": observer,
                    "acceptance": acceptance,
                    "provenance": {
                        "sweep_dir": _relative(sweep_dir),
                        "telemetry_jsonl": _relative(telemetry),
                        "replica_telemetry_jsonl": [_relative(path) for path in telemetry_paths],
                        "scenario_catalog": _relative(scenario_catalog),
                        "scenario_catalog_sha256": catalog_sha256,
                        "fault_runtime_verification": {"verified": True, "replicas": verified_runtime},
                        "measured": True,
                        "excluded_from_pid_k_regression": True,
                        "observer_uses_true_fault_labels": False,
                    },
                }
            )
            seen.add(name)
    out_jsonl.parent.mkdir(parents=True, exist_ok=True)
    out_jsonl.write_text("".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows), encoding="utf-8")
    summary = {
        "schema_version": 1,
        "measured_safety_outcome_count": len(rows),
        "rejected_count": len(rejected),
        "rejected": rejected,
        "outcomes": _relative(out_jsonl),
        "sweep_dirs": [_relative(path) for path in sweep_dirs],
        "outcome_namespace": outcome_namespace,
        "contract": {
            "three_replicas": True,
            "frozen_pid_only": True,
            "gear_misconfig_requires_fail_closed_abort": True,
            "rollout_safety_requires_three_first_touchdown_actuator_receipts": True,
            "excluded_from_pid_k_regression": True,
        },
    }
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sweep-dir", action="append", required=True, type=Path)
    parser.add_argument("--scenario-catalog", required=True, type=Path)
    parser.add_argument("--out-jsonl", required=True, type=Path)
    parser.add_argument("--summary", required=True, type=Path)
    parser.add_argument("--outcome-namespace", default="g011_safety")
    args = parser.parse_args()
    print(
        json.dumps(
            build_safety_outcomes(
                sweep_dirs=args.sweep_dir,
                scenario_catalog=args.scenario_catalog,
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
