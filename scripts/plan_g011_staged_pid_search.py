"""Validate and materialize the bounded three-group PID-K search plan.

The live search engine already lives in ``run_strict_pid_candidate_sweep.py``.
This module is intentionally only a planner and contract guard: it creates
one exact strict-run command per development state, prevents Pilot40 leakage,
and makes the required shared-profile/replica policy explicit before X-Plane
is touched.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.collect_xppython_scenarios import load_scenarios
from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS


DEFAULT_CONTRACT = ROOT / "config" / "pid_search" / "g011_three_group_staged_search_v1.json"
EXPECTED_SCOPE = ("gear", "stabilizer", "engine", "nose_gear", "reverse")
PID_GROUPS = {"stabilizer", "engine"}
SHIELD_ONLY_GROUPS = {"gear"}
ROLLOUT_SAFETY_ONLY_GROUPS = {"nose_gear", "reverse"}


def _read_object(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"JSON object required: {path}")
    return payload


def _resolve(value: str | Path) -> Path:
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        return str(path.resolve())


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _candidate_groups(manifest: dict[str, Any]) -> dict[str, set[str]]:
    profiles = manifest.get("profiles")
    _require(isinstance(profiles, list) and profiles, "candidate manifest needs profiles")
    candidates: dict[str, set[str]] = {}
    for profile in profiles:
        _require(isinstance(profile, dict), "candidate profile must be an object")
        name = profile.get("name")
        _require(isinstance(name, str) and name, "candidate profile needs a name")
        _require(profile.get("diagnostic_only") is True, f"candidate {name} must remain diagnostic-only")
        _require(profile.get("requires_reference_agreement") is True, f"candidate {name} must require reference agreement")
        groups = profile.get("fault_groups")
        _require(isinstance(groups, list) and groups, f"candidate {name} needs fault_groups")
        normalized_groups = {str(group) for group in groups}
        _require(normalized_groups <= PID_GROUPS, f"candidate {name} has a non-PID fault group")
        _require(name not in candidates, "candidate names must be unique")
        candidates[name] = normalized_groups
    _require("frozen_identity" in candidates, "candidate manifest needs frozen_identity")
    return candidates


def _command_for_state(
    *,
    contract_path: Path,
    contract: dict[str, Any],
    stage: dict[str, Any],
    scenario_name: str,
    candidate_name: str,
    output_root: Path,
) -> list[str]:
    runner = contract["runner"]
    command = [
        sys.executable,
        "-B",
        str(_resolve(runner["strict_runner"])),
        "--out-dir",
        str(output_root / stage["name"] / scenario_name / candidate_name),
        "--controller-config",
        str(_resolve(runner["controller_config"])),
        "--runtime-profile",
        str(_resolve(runner["runtime_profile"])),
        "--allow-runtime-reload",
        "--",
        "--scenarios",
        str(_resolve(stage["scenario_file"])),
        "--profiles",
        str(_resolve(contract["candidate_manifest"])),
        "--only-profile",
        candidate_name,
        "--disable-large-offset-profile-routing",
        "--base-profile",
        "frozen_identity",
        "--only-scenario-name",
        scenario_name,
        "--selection-policy",
        str(runner["selection_policy"]),
        "--require-strict-tz",
        "--reference-policy",
        str(_resolve(contract["reference_policy"])),
        "--replicates",
        "1",
        "--screening-replicates",
        "1",
        "--min-accepted-replicas",
        "1",
        "--max-seconds",
        str(runner["max_seconds"]),
        "--development-sim-speed",
        str(runner["simulation_speed"]),
        "--stop-after-threshold-s",
        str(runner["stop_after_threshold_s"]),
        "--stop-after-wow-s",
        str(runner["stop_after_wow_s"]),
        "--min-stop-after-spawn-s",
        str(runner["min_stop_after_spawn_s"]),
        # A planning dry-run may already have materialized ``sweep`` under the
        # transaction root. Keep real telemetry and its admission evidence in
        # a separate directory so a stale dry-run result can never be read as
        # a live screen outcome.
        "--out-dir",
        str(output_root / stage["name"] / scenario_name / candidate_name / "live_sweep"),
    ]
    if runner.get("defer_fault_profile_until_post_spawn") is True:
        command.append("--defer-fault-profile-until-post-spawn")
    early_reject = runner.get("screening_early_reject")
    if isinstance(early_reject, dict):
        command.extend(
            [
                "--early-reject-after-s", str(early_reject["after_s"]),
                "--early-reject-min-distance-m", str(early_reject["min_distance_m"]),
                "--early-reject-max-abs-hdef", str(early_reject["max_abs_hdef_dots"]),
                "--early-reject-max-abs-gerr-m", str(early_reject["max_abs_gerr_m"]),
                "--early-reject-min-ias-mps", str(early_reject["min_ias_mps"]),
                "--early-reject-max-ias-mps", str(early_reject["max_ias_mps"]),
                "--early-reject-max-abs-vs-mps", str(early_reject["max_abs_vs_mps"]),
            ]
        )
    return command


def build_plan(contract_path: Path, *, output_root: Path) -> dict[str, Any]:
    """Validate the search boundary and return executable one-candidate screen jobs.

    A strict transaction can apply one bridge-runtime variant at a time.  The
    planner therefore cannot put a list of ``--only-profile`` values into one
    command: some candidates alter plugin runtime and the strict runner rejects
    such a transaction before X-Plane is contacted.  Every screening job is a
    fresh one-replica, one-candidate episode.  A later aggregation selects a
    common state-pack winner before creating its fresh three-replica validation.
    """

    contract_path = contract_path.resolve()
    contract = _read_object(contract_path)
    scope = contract.get("scope")
    _require(isinstance(scope, dict), "search contract needs scope")
    _require(tuple(scope.get("fault_groups") or ()) == EXPECTED_SCOPE, "active scope must be gear/stabilizer/engine/nose_gear/reverse")
    _require(set(scope.get("pid_candidate_groups") or ()) == PID_GROUPS, "only engine/stabilizer may tune K")
    _require(set(scope.get("shield_only_groups") or ()) == SHIELD_ONLY_GROUPS, "gear must remain shield-only")
    _require(
        set(scope.get("rollout_safety_only_groups") or ()) == ROLLOUT_SAFETY_ONLY_GROUPS,
        "nose_gear and reverse must remain rollout-safety-only",
    )

    boundary = contract.get("control_boundary")
    _require(isinstance(boundary, dict), "search contract needs control boundary")
    _require(boundary.get("live_controller") == "classical_cascaded_pid", "classical PID must remain live controller")
    _require(boundary.get("live_switching_allowed") is False, "live gain switching is forbidden")

    candidate_manifest_path = _resolve(str(contract.get("candidate_manifest") or ""))
    candidate_manifest = _read_object(candidate_manifest_path)
    candidate_groups = _candidate_groups(candidate_manifest)
    candidate_names = list(candidate_groups)
    selection = candidate_manifest.get("selection_contract")
    _require(isinstance(selection, dict), "candidate manifest needs selection contract")
    _require(selection.get("requires_strict_tz") is True, "candidate manifest must require strict TZ")
    _require(selection.get("requires_reference_agreement") is True, "candidate manifest must require reference agreement")
    _require(selection.get("pilot40_test_allowed") is False, "candidate manifest must forbid Pilot40 test search")

    expected_keys = [spec.key for spec in ADAPTIVE_GAIN_SPECS]
    _require(candidate_manifest.get("target_vector") == expected_keys, "candidate manifest must expose the complete bounded K vector")

    reference_policy = _resolve(str(contract.get("reference_policy") or ""))
    _require(reference_policy.is_file(), "reference policy does not exist")
    runner = contract.get("runner")
    _require(isinstance(runner, dict), "search contract needs runner")
    _require(runner.get("allow_xppython_script_reload") is True, "staged search must explicitly allow XPPython script reload")
    _require(runner.get("xplane_reboot_allowed") is False, "X-Plane reboot must remain forbidden")
    _require(int(runner.get("simulation_speed") or 0) == 1, "staged search must run at real-time simulation speed")
    _require(
        runner.get("defer_fault_profile_until_post_spawn") is True,
        "staged search must defer fault injection until after spawn",
    )
    for key in ("strict_runner", "controller_config", "runtime_profile"):
        _require(_resolve(str(runner.get(key) or "")).is_file(), f"runner asset missing: {key}")
    early_reject = runner.get("screening_early_reject")
    _require(isinstance(early_reject, dict), "staged search needs a screening early-reject policy")
    for key in ("after_s", "min_distance_m", "max_abs_hdef_dots", "max_abs_gerr_m", "min_ias_mps", "max_ias_mps", "max_abs_vs_mps"):
        value = early_reject.get(key)
        _require(isinstance(value, (int, float)) and not isinstance(value, bool) and float(value) > 0.0, f"invalid screening early-reject value: {key}")
    _require(float(early_reject["min_ias_mps"]) < float(early_reject["max_ias_mps"]), "screening early-reject IAS bounds are invalid")

    stages = contract.get("stages")
    _require(isinstance(stages, list) and stages, "search contract needs at least one stage")
    jobs: list[dict[str, Any]] = []
    for stage in stages:
        _require(isinstance(stage, dict), "stage must be an object")
        stage_name = stage.get("name")
        group = stage.get("fault_group")
        _require(isinstance(stage_name, str) and stage_name, "stage needs name")
        _require(group in PID_GROUPS, f"stage {stage_name} has non-PID group: {group}")
        _require(stage.get("pilot40_role") == "not_used_for_search", f"stage {stage_name} must exclude Pilot40")
        _require(stage.get("shared_profile_required") is True, f"stage {stage_name} must require a shared profile")
        stage_candidates = stage.get("candidate_profiles")
        _require(isinstance(stage_candidates, list) and stage_candidates, f"stage {stage_name} needs candidate_profiles")
        _require(len(stage_candidates) == len(set(stage_candidates)), f"stage {stage_name} candidate profiles must be unique")
        _require("frozen_identity" in stage_candidates, f"stage {stage_name} needs frozen_identity")
        unknown_candidates = sorted(set(stage_candidates) - set(candidate_groups))
        _require(not unknown_candidates, f"stage {stage_name} has unknown candidate profiles: {', '.join(unknown_candidates)}")
        wrong_group = sorted(
            name for name in stage_candidates if group not in candidate_groups[name]
        )
        _require(
            not wrong_group,
            f"stage {stage_name} uses candidate(s) outside {group}: {', '.join(wrong_group)}",
        )
        screening = int(stage.get("screening_replicas") or 0)
        replicas = int(stage.get("validation_replicas") or 0)
        required = int(stage.get("required_accepted_replicas") or 0)
        _require(screening == 1 and replicas == 3 and required == 3, f"stage {stage_name} must be 1x screen then 3x strict validation")

        scenario_file = _resolve(str(stage.get("scenario_file") or ""))
        _require(scenario_file.is_file(), f"stage {stage_name} scenario file missing")
        catalog = load_scenarios(scenario_file)
        expected_names = stage.get("expected_scenarios")
        _require(isinstance(expected_names, list) and expected_names, f"stage {stage_name} needs expected scenarios")
        by_name = {str(row.get("name")): row for row in catalog}
        _require(len(by_name) == len(catalog), f"stage {stage_name} scenario names must be unique")
        _require(set(expected_names) == set(by_name), f"stage {stage_name} scenario list drifted from its contract")
        for scenario_name in expected_names:
            scenario = by_name[scenario_name]
            _require(scenario.get("dataset_split") == "train", f"stage {stage_name} contains non-train scenario {scenario_name}")
            _require(scenario.get("fault_category") in {group, f"{group}_bias"}, f"stage {stage_name} has wrong fault category for {scenario_name}")
            _require(scenario.get("supervision_role") == "pid_correction", f"stage {stage_name} has non-PID scenario {scenario_name}")
            for candidate_name in stage_candidates:
                jobs.append(
                    {
                        "phase": "screening",
                        "stage": stage_name,
                        "fault_group": group,
                        "scenario_name": scenario_name,
                        "random_seed": scenario.get("random_seed"),
                        "candidate_profile": candidate_name,
                        "candidate_profiles": [candidate_name],
                        "candidate_count": 1,
                        "expected_profile_results": _relative(
                            output_root / stage_name / scenario_name / candidate_name / "live_sweep" / "profile_results.json"
                        ),
                        "command": _command_for_state(
                            contract_path=contract_path,
                            contract=contract,
                            stage=stage,
                            scenario_name=scenario_name,
                            candidate_name=candidate_name,
                            output_root=output_root,
                        ),
                    }
                )

    return {
        "schema_version": 2,
        "kind": "g103_five_group_staged_pid_search_plan",
        "contract": _relative(contract_path),
        "candidate_manifest": _relative(candidate_manifest_path),
        "candidate_profiles": candidate_names,
        "bounded_gain_keys": expected_keys,
        "jobs": jobs,
        "execution_policy": {
            "tz_fault_groups": list(EXPECTED_SCOPE),
            "screening_replicas_per_candidate_state": 1,
            "strict_validation_replicas_for_the_screen_winner": 3,
            "shared_profile_required_per_fault_state_pack": True,
            "pilot40_used_for_search": False,
            "gear_creates_pid_k_labels": False,
            "nose_gear_creates_pid_k_labels": False,
            "reverse_creates_pid_k_labels": False,
            "live_gain_switching_allowed": False,
            "xppython_script_reload_allowed": True,
            "xplane_reboot_allowed": False,
            "fault_injection_deferred_until_post_spawn": True,
            "screening_job_has_exactly_one_profile": True,
            "validation_is_materialized_only_after_a_common_screen_winner": True,
        },
        "next_gate": "Run each one-candidate screening job, aggregate state-pack winners, then materialize fresh three-replica validation only for an identical per-group winner. Gear, nose-gear and reverse remain separate immutable safety-only Pilot40 coverage paths.",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--contract", type=Path, default=DEFAULT_CONTRACT)
    parser.add_argument("--out", type=Path, default=ROOT / "runs" / "plans" / "g103_five_group_staged_search_v1.json")
    args = parser.parse_args()
    contract_path = args.contract if args.contract.is_absolute() else ROOT / args.contract
    out_path = args.out if args.out.is_absolute() else ROOT / args.out
    plan = build_plan(contract_path, output_root=out_path.parent / out_path.stem)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(plan, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(plan, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
