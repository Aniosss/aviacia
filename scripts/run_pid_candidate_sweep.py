from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.check_xppython_collection import check_collection
from scripts.compare_neural_pid_shadow_to_sweep import compare_advisory_to_sweep
from scripts.collect_xppython_scenarios import load_scenarios
from scripts.export_xppython_collection import export_collection
from scripts.analyze_reference_agreement import analyze_reference_agreement, load_reference_policy
from scripts.neural_pid_objective import evaluate_telemetry_file
from scripts.neural_pid_shadow_advisory import build_advisory
from scripts.pid_tuning_diagnosis import diagnose_pid_tuning
from scripts.scenario_reproducibility import execution_contract, scenario_fault_payload
from scripts.tune_pid_from_dataset import _asdict, score_records


DEFAULT_SCENARIOS = ROOT / "config" / "scenario_sets" / "xppython_06r_pid_v2_extended_validation" / "suite.json"
DEFAULT_PROFILES = ROOT / "config" / "pid_profiles" / "step3_pid_profile_manifest.json"
DEFAULT_LARGE_OFFSET_PROFILES = ROOT / "config" / "pid_profiles" / "step3_wind_large_lateral_0019_repair_manifest.json"


def _hidden_console_creationflags() -> int:
    """Suppress the collector's transient Windows console during a sweep."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Keep Windows from showing a console while a child collector starts."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Use pythonw for collector children to avoid a visible Windows console."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _maybe_build_shadow_advisory(
    args: argparse.Namespace,
    selected_scenarios: list[dict[str, Any]],
    out_dir: Path,
) -> dict[str, Any] | None:
    shadow_model = str(getattr(args, "shadow_model", "") or "")
    if not shadow_model:
        return None
    if not selected_scenarios:
        return None

    model_path = Path(shadow_model)
    if not model_path.is_absolute():
        model_path = ROOT / model_path
    shadow_out_arg = str(getattr(args, "shadow_out_dir", "") or "")
    shadow_root = Path(shadow_out_arg) if shadow_out_arg else out_dir / "shadow_advisory"
    if not shadow_root.is_absolute():
        shadow_root = ROOT / shadow_root
    scenario_path = shadow_root / "selected_scenarios.json"
    run_id = str(getattr(args, "shadow_run_id", "") or "") or f"{out_dir.name}_pre_sweep"
    _write_json(scenario_path, selected_scenarios)
    return build_advisory(
        model_path=model_path,
        scenario_path=scenario_path,
        out_dir=shadow_root,
        run_id=run_id,
    )


def _load_profiles(path: Path) -> list[dict[str, Any]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    profiles = payload.get("profiles", payload)
    if not isinstance(profiles, list):
        raise ValueError(f"profile manifest must contain a list or profiles list: {path}")
    selection_contract = payload.get("selection_contract", {}) if isinstance(payload, dict) else {}
    contract_requires_reference_agreement = bool(
        selection_contract.get("requires_reference_agreement", False)
        if isinstance(selection_contract, dict)
        else False
    )
    result: list[dict[str, Any]] = []
    for item in profiles:
        if not isinstance(item, dict):
            continue
        name = str(item["name"])
        config_path = None
        if item.get("config"):
            config_path = Path(item["config"])
            if not config_path.is_absolute():
                config_path = ROOT / config_path
        base_config_path = None
        if item.get("base_config"):
            base_config_path = Path(item["base_config"])
            if not base_config_path.is_absolute():
                base_config_path = ROOT / base_config_path
        result.append(
            {
                "name": name,
                "config": config_path,
                "base_config": base_config_path,
                "overrides": item.get("overrides", {}),
                "notes": item.get("notes", ""),
                "diagnostic_only": bool(item.get("diagnostic_only", False)),
                # A profile may tighten the manifest-wide contract, but it may not weaken it.
                "requires_reference_agreement": contract_requires_reference_agreement
                or bool(item.get("requires_reference_agreement", False)),
            }
        )
    if not result:
        raise ValueError(f"no profiles found in {path}")
    return result


def _select_profiles(
    profiles: list[dict[str, Any]],
    names: list[str] | None,
) -> list[dict[str, Any]]:
    """Return an explicit allow-list for a bounded screen or replay."""
    requested = [name for name in (names or []) if name]
    if not requested:
        return profiles
    available = {str(profile["name"]) for profile in profiles}
    missing = sorted(set(requested) - available)
    if missing:
        raise ValueError(f"requested profile(s) not found: {', '.join(missing)}")
    requested_set = set(requested)
    return [profile for profile in profiles if profile["name"] in requested_set]


def _set_path(payload: dict[str, Any], dotted_path: str, value: Any) -> None:
    target: dict[str, Any] = payload
    parts = dotted_path.split(".")
    for key in parts[:-1]:
        child = target.get(key)
        if not isinstance(child, dict):
            child = {}
            target[key] = child
        target = child
    target[parts[-1]] = value


def _materialize_profiles(
    profiles: list[dict[str, Any]],
    base_profile: dict[str, Any],
    out_dir: Path,
    *,
    subdir: str = "profile_configs",
) -> list[dict[str, Any]]:
    materialized: list[dict[str, Any]] = []
    for profile in profiles:
        overrides = profile.get("overrides") or {}
        if not overrides:
            source_config = profile.get("config") or profile.get("base_config")
            if source_config is None:
                raise ValueError(f"profile {profile['name']} has neither config nor overrides")
            updated = dict(profile)
            updated["config"] = Path(source_config)
            materialized.append(updated)
            continue

        source_config = profile.get("base_config") or profile.get("config") or base_profile.get("config")
        if source_config is None:
            raise ValueError(f"profile {profile['name']} has overrides but no base config")
        payload = json.loads(Path(source_config).read_text(encoding="utf-8"))
        if not isinstance(payload, dict) or "profiles" in payload:
            raise ValueError(
                f"profile {profile['name']} base config must be a controller JSON, not a profile manifest: "
                f"{source_config}"
            )
        for dotted_path, value in overrides.items():
            _set_path(payload, str(dotted_path), value)

        generated_config = out_dir / subdir / f"{profile['name']}.json"
        _write_json(generated_config, payload)
        updated = dict(profile)
        updated["config"] = generated_config
        updated["generated_from"] = _relative(Path(source_config))
        materialized.append(updated)
    return materialized


def _scenario_lateral_offset_nm(scenario: dict[str, Any]) -> float:
    value = scenario.get("lateral_offset_nm")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return 0.0


def _scenario_is_diagnostic_only(scenario: dict[str, Any], *, skip_fault_profile: bool = False) -> bool:
    """Prevent non-admission scenarios from leaking into PID-label artifacts."""

    dataset_role = str(scenario.get("dataset_role", "") or "").strip().lower()
    supervision_role = str(scenario.get("supervision_role", "") or "").strip().lower()
    return bool(
        scenario.get("diagnostic_only", False)
        or str(scenario.get("dataset_layer", "")) == "diagnostic_only"
        or dataset_role in {"development_only", "frozen_test"}
        or supervision_role in {"excluded", "shield_safety_only"}
        or skip_fault_profile
    )


def _uses_large_offset_profiles(
    scenario: dict[str, Any],
    args: argparse.Namespace,
    large_offset_profiles: list[dict[str, Any]] | None,
) -> bool:
    if not large_offset_profiles or args.disable_large_offset_profile_routing:
        return False
    return abs(_scenario_lateral_offset_nm(scenario)) >= max(float(args.large_offset_profile_threshold_nm), 0.0)


def _large_offset_routing_enabled(args: argparse.Namespace) -> bool:
    """An exact candidate request must not be redirected to an unrelated bank."""

    return bool(
        not getattr(args, "disable_large_offset_profile_routing", False)
        and not getattr(args, "only_profile", None)
        and str(getattr(args, "large_offset_profiles", "") or "")
    )


def _scenario_conditions(scenario: dict[str, Any]) -> dict[str, Any]:
    faults = scenario.get("faults", {})
    if not isinstance(faults, dict):
        faults = {}
    return {
        "name": scenario.get("name"),
        "validation_category": scenario.get("validation_category"),
        "dataset_layer": scenario.get("dataset_layer"),
        "reference_mode": scenario.get("reference_mode"),
        "vertical_reference": scenario.get("vertical_reference"),
        "random_seed": scenario.get("random_seed"),
        "spawn_distance_nm": scenario.get("spawn_distance_nm"),
        "lateral_offset_nm": scenario.get("lateral_offset_nm"),
        "intercept_angle_deg": scenario.get("intercept_angle_deg"),
        "spawn_altitude_bias_m": scenario.get("spawn_altitude_bias_m"),
        "initial_speed_kt": scenario.get("initial_speed_kt"),
        "weather": scenario.get("weather", {}),
        "faults_enabled": faults.get("enabled", []),
        "faults": faults,
    }


def _flatten_numbers(payload: Any, prefix: str = "") -> dict[str, float]:
    values: dict[str, float] = {}
    if isinstance(payload, dict):
        for key, value in payload.items():
            child_prefix = f"{prefix}.{key}" if prefix else str(key)
            values.update(_flatten_numbers(value, child_prefix))
    elif isinstance(payload, (int, float)) and not isinstance(payload, bool):
        values[prefix] = float(payload)
    return values


def _profile_delta(base_config: Path, candidate_config: Path) -> dict[str, float]:
    base = _flatten_numbers(json.loads(base_config.read_text(encoding="utf-8")))
    candidate = _flatten_numbers(json.loads(candidate_config.read_text(encoding="utf-8")))
    delta: dict[str, float] = {}
    for key, value in candidate.items():
        base_value = base.get(key)
        if base_value is not None and abs(value - base_value) > 1e-9:
            delta[key] = value - base_value
    return delta


def _single_scenario_file(scenario: dict[str, Any], path: Path) -> None:
    _write_json(path, [scenario])


def _number(payload: dict[str, Any], key: str) -> float | None:
    value = payload.get(key)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return None


def _snapshot_for_diagnosis(run_result: dict[str, Any]) -> dict[str, Any]:
    for key in ("midcourse_reject_snapshot", "early_reject_snapshot", "last_controller_snapshot", "health_check"):
        value = run_result.get(key)
        if isinstance(value, dict):
            if key == "health_check" and isinstance(value.get("snapshot"), dict):
                return value["snapshot"]
            if key != "health_check":
                return value
    return {}


def _vertical_oscillation_gate_config(args: argparse.Namespace) -> dict[str, Any]:
    """Return the explicit anti-hunting contract forwarded to the collector."""
    return {
        "window_s": float(getattr(args, "vertical_oscillation_window_s", 30.0)),
        "min_pitch_peak_to_peak_deg": float(
            getattr(args, "vertical_oscillation_min_pitch_peak_to_peak_deg", 2.0)
        ),
        "min_pitch_command_peak_to_peak_deg": float(
            getattr(args, "vertical_oscillation_min_pitch_command_peak_to_peak_deg", 3.0)
        ),
        "min_turn_delta_deg": float(
            getattr(args, "vertical_oscillation_min_turn_delta_deg", 0.25)
        ),
        "min_direction_reversals": int(
            getattr(args, "vertical_oscillation_min_direction_reversals", 3)
        ),
    }


def _diagnose_collect_result(run_result: dict[str, Any]) -> dict[str, Any]:
    unsafe_reason = str(run_result.get("unsafe_reason") or "")
    stage = str(run_result.get("stage") or "")
    snapshot = _snapshot_for_diagnosis(run_result)
    tags: list[str] = []
    summary_parts: list[str] = []

    hdef = _number(snapshot, "localizer_dots")
    latdev = _number(snapshot, "lateral_deviation_m")
    hdg_err = _number(snapshot, "heading_error_deg")
    gerr = _number(snapshot, "geometric_error_m")
    ias = _number(snapshot, "ias_mps")
    vs = _number(snapshot, "vertical_speed_mps")
    pitch_cmd = _number(snapshot, "pitch_cmd_deg")
    roll_cmd = _number(snapshot, "roll_cmd_deg")
    throttle = _number(snapshot, "throttle_norm")
    speedbrake = _number(snapshot, "speedbrake_cmd_ratio")

    if "first_telemetry" in unsafe_reason or "telemetry" in stage:
        tags.append("telemetry_unavailable")
        summary_parts.append("no usable telemetry before timeout")

    if unsafe_reason == "vertical_oscillation" or stage == "vertical_oscillation":
        tags.append("vertical_oscillation")
        summary_parts.append("sustained pitch hunting tripped the vertical safety gate")

    if "hdef_abs_ge" in unsafe_reason or (hdef is not None and abs(hdef) >= 1.2):
        if roll_cmd is not None and abs(roll_cmd) < 4.0:
            tags.append("lateral_under_commanded")
            summary_parts.append("large localizer error with small roll command")
        elif hdg_err is not None and abs(hdg_err) > 12.0:
            tags.append("lateral_intercept_late")
            summary_parts.append("heading still far from runway course during lateral capture")
        else:
            tags.append("lateral_capture_not_converged")
            summary_parts.append("localizer/lateral error remained outside gate")

    if "latdev_abs_ge" in unsafe_reason or (latdev is not None and abs(latdev) > 100.0):
        tags.append("lateral_offset_high")
        if hdg_err is not None and abs(hdg_err) <= 4.0:
            tags.append("parallel_lateral_offset")
            summary_parts.append("near-runway heading was reached while lateral offset stayed high")

    if "vs_ge" in unsafe_reason and vs is not None and vs > 0.0:
        if (
            throttle is not None
            and throttle <= 0.05
            and speedbrake is not None
            and speedbrake >= 0.25
            and pitch_cmd is not None
            and pitch_cmd < -1.0
        ):
            tags.append("vertical_energy_lag")
            summary_parts.append("aircraft still climbing despite idle thrust, speedbrake, and nose-down command")
        else:
            tags.append("vertical_climb")
            summary_parts.append("positive vertical speed tripped the midcourse gate")
    elif "vs_le" in unsafe_reason and vs is not None and vs < 0.0:
        tags.append("vertical_sink_high")
        summary_parts.append("descent rate tripped the midcourse gate")

    if "pitch_cmd_abs_ge" in unsafe_reason:
        tags.append("pitch_command_saturation")
        summary_parts.append("pitch command hit the configured smoothness/saturation gate")
    if "roll_cmd_abs_ge" in unsafe_reason:
        tags.append("roll_command_saturation")
        summary_parts.append("roll command hit the configured smoothness/saturation gate")

    if "ias_ge" in unsafe_reason:
        tags.append("speed_high")
        summary_parts.append("IAS exceeded the gate")
    elif "ias_le" in unsafe_reason:
        tags.append("speed_low")
        summary_parts.append("IAS fell below the gate")

    if gerr is not None:
        if gerr < -18.0:
            tags.append("above_profile")
        elif gerr > 18.0:
            tags.append("below_profile")

    if not tags and run_result.get("stage") in {"threshold", "complete", "completed"}:
        tags.append("completed")
    if not tags:
        tags.append("unclassified")

    return {
        "tags": tags,
        "summary": "; ".join(summary_parts) if summary_parts else tags[0],
        "snapshot": {
            "stage": stage,
            "unsafe_reason": unsafe_reason or None,
            "distance_to_threshold_m": _number(snapshot, "distance_to_threshold_m"),
            "localizer_dots": hdef,
            "lateral_deviation_m": latdev,
            "heading_error_deg": hdg_err,
            "geometric_error_m": gerr,
            "ias_mps": ias,
            "vertical_speed_mps": vs,
            "pitch_cmd_deg": pitch_cmd,
            "roll_cmd_deg": roll_cmd,
            "throttle_norm": throttle,
            "speedbrake_cmd_ratio": speedbrake,
        },
    }


def _run_collect(
    scenario_file: Path,
    profile: dict[str, Any],
    out_dir: Path,
    args: argparse.Namespace,
) -> dict[str, Any]:
    vertical_oscillation_gate = _vertical_oscillation_gate_config(args)
    command = [
        _background_python_executable(),
        str(ROOT / "scripts" / "collect_xppython_scenarios.py"),
        "--scenarios",
        str(scenario_file),
        "--controller-config",
        str(profile["config"]),
        "--out-dir",
        str(out_dir),
        "--limit",
        "1",
        "--max-seconds",
        str(args.max_seconds),
        "--development-sim-speed",
        str(getattr(args, "development_sim_speed", 2)),
        "--first-telemetry-timeout-s",
        str(args.first_telemetry_timeout_s),
        "--stop-after-threshold-s",
        str(args.stop_after_threshold_s),
        "--stop-after-wow-s",
        str(args.stop_after_wow_s),
        "--min-stop-after-spawn-s",
        str(args.min_stop_after_spawn_s),
        "--abort-roll-deg",
        str(args.abort_roll_deg),
        "--abort-vs-mps",
        str(args.abort_vs_mps),
        "--vertical-oscillation-window-s",
        str(vertical_oscillation_gate["window_s"]),
        "--vertical-oscillation-min-pitch-peak-to-peak-deg",
        str(vertical_oscillation_gate["min_pitch_peak_to_peak_deg"]),
        "--vertical-oscillation-min-pitch-command-peak-to-peak-deg",
        str(vertical_oscillation_gate["min_pitch_command_peak_to_peak_deg"]),
        "--vertical-oscillation-min-turn-delta-deg",
        str(vertical_oscillation_gate["min_turn_delta_deg"]),
        "--vertical-oscillation-min-direction-reversals",
        str(vertical_oscillation_gate["min_direction_reversals"]),
    ]
    system_id_tail_s = float(getattr(args, "stop_after_system_id_complete_s", -1.0))
    if system_id_tail_s >= 0.0:
        command.extend(
            [
                "--stop-after-system-id-complete-s",
                str(system_id_tail_s),
            ]
        )
    if args.early_reject_after_s > 0.0:
        command.extend(
            [
                "--early-reject-after-s",
                str(args.early_reject_after_s),
                "--early-reject-min-distance-m",
                str(args.early_reject_min_distance_m),
                "--early-reject-max-distance-m",
                str(getattr(args, "early_reject_max_distance_m", 0.0)),
                "--early-reject-max-abs-hdef",
                str(args.early_reject_max_abs_hdef),
                "--early-reject-max-abs-gerr-m",
                str(args.early_reject_max_abs_gerr_m),
                "--early-reject-min-ias-mps",
                str(args.early_reject_min_ias_mps),
                "--early-reject-max-ias-mps",
                str(args.early_reject_max_ias_mps),
                "--early-reject-max-abs-vs-mps",
                str(args.early_reject_max_abs_vs_mps),
                "--early-reject-max-abs-latdev-m",
                str(getattr(args, "early_reject_max_abs_latdev_m", 0.0)),
                "--early-reject-large-lateral-min-start-m",
                str(args.early_reject_large_lateral_min_start_m),
                "--early-reject-large-lateral-min-progress-ratio",
                str(args.early_reject_large_lateral_min_progress_ratio),
            ]
        )
    if args.midcourse_reject_after_s > 0.0:
        command.extend(
            [
                "--midcourse-reject-after-s",
                str(args.midcourse_reject_after_s),
                "--midcourse-reject-min-distance-m",
                str(args.midcourse_reject_min_distance_m),
                "--midcourse-reject-max-distance-m",
                str(args.midcourse_reject_max_distance_m),
                "--midcourse-reject-max-abs-latdev-m",
                str(args.midcourse_reject_max_abs_latdev_m),
                "--midcourse-reject-max-abs-heading-error-deg",
                str(args.midcourse_reject_max_abs_heading_error_deg),
                "--midcourse-reject-max-abs-gerr-m",
                str(args.midcourse_reject_max_abs_gerr_m),
                "--midcourse-reject-min-gerr-m",
                str(args.midcourse_reject_min_gerr_m),
                "--midcourse-reject-max-gerr-m",
                str(args.midcourse_reject_max_gerr_m),
                "--midcourse-reject-min-ias-mps",
                str(args.midcourse_reject_min_ias_mps),
                "--midcourse-reject-max-ias-mps",
                str(args.midcourse_reject_max_ias_mps),
                "--midcourse-reject-min-vs-mps",
                str(args.midcourse_reject_min_vs_mps),
                "--midcourse-reject-max-vs-mps",
                str(args.midcourse_reject_max_vs_mps),
                "--midcourse-reject-max-abs-vs-mps",
                str(args.midcourse_reject_max_abs_vs_mps),
                "--midcourse-reject-max-abs-pitch-cmd-deg",
                str(args.midcourse_reject_max_abs_pitch_cmd_deg),
                "--midcourse-reject-max-abs-roll-cmd-deg",
                str(args.midcourse_reject_max_abs_roll_cmd_deg),
                "--midcourse-reject-parallel-max-distance-m",
                str(getattr(args, "midcourse_reject_parallel_max_distance_m", 0.0)),
                "--midcourse-reject-parallel-min-abs-latdev-m",
                str(getattr(args, "midcourse_reject_parallel_min_abs_latdev_m", 0.0)),
                "--midcourse-reject-parallel-max-abs-heading-error-deg",
                str(getattr(args, "midcourse_reject_parallel_max_abs_heading_error_deg", 0.0)),
            ]
        )
    if args.health_check_after_s > 0.0:
        command.extend(
            [
                "--health-check-after-s",
                str(args.health_check_after_s),
                "--health-check-min-distance-m",
                str(args.health_check_min_distance_m),
                "--health-check-max-abs-hdef",
                str(args.health_check_max_abs_hdef),
                "--health-check-max-abs-gerr-m",
                str(args.health_check_max_abs_gerr_m),
                "--health-check-min-ias-mps",
                str(args.health_check_min_ias_mps),
                "--health-check-max-ias-mps",
                str(args.health_check_max_ias_mps),
                "--health-check-max-abs-vs-mps",
                str(args.health_check_max_abs_vs_mps),
            ]
        )
    else:
        command.extend(["--health-check-after-s", str(args.health_check_after_s)])
    if args.dry_run:
        command.append("--dry-run")
    if getattr(args, "skip_fault_profile", False):
        # A controlled no-fault replay keeps the original spawn/weather
        # scenario but must remain outside the fault-label pipeline.
        command.append("--skip-fault-profile")
    if getattr(args, "defer_fault_profile_until_post_spawn", False):
        command.append("--defer-fault-profile-until-post-spawn")
    # Forward an explicit zero as well.  Otherwise the collector silently uses
    # its own default retry count and the manifest no longer describes the
    # actual number of spawn attempts.
    command.extend(["--post-spawn-retries", str(args.post_spawn_retries)])
    if args.post_spawn_precheck:
        command.extend(
            [
                "--post-spawn-precheck",
                "--post-spawn-probe-timeout-s",
                str(args.post_spawn_probe_timeout_s),
                "--post-spawn-probe-min-packets",
                str(args.post_spawn_probe_min_packets),
                "--post-spawn-max-ias-error-kt",
                str(args.post_spawn_max_ias_error_kt),
                "--post-spawn-min-ias-kt",
                str(args.post_spawn_min_ias_kt),
                "--post-spawn-max-abs-vs-mps",
                str(args.post_spawn_max_abs_vs_mps),
                "--post-spawn-max-abs-pitch-deg",
                str(getattr(args, "post_spawn_max_abs_pitch_deg", 6.0)),
                "--post-spawn-max-distance-error-m",
                str(args.post_spawn_max_distance_error_m),
                "--post-spawn-stability-tail-packets",
                str(getattr(args, "post_spawn_stability_tail_packets", 12)),
                "--post-spawn-tail-max-ias-error-kt",
                str(getattr(args, "post_spawn_tail_max_ias_error_kt", 0.0)),
                "--post-spawn-tail-max-abs-vs-mps",
                str(getattr(args, "post_spawn_tail_max_abs_vs_mps", 0.0)),
                "--post-spawn-max-lateral-offset-error-m",
                str(getattr(args, "post_spawn_max_lateral_offset_error_m", 85.0)),
            ]
        )
    else:
        command.append("--no-post-spawn-precheck")
    # The live collector is deliberately started through pythonw on Windows so
    # a run never steals focus from X-Plane.  Preserve its combined output in
    # the replica directory: otherwise a collector exception becomes an empty
    # telemetry file with no recoverable cause.
    out_dir.mkdir(parents=True, exist_ok=True)
    collector_log_path = out_dir / "collector_process.log"
    with collector_log_path.open("w", encoding="utf-8") as collector_log:
        completed = subprocess.run(
            command,
            cwd=str(ROOT),
            check=False,
            stdout=collector_log,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            creationflags=_hidden_console_creationflags(),
            startupinfo=_hidden_console_startupinfo(),
        )
    run_result: dict[str, Any] = {}
    results_path = out_dir / "results.json"
    if results_path.exists():
        try:
            raw_results = json.loads(results_path.read_text(encoding="utf-8"))
            if isinstance(raw_results, list) and raw_results and isinstance(raw_results[0], dict):
                run_result = raw_results[0]
        except json.JSONDecodeError:
            run_result = {"result_read_error": f"invalid JSON in {_relative(results_path)}"}
    return {
        # The collector may finish its Python process successfully while the
        # episode itself is rejected.  Training eligibility must follow the
        # episode contract, never just the launcher return code.
        "collect_ok": completed.returncode == 0 and run_result.get("ok") is True,
        "collect_returncode": completed.returncode,
        "collector_process_log": _relative(collector_log_path),
        "collect_stage": run_result.get("stage"),
        "unsafe_reason": run_result.get("unsafe_reason"),
        "duration_s": run_result.get("duration_s"),
        "health_check": run_result.get("health_check"),
        # Preserve the bridge's sampled fault-status evidence.  The selected
        # candidate may only become a supervised label when this proves the
        # requested fault was active in the simulator, not merely accepted by
        # the UDP configuration endpoint.
        "fault_runtime_status": run_result.get("fault_runtime_status"),
        "fault_runtime_status_samples_path": run_result.get("fault_runtime_status_samples_path"),
        "nav_runtime_status_samples_path": run_result.get("nav_runtime_status_samples_path"),
        "fault_activation_mode": run_result.get("fault_activation_mode"),
        "first_controller_snapshot": run_result.get("first_controller_snapshot"),
        "last_controller_snapshot": run_result.get("last_controller_snapshot"),
        "early_reject_snapshot": run_result.get("early_reject_snapshot"),
        "midcourse_reject_snapshot": run_result.get("midcourse_reject_snapshot"),
        # These are evidence only: the dataset scores the approach and first
        # touchdown, never centreline tracking or stop distance after release.
        "touchdown_snapshot": run_result.get("touchdown_snapshot"),
        "touchdown_control_release": run_result.get("touchdown_control_release"),
        "touchdown_bounce_detected": run_result.get("touchdown_bounce_detected"),
        "touchdown_bounce_observation": run_result.get("touchdown_bounce_observation"),
        "touchdown_rollout_support_status": run_result.get("touchdown_rollout_support_status"),
        "evaluation_scope": run_result.get("evaluation_scope"),
        "vertical_oscillation": run_result.get("vertical_oscillation"),
        "diagnosis": _diagnose_collect_result(run_result),
    }


def _quality_selection_accepted(quality: Any) -> bool:
    """Return the acceptance verdict selected for this sweep row.

    Legacy artifacts only have ``accepted``.  New rows additionally retain
    generic and strict-TZ verdicts, then publish the active selection verdict
    as ``selection_accepted``.
    """
    if not isinstance(quality, dict):
        return False
    selected = quality.get("selection_accepted")
    if isinstance(selected, bool):
        return selected
    return quality.get("accepted") is True


def _score_collection(
    collection_dir: Path,
    controller_config: Path,
    scenario_name: str,
    *,
    require_strict_tz: bool = False,
    reference_policy: dict[str, Any] | None = None,
) -> dict[str, Any]:
    export_collection(collection_dir, controller_config)
    quality_reports = check_collection(collection_dir, controller_config)
    quality = dict(quality_reports[0]) if quality_reports else None
    if quality is not None:
        generic_accepted = quality.get("accepted") is True
        tz_acceptance = quality.get("tz_acceptance")
        strict_tz_accepted = bool(
            isinstance(tz_acceptance, dict) and tz_acceptance.get("accepted") is True
        )
        quality["generic_accepted"] = generic_accepted
        quality["strict_tz_accepted"] = strict_tz_accepted
        quality["selection_acceptance"] = "strict_tz" if require_strict_tz else "generic"
        quality["selection_accepted"] = strict_tz_accepted if require_strict_tz else generic_accepted
    scenario_dirs = [path for path in collection_dir.iterdir() if path.is_dir() and path.name[4:5] == "_"]
    if not scenario_dirs:
        raise ValueError(f"no scenario output dir in {collection_dir}")
    telemetry_path = scenario_dirs[0] / "telemetry.jsonl"
    nav_runtime_status_path = scenario_dirs[0] / "nav_runtime_status_samples.json"
    score = score_records(
        {
            "scenario": scenario_name,
            "layer": "pid_candidate_sweep",
            "quality_accepted": _quality_selection_accepted(quality),
            "artifacts": {"telemetry_jsonl": _relative(telemetry_path)},
        },
        ROOT,
    )
    try:
        neural_pid_objective: dict[str, Any] | None = evaluate_telemetry_file(telemetry_path)
        neural_pid_objective_error = None
    except Exception as exc:
        neural_pid_objective = None
        neural_pid_objective_error = f"{type(exc).__name__}: {exc}"
    try:
        reference_agreement: dict[str, Any] | None = analyze_reference_agreement(
            telemetry_path,
            nav_runtime_status_path if nav_runtime_status_path.exists() else None,
            reference_policy,
        )
        reference_agreement_error = None
    except Exception as exc:
        reference_agreement = None
        reference_agreement_error = f"{type(exc).__name__}: {exc}"
    return {
        "quality": quality,
        "score": _asdict(score),
        "neural_pid_objective": neural_pid_objective,
        "neural_pid_objective_error": neural_pid_objective_error,
        "reference_agreement": reference_agreement,
        "reference_agreement_error": reference_agreement_error,
        "telemetry_jsonl": _relative(telemetry_path),
    }


def _with_pid_tuning_diagnosis(candidate: dict[str, Any]) -> dict[str, Any]:
    updated = dict(candidate)
    quality = updated.get("quality") if isinstance(updated.get("quality"), dict) else None
    score = updated.get("score") if isinstance(updated.get("score"), dict) else None
    updated["pid_tuning_diagnosis"] = diagnose_pid_tuning(quality, score)
    updated["reference_diagnosis"] = _reference_diagnosis(updated.get("reference_agreement"))
    return updated


def _reference_diagnosis(reference_agreement: Any) -> dict[str, Any]:
    if not isinstance(reference_agreement, dict) or not reference_agreement:
        return {
            "available": False,
            "diagnosis": None,
            "requires_reference_repair": False,
            "reference_repair_reason": None,
        }

    gates = reference_agreement.get("gates") if isinstance(reference_agreement.get("gates"), dict) else {}
    agreement = (
        reference_agreement.get("agreement") if isinstance(reference_agreement.get("agreement"), dict) else {}
    )
    threshold = (
        reference_agreement.get("threshold") if isinstance(reference_agreement.get("threshold"), dict) else {}
    )
    ils_approach = (
        reference_agreement.get("ils_approach_check")
        if isinstance(reference_agreement.get("ils_approach_check"), dict)
        else threshold
    )
    diagnosis = reference_agreement.get("diagnosis")
    raw_ok = gates.get(
        "raw_ils_approach_abs_le_policy_limit",
        gates.get("raw_ils_approach_abs_le_0_5dot", gates.get("raw_ils_threshold_abs_le_0_5dot")),
    )
    real_ok = gates.get("real_gerr_threshold_abs_le_12m")
    offset_ok = gates.get("geometric_real_offset_abs_le_8m")
    residual_ok = gates.get("geometric_real_residual_max_abs_le_10m")
    repair_diagnoses = {
        "profile_bias_or_reference_offset",
        "geometric_profile_ok_but_cockpit_ils_off",
        "ils_dataref_mapping_or_reference_mismatch",
        "stable_ils_geometry_reference_disagreement",
        "cockpit_ils_ok_but_geometric_profile_miss",
    }
    requires_repair = diagnosis in repair_diagnoses and (
        raw_ok is False
        or offset_ok is False
        or (diagnosis == "cockpit_ils_ok_but_geometric_profile_miss" and real_ok is False)
    )
    reason = None
    if requires_repair:
        if diagnosis == "profile_bias_or_reference_offset" and raw_ok is False and real_ok is True:
            reason = "biased_geometry_tracks_real_path_but_cockpit_ils_fails"
        elif raw_ok is False and real_ok is True:
            reason = "cockpit_ils_fails_while_real_geometry_is_close"
        elif diagnosis == "cockpit_ils_ok_but_geometric_profile_miss" and real_ok is False:
            reason = "cockpit_ils_close_but_real_geometry_misses_threshold"
        elif offset_ok is False and residual_ok is True:
            reason = "stable_geometric_profile_bias"
        else:
            reason = "reference_agreement_not_ok"

    return {
        "available": True,
        "diagnosis": diagnosis,
        "requires_reference_repair": requires_repair,
        "reference_repair_reason": reason,
        "profile_bias_m": agreement.get("geometric_minus_real_offset_median_m"),
        "raw_ils_threshold_dots": threshold.get("raw_ils_glideslope_dots"),
        "raw_ils_approach_dots": ils_approach.get("raw_ils_glideslope_dots"),
        "real_geometric_error_m": threshold.get("real_geometric_error_m"),
        "raw_ils_threshold_ok": raw_ok,
        "real_gerr_threshold_ok": real_ok,
        "offset_ok": offset_ok,
        "residual_ok": residual_ok,
    }


def _candidate_objective_loss(candidate: dict[str, Any]) -> float:
    objective = candidate.get("neural_pid_objective")
    if not isinstance(objective, dict):
        return math.inf
    total_loss = objective.get("total_loss")
    if isinstance(total_loss, (int, float)) and not isinstance(total_loss, bool) and math.isfinite(float(total_loss)):
        return float(total_loss)
    return math.inf


def _finite_candidate_scores(replicas: list[dict[str, Any]]) -> list[float]:
    scores: list[float] = []
    for replica in replicas:
        score = replica.get("score") if isinstance(replica.get("score"), dict) else {}
        value = score.get("score")
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
            scores.append(float(value))
    return scores


def _median(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    midpoint = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[midpoint]
    return (ordered[midpoint - 1] + ordered[midpoint]) / 2.0


def _candidate_score(candidate: dict[str, Any]) -> float:
    score = candidate.get("score")
    if not isinstance(score, dict):
        return math.inf
    value = score.get("score")
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return math.inf


def _aggregate_replica_candidate(
    replicas: list[dict[str, Any]],
    *,
    min_accepted_replicas: int,
    training_eligible: bool = True,
    requires_reference_agreement: bool = False,
    requested_replicas: int | None = None,
    early_stop_reason: str | None = None,
) -> dict[str, Any]:
    """Make a candidate selectable only after its required live replicas pass.

    The representative retains the familiar single-run fields for existing
    dataset/export code. The summary is the authority for label eligibility.
    """
    if not replicas:
        raise ValueError("cannot aggregate an empty replica set")

    requested = max(len(replicas), int(requested_replicas or len(replicas)))
    required = max(1, min(int(min_accepted_replicas), requested))
    def replica_accepted(replica: dict[str, Any]) -> bool:
        if not _quality_selection_accepted(replica.get("quality")):
            return False
        if not requires_reference_agreement:
            return True
        agreement = replica.get("reference_agreement")
        return isinstance(agreement, dict) and agreement.get("diagnosis") == "reference_agreement_ok"

    accepted = [replica for replica in replicas if replica_accepted(replica)]
    completed = [replica for replica in replicas if replica.get("collect_ok") is True]
    generic_accepted_replicas = sum(
        1
        for replica in replicas
        if isinstance(replica.get("quality"), dict)
        and replica["quality"].get("generic_accepted", replica["quality"].get("accepted")) is True
    )
    strict_tz_failed_replicas = sum(
        1
        for replica in replicas
        if isinstance(replica.get("quality"), dict)
        and replica["quality"].get("selection_acceptance") == "strict_tz"
        and replica["quality"].get("strict_tz_accepted") is False
    )
    scores = _finite_candidate_scores(replicas)
    objective_losses = [
        value for value in (_candidate_objective_loss(replica) for replica in replicas) if math.isfinite(value)
    ]
    representative_pool = accepted or [replica for replica in replicas if replica.get("score")] or replicas
    representative = min(
        representative_pool,
        key=lambda item: (_candidate_objective_loss(item), _candidate_score(item)),
    )
    aggregate_accepted = len(accepted) >= required and len(completed) == requested

    reference_agreement_failures = sum(
        1
        for replica in replicas
        if requires_reference_agreement
        and not (
            isinstance(replica.get("reference_agreement"), dict)
            and replica["reference_agreement"].get("diagnosis") == "reference_agreement_ok"
        )
    )
    eligibility_reason = (
        "reference_agreement_not_ok"
        if requires_reference_agreement and reference_agreement_failures
        else "accepted_replicas"
        if training_eligible
        else "diagnostic_only"
    )
    summary = {
        "requested": requested,
        "completed": len(completed),
        "accepted": len(accepted),
        "generic_accepted": generic_accepted_replicas,
        "selection_rejected": requested - len(accepted),
        "strict_tz_failed": strict_tz_failed_replicas,
        "required_accepted": required,
        "accepted_ratio": len(accepted) / requested,
        "all_completed": len(completed) == requested,
        "early_stopped": early_stop_reason is not None,
        "early_stop_reason": early_stop_reason,
        "eligible_for_training": aggregate_accepted and training_eligible,
        "training_eligibility_reason": eligibility_reason,
        "reference_agreement_required": requires_reference_agreement,
        "reference_agreement_failures": reference_agreement_failures,
        "median_score": _median(scores),
        "median_objective_loss": _median(objective_losses),
    }
    aggregate = dict(representative)
    aggregate["replicas"] = replicas
    aggregate["replica_summary"] = summary
    aggregate["collect_ok"] = len(completed) == requested
    aggregate["collect_stage"] = "replicated"
    quality = dict(representative.get("quality") or {})
    quality["generic_accepted"] = quality.get("generic_accepted", quality.get("accepted") is True)
    quality["accepted"] = aggregate_accepted
    quality["selection_accepted"] = aggregate_accepted
    quality["replica_summary"] = summary
    aggregate["quality"] = quality
    score = dict(representative.get("score") or {})
    if scores:
        score["score"] = summary["median_score"]
        score["replica_scores"] = scores
    aggregate["score"] = score or None
    return aggregate


def _replica_acceptance_still_possible(
    replicas: list[dict[str, Any]],
    *,
    requested_replicas: int,
    min_accepted_replicas: int,
    requires_reference_agreement: bool,
) -> bool:
    """Return whether remaining replicas could still satisfy the hard gate."""
    requested = max(len(replicas), int(requested_replicas))
    required = max(1, min(int(min_accepted_replicas), requested))
    accepted = 0
    for replica in replicas:
        if not _quality_selection_accepted(replica.get("quality")):
            continue
        if requires_reference_agreement:
            agreement = replica.get("reference_agreement")
            if not isinstance(agreement, dict) or agreement.get("diagnosis") != "reference_agreement_ok":
                continue
        accepted += 1
    remaining = requested - len(replicas)
    return accepted + remaining >= required


def _requires_full_safety_replica_series(scenario: dict[str, Any]) -> bool:
    """Keep all safety evidence running through its three required replicas.

    Shield scenarios are expected to fail closed before touchdown.  Rollout
    safety scenarios instead need three independent touchdown receipts.  In
    either case, an early strict-acceptance failure must not truncate the
    evidence series.
    """
    return str(scenario.get("supervision_role") or "") in {
        "shield_safety_only",
        "rollout_safety_only",
    }


def _choose_best_candidate(
    candidate_results: list[dict[str, Any]],
    selection_policy: str = "accepted_then_score",
    *,
    include_screening: bool = False,
) -> tuple[dict[str, Any] | None, str]:
    scored_candidates = [
        candidate
        for candidate in candidate_results
        if candidate.get("score") and isinstance(candidate["score"].get("score"), (int, float))
        and candidate.get("collect_ok") is not False
        and (include_screening or not candidate.get("screening_only", False))
    ]
    if not scored_candidates:
        return None, "none"

    accepted_candidates = [
        candidate
        for candidate in scored_candidates
        if _quality_selection_accepted(candidate.get("quality"))
    ]
    if accepted_candidates:
        if selection_policy == "accepted_then_objective":
            objective_candidates = [
                candidate
                for candidate in accepted_candidates
                if math.isfinite(_candidate_objective_loss(candidate))
            ]
            if objective_candidates:
                return min(
                    objective_candidates,
                    key=lambda item: (_candidate_objective_loss(item), item["score"]["score"]),
                ), "accepted_then_objective"
        return min(accepted_candidates, key=lambda item: item["score"]["score"]), "accepted_then_score"

    if selection_policy == "accepted_then_objective":
        objective_candidates = [
            candidate
            for candidate in scored_candidates
            if math.isfinite(_candidate_objective_loss(candidate))
        ]
        if objective_candidates:
            return min(
                objective_candidates,
                key=lambda item: (_candidate_objective_loss(item), item["score"]["score"]),
            ), "objective_no_accepted"

    return min(scored_candidates, key=lambda item: item["score"]["score"]), "score_no_accepted"


def _best_quality_features(best: dict[str, Any] | None, selection_policy: str) -> dict[str, Any]:
    if not best:
        return {}
    quality = best.get("quality")
    if not isinstance(quality, dict):
        return {}

    threshold = quality.get("threshold") if isinstance(quality.get("threshold"), dict) else {}
    post_spawn = quality.get("post_spawn") if isinstance(quality.get("post_spawn"), dict) else {}
    early = quality.get("early_segment") if isinstance(quality.get("early_segment"), dict) else {}
    final = quality.get("final_segment") if isinstance(quality.get("final_segment"), dict) else {}
    lateral_guidance = (
        quality.get("lateral_guidance_arbitration")
        if isinstance(quality.get("lateral_guidance_arbitration"), dict)
        else {}
    )
    score = best.get("score") if isinstance(best.get("score"), dict) else {}

    early_vs = early.get("max_abs_vertical_speed_mps")
    early_drop = early.get("vertical_drop_mps")
    early_drop_warning = bool(early.get("vertical_drop_warning"))
    final_vs = final.get("max_abs_vertical_speed_mps")
    accepted = _quality_selection_accepted(quality)
    early_vs_warning = bool(early.get("vertical_speed_warning"))
    threshold_vs = threshold.get("vertical_speed_mps")
    threshold_gerr = threshold.get("real_geometric_error_m")
    threshold_caveat = (
        "threshold_upward_vertical_speed" in set(quality.get("warnings", []))
        or "threshold_high_above_profile" in set(quality.get("warnings", []))
        or (isinstance(threshold_vs, (int, float)) and threshold_vs > 1.0)
        or (isinstance(threshold_gerr, (int, float)) and threshold_gerr < -18.0)
    )
    # Keep accepted labels usable, but down-weight rows with known safety/comfort caveats.
    if not accepted:
        quality_weight = 0.0
    elif (
        early_vs_warning
        or early_drop_warning
        or (isinstance(early_vs, (int, float)) and early_vs >= 14.0)
        or (isinstance(early_drop, (int, float)) and early_drop >= 14.0)
        or threshold_caveat
    ):
        quality_weight = 0.5
    else:
        quality_weight = 1.0

    return {
        "accepted": accepted,
        "generic_accepted": quality.get("generic_accepted"),
        "strict_tz_accepted": quality.get("strict_tz_accepted"),
        "selection_acceptance": quality.get("selection_acceptance", "generic"),
        "selection_policy": selection_policy,
        "score": score.get("score"),
        "quality_weight": quality_weight,
        "flags": quality.get("flags", []),
        "warnings": quality.get("warnings", []),
        "threshold_violations": quality.get("threshold_violations", []),
        "threshold": {
            "radio_altitude_m": threshold.get("radio_altitude_m"),
            "ias_kt": threshold.get("ias_kt"),
            "vertical_speed_mps": threshold.get("vertical_speed_mps"),
            "localizer_dots": threshold.get("localizer_dots"),
            "glideslope_dots": threshold.get("glideslope_dots"),
            "lateral_deviation_m": threshold.get("lateral_deviation_m"),
            "real_geometric_error_m": threshold.get("real_geometric_error_m"),
            "heading_error_deg": threshold.get("heading_error_deg"),
        },
        "post_spawn": {
            "phase": post_spawn.get("phase"),
            "distance_to_threshold_m": post_spawn.get("distance_to_threshold_m"),
            "expected_distance_to_threshold_m": post_spawn.get("expected_distance_to_threshold_m"),
            "distance_error_abs_m": post_spawn.get("distance_error_abs_m"),
            "radio_altitude_m": post_spawn.get("radio_altitude_m"),
            "baro_altitude_m": post_spawn.get("baro_altitude_m"),
            "ias_kt": post_spawn.get("ias_kt"),
            "expected_ias_kt": post_spawn.get("expected_ias_kt"),
            "ias_error_abs_kt": post_spawn.get("ias_error_abs_kt"),
            "ground_speed_kt": post_spawn.get("ground_speed_kt"),
            "vertical_speed_mps": post_spawn.get("vertical_speed_mps"),
            "pitch_deg": post_spawn.get("pitch_deg"),
            "roll_deg": post_spawn.get("roll_deg"),
            "real_geometric_error_m": post_spawn.get("real_geometric_error_m"),
            "window_max_abs_vertical_speed_mps": post_spawn.get("window_max_abs_vertical_speed_mps"),
            "window_min_ias_kt": post_spawn.get("window_min_ias_kt"),
        },
        "early_segment": {
            "max_abs_vertical_speed_mps": early_vs,
            "min_vertical_speed_mps": early.get("min_vertical_speed_mps"),
            "max_vertical_speed_mps": early.get("max_vertical_speed_mps"),
            "vertical_drop_mps": early_drop,
            "vertical_drop_excess_mps": early.get("vertical_drop_excess_mps"),
            "vertical_drop_warning": early_drop_warning,
            "min_ias_kt": early.get("min_ias_kt"),
            "max_ias_kt": early.get("max_ias_kt"),
            "vertical_speed_warning": early_vs_warning,
        },
        "final_segment": {
            "max_abs_vertical_speed_mps": final_vs,
            "min_vertical_speed_mps": final.get("min_vertical_speed_mps"),
            "min_ias_kt": final.get("min_ias_kt"),
            "max_ias_kt": final.get("max_ias_kt"),
        },
        "lateral_guidance_arbitration": lateral_guidance,
    }


def _select_scenario_pairs(
    scenarios: list[dict[str, Any]],
    *,
    start: int,
    limit: int,
    only_scenario_name: list[str] | None = None,
) -> tuple[list[tuple[int, dict[str, Any]]], list[str]]:
    requested_names = [str(name) for name in (only_scenario_name or [])]
    if requested_names:
        if len(set(requested_names)) != len(requested_names):
            raise ValueError("--only-scenario-name cannot repeat a scenario name")
        indexed_by_name: dict[str, tuple[int, dict[str, Any]]] = {}
        for index, scenario in enumerate(scenarios):
            name = str(scenario.get("name", ""))
            if not name:
                raise ValueError(f"scenario at index {index} is missing a name")
            if name in indexed_by_name:
                raise ValueError(f"scenario catalog contains duplicate name: {name}")
            indexed_by_name[name] = (index, scenario)
        missing = [name for name in requested_names if name not in indexed_by_name]
        if missing:
            raise ValueError(f"--only-scenario-name is not in the catalog: {', '.join(missing)}")
        selected_pairs = [indexed_by_name[name] for name in requested_names]
    else:
        upper = start + limit if limit > 0 else None
        selected_pairs = list(enumerate(scenarios[start:upper], start=start))
    return selected_pairs, requested_names


def run_sweep(args: argparse.Namespace) -> dict[str, Any]:
    scenarios = load_scenarios(Path(args.scenarios))
    selected_pairs, requested_names = _select_scenario_pairs(
        scenarios,
        start=args.start,
        limit=args.limit,
        only_scenario_name=getattr(args, "only_scenario_name", None),
    )
    selected = [scenario for _, scenario in selected_pairs]
    out_dir = Path(args.out_dir) if args.out_dir else ROOT / "runs" / "sweeps" / f"pid_candidate_sweep_{datetime.now():%Y%m%d_%H%M%S}"
    out_dir.mkdir(parents=True, exist_ok=True)
    reference_policy_path = Path(args.reference_policy) if getattr(args, "reference_policy", "") else None
    reference_policy = load_reference_policy(reference_policy_path)

    profiles = _select_profiles(
        _load_profiles(Path(args.profiles)),
        getattr(args, "only_profile", None),
    )
    base_profile = next((profile for profile in profiles if profile["name"] == args.base_profile), profiles[0])
    profiles = _materialize_profiles(profiles, base_profile, out_dir)
    base_profile = next((profile for profile in profiles if profile["name"] == args.base_profile), profiles[0])

    large_offset_profiles: list[dict[str, Any]] | None = None
    large_offset_base_profile: dict[str, Any] | None = None
    large_offset_routing_enabled = _large_offset_routing_enabled(args)
    if large_offset_routing_enabled:
        large_offset_profiles = _select_profiles(
            _load_profiles(Path(args.large_offset_profiles)),
            getattr(args, "only_profile", None),
        )
        large_offset_base_profile = next(
            (profile for profile in large_offset_profiles if profile["name"] == args.base_profile),
            large_offset_profiles[0],
        )
        large_offset_profiles = _materialize_profiles(
            large_offset_profiles,
            large_offset_base_profile,
            out_dir,
            subdir="profile_configs_large_offset",
        )
        large_offset_base_profile = next(
            (profile for profile in large_offset_profiles if profile["name"] == args.base_profile),
            large_offset_profiles[0],
        )
    rows: list[dict[str, Any]] = []
    shadow_advisory = _maybe_build_shadow_advisory(args, selected, out_dir)

    for scenario_index, scenario in selected_pairs:
        scenario_name = str(scenario.get("name", f"scenario_{scenario_index:04d}"))
        scenario_file = out_dir / "scenario_inputs" / f"{scenario_index:04d}_{scenario_name}.json"
        _single_scenario_file(scenario, scenario_file)
        candidate_results: list[dict[str, Any]] = []
        scenario_uses_large_offset_profiles = _uses_large_offset_profiles(scenario, args, large_offset_profiles)
        scenario_profiles = large_offset_profiles if scenario_uses_large_offset_profiles and large_offset_profiles else profiles
        scenario_base_profile = large_offset_base_profile if scenario_uses_large_offset_profiles and large_offset_base_profile else base_profile
        replica_count = max(int(getattr(args, "replicates", 1)), 1)
        required_accepted_replicas = int(getattr(args, "min_accepted_replicas", 0))
        if required_accepted_replicas <= 0:
            required_accepted_replicas = replica_count
        configured_screening_replicas = int(getattr(args, "screening_replicates", 0))
        screening_replica_count = (
            replica_count
            if configured_screening_replicas <= 0
            else min(max(configured_screening_replicas, 1), replica_count)
        )
        reproducibility = execution_contract(
            scenario,
            {"scenario": scenario},
            scenario_fault_payload(scenario),
        )
        required_replica_count = 3 if reproducibility["replica_validation_required"] else 1
        replica_policy_satisfied = replica_count >= required_replica_count
        scenario_diagnostic_only = _scenario_is_diagnostic_only(
            scenario,
            skip_fault_profile=bool(getattr(args, "skip_fault_profile", False)),
        )
        full_safety_replica_series = (
            _requires_full_safety_replica_series(scenario)
            or bool(getattr(args, "complete_diagnostic_replica_series", False))
        )
        interleave_profiles_by_replica = bool(
            getattr(args, "interleave_profiles_by_replica", False)
        )
        if interleave_profiles_by_replica and not full_safety_replica_series:
            raise ValueError(
                "--interleave-profiles-by-replica requires --complete-diagnostic-replica-series"
            )
        def run_scored_replica(
            profile: dict[str, Any],
            profile_out_dir: Path,
            replica_index: int,
        ) -> dict[str, Any]:
            replica_out_dir = (
                profile_out_dir
                if replica_count == 1
                else profile_out_dir / f"replica_{replica_index:02d}"
            )
            collect_result = _run_collect(scenario_file, profile, replica_out_dir, args)
            try:
                scored = _score_collection(
                    replica_out_dir,
                    Path(profile["config"]),
                    scenario_name,
                    require_strict_tz=bool(getattr(args, "require_strict_tz", False)),
                    reference_policy=reference_policy,
                )
            except Exception as exc:
                scored = {
                    "quality": None,
                    "score": None,
                    "telemetry_jsonl": None,
                    "score_error": f"{type(exc).__name__}: {exc}",
                }
            return _with_pid_tuning_diagnosis({
                "profile": profile["name"],
                "config": _relative(profile["config"]),
                "generated_from": profile.get("generated_from"),
                "replica_index": replica_index,
                **collect_result,
                **scored,
            })

        interleaved_replicas: dict[str, list[dict[str, Any]]] | None = None
        if interleave_profiles_by_replica and not args.dry_run:
            # Keep signed diagnostic arms time-local in a nondeterministic simulator.
            interleaved_replicas = {str(profile["name"]): [] for profile in scenario_profiles}
            for replica_index in range(1, screening_replica_count + 1):
                for profile in scenario_profiles:
                    profile_out_dir = out_dir / "runs" / profile["name"] / f"{scenario_index:04d}_{scenario_name}"
                    interleaved_replicas[str(profile["name"])].append(
                        run_scored_replica(profile, profile_out_dir, replica_index)
                    )

        for profile in scenario_profiles:
            profile_out_dir = out_dir / "runs" / profile["name"] / f"{scenario_index:04d}_{scenario_name}"
            if args.dry_run:
                collect_result = _run_collect(scenario_file, profile, profile_out_dir, args)
                candidate_results.append(
                    {
                        "profile": profile["name"],
                        "config": _relative(profile["config"]),
                        "generated_from": profile.get("generated_from"),
                        **collect_result,
                        "dry_run": True,
                        "score": None,
                        "quality": None,
                        "replica_summary": {
                            "requested": replica_count,
                            "completed": 0,
                            "accepted": 0,
                            "required_accepted": required_accepted_replicas,
                            "eligible_for_training": False,
                            "training_eligibility_reason": "diagnostic_only"
                            if scenario_diagnostic_only or profile["diagnostic_only"]
                            else "dry_run",
                            "dry_run": True,
                        },
                    }
                )
                continue

            replicas = (
                []
                if interleaved_replicas is None
                else interleaved_replicas[str(profile["name"])]
            )
            screening_early_stop_reason: str | None = None
            for replica_index in ([] if interleaved_replicas is not None else range(1, screening_replica_count + 1)):
                replicas.append(run_scored_replica(profile, profile_out_dir, replica_index))
                if not full_safety_replica_series and not _replica_acceptance_still_possible(
                    replicas,
                    requested_replicas=screening_replica_count,
                    min_accepted_replicas=min(required_accepted_replicas, screening_replica_count),
                    requires_reference_agreement=bool(profile["requires_reference_agreement"]),
                ):
                    screening_early_stop_reason = "required_accepted_replicas_unreachable"
                    break
            screening_only = screening_replica_count < replica_count
            candidate = _with_pid_tuning_diagnosis(
                _aggregate_replica_candidate(
                    replicas,
                    min_accepted_replicas=min(required_accepted_replicas, screening_replica_count),
                    training_eligible=(
                        not screening_only
                        and not (scenario_diagnostic_only or profile["diagnostic_only"])
                    ),
                    requires_reference_agreement=bool(profile["requires_reference_agreement"]),
                    requested_replicas=screening_replica_count,
                    early_stop_reason=screening_early_stop_reason,
                )
            )
            candidate["screening_only"] = screening_only
            candidate_results.append(candidate)

        if not args.dry_run and screening_replica_count < replica_count:
            screening_best, _ = _choose_best_candidate(
                candidate_results,
                getattr(args, "selection_policy", "accepted_then_score"),
                include_screening=True,
            )
            if screening_best is not None:
                selected_profile = next(
                    profile
                    for profile in scenario_profiles
                    if profile["name"] == screening_best["profile"]
                )
                selected_index = next(
                    index
                    for index, candidate in enumerate(candidate_results)
                    if candidate["profile"] == selected_profile["name"]
                )
                selected_out_dir = (
                    out_dir / "runs" / selected_profile["name"] / f"{scenario_index:04d}_{scenario_name}"
                )
                validation_replicas = list(screening_best.get("replicas", []))
                validation_early_stop_reason: str | None = None
                for replica_index in range(screening_replica_count + 1, replica_count + 1):
                    validation_replicas.append(
                        run_scored_replica(selected_profile, selected_out_dir, replica_index)
                    )
                    if not full_safety_replica_series and not _replica_acceptance_still_possible(
                        validation_replicas,
                        requested_replicas=replica_count,
                        min_accepted_replicas=required_accepted_replicas,
                        requires_reference_agreement=bool(selected_profile["requires_reference_agreement"]),
                    ):
                        validation_early_stop_reason = "required_accepted_replicas_unreachable"
                        break
                validated = _with_pid_tuning_diagnosis(
                    _aggregate_replica_candidate(
                        validation_replicas,
                        min_accepted_replicas=required_accepted_replicas,
                        training_eligible=not (
                            scenario_diagnostic_only or selected_profile["diagnostic_only"]
                        ),
                        requires_reference_agreement=bool(selected_profile["requires_reference_agreement"]),
                        requested_replicas=replica_count,
                        early_stop_reason=validation_early_stop_reason,
                    )
                )
                validated["screening_only"] = False
                candidate_results[selected_index] = validated
                for index, candidate in enumerate(candidate_results):
                    if index == selected_index:
                        continue
                    candidate["screening_only"] = True
                    summary = candidate.get("replica_summary")
                    if isinstance(summary, dict):
                        summary["eligible_for_training"] = False
                        summary["training_eligibility_reason"] = "screening_only"
                    quality = candidate.get("quality")
                    if isinstance(quality, dict):
                        quality["accepted"] = False

        best, selection_policy = _choose_best_candidate(
            candidate_results,
            getattr(args, "selection_policy", "accepted_then_score"),
        )
        best_config = None
        if best:
            best_config = Path(best["config"])
            if not best_config.is_absolute():
                best_config = ROOT / best_config
        best_quality_accepted = bool(
            best
            and best.get("quality")
            and best["quality"].get("accepted") is True
            and replica_policy_satisfied
        )
        best_training_eligible = bool(
            best_quality_accepted
            and best
            and isinstance(best.get("replica_summary"), dict)
            and best["replica_summary"].get("eligible_for_training") is True
        )
        row = {
            "scenario": _scenario_conditions(scenario),
            "candidate_results": candidate_results,
            "best_profile": None if best is None else best["profile"],
            "best_score": None if best is None else best["score"]["score"],
            "selection_policy": selection_policy,
            "profile_routing": "large_offset" if scenario_uses_large_offset_profiles else "standard",
            "profile_manifest": _relative(Path(args.large_offset_profiles if scenario_uses_large_offset_profiles else args.profiles)),
            "large_offset_profile_threshold_nm": args.large_offset_profile_threshold_nm,
            "best_quality_accepted": best_quality_accepted,
            "usable_for_supervised_training": best_training_eligible,
            "label_quality": (
                "accepted"
                if best_training_eligible
                else "diagnostic_only"
                if scenario_diagnostic_only or (best and best.get("replica_summary", {}).get("training_eligibility_reason") == "diagnostic_only")
                else "replica_policy_unsatisfied"
                if not replica_policy_satisfied
                else selection_policy
            ),
            "reproducibility": {
                **reproducibility,
                "replicas_requested": replica_count,
                "replicas_required_for_label": required_replica_count,
                "replica_policy_satisfied": replica_policy_satisfied,
                "screening_replicas": screening_replica_count,
                "validation_replicas_after_screening": replica_count - screening_replica_count,
            },
            "best_quality_features": _best_quality_features(best, selection_policy),
            "best_pid_corrections": {}
            if not best_training_eligible or best is None or best_config is None
            else _profile_delta(Path(scenario_base_profile["config"]), best_config),
        }
        rows.append(row)
        _write_jsonl(out_dir / "best_pid_corrections_dataset.jsonl", rows)

    profile_results_path = out_dir / "profile_results.json"
    _write_json(profile_results_path, rows)

    shadow_comparison = None
    if shadow_advisory and not getattr(args, "no_shadow_compare", False):
        advisory_path = ROOT / shadow_advisory["advisory_jsonl"]
        if not advisory_path.exists():
            advisory_path = Path(shadow_advisory["advisory_jsonl"])
        shadow_comparison = compare_advisory_to_sweep(
            advisory_jsonl=advisory_path,
            profile_results_json=profile_results_path,
            out_dir=advisory_path.parent / "comparison",
        )

    manifest = {
        "created_at": datetime.now().isoformat(),
        "scenarios": _relative(Path(args.scenarios)),
        "profiles": _relative(Path(args.profiles)),
        "large_offset_profile_routing": {
            "enabled": large_offset_routing_enabled,
            "profiles": _relative(Path(args.large_offset_profiles)) if str(args.large_offset_profiles or "") else None,
            "threshold_nm": args.large_offset_profile_threshold_nm,
        },
        "base_profile": base_profile["name"],
        "start": args.start,
        "limit": args.limit,
        "only_scenario_name": requested_names,
        "count": len(selected),
        "replicates": max(int(getattr(args, "replicates", 1)), 1),
        "screening_replicates": (
            max(1, min(
                int(getattr(args, "screening_replicates", 0)),
                max(int(getattr(args, "replicates", 1)), 1),
            ))
            if int(getattr(args, "screening_replicates", 0)) > 0
            else max(int(getattr(args, "replicates", 1)), 1)
        ),
        "min_accepted_replicas": (
            int(getattr(args, "min_accepted_replicas", 0))
            if int(getattr(args, "min_accepted_replicas", 0)) > 0
            else max(int(getattr(args, "replicates", 1)), 1)
        ),
        "require_strict_tz": bool(getattr(args, "require_strict_tz", False)),
        "reference_policy": reference_policy,
        "fault_profile_skipped": bool(getattr(args, "skip_fault_profile", False)),
        "dry_run": args.dry_run,
        "defer_fault_profile_until_post_spawn": bool(
            getattr(args, "defer_fault_profile_until_post_spawn", False)
        ),
        "post_spawn_precheck": args.post_spawn_precheck,
        "post_spawn_retries": args.post_spawn_retries,
        "post_spawn_max_lateral_offset_error_m": getattr(
            args,
            "post_spawn_max_lateral_offset_error_m",
            85.0,
        ),
        "early_reject": {
            "after_s": args.early_reject_after_s,
            "min_distance_m": args.early_reject_min_distance_m,
            "max_distance_m": getattr(args, "early_reject_max_distance_m", 0.0),
            "max_abs_hdef": args.early_reject_max_abs_hdef,
            "max_abs_gerr_m": args.early_reject_max_abs_gerr_m,
            "min_ias_mps": args.early_reject_min_ias_mps,
            "max_ias_mps": args.early_reject_max_ias_mps,
            "max_abs_vs_mps": args.early_reject_max_abs_vs_mps,
            "max_abs_latdev_m": getattr(args, "early_reject_max_abs_latdev_m", 0.0),
            "large_lateral_min_start_m": args.early_reject_large_lateral_min_start_m,
            "large_lateral_min_progress_ratio": args.early_reject_large_lateral_min_progress_ratio,
        },
        "midcourse_reject": {
            "after_s": args.midcourse_reject_after_s,
            "min_distance_m": args.midcourse_reject_min_distance_m,
            "max_distance_m": args.midcourse_reject_max_distance_m,
            "max_abs_latdev_m": args.midcourse_reject_max_abs_latdev_m,
            "max_abs_heading_error_deg": args.midcourse_reject_max_abs_heading_error_deg,
            "max_abs_gerr_m": args.midcourse_reject_max_abs_gerr_m,
            "min_gerr_m": args.midcourse_reject_min_gerr_m,
            "max_gerr_m": args.midcourse_reject_max_gerr_m,
            "min_ias_mps": args.midcourse_reject_min_ias_mps,
            "max_ias_mps": args.midcourse_reject_max_ias_mps,
            "min_vs_mps": args.midcourse_reject_min_vs_mps,
            "max_vs_mps": args.midcourse_reject_max_vs_mps,
            "max_abs_vs_mps": args.midcourse_reject_max_abs_vs_mps,
            "max_abs_pitch_cmd_deg": args.midcourse_reject_max_abs_pitch_cmd_deg,
            "max_abs_roll_cmd_deg": args.midcourse_reject_max_abs_roll_cmd_deg,
            "parallel_max_distance_m": getattr(args, "midcourse_reject_parallel_max_distance_m", 0.0),
            "parallel_min_abs_latdev_m": getattr(args, "midcourse_reject_parallel_min_abs_latdev_m", 0.0),
            "parallel_max_abs_heading_error_deg": getattr(
                args,
                "midcourse_reject_parallel_max_abs_heading_error_deg",
                0.0,
            ),
        },
        "health_check": {
            "after_s": args.health_check_after_s,
            "min_distance_m": args.health_check_min_distance_m,
            "max_abs_hdef": args.health_check_max_abs_hdef,
            "max_abs_gerr_m": args.health_check_max_abs_gerr_m,
            "min_ias_mps": args.health_check_min_ias_mps,
            "max_ias_mps": args.health_check_max_ias_mps,
            "max_abs_vs_mps": args.health_check_max_abs_vs_mps,
        },
        "vertical_oscillation_gate": _vertical_oscillation_gate_config(args),
        "shadow_advisory": shadow_advisory,
        "shadow_comparison": shadow_comparison,
        "out_dir": _relative(out_dir),
    }
    _write_json(out_dir / "manifest.json", manifest)
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Run PID profile sweeps and save best corrections for neural-PID training.")
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--profiles", default=str(DEFAULT_PROFILES))
    parser.add_argument("--large-offset-profiles", default=str(DEFAULT_LARGE_OFFSET_PROFILES))
    parser.add_argument("--large-offset-profile-threshold-nm", type=float, default=0.6)
    parser.add_argument("--disable-large-offset-profile-routing", action="store_true")
    parser.add_argument("--base-profile", default="pid_v2_accepted")
    parser.add_argument(
        "--only-profile",
        action="append",
        default=[],
        help="Run only this exact named profile. Repeat only for an intentional bounded comparison.",
    )
    parser.add_argument(
        "--selection-policy",
        choices=["accepted_then_score", "accepted_then_objective"],
        default="accepted_then_score",
        help="How to choose the best PID candidate. Objective mode uses the offline neural-PID/PPO total_loss among accepted candidates.",
    )
    parser.add_argument(
        "--require-strict-tz",
        action="store_true",
        help="Use strict tz_acceptance.accepted, rather than generic collection quality, for candidate selection and dataset eligibility.",
    )
    parser.add_argument(
        "--reference-policy",
        default="",
        help="Optional immutable JSON policy for RA100 ILS measurement/admission; defaults to legacy 0.5-dot policy.",
    )
    parser.add_argument("--out-dir", default="")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--limit", type=int, default=1)
    parser.add_argument(
        "--only-scenario-name",
        action="append",
        default=[],
        help="Select this exact unique catalog scenario name instead of relying on positional --start/--limit.",
    )
    parser.add_argument(
        "--replicates",
        type=int,
        default=1,
        help="Live repetitions per scenario/profile. Use 3 for fault labels so one lucky X-Plane trajectory is never a training label.",
    )
    parser.add_argument(
        "--screening-replicates",
        type=int,
        default=0,
        help="Replicas per candidate before validating only the screening winner; 0 validates every candidate directly.",
    )
    parser.add_argument(
        "--min-accepted-replicas",
        type=int,
        default=0,
        help="Required accepted replicas for a training-eligible candidate; 0 means every requested replica.",
    )
    parser.add_argument(
        "--complete-diagnostic-replica-series",
        action="store_true",
        help=(
            "Diagnostic only: do not stop a requested replica series after generic approach "
            "acceptance becomes unreachable. It never makes a diagnostic run training-eligible."
        ),
    )
    parser.add_argument(
        "--interleave-profiles-by-replica",
        action="store_true",
        help=(
            "Diagnostic only: execute each replica across profiles in manifest order before "
            "the next replica, preserving time-local A/B/zero comparison. Requires a complete diagnostic series."
        ),
    )
    parser.add_argument("--max-seconds", type=float, default=430.0)
    parser.add_argument(
        "--development-sim-speed",
        type=int,
        choices=(1, 2, 4),
        default=2,
        help="Simulation speed for the distant approach; strict acceptance wrappers require 1x.",
    )
    parser.add_argument("--first-telemetry-timeout-s", type=float, default=20.0)
    parser.add_argument("--stop-after-threshold-s", type=float, default=45.0)
    parser.add_argument("--stop-after-wow-s", type=float, default=12.0)
    parser.add_argument(
        "--stop-after-system-id-complete-s",
        type=float,
        default=-1.0,
        help="Diagnostic only: stop after this post-pulse tail; negative keeps the ordinary approach endpoint.",
    )
    parser.add_argument("--min-stop-after-spawn-s", type=float, default=120.0)
    parser.add_argument("--abort-roll-deg", type=float, default=18.0)
    parser.add_argument("--abort-vs-mps", type=float, default=24.0)
    parser.add_argument(
        "--defer-fault-profile-until-post-spawn",
        action="store_true",
        help="Keep scenario faults clear for teleport and post-spawn validation, then enable them immediately before the PID episode.",
    )
    parser.add_argument(
        "--skip-fault-profile",
        action="store_true",
        help="Diagnostic A/B only: keep the scenario spawn/weather but do not inject its fault profile; output is never a fault label.",
    )
    parser.add_argument(
        "--post-spawn-precheck",
        action="store_true",
        default=True,
        help="Validate post-spawn energy before arming the PID (default).",
    )
    parser.add_argument(
        "--no-post-spawn-precheck",
        action="store_false",
        dest="post_spawn_precheck",
        help="Disable the post-spawn quality gate for a deliberate transport diagnostic only.",
    )
    parser.add_argument(
        "--post-spawn-retries",
        type=int,
        default=1,
        help="Fresh-spawn retries after a failed post-spawn precheck (default: 1).",
    )
    parser.add_argument("--post-spawn-probe-timeout-s", type=float, default=4.0)
    parser.add_argument("--post-spawn-probe-min-packets", type=int, default=3)
    parser.add_argument("--post-spawn-max-ias-error-kt", type=float, default=35.0)
    parser.add_argument("--post-spawn-min-ias-kt", type=float, default=110.0)
    parser.add_argument("--post-spawn-max-abs-vs-mps", type=float, default=5.0)
    # Keep the sweep precheck aligned with the collection runner. X-Plane can
    # briefly overshoot the +6 deg spawn trim while rebuilding the flight model.
    parser.add_argument("--post-spawn-max-abs-pitch-deg", type=float, default=10.0)
    parser.add_argument("--post-spawn-max-distance-error-m", type=float, default=2500.0)
    parser.add_argument("--post-spawn-stability-tail-packets", type=int, default=12)
    parser.add_argument("--post-spawn-tail-max-ias-error-kt", type=float, default=0.0)
    parser.add_argument("--post-spawn-tail-max-abs-vs-mps", type=float, default=4.5)
    parser.add_argument("--post-spawn-max-lateral-offset-error-m", type=float, default=85.0)
    parser.add_argument("--early-reject-after-s", type=float, default=-1.0, help="Enable quality-based early rejection after this many seconds from spawn; <=0 disables it.")
    parser.add_argument("--early-reject-min-distance-m", type=float, default=3000.0, help="Only early-reject while at least this far from threshold.")
    parser.add_argument("--early-reject-max-distance-m", type=float, default=0.0, help="Only early-reject at or closer than this distance from threshold; <=0 leaves the far end unbounded.")
    parser.add_argument("--early-reject-max-abs-hdef", type=float, default=0.0, help="Reject if |hdef| in localizer dots reaches this value; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-abs-gerr-m", type=float, default=0.0, help="Reject if |geometric error| reaches this many meters; <=0 disables this gate.")
    parser.add_argument("--early-reject-min-ias-mps", type=float, default=0.0, help="Reject if logged IAS falls to this m/s or lower; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-ias-mps", type=float, default=0.0, help="Reject if logged IAS rises to this m/s or higher; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-abs-vs-mps", type=float, default=0.0, help="Reject if |vertical speed| reaches this m/s; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-abs-latdev-m", type=float, default=0.0, help="Reject if |XTE/lateral deviation| reaches this many meters; <=0 disables this gate.")
    parser.add_argument("--early-reject-large-lateral-min-start-m", type=float, default=0.0)
    parser.add_argument("--early-reject-large-lateral-min-progress-ratio", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-after-s", type=float, default=-1.0, help="Enable mid-course trend rejection after this many seconds from spawn; <=0 disables it.")
    parser.add_argument("--midcourse-reject-min-distance-m", type=float, default=2500.0)
    parser.add_argument("--midcourse-reject-max-distance-m", type=float, default=9000.0)
    parser.add_argument("--midcourse-reject-max-abs-latdev-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-heading-error-deg", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-gerr-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-min-gerr-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-gerr-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-min-ias-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-ias-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-min-vs-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-vs-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-vs-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-pitch-cmd-deg", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-roll-cmd-deg", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-parallel-max-distance-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-parallel-min-abs-latdev-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-parallel-max-abs-heading-error-deg", type=float, default=0.0)
    parser.add_argument("--health-check-after-s", type=float, default=60.0, help="Write a non-stopping early health snapshot after this many seconds; <=0 disables it.")
    parser.add_argument("--health-check-min-distance-m", type=float, default=2500.0)
    parser.add_argument("--health-check-max-abs-hdef", type=float, default=1.2)
    parser.add_argument("--health-check-max-abs-gerr-m", type=float, default=85.0)
    parser.add_argument("--health-check-min-ias-mps", type=float, default=58.0)
    parser.add_argument("--health-check-max-ias-mps", type=float, default=92.0)
    parser.add_argument("--health-check-max-abs-vs-mps", type=float, default=14.0)
    parser.add_argument(
        "--vertical-oscillation-window-s",
        type=float,
        default=30.0,
        help="Recent telemetry window for the vertical-hunting gate; <=0 disables it.",
    )
    parser.add_argument("--vertical-oscillation-min-pitch-peak-to-peak-deg", type=float, default=2.0)
    parser.add_argument("--vertical-oscillation-min-pitch-command-peak-to-peak-deg", type=float, default=3.0)
    parser.add_argument("--vertical-oscillation-min-turn-delta-deg", type=float, default=0.25)
    parser.add_argument("--vertical-oscillation-min-direction-reversals", type=int, default=3)
    parser.add_argument("--shadow-model", default="", help="Optional neural-PID model.json to log advisory predictions before the sweep.")
    parser.add_argument("--shadow-out-dir", default="", help="Optional shadow advisory root directory. Defaults to <out-dir>/shadow_advisory.")
    parser.add_argument("--shadow-run-id", default="", help="Optional run id for the shadow advisory directory.")
    parser.add_argument("--no-shadow-compare", action="store_true", help="Skip automatic advisory-vs-sweep comparison after profile_results.json is written.")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    print(json.dumps(run_sweep(args), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
