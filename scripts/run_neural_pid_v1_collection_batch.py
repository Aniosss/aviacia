from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.probe_xppython_telemetry import default_telemetry_port, probe as probe_xppython_telemetry  # noqa: E402


DEFAULT_SCENARIOS = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_next_batch_scenarios.json"
DEFAULT_PROFILES = ROOT / "config" / "pid_profiles" / "step3_pid_profile_manifest.json"
DEFAULT_LARGE_OFFSET_PROFILES = ROOT / "config" / "pid_profiles" / "step3_wind_large_lateral_0019_repair_manifest.json"
DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_control_degradation_large_offset_manifest.json"
)
DEFAULT_SENSOR_PROFILES = ROOT / "config" / "pid_profiles" / "step3_sensor_bias_vertical_manifest.json"
DEFAULT_SENSOR_LARGE_OFFSET_PROFILES = ROOT / "config" / "pid_profiles" / "step3_sensor_large_offset_phase_shaped_manifest.json"
DEFAULT_SENSOR_CONTROL_DEGRADATION_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_sensor_control_degradation_lateral_manifest.json"
)
DEFAULT_LOC_INVALID_PROFILES = ROOT / "config" / "pid_profiles" / "step3_holdout0003_loc_invalid_latched_geometry_manifest.json"
DEFAULT_CLEAN_ILS_REFERENCE_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_clean_ils_reference_manifest.json"
)
DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_clean_strict_screen_manifest.json"
)
DEFAULT_WEATHER_FINAL_AXIS_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_weather_final_axis_repair_manifest.json"
)
DEFAULT_ENGINE_STAB_WIND_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_engine_stab_wind_near_parallel_repair_manifest.json"
)
DEFAULT_GEAR_WIND_PROFILES = ROOT / "config" / "pid_profiles" / "gear_v90_cap50_candidate_manifest.json"
DEFAULT_STABILIZER_BIAS_PROFILES = ROOT / "config" / "pid_profiles" / "step3_stabilizer_bias_manifest.json"


def _hidden_console_creationflags() -> int:
    """Keep an inner collector from allocating a transient Windows console."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Hide the child process window without changing the caller's terminal."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Use pythonw for inner jobs so a fullscreen simulator stays undisturbed."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable
DEFAULT_STABILIZER_LARGE_OFFSET_PROFILES = (
    ROOT / "config" / "pid_profiles" / "step3_stabilizer_large_offset_manifest.json"
)
DEFAULT_SHADOW_MODEL = ROOT / "models" / "neural_pid_tuner_v1_multihead" / "model.json"
DEFAULT_OUT_ROOT = ROOT / "runs" / "sweeps"
DEFAULT_PROBE_PORT = default_telemetry_port()
SENSOR_PROFILE_FAULTS = {"sensor_bias", "sensor_noise", "loc_bias", "gs_bias"}
CONTROL_DEGRADATION_PROFILE_FAULTS = {"control_degradation"}
LOC_INVALID_PROFILE_FAULTS = {"loc_invalid"}
ENGINE_STAB_WIND_PROFILE_FAULTS = {"engine_asymmetry", "stabilizer_bias"}
GEAR_WIND_PROFILE_FAULTS = {"gear_misconfig"}
GEAR_WIND_MIDCOURSE_MIN_GERR_M = -30.0
GEAR_WIND_MIDCOURSE_MAX_ABS_VS_MPS = 7.0
GEAR_WIND_MIDCOURSE_MAX_DISTANCE_M = 9500.0
GEAR_WIND_POST_SPAWN_MAX_IAS_ERROR_KT = 12.0
GEAR_WIND_POST_SPAWN_TAIL_MAX_IAS_ERROR_KT = 8.0
GEAR_WIND_POST_SPAWN_TAIL_MAX_ABS_VS_MPS = 4.5
STABILIZER_BIAS_PROFILE_FAULTS = {"stabilizer_bias"}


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


def _load_scenario_count(path: Path) -> int:
    payload = _read_json(path)
    if isinstance(payload, list):
        return sum(1 for item in payload if isinstance(item, dict))
    if isinstance(payload, dict) and isinstance(payload.get("scenarios"), list):
        return sum(1 for item in payload["scenarios"] if isinstance(item, dict))
    if isinstance(payload, dict):
        return 1
    raise ValueError(f"Unsupported scenario JSON shape: {path}")


def _load_scenarios(path: Path) -> list[dict[str, Any]]:
    payload = _read_json(path)
    if isinstance(payload, list):
        return [item for item in payload if isinstance(item, dict)]
    if isinstance(payload, dict) and isinstance(payload.get("scenarios"), list):
        return [item for item in payload["scenarios"] if isinstance(item, dict)]
    if isinstance(payload, dict):
        return [payload]
    raise ValueError(f"Unsupported scenario JSON shape: {path}")


def _scenario_faults_enabled(scenario: dict[str, Any]) -> set[str]:
    faults: set[str] = set()
    raw_faults = scenario.get("faults")
    if isinstance(raw_faults, dict) and isinstance(raw_faults.get("enabled"), list):
        faults.update(str(item) for item in raw_faults["enabled"])
    if isinstance(scenario.get("faults_enabled"), list):
        faults.update(str(item) for item in scenario["faults_enabled"])
    fault_category = scenario.get("fault_category")
    if isinstance(fault_category, str):
        faults.update(item for item in fault_category.split("+") if item)
    return faults


def _selected_scenarios(path: Path, start: int, limit: int) -> list[dict[str, Any]]:
    scenarios = _load_scenarios(path)
    if limit > 0:
        return scenarios[start : start + limit]
    return scenarios[start:]


def _uses_sensor_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_sensor_profile_routing", False):
        return False
    if not str(getattr(args, "sensor_profiles", "") or ""):
        return False
    if len(selected_scenarios) != 1:
        return False
    return bool(_scenario_faults_enabled(selected_scenarios[0]) & SENSOR_PROFILE_FAULTS)


def _uses_sensor_control_degradation_profiles(
    args: argparse.Namespace,
    selected_scenarios: list[dict[str, Any]],
) -> bool:
    if getattr(args, "disable_sensor_profile_routing", False):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "sensor_control_degradation_profiles", "") or ""):
        return False
    faults = _scenario_faults_enabled(selected_scenarios[0])
    return bool(faults & SENSOR_PROFILE_FAULTS) and bool(faults & CONTROL_DEGRADATION_PROFILE_FAULTS)


def _uses_sensor_large_offset_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_large_offset_profile_routing", False):
        return False
    if not _uses_sensor_profiles(args, selected_scenarios):
        return False
    if not str(getattr(args, "sensor_large_offset_profiles", "") or ""):
        return False
    threshold_nm = max(float(getattr(args, "large_offset_profile_threshold_nm", 0.6)), 0.0)
    return abs(float(selected_scenarios[0].get("lateral_offset_nm") or 0.0)) >= threshold_nm


def _uses_loc_invalid_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "loc_invalid_profiles", str(DEFAULT_LOC_INVALID_PROFILES)) or ""):
        return False
    return bool(_scenario_faults_enabled(selected_scenarios[0]) & LOC_INVALID_PROFILE_FAULTS)


def _uses_engine_stab_wind_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_engine_stab_wind_profile_routing", False):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "engine_stab_wind_profiles", str(DEFAULT_ENGINE_STAB_WIND_PROFILES)) or ""):
        return False
    faults = _scenario_faults_enabled(selected_scenarios[0])
    return ENGINE_STAB_WIND_PROFILE_FAULTS.issubset(faults)


def _uses_gear_wind_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    """Use the validated V90 candidate bank only within its lateral envelope.

    The bank is a candidate set, not a global controller replacement.  A run is
    still eligible for the training dataset only after its own strict replica
    acceptance in ``run_pid_candidate_sweep.py``.
    """
    if getattr(args, "disable_gear_wind_profile_routing", False):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "gear_wind_profiles", str(DEFAULT_GEAR_WIND_PROFILES)) or ""):
        return False
    scenario = selected_scenarios[0]
    if not GEAR_WIND_PROFILE_FAULTS.issubset(_scenario_faults_enabled(scenario)):
        return False
    max_lateral_offset_nm = max(float(getattr(args, "gear_wind_max_lateral_offset_nm", 0.25)), 0.0)
    lateral_offset_nm = abs(float(scenario.get("lateral_offset_nm", 0.0) or 0.0))
    return lateral_offset_nm <= max_lateral_offset_nm


def _uses_stabilizer_bias_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    """Route isolated longitudinal stabilizer bias through its dedicated profile bank."""
    if getattr(args, "disable_stabilizer_bias_profile_routing", False):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "stabilizer_bias_profiles", str(DEFAULT_STABILIZER_BIAS_PROFILES)) or ""):
        return False
    faults = _scenario_faults_enabled(selected_scenarios[0])
    return STABILIZER_BIAS_PROFILE_FAULTS.issubset(faults) and "engine_asymmetry" not in faults


def _uses_stabilizer_large_offset_profiles(
    args: argparse.Namespace,
    selected_scenarios: list[dict[str, Any]],
) -> bool:
    """Route isolated stabilizer cases with a real lateral intercept problem."""
    if getattr(args, "disable_stabilizer_large_offset_profile_routing", False):
        return False
    if not _uses_stabilizer_bias_profiles(args, selected_scenarios):
        return False
    if not str(
        getattr(args, "stabilizer_large_offset_profiles", str(DEFAULT_STABILIZER_LARGE_OFFSET_PROFILES))
        or ""
    ):
        return False
    threshold_nm = max(float(getattr(args, "stabilizer_large_offset_threshold_nm", 0.45)), 0.0)
    return abs(float(selected_scenarios[0].get("lateral_offset_nm") or 0.0)) >= threshold_nm


def _uses_control_degradation_large_offset_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_large_offset_profile_routing", False):
        return False
    if _uses_sensor_large_offset_profiles(args, selected_scenarios):
        return False
    if _uses_loc_invalid_profiles(args, selected_scenarios):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "control_degradation_large_offset_profiles", "") or ""):
        return False
    if not (_scenario_faults_enabled(selected_scenarios[0]) & CONTROL_DEGRADATION_PROFILE_FAULTS):
        return False
    threshold_nm = max(float(getattr(args, "large_offset_profile_threshold_nm", 0.6)), 0.0)
    return abs(float(selected_scenarios[0].get("lateral_offset_nm") or 0.0)) >= threshold_nm


def _uses_clean_vertical_balance_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_clean_vertical_balance_profile_routing", False):
        return False
    if _uses_clean_ils_reference_profiles(args, selected_scenarios):
        return False
    if _uses_weather_final_axis_profiles(args, selected_scenarios):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "clean_vertical_balance_profiles", str(DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES)) or ""):
        return False
    scenario = selected_scenarios[0]
    if _scenario_faults_enabled(scenario):
        return False
    dataset_layer = str(scenario.get("dataset_layer") or "").lower()
    name = str(scenario.get("name") or "").lower()
    clean_layers = {"clean_baseline", "weather_mass_speed_offset"}
    return dataset_layer in clean_layers or "clean" in name or "weather_mass_speed_offset" in name


def _weather_final_axis_score(scenario: dict[str, Any]) -> float:
    weather = scenario.get("weather")
    if not isinstance(weather, dict):
        weather = {}
    wind_speed = float(weather.get("wind_speed_kt") or 0.0)
    gust = float(weather.get("gust_kt") or 0.0)
    lateral_offset = abs(float(scenario.get("lateral_offset_nm") or 0.0))
    intercept_angle = abs(float(scenario.get("intercept_angle_deg") or 0.0))
    initial_speed = float(scenario.get("initial_speed_kt") or 0.0)

    score = 0.0
    score += max(0.0, wind_speed - 8.0) / 4.0
    score += max(0.0, gust - 2.5) / 3.0
    score += max(0.0, lateral_offset - 0.2) / 0.25
    score += max(0.0, intercept_angle - 8.0) / 4.0
    score += max(0.0, initial_speed - 160.0) / 10.0
    return score


def _uses_weather_final_axis_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_weather_final_axis_profile_routing", False):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "weather_final_axis_profiles", str(DEFAULT_WEATHER_FINAL_AXIS_PROFILES)) or ""):
        return False
    scenario = selected_scenarios[0]
    if _scenario_faults_enabled(scenario):
        return False
    dataset_layer = str(scenario.get("dataset_layer") or "").lower()
    name = str(scenario.get("name") or "").lower()
    is_weather_mass_speed = dataset_layer in {
        "weather_mass_speed_offset",
        "weather_mass_speed_offset_refined",
    } or "weather_mass_speed_offset" in name
    if not is_weather_mass_speed:
        return False
    lateral_offset = abs(float(scenario.get("lateral_offset_nm") or 0.0))
    if dataset_layer == "weather_mass_speed_offset_refined" and lateral_offset >= 0.25:
        return True
    if lateral_offset >= 0.3:
        return True
    return _weather_final_axis_score(scenario) >= 1.0


def _uses_clean_ils_reference_profiles(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> bool:
    if getattr(args, "disable_clean_ils_reference_profile_routing", False):
        return False
    if len(selected_scenarios) != 1:
        return False
    if not str(getattr(args, "clean_ils_reference_profiles", str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES)) or ""):
        return False
    scenario = selected_scenarios[0]
    if _scenario_faults_enabled(scenario):
        return False
    dataset_layer = str(scenario.get("dataset_layer") or "").lower()
    name = str(scenario.get("name") or "").lower()
    reference_mode = str(scenario.get("reference_mode") or scenario.get("vertical_reference") or "").lower()
    return (
        dataset_layer in {"manual_clean_reference", "clean_ils_reference", "clean_no_bias"}
        or reference_mode in {"ils", "ils_reference", "clean_ils_reference", "clean_no_bias"}
        or "clean_no_bias" in name
        or "ils_reference" in name
    )


def _effective_profiles_path(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> Path:
    if _uses_sensor_control_degradation_profiles(args, selected_scenarios):
        return Path(
            getattr(
                args,
                "sensor_control_degradation_profiles",
                str(DEFAULT_SENSOR_CONTROL_DEGRADATION_PROFILES),
            )
        )
    if _uses_sensor_profiles(args, selected_scenarios):
        return Path(getattr(args, "sensor_profiles", str(DEFAULT_SENSOR_PROFILES)))
    if _uses_loc_invalid_profiles(args, selected_scenarios):
        return Path(getattr(args, "loc_invalid_profiles", str(DEFAULT_LOC_INVALID_PROFILES)))
    if _uses_engine_stab_wind_profiles(args, selected_scenarios):
        return Path(getattr(args, "engine_stab_wind_profiles", str(DEFAULT_ENGINE_STAB_WIND_PROFILES)))
    if _uses_gear_wind_profiles(args, selected_scenarios):
        return Path(getattr(args, "gear_wind_profiles", str(DEFAULT_GEAR_WIND_PROFILES)))
    if _uses_stabilizer_large_offset_profiles(args, selected_scenarios):
        return Path(
            getattr(args, "stabilizer_large_offset_profiles", str(DEFAULT_STABILIZER_LARGE_OFFSET_PROFILES))
        )
    if _uses_stabilizer_bias_profiles(args, selected_scenarios):
        return Path(getattr(args, "stabilizer_bias_profiles", str(DEFAULT_STABILIZER_BIAS_PROFILES)))
    if _uses_clean_ils_reference_profiles(args, selected_scenarios):
        return Path(getattr(args, "clean_ils_reference_profiles", str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES)))
    if _uses_weather_final_axis_profiles(args, selected_scenarios):
        return Path(getattr(args, "weather_final_axis_profiles", str(DEFAULT_WEATHER_FINAL_AXIS_PROFILES)))
    if _uses_clean_vertical_balance_profiles(args, selected_scenarios):
        return Path(getattr(args, "clean_vertical_balance_profiles", str(DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES)))
    return Path(args.profiles)


def _effective_large_offset_profiles_path(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> Path:
    if _uses_sensor_large_offset_profiles(args, selected_scenarios):
        return Path(getattr(args, "sensor_large_offset_profiles", str(DEFAULT_SENSOR_LARGE_OFFSET_PROFILES)))
    if _uses_loc_invalid_profiles(args, selected_scenarios):
        return Path(getattr(args, "loc_invalid_profiles", str(DEFAULT_LOC_INVALID_PROFILES)))
    if _uses_clean_ils_reference_profiles(args, selected_scenarios):
        return Path(getattr(args, "clean_ils_reference_profiles", str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES)))
    if _uses_control_degradation_large_offset_profiles(args, selected_scenarios):
        return Path(
            getattr(
                args,
                "control_degradation_large_offset_profiles",
                str(DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES),
            )
        )
    return Path(getattr(args, "large_offset_profiles", str(DEFAULT_LARGE_OFFSET_PROFILES)))


def _effective_midcourse_reject_policy(
    args: argparse.Namespace,
    selected_scenarios: list[dict[str, Any]],
) -> dict[str, float]:
    """Tighten only the V90 candidate bank's data-quality gate."""
    policy = {
        "after_s": float(getattr(args, "midcourse_reject_after_s", -1.0)),
        "min_distance_m": float(getattr(args, "midcourse_reject_min_distance_m", 2500.0)),
        "max_distance_m": float(getattr(args, "midcourse_reject_max_distance_m", 9000.0)),
        "max_abs_latdev_m": float(getattr(args, "midcourse_reject_max_abs_latdev_m", 0.0)),
        "max_abs_heading_error_deg": float(getattr(args, "midcourse_reject_max_abs_heading_error_deg", 0.0)),
        "max_abs_gerr_m": float(getattr(args, "midcourse_reject_max_abs_gerr_m", 0.0)),
        "min_gerr_m": float(getattr(args, "midcourse_reject_min_gerr_m", 0.0)),
        "max_gerr_m": float(getattr(args, "midcourse_reject_max_gerr_m", 0.0)),
        "min_ias_mps": float(getattr(args, "midcourse_reject_min_ias_mps", 0.0)),
        "max_ias_mps": float(getattr(args, "midcourse_reject_max_ias_mps", 0.0)),
        "min_vs_mps": float(getattr(args, "midcourse_reject_min_vs_mps", 0.0)),
        "max_vs_mps": float(getattr(args, "midcourse_reject_max_vs_mps", 0.0)),
        "max_abs_vs_mps": float(getattr(args, "midcourse_reject_max_abs_vs_mps", 0.0)),
        "max_abs_pitch_cmd_deg": float(getattr(args, "midcourse_reject_max_abs_pitch_cmd_deg", 0.0)),
        "max_abs_roll_cmd_deg": float(getattr(args, "midcourse_reject_max_abs_roll_cmd_deg", 0.0)),
        "parallel_max_distance_m": float(getattr(args, "midcourse_reject_parallel_max_distance_m", 0.0)),
        "parallel_min_abs_latdev_m": float(getattr(args, "midcourse_reject_parallel_min_abs_latdev_m", 0.0)),
        "parallel_max_abs_heading_error_deg": float(
            getattr(args, "midcourse_reject_parallel_max_abs_heading_error_deg", 0.0)
        ),
    }
    if not _uses_gear_wind_profiles(args, selected_scenarios):
        return policy

    policy["max_distance_m"] = max(policy["max_distance_m"], GEAR_WIND_MIDCOURSE_MAX_DISTANCE_M)
    policy["min_gerr_m"] = (
        min(policy["min_gerr_m"], GEAR_WIND_MIDCOURSE_MIN_GERR_M)
        if policy["min_gerr_m"] < 0.0
        else GEAR_WIND_MIDCOURSE_MIN_GERR_M
    )
    policy["max_abs_vs_mps"] = (
        min(policy["max_abs_vs_mps"], GEAR_WIND_MIDCOURSE_MAX_ABS_VS_MPS)
        if policy["max_abs_vs_mps"] > 0.0
        else GEAR_WIND_MIDCOURSE_MAX_ABS_VS_MPS
    )
    return policy


def _effective_post_spawn_policy(args: argparse.Namespace, selected_scenarios: list[dict[str, Any]]) -> dict[str, float]:
    """Keep V90 candidate comparisons behind a reproducible energy handoff."""
    policy = {
        "max_ias_error_kt": float(getattr(args, "post_spawn_max_ias_error_kt", 35.0)),
        "min_ias_kt": float(getattr(args, "post_spawn_min_ias_kt", 110.0)),
        "max_abs_vs_mps": float(getattr(args, "post_spawn_max_abs_vs_mps", 10.0)),
        "max_distance_error_m": float(getattr(args, "post_spawn_max_distance_error_m", 2500.0)),
        "stability_tail_packets": float(getattr(args, "post_spawn_stability_tail_packets", 12)),
        "tail_max_ias_error_kt": float(getattr(args, "post_spawn_tail_max_ias_error_kt", 0.0)),
        "tail_max_abs_vs_mps": float(getattr(args, "post_spawn_tail_max_abs_vs_mps", 0.0)),
    }
    if not _uses_gear_wind_profiles(args, selected_scenarios):
        return policy

    policy["max_ias_error_kt"] = min(policy["max_ias_error_kt"], GEAR_WIND_POST_SPAWN_MAX_IAS_ERROR_KT)
    configured_tail_ias = policy["tail_max_ias_error_kt"]
    policy["tail_max_ias_error_kt"] = (
        min(configured_tail_ias, GEAR_WIND_POST_SPAWN_TAIL_MAX_IAS_ERROR_KT)
        if configured_tail_ias > 0.0
        else GEAR_WIND_POST_SPAWN_TAIL_MAX_IAS_ERROR_KT
    )
    configured_tail_vs = policy["tail_max_abs_vs_mps"]
    policy["tail_max_abs_vs_mps"] = (
        min(configured_tail_vs, GEAR_WIND_POST_SPAWN_TAIL_MAX_ABS_VS_MPS)
        if configured_tail_vs > 0.0
        else GEAR_WIND_POST_SPAWN_TAIL_MAX_ABS_VS_MPS
    )
    return policy


def _batch_id(start: int, limit: int) -> str:
    return f"neural_pid_v1_batch_{datetime.now():%Y%m%d_%H%M%S}_s{start:03d}_n{limit:02d}"


def build_sweep_command(args: argparse.Namespace, out_dir: Path) -> list[str]:
    selected_scenarios = _selected_scenarios(Path(args.scenarios), args.start, args.limit)
    profiles_path = _effective_profiles_path(args, selected_scenarios)
    large_offset_profiles = _effective_large_offset_profiles_path(args, selected_scenarios)
    large_offset_profile_threshold_nm = getattr(args, "large_offset_profile_threshold_nm", 0.6)
    # A gear case gets its own V88/V90 candidate comparison.  Do not silently
    # replace it with the unrelated generic large-offset bank merely because
    # the spawn happened to have a large lateral displacement.
    gear_wind_profile_routing_used = _uses_gear_wind_profiles(args, selected_scenarios)
    midcourse_reject = _effective_midcourse_reject_policy(args, selected_scenarios)
    post_spawn_policy = _effective_post_spawn_policy(args, selected_scenarios)
    disable_large_offset_profile_routing = bool(
        getattr(args, "disable_large_offset_profile_routing", False) or gear_wind_profile_routing_used
    )
    replicates = max(1, int(getattr(args, "replicates", 3)))
    min_accepted_replicas = max(0, int(getattr(args, "min_accepted_replicas", 0)))
    screening_replicates = min(max(1, int(getattr(args, "screening_replicates", 1))), replicates)
    require_strict_tz = not bool(getattr(args, "allow_non_strict_tz", False))
    command = [
        _background_python_executable(),
        str(ROOT / "scripts" / "run_pid_candidate_sweep.py"),
        "--scenarios",
        str(Path(args.scenarios)),
        "--profiles",
        str(profiles_path),
        "--large-offset-profiles",
        str(large_offset_profiles),
        "--large-offset-profile-threshold-nm",
        str(large_offset_profile_threshold_nm),
        "--out-dir",
        str(out_dir),
        "--start",
        str(args.start),
        "--limit",
        str(args.limit),
        "--replicates",
        str(replicates),
        "--min-accepted-replicas",
        str(min_accepted_replicas),
        "--screening-replicates",
        str(screening_replicates),
        "--max-seconds",
        str(args.max_seconds),
        "--first-telemetry-timeout-s",
        str(args.first_telemetry_timeout_s),
        "--health-check-after-s",
        str(args.health_check_after_s),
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
        "--shadow-model",
        str(Path(args.shadow_model)),
    ]
    if require_strict_tz:
        command.append("--require-strict-tz")
    # Preserve zero retries: candidate sweeps must not silently inherit the
    # collector's default retry policy when the batch declares a single spawn.
    if args.post_spawn_precheck:
        command.extend(["--post-spawn-retries", str(args.post_spawn_retries)])
    if args.post_spawn_precheck:
        command.extend(
            [
                # A fault is an approach condition, not a teleport condition.
                # Validate the common spawned energy state first, then arm the
                # scenario failure immediately before candidate control starts.
                "--defer-fault-profile-until-post-spawn",
                "--post-spawn-precheck",
                "--post-spawn-probe-timeout-s",
                str(getattr(args, "post_spawn_probe_timeout_s", 8.0)),
                "--post-spawn-probe-min-packets",
                str(getattr(args, "post_spawn_probe_min_packets", 6)),
                "--post-spawn-max-ias-error-kt",
                str(post_spawn_policy["max_ias_error_kt"]),
                "--post-spawn-min-ias-kt",
                str(post_spawn_policy["min_ias_kt"]),
                "--post-spawn-max-abs-vs-mps",
                str(post_spawn_policy["max_abs_vs_mps"]),
                "--post-spawn-max-distance-error-m",
                str(post_spawn_policy["max_distance_error_m"]),
                "--post-spawn-stability-tail-packets",
                str(int(post_spawn_policy["stability_tail_packets"])),
                "--post-spawn-tail-max-ias-error-kt",
                str(post_spawn_policy["tail_max_ias_error_kt"]),
                "--post-spawn-tail-max-abs-vs-mps",
                str(post_spawn_policy["tail_max_abs_vs_mps"]),
            ]
        )
    if args.early_reject:
        command.extend(
            [
                "--early-reject-after-s",
                str(args.early_reject_after_s),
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
            ]
        )
    midcourse_reject_after_s = midcourse_reject["after_s"]
    if midcourse_reject_after_s > 0.0:
        command.extend(
            [
                "--midcourse-reject-after-s",
                str(midcourse_reject_after_s),
                "--midcourse-reject-min-distance-m",
                str(midcourse_reject["min_distance_m"]),
                "--midcourse-reject-max-distance-m",
                str(midcourse_reject["max_distance_m"]),
                "--midcourse-reject-max-abs-latdev-m",
                str(midcourse_reject["max_abs_latdev_m"]),
                "--midcourse-reject-max-abs-heading-error-deg",
                str(midcourse_reject["max_abs_heading_error_deg"]),
                "--midcourse-reject-max-abs-gerr-m",
                str(midcourse_reject["max_abs_gerr_m"]),
                "--midcourse-reject-min-gerr-m",
                str(midcourse_reject["min_gerr_m"]),
                "--midcourse-reject-max-gerr-m",
                str(midcourse_reject["max_gerr_m"]),
                "--midcourse-reject-min-ias-mps",
                str(midcourse_reject["min_ias_mps"]),
                "--midcourse-reject-max-ias-mps",
                str(midcourse_reject["max_ias_mps"]),
                "--midcourse-reject-min-vs-mps",
                str(midcourse_reject["min_vs_mps"]),
                "--midcourse-reject-max-vs-mps",
                str(midcourse_reject["max_vs_mps"]),
                "--midcourse-reject-max-abs-vs-mps",
                str(midcourse_reject["max_abs_vs_mps"]),
                "--midcourse-reject-max-abs-pitch-cmd-deg",
                str(midcourse_reject["max_abs_pitch_cmd_deg"]),
                "--midcourse-reject-max-abs-roll-cmd-deg",
                str(midcourse_reject["max_abs_roll_cmd_deg"]),
                "--midcourse-reject-parallel-max-distance-m",
                str(midcourse_reject["parallel_max_distance_m"]),
                "--midcourse-reject-parallel-min-abs-latdev-m",
                str(midcourse_reject["parallel_min_abs_latdev_m"]),
                "--midcourse-reject-parallel-max-abs-heading-error-deg",
                str(midcourse_reject["parallel_max_abs_heading_error_deg"]),
            ]
        )
    if args.dry_run:
        command.append("--dry-run")
    if disable_large_offset_profile_routing:
        command.append("--disable-large-offset-profile-routing")
    return command


def _selected_range(start: int, selected_count: int) -> dict[str, int | None]:
    if selected_count <= 0:
        return {"start": start, "end_exclusive": start, "count": 0}
    return {"start": start, "end_exclusive": start + selected_count, "count": selected_count}


def wait_for_telemetry(args: argparse.Namespace) -> dict[str, Any]:
    attempts: list[dict[str, Any]] = []
    wait_started_at = datetime.now().isoformat()
    deadline = time.monotonic() + max(float(args.wait_timeout_s), 0.0)
    while True:
        probe_result = probe_xppython_telemetry(args.probe_host, args.probe_port, args.probe_timeout_s, args.probe_min_packets)
        attempts.append(
            {
                "attempt": len(attempts) + 1,
                "created_at": datetime.now().isoformat(),
                "ok": bool(probe_result.get("ok")),
                "stage": probe_result.get("stage"),
                "packet_count": probe_result.get("packet_count"),
                "probe": probe_result,
            }
        )
        if probe_result.get("ok") or not args.wait_for_telemetry:
            return {
                "enabled": bool(args.wait_for_telemetry),
                "started_at": wait_started_at,
                "completed_at": datetime.now().isoformat(),
                "attempt_count": len(attempts),
                "ok": bool(probe_result.get("ok")),
                "attempts": attempts,
                "last_probe": probe_result,
            }
        if time.monotonic() >= deadline:
            return {
                "enabled": True,
                "started_at": wait_started_at,
                "completed_at": datetime.now().isoformat(),
                "attempt_count": len(attempts),
                "ok": False,
                "attempts": attempts,
                "last_probe": probe_result,
            }
        time.sleep(max(float(args.wait_interval_s), 0.1))


def run_batch(args: argparse.Namespace) -> dict[str, Any]:
    scenarios_path = Path(args.scenarios)
    selected_scenarios = _selected_scenarios(scenarios_path, args.start, args.limit)
    profiles_path = _effective_profiles_path(args, selected_scenarios)
    requested_profiles_path = Path(args.profiles)
    sensor_profiles_path = Path(getattr(args, "sensor_profiles", str(DEFAULT_SENSOR_PROFILES)))
    sensor_control_degradation_profiles_path = Path(
        getattr(
            args,
            "sensor_control_degradation_profiles",
            str(DEFAULT_SENSOR_CONTROL_DEGRADATION_PROFILES),
        )
    )
    loc_invalid_profiles_path = Path(getattr(args, "loc_invalid_profiles", str(DEFAULT_LOC_INVALID_PROFILES)))
    clean_ils_reference_profiles_path = Path(
        getattr(args, "clean_ils_reference_profiles", str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES))
    )
    clean_vertical_balance_profiles_path = Path(
        getattr(args, "clean_vertical_balance_profiles", str(DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES))
    )
    weather_final_axis_profiles_path = Path(
        getattr(args, "weather_final_axis_profiles", str(DEFAULT_WEATHER_FINAL_AXIS_PROFILES))
    )
    engine_stab_wind_profiles_path = Path(
        getattr(args, "engine_stab_wind_profiles", str(DEFAULT_ENGINE_STAB_WIND_PROFILES))
    )
    gear_wind_profiles_path = Path(getattr(args, "gear_wind_profiles", str(DEFAULT_GEAR_WIND_PROFILES)))
    stabilizer_bias_profiles_path = Path(
        getattr(args, "stabilizer_bias_profiles", str(DEFAULT_STABILIZER_BIAS_PROFILES))
    )
    stabilizer_large_offset_profiles_path = Path(
        getattr(args, "stabilizer_large_offset_profiles", str(DEFAULT_STABILIZER_LARGE_OFFSET_PROFILES))
    )
    sensor_large_offset_profiles_path = Path(
        getattr(args, "sensor_large_offset_profiles", str(DEFAULT_SENSOR_LARGE_OFFSET_PROFILES))
    )
    control_degradation_large_offset_profiles_path = Path(
        getattr(
            args,
            "control_degradation_large_offset_profiles",
            str(DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES),
        )
    )
    sensor_profile_routing_enabled = not getattr(args, "disable_sensor_profile_routing", False)
    sensor_profile_routing_used = _uses_sensor_profiles(args, selected_scenarios)
    sensor_control_degradation_profile_routing_used = _uses_sensor_control_degradation_profiles(
        args,
        selected_scenarios,
    )
    sensor_large_offset_profile_routing_used = _uses_sensor_large_offset_profiles(args, selected_scenarios)
    loc_invalid_profile_routing_used = _uses_loc_invalid_profiles(args, selected_scenarios)
    engine_stab_wind_profile_routing_used = _uses_engine_stab_wind_profiles(args, selected_scenarios)
    gear_wind_profile_routing_used = _uses_gear_wind_profiles(args, selected_scenarios)
    midcourse_reject = _effective_midcourse_reject_policy(args, selected_scenarios)
    post_spawn_policy = _effective_post_spawn_policy(args, selected_scenarios)
    stabilizer_large_offset_profile_routing_used = _uses_stabilizer_large_offset_profiles(
        args, selected_scenarios
    )
    stabilizer_bias_profile_routing_used = _uses_stabilizer_bias_profiles(args, selected_scenarios)
    clean_ils_reference_profile_routing_used = _uses_clean_ils_reference_profiles(args, selected_scenarios)
    weather_final_axis_profile_routing_used = _uses_weather_final_axis_profiles(args, selected_scenarios)
    clean_vertical_balance_profile_routing_used = _uses_clean_vertical_balance_profiles(args, selected_scenarios)
    control_degradation_large_offset_profile_routing_used = _uses_control_degradation_large_offset_profiles(
        args,
        selected_scenarios,
    )
    requested_large_offset_profiles_path = Path(getattr(args, "large_offset_profiles", str(DEFAULT_LARGE_OFFSET_PROFILES)))
    large_offset_profiles_path = _effective_large_offset_profiles_path(args, selected_scenarios)
    large_offset_profile_threshold_nm = getattr(args, "large_offset_profile_threshold_nm", 0.6)
    disable_large_offset_profile_routing = bool(
        getattr(args, "disable_large_offset_profile_routing", False) or gear_wind_profile_routing_used
    )
    shadow_model_path = Path(args.shadow_model)
    out_root = Path(args.out_root)
    batch_id = args.batch_id or _batch_id(args.start, args.limit)
    out_dir = out_root / batch_id
    scenario_count = _load_scenario_count(scenarios_path)
    selected_count = max(0, min(args.limit, scenario_count - args.start)) if args.limit > 0 else max(0, scenario_count - args.start)
    command = build_sweep_command(args, out_dir)
    requested_replicates = max(1, int(getattr(args, "replicates", 3)))
    configured_min_accepted_replicas = max(0, int(getattr(args, "min_accepted_replicas", 0)))
    screening_replicates = min(
        max(1, int(getattr(args, "screening_replicates", 1))),
        requested_replicates,
    )
    required_accepted_replicas = (
        requested_replicates
        if configured_min_accepted_replicas == 0
        else min(configured_min_accepted_replicas, requested_replicates)
    )
    require_strict_tz = not bool(getattr(args, "allow_non_strict_tz", False))
    manifest_base = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "status": "running" if not args.dry_run else "dry_run_pending",
        "dry_run": bool(args.dry_run),
        "start": args.start,
        "limit": args.limit,
        "scenario_count": scenario_count,
        "selected_count": selected_count,
        "selected_range": _selected_range(args.start, selected_count),
        "replica_policy": {
            "requested": requested_replicates,
            "required_accepted": required_accepted_replicas,
            "screening_replicas": screening_replicates,
            "validation_replicas_after_screening": requested_replicates - screening_replicates,
            "training_eligible_only_after_all_required_replicas": True,
        },
        "strict_tz_required": require_strict_tz,
        "scenarios": _relative(scenarios_path),
        "requested_profiles": _relative(requested_profiles_path),
        "profiles": _relative(profiles_path),
        "sensor_profile_routing": {
            "enabled": sensor_profile_routing_enabled,
            "used": sensor_profile_routing_used,
            "profiles": _relative(sensor_profiles_path),
            "large_offset_profiles": _relative(sensor_large_offset_profiles_path),
            "large_offset_used": sensor_large_offset_profile_routing_used,
            "faults": sorted(SENSOR_PROFILE_FAULTS),
            "requires_single_scenario_batch": True,
        },
        "combined_sensor_control_profile_routing": {
            "profiles": _relative(sensor_control_degradation_profiles_path),
            "used": sensor_control_degradation_profile_routing_used,
            "faults": sorted(SENSOR_PROFILE_FAULTS | CONTROL_DEGRADATION_PROFILE_FAULTS),
            "requires_single_scenario_batch": True,
        },
        "loc_invalid_profile_routing": {
            "profiles": _relative(loc_invalid_profiles_path),
            "used": loc_invalid_profile_routing_used,
            "faults": sorted(LOC_INVALID_PROFILE_FAULTS),
            "requires_single_scenario_batch": True,
        },
        "engine_stab_wind_profile_routing": {
            "profiles": _relative(engine_stab_wind_profiles_path),
            "used": engine_stab_wind_profile_routing_used,
            "faults": sorted(ENGINE_STAB_WIND_PROFILE_FAULTS),
            "requires_single_scenario_batch": True,
        },
        "gear_wind_profile_routing": {
            "profiles": _relative(gear_wind_profiles_path),
            "used": gear_wind_profile_routing_used,
            "faults": sorted(GEAR_WIND_PROFILE_FAULTS),
            "max_lateral_offset_nm": getattr(args, "gear_wind_max_lateral_offset_nm", 0.25),
            "midcourse_reject": {
                "min_gerr_m": midcourse_reject["min_gerr_m"],
                "max_abs_vs_mps": midcourse_reject["max_abs_vs_mps"],
                "max_distance_m": midcourse_reject["max_distance_m"],
            },
            "post_spawn_energy_handoff": post_spawn_policy,
            "requires_single_scenario_batch": True,
            "acceptance_policy": "candidate_only_until_own_strict_replicas_pass",
        },
        "stabilizer_bias_profile_routing": {
            "profiles": _relative(stabilizer_bias_profiles_path),
            "used": stabilizer_bias_profile_routing_used,
            "faults": sorted(STABILIZER_BIAS_PROFILE_FAULTS),
            "excludes_faults": ["engine_asymmetry"],
            "requires_single_scenario_batch": True,
        },
        "stabilizer_large_offset_profile_routing": {
            "profiles": _relative(stabilizer_large_offset_profiles_path),
            "used": stabilizer_large_offset_profile_routing_used,
            "faults": sorted(STABILIZER_BIAS_PROFILE_FAULTS),
            "excludes_faults": ["engine_asymmetry"],
            "threshold_nm": getattr(args, "stabilizer_large_offset_threshold_nm", 0.45),
            "requires_single_scenario_batch": True,
        },
        "clean_ils_reference_profile_routing": {
            "profiles": _relative(clean_ils_reference_profiles_path),
            "used": clean_ils_reference_profile_routing_used,
            "faults": [],
            "dataset_layers": ["manual_clean_reference", "clean_ils_reference", "clean_no_bias"],
            "requires_single_scenario_batch": True,
        },
        "clean_vertical_balance_profile_routing": {
            "profiles": _relative(clean_vertical_balance_profiles_path),
            "used": clean_vertical_balance_profile_routing_used,
            "faults": [],
            "dataset_layers": ["clean_baseline", "weather_mass_speed_offset"],
            "requires_single_scenario_batch": True,
        },
        "weather_final_axis_profile_routing": {
            "profiles": _relative(weather_final_axis_profiles_path),
            "used": weather_final_axis_profile_routing_used,
            "faults": [],
            "dataset_layers": ["weather_mass_speed_offset"],
            "score": _weather_final_axis_score(selected_scenarios[0]) if len(selected_scenarios) == 1 else None,
            "requires_single_scenario_batch": True,
        },
        "requested_large_offset_profiles": _relative(requested_large_offset_profiles_path),
        "large_offset_profiles": _relative(large_offset_profiles_path),
        "large_offset_profile_threshold_nm": large_offset_profile_threshold_nm,
        "large_offset_profile_routing_enabled": not disable_large_offset_profile_routing,
        "large_offset_profile_routing_suppressed_by_gear_bank": gear_wind_profile_routing_used,
        "control_degradation_profile_routing": {
            "large_offset_profiles": _relative(control_degradation_large_offset_profiles_path),
            "large_offset_used": control_degradation_large_offset_profile_routing_used,
            "faults": sorted(CONTROL_DEGRADATION_PROFILE_FAULTS),
            "requires_single_scenario_batch": True,
        },
        "shadow_model": _relative(shadow_model_path),
        "out_dir": _relative(out_dir),
        "sweep_manifest": _relative(out_dir / "manifest.json"),
        "profile_results": _relative(out_dir / "profile_results.json"),
        "command": command,
        "probe": None,
        "telemetry_wait": None,
        "applied_neural_pid_to_controller": False,
    }
    _write_json(out_dir / "collection_manifest.json", manifest_base)

    probe_result: dict[str, Any] | None = None
    telemetry_wait: dict[str, Any] | None = None
    if not args.dry_run and not args.skip_probe:
        telemetry_wait = wait_for_telemetry(args)
        probe_result = telemetry_wait.get("last_probe") if isinstance(telemetry_wait.get("last_probe"), dict) else None
        if not probe_result.get("ok"):
            manifest = {
                **manifest_base,
                "created_at": datetime.now().isoformat(),
                "status": "telemetry_unavailable",
                "reason": "XPPython telemetry probe did not receive enough SimulatorState packets.",
                "probe": probe_result,
                "telemetry_wait": telemetry_wait,
            }
            _write_json(out_dir / "collection_manifest.json", manifest)
            return manifest

    started_at = datetime.now().isoformat()
    completed = subprocess.run(
        command,
        cwd=str(ROOT),
        check=False,
        creationflags=_hidden_console_creationflags(),
        startupinfo=_hidden_console_startupinfo(),
    )
    manifest = {
        **manifest_base,
        "created_at": datetime.now().isoformat(),
        "started_at": started_at,
        "status": "completed" if completed.returncode == 0 else "failed",
        "returncode": completed.returncode,
        "probe": probe_result,
        "telemetry_wait": telemetry_wait,
    }
    _write_json(out_dir / "collection_manifest.json", manifest)
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Run a neural-PID v1 collection batch with shadow advisory enabled.")
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--profiles", default=str(DEFAULT_PROFILES))
    parser.add_argument("--sensor-profiles", default=str(DEFAULT_SENSOR_PROFILES))
    parser.add_argument("--sensor-control-degradation-profiles", default=str(DEFAULT_SENSOR_CONTROL_DEGRADATION_PROFILES))
    parser.add_argument("--sensor-large-offset-profiles", default=str(DEFAULT_SENSOR_LARGE_OFFSET_PROFILES))
    parser.add_argument("--loc-invalid-profiles", default=str(DEFAULT_LOC_INVALID_PROFILES))
    parser.add_argument("--clean-ils-reference-profiles", default=str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES))
    parser.add_argument("--clean-vertical-balance-profiles", default=str(DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES))
    parser.add_argument("--weather-final-axis-profiles", default=str(DEFAULT_WEATHER_FINAL_AXIS_PROFILES))
    parser.add_argument("--engine-stab-wind-profiles", default=str(DEFAULT_ENGINE_STAB_WIND_PROFILES))
    parser.add_argument("--gear-wind-profiles", default=str(DEFAULT_GEAR_WIND_PROFILES))
    parser.add_argument("--gear-wind-max-lateral-offset-nm", type=float, default=0.25)
    parser.add_argument("--stabilizer-bias-profiles", default=str(DEFAULT_STABILIZER_BIAS_PROFILES))
    parser.add_argument("--stabilizer-large-offset-profiles", default=str(DEFAULT_STABILIZER_LARGE_OFFSET_PROFILES))
    parser.add_argument("--disable-sensor-profile-routing", action="store_true")
    parser.add_argument("--disable-clean-ils-reference-profile-routing", action="store_true")
    parser.add_argument("--disable-clean-vertical-balance-profile-routing", action="store_true")
    parser.add_argument("--disable-weather-final-axis-profile-routing", action="store_true")
    parser.add_argument("--disable-engine-stab-wind-profile-routing", action="store_true")
    parser.add_argument("--disable-gear-wind-profile-routing", action="store_true")
    parser.add_argument("--disable-stabilizer-bias-profile-routing", action="store_true")
    parser.add_argument("--disable-stabilizer-large-offset-profile-routing", action="store_true")
    parser.add_argument("--stabilizer-large-offset-threshold-nm", type=float, default=0.45)
    parser.add_argument("--large-offset-profiles", default=str(DEFAULT_LARGE_OFFSET_PROFILES))
    parser.add_argument(
        "--control-degradation-large-offset-profiles",
        default=str(DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES),
    )
    parser.add_argument("--large-offset-profile-threshold-nm", type=float, default=0.6)
    parser.add_argument("--disable-large-offset-profile-routing", action="store_true")
    parser.add_argument("--shadow-model", default=str(DEFAULT_SHADOW_MODEL))
    parser.add_argument("--out-root", default=str(DEFAULT_OUT_ROOT))
    parser.add_argument("--batch-id", default="")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--limit", type=int, default=1)
    parser.add_argument(
        "--replicates",
        type=int,
        default=3,
        help="Independent live runs per scenario/profile. Labels require every requested replica by default.",
    )
    parser.add_argument(
        "--min-accepted-replicas",
        type=int,
        default=0,
        help="Accepted replicas required for a label; 0 means all requested replicas.",
    )
    parser.add_argument(
        "--screening-replicates",
        type=int,
        default=1,
        help="Initial runs per candidate before only the screening winner receives validation replicas.",
    )
    parser.add_argument("--max-seconds", type=float, default=430.0)
    parser.add_argument("--first-telemetry-timeout-s", type=float, default=25.0)
    parser.add_argument("--probe-host", default="0.0.0.0")
    parser.add_argument("--probe-port", type=int, default=DEFAULT_PROBE_PORT)
    parser.add_argument("--probe-timeout-s", type=float, default=6.0)
    parser.add_argument("--probe-min-packets", type=int, default=2)
    parser.add_argument("--skip-probe", action="store_true")
    parser.add_argument("--wait-for-telemetry", action="store_true", help="Keep probing until telemetry appears or --wait-timeout-s expires.")
    parser.add_argument("--wait-timeout-s", type=float, default=300.0)
    parser.add_argument("--wait-interval-s", type=float, default=5.0)
    parser.add_argument(
        "--post-spawn-precheck",
        action="store_true",
        default=True,
        help="Validate the settled spawned energy state before every candidate sweep (default).",
    )
    parser.add_argument(
        "--no-post-spawn-precheck",
        action="store_false",
        dest="post_spawn_precheck",
        help="Disable spawn-energy admission for a deliberate transport diagnostic only.",
    )
    parser.add_argument("--post-spawn-retries", type=int, default=2)
    parser.add_argument("--post-spawn-probe-timeout-s", type=float, default=8.0)
    parser.add_argument("--post-spawn-probe-min-packets", type=int, default=6)
    parser.add_argument("--post-spawn-max-ias-error-kt", type=float, default=35.0)
    parser.add_argument("--post-spawn-min-ias-kt", type=float, default=110.0)
    parser.add_argument("--post-spawn-max-abs-vs-mps", type=float, default=10.0)
    parser.add_argument("--post-spawn-max-distance-error-m", type=float, default=2500.0)
    parser.add_argument("--post-spawn-stability-tail-packets", type=int, default=12)
    parser.add_argument("--post-spawn-tail-max-ias-error-kt", type=float, default=0.0)
    parser.add_argument("--post-spawn-tail-max-abs-vs-mps", type=float, default=0.0)
    parser.add_argument("--health-check-after-s", type=float, default=60.0)
    parser.add_argument("--health-check-max-abs-hdef", type=float, default=1.2)
    parser.add_argument("--health-check-max-abs-gerr-m", type=float, default=85.0)
    parser.add_argument("--health-check-min-ias-mps", type=float, default=58.0)
    parser.add_argument("--health-check-max-ias-mps", type=float, default=92.0)
    parser.add_argument("--health-check-max-abs-vs-mps", type=float, default=14.0)
    parser.add_argument("--early-reject", action="store_true")
    parser.add_argument("--early-reject-after-s", type=float, default=90.0)
    parser.add_argument("--early-reject-max-abs-hdef", type=float, default=2.3)
    parser.add_argument("--early-reject-max-abs-gerr-m", type=float, default=140.0)
    parser.add_argument("--early-reject-min-ias-mps", type=float, default=50.0)
    parser.add_argument("--early-reject-max-ias-mps", type=float, default=98.0)
    parser.add_argument("--early-reject-max-abs-vs-mps", type=float, default=18.0)
    parser.add_argument("--midcourse-reject-after-s", type=float, default=120.0)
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
    parser.add_argument("--midcourse-reject-parallel-max-distance-m", type=float, default=6500.0)
    parser.add_argument("--midcourse-reject-parallel-min-abs-latdev-m", type=float, default=55.0)
    parser.add_argument("--midcourse-reject-parallel-max-abs-heading-error-deg", type=float, default=4.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument(
        "--allow-non-strict-tz",
        action="store_true",
        help="Diagnostic-only escape hatch: allow generic quality selection instead of strict TZ acceptance.",
    )
    args = parser.parse_args()

    result = run_batch(args)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if result.get("status") not in {"completed"}:
        raise SystemExit(2 if result.get("status") == "telemetry_unavailable" else 1)


if __name__ == "__main__":
    main()
