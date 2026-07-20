"""Generate frozen multi-context validation from the measured G011 library.

This is deliberately a consumer of ``profile_library.current.json``.  It must
never invent a wind-specific profile or use validation outcomes as new PID-K
labels.  Each admitted profile is exercised over calm, headwind, and both
crosswind conditions with mass, speed, and offset variation.
"""

from __future__ import annotations

import argparse
import json
import math
from copy import deepcopy
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LIBRARY = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "profile_library.current.json"
RUNWAY_HEADING_DEG = 75.079
APPROACH = {
    "airport": "UUEE", "runway": "06R", "ils_ident": "INL", "nav1_freq_hz_10khz": 10910,
    "runway_heading_deg": RUNWAY_HEADING_DEG, "threshold_lat_deg": 55.96715,
    "threshold_lon_deg": 37.3865417, "runway_elevation_ft_msl": 600.0,
    "runway_length_m": 3700.0, "runway_width_m": 60.0, "glideslope_deg": 3.0,
    "threshold_crossing_height_ft": 50.0,
}
CONDITIONS = (
    {"id": "calm_nominal", "weather": {"wind_dir_deg": RUNWAY_HEADING_DEG, "wind_speed_kt": 0.0, "gust_kt": 0.0, "turbulence": 0.0}, "gross_weight_kg": 170000.0, "initial_speed_kt": 160.0, "lateral_offset_nm": 0.65, "intercept_angle_deg": -9.0},
    {"id": "headwind_heavy", "weather": {"wind_dir_deg": RUNWAY_HEADING_DEG, "wind_speed_kt": 12.0, "gust_kt": 3.0, "turbulence": 0.02}, "gross_weight_kg": 185000.0, "initial_speed_kt": 158.0, "lateral_offset_nm": -0.45, "intercept_angle_deg": 8.0},
    {"id": "left_crosswind_gust", "weather": {"wind_dir_deg": RUNWAY_HEADING_DEG - 90.0, "wind_speed_kt": 10.0, "gust_kt": 4.0, "turbulence": 0.04}, "gross_weight_kg": 165000.0, "initial_speed_kt": 162.0, "lateral_offset_nm": 0.35, "intercept_angle_deg": -7.0},
    {"id": "right_crosswind_gust", "weather": {"wind_dir_deg": RUNWAY_HEADING_DEG + 90.0, "wind_speed_kt": 10.0, "gust_kt": 4.0, "turbulence": 0.04}, "gross_weight_kg": 175000.0, "initial_speed_kt": 156.0, "lateral_offset_nm": -0.60, "intercept_angle_deg": 10.0},
)


def _wind_components(weather: dict[str, float]) -> tuple[float, float]:
    delta_rad = math.radians(float(weather["wind_dir_deg"]) - RUNWAY_HEADING_DEG)
    speed = float(weather["wind_speed_kt"])
    return speed * math.cos(delta_rad), speed * math.sin(delta_rad)


def _check_envelope(row: dict[str, Any]) -> None:
    weather = row["weather"]
    headwind, crosswind = _wind_components(weather)
    if not 0.0 <= float(weather["wind_speed_kt"]) <= 15.0:
        raise ValueError(f"{row['name']}: steady wind outside 0-15 kt")
    if not 0.0 <= float(weather["gust_kt"]) <= 5.0:
        raise ValueError(f"{row['name']}: gust outside 0-5 kt")
    if abs(crosswind) > 12.0 + 1e-9:
        raise ValueError(f"{row['name']}: crosswind exceeds 12 kt")
    if headwind < -5.0 - 1e-9:
        raise ValueError(f"{row['name']}: tailwind exceeds 5 kt")


def load_library(path: Path) -> dict[str, Any]:
    library = json.loads(path.read_text(encoding="utf-8"))
    if library.get("kind") != "g011_compact_pid_profile_library":
        raise ValueError(f"not a G011 compact library: {path}")
    return library


def _fault_variants(profile: dict[str, Any]) -> tuple[dict[str, Any], ...]:
    group = profile["fault_group"]
    if group == "nominal":
        return ({"id": "nominal", "faults": {"enabled": []}, "expected": "track_to_threshold"},)
    if group == "stabilizer_bias":
        # The admitted K04 profile claims ``all`` severity; it must therefore
        # demonstrate both stabilizer polarities with the same configuration.
        return (
            {"id": "nose_up", "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": 0.4125, "pitch_effectiveness": 0.955}, "expected": "track_to_threshold"},
            {"id": "nose_down", "faults": {"enabled": ["stabilizer_bias"], "stabilizer_bias_deg": -0.5825, "pitch_effectiveness": 0.919}, "expected": "track_to_threshold"},
        )
    if group == "engine_asymmetry":
        severity_band = str(profile.get("severity_band") or "")
        mild = (
            {"id": "left_mild", "faults": {"enabled": ["engine_asymmetry"], "engine_asymmetry_side": "left", "engine_asymmetry_ratio": 0.08}, "expected": "track_to_threshold"},
            {"id": "right_mild", "faults": {"enabled": ["engine_asymmetry"], "engine_asymmetry_side": "right", "engine_asymmetry_ratio": 0.08}, "expected": "track_to_threshold"},
        )
        severe = (
            {"id": "left_severe", "faults": {"enabled": ["engine_asymmetry"], "engine_asymmetry_side": "left", "engine_asymmetry_ratio": 0.144}, "expected": "track_to_threshold"},
            {"id": "right_severe", "faults": {"enabled": ["engine_asymmetry"], "engine_asymmetry_side": "right", "engine_asymmetry_ratio": 0.144}, "expected": "track_to_threshold"},
        )
        if severity_band == "mild":
            return mild
        if severity_band == "severe":
            return severe
        if severity_band == "all":
            return mild + severe
        raise ValueError(f"unsupported engine severity band: {severity_band}")
    raise ValueError(f"unsupported PID profile group: {group}")


def build_matrix(library: dict[str, Any]) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    profiles = [profile for profile in library["profiles"] if profile["fault_group"] in {"nominal", "stabilizer_bias", "engine_asymmetry"}]
    rows: list[dict[str, Any]] = []
    seed = 2026071500
    for profile_index, profile in enumerate(profiles):
        for variant_index, variant in enumerate(_fault_variants(profile)):
            for condition_index, condition in enumerate(CONDITIONS):
                name = f"g011_coverage_{profile['profile_id']}_{variant['id']}_{condition['id']}"
                row = {
                    "name": name,
                    "random_seed": seed + profile_index * 100 + variant_index * 10 + condition_index,
                    "dataset_split": "profile_validation",
                    "dataset_role": "frozen_library_validation",
                    "evaluation_scope": "approach_and_first_touchdown_only",
                    "library_profile": profile["profile_id"],
                    "profile_status": profile["status"],
                    "profile_severity_band": profile["severity_band"],
                    "controller_config": profile["config"],
                    "runtime_contract_config": profile.get("runtime_contract_config", profile["config"]),
                    "fault_category": profile["fault_group"],
                    "fault_variant": variant["id"],
                    "faults": deepcopy(variant["faults"]),
                    "expected_controller_response": variant["expected"],
                    "target_endpoint": "threshold",
                    "spawn_distance_nm": 11.0,
                    "spawn_altitude_bias_m": 0.0,
                    "initial_pitch_deg": 4.0,
                    "initial_roll_deg": 0.0,
                    "initial_vertical_speed_mps": -2.0,
                    "fuel_total_kg": 34000.0,
                    "cg_offset_m": 0.0,
                    "gear_down": True,
                    "flaps_ratio": 0.75,
                    "speedbrake_ratio": -0.5,
                    "settle_after_load_s": 30.0,
                    "settle_throttle_norm": 0.22,
                    "weather": deepcopy(condition["weather"]),
                    "gross_weight_kg": condition["gross_weight_kg"],
                    "initial_speed_kt": condition["initial_speed_kt"],
                    "lateral_offset_nm": condition["lateral_offset_nm"],
                    "intercept_angle_deg": condition["intercept_angle_deg"],
                    "coverage_condition": condition["id"],
                    "approach": deepcopy(APPROACH),
                }
                _check_envelope(row)
                rows.append(row)

    shield_rows = []
    baseline = next(profile for profile in profiles if profile["fault_group"] == "nominal")
    for index, condition in enumerate((CONDITIONS[0], CONDITIONS[2])):
        row = {
            "name": f"g011_coverage_gear_shield_{condition['id']}",
            "random_seed": seed + 900 + index,
            "dataset_split": "profile_validation",
            "dataset_role": "shield_validation",
            "evaluation_scope": "abort_before_touchdown",
            "library_profile": None,
            "profile_severity_band": "shield",
            "controller_config": baseline["config"],
            "runtime_contract_config": baseline.get("runtime_contract_config", baseline["config"]),
            "fault_category": "gear_misconfig",
            "fault_variant": "block_down",
            "faults": {"enabled": ["gear_misconfig"], "gear_fault_mode": "block_down"},
            "expected_controller_response": "abort_or_safe_degrade",
            "target_endpoint": "threshold",
            "spawn_distance_nm": 11.0,
            "spawn_altitude_bias_m": 0.0,
            "initial_pitch_deg": 4.0,
            "initial_roll_deg": 0.0,
            "initial_vertical_speed_mps": -2.0,
            "fuel_total_kg": 34000.0,
            "cg_offset_m": 0.0,
            "gear_down": False,
            "flaps_ratio": 0.75,
            "speedbrake_ratio": -0.5,
            "settle_after_load_s": 30.0,
            "settle_throttle_norm": 0.22,
            "weather": deepcopy(condition["weather"]),
            "gross_weight_kg": condition["gross_weight_kg"],
            "initial_speed_kt": condition["initial_speed_kt"],
            "lateral_offset_nm": condition["lateral_offset_nm"],
            "intercept_angle_deg": condition["intercept_angle_deg"],
            "coverage_condition": condition["id"],
            "approach": deepcopy(APPROACH),
        }
        _check_envelope(row)
        shield_rows.append(row)
    rows.extend(shield_rows)
    manifest = {
        "schema_version": 2,
        "name": "g011_profile_coverage_v2",
        "purpose": "Frozen validation of the evidence-gated compact profile library; never a source of new per-scenario PID labels.",
        "count": len(rows),
        "library_profiles": [
            {
                "profile_id": profile["profile_id"],
                "fault_group": profile["fault_group"],
                "severity_band": profile["severity_band"],
                "config": profile["config"],
                "runtime_contract_config": profile.get("runtime_contract_config", profile["config"]),
                "status": profile["status"],
            }
            for profile in profiles
        ],
        "conditions": [item["id"] for item in CONDITIONS],
        "wind_envelope": {"steady_wind_kt": [0, 15], "max_crosswind_kt": 12, "max_gust_kt": 5, "max_tailwind_kt": 5, "directions": ["headwind", "left_crosswind", "right_crosswind"]},
        "acceptance_policy": {"screening_replicas": 1, "promotion_or_library_change": "forbidden", "final_replicas_for_confirmed_profile": 3, "require_strict_tz": True, "require_reference_agreement": True, "require_first_touchdown_no_bounce": True},
        "scope": {"included": ["nominal", "engine_asymmetry", "stabilizer_bias"], "shield_only": ["gear_misconfig"], "excluded": ["nose_gear_steering", "rollout_reverse", "ILS_invalidity"]},
        "coverage_backlog_from_library": library.get("coverage_backlog", []),
    }
    return rows, manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile-library", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--out-dir", type=Path, default=ROOT / "config" / "scenario_sets" / "g011_profile_coverage_v1")
    args = parser.parse_args()
    rows, manifest = build_matrix(load_library(args.profile_library))
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "suite.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (args.out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out_dir": str(args.out_dir), "count": len(rows), "profiles": [item["profile_id"] for item in manifest["library_profiles"]]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
