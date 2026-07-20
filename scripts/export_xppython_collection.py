from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.post_spawn_admission import admitted_post_spawn_state as _admitted_post_spawn_state

NM_TO_M = 1852.0


def _float_from_log_value(value: str | None) -> float | None:
    if value is None:
        return None
    cleaned = re.sub(r"[^0-9+\-.eE]", "", value.strip().rstrip(","))
    if cleaned in {"", "+", "-", ".", "+.", "-."}:
        return None
    try:
        return float(cleaned)
    except ValueError:
        return None


def _int_from_log_value(value: str | None) -> int | None:
    numeric = _float_from_log_value(value)
    if numeric is None:
        return None
    return int(numeric)


def _load_geometric_bias_m(config_path: Path | None) -> float:
    if not config_path or not config_path.exists():
        return 0.0
    raw = json.loads(config_path.read_text(encoding="utf-8"))
    return float(raw.get("geometric_profile_altitude_bias_m", 0.0))


def _as_kt(mps: float | None) -> float | None:
    return None if mps is None else mps * 1.94384


def _post_spawn_state(records: list[dict[str, Any]], scenario: dict[str, Any]) -> dict[str, Any] | None:
    if not records:
        return None
    first = records[0]
    state = first.get("state", {})
    errors = first.get("errors", {})
    expected_distance_m = None
    if isinstance(scenario.get("spawn_distance_nm"), (int, float)) and not isinstance(
        scenario.get("spawn_distance_nm"), bool
    ):
        expected_distance_m = float(scenario["spawn_distance_nm"]) * NM_TO_M
    expected_ias_kt = None
    if isinstance(scenario.get("initial_speed_kt"), (int, float)) and not isinstance(
        scenario.get("initial_speed_kt"), bool
    ):
        expected_ias_kt = float(scenario["initial_speed_kt"])
    distance_m = state.get("distance_to_threshold_m")
    ias_kt = _as_kt(state.get("ias_mps"))
    distance_error_m = (
        None
        if expected_distance_m is None or not isinstance(distance_m, (int, float))
        else float(distance_m) - expected_distance_m
    )
    ias_error_kt = None if expected_ias_kt is None or ias_kt is None else ias_kt - expected_ias_kt
    return {
        "record_seq": first.get("seq"),
        "phase": first.get("phase"),
        "distance_to_threshold_m": distance_m,
        "expected_distance_to_threshold_m": expected_distance_m,
        "distance_error_m": distance_error_m,
        "distance_error_abs_m": None if distance_error_m is None else abs(distance_error_m),
        "radio_altitude_m": state.get("radio_altitude_m"),
        "baro_altitude_m": state.get("baro_altitude_m"),
        "ias_kt": ias_kt,
        "expected_ias_kt": expected_ias_kt,
        "ias_error_kt": ias_error_kt,
        "ias_error_abs_kt": None if ias_error_kt is None else abs(ias_error_kt),
        "ground_speed_kt": _as_kt(state.get("ground_speed_mps")),
        "vertical_speed_mps": state.get("vertical_speed_mps"),
        "pitch_deg": state.get("pitch_deg"),
        "roll_deg": state.get("roll_deg"),
        "weight_on_wheels": state.get("weight_on_wheels"),
        "real_geometric_error_m": errors.get("real_geometric_error_m"),
        "heading_error_deg": errors.get("heading_deg"),
    }


def parse_controller_stdout(path: Path, geometric_bias_m: float) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.startswith("seq="):
            continue
        pairs = dict(re.findall(r"(\w+)=([^\s]+)", line))
        seq = _int_from_log_value(pairs.get("seq"))
        if seq is None:
            continue

        gerr_m = _float_from_log_value(pairs.get("gerr"))
        baro_altitude_m = _float_from_log_value(pairs.get("baro"))
        geometric_reference_altitude_m = _float_from_log_value(pairs.get("gref"))
        if geometric_reference_altitude_m is None and gerr_m is not None and baro_altitude_m is not None:
            # gerr is always geometric reference minus barometric altitude.
            # Retain compatibility with logs written before the explicit gref field.
            geometric_reference_altitude_m = baro_altitude_m + gerr_m
        record = {
            "seq": seq,
            "phase": pairs.get("phase", ""),
            "guidance": {
                "vertical_mode": pairs.get("vg", ""),
                "final_guard_active": bool(_int_from_log_value(pairs.get("fg")) or 0),
                "low_ias_guard_active": bool(_int_from_log_value(pairs.get("lig")) or 0),
                "above_profile_capture_active": bool(_int_from_log_value(pairs.get("apc")) or 0),
                "above_profile_capture_target_vs_mps": _float_from_log_value(pairs.get("apct")),
                "intercept_high_path_recovery_active": bool(
                    _int_from_log_value(pairs.get("hpra")) or 0
                ),
                "intercept_high_path_recovery_extra_descent_mps": _float_from_log_value(pairs.get("hpre")),
                "intercept_high_path_recovery_pitch_assist_deg": _float_from_log_value(pairs.get("hppa")),
                "intercept_high_path_recovery_oversink_limited": bool(
                    _int_from_log_value(pairs.get("hprol")) or 0
                ),
                "intercept_high_path_recovery_nose_down_rate_active": bool(
                    _int_from_log_value(pairs.get("hprr")) or 0
                ),
                "intercept_capture_error_m": _float_from_log_value(pairs.get("ice")),
                "intercept_capture_offset_m": _float_from_log_value(pairs.get("ico")),
                "intercept_capture_target_vs_mps": _float_from_log_value(pairs.get("icvs")),
                "intercept_capture_vs_lead_correction_mps": _float_from_log_value(pairs.get("icvl")),
                "intercept_capture_vertical_accel_mps2": _float_from_log_value(pairs.get("icva")),
                "intercept_capture_predicted_vs_mps": _float_from_log_value(pairs.get("icvp")),
                "intercept_capture_extra_descent_mps": _float_from_log_value(pairs.get("icxd")),
                "intercept_vertical_damping_deg": _float_from_log_value(pairs.get("ivd")),
                "intercept_capture_sink_guard_active": bool(_int_from_log_value(pairs.get("icsg")) or 0),
                "intercept_capture_sink_guard_pitch_floor_deg": _float_from_log_value(
                    pairs.get("isgp")
                ),
                "intercept_geometric_oversink_guard_active": bool(
                    _int_from_log_value(pairs.get("igosg")) or 0
                ),
                "intercept_geometric_oversink_guard_excess_mps": _float_from_log_value(
                    pairs.get("igose")
                ),
                "intercept_geometric_oversink_guard_reference_vs_mps": _float_from_log_value(
                    pairs.get("igosr")
                ),
                "intercept_geometric_oversink_guard_pitch_floor_deg": _float_from_log_value(
                    pairs.get("igosp")
                ),
                "intercept_geometric_vs_governor_active": bool(
                    _int_from_log_value(pairs.get("igvg")) or 0
                ),
                "intercept_geometric_vs_governor_requested_vs_mps": _float_from_log_value(
                    pairs.get("igvr")
                ),
                "intercept_geometric_vs_governor_target_vs_mps": _float_from_log_value(
                    pairs.get("igvt")
                ),
                "intercept_geometric_vs_governor_rate_limited": bool(
                    _int_from_log_value(pairs.get("igvl")) or 0
                ),
                "intercept_geometric_vs_governor_oversink_mps": _float_from_log_value(
                    pairs.get("igvo")
                ),
                "intercept_geometric_vs_governor_altitude_error_m": _float_from_log_value(
                    pairs.get("igve")
                ),
                "intercept_geometric_vs_governor_altitude_error_scale": _float_from_log_value(
                    pairs.get("igvs")
                ),
                "intercept_geometric_vs_governor_hold_approach": bool(
                    _int_from_log_value(pairs.get("igvh")) or 0
                ),
                "intercept_geometric_vs_governor_vs_stable_for_approach": bool(
                    _int_from_log_value(pairs.get("igvc")) or 0
                ),
                "system_id_pitch_pulse_enabled": bool(
                    _int_from_log_value(pairs.get("siden")) or 0
                ),
                "system_id_pitch_pulse_active": bool(
                    _int_from_log_value(pairs.get("sida")) or 0
                ),
                "system_id_pitch_pulse_reason": pairs.get("sidr"),
                "system_id_pitch_pulse_delta_deg": _float_from_log_value(pairs.get("sidp")),
                "system_id_pitch_pulse_stable_elapsed_s": _float_from_log_value(
                    pairs.get("sids")
                ),
                "system_id_pitch_pulse_elapsed_s": _float_from_log_value(pairs.get("side")),
                "system_id_pitch_pulse_completed": bool(
                    _int_from_log_value(pairs.get("sidc")) or 0
                ),
                # Keep the vertical-control sign and correction in the
                # exported dataset.  Raw HSI dots and geometric altitude
                # error intentionally use opposite signs in the default law.
                "glideslope_vertical_sign": _float_from_log_value(pairs.get("gssign")),
                "glideslope_vs_error_gain_active": _float_from_log_value(pairs.get("gsgain")),
                "glideslope_vs_gain_effective": _float_from_log_value(pairs.get("gseff")),
                "glideslope_shaped_error_dots": _float_from_log_value(pairs.get("gserr")),
                "glideslope_vs_error_correction_mps": _float_from_log_value(pairs.get("gscorr")),
                "glideslope_target_vs_mps": _float_from_log_value(pairs.get("gsvt")),
                "glideslope_ils_target_vs_mps": _float_from_log_value(pairs.get("gsvils")),
                "glideslope_geometric_target_vs_mps": _float_from_log_value(pairs.get("gsvgeo")),
                "glideslope_ils_blend_configured": _float_from_log_value(pairs.get("gsbc")),
                "glideslope_ils_blend_effective": _float_from_log_value(pairs.get("gsbe")),
                "low_path_geometry_blend_guard_active": bool(
                    _int_from_log_value(pairs.get("lpg")) or 0
                ),
                "low_path_geometry_blend_guard_progress": _float_from_log_value(pairs.get("lpgp")),
                "high_path_geometry_blend_guard_active": bool(
                    _int_from_log_value(pairs.get("hpg")) or 0
                ),
                "high_path_geometry_blend_guard_progress": _float_from_log_value(pairs.get("hpgp")),
                "approach_vs_integral_active": bool(_int_from_log_value(pairs.get("vsi")) or 0),
                "approach_vs_integral_error_m": _float_from_log_value(pairs.get("vsie")),
                "approach_vs_integral_correction_deg": _float_from_log_value(pairs.get("vsic")),
                "approach_geometric_oversink_guard_active": bool(
                    _int_from_log_value(pairs.get("agosg")) or 0
                ),
                "approach_geometric_oversink_guard_excess_mps": _float_from_log_value(
                    pairs.get("agose")
                ),
                "approach_geometric_oversink_guard_reference_vs_mps": _float_from_log_value(
                    pairs.get("agosr")
                ),
                "approach_geometric_oversink_guard_pitch_floor_deg": _float_from_log_value(
                    pairs.get("agosp")
                ),
                "real_profile_vs_damper_active": bool(_int_from_log_value(pairs.get("rpd")) or 0),
                "real_profile_vs_damper_error_m": _float_from_log_value(pairs.get("rpe")),
                "real_profile_vs_damper_target_vs_mps": _float_from_log_value(pairs.get("rpt")),
                "above_profile_energy_guard_reason": pairs.get("eg"),
                "above_profile_energy_guard_error_rate_mps": _float_from_log_value(pairs.get("egr")),
                "above_profile_energy_guard_projected_error_m": _float_from_log_value(pairs.get("egp")),
                # `reference_altitude_m` is the active vertical-control line.
                # During INTERCEPT it can be the temporary capture line, not
                # the physical three-degree trajectory.
                "reference_altitude_m": _float_from_log_value(pairs.get("ref")),
                "geometric_reference_altitude_m": geometric_reference_altitude_m,
                "geometric_profile_bias_m": _float_from_log_value(pairs.get("gpb")),
                "geometric_profile_final_bias_progress": _float_from_log_value(pairs.get("gpfp")),
                "lateral_guidance_source": pairs.get("lg"),
                "drift_compensation_active": bool(_int_from_log_value(pairs.get("dca")) or 0),
                "drift_compensation_reason": pairs.get("dcr"),
                "drift_compensation_lateral_gain_deg_per_m": _float_from_log_value(pairs.get("dkg")),
                "drift_compensation_lateral_correction_deg": _float_from_log_value(pairs.get("dcl")),
                "drift_compensation_crosswind_correction_deg": _float_from_log_value(pairs.get("dcc")),
                "drift_compensation_wind_triangle_crab_deg": _float_from_log_value(pairs.get("dct")),
                "drift_compensation_intercept_angle_deg": _float_from_log_value(pairs.get("dci")),
                "lateral_intercept_angle_deg": _float_from_log_value(pairs.get("li")),
                "localizer_intercept_angle_deg": _float_from_log_value(pairs.get("lti")),
                "geometric_lateral_intercept_angle_deg": _float_from_log_value(pairs.get("gli")),
                "geometric_lateral_lookahead_m": _float_from_log_value(pairs.get("glk")),
                "final_course_hold_active": bool(_int_from_log_value(pairs.get("fch")) or 0),
                "final_course_hold_reason": pairs.get("fchr"),
                "final_course_hold_intercept_angle_deg": _float_from_log_value(pairs.get("fchc")),
                "final_course_hold_blend_weight": _float_from_log_value(pairs.get("fchb")),
                "final_axis_convergence_active": bool(_int_from_log_value(pairs.get("fax")) or 0),
                "final_axis_convergence_reason": pairs.get("faxr"),
                "final_axis_convergence_intercept_angle_deg": _float_from_log_value(pairs.get("faxc")),
                "final_axis_convergence_blend_weight": _float_from_log_value(pairs.get("faxb")),
                "final_axis_convergence_pre_intercept_angle_deg": _float_from_log_value(pairs.get("faxp")),
                "final_axis_convergence_lateral_correction_deg": _float_from_log_value(pairs.get("faxlat")),
                "final_axis_convergence_centerline_latched": bool(
                    _int_from_log_value(pairs.get("faxl")) or 0
                ),
                "final_axis_convergence_centerline_latch_reason": pairs.get("faxlr"),
                "final_axis_convergence_latched_constraints_applied": bool(
                    _int_from_log_value(pairs.get("faxlc")) or 0
                ),
                "final_axis_convergence_lateral_closure_rate_mps": _float_from_log_value(pairs.get("faxcr")),
                "final_axis_convergence_closure_boost_applied": bool(_int_from_log_value(pairs.get("faxboost")) or 0),
                "final_axis_hold_active": bool(_int_from_log_value(pairs.get("fah")) or 0),
                "final_axis_hold_reason": pairs.get("fahr"),
                "final_axis_hold_intercept_angle_deg": _float_from_log_value(pairs.get("fahc")),
                "final_axis_hold_blend_weight": _float_from_log_value(pairs.get("fahb")),
                "final_axis_hold_cross_track_convergence_active": bool(_int_from_log_value(pairs.get("fahx")) or 0),
                "final_axis_hold_cross_track_convergence_reason": pairs.get("fahxr"),
                "final_axis_hold_cross_track_convergence_required_deg": _float_from_log_value(pairs.get("fahxd")),
                "final_axis_hold_parallel_crab_active": bool(_int_from_log_value(pairs.get("fahp")) or 0),
                "final_axis_hold_parallel_crab_reason": pairs.get("fahpr"),
                "final_axis_hold_parallel_crab_required_deg": _float_from_log_value(pairs.get("fahpd")),
                "final_lateral_relax_active": bool(_int_from_log_value(pairs.get("flr")) or 0),
                "final_lateral_relax_scale": _float_from_log_value(pairs.get("flrs")),
                "final_pitch_relax_active": bool(_int_from_log_value(pairs.get("fpr")) or 0),
                "flare_pitch_recovery_rate_active": bool(_int_from_log_value(pairs.get("frr")) or 0),
                "flare_pitch_recovery_rate_deg_s": _float_from_log_value(pairs.get("frrr")),
                "flare_min_pitch_command_deg": _float_from_log_value(pairs.get("flp")),
            },
            "errors": {
                "glideslope_dots": _float_from_log_value(pairs.get("vdef")),
                "localizer_dots": _float_from_log_value(pairs.get("hdef")),
                "geometric_error_m": gerr_m,
                "geometric_error_positive_means_below_path": True,
                "real_geometric_error_m": None if gerr_m is None else gerr_m - geometric_bias_m,
                "heading_deg": _float_from_log_value(pairs.get("hdg_err")),
            },
            "state": {
                "radio_altitude_m": _float_from_log_value(pairs.get("ra")),
                "baro_altitude_m": baro_altitude_m,
                "ias_mps": _float_from_log_value(pairs.get("ias")),
                "ground_speed_mps": _float_from_log_value(pairs.get("gs")),
                "vertical_speed_mps": _float_from_log_value(pairs.get("vs")),
                "pitch_deg": _float_from_log_value(pairs.get("pitch")),
                "roll_deg": _float_from_log_value(pairs.get("roll")),
                "p_deg_s": _float_from_log_value(pairs.get("p")),
                "q_deg_s": _float_from_log_value(pairs.get("q")),
                "r_deg_s": _float_from_log_value(pairs.get("r")),
                "normal_accel_g": _float_from_log_value(pairs.get("nz")),
                "longitudinal_accel_mps2": _float_from_log_value(pairs.get("ax")),
                "lateral_accel_mps2": _float_from_log_value(pairs.get("ay")),
                "heading_deg": _float_from_log_value(pairs.get("hdg")),
                "lateral_deviation_m": _float_from_log_value(pairs.get("latdev")),
                "weight_on_wheels": bool(_int_from_log_value(pairs.get("wow")) or 0),
                "lat_deg": _float_from_log_value(pairs.get("lat")),
                "lon_deg": _float_from_log_value(pairs.get("lon")),
                "distance_to_threshold_m": _float_from_log_value(pairs.get("dist")),
            },
            "actuator_feedback": {
                "yoke_pitch_ratio": _float_from_log_value(pairs.get("yp")),
                "cockpit_yoke_pitch_ratio": _float_from_log_value(pairs.get("cyp")),
                "elevator_trim_ratio": _float_from_log_value(pairs.get("trim")),
                "override_joystick": bool(_int_from_log_value(pairs.get("ovj")) or 0),
                "override_joystick_pitch": bool(_int_from_log_value(pairs.get("ovp")) or 0),
            },
            "command": {
                "pitch_cmd_deg": _float_from_log_value(pairs.get("pitch_cmd")),
                "roll_cmd_deg": _float_from_log_value(pairs.get("roll_cmd")),
                "rudder_cmd_deg": _float_from_log_value(pairs.get("rudder_cmd")),
                "throttle_norm": _float_from_log_value(pairs.get("thr")),
                "airbrake_cmd_mm": _float_from_log_value(pairs.get("airbr")),
                "speedbrake_cmd_ratio": _float_from_log_value(pairs.get("sbr_cmd")),
            },
            "raw": line,
        }
        records.append(record)
    return records


def _closest_to_threshold(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    if not records:
        return None
    return min(
        records,
        key=lambda item: abs(
            float(item["state"]["distance_to_threshold_m"])
            if item["state"]["distance_to_threshold_m"] is not None
            else 1.0e18
        ),
    )


def _first_wow_after_threshold(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    threshold = _closest_to_threshold(records)
    if threshold is None:
        return None
    threshold_index = records.index(threshold)
    for record in records[threshold_index + 1 :]:
        if record["state"]["weight_on_wheels"]:
            return record
    return None


def trim_leading_stale_records(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    for index, record in enumerate(records):
        gerr_m = record["errors"].get("geometric_error_m")
        heading_error_deg = record["errors"].get("heading_deg")
        if (
            record["phase"] != "ROLLOUT"
            and not record["state"]["weight_on_wheels"]
            and (record["state"]["ground_speed_mps"] or 0.0) > 40.0
            and (record["state"]["ias_mps"] or 0.0) > 35.0
            and (record["state"]["distance_to_threshold_m"] or 0.0) > 1000.0
            and (gerr_m is None or abs(gerr_m) <= 450.0)
            and (heading_error_deg is None or abs(heading_error_deg) <= 80.0)
        ):
            return records[index:]
    return records


def _scenario_dirs(collection_dir: Path) -> list[Path]:
    return sorted(
        item
        for item in collection_dir.iterdir()
        if item.is_dir() and len(item.name) > 5 and item.name[:4].isdigit() and item.name[4] == "_"
    )


def _scenario_controller_config(scenario_dir: Path, fallback: Path | None) -> Path | None:
    """Prefer the per-run materialized config so routed runs keep their geometry contract."""
    for name in ("controller_runtime_config.json", "controller_routed_profile.json"):
        candidate = scenario_dir / name
        if candidate.is_file():
            return candidate
    return fallback


def export_collection(collection_dir: Path, controller_config: Path | None) -> list[dict[str, Any]]:
    dataset_path = collection_dir / "dataset_ticks.jsonl"
    metrics: list[dict[str, Any]] = []
    with dataset_path.open("w", encoding="utf-8") as dataset_file:
        for scenario_dir in _scenario_dirs(collection_dir):
            stdout_path = scenario_dir / "controller_stdout.txt"
            scenario_path = scenario_dir / "scenario.json"
            if not stdout_path.exists() or not scenario_path.exists():
                continue
            scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
            profile_selection_path = scenario_dir / "controller_profile_selection.json"
            profile_selection = (
                json.loads(profile_selection_path.read_text(encoding="utf-8"))
                if profile_selection_path.is_file()
                else None
            )
            effective_controller_config = _scenario_controller_config(scenario_dir, controller_config)
            geometric_bias_m = _load_geometric_bias_m(effective_controller_config)
            raw_records = parse_controller_stdout(stdout_path, geometric_bias_m)
            records = trim_leading_stale_records(raw_records)
            telemetry_path = scenario_dir / "telemetry.jsonl"
            with telemetry_path.open("w", encoding="utf-8") as telemetry_file:
                for record in records:
                    enriched = {
                        "scenario": {
                            "name": scenario.get("name", scenario_dir.name),
                            "random_seed": scenario.get("random_seed"),
                            "spawn_distance_nm": scenario.get("spawn_distance_nm"),
                            "lateral_offset_nm": scenario.get("lateral_offset_nm"),
                            "intercept_angle_deg": scenario.get("intercept_angle_deg"),
                            "initial_speed_kt": scenario.get("initial_speed_kt"),
                            "weather": scenario.get("weather", {}),
                            "faults": scenario.get("faults", {}),
                        },
                        "controller_profile_selection": profile_selection,
                        **record,
                    }
                    line = json.dumps(enriched, ensure_ascii=False)
                    telemetry_file.write(line + "\n")
                    dataset_file.write(line + "\n")

            threshold = _closest_to_threshold(records)
            touchdown = _first_wow_after_threshold(records)
            post_spawn = _admitted_post_spawn_state(scenario_dir, scenario) or _post_spawn_state(records, scenario)
            metrics.append(
                {
                    "name": scenario.get("name", scenario_dir.name),
                    "controller_profile_selection": profile_selection,
                    "records": len(records),
                    "raw_records": len(raw_records),
                    "trimmed_leading_records": len(raw_records) - len(records),
                    "telemetry_jsonl": str(telemetry_path),
                    "post_spawn": post_spawn,
                    "threshold": None
                    if threshold is None
                    else {
                        "phase": threshold["phase"],
                        "distance_to_threshold_m": threshold["state"]["distance_to_threshold_m"],
                        "radio_altitude_m": threshold["state"]["radio_altitude_m"],
                        "ias_mps": threshold["state"]["ias_mps"],
                        "ias_kt": None
                        if threshold["state"]["ias_mps"] is None
                        else threshold["state"]["ias_mps"] * 1.94384,
                        "vertical_speed_mps": threshold["state"]["vertical_speed_mps"],
                        "errors": threshold["errors"],
                    },
                    "first_wow_after_threshold": None
                    if touchdown is None
                    else {
                        "distance_to_threshold_m": touchdown["state"]["distance_to_threshold_m"],
                        "ias_mps": touchdown["state"]["ias_mps"],
                        "ias_kt": None
                        if touchdown["state"]["ias_mps"] is None
                        else touchdown["state"]["ias_mps"] * 1.94384,
                        "vertical_speed_mps": touchdown["state"]["vertical_speed_mps"],
                    },
                }
            )
    (collection_dir / "dataset_metrics.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return metrics


def main() -> None:
    parser = argparse.ArgumentParser(description="Export XPPython collection stdout logs into ML-friendly JSONL.")
    parser.add_argument("collection_dir")
    parser.add_argument(
        "--controller-config",
        default=str(ROOT / "config" / "ismpu_bridge_06r_smooth_glideslope_config.json"),
    )
    args = parser.parse_args()
    metrics = export_collection(Path(args.collection_dir), Path(args.controller_config) if args.controller_config else None)
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
