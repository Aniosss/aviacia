from __future__ import annotations

"""Replay recorded state telemetry through controller configurations offline.

The aircraft trajectory is fixed, so this is only a candidate screen.  Unlike
the narrow VS-term analyzer, this replays the controller phase machine and is
therefore suitable for checking an ``INTERCEPT -> APPROACH`` handoff before a
live X-Plane screen.
"""

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.glideslope_controller import CascadedApproachController, ControllerConfig, load_config
from xp_pid_bridge.packets import SimulatorState


KT_TO_MPS = 0.514444
TELEMETRY_HZ = 20.0


def _number(value: Any) -> float:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return math.nan


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        value = json.loads(line)
        if isinstance(value, dict):
            rows.append(value)
    return rows


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * min(max(fraction, 0.0), 1.0))]


def _sign_reversals(values: list[float], deadband: float = 0.25) -> int:
    previous = 0
    reversals = 0
    for value in values:
        sign = 1 if value > deadband else -1 if value < -deadband else 0
        if sign and previous and sign != previous:
            reversals += 1
        if sign:
            previous = sign
    return reversals


def _summary(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "min": None, "max": None, "peak_to_peak": None, "abs_p95": None}
    return {
        "count": len(values),
        "min": min(values),
        "max": max(values),
        "peak_to_peak": max(values) - min(values),
        "abs_p95": _percentile([abs(value) for value in values], 0.95),
    }


def _weather(record: dict[str, Any]) -> tuple[float, float]:
    scenario = record.get("scenario") if isinstance(record.get("scenario"), dict) else {}
    weather = scenario.get("weather") if isinstance(scenario.get("weather"), dict) else {}
    direction = _number(weather.get("wind_dir_deg"))
    speed_mps = _number(weather.get("wind_speed_kt")) * KT_TO_MPS
    if math.isfinite(direction) and math.isfinite(speed_mps):
        return direction, speed_mps
    state = record.get("state") if isinstance(record.get("state"), dict) else {}
    return _number(state.get("wind_dir_true_deg")), _number(state.get("wind_speed_mps"))


def simulator_state_from_record(
    record: dict[str, Any],
    sim_time_s: float,
    wind_dir_deg: float,
    wind_speed_mps: float,
) -> SimulatorState:
    state = record.get("state") if isinstance(record.get("state"), dict) else {}
    errors = record.get("errors") if isinstance(record.get("errors"), dict) else {}
    controller_tick = "packet_sequence" in record and "indicated_airspeed_mps" in state
    heading_deg = _number(state.get("heading_deg" if not controller_tick else "yaw_deg"))
    heading_error_deg = _number(
        state.get("heading_error_deg") if controller_tick else errors.get("heading_deg")
    )
    runway_heading_deg = (heading_deg - heading_error_deg) % 360.0 if math.isfinite(heading_deg) and math.isfinite(heading_error_deg) else math.nan
    wind_delta = math.radians(wind_dir_deg - runway_heading_deg) if math.isfinite(wind_dir_deg) and math.isfinite(runway_heading_deg) else math.nan
    feedback = record.get("actuator_feedback") if isinstance(record.get("actuator_feedback"), dict) else {}
    return SimulatorState(
        sim_time_s=sim_time_s,
        flight_phase=0,
        weight_on_wheels=1 if bool(state.get("weight_on_wheels")) else 0,
        latitude_deg=_number(state.get("latitude_deg" if controller_tick else "lat_deg")),
        longitude_deg=_number(state.get("longitude_deg" if controller_tick else "lon_deg")),
        local_x_m=_number(state.get("local_x_m")),
        local_y_m=_number(state.get("local_y_m")),
        local_z_m=_number(state.get("local_z_m")),
        radio_altitude_m=_number(state.get("radio_altitude_m")),
        baro_altitude_m=_number(state.get("baro_altitude_m")),
        indicated_airspeed_mps=_number(state.get("indicated_airspeed_mps" if controller_tick else "ias_mps")),
        true_airspeed_mps=_number(state.get("true_airspeed_mps" if controller_tick else "ias_mps")),
        ground_speed_mps=_number(state.get("ground_speed_mps")),
        vertical_speed_mps=_number(state.get("vertical_speed_mps")),
        pitch_deg=_number(state.get("pitch_deg")),
        roll_deg=_number(state.get("roll_deg")),
        yaw_deg=_number(state.get("yaw_deg")) if controller_tick else heading_deg,
        p_deg_s=_number(state.get("p_deg_s")),
        q_deg_s=_number(state.get("q_deg_s")),
        r_deg_s=_number(state.get("r_deg_s")),
        normal_accel_g=_number(state.get("normal_accel_g")),
        longitudinal_accel_mps2=_number(state.get("longitudinal_accel_mps2")),
        lateral_accel_mps2=_number(state.get("lateral_accel_mps2")),
        heading_error_deg=heading_error_deg,
        lateral_deviation_m=_number(state.get("lateral_deviation_m")),
        localizer_deviation_dots=_number(
            state.get("localizer_deviation_dots") if controller_tick else errors.get("localizer_dots")
        ),
        glideslope_deviation_dots=_number(
            state.get("glideslope_deviation_dots") if controller_tick else errors.get("glideslope_dots")
        ),
        distance_to_threshold_m=_number(state.get("distance_to_threshold_m")),
        runway_heading_deg=runway_heading_deg,
        wind_dir_true_deg=wind_dir_deg,
        wind_speed_mps=wind_speed_mps,
        crosswind_mps=wind_speed_mps * math.sin(wind_delta) if math.isfinite(wind_delta) else math.nan,
        headwind_mps=wind_speed_mps * math.cos(wind_delta) if math.isfinite(wind_delta) else math.nan,
        yoke_pitch_ratio=_number(feedback.get("yoke_pitch_ratio")),
        cockpit_yoke_pitch_ratio=_number(feedback.get("cockpit_yoke_pitch_ratio")),
        elevator_trim_ratio=_number(feedback.get("elevator_trim_ratio")),
        override_joystick=1.0 if bool(feedback.get("override_joystick")) else 0.0,
        override_joystick_pitch=1.0 if bool(feedback.get("override_joystick_pitch")) else 0.0,
        override_joystick_roll=1.0 if bool(feedback.get("override_joystick_roll")) else 0.0,
        override_joystick_heading=math.nan,
        fault_flags=int(_number(state.get("fault_flags"))) if controller_tick else 0,
    )


def replay_records(records: list[dict[str, Any]], config: ControllerConfig) -> dict[str, Any]:
    controller = CascadedApproachController(config)
    if not records:
        return {"sample_count": 0, "reason": "telemetry_empty"}
    wind_dir_deg, wind_speed_mps = _weather(records[0])
    elevator_commands: list[float] = []
    raw_pitch_commands: list[float] = []
    roll_commands: list[float] = []
    recorded_pitch_commands: list[float] = []
    phases: list[str] = []
    blend_weights: list[float] = []
    output_handoff_weights: list[float] = []
    output_handoff_elapsed_s: list[float] = []
    output_handoff_active_ticks = 0
    integral_corrections: list[float] = []
    integral_errors: list[float] = []
    integral_active_ticks = 0
    capture_line_active_ticks = 0
    capture_sink_guard_active_ticks = 0
    capture_sink_guard_floor_deg: list[float] = []
    capture_offset_sources: Counter[str] = Counter()
    capture_target_vs_mps: list[float] = []
    capture_error_m: list[float] = []
    final_axis_active_ticks = 0
    final_axis_reasons: Counter[str] = Counter()
    closure_boost_ticks = 0
    drift_active_ticks = 0
    drift_reasons: Counter[str] = Counter()
    drift_corrections: list[float] = []
    transitions: list[dict[str, Any]] = []
    previous_phase: str | None = None
    previous_seq: float | None = None
    sim_time_s = 0.0
    for index, record in enumerate(records):
        seq = _number(record.get("seq"))
        if not math.isfinite(seq):
            seq = _number(record.get("packet_sequence"))
        if index:
            seq_step = seq - previous_seq if math.isfinite(seq) and previous_seq is not None else 1.0
            sim_time_s += min(max(seq_step / TELEMETRY_HZ, config.min_dt_s), config.max_dt_s)
        previous_seq = seq if math.isfinite(seq) else previous_seq
        state = simulator_state_from_record(record, sim_time_s, wind_dir_deg, wind_speed_mps)
        command = controller.update(state)
        phase = controller.phase
        phases.append(phase)
        if previous_phase is not None and phase != previous_phase:
            transitions.append(
                {
                    "from": previous_phase,
                    "to": phase,
                    "sequence": record.get("seq", record.get("packet_sequence")),
                    "distance_to_threshold_m": state.distance_to_threshold_m,
                }
            )
        previous_phase = phase
        if math.isfinite(command.elevator_cmd_g):
            elevator_commands.append(command.elevator_cmd_g)
        raw_pitch_command = _number(controller.last_guidance.get("pitch_raw_cmd_deg"))
        if math.isfinite(raw_pitch_command):
            raw_pitch_commands.append(raw_pitch_command)
        if math.isfinite(command.aileron_cmd_deg):
            roll_commands.append(command.aileron_cmd_deg)
        logged = record.get("command") if isinstance(record.get("command"), dict) else {}
        guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
        value = _number(guidance.get("pitch_raw_cmd_deg"))
        if not math.isfinite(value):
            value = _number(logged.get("pitch_cmd_deg"))
        if math.isfinite(value):
            recorded_pitch_commands.append(value)
        weight = _number(controller.last_guidance.get("intercept_approach_vertical_blend_weight"))
        if math.isfinite(weight) and weight > 0.0:
            blend_weights.append(weight)
        if bool(controller.last_guidance.get("approach_vertical_handoff_active")):
            output_handoff_active_ticks += 1
            output_weight = _number(controller.last_guidance.get("approach_vertical_handoff_weight"))
            if math.isfinite(output_weight):
                output_handoff_weights.append(output_weight)
            output_elapsed_s = _number(controller.last_guidance.get("approach_vertical_handoff_elapsed_s"))
            if math.isfinite(output_elapsed_s):
                output_handoff_elapsed_s.append(output_elapsed_s)
        final_axis_reason = controller.last_guidance.get("final_axis_convergence_reason")
        if isinstance(final_axis_reason, str):
            final_axis_reasons[final_axis_reason] += 1
        if bool(controller.last_guidance.get("final_axis_convergence_active")):
            final_axis_active_ticks += 1
        if bool(controller.last_guidance.get("final_axis_convergence_closure_boost_applied")):
            closure_boost_ticks += 1
        drift_reason = controller.last_guidance.get("drift_compensation_reason")
        if isinstance(drift_reason, str):
            drift_reasons[drift_reason] += 1
        if bool(controller.last_guidance.get("drift_compensation_active")):
            drift_active_ticks += 1
            correction = _number(controller.last_guidance.get("drift_compensation_intercept_angle_deg"))
            if math.isfinite(correction):
                drift_corrections.append(correction)
        if bool(controller.last_guidance.get("approach_vs_integral_active")):
            integral_active_ticks += 1
            correction = _number(controller.last_guidance.get("approach_vs_integral_correction_deg"))
            if math.isfinite(correction):
                integral_corrections.append(correction)
            error = _number(controller.last_guidance.get("approach_vs_integral_error_m"))
            if math.isfinite(error):
                integral_errors.append(error)
        capture_offset_source = controller.last_guidance.get("intercept_capture_offset_source")
        if isinstance(capture_offset_source, str):
            capture_offset_sources[capture_offset_source] += 1
        capture_active = bool(controller.last_guidance.get("above_profile_capture_active"))
        if capture_active:
            capture_line_active_ticks += 1
            target_vs = _number(controller.last_guidance.get("geometric_target_vs_mps"))
            if math.isfinite(target_vs):
                capture_target_vs_mps.append(target_vs)
            error = _number(controller.last_guidance.get("intercept_capture_error_m"))
            if math.isfinite(error):
                capture_error_m.append(error)
        if bool(controller.last_guidance.get("intercept_capture_sink_guard_active")):
            capture_sink_guard_active_ticks += 1
            floor = _number(controller.last_guidance.get("intercept_capture_sink_guard_pitch_floor_deg"))
            if math.isfinite(floor):
                capture_sink_guard_floor_deg.append(floor)
    elevator_command_steps = [
        abs(current - previous) for previous, current in zip(elevator_commands, elevator_commands[1:])
    ]
    raw_pitch_command_steps = [
        abs(current - previous) for previous, current in zip(raw_pitch_commands, raw_pitch_commands[1:])
    ]
    roll_command_steps = [
        abs(current - previous) for previous, current in zip(roll_commands, roll_commands[1:])
    ]
    return {
        "sample_count": len(records),
        "assumptions": {
            "fixed_trajectory": True,
            "sim_time_source": "sequence_at_20_hz_clamped_to_controller_dt",
            "fault_flags": "cleared",
        },
        "phase_counts": dict(sorted(Counter(phases).items())),
        "phase_transitions": transitions,
        "counterfactual_elevator_command_g": {
            **_summary(elevator_commands),
            "step_abs_p95": _percentile(elevator_command_steps, 0.95),
            "sign_reversals": _sign_reversals(elevator_commands),
        },
        "counterfactual_raw_pitch_command_deg": {
            **_summary(raw_pitch_commands),
            "step_abs_p95": _percentile(raw_pitch_command_steps, 0.95),
            "sign_reversals": _sign_reversals(raw_pitch_commands),
        },
        # Kept for reports created before the actuator/raw-command split.
        "counterfactual_pitch_command": {
            **_summary(elevator_commands),
            "step_abs_p95": _percentile(elevator_command_steps, 0.95),
            "sign_reversals": _sign_reversals(elevator_commands),
            "deprecated_alias_of": "counterfactual_elevator_command_g",
        },
        "counterfactual_roll_command": {
            **_summary(roll_commands),
            "step_abs_p95": _percentile(roll_command_steps, 0.95),
            "sign_reversals": _sign_reversals(roll_commands),
        },
        "recorded_pitch_command": _summary(recorded_pitch_commands),
        "lateral_final_axis": {
            "active_ticks": final_axis_active_ticks,
            "active_ratio": final_axis_active_ticks / len(records),
            "reasons": dict(sorted(final_axis_reasons.items())),
            "closure_boost_active_ticks": closure_boost_ticks,
            "closure_boost_active_ratio": closure_boost_ticks / len(records),
        },
        "drift_compensation": {
            "active_ticks": drift_active_ticks,
            "active_ratio": drift_active_ticks / len(records),
            "reasons": dict(sorted(drift_reasons.items())),
            "intercept_angle_deg": _summary(drift_corrections),
        },
        "vertical_handoff": {
            "blend_active_ticks": len(blend_weights),
            "blend_weight_min": min(blend_weights) if blend_weights else None,
            "blend_weight_max": max(blend_weights) if blend_weights else None,
        },
        "approach_vertical_output_handoff": {
            "active_ticks": output_handoff_active_ticks,
            "active_ratio": output_handoff_active_ticks / len(records),
            "weight": _summary(output_handoff_weights),
            "elapsed_s": _summary(output_handoff_elapsed_s),
        },
        "vertical_integral": {
            "active_ticks": integral_active_ticks,
            "active_ratio": integral_active_ticks / len(records),
            "correction_deg": _summary(integral_corrections),
            "integrated_error_m": _summary(integral_errors),
        },
        "vertical_capture": {
            "line_active_ticks": capture_line_active_ticks,
            "line_active_ratio": capture_line_active_ticks / len(records),
            "sink_guard_active_ticks": capture_sink_guard_active_ticks,
            "sink_guard_active_ratio": capture_sink_guard_active_ticks / len(records),
            "sink_guard_pitch_floor_deg": {
                **_summary(capture_sink_guard_floor_deg),
                "positive_ratio": (
                    None
                    if not capture_sink_guard_floor_deg
                    else sum(value > 1e-6 for value in capture_sink_guard_floor_deg)
                    / len(capture_sink_guard_floor_deg)
                ),
            },
            "offset_sources": dict(sorted(capture_offset_sources.items())),
            "target_vs_mps": _summary(capture_target_vs_mps),
            "capture_error_m": _summary(capture_error_m),
        },
        "limitations": [
            "The trajectory is recorded and fixed; this cannot establish X-Plane acceptance.",
            "Replay reconstructs controller time from telemetry sequence at 20 Hz.",
        ],
    }


def _load_manifest(path: Path) -> list[tuple[str, ControllerConfig]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    entries = payload.get("profiles", payload) if isinstance(payload, dict) else payload
    if not isinstance(entries, list):
        raise ValueError(f"profile manifest must contain profiles: {path}")
    result: list[tuple[str, ControllerConfig]] = []
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        name = entry.get("name")
        source = entry.get("base_config") or entry.get("config")
        overrides = entry.get("overrides")
        if not isinstance(name, str) or not isinstance(source, str) or not isinstance(overrides, dict):
            raise ValueError(f"profile requires name, base_config/config, and overrides: {entry}")
        source_path = Path(source)
        if not source_path.is_absolute():
            source_path = ROOT / source_path
        raw = json.loads(source_path.read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise ValueError(f"controller config must be an object: {source_path}")
        for key, value in overrides.items():
            if "." in str(key):
                raise ValueError(f"nested override is unsupported in offline controller replay: {key}")
            raw[str(key)] = value
        generated = ROOT / "runs" / ".offline_controller_replay" / f"{name}.json"
        generated.parent.mkdir(parents=True, exist_ok=True)
        generated.write_text(json.dumps(raw), encoding="utf-8")
        result.append((name, load_config(generated)))
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--telemetry", type=Path, required=True)
    parser.add_argument("--profiles", type=Path, required=True, help="Profile manifest with flat controller overrides.")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    telemetry = args.telemetry if args.telemetry.is_absolute() else ROOT / args.telemetry
    profiles = args.profiles if args.profiles.is_absolute() else ROOT / args.profiles
    out = args.out if args.out.is_absolute() else ROOT / args.out
    records = _read_jsonl(telemetry)
    report = {
        "schema_version": 1,
        "kind": "offline_controller_telemetry_replay",
        "telemetry": str(telemetry.resolve()),
        "profiles": str(profiles.resolve()),
        "results": {name: replay_records(records, config) for name, config in _load_manifest(profiles)},
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
