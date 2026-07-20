"""Screen a recorded trace against the controller's pitch-pulse admission gates.

This is deliberately read-only: it reconstructs whether an already recorded
trajectory contained a continuous, safe pulse-admission interval.  It does not
arm a pulse, change a PID gain, or create a training label.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
GUARD_KEYS = (
    "intercept_capture_sink_guard_active",
    "intercept_geometric_oversink_guard_active",
    "approach_geometric_oversink_guard_active",
    "intercept_geometric_vs_governor_active",
    "intercept_high_path_recovery_active",
    "final_below_profile_guard_active",
    "above_profile_capture_active",
    "real_profile_vs_damper_active",
)


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _mapping(record: dict[str, Any], key: str) -> dict[str, Any]:
    value = record.get(key)
    return value if isinstance(value, dict) else {}


def _active(value: object) -> bool:
    number = _number(value)
    return number is not None and bool(number)


def _target_vs(guidance: dict[str, Any]) -> float | None:
    return _number(guidance.get("glideslope_target_vs_mps")) or _number(
        guidance.get("geometric_target_vs_mps")
    )


def _limit(config: dict[str, Any], name: str, default: float = math.inf) -> float:
    value = _number(config.get(name))
    return default if value is None else value


def _stability_distance_limit(config: dict[str, Any], name: str, fallback: float) -> float:
    if not bool(config.get("system_id_pitch_pulse_stability_window_enabled", False)):
        return fallback
    return _limit(config, name, fallback)


def _reason(
    record: dict[str, Any],
    config: dict[str, Any],
    *,
    previous: dict[str, float | None],
) -> tuple[str, dict[str, float | str | None]]:
    state = _mapping(record, "state")
    guidance = _mapping(record, "guidance")
    command = _mapping(record, "command")
    phase = record.get("phase") if isinstance(record.get("phase"), str) else None
    mode = guidance.get("vertical_guidance_mode")
    sim_time = _number(record.get("sim_time_s"))
    vertical_speed = _number(state.get("vertical_speed_mps"))
    ias = _number(state.get("indicated_airspeed_mps"))
    distance = _number(state.get("distance_to_threshold_m"))
    geometric_error = _number(guidance.get("geometric_altitude_error_m"))
    target_vs = _target_vs(guidance)
    q_deg_s = _number(state.get("q_deg_s"))
    base_command = _number(guidance.get("pitch_pre_system_id_cmd_deg"))
    applied_command = _number(command.get("elevator_cmd_g"))

    dt_s = None
    if sim_time is not None and previous["sim_time_s"] is not None:
        candidate = sim_time - float(previous["sim_time_s"])
        if candidate > 1e-6:
            dt_s = candidate
    vertical_accel = None
    if vertical_speed is not None and previous["vertical_speed_mps"] is not None and dt_s is not None:
        vertical_accel = (vertical_speed - float(previous["vertical_speed_mps"])) / dt_s
    geometric_error_rate = None
    if geometric_error is not None and previous["geometric_error_m"] is not None and dt_s is not None:
        geometric_error_rate = (geometric_error - float(previous["geometric_error_m"])) / dt_s
    tracking_error = None
    if base_command is not None and previous["applied_command_deg"] is not None:
        tracking_error = base_command - float(previous["applied_command_deg"])

    snapshot: dict[str, float | str | None] = {
        "sim_time_s": sim_time,
        "phase": phase,
        "distance_to_threshold_m": distance,
        "vertical_speed_mps": vertical_speed,
        "target_vs_mps": target_vs,
        "target_vs_error_mps": target_vs - vertical_speed if target_vs is not None and vertical_speed is not None else None,
        "vertical_accel_mps2": vertical_accel,
        "geometric_altitude_error_m": geometric_error,
        "geometric_error_rate_mps": geometric_error_rate,
        "pitch_rate_deg_s": q_deg_s,
        "pitch_tracking_error_deg": tracking_error,
    }

    if phase != "INTERCEPT" and not (
        bool(config.get("system_id_pitch_pulse_allow_approach", False)) and phase == "APPROACH"
    ):
        reason = "phase"
    elif phase == "INTERCEPT" and mode != "intercept_geometric_glideslope":
        reason = "vertical_guidance"
    elif phase == "APPROACH" and mode != "glideslope_vs_hold_blended_geometry":
        reason = "vertical_guidance"
    elif _active(state.get("weight_on_wheels")):
        reason = "weight_on_wheels"
    elif vertical_speed is None:
        reason = "vertical_speed_nonfinite"
    elif abs(vertical_speed) > max(0.0, _limit(config, "system_id_pitch_pulse_max_abs_vs_mps", 0.0)):
        reason = "vertical_speed"
    elif ias is None:
        reason = "ias_nonfinite"
    elif ias < _limit(config, "system_id_pitch_pulse_min_ias_mps", 0.0):
        reason = "ias_low"
    elif ias > _limit(config, "system_id_pitch_pulse_max_ias_mps"):
        reason = "ias_high"
    elif distance is None:
        reason = "distance_nonfinite"
    elif distance < _stability_distance_limit(
        config,
        "system_id_pitch_pulse_stability_min_distance_m",
        _limit(config, "system_id_pitch_pulse_min_distance_m", 0.0),
    ):
        reason = "stability_distance_low"
    elif distance > _stability_distance_limit(
        config,
        "system_id_pitch_pulse_stability_max_distance_m",
        _limit(config, "system_id_pitch_pulse_max_distance_m"),
    ):
        reason = "stability_distance_high"
    elif geometric_error is None:
        reason = "geometric_error_nonfinite"
    elif abs(geometric_error) > max(0.0, _limit(config, "system_id_pitch_pulse_max_abs_geometric_error_m")):
        reason = "geometric_error"
    elif bool(config.get("system_id_pitch_pulse_require_quasi_stationary", False)):
        target_vs_error = snapshot["target_vs_error_mps"]
        if target_vs_error is None:
            reason = "target_vs_nonfinite"
        elif abs(float(target_vs_error)) > _limit(config, "system_id_pitch_pulse_max_abs_target_vs_error_mps"):
            reason = "target_vs_error"
        elif vertical_accel is None:
            reason = "vertical_accel_nonfinite"
        elif abs(vertical_accel) > _limit(config, "system_id_pitch_pulse_max_abs_vs_accel_mps2"):
            reason = "vertical_accel"
        elif q_deg_s is None:
            reason = "pitch_rate_nonfinite"
        elif abs(q_deg_s) > _limit(config, "system_id_pitch_pulse_max_abs_pitch_rate_deg_s"):
            reason = "pitch_rate"
        elif math.isfinite(_limit(config, "system_id_pitch_pulse_max_abs_geometric_error_rate_mps")) and geometric_error_rate is None:
            reason = "geometric_error_rate_nonfinite"
        elif math.isfinite(_limit(config, "system_id_pitch_pulse_max_abs_geometric_error_rate_mps")) and abs(geometric_error_rate) > _limit(config, "system_id_pitch_pulse_max_abs_geometric_error_rate_mps"):
            reason = "geometric_error_rate"
        else:
            reason = "stable"
    elif math.isfinite(_limit(config, "system_id_pitch_pulse_max_abs_base_command_tracking_error_deg")):
        if tracking_error is None:
            reason = "pitch_tracking_nonfinite"
        elif abs(tracking_error) > max(0.0, _limit(config, "system_id_pitch_pulse_max_abs_base_command_tracking_error_deg")):
            reason = "pitch_tracking"
        else:
            reason = "stable"
    else:
        reason = "stable"

    if reason == "stable" and any(_active(guidance.get(key)) for key in GUARD_KEYS):
        reason = "safety_guard"

    previous.update(
        {
            "sim_time_s": sim_time,
            "vertical_speed_mps": vertical_speed,
            "geometric_error_m": geometric_error,
            "applied_command_deg": applied_command,
        }
    )
    return reason, snapshot


def screen_records(records: list[dict[str, Any]], config: dict[str, Any]) -> dict[str, Any]:
    """Return fail-closed admission evidence for a recorded trajectory."""
    previous: dict[str, float | None] = {
        "sim_time_s": None,
        "vertical_speed_mps": None,
        "geometric_error_m": None,
        "applied_command_deg": None,
    }
    reasons: Counter[str] = Counter()
    current: list[dict[str, float | str | None]] = []
    longest: list[dict[str, float | str | None]] = []
    first_arm_snapshot: dict[str, float | str | None] | None = None
    arm_min_distance_m = _limit(config, "system_id_pitch_pulse_min_distance_m", 0.0)
    arm_max_distance_m = _limit(config, "system_id_pitch_pulse_max_distance_m")
    required_s = max(0.0, _limit(config, "system_id_pitch_pulse_required_stable_s", 0.0))
    for record in records:
        reason, snapshot = _reason(record, config, previous=previous)
        reasons[reason] += 1
        if reason == "stable":
            current.append(snapshot)
            if len(current) > len(longest):
                longest = current[:]
            if len(current) >= 2:
                start = _number(current[0].get("sim_time_s"))
                end = _number(current[-1].get("sim_time_s"))
                stable_elapsed_s = end - start if start is not None and end is not None else -math.inf
            else:
                stable_elapsed_s = 0.0
            distance = _number(snapshot.get("distance_to_threshold_m"))
            if (
                first_arm_snapshot is None
                and stable_elapsed_s + 1e-9 >= required_s
                and distance is not None
                and arm_min_distance_m <= distance <= arm_max_distance_m
            ):
                first_arm_snapshot = snapshot
        else:
            current = []

    duration_s = 0.0
    if len(longest) >= 2:
        start = _number(longest[0].get("sim_time_s"))
        end = _number(longest[-1].get("sim_time_s"))
        if start is not None and end is not None and end >= start:
            duration_s = end - start
    return {
        "schema_version": 1,
        "kind": "offline_pitch_pulse_admission_screen",
        "record_count": len(records),
        "required_stable_s": required_s,
        "stable_tick_count": reasons.get("stable", 0),
        "blocking_reason_counts": dict(sorted((key, value) for key, value in reasons.items() if key != "stable")),
        "longest_stable_window": {
            "sample_count": len(longest),
            "duration_s": duration_s,
            "first": longest[0] if longest else None,
            "last": longest[-1] if longest else None,
        },
        "would_satisfy_dwell": bool(longest) and duration_s + 1e-9 >= required_s,
        "would_arm_at_operating_point": first_arm_snapshot is not None,
        "first_arm_snapshot": first_arm_snapshot,
        "live_pulse_authorized": False,
        "pid_retune_allowed": False,
        "analysis_limit": "Offline trace screen only; a fresh, separately reviewed live diagnostic is still required.",
    }


def _load_records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path)
    parser.add_argument("--config", required=True, type=Path, help="Materialized controller JSON used for the trace.")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    report = screen_records(_load_records(args.ticks), json.loads(args.config.read_text(encoding="utf-8")))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "would_satisfy_dwell": report["would_satisfy_dwell"]}))


if __name__ == "__main__":
    main()
