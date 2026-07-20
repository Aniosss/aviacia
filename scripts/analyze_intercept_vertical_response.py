from __future__ import annotations

"""Diagnose INTERCEPT vertical capture from exported controller telemetry.

This is an offline screen, not a flight-model simulator.  It ranks candidate
command surfaces on an already observed trajectory and reports oscillation,
oversink, and commanded-pitch statistics.  Live X-Plane replicas remain the
only acceptance evidence.
"""

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]


def _number(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.strip():
            value = json.loads(line)
            if isinstance(value, dict):
                rows.append(value)
    return rows


def _rms(values: list[float]) -> float | None:
    return math.sqrt(statistics.fmean(value * value for value in values)) if values else None


def _mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * min(max(fraction, 0.0), 1.0))]


def _sign_reversals(values: list[float], deadband: float = 0.5) -> int:
    previous = 0
    reversals = 0
    for value in values:
        sign = 1 if value > deadband else -1 if value < -deadband else 0
        if sign and previous and sign != previous:
            reversals += 1
        if sign:
            previous = sign
    return reversals


def _capture_rows(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    for record in records:
        if record.get("phase") != "INTERCEPT":
            continue
        guidance = record.get("guidance") if isinstance(record.get("guidance"), dict) else {}
        mode = guidance.get("vertical_mode") or guidance.get("vertical_guidance_mode")
        if not isinstance(mode, str) or not mode.startswith(
            ("intercept_capture_profile", "intercept_geometric_glideslope")
        ):
            continue
        state = record.get("state") if isinstance(record.get("state"), dict) else {}
        errors = record.get("errors") if isinstance(record.get("errors"), dict) else {}
        capture_error = _number(guidance.get("intercept_capture_error_m"))
        geometric_error = _number(errors.get("geometric_error_m"))
        if geometric_error is None:
            geometric_error = _number(guidance.get("geometric_altitude_error_m"))
        target_vs = _number(guidance.get("intercept_capture_target_vs_mps"))
        if target_vs is None:
            target_vs = _number(guidance.get("geometric_target_vs_mps"))
        if target_vs is None:
            target_vs = _number(guidance.get("intercept_geometric_vs_governor_target_vs_mps"))
        command = record.get("command") if isinstance(record.get("command"), dict) else {}
        pitch_cmd = _number(command.get("pitch_cmd_deg"))
        if pitch_cmd is None:
            pitch_cmd = _number(guidance.get("pitch_raw_cmd_deg"))
        result.append(
            {
                "mode": str(mode),
                "capture_error_m": capture_error if capture_error is not None else geometric_error,
                "target_vs_mps": target_vs,
                "vertical_speed_mps": _number(state.get("vertical_speed_mps")),
                "pitch_deg": _number(state.get("pitch_deg")),
                "q_deg_s": _number(state.get("q_deg_s")),
                "normal_accel_g": _number(state.get("normal_accel_g")),
                "pitch_cmd_deg": pitch_cmd,
                "intercept_vertical_damping_deg": _number(guidance.get("intercept_vertical_damping_deg")),
            }
        )
    return result


def analyze_records(records: list[dict[str, Any]]) -> dict[str, Any]:
    rows = _capture_rows(records)
    target_errors = [
        row["target_vs_mps"] - row["vertical_speed_mps"]
        for row in rows
        if row["target_vs_mps"] is not None and row["vertical_speed_mps"] is not None
    ]
    vertical_speeds = [row["vertical_speed_mps"] for row in rows if row["vertical_speed_mps"] is not None]
    oversink = [
        row
        for row in rows
        if row["target_vs_mps"] is not None
        and row["vertical_speed_mps"] is not None
        and row["vertical_speed_mps"] < min(row["target_vs_mps"] - 2.0, -6.5)
    ]
    climb = [row for row in rows if row["vertical_speed_mps"] is not None and row["vertical_speed_mps"] > 0.5]
    pitch_commands = [row["pitch_cmd_deg"] for row in rows if row["pitch_cmd_deg"] is not None]
    q_rates = [row["q_deg_s"] for row in rows if row["q_deg_s"] is not None]
    accelerations = [row["normal_accel_g"] for row in rows if row["normal_accel_g"] is not None]
    damping = [row["intercept_vertical_damping_deg"] for row in rows if row["intercept_vertical_damping_deg"] is not None]
    samples = len(rows)
    reversals = _sign_reversals(vertical_speeds)
    flags: list[str] = []
    if samples == 0:
        flags.append("no_intercept_vertical_capture_samples")
    if samples and len(oversink) / samples >= 0.05:
        flags.append("capture_oversink")
    if samples and len(climb) / samples >= 0.05:
        flags.append("capture_uncommanded_climb")
    if samples and reversals / max(samples, 1) >= 0.025:
        flags.append("capture_vertical_oscillation")
    if q_rates and max(abs(value) for value in q_rates) >= 6.0:
        flags.append("high_pitch_rate")
    if accelerations and max(abs(value - 1.0) for value in accelerations) >= 0.35:
        flags.append("normal_accel_excursion")
    if not q_rates:
        flags.append("pitch_rate_not_logged")
    if not accelerations:
        flags.append("acceleration_not_logged")

    return {
        "schema_version": 1,
        "capture_samples": samples,
        "vertical_speed_mps": {
            "min": min(vertical_speeds) if vertical_speeds else None,
            "max": max(vertical_speeds) if vertical_speeds else None,
            "sign_reversals": reversals,
            "sign_reversal_ratio": None if not samples else reversals / samples,
        },
        "target_tracking": {
            "vs_error_rms_mps": _rms(target_errors),
            "vs_error_p95_abs_mps": _percentile([abs(value) for value in target_errors], 0.95),
            "oversink_ratio": None if not samples else len(oversink) / samples,
            "uncommanded_climb_ratio": None if not samples else len(climb) / samples,
        },
        "command": {
            "pitch_cmd_mean_deg": _mean(pitch_commands),
            "pitch_cmd_p95_abs_deg": _percentile([abs(value) for value in pitch_commands], 0.95),
            "intercept_damping_mean_deg": _mean(damping),
            "intercept_damping_p95_abs_deg": _percentile([abs(value) for value in damping], 0.95),
        },
        "dynamics": {
            "q_rate_p95_abs_deg_s": _percentile([abs(value) for value in q_rates], 0.95),
            "normal_accel_p95_abs_deviation_g": _percentile([abs(value - 1.0) for value in accelerations], 0.95),
        },
        "flags": flags,
    }


def replay_command_surface(records: list[dict[str, Any]], config: dict[str, Any]) -> dict[str, Any]:
    """Evaluate only the INTERCEPT vertical command formula on recorded states.

    This cannot predict the aircraft's future state. It screens candidate
    gains for aggressive command surfaces before an expensive live replica.
    """
    kp = float(config.get("altitude_hold_kp", 0.015))
    vs_gain = float(config.get("altitude_hold_vs_gain", 0.35))
    attitude_gain = float(config.get("pitch_attitude_damping_gain", 0.0))
    rate_gain = float(config.get("pitch_rate_damping_gain", 0.0))
    damping_enabled = bool(config.get("intercept_vertical_damping_enabled", False))
    max_pitch = abs(float(config.get("max_pitch_command_deg", 11.0)))
    commands: list[float] = []
    observed_commands: list[float] = []
    command_deltas: list[float] = []
    sign_disagreements = 0
    missing_q = 0
    for row in _capture_rows(records):
        error = row["capture_error_m"]
        target_vs = row["target_vs_mps"]
        actual_vs = row["vertical_speed_mps"]
        if error is None or target_vs is None or actual_vs is None:
            continue
        command = kp * error + vs_gain * (target_vs - actual_vs)
        if damping_enabled:
            pitch = row["pitch_deg"]
            q_rate = row["q_deg_s"]
            if pitch is not None:
                command -= attitude_gain * pitch
            if q_rate is None:
                missing_q += 1
            else:
                command -= rate_gain * q_rate
        command = max(-max_pitch, min(max_pitch, command))
        commands.append(command)
        observed_command = row["pitch_cmd_deg"]
        if observed_command is not None:
            observed_commands.append(observed_command)
            command_deltas.append(command - observed_command)
            if abs(command) >= 0.25 and abs(observed_command) >= 0.25 and command * observed_command < 0.0:
                sign_disagreements += 1
    rates = [abs(current - previous) for previous, current in zip(commands, commands[1:])]
    saturation_ratio = None if not commands else sum(abs(value) >= max_pitch - 1e-9 for value in commands) / len(commands)
    risk_flags: list[str] = []
    p95_abs = _percentile([abs(value) for value in commands], 0.95)
    p95_step = _percentile(rates, 0.95)
    delta_p95 = _percentile([abs(value) for value in command_deltas], 0.95)
    sign_disagreement_ratio = None if not observed_commands else sign_disagreements / len(observed_commands)
    if not commands:
        risk_flags.append("no_replayable_capture_samples")
    if saturation_ratio is not None and saturation_ratio > 0.02:
        risk_flags.append("pitch_saturation_risk")
    if p95_abs is not None and p95_abs > 5.0:
        risk_flags.append("large_pitch_surface")
    if p95_step is not None and p95_step > 1.0:
        risk_flags.append("pitch_step_risk")
    if delta_p95 is not None and delta_p95 > 0.75:
        risk_flags.append("recorded_command_differs_from_capture_surface")
    if sign_disagreement_ratio is not None and sign_disagreement_ratio > 0.1:
        risk_flags.append("recorded_command_sign_differs_from_capture_surface")
    if damping_enabled and missing_q:
        risk_flags.append("rate_damping_unobservable_in_source_run")
    return {
        "altitude_hold_kp": kp,
        "altitude_hold_vs_gain": vs_gain,
        "intercept_vertical_damping_enabled": damping_enabled,
        "replayed_samples": len(commands),
        "missing_q_samples": missing_q,
        "pitch_cmd_p95_abs_deg": p95_abs,
        "pitch_cmd_p95_step_deg": p95_step,
        "pitch_cmd_saturation_ratio": saturation_ratio,
        "recorded_command_comparison": {
            "paired_samples": len(observed_commands),
            "recorded_pitch_cmd_p95_abs_deg": _percentile([abs(value) for value in observed_commands], 0.95),
            "capture_surface_minus_recorded_rms_deg": _rms(command_deltas),
            "capture_surface_minus_recorded_p95_abs_deg": delta_p95,
            "sign_disagreement_ratio": sign_disagreement_ratio,
        },
        "risk_flags": risk_flags,
    }


def _load_config(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict) or "profiles" in payload:
        raise ValueError(f"expected controller JSON config, not a profile manifest: {path}")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze/replay INTERCEPT vertical capture from telemetry JSONL.")
    parser.add_argument("--telemetry", required=True)
    parser.add_argument("--configs", nargs="*", default=[])
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    telemetry_path = Path(args.telemetry)
    if not telemetry_path.is_absolute():
        telemetry_path = ROOT / telemetry_path
    records = _read_jsonl(telemetry_path)
    report: dict[str, Any] = {
        "telemetry": str(telemetry_path),
        "analysis": analyze_records(records),
        "candidate_surface_replays": {},
        "limitations": [
            "Counterfactual replay holds the observed aircraft trajectory fixed.",
            "It rejects aggressive command surfaces but cannot establish live flight acceptance.",
        ],
    }
    for value in args.configs:
        path = Path(value)
        if not path.is_absolute():
            path = ROOT / path
        report["candidate_surface_replays"][path.stem] = replay_command_surface(records, _load_config(path))
    output = json.dumps(report, ensure_ascii=False, indent=2)
    if args.out:
        path = Path(args.out)
        if not path.is_absolute():
            path = ROOT / path
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(output + "\n", encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
