"""Diagnose coupling between the above-profile energy guard and throttle.

This reads recorded controller telemetry only.  It does not replay flight
dynamics or approve a PID change: it makes guard state transitions and their
near-term throttle consequences explicit before a live controller experiment.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any


def _finite(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _flag(value: Any) -> bool:
    if isinstance(value, bool):
        return value
    number = _finite(value)
    return number is not None and number != 0.0


def _mapping(record: dict[str, Any], name: str) -> dict[str, Any]:
    nested = record.get(name)
    return nested if isinstance(nested, dict) else record


def _field(record: dict[str, Any], section: str, name: str) -> Any:
    nested = _mapping(record, section)
    return nested.get(name, record.get(name))


def _number_field(record: dict[str, Any], section: str, name: str) -> float | None:
    return _finite(_field(record, section, name))


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = round((len(ordered) - 1) * min(max(fraction, 0.0), 1.0))
    return ordered[index]


def _series(values: list[float]) -> dict[str, float | None]:
    if not values:
        return {"min": None, "mean": None, "max": None, "peak_to_peak": None, "p95": None}
    return {
        "min": min(values),
        "mean": sum(values) / len(values),
        "max": max(values),
        "peak_to_peak": max(values) - min(values),
        "p95": _percentile(values, 0.95),
    }


def _absolute_step_p95(values: list[float]) -> float | None:
    return _percentile([abs(current - previous) for previous, current in zip(values, values[1:])], 0.95)


def _time_s(record: dict[str, Any], fallback: float) -> float:
    for section, name in (("state", "sim_time_s"), ("record", "sim_time_s"), ("record", "elapsed_after_spawn_s")):
        value = _number_field(record, section, name)
        if value is not None:
            return value
    return fallback


def _snapshot(record: dict[str, Any], index: int) -> dict[str, Any]:
    return {
        "index": index,
        "time_s": _time_s(record, float(index)),
        "phase": str(record.get("phase") or ""),
        "distance_to_threshold_m": _number_field(record, "state", "distance_to_threshold_m"),
        "geometric_altitude_error_m": _number_field(record, "guidance", "geometric_altitude_error_m"),
        "glideslope_dots": _number_field(record, "state", "glideslope_deviation_dots"),
        "vertical_speed_mps": _number_field(record, "state", "vertical_speed_mps"),
        "target_vs_mps": _number_field(record, "guidance", "glideslope_target_vs_mps"),
        "ias_mps": _number_field(record, "state", "indicated_airspeed_mps"),
        "throttle_left_norm": _number_field(record, "command", "throttle_left_norm"),
        "pitch_raw_cmd_deg": _number_field(record, "guidance", "pitch_raw_cmd_deg"),
        "control_dt_s": _number_field(record, "guidance", "control_dt_s"),
        "energy_guard_active": _flag(_field(record, "guidance", "above_profile_energy_guard_active")),
        "energy_guard_reason": str(_field(record, "guidance", "above_profile_energy_guard_reason") or "off"),
        "energy_guard_throttle_cap": _number_field(
            record, "guidance", "above_profile_energy_guard_throttle_cap"
        ),
        "low_ias_guard_active": _flag(_field(record, "guidance", "low_ias_guard_active")),
        "energy_guard_bypass_active": _flag(
            _field(record, "guidance", "approach_vs_feedback_oversink_bypass_active")
        ),
        "above_profile_capture_active": _flag(_field(record, "guidance", "above_profile_capture_active")),
        "high_path_recovery_active": _flag(
            _field(record, "guidance", "intercept_high_path_recovery_active")
        ),
    }


def replay_energy_guard_release_cap(
    samples: list[dict[str, Any]], *, release_rate_norm_s: float
) -> dict[str, Any]:
    """Apply a proposed release cap to a recorded throttle trace.

    The flight state is deliberately frozen. This can only test the command
    surface and the safety-bypass contract, never aircraft response or safety
    in flight. The controller's recorded `control_dt_s` is used when present,
    so replay does not confuse simulator time acceleration with a rate limit.
    """
    if not math.isfinite(release_rate_norm_s) or release_rate_norm_s <= 0.0:
        return {"ok": False, "reason": "release_rate_must_be_finite_and_positive"}

    recorded: list[float] = []
    replayed: list[float] = []
    release_cap: float | None = None
    limited_ticks = 0
    safety_bypass_ticks = 0
    for index, sample in enumerate(samples):
        throttle = sample["throttle_left_norm"]
        if throttle is None:
            continue
        recorded.append(throttle)
        if sample["energy_guard_active"]:
            cap = sample["energy_guard_throttle_cap"]
            release_cap = cap if cap is not None else throttle
            replayed.append(throttle)
            continue

        safety_bypass = (
            sample["low_ias_guard_active"]
            or sample["energy_guard_reason"] == "speed_priority"
            or sample["phase"].upper() not in {"INTERCEPT", "APPROACH"}
        )
        eligible = (
            release_cap is not None
            and not safety_bypass
            and sample["energy_guard_reason"] in {"off", "ils_conflict"}
        )
        if eligible:
            dt_s = sample["control_dt_s"]
            if dt_s is None or dt_s <= 0.0:
                previous_time = samples[index - 1]["time_s"] if index else sample["time_s"]
                dt_s = max(sample["time_s"] - previous_time, 0.0)
            release_cap = min(1.0, release_cap + release_rate_norm_s * dt_s)
            applied = min(throttle, release_cap)
            limited_ticks += int(applied < throttle - 1e-9)
        else:
            if safety_bypass:
                safety_bypass_ticks += 1
            release_cap = None
            applied = throttle
        replayed.append(applied)

    reductions = [before - after for before, after in zip(recorded, replayed)]
    return {
        "ok": True,
        "release_rate_norm_s": release_rate_norm_s,
        "sample_count": len(replayed),
        "release_limited_tick_count": limited_ticks,
        "safety_bypass_tick_count": safety_bypass_ticks,
        "recorded_throttle": _series(recorded),
        "replayed_throttle": _series(replayed),
        "recorded_abs_step_p95_norm": _absolute_step_p95(recorded),
        "replayed_abs_step_p95_norm": _absolute_step_p95(replayed),
        "max_throttle_reduction_norm": max(reductions) if reductions else None,
        "interpretation": "fixed_trajectory_command_surface_only; no_flight_dynamics_or_live_safety_claim",
    }


def _in_distance_band(record: dict[str, Any], min_distance_m: float | None, max_distance_m: float | None) -> bool:
    distance_m = _number_field(record, "state", "distance_to_threshold_m")
    if distance_m is None:
        return False
    return (min_distance_m is None or distance_m >= min_distance_m) and (
        max_distance_m is None or distance_m <= max_distance_m
    )


def analyze_energy_coupling(
    records: list[dict[str, Any]],
    *,
    min_distance_m: float | None = None,
    max_distance_m: float | None = None,
    release_horizon_s: float = 20.0,
) -> dict[str, Any]:
    """Summarize guard transitions without treating correlation as causation."""
    selected = [
        record
        for record in records
        if isinstance(record, dict)
        and str(record.get("phase") or "").upper() in {"INTERCEPT", "APPROACH"}
        and _in_distance_band(record, min_distance_m, max_distance_m)
    ]
    samples = [_snapshot(record, index) for index, record in enumerate(selected)]
    if not samples:
        return {
            "ok": False,
            "reason": "no_intercept_or_approach_records_in_distance_band",
            "distance_band_m": {"min": min_distance_m, "max": max_distance_m},
        }

    reasons = Counter(sample["energy_guard_reason"] for sample in samples)
    active_reasons = Counter(
        sample["energy_guard_reason"] for sample in samples if sample["energy_guard_active"]
    )
    transitions: list[dict[str, Any]] = []
    releases: list[dict[str, Any]] = []
    active_toggles = 0
    for index, sample in enumerate(samples):
        if index == 0:
            continue
        previous = samples[index - 1]
        if (
            sample["energy_guard_active"] != previous["energy_guard_active"]
            or sample["energy_guard_reason"] != previous["energy_guard_reason"]
        ):
            transitions.append({"from": previous, "to": sample})
        if sample["energy_guard_active"] != previous["energy_guard_active"]:
            active_toggles += 1
        if previous["energy_guard_active"] and not sample["energy_guard_active"]:
            horizon_end_s = sample["time_s"] + max(release_horizon_s, 0.0)
            following: list[dict[str, Any]] = []
            for item in samples[index:]:
                if item["time_s"] > horizon_end_s:
                    break
                if item is not sample and item["energy_guard_active"]:
                    break
                following.append(item)
            throttle_before = previous["throttle_left_norm"]
            throttle_values = [
                item["throttle_left_norm"] for item in following if item["throttle_left_norm"] is not None
            ]
            throttle_peak = max(throttle_values) if throttle_values else None
            releases.append(
                {
                    "from": previous,
                    "to": sample,
                    "horizon_s": max(release_horizon_s, 0.0),
                    "observed_duration_s": (
                        following[-1]["time_s"] - sample["time_s"] if following else 0.0
                    ),
                    "following_throttle_peak_norm": throttle_peak,
                    "following_throttle_rise_norm": (
                        throttle_peak - throttle_before
                        if throttle_peak is not None and throttle_before is not None
                        else None
                    ),
                }
            )

    throttle = [sample["throttle_left_norm"] for sample in samples if sample["throttle_left_norm"] is not None]
    vertical_speed = [sample["vertical_speed_mps"] for sample in samples if sample["vertical_speed_mps"] is not None]
    geometric_error = [
        sample["geometric_altitude_error_m"] for sample in samples if sample["geometric_altitude_error_m"] is not None
    ]
    release_rises = [
        release["following_throttle_rise_norm"]
        for release in releases
        if release["following_throttle_rise_norm"] is not None
    ]
    material_release = any(rise >= 0.10 for rise in release_rises)
    evidence = bool(releases and material_release)

    return {
        "ok": True,
        "kind": "above_profile_energy_guard_coupling_diagnostic",
        "sample_count": len(samples),
        "distance_band_m": {"min": min_distance_m, "max": max_distance_m},
        "release_horizon_s": max(release_horizon_s, 0.0),
        "guard": {
            "active_tick_count": sum(1 for sample in samples if sample["energy_guard_active"]),
            "active_toggle_count": active_toggles,
            "reason_counts": dict(reasons),
            "active_reason_counts": dict(active_reasons),
            "transitions": transitions,
            "release_events": releases,
        },
        "signals": {
            "throttle_left_norm": _series(throttle),
            "vertical_speed_mps": _series(vertical_speed),
            "geometric_altitude_error_m": _series(geometric_error),
            "release_throttle_rise_norm": _series(release_rises),
        },
        "diagnosis": {
            "guard_throttle_coupling_observed": evidence,
            "interpretation": (
                "a_guard_release_precedes_a_material_throttle_change; fixed-trajectory telemetry is diagnostic only and does_not_prove_the_closed_loop_root_cause"
                if evidence
                else "no_repeated_material_guard_release_to_throttle_transition_observed_in_this_window"
            ),
            "next_action": (
                "evaluate_only_a_safety_bypassed_guard_release_smoothing_candidate_offline_before_any_live_screen"
                if evidence
                else "retain_frozen_controller_and_collect_an_independent_trace_before_changing_energy_control"
            ),
        },
    }


def _load_records(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        value = json.loads(line)
        if isinstance(value, dict):
            records.append(value)
    return records


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("--min-distance-m", type=float)
    parser.add_argument("--max-distance-m", type=float)
    parser.add_argument("--release-horizon-s", type=float, default=20.0)
    parser.add_argument("--replay-release-rate-norm-s", type=float)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()

    result = analyze_energy_coupling(
        _load_records(args.telemetry),
        min_distance_m=args.min_distance_m,
        max_distance_m=args.max_distance_m,
        release_horizon_s=args.release_horizon_s,
    )
    result["telemetry_path"] = str(args.telemetry.resolve())
    if args.replay_release_rate_norm_s is not None and result.get("ok"):
        selected_records = [
            record
            for record in _load_records(args.telemetry)
            if isinstance(record, dict)
            and str(record.get("phase") or "").upper() in {"INTERCEPT", "APPROACH"}
            and _in_distance_band(record, args.min_distance_m, args.max_distance_m)
        ]
        result["release_rate_replay"] = replay_energy_guard_release_cap(
            [_snapshot(record, index) for index, record in enumerate(selected_records)],
            release_rate_norm_s=args.replay_release_rate_norm_s,
        )
    encoded = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(encoded, encoding="utf-8")
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
