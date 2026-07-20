"""Explain the dominant terms of an APPROACH vertical limit-cycle trace.

This is a diagnostic-only tool.  It reconstructs the outer vertical command
from the telemetry that the UDP collector already persists, so an unsafe
episode can be rejected without subsequently treating a frozen holdout as a
gain-optimization target.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


def _finite(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _range(values: list[float]) -> dict[str, float | None]:
    if not values:
        return {"min": None, "max": None, "peak_to_peak": None}
    return {"min": min(values), "max": max(values), "peak_to_peak": max(values) - min(values)}


def _rate_range(samples: list[tuple[float, float]]) -> dict[str, float | None]:
    """Describe finite first differences without assuming a fixed sample rate."""
    rates: list[float] = []
    for (previous_time_s, previous_value), (time_s, value) in zip(samples, samples[1:]):
        dt_s = time_s - previous_time_s
        if math.isfinite(dt_s) and dt_s > 1e-6:
            rates.append((value - previous_value) / dt_s)
    return _range(rates)


def _window(snapshots: list[dict[str, Any]], trigger: dict[str, Any] | None) -> list[dict[str, Any]]:
    trigger = trigger or {}
    start = _finite(trigger.get("from_elapsed_after_spawn_s"))
    end = _finite(trigger.get("to_elapsed_after_spawn_s"))
    selected = [
        snapshot
        for snapshot in snapshots
        if isinstance(snapshot, dict)
        and (start is None or (_finite(snapshot.get("elapsed_after_spawn_s")) or -math.inf) >= start)
        and (end is None or (_finite(snapshot.get("elapsed_after_spawn_s")) or math.inf) <= end)
        and str(snapshot.get("phase") or "").upper() == "APPROACH"
    ]
    return selected or [snapshot for snapshot in snapshots if isinstance(snapshot, dict)]


def analyze_limit_cycle(
    snapshots: list[dict[str, Any]],
    runtime_config: dict[str, Any],
    trigger: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Return a JSON-safe decomposition of the final vertical command.

    The reconstruction applies only to ordinary APPROACH VS hold.  Any
    unmodelled residual is reported explicitly rather than guessed; it can be
    caused by a guard, integrator, or output slew limiter.
    """
    window = _window(snapshots, trigger)
    if not window:
        return {"ok": False, "reason": "controller_snapshots_missing"}

    base = float(runtime_config.get("approach_pitch_base_deg", 0.0))
    vs_gain = float(runtime_config.get("glideslope_vs_gain", 0.0))
    attitude_gain = float(runtime_config.get("pitch_attitude_damping_gain", 0.0))
    rate_gain = float(runtime_config.get("pitch_rate_damping_gain", 0.0))

    components: dict[str, list[float]] = {
        "vs_feedback_deg": [],
        "attitude_damping_deg": [],
        "pitch_rate_damping_deg": [],
        "vertical_accel_damping_deg": [],
        "integral_correction_deg": [],
        "reconstruction_residual_deg": [],
    }
    values: dict[str, list[float]] = {
        "target_vs_mps": [],
        "ils_target_vs_mps": [],
        "geometric_target_vs_mps": [],
        "ils_blend_effective": [],
        "glideslope_dots": [],
        "actual_vs_mps": [],
        "vs_error_mps": [],
        "pitch_cmd_deg": [],
        "pitch_deg": [],
        "geometric_error_m": [],
        "ils_geometry_target_delta_mps": [],
    }
    target_samples: list[tuple[float, float]] = []

    reconstructed_count = 0
    for snapshot in window:
        target_vs = _finite(snapshot.get("glideslope_target_vs_mps"))
        actual_vs = _finite(snapshot.get("vertical_speed_mps"))
        pitch = _finite(snapshot.get("pitch_deg"))
        q = _finite(snapshot.get("q_deg_s"))
        raw_command = _finite(snapshot.get("pitch_raw_cmd_deg"))
        command = raw_command if raw_command is not None else _finite(snapshot.get("pitch_cmd_deg"))
        accel = _finite(snapshot.get("vertical_accel_damping_deg")) or 0.0
        integral = _finite(snapshot.get("approach_vs_integral_correction_deg")) or 0.0

        for field, value in (
            ("target_vs_mps", target_vs),
            ("ils_target_vs_mps", _finite(snapshot.get("glideslope_ils_target_vs_mps"))),
            ("geometric_target_vs_mps", _finite(snapshot.get("glideslope_geometric_target_vs_mps"))),
            ("ils_blend_effective", _finite(snapshot.get("glideslope_ils_blend_effective"))),
            ("glideslope_dots", _finite(snapshot.get("glideslope_dots"))),
            ("actual_vs_mps", actual_vs),
            ("pitch_cmd_deg", command),
            ("pitch_deg", pitch),
            ("geometric_error_m", _finite(snapshot.get("geometric_error_m"))),
        ):
            if value is not None:
                values[field].append(value)

        elapsed_s = _finite(snapshot.get("elapsed_after_spawn_s"))
        if elapsed_s is not None and target_vs is not None:
            target_samples.append((elapsed_s, target_vs))

        ils_target = _finite(snapshot.get("glideslope_ils_target_vs_mps"))
        geometric_target = _finite(snapshot.get("glideslope_geometric_target_vs_mps"))
        if ils_target is not None and geometric_target is not None:
            values["ils_geometry_target_delta_mps"].append(ils_target - geometric_target)

        if None in (target_vs, actual_vs, pitch, q, command):
            continue
        vs_error = target_vs - actual_vs
        vs_feedback = vs_gain * vs_error
        attitude_damping = -attitude_gain * pitch
        rate_damping = -rate_gain * q
        reconstructed = base + vs_feedback + attitude_damping + rate_damping + accel + integral
        components["vs_feedback_deg"].append(vs_feedback)
        components["attitude_damping_deg"].append(attitude_damping)
        components["pitch_rate_damping_deg"].append(rate_damping)
        components["vertical_accel_damping_deg"].append(accel)
        components["integral_correction_deg"].append(integral)
        components["reconstruction_residual_deg"].append(command - reconstructed)
        values["vs_error_mps"].append(vs_error)
        reconstructed_count += 1

    ranges = {name: _range(items) for name, items in values.items()}
    component_ranges = {name: _range(items) for name, items in components.items()}
    target_rate = _rate_range(target_samples)
    target_span = ranges["target_vs_mps"]["peak_to_peak"]
    vs_span = ranges["actual_vs_mps"]["peak_to_peak"]
    command_span = ranges["pitch_cmd_deg"]["peak_to_peak"]
    vs_component_span = component_ranges["vs_feedback_deg"]["peak_to_peak"]
    dominant = (
        "vs_feedback"
        if vs_component_span is not None
        and all(
            vs_component_span >= (component_ranges[name]["peak_to_peak"] or 0.0)
            for name in ("attitude_damping_deg", "pitch_rate_damping_deg", "vertical_accel_damping_deg", "integral_correction_deg")
        )
        else "mixed_or_unavailable"
    )
    stable_reference_dynamic_cycle = bool(
        target_span is not None
        and target_span <= 0.30
        and vs_span is not None
        and vs_span >= 2.0
        and command_span is not None
        and command_span >= 2.0
        and dominant == "vs_feedback"
    )
    blend_range = ranges["ils_blend_effective"]
    ils_dominated = bool(
        blend_range["min"] is not None
        and blend_range["min"] >= 0.95
    )
    geometry_dominated = bool(
        blend_range["max"] is not None
        and blend_range["max"] <= 0.05
    )
    target_source = (
        "ils_dominated"
        if ils_dominated
        else "geometric_dominated"
        if geometry_dominated
        else "mixed_or_unavailable"
    )

    return {
        "ok": True,
        "scope": "APPROACH_only",
        "sample_count": len(window),
        "reconstructed_sample_count": reconstructed_count,
        "controller_terms": {
            "approach_pitch_base_deg": base,
            "glideslope_vs_gain": vs_gain,
            "pitch_attitude_damping_gain": attitude_gain,
            "pitch_rate_damping_gain": rate_gain,
        },
        "ranges": ranges,
        "target_vs_rate_mps2": target_rate,
        "command_components": component_ranges,
        "diagnosis": {
            "dominant_component": dominant,
            "stable_reference_dynamic_cycle": stable_reference_dynamic_cycle,
            "target_vs_source": target_source,
            "interpretation": (
                "reference_is_nearly_constant_but_aircraft_response_cycles; do_not_tune_from_this_trace_without_an_independent_replay_or_live_screen"
                if stable_reference_dynamic_cycle
                else "no_single_limit_cycle_mechanism_proven"
            ),
        },
        "trigger": trigger or {},
    }


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario_dir", type=Path)
    parser.add_argument("--config", type=Path, help="Defaults to controller_runtime_config.json in scenario_dir.")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()

    scenario_dir = args.scenario_dir.resolve()
    snapshots = _load_json(scenario_dir / "controller_snapshots.json")
    if not isinstance(snapshots, list):
        raise SystemExit("controller_snapshots.json must contain a JSON list")
    config_path = (args.config or scenario_dir / "controller_runtime_config.json").resolve()
    config = _load_json(config_path)
    if not isinstance(config, dict):
        raise SystemExit("controller runtime config must contain a JSON object")
    trigger_path = scenario_dir / "vertical_oscillation.json"
    trigger = _load_json(trigger_path) if trigger_path.is_file() else None
    if trigger is not None and not isinstance(trigger, dict):
        raise SystemExit("vertical_oscillation.json must contain a JSON object")
    result = analyze_limit_cycle(snapshots, config, trigger)
    result.update({"scenario_dir": str(scenario_dir), "runtime_config_path": str(config_path)})
    encoded = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(encoded, encoding="utf-8")
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
