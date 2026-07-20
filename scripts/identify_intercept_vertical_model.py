"""Fit a bounded, sample-domain vertical-response diagnostic from saved runs.

This tool is intentionally offline-only. It identifies an empirical ARX-style
``VS[t+1]`` response during selected flight phases and reports the spread of
observed arrest delays. Defaults preserve the historical INTERCEPT-capture
diagnostic. It never emits controller configuration or labels.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Any


FEATURE_NAMES = ("bias", "vs_mps", "pitch_cmd_deg", "target_vs_mps", "capture_error_m", "q_deg_s")
DEFAULT_VERTICAL_MODES = ("intercept_capture_profile",)
DEFAULT_PHASES = ("INTERCEPT",)


def _number(value: Any) -> float | None:
    if isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * min(1.0, max(0.0, fraction)))]


def _load_rows(
    path: Path,
    vertical_modes: tuple[str, ...] = DEFAULT_VERTICAL_MODES,
    phases: tuple[str, ...] = DEFAULT_PHASES,
) -> list[dict[str, float]]:
    rows: list[dict[str, float]] = []
    for sample_index, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines()):
        if not line.strip():
            continue
        record = json.loads(line)
        guidance = record.get("guidance") or {}
        state = record.get("state") or {}
        command = record.get("command") or {}
        errors = record.get("errors") or {}
        if record.get("phase") not in phases:
            continue
        vertical_mode = guidance.get("vertical_mode") or guidance.get("vertical_guidance_mode")
        if vertical_mode not in vertical_modes:
            continue
        if guidance.get("intercept_capture_sink_guard_active") or guidance.get("intercept_high_path_recovery_active"):
            continue
        target_vs = _number(guidance.get("intercept_capture_target_vs_mps"))
        if target_vs is None:
            target_vs = _number(guidance.get("geometric_target_vs_mps"))
        if target_vs is None:
            target_vs = _number(guidance.get("intercept_geometric_vs_governor_target_vs_mps"))
        if target_vs is None:
            target_vs = _number(guidance.get("glideslope_target_vs_mps"))
        capture_error = _number(guidance.get("intercept_capture_error_m"))
        if capture_error is None:
            capture_error = _number(guidance.get("geometric_altitude_error_m"))
        if capture_error is None:
            capture_error = _number(errors.get("geometric_error_m"))
        values = {
            "vs_mps": _number(state.get("vertical_speed_mps")),
            "pitch_cmd_deg": _number(command.get("pitch_cmd_deg"))
            if _number(command.get("pitch_cmd_deg")) is not None
            else _number(command.get("elevator_cmd_g")),
            "target_vs_mps": target_vs,
            "capture_error_m": capture_error,
            "q_deg_s": _number(state.get("q_deg_s")),
        }
        if all(value is not None for value in values.values()):
            row = {"sample_index": float(sample_index), **{key: float(value) for key, value in values.items()}}
            sim_time_s = _number(record.get("sim_time_s"))
            if sim_time_s is None:
                sim_time_s = _number(state.get("sim_time_s"))
            if sim_time_s is not None:
                row["sim_time_s"] = sim_time_s
            rows.append(row)
    return rows


def _solve_ridge(features: list[list[float]], targets: list[float], ridge: float) -> list[float] | None:
    width = len(FEATURE_NAMES)
    if len(features) < width + 2:
        return None
    normal = [[0.0] * width for _ in range(width)]
    rhs = [0.0] * width
    for row, target in zip(features, targets):
        for left in range(width):
            rhs[left] += row[left] * target
            for right in range(width):
                normal[left][right] += row[left] * row[right]
    for index in range(width):
        normal[index][index] += max(0.0, ridge)
    for pivot in range(width):
        best = max(range(pivot, width), key=lambda row: abs(normal[row][pivot]))
        if abs(normal[best][pivot]) < 1e-9:
            return None
        normal[pivot], normal[best] = normal[best], normal[pivot]
        rhs[pivot], rhs[best] = rhs[best], rhs[pivot]
        scale = normal[pivot][pivot]
        normal[pivot] = [value / scale for value in normal[pivot]]
        rhs[pivot] /= scale
        for row in range(width):
            if row == pivot:
                continue
            factor = normal[row][pivot]
            normal[row] = [value - factor * source for value, source in zip(normal[row], normal[pivot])]
            rhs[row] -= factor * rhs[pivot]
    return rhs


def _fit(rows: list[dict[str, float]], ridge: float) -> dict[str, Any]:
    features: list[list[float]] = []
    targets: list[float] = []
    for index, (current, following) in enumerate(zip(rows, rows[1:])):
        if following.get("sample_index", float(index + 1)) != current.get("sample_index", float(index)) + 1.0:
            continue
        features.append([1.0] + [current[name] for name in FEATURE_NAMES[1:]])
        targets.append(following["vs_mps"])
    coefficients = _solve_ridge(features, targets, ridge)
    if coefficients is None:
        return {"transition_count": len(targets), "identifiable": False, "reason": "insufficient_or_singular"}
    predictions = [sum(weight * value for weight, value in zip(coefficients, row)) for row in features]
    mean_target = statistics.fmean(targets)
    residual_sum = sum((target - predicted) ** 2 for target, predicted in zip(targets, predictions))
    total_sum = sum((target - mean_target) ** 2 for target in targets)
    return {
        "transition_count": len(targets),
        "identifiable": True,
        "coefficients": dict(zip(FEATURE_NAMES, coefficients)),
        "r2": None if total_sum <= 1e-12 else 1.0 - residual_sum / total_sum,
        "rmse_mps": math.sqrt(residual_sum / len(targets)) if targets else None,
        "pitch_response_sign_ok": coefficients[2] > 0.0,
    }


def _arrest_delays(rows: list[dict[str, float]], max_samples: int) -> list[int]:
    delays: list[int] = []
    for index, row in enumerate(rows):
        if row["pitch_cmd_deg"] < 0.5 or row["vs_mps"] > -4.0:
            continue
        response = None
        for probe in range(index + 1, min(len(rows), index + max_samples + 1)):
            if rows[probe].get("sample_index", float(probe)) != rows[probe - 1].get("sample_index", float(probe - 1)) + 1.0:
                break
            if rows[probe]["vs_mps"] >= row["vs_mps"] + 1.0:
                response = probe
                break
        if response is not None:
            delays.append(response - index)
    return delays


def _arrest_delay_seconds(rows: list[dict[str, float]], max_samples: int) -> list[float]:
    """Return the same arrest events as elapsed simulator time when available."""
    delays: list[float] = []
    for index, row in enumerate(rows):
        if row["pitch_cmd_deg"] < 0.5 or row["vs_mps"] > -4.0:
            continue
        start_time_s = row.get("sim_time_s")
        if start_time_s is None:
            continue
        for probe in range(index + 1, min(len(rows), index + max_samples + 1)):
            if rows[probe].get("sample_index", float(probe)) != rows[probe - 1].get("sample_index", float(probe - 1)) + 1.0:
                break
            if rows[probe]["vs_mps"] >= row["vs_mps"] + 1.0:
                elapsed_s = rows[probe].get("sim_time_s", start_time_s) - start_time_s
                if elapsed_s > 0.0:
                    delays.append(elapsed_s)
                break
    return delays


def _delay_summary(values: list[float]) -> dict[str, float | int | None]:
    return {
        "count": len(values),
        "p25": _percentile(values, 0.25),
        "median": _percentile(values, 0.5),
        "p75": _percentile(values, 0.75),
    }


def analyze_paths(
    paths: list[Path],
    *,
    ridge: float = 0.01,
    telemetry_hz: float = 2.0,
    vertical_modes: tuple[str, ...] = DEFAULT_VERTICAL_MODES,
    phases: tuple[str, ...] = DEFAULT_PHASES,
) -> dict[str, Any]:
    runs: list[dict[str, Any]] = []
    pooled_rows: list[dict[str, float]] = []
    pooled_delays: list[int] = []
    pooled_delay_seconds: list[float] = []
    for path in paths:
        rows = _load_rows(path, vertical_modes, phases)
        delays = _arrest_delays(rows, max_samples=40)
        delay_seconds = _arrest_delay_seconds(rows, max_samples=40)
        pooled_rows.extend(rows)
        pooled_delays.extend(delays)
        pooled_delay_seconds.extend(delay_seconds)
        runs.append({
            "telemetry": str(path),
            "capture_rows": len(rows),
            "arrest_delay_samples": _delay_summary(delays),
            "arrest_delay_seconds": _delay_summary(delay_seconds),
            "one_step_model": _fit(rows, ridge),
        })
    return {
        "schema_version": 1,
        "purpose": "offline_observer_seed_only_not_a_controller_config",
        "telemetry_hz_assumption": telemetry_hz,
        "timing_source": "sim_time_s when present; otherwise delay remains sample-count-only",
        "vertical_modes": list(vertical_modes),
        "phases": list(phases),
        "runs": runs,
        "pooled": {
            "capture_rows": len(pooled_rows),
            "arrest_delay_samples": _delay_summary(pooled_delays),
            "arrest_delay_seconds": _delay_summary(pooled_delay_seconds),
            "one_step_model": _fit(pooled_rows, ridge),
        },
        "limitations": [
            "Rows are console-rate samples; this is not a continuous-time aircraft model.",
            "Native X-Plane turbulence and coupled altitude/energy control remain confounders.",
            "Any future controller use requires replay screening and a fresh live safety screen.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--ridge", type=float, default=0.01)
    parser.add_argument("--telemetry-hz", type=float, default=2.0)
    parser.add_argument(
        "--vertical-mode",
        action="append",
        default=[],
        help=(
            "INTERCEPT guidance mode to include; repeat for several modes. "
            "Default preserves the historical intercept_capture_profile-only analysis."
        ),
    )
    parser.add_argument(
        "--phase",
        action="append",
        default=[],
        help="Flight phase to include; default preserves INTERCEPT-only analysis.",
    )
    args = parser.parse_args()
    vertical_modes = tuple(args.vertical_mode) if args.vertical_mode else DEFAULT_VERTICAL_MODES
    phases = tuple(args.phase) if args.phase else DEFAULT_PHASES
    report = analyze_paths(
        args.telemetry,
        ridge=args.ridge,
        telemetry_hz=args.telemetry_hz,
        vertical_modes=vertical_modes,
        phases=phases,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
