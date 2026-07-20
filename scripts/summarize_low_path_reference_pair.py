from __future__ import annotations

"""Summarize a diagnostic-only low-path reference-arbitration pair.

The two X-Plane trajectories are independent native executions.  This report
therefore verifies that the optional guard was exercised, but it deliberately
does not infer a causal flight-performance improvement or authorize a profile
promotion.
"""

import argparse
import json
import math
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]


def _number(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = round((len(ordered) - 1) * min(1.0, max(0.0, fraction)))
    return ordered[index]


def _read_records(path: Path) -> list[dict[str, Any]]:
    text = path.read_text(encoding="utf-8", errors="replace")
    if text.lstrip().startswith("["):
        value = json.loads(text)
        if not isinstance(value, list) or not all(isinstance(row, dict) for row in value):
            raise ValueError(f"expected a JSON record array in {path}")
        return value
    records: list[dict[str, Any]] = []
    for line in text.splitlines():
        if line.strip():
            value = json.loads(line)
            if not isinstance(value, dict):
                raise ValueError(f"expected JSON object rows in {path}")
            records.append(value)
    return records


def _rms(values: list[float]) -> float | None:
    if not values:
        return None
    return math.sqrt(sum(value * value for value in values) / len(values))


def _metric(values: list[float]) -> dict[str, float | int | None]:
    return {
        "count": len(values),
        "rms": _rms(values),
        "abs_p95": _percentile([abs(value) for value in values], 0.95),
        "max_abs": max((abs(value) for value in values), default=None),
        "final": values[-1] if values else None,
    }


def summarize_run(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Extract comparable metrics from collector snapshots or controller ticks."""
    approach = [record for record in records if record.get("phase") == "APPROACH"]
    def values(field: str) -> list[float]:
        result: list[float] = []
        for record in approach:
            value = _number(record.get(field))
            if value is not None:
                result.append(value)
        return result

    elapsed = values("elapsed_after_spawn_s")
    configured_blends = values("glideslope_ils_blend_configured")
    effective_blends = values("glideslope_ils_blend_effective")
    active_ticks = sum(bool(record.get("low_path_geometry_blend_guard_active")) for record in approach)
    guard_activated = active_ticks > 0
    configured_blend = configured_blends[0] if configured_blends else None
    effective_min = min(effective_blends) if effective_blends else None
    return {
        "approach_samples": len(approach),
        "approach_duration_s": elapsed[-1] - elapsed[0] if len(elapsed) >= 2 else None,
        "geometric_error_m": _metric(values("geometric_error_m")),
        "vertical_speed_mps": _metric(values("vertical_speed_mps")),
        "lateral_deviation_m": _metric(values("lateral_deviation_m")),
        "heading_error_deg": _metric(values("heading_error_deg")),
        "guard": {
            "active_ticks": active_ticks,
            "active_ratio": active_ticks / len(approach) if approach else None,
            "configured_ils_blend": configured_blend,
            "effective_ils_blend_min": effective_min,
            "effective_ils_blend_max": max(effective_blends) if effective_blends else None,
            "mechanism_exercised": (
                guard_activated
                and configured_blend is not None
                and effective_min is not None
                and effective_min < configured_blend
            ),
        },
    }


def _delta(left: float | None, right: float | None) -> float | None:
    return left - right if left is not None and right is not None else None


def summarize_pair(guard_records: list[dict[str, Any]], frozen_records: list[dict[str, Any]]) -> dict[str, Any]:
    guard = summarize_run(guard_records)
    frozen = summarize_run(frozen_records)
    return {
        "schema_version": 1,
        "kind": "diagnostic_low_path_reference_arbitration_pair",
        "diagnostic_only": True,
        "causal_inference_allowed": False,
        "promotion_allowed": False,
        "reason": "One native X-Plane execution per profile cannot separate the guard effect from trajectory variation.",
        "guard_profile": guard,
        "frozen_profile": frozen,
        "descriptive_deltas_guard_minus_frozen": {
            "geometric_error_rms_m": _delta(
                guard["geometric_error_m"]["rms"], frozen["geometric_error_m"]["rms"]
            ),
            "vertical_speed_abs_p95_mps": _delta(
                guard["vertical_speed_mps"]["abs_p95"], frozen["vertical_speed_mps"]["abs_p95"]
            ),
            "lateral_deviation_rms_m": _delta(
                guard["lateral_deviation_m"]["rms"], frozen["lateral_deviation_m"]["rms"]
            ),
            "heading_error_abs_p95_deg": _delta(
                guard["heading_error_deg"]["abs_p95"], frozen["heading_error_deg"]["abs_p95"]
            ),
        },
        "next_gate": {
            "minimum_independent_replicas_per_profile": 3,
            "required": [
                "same diagnostic scenario and seed contract",
                "guard mechanism exercised in every guard replica",
                "no safety rejection",
                "paired descriptive metrics reviewed before any promotion",
            ],
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Summarize a diagnostic low-path guard/frozen pair without promotion.")
    parser.add_argument("--guard", required=True, help="guard controller_snapshots.json or controller_ticks.jsonl")
    parser.add_argument("--frozen", required=True, help="frozen controller_snapshots.json or controller_ticks.jsonl")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    guard_path = (ROOT / args.guard).resolve()
    frozen_path = (ROOT / args.frozen).resolve()
    out_path = (ROOT / args.out).resolve()
    report = summarize_pair(_read_records(guard_path), _read_records(frozen_path))
    report["guard_records"] = str(guard_path)
    report["frozen_records"] = str(frozen_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
