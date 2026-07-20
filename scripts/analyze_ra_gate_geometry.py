from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(value):
        return float(value)
    return None


def _nested(record: dict[str, Any], *keys: str) -> object:
    value: object = record
    for key in keys:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    return value


def expected_distance_at_radio_altitude_m(
    *, threshold_crossing_height_m: float, glide_slope_deg: float, radio_altitude_m: float
) -> float:
    """Return distance before threshold where a straight glidepath reaches RA.

    This is a geometric diagnostic only.  It does not replace ILS receiver
    indications or alter any acceptance gate.
    """
    slope_tangent = math.tan(math.radians(glide_slope_deg))
    if threshold_crossing_height_m < 0.0 or radio_altitude_m < 0.0 or slope_tangent <= 0.0:
        raise ValueError("TCH, radio altitude, and glide slope must be positive")
    return max(0.0, (radio_altitude_m - threshold_crossing_height_m) / slope_tangent)


def glidepath_radio_altitude_m(
    *, threshold_crossing_height_m: float, glide_slope_deg: float, distance_to_threshold_m: float
) -> float:
    if distance_to_threshold_m < 0.0:
        raise ValueError("distance_to_threshold_m must not be negative")
    return threshold_crossing_height_m + distance_to_threshold_m * math.tan(math.radians(glide_slope_deg))


def _is_airborne(record: dict[str, Any]) -> bool:
    wow = _nested(record, "state", "weight_on_wheels")
    if isinstance(wow, bool):
        return not wow
    numeric_wow = _finite(wow)
    return numeric_wow is not None and numeric_wow < 0.5


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        item = json.loads(line)
        if isinstance(item, dict):
            records.append(item)
    return records


def _nearest_ra_sample(records: list[dict[str, Any]], target_ra_m: float) -> dict[str, Any] | None:
    candidates: list[tuple[float, dict[str, Any]]] = []
    for record in records:
        ra_m = _finite(_nested(record, "state", "radio_altitude_m"))
        distance_m = _finite(_nested(record, "state", "distance_to_threshold_m"))
        if not _is_airborne(record) or ra_m is None or distance_m is None or distance_m <= 0.0:
            continue
        candidates.append((abs(ra_m - target_ra_m), record))
    return min(candidates, key=lambda candidate: candidate[0])[1] if candidates else None


def analyze_ra_gate_geometry(
    telemetry_path: Path,
    *,
    threshold_crossing_height_m: float,
    glide_slope_deg: float,
    target_radio_altitude_m: float = 30.0,
) -> dict[str, Any]:
    expected_distance_m = expected_distance_at_radio_altitude_m(
        threshold_crossing_height_m=threshold_crossing_height_m,
        glide_slope_deg=glide_slope_deg,
        radio_altitude_m=target_radio_altitude_m,
    )
    sample = _nearest_ra_sample(_read_jsonl(telemetry_path), target_radio_altitude_m)
    if sample is None:
        return {
            "telemetry_path": str(telemetry_path),
            "available": False,
            "target_radio_altitude_m": target_radio_altitude_m,
            "expected_distance_to_threshold_m": expected_distance_m,
        }

    actual_ra_m = _finite(_nested(sample, "state", "radio_altitude_m"))
    actual_distance_m = _finite(_nested(sample, "state", "distance_to_threshold_m"))
    assert actual_ra_m is not None and actual_distance_m is not None
    path_ra_m = glidepath_radio_altitude_m(
        threshold_crossing_height_m=threshold_crossing_height_m,
        glide_slope_deg=glide_slope_deg,
        distance_to_threshold_m=actual_distance_m,
    )
    return {
        "telemetry_path": str(telemetry_path),
        "available": True,
        "target_radio_altitude_m": target_radio_altitude_m,
        "threshold_crossing_height_m": threshold_crossing_height_m,
        "glide_slope_deg": glide_slope_deg,
        "expected_distance_to_threshold_m": expected_distance_m,
        "sample": {
            "radio_altitude_m": actual_ra_m,
            "distance_to_threshold_m": actual_distance_m,
            "distance_shortfall_vs_geometric_gate_m": expected_distance_m - actual_distance_m,
            "glidepath_radio_altitude_at_actual_distance_m": path_ra_m,
            "radio_altitude_above_geometric_path_m": actual_ra_m - path_ra_m,
            "raw_ils_glideslope_dots": _finite(_nested(sample, "errors", "glideslope_dots")),
            "real_geometric_error_m": _finite(_nested(sample, "errors", "real_geometric_error_m")),
        },
        "interpretation": (
            "Diagnostic only: a terminal RA gate sampled away from the geometric RA crossing "
            "cannot be treated as the same physical point as the source-backed TCH glidepath."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Audit the geometry of a radio-altitude acceptance gate.")
    parser.add_argument("telemetry", nargs="+", type=Path)
    parser.add_argument("--threshold-crossing-height-m", type=float, required=True)
    parser.add_argument("--glide-slope-deg", type=float, default=3.0)
    parser.add_argument("--target-radio-altitude-m", type=float, default=30.0)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()

    report = {
        "reports": [
            analyze_ra_gate_geometry(
                path,
                threshold_crossing_height_m=args.threshold_crossing_height_m,
                glide_slope_deg=args.glide_slope_deg,
                target_radio_altitude_m=args.target_radio_altitude_m,
            )
            for path in args.telemetry
        ]
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(rendered, encoding="utf-8")
    print(rendered, end="")


if __name__ == "__main__":
    main()
