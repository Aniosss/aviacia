"""Audit unsafe post-spawn pitch targets in XPPython telemetry.

The bridge input is a pitch target.  This diagnostic therefore detects the
specific hazardous case where a fresh aircraft is already sinking quickly but
the requested target lies below its current pitch attitude.  It calculates the
bounded sink-pitch floor that the runtime policy would request; it does not
pretend to simulate the aircraft response offline.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def _number(payload: dict[str, Any], *path: str) -> float | None:
    current: Any = payload
    for key in path:
        if not isinstance(current, dict):
            return None
        current = current.get(key)
    if isinstance(current, (int, float)) and not isinstance(current, bool):
        return float(current)
    return None


def load_startup_records(path: Path) -> list[dict[str, float | None]]:
    """Load finite pitch/vertical-speed samples from STARTUP_STABILIZE only."""

    records: list[dict[str, float | None]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        if str(payload.get("phase", "")).upper() != "STARTUP_STABILIZE":
            continue
        pitch_deg = _number(payload, "state", "pitch_deg")
        vertical_speed_mps = _number(payload, "state", "vertical_speed_mps")
        pitch_cmd_deg = _number(payload, "command", "pitch_cmd_deg")
        if pitch_deg is None or vertical_speed_mps is None or pitch_cmd_deg is None:
            continue
        records.append(
            {
                "seq": _number(payload, "seq"),
                "distance_to_threshold_m": _number(payload, "state", "distance_to_threshold_m"),
                "pitch_deg": pitch_deg,
                "vertical_speed_mps": vertical_speed_mps,
                "pitch_cmd_deg": pitch_cmd_deg,
            }
        )
    return records


def analyze_startup_pitch_floor(
    records: list[dict[str, float | None]],
    *,
    target_vs_mps: float = -2.0,
    threshold_mps: float = 0.5,
    lead_gain_deg_per_mps: float = 0.15,
    lead_max_deg: float = 1.0,
) -> dict[str, Any]:
    """Report recorded nose-down targets and the bounded replacement floor."""

    threshold_mps = max(threshold_mps, 0.0)
    lead_gain_deg_per_mps = max(lead_gain_deg_per_mps, 0.0)
    lead_max_deg = max(lead_max_deg, 0.0)
    active: list[dict[str, Any]] = []
    violations: list[dict[str, Any]] = []

    for record in records:
        pitch = record["pitch_deg"]
        vertical_speed = record["vertical_speed_mps"]
        pitch_cmd = record["pitch_cmd_deg"]
        if pitch is None or vertical_speed is None or pitch_cmd is None:
            continue
        excess_sink_mps = max(target_vs_mps - vertical_speed, 0.0)
        if excess_sink_mps <= threshold_mps:
            continue
        lead_deg = min(lead_gain_deg_per_mps * excess_sink_mps, lead_max_deg)
        floor_deg = pitch + lead_deg
        evidence = {
            "seq": record["seq"],
            "distance_to_threshold_m": record["distance_to_threshold_m"],
            "pitch_deg": pitch,
            "vertical_speed_mps": vertical_speed,
            "pitch_cmd_deg": pitch_cmd,
            "excess_sink_mps": excess_sink_mps,
            "counterfactual_pitch_floor_deg": floor_deg,
            "counterfactual_increase_deg": max(floor_deg - pitch_cmd, 0.0),
        }
        active.append(evidence)
        if pitch_cmd < pitch:
            violations.append(evidence)

    largest_nose_down_gap = max(
        (item["pitch_deg"] - item["pitch_cmd_deg"] for item in violations), default=0.0
    )
    return {
        "schema_version": 1,
        "sample_count": len(records),
        "parameters": {
            "target_vs_mps": target_vs_mps,
            "threshold_mps": threshold_mps,
            "lead_gain_deg_per_mps": lead_gain_deg_per_mps,
            "lead_max_deg": lead_max_deg,
        },
        "sink_floor_active_count": len(active),
        "unsafe_nose_down_target_count": len(violations),
        "largest_nose_down_target_gap_deg": largest_nose_down_gap,
        "unsafe_examples": violations[:10],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--target-vs-mps", type=float, default=-2.0)
    parser.add_argument("--threshold-mps", type=float, default=0.5)
    parser.add_argument("--lead-gain-deg-per-mps", type=float, default=0.15)
    parser.add_argument("--lead-max-deg", type=float, default=1.0)
    args = parser.parse_args()

    report = analyze_startup_pitch_floor(
        load_startup_records(args.telemetry),
        target_vs_mps=args.target_vs_mps,
        threshold_mps=args.threshold_mps,
        lead_gain_deg_per_mps=args.lead_gain_deg_per_mps,
        lead_max_deg=args.lead_max_deg,
    )
    rendered = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(rendered, encoding="utf-8")
    print(rendered, end="")


if __name__ == "__main__":
    main()
