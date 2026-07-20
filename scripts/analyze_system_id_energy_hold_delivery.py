"""Verify explicit energy-hold delivery for a bounded identification window.

The check is deliberately narrow: it proves that a requested throttle hold was
delivered on every recorded prehold/pulse/posthold tick.  It does not identify
an aircraft model or authorize a PID change.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

try:
    from scripts.analyze_stationary_system_id import load_records
except ModuleNotFoundError:  # Direct `python scripts/...` execution on Windows.
    from analyze_stationary_system_id import load_records


STAGES = {"prehold", "pulse", "posthold"}


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _guidance(record: dict[str, Any]) -> dict[str, Any]:
    value = record.get("guidance")
    return value if isinstance(value, dict) else {}


def _command(record: dict[str, Any]) -> dict[str, Any]:
    value = record.get("command")
    return value if isinstance(value, dict) else {}


def analyze_energy_hold_delivery(records: list[dict[str, Any]], *, expected_throttle_norm: float = 0.25) -> dict[str, Any]:
    """Return fail-closed delivery evidence for one direct-yoke trace."""

    expected = float(expected_throttle_norm)
    rows = [
        record
        for record in records
        if _guidance(record).get("system_id_pitch_pulse_experiment_stage") in STAGES
    ]
    reasons: list[str] = []
    if not rows:
        reasons.append("measurement_window_missing")

    stages_present = {
        str(_guidance(record).get("system_id_pitch_pulse_experiment_stage"))
        for record in rows
    }
    for stage in sorted(STAGES - stages_present):
        reasons.append(f"missing_{stage}_ticks")

    inactive = [record for record in rows if _finite(_guidance(record).get("system_id_energy_hold_window_active")) != 1.0]
    unrequested = [record for record in rows if _finite(_guidance(record).get("system_id_energy_hold_requested")) != 1.0]
    undelivered = [record for record in rows if _finite(_guidance(record).get("system_id_energy_hold_delivered")) != 1.0]
    target_mismatch = [
        record
        for record in rows
        if (target := _finite(_guidance(record).get("system_id_energy_hold_target_throttle_norm"))) is None
        or abs(target - expected) > 1e-9
    ]
    throttle_mismatch = []
    for record in rows:
        command = _command(record)
        values = [
            _finite(command.get("throttle_left_norm")),
            _finite(command.get("throttle_right_norm")),
        ]
        if any(value is None or abs(float(value) - expected) > 1e-9 for value in values):
            throttle_mismatch.append(record)

    if inactive:
        reasons.append("energy_hold_window_inactive")
    if unrequested:
        reasons.append("energy_hold_not_requested_for_full_window")
    if undelivered:
        reasons.append("energy_hold_not_delivered_for_full_window")
    if target_mismatch:
        reasons.append("energy_hold_target_mismatch")
    if throttle_mismatch:
        reasons.append("held_throttle_command_mismatch")

    return {
        "schema_version": 1,
        "kind": "system_id_energy_hold_delivery_analysis",
        "measurement_window_tick_count": len(rows),
        "stage_tick_counts": {
            stage: sum(_guidance(record).get("system_id_pitch_pulse_experiment_stage") == stage for record in rows)
            for stage in sorted(STAGES)
        },
        "expected_throttle_norm": expected,
        "inactive_window_tick_count": len(inactive),
        "unrequested_tick_count": len(unrequested),
        "undelivered_tick_count": len(undelivered),
        "target_mismatch_tick_count": len(target_mismatch),
        "throttle_mismatch_tick_count": len(throttle_mismatch),
        "full_window_energy_hold_delivered": not reasons,
        "rejection_reasons": reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "analysis_limit": (
            "This verifies only the exogenous energy delivery contract for a diagnostic window. "
            "It cannot authorize a plant conclusion, PID change, label, profile promotion, or neural control."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ticks", type=Path)
    parser.add_argument("--expected-throttle-norm", type=float, default=0.25)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = analyze_energy_hold_delivery(load_records(args.ticks), expected_throttle_norm=args.expected_throttle_norm)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "delivered": report["full_window_energy_hold_delivered"]}))
    if not report["full_window_energy_hold_delivered"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
