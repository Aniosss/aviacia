"""Diagnose pitch-command to vertical-speed response from a telemetry JSONL run.

The logger does not promise a wall-clock timestamp for every sample, so the
report expresses delay in telemetry samples and packet-sequence units rather
than inventing a time value.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from statistics import median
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


def load_records(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        payload = json.loads(line)
        # Current live controller ticks serialize the bounded pitch demand as
        # ``elevator_cmd_g``. Older artifacts used ``pitch_cmd_deg``. Accept
        # both so a live rejection remains diagnosable across the format
        # transition without inventing a command value.
        command = _number(payload, "command", "elevator_cmd_g")
        if command is None:
            command = _number(payload, "command", "pitch_cmd_deg")
        vertical_speed = _number(payload, "state", "vertical_speed_mps")
        if command is None or vertical_speed is None:
            continue
        records.append(
            {
                "seq": _number(payload, "seq") or _number(payload, "packet_sequence"),
                "phase": str(payload.get("phase") or "").upper() or None,
                "distance_to_threshold_m": _number(payload, "state", "distance_to_threshold_m"),
                "pitch_cmd_deg": command,
                "vertical_speed_mps": vertical_speed,
                "pitch_deg": _number(payload, "state", "pitch_deg"),
                "sink_guard_active": bool(
                    payload.get("guidance", {}).get("intercept_capture_sink_guard_active", False)
                ),
                "geometric_oversink_guard_active": bool(
                    payload.get("guidance", {}).get(
                        "intercept_geometric_oversink_guard_active", False
                    )
                ),
                "high_path_recovery_active": bool(
                    payload.get("guidance", {}).get("intercept_high_path_recovery_active", False)
                ),
            }
        )
    return records


def filter_records_by_phase(
    records: list[dict[str, Any]], phases: set[str] | None
) -> list[dict[str, Any]]:
    """Keep only requested flight phases without mixing spawn transients into a diagnosis."""
    if not phases:
        return records
    normalized = {str(phase).upper() for phase in phases}
    return [record for record in records if record.get("phase") in normalized]


def analyze_vertical_response(
    records: list[dict[str, Any]],
    *,
    min_nose_up_cmd_deg: float = 0.5,
    sink_threshold_mps: float = -4.0,
    recovery_delta_mps: float = 1.0,
    max_lag_samples: int = 40,
) -> dict[str, Any]:
    """Measure how a positive pitch command arrests an existing sink.

    A response is counted when vertical speed becomes at least
    ``recovery_delta_mps`` less negative within the sample horizon. This is a
    diagnostic statistic, not an aircraft-identification model.
    """

    candidates = [
        index
        for index, record in enumerate(records)
        if record["pitch_cmd_deg"] >= min_nose_up_cmd_deg
        and record["vertical_speed_mps"] <= sink_threshold_mps
    ]
    responses: list[dict[str, Any]] = []
    unresolved: list[dict[str, Any]] = []
    for index in candidates:
        baseline = records[index]["vertical_speed_mps"]
        limit = min(len(records), index + max_lag_samples + 1)
        response_index = next(
            (
                probe
                for probe in range(index + 1, limit)
                if records[probe]["vertical_speed_mps"] >= baseline + recovery_delta_mps
            ),
            None,
        )
        evidence = {
            "sample_index": index,
            "seq": records[index]["seq"],
            "distance_to_threshold_m": records[index]["distance_to_threshold_m"],
            "pitch_cmd_deg": records[index]["pitch_cmd_deg"],
            "vertical_speed_mps": baseline,
            "sink_guard_active": records[index]["sink_guard_active"],
            "geometric_oversink_guard_active": bool(
                records[index].get("geometric_oversink_guard_active", False)
            ),
            "high_path_recovery_active": records[index]["high_path_recovery_active"],
        }
        if response_index is None:
            unresolved.append(evidence)
            continue
        response = dict(evidence)
        response["lag_samples"] = response_index - index
        response["lag_seq"] = (
            records[response_index]["seq"] - records[index]["seq"]
            if records[response_index]["seq"] is not None and records[index]["seq"] is not None
            else None
        )
        response["response_vertical_speed_mps"] = records[response_index]["vertical_speed_mps"]
        responses.append(response)

    lag_samples = [item["lag_samples"] for item in responses]
    worst_sink = min((record["vertical_speed_mps"] for record in records), default=None)
    return {
        "schema_version": 1,
        "sample_count": len(records),
        "parameters": {
            "min_nose_up_cmd_deg": min_nose_up_cmd_deg,
            "sink_threshold_mps": sink_threshold_mps,
            "recovery_delta_mps": recovery_delta_mps,
            "max_lag_samples": max_lag_samples,
        },
        "worst_vertical_speed_mps": worst_sink,
        "nose_up_while_sinking_count": len(candidates),
        "arrest_response_count": len(responses),
        "unresolved_within_horizon_count": len(unresolved),
        "response_lag_samples_median": (
            float(median(lag_samples)) if lag_samples else None
        ),
        "response_examples": responses[:10],
        "unresolved_examples": unresolved[:10],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--min-nose-up-cmd-deg", type=float, default=0.5)
    parser.add_argument("--sink-threshold-mps", type=float, default=-4.0)
    parser.add_argument("--recovery-delta-mps", type=float, default=1.0)
    parser.add_argument("--max-lag-samples", type=int, default=40)
    parser.add_argument(
        "--phase",
        action="append",
        help="Restrict the diagnosis to a telemetry phase; repeat for more than one phase.",
    )
    args = parser.parse_args()

    phases = {str(phase).upper() for phase in (args.phase or [])}
    report = analyze_vertical_response(
        filter_records_by_phase(load_records(args.telemetry), phases),
        min_nose_up_cmd_deg=args.min_nose_up_cmd_deg,
        sink_threshold_mps=args.sink_threshold_mps,
        recovery_delta_mps=args.recovery_delta_mps,
        max_lag_samples=args.max_lag_samples,
    )
    report["phase_filter"] = sorted(phases) or None
    rendered = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(rendered, encoding="utf-8")
    print(rendered, end="")


if __name__ == "__main__":
    main()
