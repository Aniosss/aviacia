from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any


FINAL_DISTANCE_M = 6500.0
GATE_RADIO_ALTITUDE_M = 30.0
LATERAL_ACCEPTANCE_M = 5.0


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _nested(record: dict[str, Any], *keys: str) -> Any:
    value: Any = record
    for key in keys:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    return value


def _value(record: dict[str, Any], *path: str) -> float | None:
    return _number(_nested(record, *path))


def _reason_counts(records: list[dict[str, Any]], key: str) -> dict[str, int]:
    values = [
        str(value)
        for record in records
        if (value := _nested(record, "guidance", key)) not in {None, "", "off", "disabled"}
    ]
    return dict(sorted(Counter(values).items()))


def _closest_gate(records: list[dict[str, Any]]) -> dict[str, Any] | None:
    candidates = [
        record
        for record in records
        if _value(record, "state", "radio_altitude_m") is not None
        and _value(record, "state", "distance_to_threshold_m") is not None
    ]
    return min(
        candidates,
        key=lambda record: abs((_value(record, "state", "radio_altitude_m") or 0.0) - GATE_RADIO_ALTITUDE_M),
        default=None,
    )


def _source_switches(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    switches: list[dict[str, Any]] = []
    previous: str | None = None
    for record in records:
        source = _nested(record, "guidance", "lateral_guidance_source")
        if not isinstance(source, str) or not source:
            continue
        if previous is not None and source != previous:
            switches.append(
                {
                    "seq": record.get("seq"),
                    "from": previous,
                    "to": source,
                    "distance_to_threshold_m": _value(record, "state", "distance_to_threshold_m"),
                    "lateral_deviation_m": _value(record, "state", "lateral_deviation_m"),
                    "heading_error_deg": _value(record, "errors", "heading_deg"),
                }
            )
        previous = source
    return switches


def _sequence(record: dict[str, Any]) -> float:
    for key in ("packet_sequence", "seq", "sim_time_s"):
        value = _number(record.get(key))
        if value is not None:
            return value
    return 0.0


def _capture_transition(records: list[dict[str, Any]]) -> dict[str, Any]:
    """Describe the first INTERCEPT-to-APPROACH handoff and its axis crossing."""
    ordered = sorted(records, key=_sequence)
    release_index = next(
        (
            index
            for index, record in enumerate(ordered)
            if str(record.get("phase") or "") == "APPROACH"
            and (index == 0 or str(ordered[index - 1].get("phase") or "") != "APPROACH")
        ),
        None,
    )
    if release_index is None:
        return {"diagnosis": "no_approach_release"}

    release = ordered[release_index]
    release_xte = _value(release, "state", "lateral_deviation_m")
    release_heading = _value(release, "state", "heading_error_deg")
    release_target_error = _value(release, "guidance", "lateral_target_heading_error_deg")
    post_release = ordered[release_index:]
    crossing = next(
        (
            record
            for previous, record in zip(post_release, post_release[1:])
            if (previous_xte := _value(previous, "state", "lateral_deviation_m")) is not None
            and (xte := _value(record, "state", "lateral_deviation_m")) is not None
            and previous_xte != 0.0
            and previous_xte * xte <= 0.0
        ),
        None,
    )
    max_post_release = max(
        post_release,
        key=lambda record: abs(_value(record, "state", "lateral_deviation_m") or 0.0),
        default=None,
    )
    unresolved_heading = (
        release_xte is not None
        and abs(release_xte) <= 50.0
        and release_heading is not None
        and abs(release_heading) >= 2.0
    )
    axis_crossed_with_residual_heading = (
        crossing is not None
        and (crossing_heading := _value(crossing, "state", "heading_error_deg")) is not None
        and abs(crossing_heading) >= 2.0
    )
    if unresolved_heading and axis_crossed_with_residual_heading:
        diagnosis = "premature_capture_with_residual_lateral_rate"
        recommendation = (
            "Keep PID gains frozen. Gate final vertical release on a bounded track-heading convergence "
            "condition, not cross-track position alone."
        )
    elif unresolved_heading:
        diagnosis = "capture_with_unresolved_heading"
        recommendation = "Measure target-heading convergence before changing lateral gain."
    elif crossing is None:
        diagnosis = "no_axis_crossing_after_release"
        recommendation = "Measure intercept authority before changing the phase gate."
    else:
        diagnosis = "capture_transition_observed"
        recommendation = "No capture-specific correction is implied by this trace alone."
    return {
        "diagnosis": diagnosis,
        "recommended_action": recommendation,
        "release": {
            "sequence": _sequence(release),
            "distance_to_threshold_m": _value(release, "state", "distance_to_threshold_m"),
            "lateral_deviation_m": release_xte,
            "heading_error_deg": release_heading,
            "target_heading_error_deg": release_target_error,
            "roll_command_deg": _value(release, "guidance", "lateral_roll_raw_cmd_deg"),
        },
        "axis_crossing": None
        if crossing is None
        else {
            "sequence": _sequence(crossing),
            "distance_to_threshold_m": _value(crossing, "state", "distance_to_threshold_m"),
            "lateral_deviation_m": _value(crossing, "state", "lateral_deviation_m"),
            "heading_error_deg": _value(crossing, "state", "heading_error_deg"),
            "target_heading_error_deg": _value(crossing, "guidance", "lateral_target_heading_error_deg"),
            "roll_command_deg": _value(crossing, "guidance", "lateral_roll_raw_cmd_deg"),
        },
        "max_abs_lateral_after_release": None
        if max_post_release is None
        else {
            "distance_to_threshold_m": _value(max_post_release, "state", "distance_to_threshold_m"),
            "lateral_deviation_m": _value(max_post_release, "state", "lateral_deviation_m"),
            "heading_error_deg": _value(max_post_release, "state", "heading_error_deg"),
        },
    }


def analyze(records: list[dict[str, Any]], *, label: str = "") -> dict[str, Any]:
    final = [
        record
        for record in records
        if (distance := _value(record, "state", "distance_to_threshold_m")) is not None
        and 0.0 <= distance <= FINAL_DISTANCE_M
        and str(record.get("phase") or "") in {"APPROACH", "FLARE"}
    ]
    final.sort(key=lambda record: int(record.get("seq") or 0))
    sources = [
        str(source)
        for record in final
        if isinstance((source := _nested(record, "guidance", "lateral_guidance_source")), str) and source
    ]
    source_counts = dict(sorted(Counter(sources).items()))
    switches = _source_switches(final)
    gate = _closest_gate(final)
    gate_lateral = _value(gate or {}, "state", "lateral_deviation_m")
    final_hold_count = sum(bool(_nested(record, "guidance", "final_axis_hold_active")) for record in final)
    drift_count = sum(bool(_nested(record, "guidance", "drift_compensation_active")) for record in final)
    cross_track_count = sum(
        bool(_nested(record, "guidance", "final_axis_hold_cross_track_convergence_active"))
        for record in final
    )
    near_centerline_count = sum(
        bool(_nested(record, "guidance", "final_axis_hold_near_centerline_active"))
        for record in final
    )
    drift_source_count = source_counts.get("drift_compensation", 0)
    conflict = final_hold_count > 0 and drift_source_count > 0 and len(switches) >= 4
    owner_chatter = final_hold_count > 0 and source_counts.get("final_axis_convergence", 0) > 0 and len(switches) >= 4
    if conflict:
        diagnosis = "axis_drift_conflict"
        next_family = "Do not increase lateral gain; retain one owner near the final axis."
    elif owner_chatter:
        diagnosis = "final_axis_owner_chatter"
        next_family = (
            "Screen one bounded single-owner final-axis profile: keep wind feed-forward, remove the forced "
            "cross-track trim, and enable near-centerline anti-drift only while the captured track diverges."
        )
    elif gate_lateral is not None and abs(gate_lateral) <= LATERAL_ACCEPTANCE_M:
        diagnosis = "lateral_acceptance_met"
        next_family = "No lateral change is justified by this trace."
    elif gate_lateral is not None and abs(gate_lateral) > LATERAL_ACCEPTANCE_M and final_hold_count > 0:
        diagnosis = "late_axis_underclosure"
        next_family = (
            "Screen the bounded near-centerline anti-drift path; it must engage only while the captured "
            "track is diverging and must not force a minimum cross-track intercept."
        )
    else:
        diagnosis = "insufficient_arbitration_evidence"
        next_family = "Collect a reproducible trace before selecting another lateral profile."
    return {
        "schema_version": 1,
        "label": label,
        "record_count": len(records),
        "final_record_count": len(final),
        "source_counts": source_counts,
        "source_switch_count": len(switches),
        "source_switches": switches,
        "final_axis_hold_active_count": final_hold_count,
        "drift_compensation_active_count": drift_count,
        "drift_compensation_source_count": drift_source_count,
        "cross_track_convergence_active_count": cross_track_count,
        "near_centerline_antidrift_active_count": near_centerline_count,
        "final_axis_hold_reasons": _reason_counts(final, "final_axis_hold_reason"),
        "drift_compensation_reasons": _reason_counts(final, "drift_compensation_reason"),
        "gate_30m": {
            "radio_altitude_m": _value(gate or {}, "state", "radio_altitude_m"),
            "distance_to_threshold_m": _value(gate or {}, "state", "distance_to_threshold_m"),
            "lateral_deviation_m": gate_lateral,
            "heading_error_deg": _value(gate or {}, "errors", "heading_deg"),
            "lateral_guidance_source": _nested(gate or {}, "guidance", "lateral_guidance_source"),
            "final_axis_hold_reason": _nested(gate or {}, "guidance", "final_axis_hold_reason"),
            "drift_compensation_reason": _nested(gate or {}, "guidance", "drift_compensation_reason"),
        },
        "capture_transition": _capture_transition(records),
        "diagnosis": diagnosis,
        "recommended_profile_family": next_family,
    }


def _load(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze final lateral-guidance ownership and handoffs.")
    parser.add_argument("telemetry_jsonl", type=Path, nargs="+")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    reports = [analyze(_load(path), label=path.parent.name) for path in args.telemetry_jsonl]
    report = {"schema_version": 1, "runs": reports}
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if args.out:
        args.out.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
