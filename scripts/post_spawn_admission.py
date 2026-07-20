from __future__ import annotations

import json
from pathlib import Path
from typing import Any


NM_TO_M = 1852.0
MPS_TO_KT = 1.94384


def _expected_distance_m(scenario: dict[str, Any]) -> float | None:
    value = scenario.get("spawn_distance_nm")
    return float(value) * NM_TO_M if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def _expected_ias_kt(scenario: dict[str, Any]) -> float | None:
    value = scenario.get("initial_speed_kt")
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def _stable_tail_ias_kt(
    precheck: dict[str, Any], expected_ias_kt: float | None
) -> tuple[float | None, float | None, float | None]:
    """Return last/min/max-error IAS from the saved bridge-owned handoff tail."""

    stability = precheck.get("stability")
    stability = stability if isinstance(stability, dict) else {}
    last_ias_kt = stability.get("last_ias_kt")
    min_ias_kt = stability.get("min_ias_kt")
    max_error_kt = stability.get("max_ias_error_abs_kt")
    if all(isinstance(value, (int, float)) for value in (last_ias_kt, min_ias_kt, max_error_kt)):
        return float(last_ias_kt), float(min_ias_kt), float(max_error_kt)

    telemetry = precheck.get("telemetry")
    packets = telemetry.get("packets") if isinstance(telemetry, dict) else None
    if not isinstance(packets, list):
        return None, None, None
    stable_packets = [
        packet
        for packet in packets
        if isinstance(packet, dict) and str(packet.get("phase", "")).upper() != "STARTUP_INHIBIT"
    ]
    if not stable_packets:
        stable_packets = [packet for packet in packets if isinstance(packet, dict)]
    tail_count = stability.get("tail_packet_count")
    tail_count = max(int(tail_count), 1) if isinstance(tail_count, int) else len(stable_packets)
    tail_ias_kt = [
        float(packet["ias_mps"]) * MPS_TO_KT
        for packet in stable_packets[-tail_count:]
        if isinstance(packet.get("ias_mps"), (int, float))
    ]
    if not tail_ias_kt:
        return None, None, None
    max_error = (
        None
        if expected_ias_kt is None
        else max(abs(value - expected_ias_kt) for value in tail_ias_kt)
    )
    return tail_ias_kt[-1], min(tail_ias_kt), max_error


def admitted_post_spawn_state(scenario_dir: Path, scenario: dict[str, Any]) -> dict[str, Any] | None:
    """Return the collector's approved post-spawn state, when it was recorded."""
    attempts_path = scenario_dir / "post_spawn_attempts.json"
    if not attempts_path.exists():
        return None
    try:
        attempts = json.loads(attempts_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(attempts, list):
        return None

    for attempt in reversed(attempts):
        precheck = attempt.get("post_spawn_precheck") if isinstance(attempt, dict) else None
        if not isinstance(precheck, dict) or not precheck.get("ok"):
            continue
        packet = precheck.get("selected_packet")
        if not isinstance(packet, dict):
            continue
        expected_distance_m = _expected_distance_m(scenario)
        expected_ias_kt = _expected_ias_kt(scenario)
        distance_m = packet.get("distance_to_threshold_m")
        ias_mps = packet.get("ias_mps")
        ias_kt = float(ias_mps) * MPS_TO_KT if isinstance(ias_mps, (int, float)) else None
        ground_speed_mps = packet.get("ground_speed_mps")
        ground_speed_kt = (
            float(ground_speed_mps) * MPS_TO_KT
            if isinstance(ground_speed_mps, (int, float))
            else None
        )
        distance_error_m = (
            None
            if expected_distance_m is None or not isinstance(distance_m, (int, float))
            else float(distance_m) - expected_distance_m
        )
        ias_error_kt = None if expected_ias_kt is None or ias_kt is None else ias_kt - expected_ias_kt
        selection = precheck.get("packet_selection")
        selection = selection if isinstance(selection, dict) else {}
        stability = precheck.get("stability")
        stability = stability if isinstance(stability, dict) else {}
        tail_last_ias_kt, tail_min_ias_kt, tail_max_ias_error_abs_kt = _stable_tail_ias_kt(
            precheck, expected_ias_kt
        )
        uses_stable_tail_ias = isinstance(tail_last_ias_kt, (int, float))
        quality_ias_kt = float(tail_last_ias_kt) if uses_stable_tail_ias else ias_kt
        quality_ias_error_kt = (
            None
            if expected_ias_kt is None or quality_ias_kt is None
            else quality_ias_kt - expected_ias_kt
        )
        return {
            "record_seq": packet.get("sequence"),
            "phase": packet.get("phase"),
            "selection_reason": "collector_admission_selected_packet",
            "transient_records_skipped": selection.get("selected_packet_index"),
            "distance_to_threshold_m": distance_m,
            "expected_distance_to_threshold_m": expected_distance_m,
            "distance_error_m": distance_error_m,
            "distance_error_abs_m": None if distance_error_m is None else abs(distance_error_m),
            "radio_altitude_m": packet.get("radio_altitude_m"),
            "baro_altitude_m": packet.get("baro_altitude_m"),
            "ias_kt": quality_ias_kt,
            "expected_ias_kt": expected_ias_kt,
            "ias_error_kt": quality_ias_error_kt,
            "ias_error_abs_kt": (
                float(tail_max_ias_error_abs_kt)
                if isinstance(tail_max_ias_error_abs_kt, (int, float))
                else (None if quality_ias_error_kt is None else abs(quality_ias_error_kt))
            ),
            "ias_quality_source": (
                "stable_handoff_tail" if uses_stable_tail_ias else "selected_packet"
            ),
            "ground_speed_kt": ground_speed_kt,
            "vertical_speed_mps": packet.get("vertical_speed_mps"),
            "pitch_deg": packet.get("pitch_deg"),
            "roll_deg": packet.get("roll_deg"),
            "heading_deg": packet.get("heading_deg"),
            "weight_on_wheels": packet.get("weight_on_wheels"),
            "geometric_error_m": packet.get("geometric_error_m"),
            "real_geometric_error_m": packet.get("geometric_error_m"),
            "heading_error_deg": packet.get("heading_error_deg"),
            "window_records": stability.get("tail_packet_count"),
            "window_max_abs_vertical_speed_mps": stability.get("max_abs_vertical_speed_mps"),
            "window_min_ias_kt": (
                float(tail_min_ias_kt)
                if isinstance(tail_min_ias_kt, (int, float))
                else quality_ias_kt
            ),
            "window_max_ias_error_abs_kt": (
                float(tail_max_ias_error_abs_kt)
                if isinstance(tail_max_ias_error_abs_kt, (int, float))
                else None
            ),
            "window_max_abs_roll_deg": stability.get("max_abs_roll_deg"),
            "collector_admission": True,
        }
    return None
