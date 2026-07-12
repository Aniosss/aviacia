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
            "ias_kt": ias_kt,
            "expected_ias_kt": expected_ias_kt,
            "ias_error_kt": ias_error_kt,
            "ias_error_abs_kt": None if ias_error_kt is None else abs(ias_error_kt),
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
            "window_min_ias_kt": None,
            "window_max_abs_roll_deg": stability.get("max_abs_roll_deg"),
            "collector_admission": True,
        }
    return None
