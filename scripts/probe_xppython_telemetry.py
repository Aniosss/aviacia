from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.packets import (
    MSG_DATAREF_MAP_STATUS,
    MSG_SIMULATOR_STATE,
    DataRefMapStatus,
    SimulatorState,
    unpack_packet_with_flags,
)


DEFAULT_BRIDGE_CONFIG = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.json"


def default_telemetry_port(config_path: Path = DEFAULT_BRIDGE_CONFIG, fallback: int = 50121) -> int:
    try:
        raw = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return fallback
    if not isinstance(raw, dict):
        return fallback
    for key in ("state_target_port", "state_bind_port"):
        value = raw.get(key)
        if isinstance(value, int) and not isinstance(value, bool):
            return value
        if isinstance(value, str):
            try:
                return int(value)
            except ValueError:
                continue
    return fallback


def _percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = max(0, min(len(ordered) - 1, round((len(ordered) - 1) * fraction)))
    return ordered[index]


def probe(
    host: str,
    port: int,
    timeout_s: float,
    min_packets: int,
    min_rate_hz: float = 0.0,
    max_p95_interval_ms: float = 0.0,
) -> dict[str, Any]:
    deadline = time.monotonic() + max(timeout_s, 0.1)
    packets: list[dict[str, Any]] = []
    map_statuses: list[dict[str, Any]] = []
    arrivals_s: list[float] = []
    errors: list[str] = []

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((host, port))
        sock.settimeout(0.25)
        while time.monotonic() < deadline:
            try:
                packet, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            try:
                message_type, sequence, source_id, flags, payload = unpack_packet_with_flags(packet)
                if message_type == MSG_DATAREF_MAP_STATUS:
                    status = DataRefMapStatus.unpack_payload(payload)
                    map_statuses.append(
                        {
                            "sequence": sequence,
                            "source_id": source_id,
                            "addr": f"{addr[0]}:{addr[1]}",
                            "map_revision": status.map_revision,
                            "dataref_total": status.dataref_total,
                            "dataref_missing": status.dataref_missing,
                            "command_total": status.command_total,
                            "command_missing": status.command_missing,
                            "adapter_status": status.adapter_status,
                            "map_checksum": status.map_checksum,
                        }
                    )
                    continue
                if message_type != MSG_SIMULATOR_STATE:
                    continue
                state = SimulatorState.from_payload(payload)
                arrivals_s.append(time.monotonic())
                packets.append(
                    {
                        "sequence": sequence,
                        "source_id": source_id,
                        "addr": f"{addr[0]}:{addr[1]}",
                        "sim_time_s": state.sim_time_s,
                        "distance_to_threshold_m": state.distance_to_threshold_m,
                        "radio_altitude_m": state.radio_altitude_m,
                        "ias_mps": state.indicated_airspeed_mps,
                        "ground_speed_mps": state.ground_speed_mps,
                        "vertical_speed_mps": state.vertical_speed_mps,
                        "pitch_deg": state.pitch_deg,
                        "roll_deg": state.roll_deg,
                        "heading_deg": state.yaw_deg,
                        "weight_on_wheels": state.weight_on_wheels,
                        "packet_payload_bytes": len(payload),
                        "yoke_pitch_ratio": state.yoke_pitch_ratio,
                        "cockpit_yoke_pitch_ratio": state.cockpit_yoke_pitch_ratio,
                        "elevator_trim_ratio": state.elevator_trim_ratio,
                        "override_joystick": state.override_joystick,
                        "override_joystick_pitch": state.override_joystick_pitch,
                        "override_joystick_roll": state.override_joystick_roll,
                        "override_joystick_heading": state.override_joystick_heading,
                        "fault_flags": state.fault_flags or flags,
                        "gear_status": state.gear_status,
                        "flap_position_pct": state.flap_position_pct,
                        "engine_left_thrust_norm": state.engine_left_thrust_norm,
                        "engine_right_thrust_norm": state.engine_right_thrust_norm,
                        "valid_flags_nav": state.valid_flags_nav,
                        "valid_flags_actuators": state.valid_flags_actuators,
                        "valid_flags_environment": state.valid_flags_environment,
                        "adapter_status": state.adapter_status,
                    }
                )
            except Exception as exc:  # noqa: BLE001 - probe reports malformed packets as diagnostics.
                errors.append(str(exc))
    except OSError as exc:
        return {
            "ok": False,
            "stage": "bind",
            "bind": f"{host}:{port}",
            "error": str(exc),
            "packets": packets,
            "errors": errors,
        }
    finally:
        sock.close()

    intervals_ms = [
        (arrivals_s[index] - arrivals_s[index - 1]) * 1000.0
        for index in range(1, len(arrivals_s))
        if arrivals_s[index] > arrivals_s[index - 1]
    ]
    observed_window_s = arrivals_s[-1] - arrivals_s[0] if len(arrivals_s) >= 2 else 0.0
    rate_hz = (len(arrivals_s) - 1) / observed_window_s if observed_window_s > 0.0 else 0.0
    p95_interval_ms = _percentile(intervals_ms, 0.95)
    enough_packets = len(packets) >= max(min_packets, 1)
    rate_ok = min_rate_hz <= 0.0 or rate_hz >= min_rate_hz
    interval_ok = max_p95_interval_ms <= 0.0 or (
        p95_interval_ms is not None and p95_interval_ms <= max_p95_interval_ms
    )
    return {
        "ok": enough_packets and rate_ok and interval_ok,
        "stage": "receive" if packets else "timeout",
        "bind": f"{host}:{port}",
        "timeout_s": timeout_s,
        "min_packets": min_packets,
        "packet_count": len(packets),
        "observed_rate_hz": rate_hz,
        "min_rate_hz": min_rate_hz,
        "p95_interval_ms": p95_interval_ms,
        "max_p95_interval_ms": max_p95_interval_ms,
        "first_packet": packets[0] if packets else None,
        "last_packet": packets[-1] if packets else None,
        "dataref_map_status": map_statuses[-1] if map_statuses else None,
        "packets": packets,
        "errors": errors[-5:],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Probe XPPython ISMPU state telemetry.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=default_telemetry_port())
    parser.add_argument("--timeout-s", type=float, default=3.0)
    parser.add_argument("--min-packets", type=int, default=2)
    parser.add_argument("--min-rate-hz", type=float, default=0.0)
    parser.add_argument("--max-p95-interval-ms", type=float, default=0.0)
    parser.add_argument(
        "--include-packets",
        action="store_true",
        help="Print the complete packet window; default output stays compact.",
    )
    parser.add_argument("--output", type=Path, help="Optional path for the complete JSON probe artifact.")
    args = parser.parse_args()

    result = probe(
        args.host,
        args.port,
        args.timeout_s,
        args.min_packets,
        args.min_rate_hz,
        args.max_p95_interval_ms,
    )
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    console_result = result if args.include_packets else {key: value for key, value in result.items() if key != "packets"}
    print(json.dumps(console_result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
