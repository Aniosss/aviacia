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

from xp_pid_bridge.packets import MSG_SIMULATOR_STATE, SimulatorState, unpack_packet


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


def probe(host: str, port: int, timeout_s: float, min_packets: int) -> dict[str, Any]:
    deadline = time.monotonic() + max(timeout_s, 0.1)
    packets: list[dict[str, Any]] = []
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
                message_type, sequence, source_id, payload = unpack_packet(packet)
                if message_type != MSG_SIMULATOR_STATE:
                    continue
                state = SimulatorState.from_payload(payload)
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

    return {
        "ok": len(packets) >= max(min_packets, 1),
        "stage": "receive" if packets else "timeout",
        "bind": f"{host}:{port}",
        "timeout_s": timeout_s,
        "min_packets": min_packets,
        "packet_count": len(packets),
        "first_packet": packets[0] if packets else None,
        "last_packet": packets[-1] if packets else None,
        "packets": packets,
        "errors": errors[-5:],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Probe XPPython ISMPU state telemetry.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=default_telemetry_port())
    parser.add_argument("--timeout-s", type=float, default=3.0)
    parser.add_argument("--min-packets", type=int, default=2)
    args = parser.parse_args()

    result = probe(args.host, args.port, args.timeout_s, args.min_packets)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
