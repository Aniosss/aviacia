from __future__ import annotations

import argparse
import json
import socket
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def load_scenario(path: Path, index: int = 0, name: str = "") -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(payload, dict):
        return payload
    if not isinstance(payload, list):
        raise ValueError(f"Scenario file must contain an object or list: {path}")
    if name:
        for item in payload:
            if isinstance(item, dict) and item.get("name") == name:
                return item
        raise ValueError(f"Scenario name not found in {path}: {name}")
    if index < 0 or index >= len(payload):
        raise IndexError(f"Scenario index {index} out of range 0..{len(payload) - 1}")
    item = payload[index]
    if not isinstance(item, dict):
        raise ValueError(f"Scenario item {index} is not an object")
    return item


def scenario_to_spawn_payload(scenario: dict[str, Any], overrides: dict[str, Any] | None = None) -> dict[str, Any]:
    # The XPPython menu plugin keeps an +80 m manual-spawn convenience
    # default. Programmatic scenarios must be self-contained instead: an
    # omitted bias means no hidden altitude offset, while an explicit value is
    # preserved for deliberate test cases.
    spawn_altitude_bias_m = scenario.get("spawn_altitude_bias_m")
    if spawn_altitude_bias_m is None:
        spawn_altitude_bias_m = 0.0
    approach = dict(scenario.get("approach", {}))
    weather = dict(scenario.get("weather", {}))
    payload = {
        "action": "spawn",
        "scenario": {
            "name": scenario.get("name", ""),
            "random_seed": scenario.get("random_seed"),
            "spawn_distance_nm": scenario.get("spawn_distance_nm"),
            "lateral_offset_nm": scenario.get("lateral_offset_nm"),
            "intercept_angle_deg": scenario.get("intercept_angle_deg"),
            "altitude_error_m": scenario.get("altitude_error_m"),
            "spawn_altitude_bias_m": spawn_altitude_bias_m,
            "initial_pitch_deg": scenario.get("initial_pitch_deg"),
            "initial_roll_deg": scenario.get("initial_roll_deg"),
            "initial_vertical_speed_mps": scenario.get("initial_vertical_speed_mps"),
            "post_spawn_velocity_lock_s": scenario.get("post_spawn_velocity_lock_s"),
            "post_spawn_velocity_lock_pitch_deg": scenario.get("post_spawn_velocity_lock_pitch_deg"),
            "post_spawn_velocity_lock_vertical_speed_mps": scenario.get("post_spawn_velocity_lock_vertical_speed_mps"),
            "initial_speed_kt": scenario.get("initial_speed_kt"),
            "gross_weight_kg": scenario.get("gross_weight_kg"),
            "fuel_total_kg": scenario.get("fuel_total_kg"),
            "cg_offset_m": scenario.get("cg_offset_m"),
            "gear_down": scenario.get("gear_down"),
            "flaps_ratio": scenario.get("flaps_ratio"),
            "speedbrake_ratio": scenario.get("speedbrake_ratio"),
            "settle_throttle_norm": scenario.get("settle_throttle_norm"),
            "weather": weather,
            "faults": scenario.get("faults", {}),
            "approach": {
                "airport": approach.get("airport"),
                "runway": approach.get("runway"),
                "ils_ident": approach.get("ils_ident"),
                "nav1_freq_hz_10khz": approach.get("nav1_freq_hz_10khz"),
                "runway_heading_deg": approach.get("runway_heading_deg"),
                "threshold_lat_deg": approach.get("threshold_lat_deg"),
                "threshold_lon_deg": approach.get("threshold_lon_deg"),
                "runway_elevation_ft_msl": approach.get("runway_elevation_ft_msl"),
                "glideslope_deg": approach.get("glideslope_deg"),
                "threshold_crossing_height_ft": approach.get("threshold_crossing_height_ft"),
            },
        },
    }
    if overrides:
        payload["overrides"] = overrides
    return payload


def send_payload(payload: dict[str, Any], host: str, port: int, timeout_s: float) -> dict[str, Any] | None:
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout_s)
        sock.sendto(data, (host, port))
        try:
            reply, _addr = sock.recvfrom(65535)
        except socket.timeout:
            return None
    return json.loads(reply.decode("utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser(description="Send a scenario spawn request to the XPPython3 UUEE spawn plugin.")
    parser.add_argument(
        "--scenario",
        default=str(ROOT / "config" / "scenario_sets" / "neural_pid_glideslope_v0" / "train.json"),
        help="Scenario JSON object or list.",
    )
    parser.add_argument("--index", type=int, default=0, help="Scenario index when --scenario contains a list.")
    parser.add_argument("--name", default="", help="Scenario name when --scenario contains a list.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=50110)
    parser.add_argument("--timeout-s", type=float, default=2.0)
    parser.add_argument("--ping", action="store_true", help="Ping the plugin listener without spawning.")
    parser.add_argument("--status", action="store_true", help="Read live engine/throttle state without spawning.")
    parser.add_argument("--snapshot", action="store_true", help="Read the bounded kinematic diagnostic snapshot.")
    parser.add_argument(
        "--restore-snapshot",
        type=Path,
        default=None,
        help="Restore a previously captured bounded kinematic diagnostic snapshot JSON.",
    )
    parser.add_argument(
        "--reload-scripts",
        action="store_true",
        help="Deprecated compatibility request. The active spawn plugin rejects remote reloads because they can crash XPPython3.",
    )
    parser.add_argument("--dry-run", action="store_true", help="Print payload instead of sending it.")
    parser.add_argument("--override", action="append", default=[], help="Override key=value sent at top-level overrides.")
    args = parser.parse_args()

    overrides: dict[str, Any] = {}
    for item in args.override:
        if "=" not in item:
            raise SystemExit(f"Invalid --override, expected key=value: {item}")
        key, raw_value = item.split("=", 1)
        try:
            value: Any = json.loads(raw_value)
        except json.JSONDecodeError:
            value = raw_value
        overrides[key] = value

    scenario: dict[str, Any] = {}
    if args.ping:
        payload = {"action": "ping"}
    elif args.status:
        payload = {"action": "status"}
    elif args.snapshot:
        payload = {"action": "snapshot"}
    elif args.restore_snapshot is not None:
        restored = json.loads(args.restore_snapshot.read_text(encoding="utf-8"))
        snapshot = restored.get("snapshot", restored) if isinstance(restored, dict) else None
        if not isinstance(snapshot, dict):
            raise SystemExit("--restore-snapshot must contain a snapshot object")
        payload = {"action": "restore_snapshot", "snapshot": snapshot}
    elif args.reload_scripts:
        payload = {"action": "reload_scripts"}
    else:
        scenario = load_scenario(Path(args.scenario), args.index, args.name)
        payload = scenario_to_spawn_payload(scenario, overrides or None)
    if args.dry_run:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return

    reply = send_payload(payload, args.host, args.port, args.timeout_s)
    print(f"sent_scenario={scenario.get('name', '')}")
    print(f"target={args.host}:{args.port}")
    if reply is None:
        print("reply_timeout=true")
        raise SystemExit(2)
    print(json.dumps(reply, ensure_ascii=False, indent=2))
    if not reply.get("ok", False):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
