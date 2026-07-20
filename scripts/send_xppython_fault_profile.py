from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BRIDGE_CONFIG = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.json"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.scenario_reproducibility import scenario_fault_payload as _scenario_fault_payload


def default_fault_port(config_path: Path = DEFAULT_BRIDGE_CONFIG, fallback: int = 50111) -> int:
    """Resolve the bridge fault listener from the checked-in runtime config."""
    try:
        payload = json.loads(config_path.read_text(encoding="utf-8"))
        return int(payload.get("fault_udp_bind_port", fallback))
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return fallback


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


def scenario_fault_payload(scenario: dict[str, Any]) -> dict[str, Any]:
    return _scenario_fault_payload(scenario)


def send_payload(payload: dict[str, Any], host: str, port: int, timeout_s: float) -> dict[str, Any] | None:
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        deadline = time.monotonic() + max(float(timeout_s), 0.0)
        sock.sendto(data, (host, port))
        while True:
            remaining_s = deadline - time.monotonic()
            if remaining_s <= 0.0:
                return None
            sock.settimeout(remaining_s)
            try:
                reply, addr = sock.recvfrom(65535)
            except (socket.timeout, ConnectionResetError):
                return None
            # The fault-control port shares localhost with simulator traffic
            # during a live run. Ignore unrelated UDP datagrams and retain the
            # request window for the actual bridge response.
            if addr[0] != host or addr[1] != port:
                continue
            try:
                decoded = json.loads(reply.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            return decoded if isinstance(decoded, dict) else None


def main() -> None:
    parser = argparse.ArgumentParser(description="Send a fault profile update to the XPPython3 ISMPU bridge.")
    parser.add_argument(
        "--scenario",
        default=str(ROOT / "config" / "scenario_sets" / "neural_pid_glideslope_v0" / "train.json"),
        help="Scenario JSON object or list.",
    )
    parser.add_argument("--index", type=int, default=0)
    parser.add_argument("--name", default="")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=default_fault_port())
    parser.add_argument("--timeout-s", type=float, default=5.0)
    parser.add_argument("--ping", action="store_true")
    parser.add_argument("--clear", action="store_true")
    parser.add_argument("--bridge-status", action="store_true", help="Read bridge mapping and timing status.")
    parser.add_argument(
        "--set-telemetry-rate-hz",
        type=int,
        choices=(20, 50),
        help="Temporarily switch bridge telemetry rate; accepted only on ground when control is enabled.",
    )
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    scenario: dict[str, Any] = {}
    if args.ping:
        payload = {"action": "ping"}
    elif args.clear:
        payload = {"action": "clear_fault_profile"}
    elif args.bridge_status:
        payload = {"action": "bridge_status"}
    elif args.set_telemetry_rate_hz is not None:
        payload = {"action": "set_telemetry_rate", "telemetry_rate_hz": args.set_telemetry_rate_hz}
    else:
        scenario = load_scenario(Path(args.scenario), args.index, args.name)
        payload = scenario_fault_payload(scenario)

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
