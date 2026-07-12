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

from scripts.scenario_reproducibility import scenario_fault_payload as _scenario_fault_payload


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
        sock.settimeout(timeout_s)
        sock.sendto(data, (host, port))
        try:
            reply, _addr = sock.recvfrom(65535)
        except (socket.timeout, ConnectionResetError):
            return None
    return json.loads(reply.decode("utf-8"))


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
    parser.add_argument("--port", type=int, default=50111)
    parser.add_argument("--timeout-s", type=float, default=5.0)
    parser.add_argument("--ping", action="store_true")
    parser.add_argument("--clear", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    scenario: dict[str, Any] = {}
    if args.ping:
        payload = {"action": "ping"}
    elif args.clear:
        payload = {"action": "clear_fault_profile"}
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
