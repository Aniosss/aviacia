from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Callable


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.collect_xppython_scenarios import expected_spawn_plugin_version
from scripts.send_xppython_spawn import send_payload


# This is the same X-Plane command used by XPPython3's "Reload scripts" menu.
RELOAD_SCRIPTS_COMMAND = "XPPython3/reloadScripts"

PingFn = Callable[[], dict[str, Any] | None]
CommandSender = Callable[[str], None]


def reload_and_confirm(
    command_sender: CommandSender,
    ping: PingFn,
    expected_version: str,
    *,
    max_attempts: int,
    poll_interval_s: float,
    dry_run: bool = False,
    sleep: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Reload XPPython scripts once and wait for the expected spawn-plugin version."""
    if max_attempts < 1:
        raise ValueError("max_attempts must be at least 1")

    result: dict[str, Any] = {
        "ok": False,
        "command": RELOAD_SCRIPTS_COMMAND,
        "expected_version": expected_version,
        "actual_version": None,
        "attempts": 0,
        "dry_run": dry_run,
        "reason": None,
    }
    if dry_run:
        result["ok"] = True
        result["reason"] = "dry_run"
        return result

    try:
        command_sender(RELOAD_SCRIPTS_COMMAND)
    except Exception as exc:  # pragma: no cover - exact socket errors are OS-dependent
        result["reason"] = "reload_command_send_failed"
        result["error"] = str(exc)
        return result

    for attempt in range(1, max_attempts + 1):
        result["attempts"] = attempt
        try:
            reply = ping()
        except Exception as exc:  # pragma: no cover - defensive against malformed UDP replies
            result["last_ping_error"] = str(exc)
            reply = None
        actual_version = reply.get("version") if isinstance(reply, dict) else None
        result["actual_version"] = actual_version
        if isinstance(reply, dict) and reply.get("ok") and actual_version == expected_version:
            result["ok"] = True
            result["reason"] = "confirmed"
            return result
        if attempt < max_attempts:
            sleep(poll_interval_s)

    result["reason"] = "spawn_plugin_version_not_confirmed"
    return result


def send_xplane_command(command: str, host: str, port: int) -> None:
    from XPlaneConnectX import XPlaneConnectX

    client = XPlaneConnectX(ip=host, port=port)
    try:
        client.sendCMND(command)
    finally:
        client.sock.close()


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Reload XPPython3 scripts through XPlaneConnectX, then confirm the active spawn-plugin "
            "version. X-Plane is never restarted."
        )
    )
    parser.add_argument("--execute", action="store_true", help="Request remote XPPython3/reloadScripts execution.")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Confirm the live spawn-plugin version without reloading any scripts.",
    )
    parser.add_argument("--host", default="127.0.0.1", help="XPlaneConnectX host.")
    parser.add_argument("--port", type=int, default=49000, help="XPlaneConnectX UDP port.")
    parser.add_argument("--spawn-host", default="127.0.0.1", help="Spawn plugin UDP host used for confirmation.")
    parser.add_argument("--spawn-port", type=int, default=50110, help="Spawn plugin UDP port used for confirmation.")
    parser.add_argument("--ping-timeout-s", type=float, default=1.0, help="Timeout for each spawn-plugin ping.")
    parser.add_argument("--timeout-s", type=float, default=12.0, help="Maximum time to wait for the new plugin version.")
    parser.add_argument("--poll-interval-s", type=float, default=0.5, help="Delay between version checks.")
    args = parser.parse_args()

    if args.timeout_s <= 0 or args.poll_interval_s <= 0 or args.ping_timeout_s <= 0:
        raise SystemExit("--timeout-s, --poll-interval-s, and --ping-timeout-s must be positive")
    if args.execute and args.check:
        raise SystemExit("Use either --execute or --check, not both")

    expected_version = expected_spawn_plugin_version()
    max_attempts = max(1, math.ceil(args.timeout_s / args.poll_interval_s))

    def ping() -> dict[str, Any] | None:
        return send_payload({"action": "ping"}, args.spawn_host, args.spawn_port, args.ping_timeout_s)

    if args.check:
        try:
            reply = ping()
        except Exception as exc:  # pragma: no cover - socket failures vary by host
            reply = {"ok": False, "error": str(exc)}
        actual_version = reply.get("version") if isinstance(reply, dict) else None
        result = {
            "ok": isinstance(reply, dict) and reply.get("ok") and actual_version == expected_version,
            "command": None,
            "expected_version": expected_version,
            "actual_version": actual_version,
            "reply": reply,
            "reason": "confirmed" if actual_version == expected_version else "spawn_plugin_version_not_confirmed",
            "xpc_target": f"{args.host}:{args.port}",
            "spawn_target": f"{args.spawn_host}:{args.spawn_port}",
        }
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if not result["ok"]:
            raise SystemExit(2)
        return

    if args.execute:
        try:
            preflight = ping()
        except Exception as exc:  # pragma: no cover - socket failures vary by host
            preflight = {"ok": False, "error": str(exc)}
        if not isinstance(preflight, dict) or not preflight.get("ok"):
            print(
                json.dumps(
                    {
                        "ok": False,
                        "command": RELOAD_SCRIPTS_COMMAND,
                        "expected_version": expected_version,
                        "preflight": preflight,
                        "reason": "spawn_plugin_preflight_failed",
                    },
                    ensure_ascii=False,
                    indent=2,
                )
            )
            raise SystemExit(2)

    result = reload_and_confirm(
        lambda command: send_xplane_command(command, args.host, args.port),
        ping,
        expected_version,
        max_attempts=max_attempts,
        poll_interval_s=args.poll_interval_s,
        dry_run=not args.execute,
    )
    result["xpc_target"] = f"{args.host}:{args.port}"
    result["spawn_target"] = f"{args.spawn_host}:{args.spawn_port}"
    if args.execute:
        result["preflight"] = preflight
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
