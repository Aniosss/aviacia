from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any, Callable


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.collect_xppython_scenarios import expected_spawn_plugin_version
from scripts.send_xppython_fault_profile import default_fault_port
from scripts.send_xppython_spawn import send_payload


# This is the same X-Plane command used by XPPython3's "Reload scripts" menu.
RELOAD_SCRIPTS_COMMAND = "XPPython3/reloadScripts"
BRIDGE_FILENAME = "PI_ISMPU_UDP_Bridge.py"
REPO_BRIDGE_SOURCE = ROOT / "plugin" / BRIDGE_FILENAME
SPAWN_FILENAME = "PI_UUEE06C_A330_Spawn.py"
REPO_SPAWN_SOURCE = ROOT / "plugin" / SPAWN_FILENAME

PingFn = Callable[[], dict[str, Any] | None]
CommandSender = Callable[[str], None]


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def xplane_bridge_source_paths(xplane_root: Path) -> list[Path]:
    """Return the one standard XPPython3 user-plugin source path.

    XPPython3 discovers third-party scripts from ``PythonPlugins``. Deploying
    a second identically named bridge beneath XPPython3 itself risks two
    instances competing for the same UDP sockets after a script reload.
    """
    target = xplane_root / "Resources" / "plugins" / "PythonPlugins" / BRIDGE_FILENAME
    return [target] if target.is_file() else []


def sync_bridge_source(source: Path, xplane_root: Path) -> dict[str, Any]:
    """Atomically deploy the bridge source and force a new mtime for reload.

    XPPython3's reloader uses modification times, so ``copy2`` is unsuitable:
    it can preserve an old timestamp and leave the running module unchanged.
    """
    if not source.is_file():
        raise FileNotFoundError(f"bridge source not found: {source}")
    targets = xplane_bridge_source_paths(xplane_root)
    if not targets:
        raise FileNotFoundError(f"no installed bridge sources found under: {xplane_root}")

    payload = source.read_bytes()
    source_sha256 = hashlib.sha256(payload).hexdigest()
    deployed: list[dict[str, str]] = []
    for target in targets:
        temporary = target.with_suffix(target.suffix + ".aviacia-tmp")
        temporary.write_bytes(payload)
        os.replace(temporary, target)
        target_sha256 = _sha256(target)
        if target_sha256 != source_sha256:
            raise RuntimeError(f"bridge source verification failed: {target}")
        deployed.append({"path": str(target.resolve()), "sha256": target_sha256})

    return {
        "ok": True,
        "source": str(source.resolve()),
        "source_sha256": source_sha256,
        "targets": deployed,
    }


def xplane_spawn_source_paths(xplane_root: Path) -> list[Path]:
    """Return the active third-party spawn-plugin source path.

    XPPython3 loads user scripts from ``PythonPlugins``.  A same-named file
    beside the XPPython3 runtime is not the active module and must not be
    deployed as a second live plugin.
    """
    target = xplane_root / "Resources" / "plugins" / "PythonPlugins" / SPAWN_FILENAME
    return [target] if target.is_file() else []


def sync_spawn_source(source: Path, xplane_root: Path) -> dict[str, Any]:
    """Atomically deploy the repository spawn plugin before Reload Scripts."""
    if not source.is_file():
        raise FileNotFoundError(f"spawn source not found: {source}")
    targets = xplane_spawn_source_paths(xplane_root)
    if not targets:
        raise FileNotFoundError(f"no installed spawn source found under: {xplane_root}")

    payload = source.read_bytes()
    source_sha256 = hashlib.sha256(payload).hexdigest()
    deployed: list[dict[str, str]] = []
    for target in targets:
        temporary = target.with_suffix(target.suffix + ".aviacia-tmp")
        temporary.write_bytes(payload)
        os.replace(temporary, target)
        target_sha256 = _sha256(target)
        if target_sha256 != source_sha256:
            raise RuntimeError(f"spawn source verification failed: {target}")
        deployed.append({"path": str(target.resolve()), "sha256": target_sha256})
    return {
        "ok": True,
        "source": str(source.resolve()),
        "source_sha256": source_sha256,
        "targets": deployed,
    }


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


def confirm_bridge_ready(
    ping: PingFn,
    *,
    max_attempts: int,
    poll_interval_s: float,
    sleep: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Confirm the bridge flight-loop callback, not merely its UDP socket."""
    if max_attempts < 1:
        raise ValueError("max_attempts must be at least 1")
    result: dict[str, Any] = {"ok": False, "attempts": 0, "reply": None, "reason": None}
    for attempt in range(1, max_attempts + 1):
        result["attempts"] = attempt
        try:
            reply = ping()
        except Exception as exc:  # pragma: no cover - socket failures vary by host
            result["last_ping_error"] = str(exc)
            reply = None
        result["reply"] = reply
        if isinstance(reply, dict) and reply.get("ok") and reply.get("action") == "pong":
            result["ok"] = True
            result["reason"] = "confirmed"
            return result
        if attempt < max_attempts:
            sleep(poll_interval_s)
    result["reason"] = "bridge_fault_listener_not_confirmed"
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
    parser.add_argument(
        "--sync-bridge-source",
        action="store_true",
        help="Deploy the repository bridge source with a fresh modification time before reload.",
    )
    parser.add_argument("--bridge-source", type=Path, default=REPO_BRIDGE_SOURCE, help="Repository bridge source to deploy.")
    parser.add_argument(
        "--sync-spawn-source",
        action="store_true",
        help="Deploy the repository spawn-plugin source with a fresh modification time before reload.",
    )
    parser.add_argument("--spawn-source", type=Path, default=REPO_SPAWN_SOURCE, help="Repository spawn-plugin source to deploy.")
    parser.add_argument("--xplane-root", type=Path, default=Path(r"D:\\Program Files\\XP"), help="X-Plane installation root.")
    parser.add_argument("--bridge-host", default="127.0.0.1", help="Bridge fault-listener host used for readiness confirmation.")
    parser.add_argument(
        "--bridge-port",
        type=int,
        default=default_fault_port(),
        help="Bridge fault-listener port used for readiness confirmation.",
    )
    parser.add_argument(
        "--require-bridge",
        action="store_true",
        help="Fail unless the reloaded bridge's flight-loop callback replies to a fault-listener ping.",
    )
    parser.add_argument("--ping-timeout-s", type=float, default=1.0, help="Timeout for each spawn-plugin ping.")
    parser.add_argument("--timeout-s", type=float, default=12.0, help="Maximum time to wait for the new plugin version.")
    parser.add_argument("--poll-interval-s", type=float, default=0.5, help="Delay between version checks.")
    args = parser.parse_args()

    if args.timeout_s <= 0 or args.poll_interval_s <= 0 or args.ping_timeout_s <= 0:
        raise SystemExit("--timeout-s, --poll-interval-s, and --ping-timeout-s must be positive")
    if args.execute and args.check:
        raise SystemExit("Use either --execute or --check, not both")
    if (args.sync_bridge_source or args.sync_spawn_source) and not args.execute:
        raise SystemExit("--sync-bridge-source and --sync-spawn-source require --execute")

    expected_version = expected_spawn_plugin_version()
    max_attempts = max(1, math.ceil(args.timeout_s / args.poll_interval_s))

    def ping() -> dict[str, Any] | None:
        return send_payload({"action": "ping"}, args.spawn_host, args.spawn_port, args.ping_timeout_s)

    def bridge_ping() -> dict[str, Any] | None:
        return send_payload({"action": "ping"}, args.bridge_host, args.bridge_port, args.ping_timeout_s)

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
        if args.require_bridge:
            result["bridge"] = confirm_bridge_ready(
                bridge_ping,
                max_attempts=max_attempts,
                poll_interval_s=args.poll_interval_s,
            )
            result["bridge_target"] = f"{args.bridge_host}:{args.bridge_port}"
            if not result["bridge"]["ok"]:
                result["ok"] = False
                result["reason"] = "bridge_fault_listener_not_confirmed"
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if not result["ok"]:
            raise SystemExit(2)
        return

    if args.execute:
        if args.sync_bridge_source:
            source_sync = sync_bridge_source(args.bridge_source, args.xplane_root)
        else:
            source_sync = None
        if args.sync_spawn_source:
            spawn_source_sync = sync_spawn_source(args.spawn_source, args.xplane_root)
        else:
            spawn_source_sync = None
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
    if args.require_bridge:
        result["bridge"] = confirm_bridge_ready(
            bridge_ping,
            max_attempts=max_attempts,
            poll_interval_s=args.poll_interval_s,
        )
        result["bridge_target"] = f"{args.bridge_host}:{args.bridge_port}"
        if not result["bridge"]["ok"]:
            result["ok"] = False
            result["reason"] = "bridge_fault_listener_not_confirmed"
    if args.execute:
        result["preflight"] = preflight
        result["bridge_source_sync"] = source_sync
        result["spawn_source_sync"] = spawn_source_sync
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
