from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Sequence


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.tz_acceptance_suite import (
    FROZEN_BASELINE_CONFIG,
    FROZEN_BASELINE_CONFIG_RELATIVE,
    FROZEN_BASELINE_CONFIG_SHA256,
    MANIFEST_PATH,
    SUITE_PATH,
    validate_manifest,
    validate_suite,
)
from scripts.manage_tz_baseline_runtime import (
    REPO_BRIDGE_CONFIG,
    RUNTIME_PROFILE,
    apply_runtime_profile,
    restore_runtime_profile,
)
from xp_pid_bridge.profile_routing import load_routing_manifest, validate_routing_coverage


CommandRunner = Callable[[Sequence[str]], subprocess.CompletedProcess[str]]


def _hidden_console_creationflags() -> int:
    """Suppress transient consoles created by acceptance helper processes."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Hide a spawned helper window while preserving visible caller output."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Use pythonw for nested collectors on Windows."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _display_path(path: Path) -> str:
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return str(path)


def _baseline_contract(controller_config: Path | None) -> dict[str, Any]:
    if controller_config is None:
        return {
            "kind": "frozen",
            "path": FROZEN_BASELINE_CONFIG_RELATIVE,
            "sha256": FROZEN_BASELINE_CONFIG_SHA256,
        }
    path = controller_config.resolve()
    errors: list[str] = []
    if not path.is_file():
        errors.append("candidate_controller_config_missing")
    else:
        try:
            payload = _load_json(path)
            if not isinstance(payload, dict):
                errors.append("candidate_controller_config_not_an_object")
        except (OSError, json.JSONDecodeError):
            errors.append("candidate_controller_config_invalid_json")
    return {
        "kind": "candidate",
        "path": _display_path(path),
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest() if not errors else None,
        "errors": errors,
    }


def acceptance_preflight(
    controller_config: Path | None = None,
    controller_routing_manifest: Path | None = None,
) -> dict[str, Any]:
    suite = _load_json(SUITE_PATH)
    if not isinstance(suite, list):
        return {"ok": False, "errors": ["suite_not_a_list"]}
    suite_validation = validate_suite(suite)
    if controller_config is not None and controller_routing_manifest is not None:
        return {"ok": False, "errors": ["controller_config_and_routing_manifest_are_mutually_exclusive"]}
    routing_manifest = None
    if controller_routing_manifest is not None:
        routing_manifest, baseline = load_routing_manifest(controller_routing_manifest, ROOT)
        if routing_manifest is not None:
            coverage = validate_routing_coverage(routing_manifest, baseline, suite)
            baseline["coverage"] = coverage["coverage"]
            baseline["errors"] = coverage["errors"]
    else:
        baseline = _baseline_contract(controller_config)
    manifest_validation = (
        validate_manifest(_load_json(MANIFEST_PATH), suite)
        if controller_config is None and controller_routing_manifest is None
        else {"ok": True, "errors": [], "skipped_for_candidate": True}
    )
    return {
        "ok": suite_validation["ok"] and manifest_validation["ok"] and not baseline.get("errors"),
        "suite": suite_validation,
        "manifest": manifest_validation,
        "baseline": baseline,
    }


def collection_command(
    out_dir: Path,
    max_seconds: float,
    dry_run: bool,
    controller_config: Path = FROZEN_BASELINE_CONFIG,
    controller_routing_manifest: Path | None = None,
    plugin_config: Path | None = None,
    scenario_limit: int = 0,
) -> list[str]:
    command = [
        _background_python_executable(),
        "-B",
        str(ROOT / "scripts" / "collect_xppython_scenarios.py"),
        "--scenarios",
        str(SUITE_PATH),
        "--controller-config",
        str(controller_config),
        "--limit",
        str(scenario_limit),
        "--post-spawn-precheck",
        "--post-spawn-retries",
        "1",
        "--post-spawn-probe-timeout-s",
        "12",
        "--post-spawn-probe-min-packets",
        "6",
        # The controller keeps PID disarmed during this observation. Six fresh
        # samples prove the recovery is presently stable without rejecting a
        # clean spawn for an earlier, already-decayed teleport transient.
        "--post-spawn-stability-tail-packets",
        "6",
        "--defer-fault-profile-until-post-spawn",
        "--max-seconds",
        str(max_seconds),
        "--out-dir",
        str(out_dir),
    ]
    if controller_routing_manifest is not None:
        command.extend(["--controller-routing-manifest", str(controller_routing_manifest)])
    if plugin_config is not None:
        command.extend(["--plugin-config", str(plugin_config)])
    if dry_run:
        command.append("--dry-run")
    return command


def _run(command: Sequence[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        command,
        cwd=ROOT,
        text=True,
        check=False,
        creationflags=_hidden_console_creationflags(),
        startupinfo=_hidden_console_startupinfo(),
    )


def run_acceptance(
    out_dir: Path,
    max_seconds: float,
    execute: bool,
    controller_config: Path | None = None,
    controller_routing_manifest: Path | None = None,
    runtime_profile: Path | None = None,
    xplane_root: Path = Path(r"D:\Program Files\XP"),
    runner: CommandRunner = _run,
    scenario_limit: int = 0,
    allow_runtime_reload: bool = False,
) -> dict[str, Any]:
    """Run the complete TZ suite or an explicitly limited diagnostic screen."""
    if scenario_limit < 0:
        raise ValueError("scenario_limit must be non-negative")
    active_controller_config = controller_config.resolve() if controller_config is not None else FROZEN_BASELINE_CONFIG
    active_routing_manifest = (
        controller_routing_manifest.resolve() if controller_routing_manifest is not None else None
    )
    preflight = acceptance_preflight(controller_config, active_routing_manifest)
    result: dict[str, Any] = {
        "name": "xppython_06r_tz_acceptance_v1",
        "created_at": datetime.now().isoformat(),
        "mode": "live" if execute else "dry_run",
        "scope": "full_tz_suite" if scenario_limit == 0 else "limited_diagnostic",
        "scenario_limit": scenario_limit,
        "out_dir": str(out_dir),
        "preflight": preflight,
        "baseline": preflight.get("baseline"),
        "commands": [],
        "runtime_profile": {
            "requested": str(runtime_profile.resolve()) if runtime_profile is not None else None,
            "applied": False,
            "restored": False,
            "reload_allowed": allow_runtime_reload,
        },
        "ok": False,
    }
    contract_path = out_dir / "tz_acceptance_contract.json"
    _write_json(contract_path, result)
    if not preflight["ok"]:
        result["reason"] = "baseline_preflight_failed"
        _write_json(contract_path, result)
        return result

    if execute and runtime_profile is not None and not allow_runtime_reload:
        result["reason"] = "runtime_reload_not_authorized"
        result["next_action"] = (
            "Run with --allow-runtime-reload only when the temporary bridge profile and an XPPython3 reload are acceptable."
        )
        _write_json(contract_path, result)
        return result

    profile_applied = False
    try:
        if execute:
            if runtime_profile is not None:
                backup_dir = out_dir / "runtime_profile_backup"
                try:
                    runtime_apply = apply_runtime_profile(
                        active_controller_config,
                        runtime_profile,
                        REPO_BRIDGE_CONFIG,
                        xplane_root,
                        backup_dir,
                    )
                except Exception as exc:
                    result["reason"] = "runtime_profile_apply_failed"
                    result["runtime_profile"]["apply_error"] = str(exc)
                    return result
                profile_applied = True
                result["runtime_profile"].update(
                    {
                        "applied": True,
                        "backup_dir": runtime_apply["backup_dir"],
                        "apply": runtime_apply,
                    }
                )
                plugin_command = [
                    _background_python_executable(),
                    "-B",
                    str(ROOT / "scripts" / "reload_xppython_scripts.py"),
                    "--execute",
                ]
                result["commands"].append(plugin_command)
                plugin_result = runner(plugin_command)
                result["plugin_reload_after_apply_returncode"] = plugin_result.returncode
                if plugin_result.returncode != 0:
                    result["reason"] = "live_plugin_reload_after_runtime_apply_failed"
                    return result
            else:
                plugin_command = [
                    _background_python_executable(),
                    "-B",
                    str(ROOT / "scripts" / "reload_xppython_scripts.py"),
                    "--check",
                ]
                result["commands"].append(plugin_command)
                plugin_result = runner(plugin_command)
                result["plugin_check_returncode"] = plugin_result.returncode
                if plugin_result.returncode != 0:
                    result["reason"] = "live_plugin_version_check_failed"
                    return result

        collect_command = collection_command(
            out_dir,
            max_seconds,
            dry_run=not execute,
            controller_config=active_controller_config,
            controller_routing_manifest=active_routing_manifest,
            plugin_config=runtime_profile,
            scenario_limit=scenario_limit,
        )
        result["commands"].append(collect_command)
        collect_result = runner(collect_command)
        result["collection_returncode"] = collect_result.returncode
        # Abort/timeout cases are training and safety evidence too. Export their
        # controller stdout before returning the fail-closed collection status.
        if execute:
            export_command = [
                _background_python_executable(),
                "-B",
                str(ROOT / "scripts" / "export_xppython_collection.py"),
                str(out_dir),
                "--controller-config",
                str(active_controller_config),
            ]
            result["commands"].append(export_command)
            export_result = runner(export_command)
            result["export_xppython_collection.py_returncode"] = export_result.returncode
            if export_result.returncode != 0:
                result["reason"] = "export_xppython_collection.py_failed"
                return result
        if collect_result.returncode != 0:
            result["reason"] = "collection_failed"
            return result

        if not execute:
            result.update({"ok": True, "reason": "dry_run_preflight_passed"})
            return result

        for script in ("check_xppython_collection.py",):
            command = [
                sys.executable,
                "-B",
                str(ROOT / "scripts" / script),
                str(out_dir),
                "--controller-config",
                str(active_controller_config),
            ]
            if script == "check_xppython_collection.py":
                command.append("--fail-on-tz")
            result["commands"].append(command)
            command_result = runner(command)
            result[f"{script}_returncode"] = command_result.returncode
            if command_result.returncode != 0:
                result["reason"] = f"{script}_failed"
                return result

        result.update(
            {
                "ok": True,
                "reason": "full_tz_acceptance_passed"
                if scenario_limit == 0
                else "limited_diagnostic_passed",
            }
        )
        return result
    finally:
        if profile_applied:
            backup_dir = Path(str(result["runtime_profile"]["backup_dir"]))
            try:
                runtime_restore = restore_runtime_profile(backup_dir)
                result["runtime_profile"].update({"restored": True, "restore": runtime_restore})
                reload_command = [
                    _background_python_executable(),
                    "-B",
                    str(ROOT / "scripts" / "reload_xppython_scripts.py"),
                    "--execute",
                ]
                result["commands"].append(reload_command)
                reload_result = runner(reload_command)
                result["plugin_reload_after_restore_returncode"] = reload_result.returncode
                if reload_result.returncode != 0:
                    result.update({"ok": False, "reason": "live_plugin_reload_after_runtime_restore_failed"})
            except Exception as exc:
                result["runtime_profile"]["restore_error"] = str(exc)
                result.update({"ok": False, "reason": "runtime_profile_restore_failed"})
        _write_json(contract_path, result)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the fixed TZ suite or a limited diagnostic screen with the frozen PID or an explicit candidate PID.")
    parser.add_argument("--execute", action="store_true", help="Run live X-Plane scenarios. Without this flag only dry-run contracts are generated.")
    parser.add_argument("--out-dir", help="Output collection directory. Defaults to a timestamped runs/tz_acceptance_v1_* directory.")
    parser.add_argument("--max-seconds", type=float, default=420.0, help="Maximum wall-clock duration for each live scenario.")
    parser.add_argument(
        "--controller-config",
        type=Path,
        help="Explicit candidate PID config. It is recorded as a candidate and never changes the frozen baseline contract.",
    )
    parser.add_argument(
        "--controller-routing-manifest",
        type=Path,
        help="Explicit deterministic scenario-to-PID routing candidate. Every mandatory case must have exactly one bounded route.",
    )
    parser.add_argument(
        "--runtime-profile",
        type=Path,
        help=(
            "Bridge profile used for runtime-contract validation. During a live acceptance run it is backed up, "
            "applied, restored, and both changes are followed by XPPython script reloads."
        ),
    )
    parser.add_argument(
        "--use-frozen-runtime-profile",
        action="store_true",
        help="Use the checked-in compatibility profile required by the frozen 2026-07-10 baseline.",
    )
    parser.add_argument(
        "--allow-runtime-reload",
        action="store_true",
        help="Allow temporary bridge-profile replacement and XPPython3 Reload Scripts for an explicit runtime profile.",
    )
    parser.add_argument("--xplane-root", type=Path, default=Path(r"D:\Program Files\XP"))
    parser.add_argument(
        "--scenario-limit",
        type=int,
        default=0,
        help="Run only the first N fixed-suite scenarios for a diagnostic screen; 0 is the mandatory full suite and the only acceptance mode.",
    )
    args = parser.parse_args()
    if args.max_seconds <= 0:
        raise SystemExit("--max-seconds must be positive")
    if args.scenario_limit < 0:
        raise SystemExit("--scenario-limit must be non-negative")
    if args.runtime_profile is not None and args.use_frozen_runtime_profile:
        raise SystemExit("Use either --runtime-profile or --use-frozen-runtime-profile, not both")
    out_dir = Path(args.out_dir) if args.out_dir else ROOT / "runs" / f"tz_acceptance_v1_{datetime.now():%Y%m%d_%H%M%S}"
    result = run_acceptance(
        out_dir,
        args.max_seconds,
        args.execute,
        controller_config=args.controller_config,
        controller_routing_manifest=args.controller_routing_manifest,
        runtime_profile=RUNTIME_PROFILE if args.use_frozen_runtime_profile else args.runtime_profile,
        xplane_root=args.xplane_root,
        scenario_limit=args.scenario_limit,
        allow_runtime_reload=args.allow_runtime_reload,
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
