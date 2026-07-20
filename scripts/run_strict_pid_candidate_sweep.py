from __future__ import annotations

import argparse
import ctypes
import json
import os
import subprocess
import sys
import time
from ctypes import wintypes
from datetime import datetime
from pathlib import Path
from typing import Any, Sequence


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.manage_tz_baseline_runtime import (
    REPO_BRIDGE_CONFIG,
    RUNTIME_PROFILE,
    apply_runtime_profile,
    check_runtime,
    restore_runtime_profile,
)
from scripts.probe_xppython_telemetry import default_telemetry_port, probe as probe_telemetry
from scripts.send_xppython_fault_profile import default_fault_port, send_payload as send_fault_payload


FROZEN_CONTROLLER_CONFIG = (
    ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"
)
RUNS_ROOT = ROOT / "runs"
ACTIVE_RUNTIME_JOURNAL = RUNS_ROOT / ".active_strict_runtime_profile.json"
RELOAD_MAX_ATTEMPTS = 3
RELOAD_RETRY_DELAY_S = 1.0
TELEMETRY_PREFLIGHT_TIMEOUT_S = 3.0
TELEMETRY_PREFLIGHT_MIN_PACKETS = 3
ORPHAN_WATCHDOG_POLL_S = 0.5
ORPHAN_WATCHDOG_START_TIMEOUT_S = 2.0
ORPHAN_WATCHDOG_START_POLL_S = 0.05


def _hidden_console_creationflags() -> int:
    """Return the Windows flag that suppresses console windows for child jobs."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _detached_background_creationflags() -> int:
    """Launch a long-running child without inheriting a visible console."""
    if os.name != "nt":
        return 0
    return (
        getattr(subprocess, "DETACHED_PROCESS", 0)
        | getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        | _hidden_console_creationflags()
    )


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Hide a child console even when a Windows launcher allocates one briefly."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Use pythonw for child jobs so Windows never allocates a console."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable


def _child_sweep_python_executable() -> str:
    """Use the console interpreter for the captured long-running child log.

    ``CREATE_NO_WINDOW`` and the startup info still keep the process invisible
    to the pilot. Unlike ``pythonw``, this reliably preserves an unhandled
    traceback in ``strict_child_sweep.log`` when the sweep fails before it can
    write its own artifacts.
    """
    return sys.executable


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _sweep_result_artifact(out_dir: Path, sweep_args: Sequence[str]) -> dict[str, Any]:
    """Describe child-result availability separately from runtime transaction success."""
    configured_out_dirs = _option_values(sweep_args, "--out-dir")
    if len(configured_out_dirs) > 1:
        return {
            "available": False,
            "reason": "multiple_child_sweep_out_dirs",
            "out_dirs": configured_out_dirs,
        }
    child_out_dir = out_dir / "sweep"
    if configured_out_dirs:
        child_out_dir = _resolve_path(configured_out_dirs[0])
    path = child_out_dir / "profile_results.json"
    if not path.is_file():
        return {
            "available": False,
            "path": str(path.resolve()),
            "reason": "profile_results_missing",
        }
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return {
            "available": False,
            "path": str(path.resolve()),
            "reason": f"profile_results_unreadable:{type(exc).__name__}",
        }
    if not isinstance(payload, list):
        return {
            "available": False,
            "path": str(path.resolve()),
            "reason": "profile_results_not_a_list",
        }
    return {
        "available": True,
        "path": str(path.resolve()),
        "scenario_result_count": len(payload),
        "selection_accepted_count": sum(
            1
            for item in payload
            if isinstance(item, dict)
            and isinstance(item.get("candidate_results"), list)
            and any(
                isinstance(candidate, dict)
                and isinstance(candidate.get("quality"), dict)
                and candidate["quality"].get("selection_accepted") is True
                for candidate in item["candidate_results"]
            )
        ),
    }


def _option_values(arguments: Sequence[str], option: str) -> list[str]:
    """Return repeatable option values from the child sweep command line."""
    values: list[str] = []
    index = 0
    prefix = f"{option}="
    while index < len(arguments):
        token = str(arguments[index])
        if token == option:
            if index + 1 >= len(arguments):
                raise ValueError(f"{option} requires a value")
            values.append(str(arguments[index + 1]))
            index += 2
            continue
        if token.startswith(prefix):
            values.append(token[len(prefix) :])
        index += 1
    return values


def _set_dotted_path(payload: dict[str, Any], dotted_path: str, value: Any) -> None:
    target = payload
    parts = dotted_path.split(".")
    for key in parts[:-1]:
        child = target.get(key)
        if not isinstance(child, dict):
            child = {}
            target[key] = child
        target = child
    target[parts[-1]] = value


def _resolve_path(value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def _candidate_runtime_authority(
    out_dir: Path,
    controller_config: Path,
    runtime_profile: Path,
    sweep_args: Sequence[str],
) -> tuple[Path, Path, dict[str, Any]]:
    """Materialize matching controller and bridge configs for one plugin candidate.

    The bridge is process-global, so a strict transaction can safely apply only
    one plugin variant at a time.  Outer-loop-only profiles keep the frozen
    runtime authority unchanged.
    """
    profile_values = _option_values(sweep_args, "--profiles")
    if not profile_values:
        return controller_config, runtime_profile, {"mode": "requested_runtime_profile"}
    if len(profile_values) != 1:
        raise ValueError("strict sweep accepts exactly one --profiles manifest")

    manifest_path = _resolve_path(profile_values[0])
    payload = json.loads(manifest_path.read_text(encoding="utf-8"))
    entries = payload.get("profiles", payload) if isinstance(payload, dict) else payload
    if not isinstance(entries, list):
        raise ValueError(f"profile manifest must contain a list: {manifest_path}")

    requested_names = _option_values(sweep_args, "--only-profile")
    selected = [entry for entry in entries if isinstance(entry, dict) and str(entry.get("name")) in requested_names]
    if requested_names:
        found = {str(entry.get("name")) for entry in selected}
        missing = sorted(set(requested_names) - found)
        if missing:
            raise ValueError(f"requested profile(s) not found in {manifest_path}: {', '.join(missing)}")
    else:
        selected = [entry for entry in entries if isinstance(entry, dict)]

    plugin_profiles = [
        entry
        for entry in selected
        if isinstance(entry.get("overrides"), dict)
        and any(str(key).startswith("plugin.") for key in entry["overrides"])
    ]
    if not plugin_profiles:
        return controller_config, runtime_profile, {
            "mode": "requested_runtime_profile",
            "profiles_manifest": str(manifest_path.resolve()),
        }
    if len(selected) != 1 or len(plugin_profiles) != 1:
        raise ValueError(
            "plugin-changing strict sweeps require exactly one --only-profile; "
            "the bridge cannot apply multiple plugin variants in one transaction"
        )

    profile = selected[0]
    source_value = profile.get("base_config") or profile.get("config")
    if not isinstance(source_value, str) or not source_value:
        raise ValueError(f"profile {profile.get('name')} has plugin overrides but no base_config/config")
    source_config = _resolve_path(source_value)
    candidate_config = json.loads(source_config.read_text(encoding="utf-8"))
    if not isinstance(candidate_config, dict) or "profiles" in candidate_config:
        raise ValueError(f"profile {profile.get('name')} source must be a controller JSON: {source_config}")
    overrides = profile.get("overrides")
    if not isinstance(overrides, dict):
        raise ValueError(f"profile {profile.get('name')} overrides must be an object")
    for dotted_path, value in overrides.items():
        _set_dotted_path(candidate_config, str(dotted_path), value)
    plugin_config = candidate_config.get("plugin")
    if not isinstance(plugin_config, dict) or not plugin_config:
        raise ValueError(f"profile {profile.get('name')} produced no plugin runtime configuration")

    generated_controller = out_dir / "runtime_authority" / "candidate_controller.json"
    generated_runtime = out_dir / "runtime_authority" / "candidate_plugin_runtime.json"
    _write_json(generated_controller, candidate_config)
    _write_json(generated_runtime, plugin_config)
    return generated_controller, generated_runtime, {
        "mode": "candidate_plugin_runtime",
        "profiles_manifest": str(manifest_path.resolve()),
        "profile": str(profile["name"]),
        "source_config": str(source_config.resolve()),
        "controller_config": str(generated_controller.resolve()),
        "runtime_profile": str(generated_runtime.resolve()),
    }


def _run(command: Sequence[str]) -> subprocess.CompletedProcess[str]:
    """Run strict-transaction helpers without stealing focus from X-Plane."""
    return subprocess.run(
        command,
        cwd=ROOT,
        text=True,
        check=False,
        creationflags=_hidden_console_creationflags(),
        startupinfo=_hidden_console_startupinfo(),
    )


def _reload_scripts() -> subprocess.CompletedProcess[str]:
    return _run(
        [
            _background_python_executable(),
            "-B",
            str(ROOT / "scripts" / "reload_xppython_scripts.py"),
            "--execute",
            "--require-bridge",
        ]
    )


def _reload_scripts_with_retry() -> tuple[subprocess.CompletedProcess[str], int]:
    """Absorb the brief endpoint gap while XPPython3 finishes a prior reload."""
    result = _reload_scripts()
    for attempt in range(1, RELOAD_MAX_ATTEMPTS):
        if result.returncode == 0:
            return result, attempt
        time.sleep(RELOAD_RETRY_DELAY_S)
        result = _reload_scripts()
    return result, RELOAD_MAX_ATTEMPTS


def _telemetry_preflight() -> dict[str, Any]:
    """Fail before a sweep when the reloaded bridge is not publishing state."""
    port = default_telemetry_port()
    result = probe_telemetry(
        "0.0.0.0",
        port,
        TELEMETRY_PREFLIGHT_TIMEOUT_S,
        TELEMETRY_PREFLIGHT_MIN_PACKETS,
    )
    return {
        "port": port,
        "timeout_s": TELEMETRY_PREFLIGHT_TIMEOUT_S,
        "min_packets": TELEMETRY_PREFLIGHT_MIN_PACKETS,
        "probe": result,
        "ok": bool(result.get("ok")),
    }


def _write_runtime_journal(path: Path, payload: dict[str, Any]) -> None:
    """Persist enough state to restore the live bridge after an interrupted run."""
    _write_json(path, {"schema_version": 1, "updated_at": datetime.now().isoformat(), **payload})


def _windows_terminate_process_tree(root_pid: int) -> dict[str, Any]:
    """Terminate a recorded Windows process tree through WinAPI, without a console utility."""
    process_terminate = 0x0001
    th32cs_snapprocess = 0x00000002
    invalid_handle = ctypes.c_void_p(-1).value

    class ProcessEntry32W(ctypes.Structure):
        _fields_ = [
            ("dwSize", wintypes.DWORD),
            ("cntUsage", wintypes.DWORD),
            ("th32ProcessID", wintypes.DWORD),
            ("th32DefaultHeapID", ctypes.c_size_t),
            ("th32ModuleID", wintypes.DWORD),
            ("cntThreads", wintypes.DWORD),
            ("th32ParentProcessID", wintypes.DWORD),
            ("pcPriClassBase", ctypes.c_long),
            ("dwFlags", wintypes.DWORD),
            ("szExeFile", wintypes.WCHAR * 260),
        ]

    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.CreateToolhelp32Snapshot.argtypes = [wintypes.DWORD, wintypes.DWORD]
    kernel32.CreateToolhelp32Snapshot.restype = wintypes.HANDLE
    kernel32.Process32FirstW.argtypes = [wintypes.HANDLE, ctypes.POINTER(ProcessEntry32W)]
    kernel32.Process32FirstW.restype = wintypes.BOOL
    kernel32.Process32NextW.argtypes = [wintypes.HANDLE, ctypes.POINTER(ProcessEntry32W)]
    kernel32.Process32NextW.restype = wintypes.BOOL
    kernel32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
    kernel32.OpenProcess.restype = wintypes.HANDLE
    kernel32.TerminateProcess.argtypes = [wintypes.HANDLE, wintypes.UINT]
    kernel32.TerminateProcess.restype = wintypes.BOOL
    kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel32.CloseHandle.restype = wintypes.BOOL

    snapshot = kernel32.CreateToolhelp32Snapshot(th32cs_snapprocess, 0)
    if snapshot in (None, 0, invalid_handle):
        raise OSError(ctypes.get_last_error(), "CreateToolhelp32Snapshot failed")

    children: dict[int, list[int]] = {}
    try:
        entry = ProcessEntry32W()
        entry.dwSize = ctypes.sizeof(ProcessEntry32W)
        if kernel32.Process32FirstW(snapshot, ctypes.byref(entry)):
            while True:
                children.setdefault(int(entry.th32ParentProcessID), []).append(int(entry.th32ProcessID))
                if not kernel32.Process32NextW(snapshot, ctypes.byref(entry)):
                    break
    finally:
        kernel32.CloseHandle(snapshot)

    process_ids = [root_pid]
    for process_id in process_ids:
        process_ids.extend(children.get(process_id, []))

    terminated_pids: list[int] = []
    skipped_pids: list[dict[str, int | str]] = []
    for process_id in reversed(process_ids):
        handle = kernel32.OpenProcess(process_terminate, False, process_id)
        if not handle:
            skipped_pids.append(
                {"pid": process_id, "reason": "already_exited_or_access_denied", "winerror": ctypes.get_last_error()}
            )
            continue
        try:
            if kernel32.TerminateProcess(handle, 1):
                terminated_pids.append(process_id)
            else:
                skipped_pids.append({"pid": process_id, "reason": "terminate_failed", "winerror": ctypes.get_last_error()})
        finally:
            kernel32.CloseHandle(handle)

    return {
        "method": "winapi_process_tree",
        "root_pid": root_pid,
        "terminated_pids": terminated_pids,
        "skipped_pids": skipped_pids,
    }


def _terminate_recorded_sweep(journal: dict[str, Any]) -> dict[str, Any]:
    """End only the process tree explicitly owned by a stale strict transaction."""
    pid = journal.get("sweep_pid")
    if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0:
        return {"attempted": False, "reason": "no_recorded_sweep_pid"}

    if os.name == "nt":
        return {"attempted": True, "pid": pid, **_windows_terminate_process_tree(pid)}

    command = ["kill", "-TERM", str(pid)]
    completed = _run(command)
    return {
        "attempted": True,
        "pid": pid,
        "command": command,
        "returncode": completed.returncode,
    }


def _release_bridge_controls() -> dict[str, Any]:
    """Neutralize any command held by an interrupted controller before restore."""
    responses: dict[str, Any] = {}
    for name, payload in (
        ("reset_controls", {"action": "reset_controls"}),
        ("clear_fault_profile", {"action": "clear_fault_profile"}),
    ):
        try:
            responses[name] = send_fault_payload(payload, "127.0.0.1", default_fault_port(), 5.0)
        except OSError as exc:
            responses[name] = {"ok": False, "error": str(exc)}
    return responses


def _windows_pid_is_running(pid: int) -> bool:
    """Check a local Windows process without spawning a console utility."""
    process_query_limited_information = 0x1000
    still_active = 259
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    handle = kernel32.OpenProcess(process_query_limited_information, False, pid)
    if not handle:
        return False
    try:
        exit_code = ctypes.c_ulong()
        if not kernel32.GetExitCodeProcess(handle, ctypes.byref(exit_code)):
            return False
        return exit_code.value == still_active
    finally:
        kernel32.CloseHandle(handle)


def _pid_is_running(pid: int) -> bool:
    """Return whether a process id is still live without terminating it."""
    if pid <= 0:
        return False
    if os.name == "nt":
        # The watchdog polls frequently. Use WinAPI directly rather than
        # spawning tasklist, which can flash a console over X-Plane.
        try:
            return _windows_pid_is_running(pid)
        except (AttributeError, OSError):
            return False
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except (PermissionError, OSError):
        return True
    return True


def _read_runtime_journal(journal_path: Path) -> dict[str, Any] | None:
    try:
        payload = json.loads(journal_path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    except (OSError, ValueError, TypeError):
        return None
    return payload if isinstance(payload, dict) else None


def _watchdog_matches_transaction(
    journal: dict[str, Any],
    parent_pid: int,
    sweep_pid: int,
    backup_dir: Path,
    owner_out_dir: Path,
) -> bool:
    """Avoid restoring a newer strict transaction after a PID or journal race."""
    return (
        journal.get("state") == "sweep_running"
        and journal.get("owner_pid") == parent_pid
        and journal.get("sweep_pid") == sweep_pid
        and journal.get("backup_dir") == str(backup_dir.resolve())
        and journal.get("owner_out_dir") == str(owner_out_dir.resolve())
    )


def _orphan_watchdog_report_path(owner_out_dir: Path) -> Path:
    return owner_out_dir / "strict_runtime_orphan_watchdog.json"


def _orphan_watchdog_start_path(owner_out_dir: Path) -> Path:
    return owner_out_dir / "strict_runtime_orphan_watchdog.started.json"


def run_orphan_watchdog(
    parent_pid: int,
    sweep_pid: int,
    backup_dir: Path,
    owner_out_dir: Path,
    journal_path: Path = ACTIVE_RUNTIME_JOURNAL,
    poll_interval_s: float = ORPHAN_WATCHDOG_POLL_S,
    max_checks: int | None = None,
) -> dict[str, Any]:
    """Restore the bridge after reclaiming an orphaned strict child sweep.

    The normal strict owner remains responsible for cleanup. This detached
    watcher merely closes the failure window where an external runner kills the
    owner process after it has launched the child sweep.
    """
    checks = 0
    report_path = _orphan_watchdog_report_path(owner_out_dir)
    _write_json(
        _orphan_watchdog_start_path(owner_out_dir),
        {
            "schema_version": 1,
            "started_at": datetime.now().isoformat(),
            "parent_pid": parent_pid,
            "sweep_pid": sweep_pid,
            "backup_dir": str(backup_dir.resolve()),
            "owner_out_dir": str(owner_out_dir.resolve()),
        },
    )
    while True:
        journal = _read_runtime_journal(journal_path)
        if journal is None:
            result = {"ok": True, "recovered": False, "reason": "owner_cleanup_completed", "checks": checks}
            _write_json(report_path, result)
            return result
        if not _watchdog_matches_transaction(journal, parent_pid, sweep_pid, backup_dir, owner_out_dir):
            result = {"ok": True, "recovered": False, "reason": "journal_replaced_or_invalid", "checks": checks}
            _write_json(report_path, result)
            return result
        if _pid_is_running(parent_pid):
            if max_checks is not None and checks >= max_checks:
                result = {"ok": True, "recovered": False, "reason": "owner_still_running", "checks": checks}
                _write_json(report_path, result)
                return result
            checks += 1
            time.sleep(poll_interval_s)
            continue
        terminated_sweep: dict[str, Any] | None = None
        if _pid_is_running(sweep_pid):
            terminated_sweep = _terminate_recorded_sweep(journal)
            if _pid_is_running(sweep_pid):
                if max_checks is not None and checks >= max_checks:
                    result = {
                        "ok": False,
                        "recovered": False,
                        "reason": "orphan_sweep_termination_incomplete",
                        "checks": checks,
                        "terminated_sweep": terminated_sweep,
                    }
                    _write_json(report_path, result)
                    return result
                checks += 1
                time.sleep(poll_interval_s)
                continue

        try:
            bridge_release = _release_bridge_controls()
            restore = restore_runtime_profile(backup_dir)
            reload_result, reload_attempts = _reload_scripts_with_retry()
            if reload_result.returncode != 0:
                raise RuntimeError("orphan watchdog restored bridge files but failed to reload XPPython scripts")
            journal_path.unlink(missing_ok=True)
            result = {
                "ok": True,
                "recovered": True,
                "reason": "orphan_owner_recovered_after_sweep_termination",
                "checks": checks,
                "parent_pid": parent_pid,
                "sweep_pid": sweep_pid,
                "backup_dir": str(backup_dir.resolve()),
                "terminated_sweep": terminated_sweep,
                "bridge_release": bridge_release,
                "restore": restore,
                "reload_returncode": reload_result.returncode,
                "reload_attempts": reload_attempts,
            }
        except Exception as exc:
            result = {
                "ok": False,
                "recovered": False,
                "reason": "orphan_recovery_failed",
                "checks": checks,
                "parent_pid": parent_pid,
                "sweep_pid": sweep_pid,
                "error": str(exc),
            }
        _write_json(report_path, result)
        return result


def _orphan_watchdog_command(
    parent_pid: int,
    sweep_pid: int,
    backup_dir: Path,
    owner_out_dir: Path,
) -> list[str]:
    return [
        _background_python_executable(),
        "-B",
        str(ROOT / "scripts" / "strict_runtime_orphan_watchdog.py"),
        "--parent-pid",
        str(parent_pid),
        "--sweep-pid",
        str(sweep_pid),
        "--backup-dir",
        str(backup_dir.resolve()),
        "--owner-out-dir",
        str(owner_out_dir.resolve()),
        "--journal-path",
        str(ACTIVE_RUNTIME_JOURNAL.resolve()),
    ]


def _launch_orphan_watchdog(
    parent_pid: int,
    sweep_pid: int,
    backup_dir: Path,
    owner_out_dir: Path,
) -> dict[str, Any]:
    """Detach recovery from terminal/session lifetimes without touching X-Plane."""
    owner_out_dir.mkdir(parents=True, exist_ok=True)
    command = _orphan_watchdog_command(parent_pid, sweep_pid, backup_dir, owner_out_dir)
    creationflags = 0
    breakaway_requested = False
    if os.name == "nt":
        # The watchdog deliberately outlives the sweep, but it must not open a
        # visible console over X-Plane while it monitors recovery.
        creationflags = (
            subprocess.DETACHED_PROCESS
            | subprocess.CREATE_NEW_PROCESS_GROUP
            | _hidden_console_creationflags()
        )
        breakaway = getattr(subprocess, "CREATE_BREAKAWAY_FROM_JOB", 0)
        if breakaway:
            creationflags |= breakaway
            breakaway_requested = True

    log_path = owner_out_dir / "strict_runtime_orphan_watchdog.log"
    try:
        with log_path.open("w", encoding="utf-8") as log_stream:
            process = subprocess.Popen(
                command,
                cwd=str(ROOT),
                text=True,
                stdout=log_stream,
                stderr=subprocess.STDOUT,
                close_fds=True,
                creationflags=creationflags,
                startupinfo=_hidden_console_startupinfo(),
            )
        return {
            "pid": process.pid,
            "command": command,
            "log_path": str(log_path.resolve()),
            "start_path": str(_orphan_watchdog_start_path(owner_out_dir).resolve()),
            "breakaway_requested": breakaway_requested,
            "breakaway_applied": breakaway_requested,
        }
    except OSError as exc:
        if not breakaway_requested:
            raise

        fallback_flags = (
            subprocess.DETACHED_PROCESS
            | subprocess.CREATE_NEW_PROCESS_GROUP
            | _hidden_console_creationflags()
        )
        with log_path.open("a", encoding="utf-8") as log_stream:
            log_stream.write(f"breakaway launch failed: {exc}\nretrying without CREATE_BREAKAWAY_FROM_JOB\n")
            process = subprocess.Popen(
                command,
                cwd=str(ROOT),
                text=True,
                stdout=log_stream,
                stderr=subprocess.STDOUT,
                close_fds=True,
                creationflags=fallback_flags,
                startupinfo=_hidden_console_startupinfo(),
            )
        return {
            "pid": process.pid,
            "command": command,
            "log_path": str(log_path.resolve()),
            "start_path": str(_orphan_watchdog_start_path(owner_out_dir).resolve()),
            "breakaway_requested": True,
            "breakaway_applied": False,
            "breakaway_error": str(exc),
        }


def _with_transaction_sweep_out_dir(out_dir: Path, sweep_args: Sequence[str]) -> list[str]:
    """Keep child sweep artifacts under the strict-runtime transaction directory."""
    resolved = list(sweep_args)
    if any(argument == "--out-dir" or argument.startswith("--out-dir=") for argument in resolved):
        return resolved
    return [*resolved, "--out-dir", str((out_dir / "sweep").resolve())]


def _with_strict_sim_speed(sweep_args: Sequence[str]) -> list[str]:
    """Require real-time simulation for acceptance and dataset evidence.

    The collector may use accelerated time for development diagnostics, but
    an accepted PID label must not depend on an altered flight-model step.
    Keep an explicit ``1`` if supplied; reject any faster request rather than
    silently changing the requested experiment.
    """

    resolved = list(sweep_args)
    for index, argument in enumerate(resolved):
        if argument == "--development-sim-speed":
            if index + 1 >= len(resolved) or resolved[index + 1] != "1":
                raise ValueError("strict PID sweeps require --development-sim-speed 1")
            return resolved
        if argument.startswith("--development-sim-speed="):
            if argument != "--development-sim-speed=1":
                raise ValueError("strict PID sweeps require --development-sim-speed 1")
            return resolved
    return [*resolved, "--development-sim-speed", "1"]


def _recover_interrupted_runtime(journal_path: Path = ACTIVE_RUNTIME_JOURNAL) -> dict[str, Any]:
    """Restore a strict bridge profile left active by a terminated previous process."""
    if not journal_path.is_file():
        return {"recovered": False, "reason": "no_active_runtime_journal"}

    try:
        journal = json.loads(journal_path.read_text(encoding="utf-8"))
        backup_dir = Path(str(journal["backup_dir"])).resolve()
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise RuntimeError(f"cannot safely recover strict runtime journal: {exc}") from exc

    runs_root = RUNS_ROOT.resolve()
    try:
        backup_dir.relative_to(runs_root)
    except ValueError as exc:
        raise RuntimeError(f"strict runtime backup is outside repository runs directory: {backup_dir}") from exc

    manifest_path = backup_dir / "manifest.json"
    if not manifest_path.is_file():
        # The journal is written before the profile mutation. No backup manifest
        # means apply did not finish, so there is nothing safe to restore.
        journal_path.unlink(missing_ok=True)
        return {"recovered": False, "reason": "pre_apply_journal_cleared"}

    terminated_sweep = _terminate_recorded_sweep(journal)
    bridge_release = _release_bridge_controls()
    restore = restore_runtime_profile(backup_dir)
    reload_result, reload_attempts = _reload_scripts_with_retry()
    if reload_result.returncode != 0:
        raise RuntimeError("recovered bridge files but failed to reload XPPython scripts")
    # The interrupted parent may enter its own finally block while recovery is
    # reloading XPPython3. A second unlink is harmless and must not turn a
    # successful bridge restore into a recovery error.
    journal_path.unlink(missing_ok=True)
    return {
        "recovered": True,
        "backup_dir": str(backup_dir),
        "terminated_sweep": terminated_sweep,
        "bridge_release": bridge_release,
        "restore": restore,
        "reload_returncode": reload_result.returncode,
        "reload_attempts": reload_attempts,
    }


def run_strict_sweep(
    out_dir: Path,
    controller_config: Path,
    runtime_profile: Path,
    xplane_root: Path,
    sweep_args: Sequence[str],
    *,
    dry_run: bool = False,
    allow_runtime_reload: bool = False,
) -> dict[str, Any]:
    """Run one strict sweep, or materialize it without touching the simulator.

    A live strict run needs a plugin reload only when it temporarily applies
    the frozen bridge-authority profile. Reloading XPPython can steal focus
    from X-Plane on some Windows systems, so that side effect is opt-in.
    """
    if not sweep_args:
        raise ValueError("candidate sweep arguments are required after '--'")

    effective_sweep_args = _with_transaction_sweep_out_dir(
        out_dir,
        _with_strict_sim_speed(sweep_args),
    )
    effective_controller_config, effective_runtime_profile, runtime_authority = _candidate_runtime_authority(
        out_dir,
        controller_config,
        runtime_profile,
        effective_sweep_args,
    )
    if dry_run and "--dry-run" not in effective_sweep_args:
        effective_sweep_args.append("--dry-run")
    recovery = (
        {"recovered": False, "reason": "skipped_dry_run"}
        if dry_run
        else (
            _recover_interrupted_runtime()
            if allow_runtime_reload
            else {"recovered": False, "reason": "skipped_runtime_reload_not_authorized"}
        )
    )
    contract_path = out_dir / "strict_sweep_contract.json"
    result: dict[str, Any] = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "kind": "strict_pid_candidate_sweep",
        "controller_config": str(controller_config.resolve()),
        "runtime_profile": str(runtime_profile.resolve()),
        "effective_controller_config": str(effective_controller_config.resolve()),
        "effective_runtime_profile": str(effective_runtime_profile.resolve()),
        "runtime_authority": runtime_authority,
        "xplane_root": str(xplane_root),
        "requested_sweep_args": list(sweep_args),
        "sweep_args": effective_sweep_args,
        "runtime_profile_applied": False,
        "runtime_profile_restored": False,
        "runtime_reload_allowed": allow_runtime_reload,
        "interrupted_runtime_recovery": recovery,
        "dry_run": dry_run,
        "commands": [],
        "ok": False,
    }
    _write_json(contract_path, result)
    if dry_run:
        if ACTIVE_RUNTIME_JOURNAL.is_file():
            result["reason"] = "dry_run_blocked_active_runtime_transaction"
            _write_json(contract_path, result)
            return result

        command = [
            _child_sweep_python_executable(),
            "-B",
            str(ROOT / "scripts" / "run_pid_candidate_sweep.py"),
            *effective_sweep_args,
        ]
        result["commands"].append(command)
        sweep_result = _run(command)
        result["sweep_returncode"] = sweep_result.returncode
        result["ok"] = sweep_result.returncode == 0
        result["reason"] = "dry_run_completed" if result["ok"] else "dry_run_failed"
        _write_json(contract_path, result)
        return result

    if not allow_runtime_reload:
        runtime_preflight = check_runtime(
            effective_controller_config,
            effective_runtime_profile,
            REPO_BRIDGE_CONFIG,
            xplane_root,
        )
        result["reason"] = "runtime_reload_not_authorized"
        result["runtime_preflight"] = runtime_preflight
        result["next_action"] = (
            "Run with --allow-runtime-reload only when an XPPython3 reload is acceptable, "
            "or align the bridge profile once outside the collector."
        )
        _write_json(contract_path, result)
        return result

    backup_dir = out_dir / "runtime_profile_backup"
    applied = False
    try:
        _write_runtime_journal(
            ACTIVE_RUNTIME_JOURNAL,
            {
                "state": "preparing",
                "owner_pid": os.getpid(),
                "owner_out_dir": str(out_dir.resolve()),
                "backup_dir": str(backup_dir.resolve()),
            },
        )
        try:
            runtime_apply = apply_runtime_profile(
                effective_controller_config,
                effective_runtime_profile,
                REPO_BRIDGE_CONFIG,
                xplane_root,
                backup_dir,
            )
        except Exception as exc:
            result.update({"reason": "runtime_apply_failed", "runtime_apply_error": str(exc)})
            return result
        applied = True
        result.update({"runtime_profile_applied": True, "runtime_apply": runtime_apply})
        _write_runtime_journal(
            ACTIVE_RUNTIME_JOURNAL,
            {
                "state": "active",
                "owner_pid": os.getpid(),
                "owner_out_dir": str(out_dir.resolve()),
                "backup_dir": str(backup_dir.resolve()),
            },
        )

        reload_command = [
            _background_python_executable(),
            "-B",
            str(ROOT / "scripts" / "reload_xppython_scripts.py"),
            "--execute",
            "--require-bridge",
        ]
        result["commands"].append(reload_command)
        reload_result, reload_attempts = _reload_scripts_with_retry()
        result["reload_after_apply_returncode"] = reload_result.returncode
        result["reload_after_apply_attempts"] = reload_attempts
        if reload_result.returncode != 0:
            result["reason"] = "reload_after_apply_failed"
            return result

        telemetry_preflight = _telemetry_preflight()
        result["telemetry_preflight"] = telemetry_preflight
        if not telemetry_preflight["ok"]:
            result["reason"] = "telemetry_preflight_failed"
            return result

        command = [
            _child_sweep_python_executable(),
            "-B",
            str(ROOT / "scripts" / "run_pid_candidate_sweep.py"),
            *effective_sweep_args,
        ]
        result["commands"].append(command)
        # The strict launcher may be started from the desktop while X-Plane is
        # fullscreen.  Keep the child sweep from creating a visible console.
        # This is the only long-lived child launched by the strict owner.  It
        # must not inherit the launcher terminal: on some Windows hosts that
        # inheritance briefly flashes a console even when pythonw is used.
        sweep_log_path = out_dir / "strict_child_sweep.log"
        with sweep_log_path.open("w", encoding="utf-8") as sweep_log:
            sweep_process = subprocess.Popen(
                command,
                cwd=str(ROOT),
                text=True,
                stdout=sweep_log,
                stderr=subprocess.STDOUT,
                close_fds=True,
                creationflags=_detached_background_creationflags(),
                startupinfo=_hidden_console_startupinfo(),
            )
            _write_runtime_journal(
                ACTIVE_RUNTIME_JOURNAL,
                {
                    "state": "sweep_running",
                    "owner_pid": os.getpid(),
                    "owner_out_dir": str(out_dir.resolve()),
                    "backup_dir": str(backup_dir.resolve()),
                    "sweep_pid": sweep_process.pid,
                },
            )
            result["sweep_pid"] = sweep_process.pid
            result["sweep_log_path"] = str(sweep_log_path.resolve())
            result["orphan_watchdog"] = _launch_orphan_watchdog(
                os.getpid(),
                sweep_process.pid,
                backup_dir,
                out_dir,
            )
            result["sweep_returncode"] = sweep_process.wait()
        result["ok"] = result["sweep_returncode"] == 0
        result["reason"] = "sweep_completed" if result["ok"] else "sweep_failed"
        result["sweep_result_artifact"] = _sweep_result_artifact(out_dir, effective_sweep_args)
        return result
    finally:
        if applied:
            try:
                result["runtime_restore"] = restore_runtime_profile(backup_dir)
                result["runtime_profile_restored"] = True
                reload_command = [
                    _background_python_executable(),
                    "-B",
                    str(ROOT / "scripts" / "reload_xppython_scripts.py"),
                    "--execute",
                    "--require-bridge",
                ]
                result["commands"].append(reload_command)
                reload_result, reload_attempts = _reload_scripts_with_retry()
                result["reload_after_restore_returncode"] = reload_result.returncode
                result["reload_after_restore_attempts"] = reload_attempts
                if reload_result.returncode != 0:
                    result.update({"ok": False, "reason": "reload_after_restore_failed"})
                else:
                    ACTIVE_RUNTIME_JOURNAL.unlink(missing_ok=True)
            except Exception as exc:
                result.update({"ok": False, "reason": "runtime_restore_failed", "runtime_restore_error": str(exc)})
        else:
            ACTIVE_RUNTIME_JOURNAL.unlink(missing_ok=True)
        _write_json(contract_path, result)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run a PID candidate sweep with an explicitly authorized temporary bridge reload."
    )
    parser.add_argument("--out-dir", type=Path, required=True, help="Root for the transaction contract and the child sweep output.")
    parser.add_argument("--controller-config", type=Path, default=FROZEN_CONTROLLER_CONFIG)
    parser.add_argument("--runtime-profile", type=Path, default=RUNTIME_PROFILE)
    parser.add_argument("--xplane-root", type=Path, default=Path(r"D:\\Program Files\\XP"))
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Materialize the child sweep plan without touching bridge files, reloading scripts, or contacting X-Plane.",
    )
    parser.add_argument(
        "--allow-runtime-reload",
        action="store_true",
        help=(
            "Allow temporary bridge-profile replacement and XPPython3 Reload Scripts before and after the live sweep. "
            "Disabled by default because reload can steal focus from X-Plane."
        ),
    )
    parser.add_argument("sweep_args", nargs=argparse.REMAINDER, help="Arguments for run_pid_candidate_sweep.py; place them after '--'.")
    args = parser.parse_args()
    sweep_args = list(args.sweep_args)
    if sweep_args[:1] == ["--"]:
        sweep_args = sweep_args[1:]
    result = run_strict_sweep(
        args.out_dir,
        args.controller_config,
        args.runtime_profile,
        args.xplane_root,
        sweep_args,
        dry_run=args.dry_run,
        allow_runtime_reload=args.allow_runtime_reload,
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
