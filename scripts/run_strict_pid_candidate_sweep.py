from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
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
    restore_runtime_profile,
)
from scripts.send_xppython_fault_profile import send_payload as send_fault_payload


FROZEN_CONTROLLER_CONFIG = (
    ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"
)
RUNS_ROOT = ROOT / "runs"
ACTIVE_RUNTIME_JOURNAL = RUNS_ROOT / ".active_strict_runtime_profile.json"


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _run(command: Sequence[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(command, cwd=ROOT, text=True, check=False)


def _reload_scripts() -> subprocess.CompletedProcess[str]:
    return _run([sys.executable, "-B", str(ROOT / "scripts" / "reload_xppython_scripts.py"), "--execute"])


def _write_runtime_journal(path: Path, payload: dict[str, Any]) -> None:
    """Persist enough state to restore the live bridge after an interrupted run."""
    _write_json(path, {"schema_version": 1, "updated_at": datetime.now().isoformat(), **payload})


def _terminate_recorded_sweep(journal: dict[str, Any]) -> dict[str, Any]:
    """End only the process tree explicitly owned by a stale strict transaction."""
    pid = journal.get("sweep_pid")
    if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0:
        return {"attempted": False, "reason": "no_recorded_sweep_pid"}

    if os.name == "nt":
        command = ["taskkill", "/PID", str(pid), "/T", "/F"]
    else:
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
            responses[name] = send_fault_payload(payload, "127.0.0.1", 50111, 5.0)
        except OSError as exc:
            responses[name] = {"ok": False, "error": str(exc)}
    return responses


def _with_transaction_sweep_out_dir(out_dir: Path, sweep_args: Sequence[str]) -> list[str]:
    """Keep child sweep artifacts under the strict-runtime transaction directory."""
    resolved = list(sweep_args)
    if any(argument == "--out-dir" or argument.startswith("--out-dir=") for argument in resolved):
        return resolved
    return [*resolved, "--out-dir", str((out_dir / "sweep").resolve())]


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
        journal_path.unlink()
        return {"recovered": False, "reason": "pre_apply_journal_cleared"}

    terminated_sweep = _terminate_recorded_sweep(journal)
    bridge_release = _release_bridge_controls()
    restore = restore_runtime_profile(backup_dir)
    reload_result = _reload_scripts()
    if reload_result.returncode != 0:
        raise RuntimeError("recovered bridge files but failed to reload XPPython scripts")
    journal_path.unlink()
    return {
        "recovered": True,
        "backup_dir": str(backup_dir),
        "terminated_sweep": terminated_sweep,
        "bridge_release": bridge_release,
        "restore": restore,
        "reload_returncode": reload_result.returncode,
    }


def run_strict_sweep(
    out_dir: Path,
    controller_config: Path,
    runtime_profile: Path,
    xplane_root: Path,
    sweep_args: Sequence[str],
) -> dict[str, Any]:
    """Run exactly one candidate-sweep invocation under a restorable strict runtime."""
    if not sweep_args:
        raise ValueError("candidate sweep arguments are required after '--'")

    effective_sweep_args = _with_transaction_sweep_out_dir(out_dir, sweep_args)
    recovery = _recover_interrupted_runtime()
    contract_path = out_dir / "strict_sweep_contract.json"
    result: dict[str, Any] = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "kind": "strict_pid_candidate_sweep",
        "controller_config": str(controller_config.resolve()),
        "runtime_profile": str(runtime_profile.resolve()),
        "xplane_root": str(xplane_root),
        "requested_sweep_args": list(sweep_args),
        "sweep_args": effective_sweep_args,
        "runtime_profile_applied": False,
        "runtime_profile_restored": False,
        "interrupted_runtime_recovery": recovery,
        "commands": [],
        "ok": False,
    }
    _write_json(contract_path, result)
    backup_dir = out_dir / "runtime_profile_backup"
    applied = False
    try:
        _write_runtime_journal(
            ACTIVE_RUNTIME_JOURNAL,
            {
                "state": "preparing",
                "owner_out_dir": str(out_dir.resolve()),
                "backup_dir": str(backup_dir.resolve()),
            },
        )
        runtime_apply = apply_runtime_profile(
            controller_config,
            runtime_profile,
            REPO_BRIDGE_CONFIG,
            xplane_root,
            backup_dir,
        )
        applied = True
        result.update({"runtime_profile_applied": True, "runtime_apply": runtime_apply})
        _write_runtime_journal(
            ACTIVE_RUNTIME_JOURNAL,
            {
                "state": "active",
                "owner_out_dir": str(out_dir.resolve()),
                "backup_dir": str(backup_dir.resolve()),
            },
        )

        reload_command = [sys.executable, "-B", str(ROOT / "scripts" / "reload_xppython_scripts.py"), "--execute"]
        result["commands"].append(reload_command)
        reload_result = _run(reload_command)
        result["reload_after_apply_returncode"] = reload_result.returncode
        if reload_result.returncode != 0:
            result["reason"] = "reload_after_apply_failed"
            return result

        command = [
            sys.executable,
            "-B",
            str(ROOT / "scripts" / "run_pid_candidate_sweep.py"),
            *effective_sweep_args,
        ]
        result["commands"].append(command)
        sweep_process = subprocess.Popen(command, cwd=str(ROOT), text=True)
        _write_runtime_journal(
            ACTIVE_RUNTIME_JOURNAL,
            {
                "state": "sweep_running",
                "owner_out_dir": str(out_dir.resolve()),
                "backup_dir": str(backup_dir.resolve()),
                "sweep_pid": sweep_process.pid,
            },
        )
        result["sweep_pid"] = sweep_process.pid
        result["sweep_returncode"] = sweep_process.wait()
        result["ok"] = result["sweep_returncode"] == 0
        result["reason"] = "sweep_completed" if result["ok"] else "sweep_failed"
        return result
    finally:
        if applied:
            try:
                result["runtime_restore"] = restore_runtime_profile(backup_dir)
                result["runtime_profile_restored"] = True
                reload_command = [sys.executable, "-B", str(ROOT / "scripts" / "reload_xppython_scripts.py"), "--execute"]
                result["commands"].append(reload_command)
                reload_result = _run(reload_command)
                result["reload_after_restore_returncode"] = reload_result.returncode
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
        description="Run a PID candidate sweep with temporary frozen bridge authority and guaranteed restore/reload."
    )
    parser.add_argument("--out-dir", type=Path, required=True, help="Root for the transaction contract and the child sweep output.")
    parser.add_argument("--controller-config", type=Path, default=FROZEN_CONTROLLER_CONFIG)
    parser.add_argument("--runtime-profile", type=Path, default=RUNTIME_PROFILE)
    parser.add_argument("--xplane-root", type=Path, default=Path(r"D:\\Program Files\\XP"))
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
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
