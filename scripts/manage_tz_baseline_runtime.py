from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.collect_xppython_scenarios import _build_runtime_config_contract


FROZEN_CONTROLLER_CONFIG = (
    ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"
)
RUNTIME_PROFILE = (
    ROOT
    / "baselines"
    / "xppython_udp_uuee06r_ils_strict_20260710"
    / "plugin"
    / "PI_ISMPU_UDP_Bridge.runtime_compat.json"
)
REPO_BRIDGE_CONFIG = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.json"
BRIDGE_FILENAME = "PI_ISMPU_UDP_Bridge.json"


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def xplane_bridge_paths(xplane_root: Path) -> list[Path]:
    directories = (
        xplane_root / "Resources" / "plugins" / "PythonPlugins",
        xplane_root / "Resources" / "plugins" / "XPPython3",
    )
    return [directory / BRIDGE_FILENAME for directory in directories if (directory / BRIDGE_FILENAME).is_file()]


def active_bridge_paths(repo_bridge_config: Path, xplane_root: Path) -> list[Path]:
    return [repo_bridge_config, *xplane_bridge_paths(xplane_root)]


def _contract_report(controller_config: Path, bridge_config: Path) -> dict[str, Any]:
    return _build_runtime_config_contract(controller_config, bridge_config)


def check_runtime(
    controller_config: Path,
    runtime_profile: Path,
    repo_bridge_config: Path,
    xplane_root: Path,
) -> dict[str, Any]:
    profile_contract = _contract_report(controller_config, runtime_profile)
    xplane_targets = xplane_bridge_paths(xplane_root)
    targets = [repo_bridge_config, *xplane_targets]
    entries: list[dict[str, Any]] = []
    for path in targets:
        contract = _contract_report(controller_config, path)
        entries.append(
            {
                "path": str(path.resolve()),
                "exists": path.is_file(),
                "sha256": _sha256(path) if path.is_file() else None,
                "contract": contract["validation"],
            }
        )
    ok = profile_contract["validation"]["status"] == "passed" and bool(entries) and all(
        entry["contract"]["status"] == "passed" for entry in entries
    )
    return {
        "ok": ok,
        "controller_config": str(controller_config.resolve()),
        "runtime_profile": {
            "path": str(runtime_profile.resolve()),
            "sha256": _sha256(runtime_profile) if runtime_profile.is_file() else None,
            "contract": profile_contract["validation"],
        },
        "xplane_target_count": len(xplane_targets),
        "active_targets": entries,
    }


def _replace_bytes(path: Path, payload: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".aviacia-tmp")
    temporary.write_bytes(payload)
    os.replace(temporary, path)


def apply_runtime_profile(
    controller_config: Path,
    runtime_profile: Path,
    repo_bridge_config: Path,
    xplane_root: Path,
    backup_dir: Path,
) -> dict[str, Any]:
    profile_contract = _contract_report(controller_config, runtime_profile)
    if profile_contract["validation"]["status"] != "passed":
        raise ValueError("runtime profile does not satisfy the frozen controller plugin contract")
    xplane_targets = xplane_bridge_paths(xplane_root)
    targets = [repo_bridge_config, *xplane_targets]
    missing = [str(path) for path in targets if not path.is_file()]
    if not xplane_targets or missing:
        raise FileNotFoundError(f"bridge runtime targets unavailable: {missing or 'no installed X-Plane bridge config'}")
    if backup_dir.exists():
        raise FileExistsError(f"backup directory already exists: {backup_dir}")

    profile_bytes = runtime_profile.read_bytes()
    backup_dir.mkdir(parents=True)
    backups: list[dict[str, str]] = []
    try:
        for index, target in enumerate(targets):
            backup = backup_dir / f"{index:02d}_{target.name}"
            shutil.copy2(target, backup)
            backups.append(
                {
                    "target": str(target.resolve()),
                    "backup": str(backup.resolve()),
                    "before_sha256": _sha256(backup),
                }
            )
        for target in targets:
            _replace_bytes(target, profile_bytes)
        checks = check_runtime(controller_config, runtime_profile, repo_bridge_config, xplane_root)
        if not checks["ok"]:
            raise RuntimeError("applied runtime profile did not satisfy the controller contract")
    except Exception:
        for backup_info in backups:
            target = Path(backup_info["target"])
            backup = Path(backup_info["backup"])
            if backup.is_file():
                _replace_bytes(target, backup.read_bytes())
        raise

    manifest = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "kind": "tz_baseline_runtime_backup",
        "controller_config": str(controller_config.resolve()),
        "runtime_profile": str(runtime_profile.resolve()),
        "runtime_profile_sha256": _sha256(runtime_profile),
        "targets": backups,
        "applied_sha256": _sha256(repo_bridge_config),
    }
    manifest_path = backup_dir / "manifest.json"
    _write_json(manifest_path, manifest)
    return {"ok": True, "backup_dir": str(backup_dir.resolve()), "manifest": manifest, "check": checks}


def restore_runtime_profile(backup_dir: Path) -> dict[str, Any]:
    manifest_path = backup_dir / "manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"runtime backup manifest not found: {manifest_path}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    targets = manifest.get("targets")
    if not isinstance(targets, list) or not targets:
        raise ValueError("runtime backup manifest has no targets")
    restored: list[dict[str, str]] = []
    for entry in targets:
        if not isinstance(entry, dict):
            raise ValueError("runtime backup manifest target is invalid")
        target = Path(str(entry.get("target", "")))
        backup = Path(str(entry.get("backup", "")))
        expected_sha256 = entry.get("before_sha256")
        if not backup.is_file():
            raise FileNotFoundError(f"runtime backup file not found: {backup}")
        if not isinstance(expected_sha256, str) or _sha256(backup) != expected_sha256:
            raise ValueError(f"runtime backup hash mismatch: {backup}")
        _replace_bytes(target, backup.read_bytes())
        actual_sha256 = _sha256(target)
        if actual_sha256 != expected_sha256:
            raise RuntimeError(f"runtime restore verification failed: {target}")
        restored.append({"target": str(target.resolve()), "sha256": actual_sha256})
    return {"ok": True, "backup_dir": str(backup_dir.resolve()), "restored": restored}


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Check, apply, or restore the XPPython bridge runtime profile required by the frozen TZ baseline. "
            "This command never restarts X-Plane. Reload scripts separately after apply or restore."
        )
    )
    parser.add_argument("action", choices=("check", "apply", "restore"))
    parser.add_argument("--controller-config", type=Path, default=FROZEN_CONTROLLER_CONFIG)
    parser.add_argument("--runtime-profile", type=Path, default=RUNTIME_PROFILE)
    parser.add_argument("--repo-bridge-config", type=Path, default=REPO_BRIDGE_CONFIG)
    parser.add_argument("--xplane-root", type=Path, default=Path(r"D:\Program Files\XP"))
    parser.add_argument("--backup-dir", type=Path, help="Required for restore; optional apply output directory.")
    args = parser.parse_args()

    if args.action == "check":
        result = check_runtime(args.controller_config, args.runtime_profile, args.repo_bridge_config, args.xplane_root)
    elif args.action == "apply":
        backup_dir = args.backup_dir or ROOT / "runs" / "runtime_profiles" / f"tz_baseline_{datetime.now():%Y%m%d_%H%M%S}"
        result = apply_runtime_profile(
            args.controller_config,
            args.runtime_profile,
            args.repo_bridge_config,
            args.xplane_root,
            backup_dir,
        )
    else:
        if args.backup_dir is None:
            raise SystemExit("--backup-dir is required for restore")
        result = restore_runtime_profile(args.backup_dir)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result.get("ok"):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
