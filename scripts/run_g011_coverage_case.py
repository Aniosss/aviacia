"""Run one frozen G011 coverage row through the strict XPPython transaction."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SUITE = ROOT / "config" / "scenario_sets" / "g011_profile_coverage_v1" / "suite.json"
DEFAULT_PROFILES = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "coverage_profile_manifest.current.json"


def _hidden_console_creationflags() -> int:
    """Suppress transient Windows consoles for the strict child process."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Prevent the manual coverage wrapper from flashing a Windows console."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Prefer pythonw for the strict child so it cannot flash a console."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable


def _profile_name(row: dict[str, Any]) -> str:
    return str(row.get("library_profile") or "baseline_frozen_identity")


def build_command(
    row: dict[str, Any],
    *,
    suite: Path,
    profiles: Path,
    index: int,
    out_dir: Path,
    replicates: int,
    screening_replicates: int,
) -> list[str]:
    config = row.get("controller_config")
    runtime_config = row.get("runtime_contract_config", config)
    if not isinstance(config, str) or not config or not isinstance(runtime_config, str) or not runtime_config:
        raise ValueError("coverage row lacks controller_config")
    profile = _profile_name(row)
    return [
        _background_python_executable(), "-B", str(ROOT / "scripts" / "run_strict_pid_candidate_sweep.py"),
        "--out-dir", str(out_dir),
        "--controller-config", runtime_config,
        "--",
        "--scenarios", str(suite),
        "--profiles", str(profiles),
        "--base-profile", profile,
        "--only-profile", profile,
        "--start", str(index), "--limit", "1",
        "--replicates", str(replicates),
        "--screening-replicates", str(screening_replicates),
        "--min-accepted-replicas", str(replicates),
        "--require-strict-tz",
        "--defer-fault-profile-until-post-spawn",
        "--disable-large-offset-profile-routing",
        "--stop-after-threshold-s", "20",
        "--min-stop-after-spawn-s", "120",
        "--selection-policy", "accepted_then_objective",
        "--development-sim-speed", "1",
    ]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, default=DEFAULT_SUITE)
    parser.add_argument("--profiles", type=Path, default=DEFAULT_PROFILES)
    parser.add_argument("--index", type=int, required=True)
    parser.add_argument("--replicates", type=int, default=1)
    parser.add_argument("--screening-replicates", type=int, default=1)
    parser.add_argument("--out-dir", type=Path)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    rows = json.loads(args.suite.read_text(encoding="utf-8"))
    if not isinstance(rows, list) or not 0 <= args.index < len(rows):
        raise SystemExit(f"--index must select a coverage row from 0 to {len(rows) - 1 if isinstance(rows, list) else -1}")
    row = rows[args.index]
    if not isinstance(row, dict) or row.get("dataset_role") not in {"frozen_library_validation", "shield_validation"}:
        raise SystemExit("selected scenario is not a coverage-only row")
    out_dir = args.out_dir or ROOT / "runs" / f"g011_coverage_{row['name']}_{datetime.now():%Y%m%d_%H%M%S}"
    command = build_command(
        row,
        suite=args.suite,
        profiles=args.profiles,
        index=args.index,
        out_dir=out_dir,
        replicates=max(args.replicates, 1),
        screening_replicates=max(args.screening_replicates, 1),
    )
    print(json.dumps({"scenario": row["name"], "dataset_role": row["dataset_role"], "profile": _profile_name(row), "command": command}, ensure_ascii=False))
    if not args.dry_run:
        raise SystemExit(
            subprocess.run(
                command,
                cwd=ROOT,
                check=False,
                creationflags=_hidden_console_creationflags(),
                startupinfo=_hidden_console_startupinfo(),
            ).returncode
        )


if __name__ == "__main__":
    main()
