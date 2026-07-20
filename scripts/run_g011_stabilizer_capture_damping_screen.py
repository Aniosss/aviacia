"""Run the G011 shared stabilizer vertical-capture PID screen.

The screen deliberately evaluates one common candidate on every training case.
It is diagnostic-only: its selector cannot return per-scenario PID settings.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.select_shared_pid_profile import select_shared_profile


DEFAULT_SUITE = ROOT / "config" / "scenario_sets" / "g011_stabilizer_capture_damping_train_v2" / "suite.json"
DEFAULT_PROFILES = ROOT / "config" / "pid_profiles" / "g011_stabilizer_shared_capture_damping_screen_v2.json"
DEFAULT_CONTROLLER_CONFIG = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "bounded_k_04.json"


def _hidden_console_creationflags() -> int:
    return getattr(subprocess, "CREATE_NO_WINDOW", 0) if os.name == "nt" else 0


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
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


def _required_scenarios(suite: Path) -> list[str]:
    rows = json.loads(suite.read_text(encoding="utf-8"))
    if not isinstance(rows, list):
        raise ValueError("training suite must contain a JSON list")
    names = [str(row.get("name")) for row in rows if isinstance(row, dict) and row.get("name")]
    if len(names) != 3:
        raise ValueError("the G011 shared stabilizer screen requires exactly three training scenarios")
    return names


def build_command(
    *,
    suite: Path,
    profiles: Path,
    controller_config: Path,
    out_dir: Path,
    replicates: int,
    screening_replicates: int,
    max_seconds: int,
    dry_run: bool,
    only_profile: str | None = None,
) -> list[str]:
    command = [
        _background_python_executable(), "-B", str(ROOT / "scripts" / "run_strict_pid_candidate_sweep.py"),
        "--out-dir", str(out_dir),
        "--controller-config", str(controller_config),
    ]
    if dry_run:
        command.append("--dry-run")
    command.extend([
        "--",
        "--scenarios", str(suite),
        "--profiles", str(profiles),
        "--limit", "0",  # 0 means every row; the generic runner otherwise defaults to one.
        "--replicates", str(replicates),
        "--screening-replicates", str(screening_replicates),
        "--min-accepted-replicas", str(replicates),
        "--require-strict-tz",
        "--defer-fault-profile-until-post-spawn",
        "--disable-large-offset-profile-routing",
        "--max-seconds", str(max_seconds),
        "--development-sim-speed", "1",
        "--selection-policy", "accepted_then_objective",
    ])
    if only_profile:
        command.extend(["--only-profile", only_profile])
    return command


def _run_stage(command: list[str]) -> int:
    return subprocess.run(
        command,
        cwd=ROOT,
        check=False,
        creationflags=_hidden_console_creationflags(),
        startupinfo=_hidden_console_startupinfo(),
    ).returncode


def _load_selection(out_dir: Path, required_scenarios: list[str]) -> dict[str, object]:
    profile_results = out_dir / "sweep" / "profile_results.json"
    if not profile_results.exists():
        raise SystemExit(f"strict sweep did not produce {profile_results}")
    return select_shared_profile(
        json.loads(profile_results.read_text(encoding="utf-8")),
        required_scenarios=required_scenarios,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, default=DEFAULT_SUITE)
    parser.add_argument("--profiles", type=Path, default=DEFAULT_PROFILES)
    parser.add_argument("--controller-config", type=Path, default=DEFAULT_CONTROLLER_CONFIG)
    parser.add_argument("--replicates", type=int, default=3)
    parser.add_argument("--screening-replicates", type=int, default=1)
    parser.add_argument("--max-seconds", type=int, default=300)
    parser.add_argument("--out-dir", type=Path)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    required_scenarios = _required_scenarios(args.suite)
    out_dir = args.out_dir or ROOT / "runs" / f"g011_stabilizer_capture_damping_{datetime.now():%Y%m%d_%H%M%S}"
    # Stage 1 is deliberately one replica per profile and condition. Select a
    # common profile before spending the remaining flights on validation.
    screening_dir = out_dir / "screening"
    screening_command = build_command(
        suite=args.suite,
        profiles=args.profiles,
        controller_config=args.controller_config,
        out_dir=screening_dir,
        replicates=max(args.screening_replicates, 1),
        screening_replicates=max(args.screening_replicates, 1),
        max_seconds=max(args.max_seconds, 1),
        dry_run=args.dry_run,
    )
    print(json.dumps({"stage": "screening", "training_scenarios": required_scenarios, "command": screening_command}, ensure_ascii=False))
    if _run_stage(screening_command):
        raise SystemExit(1)

    selection = _load_selection(screening_dir, required_scenarios)
    selection_path = out_dir / "shared_profile_selection.json"
    selection_path.write_text(json.dumps(selection, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    winner = selection["shared_winner"]
    if not isinstance(winner, str) or not winner:
        print(json.dumps({"selection": str(selection_path), "shared_winner": None, "validation_started": False}, ensure_ascii=False))
        return

    # Stage 2 repeats only the already shared winner, three times per case by
    # default. It cannot produce a scenario-specific PID selection.
    validation_dir = out_dir / "validation"
    validation_command = build_command(
        suite=args.suite,
        profiles=args.profiles,
        controller_config=args.controller_config,
        out_dir=validation_dir,
        replicates=max(args.replicates, 1),
        screening_replicates=max(args.replicates, 1),
        max_seconds=max(args.max_seconds, 1),
        dry_run=args.dry_run,
        only_profile=winner,
    )
    print(json.dumps({"stage": "validation", "shared_winner": winner, "command": validation_command}, ensure_ascii=False))
    if _run_stage(validation_command):
        raise SystemExit(1)

    validation_selection = _load_selection(validation_dir, required_scenarios)
    receipt = {
        "schema_version": 1,
        "selection_scope": "shared_fault_group_staged_screen_then_validation",
        "screening": selection,
        "validation": validation_selection,
        "shared_winner": winner,
        "validation_started": True,
        "validation_profile_matches_screening": validation_selection.get("shared_winner") == winner,
        "promotion_allowed": False,
        "training_label_allowed": False,
    }
    selection_path.write_text(json.dumps(receipt, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"selection": str(selection_path), "shared_winner": winner, "validation_started": True}, ensure_ascii=False))


if __name__ == "__main__":
    main()
