from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.run_strict_pid_candidate_sweep import ACTIVE_RUNTIME_JOURNAL, run_orphan_watchdog


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Restore an orphaned strict XPPython bridge transaction after its child sweep exits."
    )
    parser.add_argument("--parent-pid", type=int, required=True)
    parser.add_argument("--sweep-pid", type=int, required=True)
    parser.add_argument("--backup-dir", type=Path, required=True)
    parser.add_argument("--owner-out-dir", type=Path, required=True)
    parser.add_argument("--journal-path", type=Path, default=ACTIVE_RUNTIME_JOURNAL)
    args = parser.parse_args()
    result = run_orphan_watchdog(
        args.parent_pid,
        args.sweep_pid,
        args.backup_dir,
        args.owner_out_dir,
        args.journal_path,
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["ok"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
