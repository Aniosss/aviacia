from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.run_xpcx_approach import run_episode


def main() -> None:
    parser = argparse.ArgumentParser(description="Run a staged suite of A330 single-fault scenarios.")
    parser.add_argument("--suite", default=str(ROOT / "config" / "fault_scenarios" / "uuee06c_a330_single_fault_suite.json"))
    parser.add_argument("--controller-config", default=str(ROOT / "baselines" / "a330_uuee06c_v1" / "controller_config.json"))
    parser.add_argument("--runs-dir", default=str(ROOT / "runs"))
    parser.add_argument("--stage", default="smoke", choices=["smoke", "diagnostic", "stress", "all"])
    parser.add_argument("--max-seconds", type=float, default=330.0)
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--print-rate-hz", type=float, default=0.2)
    parser.add_argument("--limit", type=int, default=0, help="Optional maximum number of selected scenarios to run.")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    suite_path = Path(args.suite)
    payload = json.loads(suite_path.read_text(encoding="utf-8"))
    scenarios = payload.get("scenarios", [])
    selected = [
        item for item in scenarios if args.stage == "all" or item.get("stage") == args.stage
    ]
    if args.limit > 0:
        selected = selected[: args.limit]

    if not selected:
        raise SystemExit(f"No scenarios selected from {suite_path} for stage={args.stage}")

    for item in selected:
        scenario_path = ROOT / item["scenario"]
        print(f"scenario={item['name']} stage={item.get('stage')} path={scenario_path}")
        print(f"description={item.get('description')}")
        if args.dry_run:
            continue
        run_episode(
            str(scenario_path),
            args.controller_config,
            args.runs_dir,
            args.rate_hz,
            args.print_rate_hz,
            args.max_seconds,
            True,
        )


if __name__ == "__main__":
    main()
