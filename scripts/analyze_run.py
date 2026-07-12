from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.run_logging import analyze_run
from xp_pid_bridge.glideslope_controller import load_config
from xp_pid_bridge.phase_replay import replay_final_entry_gates
from scripts.check_xppython_collection import check_collection, check_scenario
from scripts.export_xppython_collection import _load_geometric_bias_m
from scripts.pid_tuning_diagnosis import diagnose_pid_tuning


def _telemetry_uses_xpcx_schema(telemetry_path: Path) -> bool:
    """Distinguish XPCX telemetry from the flat XPPython collection JSONL."""
    for line in telemetry_path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        return isinstance(record.get("reference"), dict)
    return False


def _xppython_report(run_dir: Path, quality: dict[str, object]) -> dict[str, object]:
    diagnosis = diagnose_pid_tuning(quality)
    report = {
        "schema_version": 1,
        "transport": "xppython_udp_collection",
        "quality": quality,
        "pid_tuning_diagnosis": diagnosis,
    }
    (run_dir / "report.md").write_text(
        "# XPPython Approach Analysis\n\n"
        f"- Accepted: `{quality.get('accepted')}`\n"
        f"- Strict TZ accepted: `{quality.get('tz_acceptance', {}).get('accepted')}`\n"
        f"- Primary PID diagnosis: `{diagnosis.get('primary')}`\n"
        f"- Severity: `{diagnosis.get('severity')}`\n",
        encoding="utf-8",
    )
    return report


def analyze_run_directory(run_dir: Path, controller_config: Path | None = None) -> dict[str, object]:
    """Analyze either an XPCX JSONL run or an XPPython collection directory."""
    telemetry_path = run_dir / "telemetry.jsonl"
    if telemetry_path.exists() and _telemetry_uses_xpcx_schema(telemetry_path):
        metrics = analyze_run(run_dir)
        if controller_config is not None:
            replay_final_entry_gates(run_dir, load_config(controller_config))
        return metrics

    if telemetry_path.exists():
        quality = check_scenario(run_dir, _load_geometric_bias_m(controller_config))
        return _xppython_report(run_dir, quality)

    reports = check_collection(run_dir, controller_config)
    if len(reports) != 1:
        raise ValueError(
            "XPPython analysis expects exactly one scenario directory; "
            f"found {len(reports)} in {run_dir}"
        )
    return _xppython_report(run_dir, reports[0])


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze an A330 approach run directory.")
    parser.add_argument("run_dir", help="Path to runs/<timestamp>_<scenario>.")
    parser.add_argument(
        "--controller-config",
        default=None,
        help="Optional controller config; when provided, append final-entry gate replay to report.md.",
    )
    args = parser.parse_args()
    run_dir = Path(args.run_dir)
    controller_config = Path(args.controller_config) if args.controller_config else None
    metrics = analyze_run_directory(run_dir, controller_config)
    print(json.dumps(metrics, ensure_ascii=False, indent=2))
    print(f"report={run_dir / 'report.md'}")


if __name__ == "__main__":
    main()
