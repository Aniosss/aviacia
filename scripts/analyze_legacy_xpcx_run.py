from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.contracts import json_safe


def _float(value: Any) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return math.nan
    return result


def _rms(values: list[float]) -> float:
    finite = [value for value in values if math.isfinite(value)]
    if not finite:
        return math.nan
    return math.sqrt(sum(value * value for value in finite) / len(finite))


def analyze(run_dir: str | Path) -> dict[str, Any]:
    run_dir = Path(run_dir)
    records = []
    for line in (run_dir / "telemetry.jsonl").read_text(encoding="utf-8").splitlines():
        if line.strip():
            records.append(json.loads(line))

    phases = Counter(record.get("reference", {}).get("phase", "") for record in records)
    loc_false = 0
    gs_false = 0
    alt_errors = []
    hdef = []
    vdef = []
    lateral = []
    speed_errors = []
    stall_warnings = 0
    overspeed_warnings = 0
    command_saturation = 0
    first_approach = None
    last_diag = {}
    for index, record in enumerate(records):
        state = record.get("state", {})
        command = record.get("command", {})
        diag = record.get("pid", {}).get("diagnostics", {})
        if diag.get("localizer_captured") is False:
            loc_false += 1
        if diag.get("glideslope_ready") is False:
            gs_false += 1
        if first_approach is None and record.get("reference", {}).get("phase") == "APPROACH":
            first_approach = {
                "index": index,
                "distance_to_threshold_m": state.get("distance_to_threshold_m"),
                "hdef": state.get("localizer_deviation_dots"),
                "vdef": state.get("glideslope_deviation_dots"),
                "heading_error_deg": state.get("heading_error_deg"),
            }
        alt_errors.append(_float(diag.get("altitude_error_m")))
        hdef.append(_float(state.get("localizer_deviation_dots")))
        vdef.append(_float(state.get("glideslope_deviation_dots")))
        lateral.append(_float(state.get("lateral_deviation_m")))
        speed_errors.append(_float(diag.get("speed_error_mps")))
        if state.get("stall_warning"):
            stall_warnings += 1
        if state.get("overspeed_warning"):
            overspeed_warnings += 1
        if (
            abs(_float(command.get("pitch_cmd_deg"))) >= 8.9
            or abs(_float(command.get("roll_cmd_deg"))) >= 11.9
            or _float(command.get("speedbrake_ratio")) >= 0.64
        ):
            command_saturation += 1
        last_diag = diag

    result = {
        "records": len(records),
        "phases": dict(phases),
        "localizer_not_captured_ratio": loc_false / len(records) if records else math.nan,
        "glideslope_not_ready_ratio": gs_false / len(records) if records else math.nan,
        "altitude_error_min_m": min([v for v in alt_errors if math.isfinite(v)] or [math.nan]),
        "altitude_error_max_m": max([v for v in alt_errors if math.isfinite(v)] or [math.nan]),
        "hdef_rms_dots": _rms(hdef),
        "vdef_rms_dots": _rms(vdef),
        "lateral_rms_m": _rms(lateral),
        "speed_error_rms_mps": _rms(speed_errors),
        "stall_warning_count": stall_warnings,
        "overspeed_warning_count": overspeed_warnings,
        "command_saturation_ratio": command_saturation / len(records) if records else math.nan,
        "first_approach": first_approach,
        "last_gate_state": {
            "localizer_captured": last_diag.get("localizer_captured"),
            "glideslope_ready": last_diag.get("glideslope_ready"),
            "altitude_error_m": last_diag.get("altitude_error_m"),
            "target_heading_error_deg": last_diag.get("target_heading_error_deg"),
            "speed_error_mps": last_diag.get("speed_error_mps"),
        },
    }
    (run_dir / "legacy_xpcx_metrics.json").write_text(
        json.dumps(json_safe(result), ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze phase gates in a legacy-XPCX PID run.")
    parser.add_argument("run_dir")
    args = parser.parse_args()
    result = analyze(args.run_dir)
    print(json.dumps(json_safe(result), ensure_ascii=False, indent=2))
    print(f"metrics={Path(args.run_dir) / 'legacy_xpcx_metrics.json'}")


if __name__ == "__main__":
    main()
