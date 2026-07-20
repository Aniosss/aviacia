"""Fail closed when an offline VS-feedback filter surface is not strictly smoother.

The command-surface replay holds the aircraft trajectory fixed, so even a clean
offline result cannot authorize a simulator change. This screen is intentionally
more conservative: a candidate must not increase command step P95 on *any*
independent trace before it could be considered for a separately reviewed live
screen.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
_SURFACE_METRICS = (
    "command_peak_to_peak_deg",
    "command_abs_p95_deg",
    "command_step_abs_p95_deg",
    "command_sign_reversals",
)


def _number(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def screen_reports(
    reports: dict[str, dict[str, Any]], *, baseline_name: str, candidate_name: str
) -> dict[str, Any]:
    """Compare independently replayed traces under a no-regression policy."""
    trace_results: dict[str, dict[str, Any]] = {}
    rejection_reasons: list[str] = []

    for trace_name, report in reports.items():
        results = report.get("results") if isinstance(report.get("results"), dict) else {}
        baseline = results.get(baseline_name) if isinstance(results.get(baseline_name), dict) else None
        candidate = results.get(candidate_name) if isinstance(results.get(candidate_name), dict) else None
        if baseline is None or candidate is None:
            trace_results[trace_name] = {"valid": False, "reason": "profile_missing"}
            rejection_reasons.append(f"{trace_name}:profile_missing")
            continue

        metrics: dict[str, dict[str, float | bool | None]] = {}
        valid = True
        for name in _SURFACE_METRICS:
            baseline_value = _number(baseline.get(name))
            candidate_value = _number(candidate.get(name))
            no_regression = (
                baseline_value is not None
                and candidate_value is not None
                and candidate_value <= baseline_value + 1e-12
            )
            if not no_regression:
                valid = False
                rejection_reasons.append(f"{trace_name}:{name}_regressed_or_missing")
            metrics[name] = {
                "baseline": baseline_value,
                "candidate": candidate_value,
                "no_regression": no_regression,
            }

        active_ticks = _number(candidate.get("approach_vs_feedback_filter_active_ticks"))
        bypass_ticks = _number(candidate.get("approach_vs_feedback_filter_oversink_bypass_ticks"))
        if active_ticks is None or active_ticks <= 0.0:
            valid = False
            rejection_reasons.append(f"{trace_name}:filter_not_exercised")
        if bypass_ticks is None or bypass_ticks <= 0.0:
            valid = False
            rejection_reasons.append(f"{trace_name}:oversink_bypass_not_exercised")
        trace_results[trace_name] = {
            "valid": valid,
            "metrics": metrics,
            "filter_active_ticks": active_ticks,
            "oversink_bypass_ticks": bypass_ticks,
        }

    offline_surface_admitted = bool(trace_results) and not rejection_reasons
    return {
        "schema_version": 1,
        "kind": "offline_vs_feedback_filter_admission_screen",
        "baseline_profile": baseline_name,
        "candidate_profile": candidate_name,
        "trace_results": trace_results,
        "offline_surface_admitted": offline_surface_admitted,
        "live_candidate_allowed": False,
        "training_label_allowed": False,
        "library_promotion_allowed": False,
        "rejection_reasons": rejection_reasons,
        "analysis_limit": (
            "A held trajectory cannot prove closed-loop aircraft response. A passing offline screen would "
            "only permit a separately reviewed strict live screen; it never changes the frozen baseline."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", nargs="+", type=Path, help="One or more replay JSON reports.")
    parser.add_argument("--baseline", default="frozen_identity")
    parser.add_argument("--candidate", required=True)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    reports = {
        f"{index:02d}_{path.parent.name or path.stem}": json.loads(path.read_text(encoding="utf-8"))
        for index, path in enumerate(args.reports, start=1)
    }
    report = screen_reports(reports, baseline_name=args.baseline, candidate_name=args.candidate)
    out_path = (ROOT / args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(out_path), "offline_surface_admitted": report["offline_surface_admitted"]}))


if __name__ == "__main__":
    main()
