"""Fail-closed gate for replicated stationary reduced-order trace reports.

This script only establishes whether independently stored, already analyzed
traces are ready for a separate offline model-fit review.  It never fits a
model, changes PID gains, emits a K label, or permits live switching.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def _load_report(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"analysis report is not a JSON object: {path}")
    return payload


def assess_reports(
    reports: list[tuple[Path, dict[str, Any]]], *, min_replicas: int = 3
) -> dict[str, Any]:
    """Assess report provenance and admission without authorizing a model fit."""

    required = max(int(min_replicas), 1)
    reasons: list[str] = []
    resolved_paths = [str(path.resolve()) for path, _ in reports]
    if len(set(resolved_paths)) != len(resolved_paths):
        reasons.append("replica_report_path_not_unique")
    if len(reports) < required:
        reasons.append("insufficient_replicas")

    replicas: list[dict[str, Any]] = []
    for path, report in reports:
        report_reasons: list[str] = []
        if report.get("kind") != "stationary_reduced_order_pitch_trace_analysis":
            report_reasons.append("unexpected_report_kind")
        if report.get("stationary_reduced_order_trace_eligible") is not True:
            report_reasons.append("trace_not_eligible")
        if report.get("causal_fit_allowed") is not False:
            report_reasons.append("single_trace_causal_gate_missing")
        if report.get("pid_retune_allowed") is not False:
            report_reasons.append("single_trace_pid_gate_missing")
        if report_reasons:
            reasons.append(f"replica_rejected:{path.name}")
        replicas.append(
            {
                "report_path": str(path),
                "eligible": not report_reasons,
                "rejection_reasons": report_reasons,
                "record_count": report.get("record_count"),
                "stage_summaries": report.get("stage_summaries"),
            }
        )

    review_ready = not reasons
    return {
        "schema_version": 1,
        "kind": "stationary_reduced_order_replica_gate",
        "replicas_required": required,
        "replicas_provided": len(reports),
        "unique_report_paths": len(set(resolved_paths)),
        "replicas": replicas,
        "offline_model_fit_review_ready": review_ready,
        "rejection_reasons": reasons,
        "causal_fit_allowed": False,
        "pid_retune_allowed": False,
        "k_label_allowed": False,
        "analysis_limit": (
            "Replica admission only permits a separate offline model-fit review. It cannot authorize "
            "a causal conclusion, PID/K change, label, baseline update, or live switch."
        ),
        "next_gate": (
            "Perform and document a separate offline reduced-order model-fit review with residual, "
            "identifiability, and holdout checks."
            if review_ready
            else "Provide the required number of distinct individually eligible trace reports."
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--min-replicas", type=int, default=3)
    args = parser.parse_args()
    reports = [(path, _load_report(path)) for path in args.reports]
    result = assess_reports(reports, min_replicas=args.min_replicas)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
