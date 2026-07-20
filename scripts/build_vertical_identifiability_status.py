"""Build a fail-closed admission record for vertical Neural-PID adaptation.

This is an evidence gate, not a controller or tuning tool.  It deliberately
requires explicit approvals from separately reviewed experiments so that an
oscillatory approach trace can never become a Neural-PID training label or
permission for a live A/B run by accident.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


DEFAULT_LIMIT_CYCLE_JSON = (
    ROOT / "runs" / "g034_normal_approach_vertical_stability_review_20260719.json"
)
DEFAULT_INNER_PITCH_JSON = (
    ROOT / "runs" / "g032_replicated_stationary_inner_pitch_fit_review_20260719.json"
)
DEFAULT_RESPONSE_MODEL_JSON = (
    ROOT / "runs" / "g055_reviewed_closed_loop_vertical_response_20260719.json"
)
DEFAULT_OUT_JSON = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "vertical_identifiability_status.json"
DEFAULT_OUT_MD = DEFAULT_OUT_JSON.with_suffix(".md")


def _read_optional_json(path: Path) -> tuple[dict[str, Any] | None, str | None]:
    if not path.is_file():
        return None, "missing"
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return None, f"unreadable:{type(exc).__name__}"
    if not isinstance(payload, dict):
        return None, "not_an_object"
    return payload, None


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _check(name: str, passed: bool, observed: Any, required: str) -> dict[str, Any]:
    return {"name": name, "passed": bool(passed), "severity": "blocker", "observed": observed, "required": required}


def build_vertical_identifiability_status(
    limit_cycle_json: Path = DEFAULT_LIMIT_CYCLE_JSON,
    inner_pitch_json: Path = DEFAULT_INNER_PITCH_JSON,
    response_model_json: Path = DEFAULT_RESPONSE_MODEL_JSON,
    out_json: Path = DEFAULT_OUT_JSON,
    out_md: Path = DEFAULT_OUT_MD,
) -> dict[str, Any]:
    """Require explicit vertical-model approvals before vertical live A/B.

    Historic diagnostic artifacts may provide negative evidence.  A passing
    result is only possible when future reviewed artifacts set the three
    explicit approval booleans below; inference from a fitted R2 or a single
    trace is intentionally forbidden.
    """
    limit_cycle, limit_cycle_error = _read_optional_json(limit_cycle_json)
    inner_pitch, inner_pitch_error = _read_optional_json(inner_pitch_json)
    response_model, response_model_error = _read_optional_json(response_model_json)

    trigger = limit_cycle.get("trigger") if isinstance(limit_cycle, dict) else None
    trigger_reason = trigger.get("reason") if isinstance(trigger, dict) else None
    oscillation_resolved = bool(limit_cycle and limit_cycle.get("vertical_oscillation_resolved") is True)
    replicated_stationary_fit = bool(
        inner_pitch and inner_pitch.get("replicated_stationary_model_fit_approved") is True
    )
    closed_loop_response_approved = bool(
        response_model and response_model.get("adaptive_vertical_gain_model_approved") is True
    )

    checks = [
        _check(
            "vertical_oscillation_resolved",
            oscillation_resolved,
            {
                "source": _relative(limit_cycle_json),
                "source_error": limit_cycle_error,
                "trigger_reason": trigger_reason,
                "explicit_approval": None if limit_cycle is None else limit_cycle.get("vertical_oscillation_resolved"),
            },
            "Reviewed artifact explicitly sets vertical_oscillation_resolved == true.",
        ),
        _check(
            "replicated_stationary_inner_pitch_fit",
            replicated_stationary_fit,
            {
                "source": _relative(inner_pitch_json),
                "source_error": inner_pitch_error,
                "causal_fit_allowed": None if inner_pitch is None else inner_pitch.get("causal_fit_allowed"),
                "pid_retune_allowed": None if inner_pitch is None else inner_pitch.get("pid_retune_allowed"),
                "explicit_approval": None if inner_pitch is None else inner_pitch.get("replicated_stationary_model_fit_approved"),
            },
            "A reviewed multi-replica stationary inner-pitch fit explicitly approves adaptation evidence.",
        ),
        _check(
            "closed_loop_vertical_response_model",
            closed_loop_response_approved,
            {
                "source": _relative(response_model_json),
                "source_error": response_model_error,
                "purpose": None if response_model is None else response_model.get("purpose"),
                "explicit_approval": None if response_model is None else response_model.get("adaptive_vertical_gain_model_approved"),
            },
            "A separately reviewed closed-loop response model explicitly sets adaptive_vertical_gain_model_approved == true.",
        ),
    ]
    blockers = [check for check in checks if not check["passed"]]
    ready = not blockers
    result = {
        "schema_version": 1,
        "kind": "vertical_identifiability_status",
        "created_at": datetime.now().isoformat(),
        "ready_for_adaptive_vertical_gain": ready,
        "approved_for_live_ab": ready,
        "ready_for_neural_control": False,
        "checks": checks,
        "blockers": blockers,
        "sources": {
            "limit_cycle_json": _relative(limit_cycle_json),
            "inner_pitch_json": _relative(inner_pitch_json),
            "response_model_json": _relative(response_model_json),
        },
        "notes": [
            "Fail-closed: missing, diagnostic-only, or single-trace evidence cannot authorize vertical gain adaptation.",
            "Passing this gate permits only a separately approved shadow/live A/B plan; direct neural control remains prohibited.",
        ],
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    out_md.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "# Vertical Identifiability Status",
        "",
        f"Created: {result['created_at']}",
        "",
        f"- Ready for adaptive vertical gain: `{ready}`",
        f"- Approved for live A/B: `{ready}`",
        f"- Ready for neural control: `{result['ready_for_neural_control']}`",
        "",
        "## Checks",
        "",
        "| Check | Pass | Observed | Required |",
        "| --- | ---: | --- | --- |",
    ]
    for check in checks:
        lines.append(f"| `{check['name']}` | `{check['passed']}` | `{check['observed']}` | `{check['required']}` |")
    lines.extend(["", "## Boundary", "", *[f"- {note}" for note in result["notes"]], ""])
    out_md.write_text("\n".join(lines), encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limit-cycle-json", default=str(DEFAULT_LIMIT_CYCLE_JSON))
    parser.add_argument("--inner-pitch-json", default=str(DEFAULT_INNER_PITCH_JSON))
    parser.add_argument("--response-model-json", default=str(DEFAULT_RESPONSE_MODEL_JSON))
    parser.add_argument("--out-json", default=str(DEFAULT_OUT_JSON))
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD))
    args = parser.parse_args()
    print(
        json.dumps(
            build_vertical_identifiability_status(
                limit_cycle_json=Path(args.limit_cycle_json),
                inner_pitch_json=Path(args.inner_pitch_json),
                response_model_json=Path(args.response_model_json),
                out_json=Path(args.out_json),
                out_md=Path(args.out_md),
            ),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
