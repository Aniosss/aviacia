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

from scripts.neural_pid_shield import evaluate_runtime_safety, load_shield_config, shield_pid_corrections  # noqa: E402


DEFAULT_TARGET_CONFIG = ROOT / "config" / "neural_pid_target_v1.json"
DEFAULT_OUT_PATH = ROOT / "runs" / "g220_neural_pid_shield_audit_20260720.json"


def _read_object(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"Expected JSON object: {path}")
    return payload


def audit_shield(
    target_config: dict[str, Any], shield_config: dict[str, Any]
) -> dict[str, Any]:
    target_keys = target_config.get("target_keys")
    if not isinstance(target_keys, list) or not all(isinstance(key, str) for key in target_keys):
        raise ValueError("target config must provide string target_keys")

    hard_bounds = shield_config.get("hard_bounds")
    rate_limits = shield_config.get("rate_limits")
    absolute_sign_rules = shield_config.get("absolute_sign_consistency")
    if not isinstance(hard_bounds, dict) or not isinstance(rate_limits, dict):
        raise ValueError("shield config must provide hard_bounds and rate_limits")
    if not isinstance(absolute_sign_rules, dict):
        absolute_sign_rules = {}

    missing_hard_bounds = [key for key in target_keys if key not in hard_bounds]
    missing_rate_limits = [key for key in target_keys if key not in rate_limits]
    sign_exemptions = shield_config.get("sign_exemptions")
    if not isinstance(sign_exemptions, dict):
        sign_exemptions = {}
    missing_absolute_sign = [
        key for key in target_keys if key not in absolute_sign_rules and key not in sign_exemptions
    ]

    adversarial_prediction = {key: 1_000.0 for key in target_keys}
    previous = {key: 0.0 for key in target_keys}
    shield_result = shield_pid_corrections(
        adversarial_prediction,
        previous=previous,
        dwell_steps_since_change=0,
        config=shield_config,
    )
    ood_result = shield_pid_corrections(
        {key: 1_000.0 for key in target_keys},
        config=shield_config,
    )
    failing_runtime = evaluate_runtime_safety(
        {
            "observer_confidence": 0.0,
            "abs_tracking_error_m": 1_000.0,
            "abs_vs_tracking_error_mps": 1_000.0,
            "command_age_ms": 1_000.0,
        },
        config=shield_config,
    )
    missing_runtime = evaluate_runtime_safety(None, config=shield_config)

    checks = {
        "all_target_keys_have_hard_bounds": not missing_hard_bounds,
        "all_target_keys_have_rate_limits": not missing_rate_limits,
        "all_target_keys_have_sign_policy": not missing_absolute_sign,
        "adversarial_corrections_are_intercepted": shield_result["activation_count"] > 0,
        "dwell_blocks_early_change": "dwell_limit" in shield_result["activated_kinds"],
        "correction_ood_requires_baseline_fallback": bool(
            ood_result["fallback_to_baseline_required"]
        ),
        "runtime_failure_requires_baseline_fallback": bool(
            failing_runtime["fallback_to_baseline_required"]
        ),
        "missing_runtime_prohibits_future_live_application": not bool(
            missing_runtime["live_application_allowed"]
        ),
    }
    return {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "target_count": len(target_keys),
        "target_keys": target_keys,
        "checks": checks,
        "passed": all(checks.values()),
        "missing_hard_bounds": missing_hard_bounds,
        "missing_rate_limits": missing_rate_limits,
        "missing_sign_policies": missing_absolute_sign,
        "adversarial_shield_result": shield_result,
        "ood_shield_result": ood_result,
        "failing_runtime_result": failing_runtime,
        "missing_runtime_result": missing_runtime,
        "live_control_authorized": False,
        "notes": [
            "The audit validates a shadow-only safety contract; it does not authorize neural control.",
            "A future live adapter must refuse correction application when runtime safety is not evaluated and allowed.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Audit neural-PID shield coverage and fallback behavior.")
    parser.add_argument("--target-config", default=str(DEFAULT_TARGET_CONFIG))
    parser.add_argument("--shield-config", default=None)
    parser.add_argument("--out", default=str(DEFAULT_OUT_PATH))
    args = parser.parse_args()

    target_path = Path(args.target_config)
    shield_path = Path(args.shield_config) if args.shield_config else None
    result = audit_shield(_read_object(target_path), load_shield_config(shield_path))
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
