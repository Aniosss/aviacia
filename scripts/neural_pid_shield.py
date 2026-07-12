from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SHIELD_CONFIG = ROOT / "config" / "neural_pid_shield_v1.json"


@dataclass(frozen=True, slots=True)
class ShieldEvent:
    kind: str
    key: str
    original: float
    shielded: float
    penalty: float
    message: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "key": self.key,
            "original": self.original,
            "shielded": self.shielded,
            "penalty": self.penalty,
            "message": self.message,
        }


def _finite_float(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"shield config must be a JSON object: {path}")
    return payload


def _clamp(value: float, low: float, high: float) -> float:
    return min(max(value, low), high)


def _bound_for(key: str, config: dict[str, Any]) -> tuple[float, float] | None:
    bounds = config.get("hard_bounds")
    if not isinstance(bounds, dict):
        return None
    item = bounds.get(key)
    if not isinstance(item, dict):
        return None
    low = _finite_float(item.get("min"))
    high = _finite_float(item.get("max"))
    if low is None or high is None:
        return None
    if low > high:
        raise ValueError(f"bad shield hard bound for {key}: min > max")
    return low, high


def _rate_limit_for(key: str, config: dict[str, Any]) -> float | None:
    limits = config.get("rate_limits")
    if not isinstance(limits, dict):
        return None
    item = limits.get(key)
    if isinstance(item, dict):
        value = _finite_float(item.get("max_step"))
    else:
        value = _finite_float(item)
    if value is None:
        return None
    return abs(value)


def _sign_rule_for(key: str, config: dict[str, Any]) -> str | None:
    rules = config.get("sign_consistency")
    if not isinstance(rules, dict):
        return None
    item = rules.get(key)
    return str(item) if item is not None else None


def _ood_threshold(config: dict[str, Any]) -> float | None:
    ood = config.get("ood")
    if not isinstance(ood, dict) or not bool(ood.get("enabled", False)):
        return None
    value = _finite_float(ood.get("max_normalized_l2"))
    return value if value is not None and value > 0.0 else None


def _normalized_l2(values: dict[str, float], config: dict[str, Any]) -> float:
    terms: list[float] = []
    for key, value in values.items():
        bound = _bound_for(key, config)
        if bound is None:
            continue
        low, high = bound
        scale = max(abs(low), abs(high), 1e-9)
        terms.append((value / scale) ** 2)
    if not terms:
        return 0.0
    return math.sqrt(sum(terms))


def shield_pid_corrections(
    predicted: dict[str, Any],
    *,
    previous: dict[str, Any] | None = None,
    config: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Apply deterministic guardrails to neural PID correction suggestions.

    The shield is intentionally independent from live control. It only transforms
    a suggested correction vector and reports exactly which guardrails fired.
    """

    cfg = config if config is not None else _read_json(DEFAULT_SHIELD_CONFIG)
    previous = previous or {}
    shielded: dict[str, float] = {}
    events: list[ShieldEvent] = []
    penalties = {
        "non_finite": float(cfg.get("penalty_non_finite", 5.0)),
        "hard_bound": float(cfg.get("penalty_hard_bound", 1.0)),
        "rate_limit": float(cfg.get("penalty_rate_limit", 0.5)),
        "sign_consistency": float(cfg.get("penalty_sign_consistency", 2.0)),
        "ood": float(cfg.get("penalty_ood", 3.0)),
    }

    for key in sorted(predicted):
        original = _finite_float(predicted.get(key))
        if original is None:
            original = 0.0
            events.append(
                ShieldEvent(
                    kind="non_finite",
                    key=key,
                    original=0.0,
                    shielded=0.0,
                    penalty=penalties["non_finite"],
                    message="non-finite prediction replaced with zero correction",
                )
            )
        value = original

        sign_rule = _sign_rule_for(key, cfg)
        if sign_rule == "non_negative" and value < 0.0:
            before = value
            value = 0.0
            events.append(
                ShieldEvent(
                    kind="sign_consistency",
                    key=key,
                    original=before,
                    shielded=value,
                    penalty=penalties["sign_consistency"],
                    message="negative correction blocked by non-negative sign rule",
                )
            )
        elif sign_rule == "non_positive" and value > 0.0:
            before = value
            value = 0.0
            events.append(
                ShieldEvent(
                    kind="sign_consistency",
                    key=key,
                    original=before,
                    shielded=value,
                    penalty=penalties["sign_consistency"],
                    message="positive correction blocked by non-positive sign rule",
                )
            )

        bound = _bound_for(key, cfg)
        if bound is not None:
            low, high = bound
            bounded = _clamp(value, low, high)
            if bounded != value:
                events.append(
                    ShieldEvent(
                        kind="hard_bound",
                        key=key,
                        original=value,
                        shielded=bounded,
                        penalty=penalties["hard_bound"],
                        message=f"prediction clipped to [{low}, {high}]",
                    )
                )
                value = bounded

        rate_limit = _rate_limit_for(key, cfg)
        previous_value = _finite_float(previous.get(key))
        if rate_limit is not None and previous_value is not None:
            low = previous_value - rate_limit
            high = previous_value + rate_limit
            limited = _clamp(value, low, high)
            if limited != value:
                events.append(
                    ShieldEvent(
                        kind="rate_limit",
                        key=key,
                        original=value,
                        shielded=limited,
                        penalty=penalties["rate_limit"],
                        message=f"prediction step clipped to previous +/- {rate_limit}",
                    )
                )
                value = limited

        shielded[key] = value

    ood_threshold = _ood_threshold(cfg)
    ood_score = _normalized_l2(shielded, cfg)
    ood_blocked = False
    if ood_threshold is not None and ood_score > ood_threshold:
        ood_blocked = True
        events.append(
            ShieldEvent(
                kind="ood",
                key="*",
                original=ood_score,
                shielded=ood_threshold,
                penalty=penalties["ood"],
                message="normalized correction vector exceeds OOD threshold; caller must fallback to baseline",
            )
        )

    return {
        "schema_version": 1,
        "shield_config": str(cfg.get("name") or "inline"),
        "predicted_pid_corrections": {key: _finite_float(value) for key, value in predicted.items()},
        "shielded_pid_corrections": shielded,
        "events": [event.to_dict() for event in events],
        "activation_count": len(events),
        "activated_kinds": sorted({event.kind for event in events}),
        "penalty": float(sum(event.penalty for event in events)),
        "ood_score": ood_score,
        "ood_blocked": ood_blocked,
        "fallback_to_baseline_required": ood_blocked,
    }


def load_shield_config(path: str | Path | None = None) -> dict[str, Any]:
    return _read_json(Path(path) if path is not None else DEFAULT_SHIELD_CONFIG)
