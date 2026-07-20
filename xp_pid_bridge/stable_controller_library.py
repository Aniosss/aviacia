"""Offline admission and persistence for bounded adaptive-gain candidates."""

from __future__ import annotations

import json
import math
import random
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping

from .adaptive_gain_contract import ADAPTIVE_GAIN_SPECS, AdaptiveGainVector


@dataclass(frozen=True, slots=True)
class CandidateAdmissionConfig:
    max_objective_loss: float = 25.0
    max_pitch_rate_p95: float = 0.35
    max_roll_rate_p95: float = 0.55
    max_throttle_rate_p95: float = 0.04
    max_speedbrake_rate_p95: float = 0.08
    max_saturation_ratio: float = 0.05
    min_authority_margin: float = 0.05


@dataclass(frozen=True, slots=True)
class StableCandidate:
    candidate_id: str
    gains: AdaptiveGainVector
    metrics: Mapping[str, float]
    admitted: bool
    rejection_reasons: tuple[str, ...]

    def as_dict(self) -> dict[str, Any]:
        return {
            "candidate_id": self.candidate_id,
            "gains": self.gains.as_dict(),
            "metrics": dict(self.metrics),
            "admitted": self.admitted,
            "rejection_reasons": list(self.rejection_reasons),
            "live_switching_allowed": False,
        }


def deterministic_random_candidates(*, seed: int, count: int) -> list[AdaptiveGainVector]:
    """Generate reproducible bounded candidates; never touches X-Plane."""

    if count < 1:
        raise ValueError("count must be positive")
    rng = random.Random(seed)
    result = [AdaptiveGainVector.identity()]
    for _index in range(count - 1):
        result.append(
            AdaptiveGainVector.from_mapping(
                {spec.key: rng.uniform(spec.lower, spec.upper) for spec in ADAPTIVE_GAIN_SPECS}
            )
        )
    return result


def admit_candidate(
    candidate_id: str,
    gains: AdaptiveGainVector,
    metrics: Mapping[str, float],
    *,
    config: CandidateAdmissionConfig = CandidateAdmissionConfig(),
) -> StableCandidate:
    """Fail closed on missing/non-finite, unstable, rough or saturated evidence."""

    required = {
        "objective_loss": config.max_objective_loss,
        "pitch_rate_p95": config.max_pitch_rate_p95,
        "roll_rate_p95": config.max_roll_rate_p95,
        "throttle_rate_p95": config.max_throttle_rate_p95,
        "speedbrake_rate_p95": config.max_speedbrake_rate_p95,
        "pitch_saturation_ratio": config.max_saturation_ratio,
        "roll_saturation_ratio": config.max_saturation_ratio,
        "throttle_saturation_ratio": config.max_saturation_ratio,
        "min_authority_margin": None,
    }
    normalized: dict[str, float] = {}
    reasons: list[str] = []
    for key, limit in required.items():
        value = metrics.get(key)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
            reasons.append(f"missing_or_nonfinite:{key}")
            continue
        normalized[key] = float(value)
        if limit is not None and value > limit:
            reasons.append(f"limit_exceeded:{key}")
    margin = normalized.get("min_authority_margin")
    if margin is not None and margin < config.min_authority_margin:
        reasons.append("authority_margin_low")
    return StableCandidate(candidate_id, gains, normalized, not reasons, tuple(reasons))


def write_library(path: Path, candidates: Iterable[StableCandidate], *, seed: int) -> dict[str, Any]:
    rows = [candidate.as_dict() for candidate in candidates]
    payload = {
        "schema_version": 1,
        "search_kind": "bounded_random_or_grid_candidate_admission",
        "random_seed": seed,
        "target_vector": [spec.key for spec in ADAPTIVE_GAIN_SPECS],
        "admission_config": asdict(CandidateAdmissionConfig()),
        "candidates": rows,
        "admitted_count": sum(1 for row in rows if row["admitted"]),
        "live_switching_allowed": False,
        "notes": [
            "Candidates are offline-only until G008 shield and G009 paired A/B gates pass.",
            "Metrics must come from measured/replayed episodes; synthetic success is not a flight label.",
        ],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return payload
