"""Materialize bounded adaptive-gain candidates as sweep-ready PID profiles.

The live sweep runner consumes normal controller JSON files.  This tool keeps
that runtime boundary intact: it derives those files from one frozen baseline,
records the complete nine-value multiplier vector K next to each candidate,
and never writes to the X-Plane plugin directories.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import random
import sys
from pathlib import Path
from typing import Any, Iterable


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS, AdaptiveGainVector
from xp_pid_bridge.stable_controller_library import deterministic_random_candidates


DEFAULT_BASELINE = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"


def _read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"controller config must be a JSON object: {path}")
    return payload


def _set_path(payload: dict[str, Any], dotted_path: str, value: float) -> None:
    cursor: dict[str, Any] = payload
    pieces = dotted_path.split(".")
    for piece in pieces[:-1]:
        child = cursor.get(piece)
        if not isinstance(child, dict):
            raise ValueError(f"baseline is missing object path: {dotted_path}")
        cursor = child
    leaf = pieces[-1]
    baseline_value = cursor.get(leaf)
    if isinstance(baseline_value, bool) or not isinstance(baseline_value, (int, float)):
        raise ValueError(f"baseline is missing numeric gain path: {dotted_path}")
    cursor[leaf] = float(baseline_value) * value


def json_config_path(controller_field: str) -> str:
    """Translate the dataclass field namespace to the frozen JSON namespace."""

    return f"pid.{controller_field}" if controller_field.startswith("speed.") else controller_field


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _display_path(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path.resolve())


def _load_center_gain_vector(manifest_path: Path, candidate_id: str) -> AdaptiveGainVector:
    """Read one complete K vector from a prior measured-screen manifest."""

    manifest = _read_json(manifest_path.resolve())
    candidates = manifest.get("candidates")
    if not isinstance(candidates, list):
        raise ValueError(f"candidate manifest is missing candidates: {manifest_path}")
    for candidate in candidates:
        if isinstance(candidate, dict) and candidate.get("candidate_id") == candidate_id:
            vector = candidate.get("gain_vector")
            if not isinstance(vector, dict):
                raise ValueError(f"candidate {candidate_id!r} is missing gain_vector")
            return AdaptiveGainVector.from_mapping(vector)
    raise ValueError(f"candidate {candidate_id!r} was not found in {manifest_path}")


def _neighborhood_candidates(
    *,
    center: AdaptiveGainVector,
    seed: int,
    count: int,
    tunable_keys: Iterable[str],
    radius: float,
) -> list[AdaptiveGainVector]:
    """Return a bounded, deterministic local screen around a measured K point."""

    if not 0.0 < radius <= 1.0:
        raise ValueError("radius must be in (0, 1]")
    keys = tuple(tunable_keys)
    allowed = {spec.key for spec in ADAPTIVE_GAIN_SPECS}
    unknown = sorted(set(keys) - allowed)
    if unknown:
        raise ValueError("unknown tunable adaptive gain keys: " + ", ".join(unknown))
    if not keys:
        raise ValueError("at least one tunable adaptive gain key is required")
    if count < 1:
        raise ValueError("count must be at least one")

    specs = {spec.key: spec for spec in ADAPTIVE_GAIN_SPECS}
    rng = random.Random(seed)
    vectors = [center]
    for _index in range(count - 1):
        values = center.as_dict()
        for key in keys:
            spec = specs[key]
            half_span = (spec.upper - spec.lower) * radius
            values[key] = min(spec.upper, max(spec.lower, values[key] + rng.uniform(-half_span, half_span)))
        vectors.append(AdaptiveGainVector.from_mapping(values))
    return vectors


def materialize_profiles(
    *,
    baseline_path: Path,
    out_dir: Path,
    seed: int,
    count: int,
    center: AdaptiveGainVector | None = None,
    tunable_keys: Iterable[str] | None = None,
    neighborhood_radius: float | None = None,
) -> dict[str, Any]:
    """Write identity + bounded random K candidates and a sweep manifest."""

    if count < 1:
        raise ValueError("count must be at least one")
    baseline_path = baseline_path.resolve()
    baseline = _read_json(baseline_path)
    if center is None:
        candidates = deterministic_random_candidates(seed=seed, count=count)
        search_kind = "global_bounded_random"
        frozen_name = "frozen_identity"
        effective_tunable_keys = [spec.key for spec in ADAPTIVE_GAIN_SPECS]
        effective_radius = None
    else:
        candidates = _neighborhood_candidates(
            center=center,
            seed=seed,
            count=count,
            tunable_keys=tuple(tunable_keys or ()),
            radius=float(neighborhood_radius or 0.0),
        )
        search_kind = "local_bounded_neighborhood"
        frozen_name = "frozen_center"
        effective_tunable_keys = list(tunable_keys or ())
        effective_radius = float(neighborhood_radius or 0.0)
    profiles_dir = out_dir / "configs"
    profiles_dir.mkdir(parents=True, exist_ok=True)

    profiles: list[dict[str, Any]] = []
    candidate_rows: list[dict[str, Any]] = []
    for index, gains in enumerate(candidates):
        name = frozen_name if index == 0 else f"bounded_k_{index:02d}"
        config = json.loads(json.dumps(baseline))
        for spec in ADAPTIVE_GAIN_SPECS:
            _set_path(config, json_config_path(spec.controller_field), gains.multipliers[spec.key])
        config["adaptive_gain_candidate"] = {
            "candidate_id": name,
            "multipliers": gains.as_dict(),
            "baseline_sha256": _sha256(baseline_path),
            "live_switching_allowed": False,
        }
        config_path = profiles_dir / f"{name}.json"
        config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        profiles.append(
            {
                "name": name,
                "config": _display_path(config_path),
                "notes": (
                    "Frozen baseline identity K."
                    if index == 0 and center is None
                    else "Frozen measured center K."
                    if index == 0
                    else "Bounded offline candidate K; selection requires measured strict-TZ evidence."
                ),
                "adaptive_gain_vector": gains.as_dict(),
            }
        )
        candidate_rows.append(
            {
                "candidate_id": name,
                "gain_vector": gains.as_dict(),
                "config": _display_path(config_path),
                "config_sha256": _sha256(config_path),
                "live_switching_allowed": False,
            }
        )

    manifest = {
        "schema_version": 1,
        "purpose": "Measured strict-TZ candidate sweep for bounded adaptive PID K evidence.",
        "base_profile": frozen_name,
        "baseline_config": _display_path(baseline_path),
        "baseline_sha256": _sha256(baseline_path),
        "random_seed": seed,
        "target_vector": [spec.key for spec in ADAPTIVE_GAIN_SPECS],
        "search_kind": search_kind,
        "tunable_keys": effective_tunable_keys,
        "neighborhood_radius": effective_radius,
        "profiles": profiles,
        "candidates": candidate_rows,
        "selection_contract": {
            "require_strict_tz": True,
            "measured_telemetry_required": True,
            "best_gain_vector_required": True,
            "live_switching_allowed": False,
        },
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Materialize bounded adaptive K candidates for the offline PID sweep.")
    parser.add_argument("--baseline", default=str(DEFAULT_BASELINE))
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--seed", type=int, default=2026071201)
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--center-manifest", help="Prior adaptive-K manifest that supplies the measured local center.")
    parser.add_argument("--center-candidate", help="Candidate id in --center-manifest.")
    parser.add_argument("--tunable-keys", help="Comma-separated allow-listed K keys for a local neighborhood search.")
    parser.add_argument("--neighborhood-radius", type=float, help="Local perturbation radius as a fraction of each key's allowed range.")
    args = parser.parse_args()
    baseline = Path(args.baseline)
    if not baseline.is_absolute():
        baseline = ROOT / baseline
    out_dir = Path(args.out_dir)
    if not out_dir.is_absolute():
        out_dir = ROOT / out_dir
    center = None
    tunable_keys = None
    if args.center_manifest or args.center_candidate or args.tunable_keys or args.neighborhood_radius is not None:
        if not args.center_manifest or not args.center_candidate or not args.tunable_keys or args.neighborhood_radius is None:
            parser.error("local search requires --center-manifest, --center-candidate, --tunable-keys, and --neighborhood-radius")
        center_manifest = Path(args.center_manifest)
        if not center_manifest.is_absolute():
            center_manifest = ROOT / center_manifest
        center = _load_center_gain_vector(center_manifest, args.center_candidate)
        tunable_keys = tuple(key.strip() for key in args.tunable_keys.split(",") if key.strip())
    print(
        json.dumps(
            materialize_profiles(
                baseline_path=baseline,
                out_dir=out_dir,
                seed=args.seed,
                count=args.count,
                center=center,
                tunable_keys=tunable_keys,
                neighborhood_radius=args.neighborhood_radius,
            ),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
