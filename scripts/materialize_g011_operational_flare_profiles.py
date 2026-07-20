"""Freeze common G011 operational-flare configs into immutable assets.

The PID candidate remains the source family.  The shared airborne flare
envelope is materialized once for every candidate so live runs no longer rely
on a run-local generated configuration.  An optional observed K04 config is
copied byte-for-byte after semantic verification; that lets already accepted
strict evidence remain auditable without changing a single controller value.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ENVELOPE = ROOT / "config" / "pid_profiles" / "g011_operational_flare_envelope_v1" / "manifest.json"
DEFAULT_K_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_three_group_k_v1" / "manifest.json"
DEFAULT_OUT_DIR = ROOT / "config" / "pid_profiles" / "g011_operational_flare_envelope_v1" / "configs"
DEFAULT_CANDIDATE_MANIFEST = ROOT / "config" / "pid_profiles" / "g011_operational_flare_envelope_v1" / "candidate_manifest.json"


def _read(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        return str(path.resolve())


def _semantic_overlay(profile: dict[str, Any]) -> dict[str, Any]:
    base_value = profile.get("base_config")
    overrides = profile.get("overrides")
    if not isinstance(base_value, str) or not isinstance(overrides, dict):
        raise ValueError("each flare profile needs base_config and overrides")
    base = _read(ROOT / base_value)
    if not isinstance(base, dict):
        raise ValueError(f"base config is not an object: {base_value}")
    result = dict(base)
    for key, value in overrides.items():
        if "." in key:
            raise ValueError(f"nested flare override is not supported: {key}")
        result[key] = value
    return result


def materialize(
    *,
    envelope_path: Path,
    k_manifest_path: Path,
    out_dir: Path,
    candidate_manifest_path: Path,
    observed_k04: Path | None = None,
) -> dict[str, Any]:
    envelope = _read(envelope_path)
    k_manifest = _read(k_manifest_path)
    profiles = envelope.get("profiles")
    candidates = k_manifest.get("candidates")
    if not isinstance(profiles, list) or not isinstance(candidates, list):
        raise ValueError("envelope and K manifest must define profile lists")
    candidate_by_id = {str(item.get("candidate_id")): item for item in candidates if isinstance(item, dict)}
    out_dir.mkdir(parents=True, exist_ok=True)

    observed_bytes: bytes | None = None
    observed_payload: dict[str, Any] | None = None
    if observed_k04 is not None:
        observed_bytes = observed_k04.read_bytes()
        observed_payload = json.loads(observed_bytes.decode("utf-8"))
        if not isinstance(observed_payload, dict):
            raise ValueError("observed K04 config is not an object")

    materialized: list[dict[str, Any]] = []
    for profile in profiles:
        if not isinstance(profile, dict):
            raise ValueError("envelope profile must be an object")
        name = str(profile.get("name") or "")
        candidate = candidate_by_id.get(name)
        if not name or candidate is None:
            raise ValueError(f"flare profile is not a bounded PID candidate: {name}")
        payload = _semantic_overlay(profile)
        target = out_dir / f"{name}.json"
        if name == "bounded_k_04" and observed_payload is not None:
            if observed_payload != payload:
                raise ValueError("observed K04 config does not exactly match the shared flare envelope")
            target.write_bytes(observed_bytes or b"")
        else:
            target.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        materialized.append({
            "candidate_id": name,
            "gain_vector": candidate.get("gain_vector"),
            "config": _relative(target),
            "config_sha256": _sha256(target),
            "source_config": candidate.get("config"),
            "source_config_sha256": candidate.get("config_sha256"),
            "requires_reference_agreement": True,
            "live_switching_allowed": False,
        })

    payload = {
        "schema_version": 1,
        "purpose": "Immutable bounded PID candidates with one common G011 operational flare envelope.",
        "source_pid_manifest": _relative(k_manifest_path),
        "source_pid_manifest_sha256": _sha256(k_manifest_path),
        "flare_envelope_manifest": _relative(envelope_path),
        "flare_envelope_manifest_sha256": _sha256(envelope_path),
        "selection_contract": {
            "require_strict_tz": True,
            "requires_reference_agreement": True,
            "common_flare_envelope_required": True,
            "per_scenario_pid_forbidden": True,
            "live_switching_allowed": False,
        },
        "candidates": materialized,
    }
    candidate_manifest_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--envelope", type=Path, default=DEFAULT_ENVELOPE)
    parser.add_argument("--k-manifest", type=Path, default=DEFAULT_K_MANIFEST)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--candidate-manifest", type=Path, default=DEFAULT_CANDIDATE_MANIFEST)
    parser.add_argument("--observed-k04", type=Path)
    args = parser.parse_args()
    print(json.dumps(materialize(
        envelope_path=args.envelope.resolve(),
        k_manifest_path=args.k_manifest.resolve(),
        out_dir=args.out_dir.resolve(),
        candidate_manifest_path=args.candidate_manifest.resolve(),
        observed_k04=args.observed_k04.resolve() if args.observed_k04 else None,
    ), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
