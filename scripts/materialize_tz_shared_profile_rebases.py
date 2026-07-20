"""Materialize the five-group engine/stabilizer PID candidates on one baseline.

Historical measured candidates were created before the current calibrated
threshold-crossing reference.  Their adaptive gain vectors remain useful, but
their complete controller JSON files must not be reused directly.  This tool
copies only the nine allow-listed multipliers onto the current frozen baseline
and marks every result diagnostic-only until strict three-replica evidence
admits it.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.materialize_adaptive_gain_profiles import materialize_profiles
from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS, AdaptiveGainVector


DEFAULT_LIBRARY = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "candidate_library.json"
DEFAULT_OUTPUT = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "rebased_shared_profiles_v1"
PROFILE_IDS = ("engine_mild", "engine_severe", "stabilizer_all")


def _read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"JSON object expected: {path}")
    return payload


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _repo_path(path: Path) -> str:
    resolved = path.resolve()
    try:
        return resolved.relative_to(ROOT).as_posix()
    except ValueError:
        # Unit tests deliberately materialize candidates under a temporary
        # directory. Runtime manifests stay repository-relative in production.
        return str(resolved)


def materialize_shared_profile_rebases(
    library_path: Path = DEFAULT_LIBRARY,
    out_dir: Path = DEFAULT_OUTPUT,
) -> dict[str, Any]:
    """Create exactly one rebased config for each shared adaptive-PID route."""

    library_path = library_path.resolve()
    library = _read_json(library_path)
    candidates = library.get("candidates")
    if not isinstance(candidates, list):
        raise ValueError("candidate library is missing candidates")

    rows = {
        str(row.get("candidate_id")): row
        for row in candidates
        if isinstance(row, dict) and isinstance(row.get("candidate_id"), str)
    }
    missing = [profile_id for profile_id in PROFILE_IDS if profile_id not in rows]
    if missing:
        raise ValueError("candidate library is missing shared profiles: " + ", ".join(missing))

    baseline_value = rows["baseline"].get("config")
    if not isinstance(baseline_value, str):
        raise ValueError("baseline candidate is missing config")
    baseline_path = (ROOT / baseline_value).resolve()
    if not baseline_path.is_file():
        raise ValueError(f"baseline config does not exist: {baseline_path}")

    profiles: list[dict[str, Any]] = []
    for profile_id in PROFILE_IDS:
        source = rows[profile_id]
        multipliers = source.get("gain_vector")
        source_config = source.get("config")
        if not isinstance(multipliers, dict) or not isinstance(source_config, str):
            raise ValueError(f"{profile_id} is missing gain_vector or source config")
        vector = AdaptiveGainVector.from_mapping(multipliers)
        result = materialize_profiles(
            baseline_path=baseline_path,
            out_dir=out_dir / profile_id,
            seed=2026071901,
            count=1,
            center=vector,
            tunable_keys=tuple(spec.key for spec in ADAPTIVE_GAIN_SPECS),
            neighborhood_radius=0.01,
        )
        # The generic materializer defaults to a sweep-ready entry.  These
        # rebases are deliberately evidence collection only: an independent
        # profile-admission contract is the only path to a positive PID label.
        candidate_manifest_path = out_dir / profile_id / "manifest.json"
        candidate_manifest = _read_json(candidate_manifest_path)
        entries = candidate_manifest.get("profiles")
        if not isinstance(entries, list) or len(entries) != 1 or not isinstance(entries[0], dict):
            raise RuntimeError(f"materialized {profile_id} without one profile entry")
        entries[0].update(
            {
                "diagnostic_only": True,
                "requires_reference_agreement": True,
                "training_label_allowed": False,
                "routing_promotion_allowed": False,
            }
        )
        candidate_manifest["selection_contract"].update(
            {
                "diagnostic_only": True,
                "training_label_allowed": False,
                "routing_promotion_allowed": False,
                "require_three_replicas": True,
                "require_reference_agreement": True,
            }
        )
        candidate_manifest_path.write_text(
            json.dumps(candidate_manifest, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        config_value = result["candidates"][0]["config"]
        if not isinstance(config_value, str):
            raise RuntimeError(f"materialized {profile_id} without a config path")
        config_path = (ROOT / config_value).resolve()
        profiles.append(
            {
                "profile_id": profile_id,
                "controller_route_id": source.get("controller_route_id"),
                "fault_group": "engine_asymmetry" if profile_id.startswith("engine_") else "stabilizer_bias",
                "source_historical_config": source_config,
                "source_historical_config_sha256": source.get("config_sha256"),
                "config": _repo_path(config_path),
                "config_sha256": _sha256(config_path),
                "gain_vector": vector.as_dict(),
                "diagnostic_only": True,
                "training_label_allowed": False,
                "routing_promotion_allowed": False,
                "required_evidence": "three real-time strict replicas plus reference agreement",
            }
        )

    manifest = {
        "schema_version": 1,
        "kind": "tz_five_group_rebased_shared_pid_candidates",
        "purpose": (
            "Rebase historical engine/stabilizer K vectors onto the current frozen baseline. "
            "These files are diagnostic candidates only, not active profile routing."
        ),
        "candidate_library": _repo_path(library_path),
        "candidate_library_sha256": _sha256(library_path),
        "baseline_config": _repo_path(baseline_path),
        "baseline_sha256": _sha256(baseline_path),
        "allow_list": [spec.key for spec in ADAPTIVE_GAIN_SPECS],
        "selection_contract": {
            "shared_by_fault_group": True,
            "per_scenario_pid_forbidden": True,
            "diagnostic_only": True,
            "training_label_allowed": False,
            "routing_promotion_allowed": False,
            "require_strict_tz": True,
            "require_three_replicas": True,
            "require_reference_agreement": True,
        },
        "profiles": profiles,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Rebase shared engine/stabilizer K candidates onto the current frozen baseline.")
    parser.add_argument("--candidate-library", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    library_path = args.candidate_library if args.candidate_library.is_absolute() else ROOT / args.candidate_library
    out_dir = args.out_dir if args.out_dir.is_absolute() else ROOT / args.out_dir
    print(json.dumps(materialize_shared_profile_rebases(library_path, out_dir), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
