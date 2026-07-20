"""Create a provenance-preserving strict-label input from diagnostic live evidence.

Candidate screens are intentionally marked diagnostic-only.  A screen can
become label evidence only through a separately checked admission contract:
an immutable production-profile config, identical config hashes, accepted
three-replica results on every source seed, and ILS/reference agreement in
every replica.  The original ``profile_results.json`` files remain untouched.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _repo_relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        return str(path.resolve())


def _require(value: Any, message: str) -> None:
    if not value:
        raise ValueError(message)


def _strict_candidate(row: dict[str, Any], source_profile: str) -> dict[str, Any]:
    if row.get("best_profile") != source_profile:
        raise ValueError(f"selected profile is not {source_profile!r}")
    _require(row.get("best_quality_accepted") is True, "source row is not strict accepted")
    candidates = row.get("candidate_results")
    if not isinstance(candidates, list):
        raise ValueError("source row has no candidate_results")
    candidates = [item for item in candidates if isinstance(item, dict) and item.get("profile") == source_profile]
    if len(candidates) != 1:
        raise ValueError(f"source row has {len(candidates)} candidate(s) named {source_profile!r}")
    candidate = candidates[0]
    quality = candidate.get("quality") if isinstance(candidate.get("quality"), dict) else {}
    _require(quality.get("generic_accepted") is True, "candidate did not pass generic acceptance")
    _require(quality.get("strict_tz_accepted") is True, "candidate did not pass strict TZ acceptance")
    _require(quality.get("selection_accepted") is True, "candidate did not pass selection acceptance")
    summary = candidate.get("replica_summary") if isinstance(candidate.get("replica_summary"), dict) else {}
    replicas = candidate.get("replicas")
    _require(isinstance(replicas, list) and replicas, "candidate has no replicas")
    _require(int(summary.get("completed") or 0) >= 3, "candidate completed fewer than three replicas")
    _require(int(summary.get("accepted") or 0) >= 3, "candidate accepted fewer than three replicas")
    _require(int(summary.get("required_accepted") or 0) >= 3, "candidate policy does not require three replicas")
    for replica in replicas:
        if not isinstance(replica, dict):
            raise ValueError("candidate has a non-object replica")
        replica_quality = replica.get("quality") if isinstance(replica.get("quality"), dict) else {}
        _require(replica_quality.get("generic_accepted") is True, "replica did not pass generic acceptance")
        _require(replica_quality.get("strict_tz_accepted") is True, "replica did not pass strict TZ acceptance")
        _require(
            not replica_quality.get("threshold_violations"),
            "replica has terminal threshold violations",
        )
        agreement = replica.get("reference_agreement") if isinstance(replica.get("reference_agreement"), dict) else {}
        _require(agreement.get("diagnosis") == "reference_agreement_ok", "replica reference agreement failed")
    return candidate


def admit_profile_evidence(
    *,
    source_results: list[Path],
    promotion_contract: Path,
    out_path: Path,
) -> dict[str, Any]:
    """Validate diagnostic source results and write derived label-admission rows."""

    contract = _read_json(promotion_contract)
    if not isinstance(contract, dict):
        raise ValueError("promotion contract must be an object")
    selection = contract.get("selection_contract") if isinstance(contract.get("selection_contract"), dict) else {}
    _require(selection.get("requires_strict_tz") is True, "promotion contract must require strict TZ")
    _require(selection.get("requires_reference_agreement") is True, "promotion contract must require reference agreement")
    _require(selection.get("requires_three_replicas_per_seed") is True, "promotion contract must require three replicas per seed")
    _require(selection.get("requires_two_independent_seeds") is True, "promotion contract must require two seeds")

    candidate_spec = contract.get("candidate") if isinstance(contract.get("candidate"), dict) else {}
    candidate_id = str(candidate_spec.get("candidate_id") or "")
    source_profile = str(candidate_spec.get("source_profile") or "")
    source_profiles = candidate_spec.get("source_profiles")
    if not isinstance(source_profiles, dict):
        source_profiles = {}
    config_value = candidate_spec.get("config")
    expected_sha = str(candidate_spec.get("config_sha256") or "")
    _require(
        candidate_id and (source_profile or source_profiles) and isinstance(config_value, str) and expected_sha,
        "candidate contract is incomplete",
    )
    config_path = ROOT / config_value
    _require(config_path.is_file(), f"immutable config does not exist: {config_value}")
    _require(_sha256(config_path) == expected_sha, "immutable config checksum does not match promotion contract")

    admitted: list[dict[str, Any]] = []
    used_seeds: set[int] = set()
    source_evidence: list[dict[str, Any]] = []
    for source_path in source_results:
        rows = _read_json(source_path)
        if not isinstance(rows, list) or len(rows) != 1 or not isinstance(rows[0], dict):
            raise ValueError(f"source results must contain exactly one row: {source_path}")
        source_row = rows[0]
        scenario = source_row.get("scenario") if isinstance(source_row.get("scenario"), dict) else {}
        source_profile_for_row = str(source_profiles.get(str(scenario.get("name"))) or source_profile)
        _require(source_profile_for_row, "source profile is missing for source scenario")
        candidate = _strict_candidate(source_row, source_profile_for_row)
        source_config = Path(str(candidate.get("config") or ""))
        if not source_config.is_absolute():
            source_config = ROOT / source_config
        _require(source_config.is_file(), "source candidate config does not exist")
        _require(_sha256(source_config) == expected_sha, "source and immutable config checksums differ")
        seed = scenario.get("random_seed")
        if not isinstance(seed, int):
            raise ValueError("source scenario has no integer random seed")
        if seed in used_seeds:
            raise ValueError(f"duplicate source seed: {seed}")
        used_seeds.add(seed)

        row = copy.deepcopy(source_row)
        candidate_copy = next(item for item in row["candidate_results"] if item.get("profile") == source_profile_for_row)
        candidate_copy["profile"] = candidate_id
        candidate_copy["config"] = _repo_relative(config_path)
        candidate_copy["generated_from"] = _repo_relative(source_config)
        for replica in candidate_copy["replicas"]:
            replica["profile"] = candidate_id
            replica["config"] = _repo_relative(config_path)
            replica["generated_from"] = _repo_relative(source_config)
        row["best_profile"] = candidate_id
        row["best_quality_accepted"] = True
        row["usable_for_supervised_training"] = True
        row["label_quality"] = "accepted_profile_evidence_promotion"
        row["profile_manifest"] = _repo_relative(promotion_contract)
        row["evidence_admission"] = {
            "schema_version": 1,
            "source_profile_results": _repo_relative(source_path),
            "source_profile_results_sha256": _sha256(source_path),
            "source_profile": source_profile_for_row,
            "admitted_candidate_id": candidate_id,
            "immutable_config": _repo_relative(config_path),
            "immutable_config_sha256": expected_sha,
            "promotion_contract": _repo_relative(promotion_contract),
            "promotion_contract_sha256": _sha256(promotion_contract),
        }
        admitted.append(row)
        source_evidence.append({
            "source_profile_results": _repo_relative(source_path),
            "source_profile_results_sha256": _sha256(source_path),
            "scenario_name": scenario.get("name"),
            "random_seed": seed,
            "replica_count": len(candidate_copy["replicas"]),
        })

    _require(len(used_seeds) >= 2, "promotion needs at least two independent source seeds")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(admitted, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return {
        "schema_version": 1,
        "created_at": datetime.now(timezone.utc).isoformat(),
        "out": _repo_relative(out_path),
        "rows": len(admitted),
        "independent_seed_count": len(used_seeds),
        "candidate_id": candidate_id,
        "config_sha256": expected_sha,
        "source_evidence": source_evidence,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-results", type=Path, nargs="+", required=True)
    parser.add_argument("--promotion-contract", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = admit_profile_evidence(
        source_results=[path.resolve() for path in args.source_results],
        promotion_contract=args.promotion_contract.resolve(),
        out_path=args.out.resolve(),
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
