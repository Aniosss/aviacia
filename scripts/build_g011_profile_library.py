"""Build the compact, evidence-gated frozen PID library for G011.

Optimization labels are evidence, not permission to leave a separate PID per
scenario.  A candidate can enter the library only after two independent strict
labels select byte-identical, immutable controller configuration.  A profile
which covers both mild and severe labels stays one ``all`` profile.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import statistics
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LABELS = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "measured_labels.jsonl"
DEFAULT_BASELINE = ROOT / "config" / "pid_profiles" / "g006_bounded_k_v1" / "configs" / "frozen_identity.json"
DEFAULT_PROMOTIONS = ROOT / "config" / "pid_profiles" / "g011_library_v1" / "promotion_manifest.json"
FAULTS = ("stabilizer_bias", "engine_asymmetry")
BANDS = ("mild", "severe")


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _repo_path(value: str | Path) -> Path:
    path = Path(value)
    return path if path.is_absolute() else ROOT / path


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        return str(path.resolve())


def _band(label: dict[str, Any]) -> str:
    severity = str((label.get("conditions") or {}).get("fault_severity_level") or "unknown")
    return "mild" if severity == "low" else "severe" if severity in {"medium", "high"} else "unknown"


def _raw_severity(label: dict[str, Any]) -> str:
    return str((label.get("conditions") or {}).get("fault_severity_level") or "unknown")


def _strict_ok(label: dict[str, Any]) -> bool:
    quality = ((label.get("acceptance") or {}).get("quality") or {})
    replicas = quality.get("replica_summary") or {}
    return bool(
        (label.get("acceptance") or {}).get("strict_tz_accepted")
        and quality.get("strict_tz_accepted") is True
        and int(replicas.get("accepted") or 0) >= 3
        and int(replicas.get("completed") or 0) >= 3
    )


def _source_digest(label: dict[str, Any]) -> str:
    explicit = str(label.get("source_config_sha256") or "").strip().lower()
    if explicit:
        return explicit
    config = str(label.get("controller_config") or "").strip()
    path = _repo_path(config)
    return _sha256(path) if config and path.is_file() else f"missing:{config}"


def load_promotions(path: Path) -> dict[str, dict[str, str]]:
    """Load immutable source-hash to library-config mappings fail-closed."""
    raw = json.loads(path.read_text(encoding="utf-8"))
    promotions: dict[str, dict[str, str]] = {}
    for item in raw.get("promotions", []):
        source_hash = str(item["source_config_sha256"]).lower()
        config = str(item["config"])
        config_path = _repo_path(config)
        if not config_path.is_file() or not config_path.resolve().is_relative_to((ROOT / "config").resolve()):
            raise ValueError(f"promotion config must be an immutable config/ asset: {config}")
        actual_hash = _sha256(config_path)
        expected_hash = str(item["config_sha256"]).lower()
        if actual_hash != expected_hash or actual_hash != source_hash:
            raise ValueError(f"promotion hash mismatch for {config}")
        runtime_config = str(item.get("runtime_contract_config") or config)
        runtime_path = _repo_path(runtime_config)
        if not runtime_path.is_file() or not runtime_path.resolve().is_relative_to(ROOT.resolve()):
            raise ValueError(f"runtime contract config must be a repository asset: {runtime_config}")
        expected_runtime_hash = str(item.get("runtime_contract_config_sha256") or _sha256(runtime_path)).lower()
        actual_runtime_hash = _sha256(runtime_path)
        if actual_runtime_hash != expected_runtime_hash:
            raise ValueError(f"runtime contract hash mismatch for {runtime_config}")
        promotions[source_hash] = {
            "config": _relative(config_path),
            "config_sha256": actual_hash,
            "runtime_contract_config": _relative(runtime_path),
            "runtime_contract_config_sha256": actual_runtime_hash,
        }
    return promotions


def _backlog(fault: str, band: str, rows: list[dict[str, Any]], min_labels: int) -> dict[str, Any]:
    if not rows:
        return {"fault_group": fault, "severity_band": band, "reason": "no_strict_labels"}
    counts = Counter(_source_digest(row) for row in rows)
    best_source, best_count = max(counts.items(), key=lambda item: (item[1], item[0]))
    return {
        "fault_group": fault,
        "severity_band": band,
        "reason": "insufficient_independent_labels",
        "source_config_sha256": best_source,
        "independent_seed_count": len({int(row["random_seed"]) for row in rows if _source_digest(row) == best_source}),
        "required_seed_count": min_labels,
    }


def _number_at(payload: dict[str, Any], *path: str) -> float | None:
    value: Any = payload
    for key in path:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return None


def _metric_summary(rows: list[dict[str, Any]]) -> dict[str, Any]:
    fields = {
        "objective_loss": ("metrics", "objective", "total_loss"),
        "threshold_xte_m": ("metrics", "objective", "threshold", "lateral_deviation_m"),
        "threshold_gs_dots": ("metrics", "objective", "threshold", "glideslope_dots"),
        "threshold_heading_deg": ("metrics", "objective", "threshold", "heading_error_deg"),
        "threshold_vs_mps": ("metrics", "objective", "threshold", "vertical_speed_mps"),
    }
    summary: dict[str, Any] = {"label_count": len(rows)}
    for name, path in fields.items():
        values = [abs(value) if name != "objective_loss" else value for row in rows if (value := _number_at(row, *path)) is not None]
        if values:
            summary[name] = {"median": statistics.median(values), "worst": max(values)}
    return summary


def build_library(
    labels: list[dict[str, Any]],
    baseline_config: Path,
    promotions: dict[str, dict[str, str]] | None = None,
    min_labels: int = 2,
) -> dict[str, Any]:
    if min_labels < 2:
        raise ValueError("min_labels must be at least two independent seeds")
    promotions = promotions or {}
    grouped: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    strict_rows: list[dict[str, Any]] = []
    for label in labels:
        if not _strict_ok(label):
            continue
        for fault in label.get("fault_groups") or []:
            band = _band(label)
            if fault in FAULTS and band in BANDS:
                grouped[(fault, band)].append(label)
                strict_rows.append(label)

    baseline_path = _repo_path(baseline_config)
    profiles: list[dict[str, Any]] = [{
        "profile_id": "baseline_frozen_identity",
        "fault_group": "nominal",
        "severity_band": "all",
        "config": _relative(baseline_path),
        "runtime_contract_config": _relative(baseline_path),
        "status": "frozen",
        "evidence": {"kind": "immutable_baseline", "config_sha256": _sha256(baseline_path)},
    }]
    covered_bands: dict[str, set[str]] = defaultdict(set)
    for fault in FAULTS:
        source_rows: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for band in BANDS:
            for row in grouped[(fault, band)]:
                source_rows[_source_digest(row)].append(row)
        eligible: list[tuple[str, list[dict[str, Any]], set[int]]] = []
        for source_hash, rows in source_rows.items():
            seeds = {int(row["random_seed"]) for row in rows}
            if source_hash in promotions and len(seeds) >= min_labels:
                eligible.append((source_hash, rows, seeds))
        if not eligible:
            continue

        # Prefer one shared controller when it demonstrably covers mild and
        # severe conditions.  If no such controller exists, the G011 contract
        # permits exactly one separately evidenced profile per band; selecting
        # only the lexicographically "best" candidate would hide a valid
        # severe profile behind the mild one.
        # A medium case shares the severe operational band for routing, but it
        # cannot by itself prove that a controller covers the high-failure
        # envelope.  Collapsing low+medium evidence into an "all" profile can
        # otherwise hide a separately validated high-severity controller.
        all_band_candidates = [
            item
            for item in eligible
            if {"low", "high"}.issubset({_raw_severity(row) for row in item[1]})
        ]
        selections: list[tuple[str, list[dict[str, Any]], set[int], str]] = []
        if all_band_candidates:
            source_hash, rows, seeds = max(all_band_candidates, key=lambda item: (len(item[2]), len(item[1]), item[0]))
            selections.append((source_hash, rows, seeds, "all"))
        else:
            for band in BANDS:
                candidates: list[tuple[str, list[dict[str, Any]], set[int]]] = []
                for source_hash, rows, _ in eligible:
                    band_rows = [row for row in rows if _band(row) == band]
                    band_seeds = {int(row["random_seed"]) for row in band_rows}
                    if len(band_seeds) >= min_labels:
                        candidates.append((source_hash, band_rows, band_seeds))
                if candidates:
                    source_hash, rows, seeds = max(candidates, key=lambda item: (len(item[2]), len(item[1]), item[0]))
                    selections.append((source_hash, rows, seeds, band))

        for source_hash, rows, seeds, severity_band in selections:
            supported_bands = {_band(row) for row in rows}
            candidate_ids = sorted({str(row.get("best_candidate_id")) for row in rows})
            candidate_suffix = candidate_ids[0]
            redundant_prefix = f"{fault}_{severity_band}_"
            if candidate_suffix.startswith(redundant_prefix):
                candidate_suffix = candidate_suffix[len(redundant_prefix):]
            profile_id = f"{fault}_{severity_band}_{candidate_suffix}"
            profiles.append({
                "profile_id": profile_id,
                "fault_group": fault,
                "severity_band": severity_band,
                "candidate_id": candidate_ids[0] if len(candidate_ids) == 1 else None,
                "config": promotions[source_hash]["config"],
                "runtime_contract_config": promotions[source_hash].get("runtime_contract_config", promotions[source_hash]["config"]),
                "status": "frozen_pending_coverage_validation",
                "evidence": {
                    "strict_label_count": len(rows),
                    "independent_seed_count": len(seeds),
                    "seeds": sorted(seeds),
                    "source_config_sha256": source_hash,
                    "scenario_names": sorted(row["scenario_name"] for row in rows),
                    "supported_bands": sorted(supported_bands),
                    "accepted_metric_summary": _metric_summary(rows),
                },
            })
            covered_bands[fault].update(BANDS if severity_band == "all" else (severity_band,))

    backlog = [
        _backlog(fault, band, grouped[(fault, band)], min_labels)
        for fault in FAULTS
        for band in BANDS
        if band not in covered_bands[fault]
    ]
    return {
        "schema_version": 2,
        "kind": "g011_compact_pid_profile_library",
        "selection_contract": {
            "min_independent_strict_labels": min_labels,
            "per_scenario_pid_forbidden": True,
            "immutable_config_required": True,
            "coverage_validation_required_before_production_use": True,
            "classical_pid_is_live_controller": True,
        },
        "profiles": profiles,
        "shield_policies": [{
            "fault_group": "gear_misconfig",
            "action": "fail_closed_abort_before_touchdown",
            "pid_profile": None,
            "evidence_required": ["gear_down_command_blocked", "gear_handle_up", "physical_deploy_ratio_max_le_0_1"],
        }],
        "coverage_backlog": backlog,
        "label_inventory": {
            "strict_labels_seen": len(strict_rows),
            "candidate_counts": {
                f"{fault}:{band}": dict(Counter(row["best_candidate_id"] for row in rows))
                for (fault, band), rows in sorted(grouped.items())
            },
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--labels", type=Path, default=DEFAULT_LABELS)
    parser.add_argument("--baseline-config", type=Path, default=DEFAULT_BASELINE)
    parser.add_argument("--promotion-manifest", type=Path, default=DEFAULT_PROMOTIONS)
    parser.add_argument("--min-labels", type=int, default=2)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    library = build_library(
        _read_jsonl(args.labels), args.baseline_config, load_promotions(args.promotion_manifest), args.min_labels
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(library, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "profiles": len(library["profiles"]), "backlog": len(library["coverage_backlog"])}, ensure_ascii=False))


if __name__ == "__main__":
    main()
