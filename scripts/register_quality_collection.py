from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "config" / "quality_dataset_manifest.json"


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _scenario_dirs(collection_dir: Path) -> list[Path]:
    return sorted(
        item
        for item in collection_dir.iterdir()
        if item.is_dir() and len(item.name) > 5 and item.name[:4].isdigit() and item.name[4] == "_"
    )


def _scenario_by_name(collection_dir: Path) -> dict[str, dict[str, Any]]:
    scenarios: dict[str, dict[str, Any]] = {}
    for scenario_dir in _scenario_dirs(collection_dir):
        scenario_path = scenario_dir / "scenario.json"
        if not scenario_path.exists():
            continue
        scenario = _load_json(scenario_path)
        name = str(scenario.get("name", ""))
        if name:
            scenarios[name] = scenario
    return scenarios


def _results_by_name(collection_dir: Path) -> dict[str, dict[str, Any]]:
    results_path = collection_dir / "results.json"
    if not results_path.exists():
        return {}
    results = _load_json(results_path)
    if not isinstance(results, list):
        return {}
    return {str(item.get("scenario", "")): item for item in results if isinstance(item, dict)}


def _remove_existing(manifest: dict[str, Any], collection_rel: str, scenario_name: str) -> None:
    for key in ("accepted_runs", "rejected_runs"):
        manifest[key] = [
            item
            for item in manifest.get(key, [])
            if not (
                str(item.get("collection_dir", "")).replace("\\", "/") == collection_rel
                and item.get("scenario") == scenario_name
            )
        ]


def register_collection(manifest_path: Path, collection_dir: Path) -> dict[str, Any]:
    manifest_path = manifest_path.resolve()
    collection_dir = collection_dir.resolve()
    manifest = _load_json(manifest_path)
    quality_report_path = collection_dir / "quality_report.json"
    if not quality_report_path.exists():
        raise FileNotFoundError(f"Run check_xppython_collection.py first: {quality_report_path}")
    quality_report = _load_json(quality_report_path)
    if not isinstance(quality_report, list):
        raise ValueError(f"Quality report must contain a list: {quality_report_path}")

    scenarios = _scenario_by_name(collection_dir)
    run_results = _results_by_name(collection_dir)
    collection_rel = collection_dir.relative_to(ROOT).as_posix()
    quality_rel = quality_report_path.relative_to(ROOT).as_posix()
    registered: list[dict[str, Any]] = []
    for report in quality_report:
        scenario_name = str(report.get("name", ""))
        if not scenario_name:
            continue
        scenario = scenarios.get(scenario_name, {})
        layer = scenario.get("dataset_layer") or scenario.get("layer") or "unknown"
        for existing in [*manifest.get("accepted_runs", []), *manifest.get("rejected_runs", [])]:
            if existing.get("scenario") == scenario_name and existing.get("layer"):
                layer = existing["layer"]
                break
        _remove_existing(manifest, collection_rel, scenario_name)
        target_key = "accepted_runs" if report.get("accepted") else "rejected_runs"
        run_result = run_results.get(scenario_name, {})
        entry: dict[str, Any] = {
            "collection_dir": collection_rel,
            "scenario": scenario_name,
            "layer": layer,
            "quality_report": quality_rel,
        }
        if target_key == "rejected_runs":
            reasons = list(report.get("flags", []))
            unsafe_reason = run_result.get("unsafe_reason")
            if unsafe_reason and unsafe_reason not in reasons:
                reasons.append(str(unsafe_reason))
            entry["reason"] = reasons
            entry["collector_stage"] = run_result.get("stage")
            entry["timed_out_at_max_seconds"] = bool(run_result.get("timed_out_at_max_seconds", False))
        manifest.setdefault(target_key, []).append(entry)
        registered.append({"scenario": scenario_name, "status": "accepted" if target_key == "accepted_runs" else "rejected", "layer": layer})

    _write_json(manifest_path, manifest)
    return {
        "manifest": str(manifest_path.relative_to(ROOT)),
        "collection_dir": collection_rel,
        "registered": registered,
        "accepted_count": len(manifest.get("accepted_runs", [])),
        "rejected_count": len(manifest.get("rejected_runs", [])),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Register a checked collection in the quality dataset manifest.")
    parser.add_argument("collection_dir")
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    args = parser.parse_args()
    result = register_collection(Path(args.manifest), Path(args.collection_dir))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
