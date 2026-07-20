from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "config" / "quality_dataset_manifest.json"
DEFAULT_OUT_DIR = ROOT / "runs" / "datasets" / "xppython_a330_glideslope_quality_v0"


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8-sig"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _scenario_dirs(collection_dir: Path) -> list[Path]:
    return sorted(
        item
        for item in collection_dir.iterdir()
        if item.is_dir() and len(item.name) > 5 and item.name[:4].isdigit() and item.name[4] == "_"
    )


def _quality_by_name(quality_report_path: Path) -> dict[str, dict[str, Any]]:
    if not quality_report_path.exists():
        return {}
    payload = _load_json(quality_report_path)
    if not isinstance(payload, list):
        return {}
    return {str(item.get("name", "")): item for item in payload if isinstance(item, dict)}


def _find_scenario_dir(collection_dir: Path, scenario_name: str) -> Path | None:
    for scenario_dir in _scenario_dirs(collection_dir):
        scenario_path = scenario_dir / "scenario.json"
        if not scenario_path.exists():
            continue
        try:
            scenario = _load_json(scenario_path)
        except json.JSONDecodeError:
            continue
        if scenario.get("name") == scenario_name:
            return scenario_dir
    return None


def _first_existing(paths: list[Path]) -> Path | None:
    for path in paths:
        if path.exists():
            return path
    return None


def _run_record(entry: dict[str, Any], expected_accepted: bool) -> dict[str, Any]:
    collection_dir = ROOT / str(entry["collection_dir"])
    scenario_name = str(entry["scenario"])
    scenario_dir = _find_scenario_dir(collection_dir, scenario_name)
    quality_report_path = ROOT / str(entry.get("quality_report", collection_dir / "quality_report.json"))
    quality_by_name = _quality_by_name(quality_report_path)
    quality = quality_by_name.get(scenario_name)

    required: dict[str, Path | None] = {
        "collection_dir": collection_dir,
        "scenario_dir": scenario_dir,
        "scenario_json": None if scenario_dir is None else scenario_dir / "scenario.json",
        "controller_stdout": None if scenario_dir is None else scenario_dir / "controller_stdout.txt",
        "telemetry_jsonl": None if scenario_dir is None else scenario_dir / "telemetry.jsonl",
        "quality_report": quality_report_path,
        "dataset_ticks_jsonl": _first_existing([collection_dir / "dataset_ticks.jsonl"]),
        "dataset_metrics_json": _first_existing([collection_dir / "dataset_metrics.json"]),
    }

    missing = [
        name
        for name, path in required.items()
        if path is None or not path.exists()
    ]
    quality_accepted = bool(quality and quality.get("accepted"))
    status = "accepted" if expected_accepted else "rejected"
    consistency_errors: list[str] = []
    if expected_accepted and not quality_accepted:
        consistency_errors.append("manifest_accepts_but_quality_rejects")
    if not expected_accepted and quality_accepted:
        consistency_errors.append("manifest_rejects_but_quality_accepts")
    if missing:
        consistency_errors.append("missing_required_artifacts")

    return {
        "scenario": scenario_name,
        "layer": entry.get("layer"),
        "status": status,
        "quality_accepted": quality_accepted,
        "reasons": list(entry.get("reason", [])) or (list(quality.get("flags", [])) if quality else []),
        "collection_dir": str(collection_dir.relative_to(ROOT)),
        "scenario_dir": None if scenario_dir is None else str(scenario_dir.relative_to(ROOT)),
        "artifacts": {
            name: None if path is None else str(path.relative_to(ROOT))
            for name, path in required.items()
        },
        "missing_artifacts": missing,
        "quality": quality,
        "consistency_errors": consistency_errors,
    }


def build_index(manifest_path: Path, out_dir: Path) -> dict[str, Any]:
    manifest = _load_json(manifest_path)
    accepted = [_run_record(entry, True) for entry in manifest.get("accepted_runs", [])]
    rejected = [_run_record(entry, False) for entry in manifest.get("rejected_runs", [])]
    bad_records = [
        record
        for record in [*accepted, *rejected]
        if record["consistency_errors"]
    ]
    index = {
        "name": manifest.get("name"),
        "target_accepted_runs": manifest.get("target_accepted_runs"),
        "scenario_pool": manifest.get("scenario_pool"),
        "accepted_count": len(accepted),
        "rejected_count": len(rejected),
        "accepted": accepted,
        "rejected": rejected,
        "bad_records": bad_records,
        "complete_enough_for_training": not bad_records,
    }
    _write_json(out_dir / "quality_dataset_index.json", index)
    with (out_dir / "accepted_runs.jsonl").open("w", encoding="utf-8") as accepted_file:
        for record in accepted:
            accepted_file.write(json.dumps(record, ensure_ascii=False) + "\n")
    with (out_dir / "rejected_runs.jsonl").open("w", encoding="utf-8") as rejected_file:
        for record in rejected:
            rejected_file.write(json.dumps(record, ensure_ascii=False) + "\n")
    return index


def main() -> None:
    parser = argparse.ArgumentParser(description="Build an accepted/rejected quality dataset index from manifest entries.")
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--fail-on-bad", action="store_true")
    args = parser.parse_args()

    index = build_index(Path(args.manifest), Path(args.out_dir))
    print(json.dumps(index, ensure_ascii=False, indent=2))
    if args.fail_on_bad and index["bad_records"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
